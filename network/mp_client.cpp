/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "network/mp_client.h"
#include "network/mp_json.h"
#include "network/mp_texts.h"

#include <algorithm>
#include <array>
#include <cctype>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <format>
#include <limits>
#include <optional>
#include <ranges>
#include <utility>
#include <nlohmann/json.hpp>
#include "scene/scene.h"
#include "simulation/simulation.h"
#include "utilities/globalsession.h"
#include "utilities/Logs.h"
#include "utilities/translation.h"
#include "application/uitranscripts.h"
#include "input/command.h"
#include "vehicle/Driver.h"
#include "vehicle/DynObj.h"
#include "vehicle/Train.h"
#include "physics/vehicle.h"
#include "model/AnimModel.h"
#include "rendering/lightarray.h"
#include "widgets/map_objects.h"
#include "world/Track.h"

namespace network
{

namespace
{

constexpr double SEND_INTERVAL = 0.05; // 20 Hz
constexpr double PING_INTERVAL = 10.0;

// a name of the data of the game, which may be in the code page they were written in, as it's sent
std::string sent_name(std::string const &name)
{
	return clean_text(data_text_to_utf8(name), limits::nameBytes);
}

// the name from the network as this scenery has it: in UTF-8 as it came, or in the code page; none when neither is known
template <typename Known> std::optional<std::string> name_here(std::string const &name, Known const &known)
{
	if (known(name))
	{
		return name;
	}
	if (auto local = utf8_to_win1250(name); known(local))
	{
		return local;
	}
	return std::nullopt;
}

void wipe(std::string &secret)
{
	std::ranges::fill(secret, '\0');
	secret.clear();
}

std::int64_t steady_milliseconds()
{
	return std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

bool vehicle_assets_exist(std::string_view basedir, std::string_view type_name)
{
	if (!is_safe_relative_path(basedir) || !is_safe_relative_path(type_name))
	{
		return false;
	}
	std::error_code ec;
	std::filesystem::path const disk_fiz = std::filesystem::path(paths::dynamic) / std::string(basedir) / (std::string(type_name) + ".fiz");
	std::filesystem::path const disk_mmd = std::filesystem::path(paths::dynamic) / std::string(basedir) / (std::string(type_name) + ".mmd");
	return std::filesystem::is_regular_file(disk_fiz, ec) || std::filesystem::is_regular_file(disk_mmd, ec);
}

std::string strip_sounds_prefix(std::string_view snd)
{
	auto starts_with_ci = [](std::string_view s, std::string_view prefix) {
		if (s.size() < prefix.size()) return false;
		for (size_t i = 0; i < prefix.size(); ++i)
		{
			if (std::tolower(static_cast<unsigned char>(s[i])) != prefix[i]) return false;
		}
		return true;
	};
	if (starts_with_ci(snd, "sounds/") || starts_with_ci(snd, "sounds\\"))
	{
		return std::string(snd.substr(7));
	}
	return std::string(snd);
}

bool sound_file_exists(std::string_view snd)
{
	if (!is_safe_relative_path(snd))
	{
		return false;
	}
	std::error_code ec;
	std::filesystem::path const base = std::filesystem::path(paths::sounds) / strip_sounds_prefix(snd);
	if (std::filesystem::is_regular_file(base, ec))
	{
		return true;
	}
	if (!base.has_extension())
	{
		static constexpr std::array<char const *, 3> exts{".wav", ".ogg", ".flac"};
		for (char const *ext : exts)
		{
			std::filesystem::path p = base;
			p.replace_extension(ext);
			if (std::filesystem::is_regular_file(p, ec))
			{
				return true;
			}
		}
	}
	return false;
}

// how far a vehicle sent without the places of its axles moves before its track is looked for again
constexpr double TRACK_SEARCH_DISTANCE = 25.0;
// how soon a consist with a vehicle which found no track is spawned again
constexpr double RESPAWN_DELAY = 5.0;
// the reach of a Radio-Stop, as basic_region::RadioStop() has it
constexpr double RADIO_STOP_RANGE = 2000.0;
constexpr double RADIO_RANGE = 10000.0; // of a call and a message

// puts the remote vehicle on the tracks where its axles are, hides it where they can't be put. returns: whether it stands on the
// tracks where its body is, by the places of the axles its player sent
bool place_remote_vehicle(TDynamicObject &v, remote_vehicle_state const &st, glm::dvec3 const &pos, glm::dvec3 const &front, RemotePlacing &placing, RateLimit &searches)
{
	auto places = placing.tracks.Find(st, v.fAxleDist, searches);
	bool const sent = places.has_value();
	if (!places)
	{
		// sent without its axles, or with false ones: the track nearby is looked for only once the vehicle moved far
		if (glm::distance(pos, placing.searchedAt) < TRACK_SEARCH_DISTANCE || !searches.Take())
		{
			return false;
		}
		placing.searchedAt = pos;
		places = NearestPlaces(pos, front, v.fAxleDist * 0.5);
	}
	if (!places || (v.IsHidden() ? !v.ShowAt(*places) : !v.PlaceAxles(*places)))
	{
		// on no track: none is remembered, as it may be let go of (world.regions)
		placing.tracks = {};
		v.stop_remote_sounds();
		v.Hide();
		return false;
	}
	if (sent)
	{
		// moved from where the track was looked for: when the axles stop coming, it's looked for at once
		placing.searchedAt = glm::dvec3{std::numeric_limits<double>::infinity()};
	}
	return sent && TDynamicObject::FitOf(*places, st.pos, st.front) == TDynamicObject::PlacesFit::exact;
}

// whether a vehicle of this game stands where the remote one is, in line with it
bool runs_into_local(TDynamicObject const &v)
{
	return std::ranges::any_of(simulation::Vehicles.sequence(), [&v](TDynamicObject const *other) {
		if (other == nullptr || !other->bEnabled || other->is_remote_mp || other->physics == nullptr)
		{
			return false;
		}
		return glm::distance(other->GetPosition(), v.GetPosition()) < 0.5 * (other->GetLength() + v.GetLength()) + 1.0 && v.in_line_with(*other);
	});
}

// what the others draw the vehicle by
remote_vehicle_state state_of(TDynamicObject const &v, std::string name)
{
	remote_vehicle_state state;
	state.name = std::move(name);
	state.track = v.MyTrack != nullptr && v.MyTrack->name() != "none" ? sent_name(v.MyTrack->name()) : std::string{};
	state.axles = AxlesToSend(v.AxlePlaces());
	state.pos = v.GetPosition();
	state.front = v.VectorFront();
	state.up = v.VectorUp();
	state.left = v.VectorLeft();
	state.high_beam = v.HighBeamLights;
	state.dim_headlights = v.DimHeadlights;
	state.headlights_a_off = v.HeadlightsAoff;
	state.headlights_b_off = v.HeadlightsBoff;
	state.interior_light = v.interior_light_level();
	if (v.physics == nullptr)
	{
		return state;
	}
	auto const &m = *v.physics;
	state.vel = m.V() * 3.6;
	state.pant_front = m.pantographs[VehicleEnd::front].is_active;
	state.pant_rear = m.pantographs[VehicleEnd::rear].is_active;
	state.lights_front = m.LitLights()[VehicleEnd::front];
	state.lights_rear = m.LitLights()[VehicleEnd::rear];
	state.cab_active = m.CabActive;
	state.compartment_lights = m.CompartmentLights.is_active;
	auto const &left = m.Doors.instances[VehicleSide::left];
	auto const &right = m.Doors.instances[VehicleSide::right];
	state.door_left = left.position;
	state.door_right = right.position;
	state.door_left_opening = left.is_opening;
	state.door_left_closing = left.is_closing;
	state.door_right_opening = right.is_opening;
	state.door_right_closing = right.is_closing;
	state.door_locked = m.Doors.is_locked;
	state.horn = m.SoundingHorns(m.WarningSignal());
	state.converter = m.converter.IsRunning();
	state.compressor = m.air.compressor.IsRunning();
	state.pant_comp = m.pantographAir.IsCompressorRunning();
	state.br_vent = m.brakes.electrodynamic.resistorFansRunning;
	state.driver = v.Mechanik != nullptr && v.Mechanik->primary();
	return state;
}

// whether the two trains have a vehicle of the same name
bool share_vehicle(std::vector<remote_vehicle_desc> const &first, std::vector<remote_vehicle_desc> const &second)
{
	return std::ranges::any_of(first, [&second](remote_vehicle_desc const &desc) { return std::ranges::find(second, desc.name, &remote_vehicle_desc::name) != second.end(); });
}

constexpr double SIDE_CLEARANCE = 2.0; // [m] between the middles of the vehicles on two tracks next to each other is more
constexpr double SCENERY_RETRY = 2.0; // [s] between the looks whether there is room for a vehicle which waits to come back

// whether a vehicle stands where the hidden one comes back to; without those about to go
bool place_taken(ReturningVehicle const &back, std::vector<TDynamicObject *> const &leaving)
{
	return std::ranges::any_of(simulation::Vehicles.sequence(), [&back, &leaving](TDynamicObject const *other) {
		if (other == nullptr || other == back.vehicle || false == other->bEnabled || std::ranges::find(leaving, other) != leaving.end())
		{
			return false;
		}
		glm::dvec3 const apart = other->GetPosition() - back.position;
		double const along = glm::dot(apart, back.front);
		// coupled ones stand a little closer than their lengths say
		return std::abs(along) < 0.5 * (other->GetLength() + back.vehicle->GetLength()) - 1.0 && glm::length(apart - along * back.front) < SIDE_CLEARANCE;
	});
}

// the vehicle coupled at the End, none if nothing is
TDynamicObject *coupled_at(TDynamicObject const &v, VehicleEnd const end)
{
	if (v.physics == nullptr || v.physics->Couplers[end].CouplingFlag.Empty())
	{
		return nullptr;
	}
	return v.physics->Neighbours[end].vehicle;
}

// the vehicles coupled to the vehicle, itself among them
std::vector<TDynamicObject *> coupled_consist(TDynamicObject *v)
{
	std::vector<TDynamicObject *> consist{v};
	for (std::size_t i = 0; i < consist.size(); ++i)
	{
		for (auto const end : {VehicleEnd::front, VehicleEnd::rear})
		{
			if (TDynamicObject *next = coupled_at(*consist[i], end); next != nullptr && std::ranges::find(consist, next) == consist.end())
			{
				consist.push_back(next);
			}
		}
	}
	return consist;
}

// has the drivers in charge of the consists of the vehicles look over them again, as after a coupling or an uncoupling
void check_drivers(std::vector<TDynamicObject *> const &vehicles)
{
	std::unordered_set<TDynamicObject const *> checked;
	for (TDynamicObject *v : vehicles)
	{
		if (checked.contains(v))
		{
			continue;
		}
		auto const consist = coupled_consist(v);
		checked.insert(consist.begin(), consist.end());
		auto const driven = std::ranges::find_if(consist, [](TDynamicObject const *one) { return one->bEnabled && one->Mechanik != nullptr && one->Mechanik->primary(); });
		if (driven != consist.end())
		{
			(*driven)->Mechanik->CheckVehicles(DriverOrder::connect);
		}
	}
}

// the vehicles coupled one after another at the End of the vehicle, the nearest first; without those of the other players
std::vector<TDynamicObject *> coupled_from(TDynamicObject const &v, VehicleEnd end)
{
	std::vector<TDynamicObject *> vehicles;
	TDynamicObject const *from = &v;
	while (TDynamicObject *next = coupled_at(*from, end))
	{
		if (next == &v || next->is_remote_mp || std::ranges::find(vehicles, next) != vehicles.end())
		{
			break;
		}
		end = from->physics->Neighbours[end].FacingEnd() == VehicleEnd::front ? VehicleEnd::rear : VehicleEnd::front;
		vehicles.push_back(next);
		from = next;
	}
	return vehicles;
}

// whether a vehicle of a player can stand for the one described, as it was loaded
bool same_kind(TDynamicObject const &v, remote_vehicle_desc const &desc)
{
	return v.mp_basedir == desc.basedir && v.type_name() == desc.type_name && v.mp_skin == desc.skin && (v.iDirection == 0) == desc.reversed;
}

bool named_event(basic_event const *ev, std::string_view name)
{
	return ev != nullptr && ev->name() == name;
}

// whether the switch, signal or launcher window of the map entry can run the event
bool entry_launches_event(map::map_object const &entry, std::string_view name)
{
	auto const named = [name](basic_event const *ev) { return named_event(ev, name); };
	if (auto const *signal = dynamic_cast<map::semaphore const *>(&entry))
	{
		return std::ranges::any_of(signal->events, named);
	}
	if (auto const *launcher = dynamic_cast<map::launcher const *>(&entry))
	{
		return named(launcher->first_event) || named(launcher->second_event);
	}
	if (auto const *points = dynamic_cast<map::track_switch const *>(&entry))
	{
		return std::ranges::any_of(points->action, named);
	}
	return false;
}

// whether the windows of the map can run the event: the only ones a dispatcher sends
bool map_launches_event(std::string_view name)
{
	return std::ranges::any_of(map::Objects.entries, [name](std::shared_ptr<map::map_object> const &entry) { return entry != nullptr && entry_launches_event(*entry, name); });
}

// whether the model is of a signal of the map, whose lights the dispatcher sets
bool map_has_signal_model(std::string_view name)
{
	return std::ranges::any_of(map::Objects.entries, [name](std::shared_ptr<map::map_object> const &entry) {
		auto const *signal = dynamic_cast<map::semaphore const *>(entry.get());
		return signal != nullptr && std::ranges::any_of(signal->models, [name](TAnimModel const *model) { return model != nullptr && model->name() == name; });
	});
}

remote_vehicle_state const *find_state(std::vector<remote_vehicle_state> const &states, std::string_view const name)
{
	auto const found = std::ranges::find(states, name, &remote_vehicle_state::name);
	return found != states.end() ? &*found : nullptr;
}

void append_chat_entry(std::vector<chat_message> &log, chat_message cm, bool &scroll_flag)
{
	log.push_back(std::move(cm));
	if (log.size() > 200)
	{
		log.erase(log.begin());
	}
	scroll_flag = true;
}

} // namespace

mp_client &mp_client::instance()
{
	static mp_client inst;
	return inst;
}

mp_client::~mp_client()
{
	try
	{
		stop();
	}
	catch (std::exception const &)
	{
		m_running = false; // the game ends, there is nobody left to tell
	}
}

void mp_client::start()
{
	if (!Global.multiplayer.enabled)
	{
		return;
	}
	if (!Global.network_servers.empty() || Global.network_client.has_value())
	{
		ErrorLog("Multiplayer: legacy lockstep network (network.server/network.client) is active; disabling mp_client.");
		return;
	}
	stop();
	m_running = true;
	m_authenticated = false;
	m_rejected = false;
	m_muted = false;
	m_admin_stopped = false;
	m_is_passenger = false;
	m_passenger_vehicle = nullptr;
	m_need_track_map = false;
	m_track_map_sent = false;
	m_dispatcher_count = 0;
	m_role = "driver";
	m_chat_messages.clear();
	dispatcherChanges = {};
	sceneryNames.Clear();
	roomEpoch.clear();
	wipe(sessionToken);
	m_reconnect_timer = 0.0;
	retryDelay.Reset();
	busyText.clear();
	silence = 0.0;
	playing = false;
	m_send_timer = 0.0;
	m_ping_timer = 0.0;
	m_last_consist_ptrs.clear();
	m_vehicleBudget = {};
	m_radioSounds.clear();

	if (Global.multiplayer.password.empty())
	{
		ask_password();
		return;
	}
	m_waiting_password = false;
	connect_ws();
}

void mp_client::ask_password()
{
	m_waiting_password = true;
	m_status_text = STR("Password needed...");
	WriteLog("Multiplayer: waiting for the password");
}

void mp_client::send(nlohmann::json const &message)
{
	m_ws.send_text(wire::Dump(message));
}

void mp_client::connect_ws()
{
	// longer than a handshake may take: a failed one ends with an event, which sets the wait before the next
	m_reconnect_timer = 0.0;
	reconnectWait = limits::handshakeSeconds + limits::firstRetrySeconds;
	silence = 0.0;
	m_status_text = FormatText(STRN("Connecting to {}:{}..."), Global.multiplayer.host, Global.multiplayer.port);
	WriteLog(std::format("Multiplayer: connecting to {}://{}:{} as \"{}\" on scenery \"{}\"",
	    Global.multiplayer.use_tls ? "wss" : "ws",
	    Global.multiplayer.host,
	    Global.multiplayer.port,
	    ensure_utf8(Global.multiplayer.login),
	    data_text_to_utf8(Global.SceneryFile)));
	if (is_unencrypted())
	{
		ErrorLog("Multiplayer: the connection isn't encrypted (--insecure-ws): the password and everything else can be read and changed on the way");
	}
	m_ws.connect(Global.multiplayer.host, Global.multiplayer.port, Global.multiplayer.use_tls);
}

bool mp_client::is_unencrypted() const
{
	return !Global.multiplayer.use_tls && !is_loopback_host(Global.multiplayer.host);
}

void mp_client::log_remote(std::string const &text, bool const error)
{
	if (!m_logLimit.Take())
	{
		return;
	}
	if (error)
	{
		ErrorLog(text);
	}
	else
	{
		WriteLog(text);
	}
}

void mp_client::show_notice(std::string const &text, float const seconds)
{
	if (m_noticeLimit.Take())
	{
		ui::Transcripts().AddLine(text, 0.0, seconds, false);
	}
}

void mp_client::submit_password(std::string password)
{
	wipe(Global.multiplayer.password);
	Global.multiplayer.password = std::move(password);
	m_waiting_password = false;
	m_rejected = false;
	if (m_running && !m_ws.is_connected())
	{
		connect_ws();
	}
}

bool mp_client::needs_password() const noexcept
{
	return m_running && m_waiting_password;
}

void mp_client::stop()
{
	forget_players();
	waitingScenery.clear();
	dispatcherChanges.Drop();
	m_refusedVehicles.clear();
	m_ws.disconnect();
	wipe(sessionToken);
	m_running = false;
	m_authenticated = false;
	m_waiting_password = false;
	m_admin_stopped = false;
	m_is_passenger = false;
	m_passenger_vehicle = nullptr;
	m_status_text = STR("Disconnected");
	m_last_consist_ptrs.clear();
}

void mp_client::update(double dt)
{
	if (!m_running || !Global.multiplayer.enabled)
	{
		return;
	}

	for (RateLimit *limit : {&m_logLimit, &m_noticeLimit, &m_vehicleLimit, &m_radioCallLimit, &radioEventLimit, &m_radioMessageLimit, &m_radioStopLimit})
	{
		limit->Refill(dt);
	}
	m_vehicleBudget.Refill(dt);

	auto const events = m_ws.poll_events(limits::bytesPerFrame);
	for (auto const &ev : events)
	{
		handle_ws_event(ev);
		if (dispatcherChanges.Waiting() > limits::dispatcherChanges)
		{
			// one left out would leave the switches here other than the dispatcher's: all are asked for again, the server sends
			// those after the last one run here
			dispatcherChanges.Drop();
			drop_connection("too many changes of the dispatcher waiting", 1008);
			break;
		}
	}
	watch_server(dt);

	if (!m_ws.is_connected() && !m_rejected && !m_waiting_password)
	{
		m_reconnect_timer += dt;
		if (m_reconnect_timer >= reconnectWait)
		{
			m_reconnect_timer = 0.0;
			WriteLog("Multiplayer: reconnecting...");
			connect_ws();
		}
	}

	if (simulation::is_ready && Global.fTimeSpeed != 1.0)
	{
		// faster than its own speed says a train goes only in a game that was changed, and the server disconnects it for that
		Global.fTimeSpeed = 1.0;
		WriteLog("Multiplayer: the time acceleration is turned off, it isn't possible in a session");
		add_system_message(STR("The time can't go faster in a multiplayer session: the server would take it for cheating."));
	}

	// what the dispatcher changed, kept while the scenery loads: the loader throws posted commands away
	if (simulation::is_ready)
	{
		apply_dispatcher_changes();
	}

	if (m_authenticated && m_ws.is_connected() && simulation::is_ready)
	{
		send_track_map_if_needed();

		hold_stopped_train();

		m_send_timer += dt;
		if (m_send_timer >= SEND_INTERVAL)
		{
			m_send_timer = 0.0;
			send_local_consist_if_changed();
			send_local_state();
		}

		m_ping_timer += dt;
		if (m_ping_timer >= PING_INTERVAL)
		{
			m_ping_timer = 0.0;
			playing = true;
			send({{"type", "ping"}, {"t", steady_milliseconds()}});
		}
	}

	update_remote_players(dt);
}

void mp_client::hold_stopped_train() const
{
	if (false == m_admin_stopped || simulation::Train == nullptr || simulation::Train->Occupied() == nullptr)
	{
		return;
	}
	auto &vehicle = *simulation::Train->Occupied();
	vehicle.BrakeLevelSet(5.0);
	while (vehicle.DirActive < 0 && vehicle.DirectionForward()) {} // NOSONAR: cpp:S108 - each call moves the reverser by one
	while (vehicle.DirActive > 0 && vehicle.DirectionBackward()) {} // NOSONAR: cpp:S108 - as above
}

void mp_client::watch_server(double const dt)
{
	if (false == m_ws.is_connected() || m_rejected)
	{
		return;
	}
	// a game which stood still for a while (a scenery being loaded) didn't ask the server for anything either
	silence += std::min(dt, 1.0);
	if (false == m_authenticated && silence > limits::loginAnswerSeconds)
	{
		drop_connection("no answer to the login", 1006);
	}
	else if (playing && silence > limits::silenceSeconds)
	{
		drop_connection("the server is silent", 1006);
	}
}

void mp_client::drop_connection(std::string const &reason, std::uint16_t const code)
{
	m_ws.disconnect();
	handle_ws_event({ws_event::kind_t::disconnected, reason, code});
}

void mp_client::handle_ws_event(ws_event const &ev)
{
	silence = 0.0;
	if (ev.kind == ws_event::kind_t::connected)
	{
		m_status_text = STR("Logging in...");
		WriteLog("Multiplayer: WebSocket connected, authenticating...");
		send_auth();
	}
	else if (ev.kind == ws_event::kind_t::message)
	{
		handle_json_message(ev.text);
	}
	else if (ev.kind == ws_event::kind_t::disconnected)
	{
		handle_disconnect(ev);
	}
}

void mp_client::handle_disconnect(ws_event const &ev)
{
	std::string const reason = clean_text(ev.text, limits::textBytes);
	m_authenticated = false;
	m_admin_stopped = false;
	playing = false;
	m_last_consist_ptrs.clear();
	dispatcherChanges.Drop();
	m_reconnect_timer = 0.0;
	WriteLog(std::format("Multiplayer disconnected ({}): {}", ev.close_code, reason));

	if (m_rejected || m_waiting_password)
	{
		forget_players();
		return; // told already, by the message before
	}
	// a short break in the line isn't seen: the trains of the others wait where they are for it to come back
	for (auto &[id, rp] : m_remote_players)
	{
		hold_player(rp);
	}
	// longer each time and not the same for all, so that the players don't come back at once to a server which has just started
	reconnectWait = std::max(retryDelay.Next(LocalRandom()), static_cast<double>(std::exchange(retryAfter, 0)));
	int const seconds = static_cast<int>(reconnectWait);
	if (!busyText.empty())
	{
		m_status_text = FormatText(STRN("{} Trying again in {} s."), busyText, seconds);
		busyText.clear();
		return;
	}
	// refused by the server, or wss:// in a build without TLS (1015): connecting again won't help
	if (ev.close_code == 4001 || ev.close_code == 4002 || ev.close_code == 4003 || ev.close_code == 1015)
	{
		m_rejected = true;
		forget_players();
		std::string const shown = reason.empty() ? STR("no access") : reason;
		m_status_text = FormatText(STRN("Refused ({}): {}"), ev.close_code, shown);
		ErrorLog("Multiplayer: the server refused the connection");
		return;
	}
	std::string const shown = reason.empty() ? STR("no connection") : reason;
	auto const text = FormatText(STRN("Disconnected: {}."), shown);
	m_status_text = FormatText(STRN("{} Trying again in {} s."), text, seconds);
}

// a login the server didn't take, or a player it disconnects
void mp_client::handle_refusal(mp_server_message const &msg)
{
	bool const login = msg.type == "auth_error";
	m_authenticated = false;
	m_admin_stopped = false;
	log_remote(std::format("Multiplayer {}: {} {}", msg.type, clean_text(msg.code, limits::nameBytes), clean_text(msg.reason, limits::textBytes)), true);
	std::string const shown = ReasonText(msg, STR("no access"));
	if (login && IsPassingRefusal(msg.code))
	{
		// the status tells when it tries again, once the server closed the connection
		busyText = shown;
		retryAfter = msg.retryAfter;
		m_status_text = shown;
		return;
	}
	if (login && (msg.code == "bad_credentials" || msg.code == "token_expired"))
	{
		wipe(sessionToken);
		wipe(Global.multiplayer.password);
		ask_password();
		m_status_text = shown;
		return;
	}
	m_rejected = true;
	m_status_text = FormatText(STRN("Error: {}"), shown);
	add_system_message(shown);
	// the chat may be closed, and only its window has the status
	show_notice(std::format("Multiplayer: {}", shown), 15.0f);
}

void mp_client::handle_json_message(std::string const &text)
{
	using Handler = void (mp_client::*)(mp_server_message const &);
	static std::unordered_map<std::string_view, Handler> const handlers{
	    {"auth_ok", &mp_client::handle_auth_ok},
	    {"auth_error", &mp_client::handle_refusal},
	    {"kicked", &mp_client::handle_refusal},
	    {"consist_rejected", &mp_client::handle_consist_rejected},
	    {"rejected", &mp_client::handle_rejected},
	    {"player_joined", &mp_client::handle_player_joined},
	    {"player_left", &mp_client::handle_player_left},
	    {"player_consist", &mp_client::handle_player_consist},
	    {"player_state", &mp_client::handle_player_state},
	    {"chat", &mp_client::handle_chat},
	    {"chat_error", &mp_client::handle_chat_error},
	    {"mute_status", &mp_client::handle_mute_status},
	    {"role_status", &mp_client::handle_role_status},
	    {"dispatcher_presence", &mp_client::handle_dispatcher_presence},
	    {"admin_stop", &mp_client::handle_admin_stop},
	    {"dispatcher_event", &mp_client::handle_dispatcher_event},
	    {"dispatcher_light", &mp_client::handle_dispatcher_light},
	    {"dispatcher_ack", &mp_client::handle_dispatcher_ack},
	    {"radio_call", &mp_client::handle_radio},
	    {"radio_stop", &mp_client::handle_radio},
	    {"radio_msg", &mp_client::handle_radio},
	    {"server_stopping", &mp_client::handle_server_stopping},
	};
	auto const msg = parse_server_message(text);
	if (false == msg.has_value() || m_rejected)
	{
		return;
	}
	if (auto const handler = handlers.find(msg->type); handler != handlers.end())
	{
		(this->*handler->second)(*msg);
	}
}

void mp_client::handle_consist_rejected(mp_server_message const &msg)
{
	std::string const reason = ReasonText(msg, STR("The vehicle you chose is already taken by another player."));
	show_notice(std::format("Multiplayer: {}", reason), 8.0f);
	m_refusedVehicles = msg.rejected_vehicles;
	add_system_message(reason);
}

void mp_client::handle_rejected(mp_server_message const &msg)
{
	log_remote(std::format("Multiplayer: the server refused a message {} {} ({})", msg.what, msg.event_name, msg.reason));
	add_system_message(RefusalText(msg));
	if (msg.what.starts_with("dispatcher_"))
	{
		dispatcherChanges.Came({DispatcherChange::Kind::refusal});
	}
}

void mp_client::handle_player_joined(mp_server_message const &msg)
{
	if (remote_player *rp = player_with(msg.player_id, msg.login); rp != nullptr)
	{
		rp->login = msg.login;
		log_remote(std::format("Multiplayer: {} joined the scenery", rp->login));
	}
}

void mp_client::handle_player_left(mp_server_message const &msg)
{
	auto const it = m_remote_players.find(msg.player_id);
	if (it == m_remote_players.end())
	{
		return;
	}
	log_remote(std::format("Multiplayer: {} left the scenery", it->second.login));
	// the train stays for a while: it may be only the line of the player, who comes back at once then
	hold_player(it->second);
	// the vehicles the player had may have been refused to this one: asked for again
	if (!m_refusedVehicles.empty())
	{
		m_last_consist_ptrs.clear();
	}
}

void mp_client::handle_player_consist(mp_server_message const &msg)
{
	remote_player *rp = player_with(msg.player_id, msg.login);
	if (rp == nullptr)
	{
		return;
	}
	if (!msg.login.empty())
	{
		rp->login = msg.login;
	}
	// spawned again only when it changed
	if (rp->consist != msg.consist)
	{
		set_consist(*rp, msg.consist);
	}
}

void mp_client::handle_chat(mp_server_message const &msg)
{
	if (is_player_muted(msg.login) || msg.text.empty())
	{
		return;
	}
	chat_message cm;
	cm.login = msg.login.empty() ? "?" : msg.login;
	cm.role = msg.role.empty() ? "driver" : msg.role;
	cm.text = msg.text;
	if (msg.time.size() >= 19 && msg.time[10] == 'T')
	{
		cm.time = msg.time.substr(11, 8);
	}
	append_chat_entry(m_chat_messages, std::move(cm), m_chat_scroll);
}

void mp_client::handle_chat_error(mp_server_message const &msg)
{
	add_system_message(ReasonText(msg, STR("The message can't be sent.")));
}

void mp_client::handle_mute_status(mp_server_message const &msg)
{
	m_muted = msg.muted;
	add_system_message(m_muted ? STR("An administrator has muted your account.") : STR("An administrator has unmuted your account."));
}

void mp_client::handle_role_status(mp_server_message const &msg)
{
	m_role = msg.role.empty() ? "driver" : msg.role;
	add_system_message(is_dispatcher() ? STR("You are a dispatcher now.") : STR("You are a driver now."));
}

void mp_client::handle_dispatcher_presence(mp_server_message const &msg)
{
	m_dispatcher_count = msg.dispatcher_count;
}

void mp_client::handle_admin_stop(mp_server_message const &msg)
{
	m_admin_stopped = msg.active;
	show_notice(m_admin_stopped ? STR("!! STOPPED BY THE ADMINISTRATOR !!") : STR("The administrator lets you go on."), 10.0f);
}

void mp_client::handle_dispatcher_event(mp_server_message const &msg)
{
	dispatcherChanges.Came({DispatcherChange::Kind::event, msg.event_name, 0, 0.0f, msg.seq});
}

void mp_client::handle_dispatcher_light(mp_server_message const &msg)
{
	dispatcherChanges.Came({DispatcherChange::Kind::light, msg.model, msg.index, msg.level, msg.seq});
}

// in the queue like the others, so that its number counts as run only after those before it
void mp_client::handle_dispatcher_ack(mp_server_message const &msg)
{
	dispatcherChanges.Came({DispatcherChange::Kind::answer, {}, 0, 0.0f, msg.seq});
}

void mp_client::handle_server_stopping(mp_server_message const &)
{
	busyText = STR("The server is stopping.");
	add_system_message(busyText);
}

remote_player *mp_client::player_with(std::string const &id, std::string const &login)
{
	if (id == m_player_id)
	{
		return nullptr;
	}
	auto it = m_remote_players.find(id);
	if (it == m_remote_players.end())
	{
		// one whose line was lost comes back under a new id, to the train which waits
		auto const lost = std::ranges::find_if(m_remote_players, [&login](auto const &entry) { return entry.second.leftFor.has_value() && entry.second.login == login; });
		if (lost != m_remote_players.end())
		{
			auto node = m_remote_players.extract(lost);
			node.key() = id;
			it = m_remote_players.insert(std::move(node)).position;
		}
	}
	if (it == m_remote_players.end())
	{
		if (m_remote_players.size() >= limits::players)
		{
			log_remote("Multiplayer: too many players, one more is left out", true);
			return nullptr;
		}
		it = m_remote_players.try_emplace(id).first;
	}
	it->second.id = id;
	it->second.leftFor.reset();
	return &it->second;
}

void mp_client::hold_player(remote_player &rp)
{
	if (rp.leftFor.has_value())
	{
		return;
	}
	rp.leftFor = 0.0;
	auto states = rp.target_state;
	for (auto &state : states)
	{
		state.vel = 0.0;
		state.horn = 0;
	}
	if (false == states.empty())
	{
		take_states(rp, std::move(states));
	}
}

void mp_client::forget_players()
{
	for (auto &[id, rp] : m_remote_players)
	{
		despawn_remote_consist(rp);
	}
	m_remote_players.clear();
}

void mp_client::forget_left_players(double const dt)
{
	double const longest = m_authenticated ? limits::leftPlayerSeconds : limits::lostLineSeconds;
	for (auto it = m_remote_players.begin(); it != m_remote_players.end();)
	{
		auto &rp = it->second;
		if (rp.leftFor.has_value())
		{
			*rp.leftFor += dt;
		}
		if (rp.leftFor.value_or(0.0) <= longest)
		{
			++it;
			continue;
		}
		despawn_remote_consist(rp);
		it = m_remote_players.erase(it);
	}
}

void mp_client::set_consist(remote_player &rp, std::vector<remote_vehicle_desc> const &consist)
{
	// another player has taken a vehicle of the train which waited: that one won't come back to it
	for (auto it = m_remote_players.begin(); it != m_remote_players.end();)
	{
		if (&it->second == &rp || false == it->second.leftFor.has_value() || false == share_vehicle(it->second.consist, consist))
		{
			++it;
			continue;
		}
		despawn_remote_consist(it->second);
		it = m_remote_players.erase(it);
	}
	rp.consist = consist;
	rp.statesMissing = false;
	rp.wanted.clear();
	rp.missing_vehicles.clear();
	if (consist.empty())
	{
		rp.consist_dirty = false;
		despawn_remote_consist(rp);
		return;
	}
	for (auto const &desc : consist)
	{
		if (vehicle_assets_exist(desc.basedir, desc.type_name))
		{
			rp.wanted.push_back(desc);
			continue;
		}
		rp.missing_vehicles.push_back(std::format("{}/{}", desc.basedir, desc.type_name));
		log_remote(std::format("Multiplayer: missing local vehicle {}/{} for player {}", desc.basedir, desc.type_name, rp.login));
	}
	rp.consist_dirty = true;
}

void mp_client::add_system_message(std::string text)
{
	chat_message cm;
	cm.login = "SYSTEM";
	cm.text = std::move(text);
	cm.is_system = true;
	append_chat_entry(m_chat_messages, std::move(cm), m_chat_scroll);
}

void mp_client::handle_radio(mp_server_message const &msg)
{
	// what a call sets off in the scenery happens in every game, whoever hears the call: it's so in the one of the player calling
	if (msg.type == "radio_call" && simulation::is_ready && radioEventLimit.Take())
	{
		simulation::Events.queue_receivers(msg.call == 1 ? radio_message::call1 : radio_message::call3, msg.pos);
	}
	if (is_player_muted(msg.login) || simulation::Train == nullptr || simulation::Train->Occupied() == nullptr || !simulation::Train->Occupied()->RadioPowered() ||
	    simulation::Train->RadioChannel() != msg.channel)
	{
		return;
	}
	double const distance = glm::distance(simulation::Train->Dynamic()->GetPosition(), msg.pos);
	if (msg.type == "radio_call")
	{
		hear_radio_call(msg, distance);
	}
	else if (msg.type == "radio_stop")
	{
		hear_radio_stop(msg, distance);
	}
	else
	{
		hear_radio_message(msg, distance);
	}
}

void mp_client::hear_radio_call(mp_server_message const &msg, double const distance)
{
	if (distance > RADIO_RANGE || !m_radioCallLimit.Take())
	{
		return;
	}
	std::string const sender = msg.login.empty() ? "?" : msg.login;
	ui::Transcripts().AddLine(FormatText(STRN("[Radio, channel {}] Call {} from {}"), msg.channel, msg.call, sender), 0.0, 6.0, false);
	if (simulation::Train->m_radiostop)
	{
		simulation::Train->m_radiostop->play(sound_flags::exclusive);
	}
}

void mp_client::hear_radio_stop(mp_server_message const &msg, double const distance)
{
	if (simulation::Train->RadioChannel() == 10 || distance > RADIO_STOP_RANGE || !m_radioStopLimit.Take())
	{
		return;
	}
	for (TDynamicObject *v : collect_local_consist())
	{
		v->RadioStop(msg.channel);
	}
}

void mp_client::hear_radio_message(mp_server_message const &msg, double const distance)
{
	if (distance > RADIO_RANGE || !m_radioMessageLimit.Take() || !sound_file_exists(msg.sound))
	{
		return;
	}
	// with the folder in front of it the name is looked for there only
	std::string const file = std::string(paths::sounds) + strip_sounds_prefix(msg.sound);
	if (!m_radioSounds.contains(file) && m_radioSounds.size() >= limits::radioSounds)
	{
		log_remote("Multiplayer: too many different radio messages, this one isn't played", true);
		return;
	}
	m_radioSounds.insert(file);
	// where the sender was, with no range of its own: the distance is checked above
	sound_source src(sound_placement::internal, 0.0f);
	src.offset(glm::vec3(msg.pos));
	src.deserialize(file, sound_type::single);
	simulation::Train->radio_message(&src, msg.channel);
}

void mp_client::handle_auth_ok(mp_server_message const &msg)
{
	if (msg.protocol != protocolVersion)
	{
		mp_server_message mismatch;
		mismatch.type = "auth_error";
		mismatch.code = "protocol_mismatch";
		handle_refusal(mismatch);
		drop_connection("another version of the protocol", 1002);
		return;
	}
	m_authenticated = true;
	m_admin_stopped = false;
	m_muted = msg.muted;
	m_role = msg.role.empty() ? "driver" : msg.role;
	m_dispatcher_count = msg.dispatcher_count;
	m_need_track_map = msg.need_track_map;
	m_track_map_sent = false;
	playerCollisions = msg.playerCollisions;
	retryDelay.Reset();
	busyText.clear();
	// from now on the token logs the player in again: the password isn't needed, so isn't kept
	wipe(Global.multiplayer.password);
	sessionToken = msg.token;
	if (roomEpoch != msg.epoch)
	{
		// the server began the room anew: its changes are numbered from the start
		roomEpoch = msg.epoch;
		dispatcherChanges.NewRoom();
	}
	playing = false;
	// the first ping goes out with the first frame of the simulation: until a message comes the server takes the scenery for still
	// loading, and sends the states of the others only once a second
	m_ping_timer = PING_INTERVAL;
	m_chat_messages.clear();
	m_player_id = msg.player_id;
	std::string const scenery_label = msg.scenery.empty() ? data_text_to_utf8(Global.SceneryFile) : msg.scenery;
	m_status_text = FormatText(STRN("Connected ({})"), scenery_label);

	add_system_message(playerCollisions ? STR("The trains of the players collide in this session.") : STR("The trains of the players don't collide in this session: they pass through each other."));
	if (is_unencrypted())
	{
		add_system_message(STR("The connection to this server isn't encrypted: others on the network can read your password and change what you see."));
	}

	log_remote(std::format("Multiplayer: authenticated as \"{}\" in scenery \"{}\"",
	    msg.login.empty() ? ensure_utf8(Global.multiplayer.login) : msg.login,
	    scenery_label));

	for (auto const &p : msg.players)
	{
		remote_player *rp = player_with(p.player_id, p.login);
		if (rp == nullptr)
		{
			continue;
		}
		rp->login = p.login;
		if (rp->consist != p.consist)
		{
			set_consist(*rp, p.consist);
		}
		if (!p.state.empty())
		{
			take_states(*rp, p.state);
		}
	}
	if (simulation::is_ready)
	{
		send_local_consist_if_changed();
		send_local_state();
	}
}

// only what the windows of the map can do: any other event of the scenery, or a light of any model, isn't the dispatcher's
void mp_client::run_dispatcher_change(DispatcherChange const &change)
{
	bool const light = change.kind == DispatcherChange::Kind::light;
	auto const name = light ? name_here(change.name, map_has_signal_model) : name_here(change.name, map_launches_event);
	command_relay relay;
	if (false == name.has_value())
	{
		log_remote(std::format("Multiplayer: dispatcher's {} \"{}\" isn't on the map, ignored", light ? "light" : "event", clean_text(change.name, limits::nameBytes)), true);
	}
	else if (light)
	{
		relay.post(user_command::setlight, static_cast<double>(change.index), change.level, GLFW_PRESS, 0, glm::vec3(0.0f), &*name);
	}
	else
	{
		relay.post(user_command::queueevent, 0.0, 0.0, GLFW_PRESS, 0, glm::vec3(0.0f), &*name);
	}
}

void mp_client::apply_dispatcher_changes()
{
	for (std::size_t applied = 0; applied < limits::dispatcherChangesPerFrame && dispatcherChanges.Waiting() > 0; ++applied)
	{
		if (auto const change = dispatcherChanges.Take(); change.has_value())
		{
			run_dispatcher_change(*change);
		}
	}
}

void mp_client::handle_player_state(mp_server_message const &msg)
{
	if (msg.player_id == m_player_id || msg.states.empty())
	{
		return;
	}
	auto it = m_remote_players.find(msg.player_id);
	if (it == m_remote_players.end())
	{
		return;
	}
	take_states(it->second, msg.states);
}

void mp_client::take_states(remote_player &rp, std::vector<remote_vehicle_state> states)
{
	if (rp.has_state)
	{
		// on from where they are drawn; one which wasn't drawn begins at its new state
		rp.prev_state = rp.rendered_state;
		rp.clock.StateCame();
	}
	else
	{
		rp.prev_state = states;
		rp.clock.Restart();
		rp.has_state = true;
	}
	rp.target_state = std::move(states);
	if (rp.statesMissing && std::ranges::all_of(rp.wanted, [&rp](remote_vehicle_desc const &desc) { return desc.type_name.empty() || find_state(rp.target_state, desc.name) != nullptr; }))
	{
		rp.statesMissing = false;
		rp.consist_dirty = true;
	}
}

void mp_client::send_auth()
{
	nlohmann::json msg{
	    {"type", "auth"},
	    {"protocol", protocolVersion},
	    {"login", ensure_utf8(Global.multiplayer.login)},
	    {"scenery", data_text_to_utf8(Global.SceneryFile)},
	    {"epoch", roomEpoch},
	    {"last_seq", dispatcherChanges.Last()}};
	if (sessionToken.empty())
	{
		msg["password"] = ensure_utf8(Global.multiplayer.password);
	}
	else
	{
		msg["token"] = sessionToken;
	}
	send(msg);
}

std::vector<TDynamicObject *> mp_client::collect_local_consist() const
{
	// a passenger's own train goes on being sent: left out for a while, it would jump for the server and the others
	TDynamicObject *lead = simulation::Train ? simulation::Train->Dynamic() : nullptr;
	if (!lead && !m_is_passenger && !Global.local_start_vehicle.empty() && Global.local_start_vehicle != "ghostview")
	{
		lead = simulation::Vehicles.find(Global.local_start_vehicle);
	}
	if (!lead)
	{
		return {};
	}

	// what is coupled to it, from its front to its rear. not what only stands near, least of all the train of another player: the
	// games would send each other's vehicles back and forth as their own
	std::vector<TDynamicObject *> consist = coupled_from(*lead, VehicleEnd::front);
	std::ranges::reverse(consist);
	consist.push_back(lead);
	for (TDynamicObject *v : coupled_from(*lead, VehicleEnd::rear))
	{
		if (std::ranges::find(consist, v) == consist.end())
		{
			consist.push_back(v);
		}
	}
	return consist;
}

// as every game of the session has them: by their order in the scenery, whatever was driven, hidden or made since
void mp_client::read_scenery_names()
{
	std::vector<SceneryVehicle> vehicles;
	auto const &all = simulation::Vehicles.sequence();
	for (std::size_t index = 0; index < all.size(); ++index)
	{
		if (TDynamicObject *v = all[index]; v != nullptr && false == v->is_remote_mp)
		{
			vehicles.push_back({v, sent_name(v->name()), simulation::Vehicles.order(index)});
		}
	}
	sceneryNames.Read(std::move(vehicles));
}

std::vector<std::string> mp_client::sent_names(std::vector<TDynamicObject *> const &consist)
{
	if (sceneryNames.Empty())
	{
		read_scenery_names();
	}
	std::vector<std::string> names;
	for (TDynamicObject const *v : consist)
	{
		auto name = sceneryNames.NameOf(v);
		if (name.empty())
		{
			// made in this game only: nobody else has one to stand for
			name = std::format("{}#{}-{}", sent_name(v->name()), m_player_id, names.size());
		}
		names.push_back(std::move(name));
	}
	return names;
}

void mp_client::send_local_consist_if_changed()
{
	auto const consist = collect_local_consist();
	if (consist.empty())
	{
		return;
	}

	std::vector<TDynamicObject const *> ptrs(consist.begin(), consist.end());
	if (ptrs == m_last_consist_ptrs)
	{
		return;
	}
	m_last_consist_ptrs = std::move(ptrs);
	// the server answers again if it still refuses some
	m_refusedVehicles.clear();

	if (consist.size() > limits::vehiclesPerConsist)
	{
		add_system_message(FormatText(STRN("Your train has more than {} vehicles: the other players don't see the rest of it."), limits::vehiclesPerConsist));
	}
	auto names = sent_names(consist);
	std::vector<remote_vehicle_desc> vehicles;
	for (std::size_t i = 0; i < std::min(consist.size(), limits::vehiclesPerConsist); ++i)
	{
		TDynamicObject const &v = *consist[i];
		vehicles.push_back({std::move(names[i]), ensure_utf8(v.mp_basedir), ensure_utf8(v.mp_skin), ensure_utf8(v.type_name()), v.iDirection == 0, v.GetLength()});
	}
	send({{"type", "consist"}, {"vehicles", wire::ConsistJson(vehicles)}});
}

void mp_client::send_local_state()
{
	auto const consist = collect_local_consist();
	if (consist.empty())
	{
		return;
	}
	auto names = sent_names(consist);
	std::vector<remote_vehicle_state> states;
	for (std::size_t i = 0; i < std::min(consist.size(), limits::vehiclesPerConsist); ++i)
	{
		states.push_back(state_of(*consist[i], std::move(names[i])));
	}
	send({{"type", "state"}, {"t", steady_milliseconds()}, {"vehicles", wire::StatesJson(states)}});
}

void mp_client::spawn_remote_consist(remote_player &rp)
{
	if (!rp.has_state || rp.target_state.empty() || rp.consist.empty())
	{
		return;
	}
	rp.consist_dirty = false;
	rp.statesMissing = false;
	rp.respawnDelay = 0.0;
	remember_scenery(rp);

	// the vehicles of the consist before: those of the same kind stand in again where they are
	std::vector<TDynamicObject *> previous = std::move(rp.vehicles);
	previous.insert(previous.end(), rp.leaving.begin(), rp.leaving.end());
	rp.leaving.clear();
	rp.vehicles.clear();
	rp.vehicle_names.clear();
	rp.placing.clear();
	rp.rendered_state.clear();
	for (remote_vehicle_desc &desc : rp.wanted)
	{
		if (desc.type_name.empty())
		{
			continue; // given up
		}
		remote_vehicle_state const *st = find_state(rp.target_state, desc.name);
		if (st == nullptr)
		{
			// the states which came are those of the consist before: it's made with the next ones
			rp.statesMissing = true;
			continue;
		}
		TDynamicObject *vehicle = take_remote_vehicle(rp, previous, desc, *st);
		if (vehicle == nullptr)
		{
			continue;
		}
		rp.vehicles.push_back(vehicle);
		rp.vehicle_names.push_back(desc.name);
		rp.placing.emplace_back();
		vehicle->set_remote_transform(st->pos, st->front, st->up, st->left);
		place_remote_vehicle(*vehicle, *st, st->pos, st->front, rp.placing.back(), rp.searchLimit);
	}
	// the vehicles of this scenery the player drives go once their stand-ins are on the tracks, and the stand-ins left over
	// after that: the sections they leave don't show free in between
	if (rp.consist_dirty || rp.statesMissing)
	{
		// not all are made yet, it goes on in the next frame, or once the states are here
		rp.leaving = std::move(previous);
		return;
	}
	hide_claimed_scenery(rp, previous);
	for (TDynamicObject *v : previous)
	{
		rp.motion.erase(v);
		rp.trackEvents.erase(v);
		park_remote_vehicle(v);
	}
}

void mp_client::give_up_vehicle(remote_player &rp, remote_vehicle_desc &desc) const
{
	rp.missing_vehicles.push_back(std::format("{}/{}", desc.basedir, desc.type_name));
	desc.type_name.clear();
}

TDynamicObject *mp_client::take_remote_vehicle(remote_player &rp, std::vector<TDynamicObject *> &previous, remote_vehicle_desc &desc, remote_vehicle_state const &st)
{
	auto const kind = [&desc](TDynamicObject const *v) { return v != nullptr && same_kind(*v, desc); };
	if (auto const it = std::ranges::find_if(previous, kind); it != previous.end())
	{
		TDynamicObject *vehicle = *it;
		previous.erase(it);
		return vehicle;
	}
	// one taken off the tracks before, hidden until it's placed
	if (auto const it = std::ranges::find_if(m_vehiclePool, kind); it != m_vehiclePool.end())
	{
		TDynamicObject *vehicle = *it;
		m_vehiclePool.erase(it);
		return vehicle;
	}
	if (!rp.vehicleLimit.Ready() || !m_vehicleLimit.Ready())
	{
		// one after another over the frames, the loading of a whole train at once would stop the game
		rp.consist_dirty = true;
		return nullptr;
	}
	auto places = AxleTracks{}.Find(st, 0.0, rp.searchLimit);
	if (!places && rp.searchLimit.Take())
	{
		places = NearestPlaces(st.pos, st.front, 0.0);
	}
	if (!places)
	{
		// no track here yet: tried again later, the player may come closer
		rp.respawnDelay = RESPAWN_DELAY;
		return nullptr;
	}
	if (m_vehicleBudget.Spent(rp.login))
	{
		if (!rp.budgetTold)
		{
			rp.budgetTold = true;
			add_system_message(FormatText(STRN("Too many vehicles were made for other players in this session, new ones of {} aren't shown."), rp.login));
		}
		give_up_vehicle(rp, desc);
		return nullptr;
	}
	rp.vehicleLimit.Take();
	m_vehicleLimit.Take();
	m_vehicleBudget.Count(rp.login);
	// made on the track of its front axle, then put where it is (place_remote_vehicle())
	TTrack *track = (*places)[0].track;
	double const half_length = 0.5 * (desc.length > 0.0 ? desc.length : 20.0);
	auto *vehicle = new TDynamicObject();
	vehicle->is_remote_mp = true; // before Init(), which puts it on the track without moving along the tracks then
	std::string const unique_name = std::format("mp_{}", ++m_spawnedCount);
	double const len = vehicle->Init(
	    unique_name,
	    desc.basedir,
	    desc.skin,
	    desc.type_name,
	    track,
	    (*places)[0].distance + half_length,
	    "",
	    0.0,
	    rp.login,
	    0.0f,
	    "",
	    desc.reversed,
	    "");
	if (len == 0.0)
	{
		vehicle->LiftAxles();
		delete vehicle;
		give_up_vehicle(rp, desc);
		return nullptr;
	}
	vehicle->SetCollides(false);
	simulation::Vehicles.insert(vehicle);
	if (vehicle->CarriesHeadlights())
	{
		simulation::Lights.insert(vehicle);
	}
	return vehicle;
}

void mp_client::park_remote_vehicle(TDynamicObject *v)
{
	if (v == nullptr)
	{
		return;
	}
	if (m_passenger_vehicle == v)
	{
		// the player is a passenger of nothing until the driver mode takes the camera off the vehicle, which may be another player's by then
		m_passenger_vehicle = nullptr;
	}
	v->stop_remote_sounds();
	v->Hide();
	v->SetCollides(false);
	m_vehiclePool.push_back(v);
}

void mp_client::remember_scenery(remote_player &rp) const
{
	if (false == rp.leftScenery.empty())
	{
		return; // the consist is being made, over several frames
	}
	for (std::size_t i = 0; i < rp.vehicles.size(); ++i)
	{
		TDynamicObject const *standIn = rp.vehicles[i];
		TDynamicObject *v = sceneryNames.Find(rp.vehicle_names[i]);
		if (standIn != nullptr && false == standIn->IsHidden() && std::ranges::find(rp.shadowed_scenery, v) != rp.shadowed_scenery.end())
		{
			rp.leftScenery.push_back({v, standIn->AxlePlaces(), standIn->GetPosition(), standIn->VectorFront()});
		}
	}
}

// the vehicles of this scenery the player drives, to be hidden or hidden already
std::vector<TDynamicObject *> mp_client::claimed_scenery(remote_player const &rp)
{
	if (sceneryNames.Empty())
	{
		read_scenery_names();
	}
	auto const local_consist = collect_local_consist();
	auto const shadowed = [&rp](TDynamicObject const *v) { return std::ranges::find(rp.shadowed_scenery, v) != rp.shadowed_scenery.end(); };
	std::vector<TDynamicObject *> claimed;
	std::vector<TDynamicObject *> seen;
	int trains = 0;
	for (auto const &desc : rp.consist)
	{
		TDynamicObject *v = sceneryNames.Find(desc.name);
		if (v == nullptr || std::ranges::find(local_consist, v) != local_consist.end())
		{
			continue;
		}
		if (false == v->bEnabled && false == v->IsHidden())
		{
			continue; // gone from this scenery for good, through a portal say
		}
		if (shadowed(v))
		{
			claimed.push_back(v);
			continue;
		}
		if (v->IsHidden() && std::ranges::find(waitingScenery, v, &ReturningVehicle::vehicle) == waitingScenery.end())
		{
			continue; // for another player
		}
		if (std::ranges::find(seen, v) == seen.end())
		{
			auto const train = coupled_consist(v);
			seen.insert(seen.end(), train.begin(), train.end());
			++trains;
		}
		claimed.push_back(v);
	}
	// a player drives one train, put together of a few at most: nobody can make every train of the scenery vanish by naming them
	if (trains > limits::claimedTrains)
	{
		log_remote(std::format("Multiplayer: player {} drives vehicles of too many trains of the scenery; no more are hidden", rp.login), true);
		std::erase_if(claimed, [&shadowed](TDynamicObject const *v) { return false == shadowed(v); });
	}
	return claimed;
}

void mp_client::hide_claimed_scenery(remote_player &rp, std::vector<TDynamicObject *> const &leaving)
{
	auto const claimed = claimed_scenery(rp);
	auto const isClaimed = [&claimed](TDynamicObject const *v) { return std::ranges::find(claimed, v) != claimed.end(); };
	// those no longer driven stay where the player left them
	auto const left = std::exchange(rp.leftScenery, {});
	std::vector<ReturningVehicle> returned;
	for (TDynamicObject *v : rp.shadowed_scenery)
	{
		if (isClaimed(v))
		{
			continue;
		}
		auto const place = std::ranges::find(left, v, &ReturningVehicle::vehicle);
		returned.push_back(place != left.end() ? *place : ReturningVehicle{v, std::nullopt, v->GetPosition(), v->VectorFront()});
	}
	rp.shadowed_scenery = claimed;
	std::erase_if(waitingScenery, [&isClaimed](ReturningVehicle const &back) { return isClaimed(back.vehicle); });
	for (TDynamicObject *v : claimed)
	{
		if (v->IsHidden())
		{
			continue;
		}
		// uncoupled from what stays, which would otherwise go with it
		for (auto const end : {VehicleEnd::front, VehicleEnd::rear})
		{
			if (TDynamicObject *next = coupled_at(*v, end); next != nullptr && false == isClaimed(next))
			{
				cutCouplings.Cut(*v, end);
				check_drivers({next});
			}
		}
		v->stop_remote_sounds();
		v->Hide();
	}
	show_scenery(returned, leaving);
}

void mp_client::show_scenery(std::vector<ReturningVehicle> const &vehicles, std::vector<TDynamicObject *> const &leaving)
{
	if (vehicles.empty())
	{
		return;
	}
	std::vector<TDynamicObject *> blocked;
	for (auto const &back : vehicles)
	{
		if (place_taken(back, leaving))
		{
			blocked.push_back(back.vehicle);
		}
	}
	// those coupled together come back together
	std::vector<TDynamicObject *> shown;
	std::vector<ReturningVehicle> waiting;
	for (auto const &back : vehicles)
	{
		auto const train = coupled_consist(back.vehicle);
		if (std::ranges::any_of(train, [&blocked](TDynamicObject const *v) { return std::ranges::find(blocked, v) != blocked.end(); }))
		{
			waiting.push_back(back);
			continue;
		}
		// but not with those a player still drives
		for (auto const end : {VehicleEnd::front, VehicleEnd::rear})
		{
			if (TDynamicObject const *next = coupled_at(*back.vehicle, end); next != nullptr && next->IsHidden() && std::ranges::find(vehicles, next, &ReturningVehicle::vehicle) == vehicles.end())
			{
				cutCouplings.Cut(*back.vehicle, end);
			}
		}
		if (back.places ? back.vehicle->ShowAt(*back.places) : back.vehicle->Show())
		{
			shown.push_back(back.vehicle);
		}
	}
	waitingScenery.insert(waitingScenery.end(), waiting.begin(), waiting.end());
	auto changed = cutCouplings.Restore();
	changed.insert(changed.end(), shown.begin(), shown.end());
	check_drivers(changed);
}

void mp_client::despawn_remote_consist(remote_player &rp)
{
	for (auto const *vehicles : {&rp.vehicles, &rp.leaving})
	{
		for (TDynamicObject *v : *vehicles)
		{
			park_remote_vehicle(v);
		}
	}
	rp.vehicles.clear();
	rp.leaving.clear();
	rp.motion.clear();
	rp.trackEvents.clear();
	rp.vehicle_names.clear();
	rp.placing.clear();

	std::vector<ReturningVehicle> home;
	for (TDynamicObject *v : std::exchange(rp.shadowed_scenery, {}))
	{
		home.push_back({v, std::nullopt, v->GetPosition(), v->VectorFront()});
	}
	rp.leftScenery.clear();
	show_scenery(home);
}

void mp_client::update_remote_players(double dt)
{
	if (!simulation::is_ready)
	{
		return;
	}
	forget_left_players(dt);
	for (auto &[id, rp] : m_remote_players)
	{
		update_remote_player(rp, dt);
	}
	waitingSceneryTimer += dt;
	if (waitingSceneryTimer >= SCENERY_RETRY)
	{
		waitingSceneryTimer = 0.0;
		show_scenery(std::exchange(waitingScenery, {}));
	}
}

void mp_client::update_remote_player(remote_player &rp, double dt)
{
	if (!rp.has_state || rp.consist.empty())
	{
		return;
	}
	rp.vehicleLimit.Refill(dt);
	rp.searchLimit.Refill(dt);
	if (rp.respawnDelay > 0.0)
	{
		rp.respawnDelay -= dt;
		if (rp.respawnDelay <= 0.0)
		{
			rp.consist_dirty = true;
		}
	}
	if (rp.consist_dirty)
	{
		spawn_remote_consist(rp);
	}
	if (rp.vehicles.empty())
	{
		return;
	}

	rp.clock.Advance(dt);
	rp.rendered_state.resize(rp.vehicles.size());
	for (std::size_t i = 0; i < rp.vehicles.size(); ++i)
	{
		move_remote_vehicle(rp, i, dt);
	}
}

void mp_client::move_remote_vehicle(remote_player &rp, std::size_t const index, double const dt)
{
	TDynamicObject *v = rp.vehicles[index];
	remote_vehicle_state const *dst = find_state(rp.target_state, rp.vehicle_names[index]);
	if (v == nullptr || dst == nullptr)
	{
		return;
	}
	remote_vehicle_state const *src = find_state(rp.prev_state, rp.vehicle_names[index]);
	auto drawn = DrawnState(src != nullptr ? *src : *dst, *dst, rp.clock);
	v->set_remote_transform(drawn.pos, drawn.front, drawn.up, drawn.left);
	bool const on_track = place_remote_vehicle(*v, *dst, drawn.pos, drawn.front, rp.placing[index], rp.searchLimit);
	glm::dvec3 const position = drawn.pos;
	rp.rendered_state[index] = std::move(drawn);
	MotionCheck &motion = rp.motion[v];
	if (v->IsHidden())
	{
		motion.Reset();
		return;
	}
	motion.Moved(position, dst->vel / 3.6, dt, on_track);
	if (rp.leftFor.has_value())
	{
		// it waits for its player: the others may have to go through
		motion.Reset();
	}
	update_collisions(*v, motion);
	v->apply_remote_state(*dst);
	v->update_remote(dt);
	if (on_track && false == rp.leftFor.has_value())
	{
		rp.trackEvents[v].Placed(*v, dst->vel / 3.6, dst->driver);
	}
}

// where the server has the players' trains collide, one takes part only while it moves as a vehicle does, and from a place where
// nothing stands: one which appears in the player's train or jumps into it would throw the train off the track
void mp_client::update_collisions(TDynamicObject &v, MotionCheck &motion) const
{
	if (!playerCollisions || !motion.Steady())
	{
		v.SetCollides(false);
	}
	else if (!v.Collides())
	{
		if (runs_into_local(v))
		{
			motion.Postpone();
		}
		else
		{
			v.SetCollides(true);
		}
	}
}

std::vector<remote_player_summary> mp_client::remote_players_summary() const
{
	std::vector<remote_player_summary> out;
	out.reserve(m_remote_players.size());
	for (auto const &[id, rp] : m_remote_players)
	{
		remote_player_summary s;
		s.login = rp.login;
		s.missing_vehicles = rp.missing_vehicles;
		for (size_t i = 0; i < rp.consist.size(); ++i)
		{
			if (i > 0)
			{
				s.consist_label += " + ";
			}
			s.consist_label += rp.consist[i].type_name;
		}
		if (!rp.vehicles.empty() && rp.vehicles[0] != nullptr)
		{
			s.position = rp.vehicles[0]->GetPosition();
			s.has_position = true;
			if (rp.vehicles[0]->physics != nullptr)
			{
				s.speed_kmh = rp.vehicles[0]->physics->Vel;
			}
		}
		else if (rp.has_state && !rp.target_state.empty())
		{
			s.position = rp.target_state[0].pos;
			s.speed_kmh = rp.target_state[0].vel;
			s.has_position = true;
		}
		out.push_back(std::move(s));
	}
	std::ranges::sort(out, [](remote_player_summary const &a, remote_player_summary const &b) {
		return a.login < b.login;
	});
	return out;
}

void mp_client::send_chat(std::string const &text)
{
	if (!m_authenticated || !m_ws.is_connected() || m_muted)
	{
		return;
	}
	std::string const clean = clean_text(text, 300);
	if (clean.empty())
	{
		return;
	}
	nlohmann::json msg{
	    {"type", "chat"},
	    {"text", clean}};
	send(msg);
}

bool mp_client::consume_chat_scroll() noexcept
{
	bool const v = m_chat_scroll;
	m_chat_scroll = false;
	return v;
}

void mp_client::mute_player(std::string const &login, bool const mute)
{
	if (mute)
	{
		mutedLogins.insert(login);
	}
	else
	{
		mutedLogins.erase(login);
	}
}

bool mp_client::is_player_muted(std::string const &login) const
{
	return mutedLogins.contains(login);
}

bool mp_client::RefuseMove()
{
	if (!m_running || m_rejected)
	{
		return false;
	}
	show_notice(STR("The train can't be moved by hand in a multiplayer session: the server would take it for cheating."), 5.0f);
	return true;
}

bool mp_client::RefuseSave()
{
	if (!Global.multiplayer.enabled)
	{
		return false;
	}
	show_notice(STR("The game can't be saved in a multiplayer session: the trains of the other players would be missing in it."), 5.0f);
	return true;
}

bool mp_client::RefuseSignalChange()
{
	if (!m_running || m_rejected)
	{
		return false;
	}
	if (is_dispatcher() && !(m_authenticated && m_ws.is_connected()))
	{
		show_notice(STR("There is no connection to the server: the switches and signals can't be changed until it's back."), 5.0f);
		return true;
	}
	return has_dispatchers() && !is_dispatcher();
}

void mp_client::set_passenger_mode(bool passenger, TDynamicObject *target)
{
	m_is_passenger = passenger;
	m_passenger_vehicle = passenger ? target : nullptr;
}

bool mp_client::is_vehicle_driven_by_remote(TDynamicObject const *v) const
{
	if (!v)
	{
		return false;
	}
	if (v->is_remote_mp)
	{
		return true;
	}
	// those hidden for the player, not all that the player names: nobody can lock the vehicles of the scenery by naming them
	return std::ranges::any_of(m_remote_players, [v](auto const &entry) { return std::ranges::find(entry.second.shadowed_scenery, v) != entry.second.shadowed_scenery.end(); });
}

bool mp_client::is_local_vehicle(TDynamicObject const *v) const
{
	if (v == nullptr || !m_authenticated)
	{
		return false;
	}
	auto const consist = collect_local_consist();
	return std::ranges::find(consist, v) != consist.end();
}

void mp_client::send_dispatcher_event(std::string const &event_name)
{
	if (!m_authenticated || !m_ws.is_connected() || !is_dispatcher() || event_name.empty())
	{
		return;
	}
	auto name = data_text_to_utf8(event_name);
	send({{"type", "dispatcher_event"}, {"event", name}});
	dispatcherChanges.Sent({DispatcherChange::Kind::event, std::move(name)});
}

void mp_client::send_dispatcher_light(std::string const &model_name, int index, float level)
{
	if (!m_authenticated || !m_ws.is_connected() || !is_dispatcher() || model_name.empty())
	{
		return;
	}
	auto name = data_text_to_utf8(model_name);
	send({{"type", "dispatcher_light"}, {"model", name}, {"index", index}, {"level", level}});
	dispatcherChanges.Sent({DispatcherChange::Kind::light, std::move(name), index, level});
}

void mp_client::send_radio_call(int call_num, int channel, glm::dvec3 const &pos)
{
	if (!m_authenticated || !m_ws.is_connected())
	{
		return;
	}
	nlohmann::json msg{{"type", "radio_call"}, {"call", call_num}, {"channel", channel}, {"pos", {pos.x, pos.y, pos.z}}};
	send(msg);
}

void mp_client::send_radio_stop(int channel, glm::dvec3 const &pos)
{
	if (!m_authenticated || !m_ws.is_connected())
	{
		return;
	}
	nlohmann::json msg{{"type", "radio_stop"}, {"channel", channel}, {"pos", {pos.x, pos.y, pos.z}}};
	send(msg);
}

void mp_client::send_radio_msg(std::string const &sound_name, int channel, glm::dvec3 const &pos)
{
	if (!m_authenticated || !m_ws.is_connected() || sound_name.empty())
	{
		return;
	}
	nlohmann::json msg{{"type", "radio_msg"}, {"sound", ensure_utf8(sound_name)}, {"channel", channel}, {"pos", {pos.x, pos.y, pos.z}}};
	send(msg);
}

void mp_client::send_track_map_if_needed()
{
	if (!m_need_track_map || m_track_map_sent || !m_authenticated || !m_ws.is_connected())
	{
		return;
	}
	m_track_map_sent = true;
	constexpr std::size_t mapSegments = 45'000;
	constexpr std::size_t chunkSegments = 1500;
	auto const rounded = [](double const value) { return std::round(value * 10.0) / 10.0; };
	std::vector<nlohmann::json> chunks(1, nlohmann::json::array());
	std::size_t count = 0;
	for (TTrack const *t : simulation::Paths.sequence())
	{
		auto const segment = t != nullptr && (t->iCategoryFlag & 0x100) == 0 ? t->CurrentSegment() : nullptr;
		if (segment == nullptr || count >= mapSegments)
		{
			continue;
		}
		if (chunks.back().size() >= chunkSegments)
		{
			chunks.emplace_back(nlohmann::json::array());
		}
		glm::dvec3 const from = segment->FastGetPoint_0();
		glm::dvec3 const to = segment->FastGetPoint_1();
		chunks.back().push_back({rounded(from.x), rounded(from.z), rounded(to.x), rounded(to.z)});
		++count;
	}
	for (std::size_t index = 0; index < chunks.size(); ++index)
	{
		send({{"type", "track_map_chunk"}, {"chunk", index}, {"total", chunks.size()}, {"segments", std::move(chunks[index])}});
	}
}

} // namespace network
