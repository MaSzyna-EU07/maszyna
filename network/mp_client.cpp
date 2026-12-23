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
#include <nlohmann/json.hpp>
#include "scene/scene.h"
#include "simulation/simulation.h"
#include "utilities/Globals.h"
#include "utilities/Logs.h"
#include "utilities/translation.h"
#include "application/uitranscripts.h"
#include "input/command.h"
#include "vehicle/Driver.h"
#include "vehicle/DynObj.h"
#include "vehicle/Train.h"
#include "physics/vehicle.h"
#include "model/AnimModel.h"
#include "widgets/map_objects.h"
#include "world/Track.h"

namespace network
{

namespace
{

constexpr double SEND_INTERVAL = 0.05; // 20 Hz
constexpr double PING_INTERVAL = 10.0;
constexpr double RECONNECT_INTERVAL = 5.0;

std::string dump_json_safe(nlohmann::json const &j)
{
	return j.dump(-1, ' ', false, nlohmann::json::error_handler_t::replace);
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
// how far from it the track may be: farther, the vehicle would occupy a section it isn't drawn at
constexpr double TRACK_SEARCH_REACH = 25.0;
// how soon a consist with a vehicle which found no track is spawned again
constexpr double RESPAWN_DELAY = 5.0;
// the reach of a Radio-Stop, as basic_region::RadioStop() has it
constexpr double RADIO_STOP_RANGE = 2000.0;

// a track of the scenery a vehicle can stand on, by its name
TTrack *named_track(std::string_view name)
{
	if (name.empty())
	{
		return nullptr;
	}
	TTrack *track = simulation::Paths.find(std::string(name));
	return (track != nullptr && (track->iCategoryFlag & 0x100) == 0) ? track : nullptr;
}

// the places of the axles as the player sent them, none if they weren't sent, a track isn't in this scenery, or they are elsewhere
// than the vehicle: nobody occupies a section with a train drawn at another place
std::optional<std::array<AxlePlace, 2>> sent_places(remote_vehicle_state const &st)
{
	if (st.axles.size() != 2)
	{
		return std::nullopt;
	}
	std::array<AxlePlace, 2> places;
	for (std::size_t i = 0; i < places.size(); ++i)
	{
		places[i].track = named_track(st.axles[i].track);
		if (places[i].track == nullptr)
		{
			return std::nullopt;
		}
		places[i].path = st.axles[i].path;
		places[i].distance = st.axles[i].distance;
		places[i].direction = st.axles[i].direction;
	}
	if (TDynamicObject::FitOf(places, st.pos, st.front) == TDynamicObject::PlacesFit::elsewhere)
	{
		return std::nullopt;
	}
	return places;
}

struct TrackPoint
{
	TTrack *track{nullptr};
	double along{0.0}; // the place on its path, 0..1
	double distance2{std::numeric_limits<double>::max()};
};

// the point of the tracks of the cell nearest to the position
void nearest_in_cell(scene::basic_cell const &cell, glm::dvec3 const &pos, TrackPoint &nearest)
{
	for (TTrack *track : cell.m_paths)
	{
		if (track == nullptr || (track->iCategoryFlag & 0x100) != 0 || track->eType == tt_Cross)
		{
			continue;
		}
		auto const segment = track->CurrentSegment();
		if (!segment)
		{
			continue;
		}
		double const along = segment->find_nearest_point(pos);
		glm::dvec3 const diff = glm::dvec3(segment->FastGetPoint(along)) - pos;
		if (double const distance2 = glm::dot(diff, diff); distance2 < nearest.distance2)
		{
			nearest = {track, along, distance2};
		}
	}
}

// the places of the axles of a vehicle sent without them: on the track nearest to the position, in its cell and those around it.
// none outside the region or with no track near
std::optional<std::array<AxlePlace, 2>> searched_places(glm::dvec3 const &pos, glm::dvec3 const &front, double const half_axle)
{
	if (simulation::Region == nullptr || !is_finite_vec3(pos) || !simulation::Region->point_inside(pos))
	{
		return std::nullopt;
	}
	auto &section = simulation::Region->section(pos);
	TrackPoint nearest;
	for (int row = -1; row <= 1; ++row)
	{
		for (int column = -1; column <= 1; ++column)
		{
			nearest_in_cell(section.cell(pos, glm::ivec2(column, row)), pos, nearest);
		}
	}
	if (nearest.track == nullptr || nearest.distance2 > TRACK_SEARCH_REACH * TRACK_SEARCH_REACH)
	{
		return std::nullopt;
	}
	auto const segment = nearest.track->CurrentSegment();
	glm::dvec3 const ahead = glm::dvec3(segment->FastGetPoint(std::min(1.0, nearest.along + 0.01))) - glm::dvec3(segment->FastGetPoint(std::max(0.0, nearest.along - 0.01)));
	double const direction = glm::dot(ahead, front) < 0.0 ? -1.0 : 1.0;
	int path = 0;
	if (nearest.track->eType == tt_Switch && nearest.track->SwitchExtension != nullptr && segment == nearest.track->SwitchExtension->Segments[1])
	{
		path = 1;
	}
	double const distance = nearest.along * segment->GetLength();
	std::array<AxlePlace, 2> places;
	places[0] = {nearest.track, path, distance + direction * half_axle, direction, 0, 0};
	places[1] = {nearest.track, path, distance - direction * half_axle, direction, 0, 0};
	return places;
}

// puts the remote vehicle on the tracks where its axles are, hides it where they can't be put. returns: whether it stands on the
// tracks where its body is, by the places of the axles its player sent
bool place_remote_vehicle(TDynamicObject &v, remote_vehicle_state const &st, glm::dvec3 const &pos, glm::dvec3 const &front, glm::dvec3 &searched_at, RateLimit &search_limit)
{
	auto places = sent_places(st);
	bool const sent = places.has_value();
	if (!places)
	{
		// sent without its axles, or with false ones: the track nearby is looked for only once the vehicle moved far
		if (glm::distance(pos, searched_at) < TRACK_SEARCH_DISTANCE)
		{
			return false;
		}
		if (search_limit.Take())
		{
			searched_at = pos;
			places = searched_places(pos, front, v.fAxleDist * 0.5);
		}
	}
	if (!places)
	{
		v.stop_remote_sounds();
		v.Hide();
		return false;
	}
	if (v.IsHidden() ? !v.ShowAt(*places) : !v.PlaceAxles(*places))
	{
		v.stop_remote_sounds();
		v.Hide();
		return false;
	}
	if (sent)
	{
		// moved from where the track was looked for: when the axles stop coming, it's looked for at once
		searched_at = glm::dvec3{std::numeric_limits<double>::infinity()};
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

// the axles of a vehicle of the player for the others, none where they can't be named
nlohmann::json axles_json(TDynamicObject const &v)
{
	nlohmann::json axles = nlohmann::json::array();
	for (AxlePlace const &place : v.AxlePlaces())
	{
		if (place.track == nullptr || place.track->name().empty() || place.track->name() == "none" || place.path < 0 || place.path > 7 ||
		    place.distance < 0.0 || place.distance > 100000.0)
		{
			return nullptr;
		}
		axles.push_back({{"track", ensure_utf8(place.track->name())}, {"path", place.path}, {"dist", place.distance}, {"dir", place.direction < 0.0 ? -1 : 1}});
	}
	return axles;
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

remote_vehicle_state const *find_state_for_vehicle(
    std::vector<remote_vehicle_state> const &states,
    std::string_view veh_name,
    size_t fallback_idx)
{
	if (!veh_name.empty())
	{
		for (auto const &st : states)
		{
			if (st.name == veh_name)
			{
				return &st;
			}
		}
	}
	if (fallback_idx < states.size())
	{
		return &states[fallback_idx];
	}
	return nullptr;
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
	m_dispatcherQueue.clear();
	m_lastAppliedSeq = 0;
	m_refusedVehicles.clear();
	m_reconnect_timer = 0.0;
	m_send_timer = 0.0;
	m_ping_timer = 0.0;
	m_last_consist_ptrs.clear();
	m_vehicleBudget = {};
	m_radioSounds.clear();

	if (Global.multiplayer.password.empty())
	{
		m_waiting_password = true;
		m_status_text = "Wymagane haslo...";
		WriteLog("Multiplayer: waiting for in-game password entry");
		return;
	}
	m_waiting_password = false;
	connect_ws();
}

void mp_client::connect_ws()
{
	m_status_text = std::format("Laczenie z {}:{}...", Global.multiplayer.host, Global.multiplayer.port);
	WriteLog(std::format("Multiplayer: connecting to {}://{}:{} as \"{}\" on scenery \"{}\"",
	    Global.multiplayer.use_tls ? "wss" : "ws",
	    Global.multiplayer.host,
	    Global.multiplayer.port,
	    ensure_utf8(Global.multiplayer.login),
	    ensure_utf8(Global.SceneryFile)));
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
		ui::Transcripts.AddLine(text, 0.0, seconds, false);
	}
}

void mp_client::submit_password(std::string password)
{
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
	for (auto &[id, rp] : m_remote_players)
	{
		despawn_remote_consist(rp);
	}
	m_remote_players.clear();
	m_dispatcherQueue.clear();
	m_refusedVehicles.clear();
	m_ws.disconnect();
	m_running = false;
	m_authenticated = false;
	m_waiting_password = false;
	m_admin_stopped = false;
	m_is_passenger = false;
	m_passenger_vehicle = nullptr;
	m_status_text = "Rozlaczono";
	m_last_consist_ptrs.clear();
}

void mp_client::update(double dt)
{
	if (!m_running || !Global.multiplayer.enabled)
	{
		return;
	}

	for (RateLimit *limit : {&m_logLimit, &m_noticeLimit, &m_vehicleLimit, &m_radioCallLimit, &m_radioMessageLimit, &m_radioStopLimit})
	{
		limit->Refill(dt);
	}

	auto const events = m_ws.poll_events(limits::bytesPerFrame);
	for (auto const &ev : events)
	{
		handle_ws_event(ev);
		if (m_dispatcherQueue.size() > limits::dispatcherChanges)
		{
			// one left out would leave the switches here other than the dispatcher's: all are asked for again, the server sends
			// those after the last one run here
			m_dispatcherQueue.clear();
			m_ws.disconnect();
			handle_ws_event({ws_event::kind_t::disconnected, "too many changes of the dispatcher waiting", 1008});
			break;
		}
	}

	if (!m_ws.is_connected() && !m_rejected && !m_waiting_password)
	{
		m_reconnect_timer += dt;
		if (m_reconnect_timer >= RECONNECT_INTERVAL)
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

		if (m_admin_stopped && simulation::Train != nullptr && simulation::Train->Occupied() != nullptr)
		{
			simulation::Train->Occupied()->BrakeLevelSet(5.0);
			while (simulation::Train->Occupied()->DirActive < 0 && simulation::Train->Occupied()->DirectionForward()) {}
			while (simulation::Train->Occupied()->DirActive > 0 && simulation::Train->Occupied()->DirectionBackward()) {}
		}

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
			auto const now_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
			    std::chrono::steady_clock::now().time_since_epoch()).count();
			nlohmann::json ping_msg{{"type", "ping"}, {"t", now_ms}};
			m_ws.send_text(dump_json_safe(ping_msg));
		}
	}

	update_remote_players(dt);
}

void mp_client::handle_ws_event(ws_event const &ev)
{
	if (ev.kind == ws_event::kind_t::connected)
	{
		m_status_text = "Autoryzacja...";
		WriteLog("Multiplayer: WebSocket connected, authenticating...");
		send_auth();
	}
	else if (ev.kind == ws_event::kind_t::message)
	{
		handle_json_message(ev.text);
	}
	else if (ev.kind == ws_event::kind_t::disconnected)
	{
		std::string const reason = clean_text(ev.text, limits::textBytes);
		m_authenticated = false;
		m_admin_stopped = false;
		m_last_consist_ptrs.clear();
		for (auto &[id, rp] : m_remote_players)
		{
			despawn_remote_consist(rp);
		}
		m_remote_players.clear();

		// refused by the server, or wss:// in a build without TLS (1015): connecting again won't help
		if (ev.close_code == 4001 || ev.close_code == 4002 || ev.close_code == 4003 || ev.close_code == 1015)
		{
			m_rejected = true;
			m_status_text = std::format("Odrzucono ({}): {}", ev.close_code, reason.empty() ? "brak dostepu" : reason);
			ErrorLog(std::format("Multiplayer disconnected (code {}): {}", ev.close_code, reason));
		}
		else
		{
			m_status_text = std::format("Rozlaczono: {}", reason.empty() ? "brak polaczenia" : reason);
			WriteLog(std::format("Multiplayer disconnected ({}): {}", ev.close_code, reason));
		}
	}
}

void mp_client::handle_json_message(std::string const &text)
{
	auto const parsed = parse_server_message(text);
	if (!parsed.has_value())
	{
		return;
	}
	mp_server_message const &msg = *parsed;

	if (msg.type == "auth_ok")
	{
		handle_auth_ok(msg);
	}
	else if (msg.type == "auth_error" || msg.type == "kicked")
	{
		if (!m_authenticated && msg.type == "auth_error")
		{
			// not kept for another try, the player is asked for it again
			Global.multiplayer.password.clear();
		}
		m_rejected = true;
		m_authenticated = false;
		m_admin_stopped = false;
		std::string const reason = msg.reason.empty() ? "disconnected" : msg.reason;
		m_status_text = std::format("Blad: {}", reason);
		log_remote(std::format("Multiplayer {}: {}", msg.type, reason), true);
	}
	else if (msg.type == "consist_rejected")
	{
		std::string const reason = msg.reason.empty() ? "Wybrany pojazd jest juz zajety przez innego gracza." : msg.reason;
		show_notice(std::format("Multiplayer: {}", reason), 8.0f);
		m_refusedVehicles = msg.rejected_vehicles;
		add_system_message(reason);
	}
	else if (msg.type == "rejected")
	{
		log_remote(std::format("Multiplayer: the server refused a message {} ({})", msg.what, msg.reason));
		add_system_message(std::format("{} {} ({})", STR("The server refused a message:"), msg.what, msg.reason));
	}
	else if (msg.type == "player_joined")
	{
		if (remote_player *rp = player_with(msg.player_id); rp != nullptr)
		{
			rp->login = msg.login;
			log_remote(std::format("Multiplayer: {} joined the scenery", rp->login));
		}
	}
	else if (msg.type == "player_left")
	{
		auto it = m_remote_players.find(msg.player_id);
		if (it != m_remote_players.end())
		{
			log_remote(std::format("Multiplayer: {} left the scenery", it->second.login));
			despawn_remote_consist(it->second);
			m_remote_players.erase(it);
			// the vehicles the player had may have been refused to this one: asked for again
			if (!m_refusedVehicles.empty())
			{
				m_last_consist_ptrs.clear();
			}
		}
	}
	else if (msg.type == "player_consist")
	{
		if (remote_player *rp = player_with(msg.player_id); rp != nullptr)
		{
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
	}
	else if (msg.type == "player_state")
	{
		handle_player_state(msg);
	}
	else if (msg.type == "chat")
	{
		chat_message cm;
		cm.login = msg.login.empty() ? "?" : msg.login;
		cm.role = msg.role.empty() ? "driver" : msg.role;
		cm.text = msg.text;
		if (msg.time.size() >= 19 && msg.time[10] == 'T')
		{
			cm.time = msg.time.substr(11, 8);
		}
		if (!cm.text.empty())
		{
			append_chat_entry(m_chat_messages, std::move(cm), m_chat_scroll);
		}
	}
	else if (msg.type == "chat_error")
	{
		chat_message cm;
		cm.login = "SYSTEM";
		cm.text = msg.reason.empty() ? "Nie mozna wyslac wiadomosci." : msg.reason;
		cm.is_system = true;
		append_chat_entry(m_chat_messages, std::move(cm), m_chat_scroll);
	}
	else if (msg.type == "mute_status")
	{
		m_muted = msg.muted;
		chat_message cm;
		cm.login = "SYSTEM";
		cm.text = m_muted
		    ? "Twoje konto zostalo wyciszone (mute) przez administratora."
		    : "Wyciszenie (mute) zostalo zdjete przez administratora.";
		cm.is_system = true;
		append_chat_entry(m_chat_messages, std::move(cm), m_chat_scroll);
	}
	else if (msg.type == "role_status")
	{
		m_role = msg.role.empty() ? "driver" : msg.role;
		chat_message cm;
		cm.login = "SYSTEM";
		cm.text = (m_role == "dispatcher")
		    ? "Nadano Ci range: Dyzurny ruchu."
		    : "Zmieniono Twoja range na: Maszynista.";
		cm.is_system = true;
		append_chat_entry(m_chat_messages, std::move(cm), m_chat_scroll);
	}
	else if (msg.type == "dispatcher_presence")
	{
		m_dispatcher_count = msg.dispatcher_count;
	}
	else if (msg.type == "admin_stop")
	{
		m_admin_stopped = msg.active;
		show_notice(m_admin_stopped ? "!! ZATRZYMANO PRZEZ ADMINISTRATORA !!" : "Blokada zatrzymania zdjeta przez administratora.", 10.0f);
	}
	else if (msg.type == "dispatcher_event")
	{
		m_dispatcherQueue.push_back({false, msg.event_name, 0, 0.0f, msg.seq});
	}
	else if (msg.type == "dispatcher_light")
	{
		m_dispatcherQueue.push_back({true, msg.model, msg.index, msg.level, msg.seq});
	}
	else if (msg.type == "radio_call" || msg.type == "radio_stop" || msg.type == "radio_msg")
	{
		handle_radio(msg);
	}
}

remote_player *mp_client::player_with(std::string const &id)
{
	if (id == m_player_id)
	{
		return nullptr;
	}
	auto it = m_remote_players.find(id);
	if (it == m_remote_players.end())
	{
		if (m_remote_players.size() >= limits::players)
		{
			log_remote("Multiplayer: too many players, one more is left out", true);
			return nullptr;
		}
		it = m_remote_players.try_emplace(id).first;
		it->second.id = id;
	}
	return &it->second;
}

void mp_client::set_consist(remote_player &rp, std::vector<remote_vehicle_desc> const &consist)
{
	rp.consist = consist;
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
	if (simulation::Train == nullptr || simulation::Train->Occupied() == nullptr || !simulation::Train->Occupied()->RadioPowered() ||
	    simulation::Train->RadioChannel() != msg.channel)
	{
		return;
	}
	double const dist = glm::distance(simulation::Train->Dynamic()->GetPosition(), msg.pos);
	if (msg.type == "radio_call")
	{
		if (dist <= 10000.0 && m_radioCallLimit.Take())
		{
			std::string const sender = msg.login.empty() ? "?" : msg.login;
			ui::Transcripts.AddLine(std::format("[Radio K{}] Zew{} od {}", msg.channel, msg.call, sender), 0.0, 6.0, false);
			simulation::Events.queue_receivers(msg.call == 1 ? radio_message::call1 : radio_message::call3, msg.pos);
			if (simulation::Train->m_radiostop)
			{
				simulation::Train->m_radiostop->play(sound_flags::exclusive);
			}
		}
	}
	else if (msg.type == "radio_stop")
	{
		if (simulation::Train->RadioChannel() != 10 && dist <= RADIO_STOP_RANGE && m_radioStopLimit.Take())
		{
			for (TDynamicObject *v : collect_local_consist())
			{
				if (v != nullptr)
				{
					v->RadioStop(msg.channel);
				}
			}
		}
	}
	else if (dist <= 10000.0 && m_radioMessageLimit.Take() && sound_file_exists(msg.sound))
	{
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
}

void mp_client::handle_auth_ok(mp_server_message const &msg)
{
	m_authenticated = true;
	m_admin_stopped = false;
	m_muted = msg.muted;
	m_role = msg.role.empty() ? "driver" : msg.role;
	m_dispatcher_count = msg.dispatcher_count;
	m_need_track_map = msg.need_track_map;
	m_track_map_sent = false;
	m_chat_messages.clear();
	// the server sends all after the last one run here again
	m_dispatcherQueue.clear();
	m_player_id = msg.player_id;
	std::string const scenery_label = msg.scenery.empty() ? Global.SceneryFile : msg.scenery;
	m_status_text = std::format("Polaczono ({})", scenery_label);

	if (is_unencrypted())
	{
		add_system_message(STR("The connection to this server isn't encrypted: others on the network can read your password and change what you see."));
	}

	log_remote(std::format("Multiplayer: authenticated as \"{}\" in scenery \"{}\"",
	    msg.login.empty() ? ensure_utf8(Global.multiplayer.login) : msg.login,
	    scenery_label));

	for (auto const &p : msg.players)
	{
		remote_player *known = player_with(p.player_id);
		if (known == nullptr)
		{
			continue;
		}
		remote_player &rp = *known;
		rp.login = p.login;
		set_consist(rp, p.consist);
		if (!p.state.empty())
		{
			rp.prev_state = p.state;
			rp.target_state = p.state;
			rp.rendered_state = p.state;
			rp.has_state = true;
			rp.interp_elapsed = rp.interp_duration;
		}
	}
	if (simulation::is_ready)
	{
		send_local_consist_if_changed();
		send_local_state();
	}
}

void mp_client::apply_dispatcher_changes()
{
	if (m_dispatcherQueue.empty())
	{
		return;
	}
	command_relay relay;
	for (std::size_t applied = 0; applied < limits::dispatcherChangesPerFrame && !m_dispatcherQueue.empty(); ++applied)
	{
		DispatcherChange const change = std::move(m_dispatcherQueue.front());
		m_dispatcherQueue.pop_front();
		// only what the windows of the map can do: any other event of the scenery, or a light of any model, isn't the dispatcher's
		if (change.isLight ? !map_has_signal_model(change.name) : !map_launches_event(change.name))
		{
			log_remote(std::format("Multiplayer: dispatcher's {} \"{}\" isn't on the map, ignored", change.isLight ? "light" : "event", clean_text(change.name, 256)), true);
		}
		else if (change.isLight)
		{
			relay.post(user_command::setlight, static_cast<double>(change.index), change.level, GLFW_PRESS, 0, glm::vec3(0.0f), &change.name);
		}
		else
		{
			relay.post(user_command::queueevent, 0.0, 0.0, GLFW_PRESS, 0, glm::vec3(0.0f), &change.name);
		}
		if (change.seq > 0)
		{
			m_lastAppliedSeq = change.seq;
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
	remote_player &rp = it->second;
	if (rp.has_state && rp.target_state.size() == msg.states.size())
	{
		rp.prev_state = (rp.rendered_state.size() == msg.states.size()) ? rp.rendered_state : rp.target_state;
		double const sample_dt = std::clamp(rp.time_since_packet, 0.04, 0.20);
		rp.interp_duration = std::clamp(std::lerp(rp.interp_duration, sample_dt, 0.25), 0.04, 0.20);
		rp.interp_elapsed = 0.0;
	}
	else
	{
		rp.prev_state = msg.states;
		rp.rendered_state = msg.states;
		rp.interp_elapsed = rp.interp_duration;
		rp.has_state = true;
	}
	rp.target_state = msg.states;
	rp.time_since_packet = 0.0;
}

void mp_client::send_auth()
{
	nlohmann::json msg{
	    {"type", "auth"},
	    {"login", ensure_utf8(Global.multiplayer.login)},
	    {"password", ensure_utf8(Global.multiplayer.password)},
	    {"scenery", ensure_utf8(Global.SceneryFile)},
	    {"last_seq", m_lastAppliedSeq}};
	m_ws.send_text(dump_json_safe(msg));
}

std::vector<TDynamicObject *> mp_client::collect_local_consist() const
{
	if (m_is_passenger)
	{
		return {};
	}
	TDynamicObject *lead = simulation::Train ? simulation::Train->Dynamic() : nullptr;
	if (!lead && !Global.local_start_vehicle.empty() && Global.local_start_vehicle != "ghostview")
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

	nlohmann::json vehicles_json = nlohmann::json::array();
	for (TDynamicObject const *v : consist | std::views::take(limits::vehiclesPerConsist))
	{
		vehicles_json.push_back({
		    {"name", ensure_utf8(v->name())},
		    {"basedir", ensure_utf8(v->mp_basedir)},
		    {"skin", ensure_utf8(v->mp_skin)},
		    {"typename", ensure_utf8(v->type_name())},
		    {"reversed", v->iDirection == 0},
		    {"length", v->GetLength()}});
	}

	nlohmann::json msg{
	    {"type", "consist"},
	    {"vehicles", std::move(vehicles_json)}};
	m_ws.send_text(dump_json_safe(msg));
}

void mp_client::send_local_state()
{
	auto const consist = collect_local_consist();
	if (consist.empty())
	{
		return;
	}

	nlohmann::json vehicles_json = nlohmann::json::array();
	for (TDynamicObject const *v : consist | std::views::take(limits::vehiclesPerConsist))
	{
		auto const pos = v->GetPosition();
		auto const front = v->VectorFront();
		auto const up = v->VectorUp();
		auto const left = v->VectorLeft();
		auto const *m = v->physics;

		double vel = 0.0;
		bool pant_front = false;
		bool pant_rear = false;
		int lights_front = 0;
		int lights_rear = 0;
		int cab_active = 0;
		bool comp_lights = false;
		float door_left = 0.0f;
		float door_right = 0.0f;
		bool dl_open = false;
		bool dl_close = false;
		bool dr_open = false;
		bool dr_close = false;
		bool d_locked = false;
		int horn = 0;
		bool converter = false;
		bool compressor = false;
		bool pant_comp = false;
		bool br_vent = false;

		if (m != nullptr)
		{
			vel = m->V() * 3.6;
			pant_front = m->pantographs[VehicleEnd::front].is_active;
			pant_rear = m->pantographs[VehicleEnd::rear].is_active;
			lights_front = m->LitLights()[VehicleEnd::front];
			lights_rear = m->LitLights()[VehicleEnd::rear];
			cab_active = m->CabActive;
			comp_lights = m->CompartmentLights.is_active;
			door_left = m->Doors.instances[VehicleSide::left].position;
			door_right = m->Doors.instances[VehicleSide::right].position;
			dl_open = m->Doors.instances[VehicleSide::left].is_opening;
			dl_close = m->Doors.instances[VehicleSide::left].is_closing;
			dr_open = m->Doors.instances[VehicleSide::right].is_opening;
			dr_close = m->Doors.instances[VehicleSide::right].is_closing;
			d_locked = m->Doors.is_locked;
			horn = m->SoundingHorns(m->WarningSignal());
			converter = m->converter.IsRunning();
			compressor = m->air.compressor.IsRunning();
			pant_comp = m->pantographAir.IsCompressorRunning();
			br_vent = m->brakes.electrodynamic.resistorFansRunning;
		}

		std::string const track_name = (v->MyTrack != nullptr && v->MyTrack->name() != "none")
		    ? ensure_utf8(v->MyTrack->name())
		    : std::string{};

		nlohmann::json entry{
		    {"name", ensure_utf8(v->name())},
		    {"track", track_name},
		    {"pos", {pos.x, pos.y, pos.z}},
		    {"front", {front.x, front.y, front.z}},
		    {"up", {up.x, up.y, up.z}},
		    {"left", {left.x, left.y, left.z}},
		    {"vel", vel},
		    {"pant_front", pant_front},
		    {"pant_rear", pant_rear},
		    {"lights_front", lights_front},
		    {"lights_rear", lights_rear},
		    {"high_beam", v->HighBeamLights},
		    {"dim_headlights", v->DimHeadlights},
		    {"headlights_a_off", v->HeadlightsAoff},
		    {"headlights_b_off", v->HeadlightsBoff},
		    {"cab_active", cab_active},
		    {"interior_light", v->interior_light_level()},
		    {"compartment_lights", comp_lights},
		    {"door_left", door_left},
		    {"door_right", door_right},
		    {"door_left_opening", dl_open},
		    {"door_left_closing", dl_close},
		    {"door_right_opening", dr_open},
		    {"door_right_closing", dr_close},
		    {"door_locked", d_locked},
		    {"horn", horn},
		    {"converter", converter},
		    {"compressor", compressor},
		    {"pant_comp", pant_comp},
		    {"br_vent", br_vent}};
		if (auto axles = axles_json(*v); !axles.is_null())
		{
			entry["axles"] = std::move(axles);
		}
		vehicles_json.push_back(std::move(entry));
	}

	auto const now_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
	    std::chrono::steady_clock::now().time_since_epoch()).count();

	nlohmann::json msg{
	    {"type", "state"},
	    {"t", now_ms},
	    {"vehicles", std::move(vehicles_json)}};
	m_ws.send_text(dump_json_safe(msg));
}

void mp_client::spawn_remote_consist(remote_player &rp)
{
	if (!rp.has_state || rp.target_state.empty() || rp.consist.empty())
	{
		return;
	}
	rp.consist_dirty = false;
	rp.respawnDelay = 0.0;

	// the vehicles of the consist before: those of the same kind stand in again where they are
	std::vector<TDynamicObject *> previous = std::move(rp.vehicles);
	previous.insert(previous.end(), rp.leaving.begin(), rp.leaving.end());
	rp.leaving.clear();
	rp.vehicles.clear();
	rp.vehicle_names.clear();
	rp.searchedAt.clear();
	for (size_t i = 0; i < rp.wanted.size(); ++i)
	{
		remote_vehicle_desc &desc = rp.wanted[i];
		if (desc.type_name.empty())
		{
			continue; // given up
		}
		remote_vehicle_state const *st = find_state_for_vehicle(rp.target_state, desc.name, i);
		if (st == nullptr)
		{
			continue;
		}
		TDynamicObject *vehicle = take_remote_vehicle(rp, previous, desc, *st);
		if (vehicle == nullptr)
		{
			continue;
		}
		rp.vehicles.push_back(vehicle);
		rp.vehicle_names.push_back(desc.name);
		// looked for at once where it came without the places of its axles
		rp.searchedAt.emplace_back(std::numeric_limits<double>::infinity());
		vehicle->set_remote_transform(st->pos, st->front, st->up, st->left);
		place_remote_vehicle(*vehicle, *st, st->pos, st->front, rp.searchedAt.back(), rp.searchLimit);
	}
	// the vehicles of this scenery the player drives go once their stand-ins are on the tracks, and the stand-ins left over
	// after that: the sections they leave don't show free in between
	if (rp.consist_dirty)
	{
		// not all are made yet, it goes on in the next frame
		rp.leaving = std::move(previous);
		return;
	}
	hide_claimed_scenery(rp);
	for (TDynamicObject *v : previous)
	{
		rp.motion.erase(v);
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
	auto places = sent_places(st);
	if (!places && rp.searchLimit.Take())
	{
		places = searched_places(st.pos, st.front, 0.0);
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
			add_system_message(std::format("{} {}", STR("Too many vehicles were made for other players in this session, new ones aren't shown for:"), rp.login));
		}
		give_up_vehicle(rp, desc);
		return nullptr;
	}
	rp.vehicleLimit.Take();
	m_vehicleLimit.Take();
	m_vehicleBudget.Count(rp.login);
	// made in the middle of the track of its front axle, as far as it goes, so that its axles don't run off it on the way to
	// their places, then put where they are (place_remote_vehicle())
	TTrack *track = (*places)[0].track;
	double const half_length = 0.5 * (desc.length > 0.0 ? desc.length : 20.0);
	double const centre = std::clamp((*places)[0].distance, half_length, std::max(half_length, track->Length() - half_length));
	auto *vehicle = new TDynamicObject();
	std::string const unique_name = std::format("mp_{}", ++m_spawnedCount);
	double const len = vehicle->Init(
	    unique_name,
	    desc.basedir,
	    desc.skin,
	    desc.type_name,
	    track,
	    centre + half_length,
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
	vehicle->is_remote_mp = true;
	vehicle->SetCollides(false);
	simulation::Vehicles.insert(vehicle);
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
		m_passenger_vehicle = nullptr;
		m_is_passenger = false;
	}
	v->stop_remote_sounds();
	v->Hide();
	v->SetCollides(false);
	m_vehiclePool.push_back(v);
}

void mp_client::hide_claimed_scenery(remote_player &rp)
{
	auto const local_consist = collect_local_consist();
	std::vector<TDynamicObject *> claimed;
	for (auto const &desc : rp.consist)
	{
		TDynamicObject *v = desc.name.empty() ? nullptr : simulation::Vehicles.find(desc.name);
		if (v == nullptr || v->is_remote_mp || std::ranges::find(local_consist, v) != local_consist.end())
		{
			continue;
		}
		// hidden for another player already
		if (v->IsHidden() && std::ranges::find(rp.shadowed_scenery, v) == rp.shadowed_scenery.end())
		{
			continue;
		}
		claimed.push_back(v);
	}
	// a player drives one train: the vehicles of the scenery named have to be coupled together here, or none is hidden, so that
	// nobody can make every train of the scenery vanish by naming them
	if (!claimed.empty())
	{
		auto const consist = coupled_consist(claimed.front());
		if (!std::ranges::all_of(claimed, [&consist](TDynamicObject const *v) { return std::ranges::find(consist, v) != consist.end(); }))
		{
			log_remote(std::format("Multiplayer: the vehicles of the scenery player {} drives aren't one consist here; none is hidden", rp.login), true);
			claimed.clear();
		}
	}
	// those no longer driven come back where they were
	for (TDynamicObject *v : rp.shadowed_scenery)
	{
		if (std::ranges::find(claimed, v) == claimed.end())
		{
			v->Show();
		}
	}
	for (TDynamicObject *v : claimed)
	{
		if (v->IsHidden())
		{
			continue;
		}
		// uncoupled from what stays, which would otherwise go with it
		for (auto const end : {VehicleEnd::front, VehicleEnd::rear})
		{
			if (TDynamicObject const *next = coupled_at(*v, end); next != nullptr && std::ranges::find(claimed, next) == claimed.end())
			{
				v->Dettach(NumberOf(end));
			}
		}
		v->stop_remote_sounds();
		v->Hide();
	}
	rp.shadowed_scenery = std::move(claimed);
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
	rp.vehicle_names.clear();
	rp.searchedAt.clear();

	for (TDynamicObject *v : rp.shadowed_scenery)
	{
		v->Show();
	}
	rp.shadowed_scenery.clear();
}

void mp_client::update_remote_players(double dt)
{
	if (!simulation::is_ready)
	{
		return;
	}
	for (auto &[id, rp] : m_remote_players)
	{
		update_remote_player(rp, dt);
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

	rp.time_since_packet += dt;
	rp.interp_elapsed += dt;
	double const t = (rp.interp_duration > 1e-4)
	    ? std::clamp(rp.interp_elapsed / rp.interp_duration, 0.0, 1.0)
	    : 1.0;
	double const extrap_dt = std::clamp(rp.interp_elapsed - rp.interp_duration, 0.0, 0.2);

	if (rp.rendered_state.size() != rp.vehicles.size())
	{
		rp.rendered_state.resize(rp.vehicles.size());
	}

	for (size_t i = 0; i < rp.vehicles.size(); ++i)
	{
		TDynamicObject *v = rp.vehicles[i];
		std::string_view const vname = (i < rp.vehicle_names.size()) ? std::string_view(rp.vehicle_names[i]) : std::string_view{};
		remote_vehicle_state const *dst = find_state_for_vehicle(rp.target_state, vname, i);
		if (v == nullptr || dst == nullptr)
		{
			continue;
		}
		remote_vehicle_state const *src = find_state_for_vehicle(rp.prev_state, vname, i);
		if (!src)
		{
			src = dst;
		}

		glm::dvec3 pos = glm::mix(src->pos, dst->pos, t);
		glm::dvec3 front = glm::mix(src->front, dst->front, t);
		glm::dvec3 up = glm::mix(src->up, dst->up, t);
		glm::dvec3 left = glm::mix(src->left, dst->left, t);

		pos = extrapolate_position(pos, front, dst->vel, extrap_dt);
		orthonormalize_basis(front, up, left);

		rp.rendered_state[i] = *dst;
		rp.rendered_state[i].pos = pos;
		rp.rendered_state[i].front = front;
		rp.rendered_state[i].up = up;
		rp.rendered_state[i].left = left;

		v->set_remote_transform(pos, front, up, left);
		bool const on_track = place_remote_vehicle(*v, *dst, pos, front, rp.searchedAt[i], rp.searchLimit);
		MotionCheck &motion = rp.motion[v];
		if (v->IsHidden())
		{
			motion.Reset();
			continue;
		}
		// it takes part in the collisions only while it moves as a vehicle does, and from a place where nothing stands: one which
		// appears in the player's train or jumps into it would throw the train off the track
		motion.Moved(pos, dst->vel / 3.6, dt, on_track);
		if (!motion.Steady())
		{
			v->SetCollides(false);
		}
		else if (!v->Collides())
		{
			if (runs_into_local(*v))
			{
				motion.Postpone();
			}
			else
			{
				v->SetCollides(true);
			}
		}
		v->apply_remote_state(*dst);
		v->update_remote(dt);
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
	m_ws.send_text(dump_json_safe(msg));
}

bool mp_client::consume_chat_scroll() noexcept
{
	bool const v = m_chat_scroll;
	m_chat_scroll = false;
	return v;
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
	nlohmann::json msg{{"type", "dispatcher_event"}, {"event", ensure_utf8(event_name)}};
	m_ws.send_text(dump_json_safe(msg));
}

void mp_client::send_dispatcher_light(std::string const &model_name, int index, float level)
{
	if (!m_authenticated || !m_ws.is_connected() || !is_dispatcher() || model_name.empty())
	{
		return;
	}
	nlohmann::json msg{{"type", "dispatcher_light"}, {"model", ensure_utf8(model_name)}, {"index", index}, {"level", level}};
	m_ws.send_text(dump_json_safe(msg));
}

void mp_client::send_radio_call(int call_num, int channel, glm::dvec3 const &pos)
{
	if (!m_authenticated || !m_ws.is_connected())
	{
		return;
	}
	nlohmann::json msg{{"type", "radio_call"}, {"call", call_num}, {"channel", channel}, {"pos", {pos.x, pos.y, pos.z}}};
	m_ws.send_text(dump_json_safe(msg));
}

void mp_client::send_radio_stop(int channel, glm::dvec3 const &pos)
{
	if (!m_authenticated || !m_ws.is_connected())
	{
		return;
	}
	nlohmann::json msg{{"type", "radio_stop"}, {"channel", channel}, {"pos", {pos.x, pos.y, pos.z}}};
	m_ws.send_text(dump_json_safe(msg));
}

void mp_client::send_radio_msg(std::string const &sound_name, int channel, glm::dvec3 const &pos)
{
	if (!m_authenticated || !m_ws.is_connected() || sound_name.empty())
	{
		return;
	}
	nlohmann::json msg{{"type", "radio_msg"}, {"sound", ensure_utf8(sound_name)}, {"channel", channel}, {"pos", {pos.x, pos.y, pos.z}}};
	m_ws.send_text(dump_json_safe(msg));
}

void mp_client::send_track_map_if_needed()
{
	if (!m_need_track_map || m_track_map_sent || !m_authenticated || !m_ws.is_connected())
	{
		return;
	}
	m_track_map_sent = true;
	nlohmann::json all_segments = nlohmann::json::array();
	for (TTrack const *t : simulation::Paths.sequence())
	{
		if (!t || (t->iCategoryFlag & 0x100) != 0)
		{
			continue;
		}
		auto const seg = t->CurrentSegment();
		if (!seg)
		{
			continue;
		}
		glm::dvec3 const p0 = seg->FastGetPoint_0();
		glm::dvec3 const p1 = seg->FastGetPoint_1();
		all_segments.push_back({
		    std::round(p0.x * 10.0) / 10.0,
		    std::round(p0.z * 10.0) / 10.0,
		    std::round(p1.x * 10.0) / 10.0,
		    std::round(p1.z * 10.0) / 10.0});
		if (all_segments.size() >= 45000)
		{
			break;
		}
	}

	constexpr size_t CHUNK_SEGMENTS = 1500;
	int const total = std::max(1, static_cast<int>((all_segments.size() + CHUNK_SEGMENTS - 1) / CHUNK_SEGMENTS));
	for (int idx = 0; idx < total; ++idx)
	{
		nlohmann::json chunk = nlohmann::json::array();
		size_t const start = static_cast<size_t>(idx) * CHUNK_SEGMENTS;
		size_t const end = std::min(all_segments.size(), start + CHUNK_SEGMENTS);
		for (size_t i = start; i < end; ++i)
		{
			chunk.push_back(all_segments[i]);
		}
		nlohmann::json msg{
		    {"type", "track_map_chunk"},
		    {"chunk", idx},
		    {"total", total},
		    {"segments", std::move(chunk)}};
		m_ws.send_text(dump_json_safe(msg));
	}
}

} // namespace network
