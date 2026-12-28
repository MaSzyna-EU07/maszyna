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
std::string sentName(std::string const &name)
{
	return CleanText(data_text_to_utf8(name), limits::nameBytes);
}

// the name from the network as this scenery has it: in UTF-8 as it came, or in the code page; none when neither is known
template <typename Known> std::optional<std::string> nameHere(std::string const &name, Known const &known)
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

std::int64_t steadyMilliseconds()
{
	return std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

bool vehicleAssetsExist(std::string_view basedir, std::string_view typeName)
{
	if (!IsSafeRelativePath(basedir) || !IsSafeRelativePath(typeName))
	{
		return false;
	}
	std::error_code ec;
	std::filesystem::path const diskFiz = std::filesystem::path(paths::dynamic) / std::string(basedir) / (std::string(typeName) + ".fiz");
	std::filesystem::path const diskMmd = std::filesystem::path(paths::dynamic) / std::string(basedir) / (std::string(typeName) + ".mmd");
	return std::filesystem::is_regular_file(diskFiz, ec) || std::filesystem::is_regular_file(diskMmd, ec);
}

std::string stripSoundsPrefix(std::string_view snd)
{
	auto startsWithCi = [](std::string_view s, std::string_view prefix) {
		if (s.size() < prefix.size()) return false;
		for (size_t i = 0; i < prefix.size(); ++i)
		{
			if (std::tolower(static_cast<unsigned char>(s[i])) != prefix[i]) return false;
		}
		return true;
	};
	if (startsWithCi(snd, "sounds/") || startsWithCi(snd, "sounds\\"))
	{
		return std::string(snd.substr(7));
	}
	return std::string(snd);
}

bool soundFileExists(std::string_view snd)
{
	if (!IsSafeRelativePath(snd))
	{
		return false;
	}
	std::error_code ec;
	std::filesystem::path const base = std::filesystem::path(paths::sounds) / stripSoundsPrefix(snd);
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
bool placeRemoteVehicle(TDynamicObject &v, RemoteVehicleState const &st, glm::dvec3 const &pos, glm::dvec3 const &front, RemotePlacing &placing, RateLimit &searches)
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
		v.StopRemoteSounds();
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
bool runsIntoLocal(TDynamicObject const &v)
{
	return std::ranges::any_of(simulation::Vehicles.sequence(), [&v](TDynamicObject const *other) {
		if (other == nullptr || !other->bEnabled || other->isRemote || other->physics == nullptr)
		{
			return false;
		}
		return glm::distance(other->GetPosition(), v.GetPosition()) < 0.5 * (other->GetLength() + v.GetLength()) + 1.0 && v.in_line_with(*other);
	});
}

// what the others draw the vehicle by
RemoteVehicleState state_of(TDynamicObject const &v, std::string name)
{
	RemoteVehicleState state;
	state.name = std::move(name);
	state.track = v.MyTrack != nullptr && v.MyTrack->name() != "none" ? sentName(v.MyTrack->name()) : std::string{};
	state.axles = AxlesToSend(v.AxlePlaces());
	state.pos = v.GetPosition();
	state.front = v.VectorFront();
	state.up = v.VectorUp();
	state.left = v.VectorLeft();
	state.highBeam = v.HighBeamLights;
	state.dimHeadlights = v.DimHeadlights;
	state.headlightsAOff = v.HeadlightsAoff;
	state.headlightsBOff = v.HeadlightsBoff;
	state.interiorLight = v.InteriorLightLevel;
	if (v.physics == nullptr)
	{
		return state;
	}
	auto const &m = *v.physics;
	state.vel = m.V() * 3.6;
	state.pantFront = m.pantographs[VehicleEnd::front].is_active;
	state.pantRear = m.pantographs[VehicleEnd::rear].is_active;
	state.lightsFront = m.LitLights()[VehicleEnd::front];
	state.lightsRear = m.LitLights()[VehicleEnd::rear];
	state.cabActive = m.CabActive;
	state.compartmentLights = m.CompartmentLights.is_active;
	auto const &left = m.Doors.instances[VehicleSide::left];
	auto const &right = m.Doors.instances[VehicleSide::right];
	state.doorLeft = left.position;
	state.doorRight = right.position;
	state.doorLeftOpening = left.is_opening;
	state.doorLeftClosing = left.is_closing;
	state.doorRightOpening = right.is_opening;
	state.doorRightClosing = right.is_closing;
	state.doorLocked = m.Doors.is_locked;
	state.horn = m.SoundingHorns(m.WarningSignal());
	state.converter = m.converter.IsRunning();
	state.compressor = m.air.compressor.IsRunning();
	state.pantComp = m.pantographAir.IsCompressorRunning();
	state.brVent = m.brakes.electrodynamic.resistorFansRunning;
	state.driver = v.Mechanik != nullptr && v.Mechanik->primary();
	return state;
}

// whether the two trains have a vehicle of the same name
bool shareVehicle(std::vector<RemoteVehicleDescription> const &first, std::vector<RemoteVehicleDescription> const &second)
{
	return std::ranges::any_of(first, [&second](RemoteVehicleDescription const &desc) { return std::ranges::find(second, desc.name, &RemoteVehicleDescription::name) != second.end(); });
}

constexpr double SIDE_CLEARANCE = 2.0; // [m] between the middles of the vehicles on two tracks next to each other is more
constexpr double SCENERY_RETRY = 2.0; // [s] between the looks whether there is room for a vehicle which waits to come back

// whether a vehicle stands where the hidden one comes back to; without those about to go
bool placeTaken(ReturningVehicle const &back, std::vector<TDynamicObject *> const &leaving)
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
TDynamicObject *coupledAt(TDynamicObject const &v, VehicleEnd const end)
{
	if (v.physics == nullptr || v.physics->Couplers[end].CouplingFlag.Empty())
	{
		return nullptr;
	}
	return v.physics->Neighbours[end].vehicle;
}

// the vehicles coupled to the vehicle, itself among them
std::vector<TDynamicObject *> coupledConsist(TDynamicObject *v)
{
	std::vector<TDynamicObject *> consist{v};
	for (std::size_t i = 0; i < consist.size(); ++i)
	{
		for (auto const end : {VehicleEnd::front, VehicleEnd::rear})
		{
			if (TDynamicObject *next = coupledAt(*consist[i], end); next != nullptr && std::ranges::find(consist, next) == consist.end())
			{
				consist.push_back(next);
			}
		}
	}
	return consist;
}

// has the drivers in charge of the consists of the vehicles look over them again, as after a coupling or an uncoupling
void checkDrivers(std::vector<TDynamicObject *> const &vehicles)
{
	std::unordered_set<TDynamicObject const *> checked;
	for (TDynamicObject *v : vehicles)
	{
		if (checked.contains(v))
		{
			continue;
		}
		auto const consist = coupledConsist(v);
		checked.insert(consist.begin(), consist.end());
		auto const driven = std::ranges::find_if(consist, [](TDynamicObject const *one) { return one->bEnabled && one->Mechanik != nullptr && one->Mechanik->primary(); });
		if (driven != consist.end())
		{
			(*driven)->Mechanik->CheckVehicles(DriverOrder::connect);
		}
	}
}

// the vehicles coupled one after another at the End of the vehicle, the nearest first; without those of the other players
std::vector<TDynamicObject *> coupledFrom(TDynamicObject const &v, VehicleEnd end)
{
	std::vector<TDynamicObject *> vehicles;
	TDynamicObject const *from = &v;
	while (TDynamicObject *next = coupledAt(*from, end))
	{
		if (next == &v || next->isRemote || std::ranges::find(vehicles, next) != vehicles.end())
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
bool same_kind(TDynamicObject const &v, RemoteVehicleDescription const &desc)
{
	return v.mpBasedir == desc.basedir && v.type_name() == desc.typeName && v.mpSkin == desc.skin && (v.iDirection == 0) == desc.reversed;
}

bool namedEvent(basic_event const *ev, std::string_view name)
{
	return ev != nullptr && ev->name() == name;
}

// whether the switch, signal or launcher window of the map entry can run the event
bool entryLaunchesEvent(map::map_object const &entry, std::string_view name)
{
	auto const named = [name](basic_event const *ev) { return namedEvent(ev, name); };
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
bool mapLaunchesEvent(std::string_view name)
{
	return std::ranges::any_of(map::Objects.entries, [name](std::shared_ptr<map::map_object> const &entry) { return entry != nullptr && entryLaunchesEvent(*entry, name); });
}

// whether the model is of a signal of the map, whose lights the dispatcher sets
bool mapHasSignalModel(std::string_view name)
{
	return std::ranges::any_of(map::Objects.entries, [name](std::shared_ptr<map::map_object> const &entry) {
		auto const *signal = dynamic_cast<map::semaphore const *>(entry.get());
		return signal != nullptr && std::ranges::any_of(signal->models, [name](TAnimModel const *model) { return model != nullptr && model->name() == name; });
	});
}

RemoteVehicleState const *findState(std::vector<RemoteVehicleState> const &states, std::string_view const name)
{
	auto const found = std::ranges::find(states, name, &RemoteVehicleState::name);
	return found != states.end() ? &*found : nullptr;
}

void appendChatEntry(std::vector<ChatLine> &log, ChatLine cm, bool &scrollFlag)
{
	log.push_back(std::move(cm));
	if (log.size() > 200)
	{
		log.erase(log.begin());
	}
	scrollFlag = true;
}

} // namespace

SessionClient &SessionClient::Instance()
{
	static SessionClient inst;
	return inst;
}

SessionClient::~SessionClient()
{
	try
	{
		Stop();
	}
	catch (std::exception const &)
	{
		running = false; // the game ends, there is nobody left to tell
	}
}

void SessionClient::Start()
{
	if (!Global.multiplayer.enabled)
	{
		return;
	}
	if (!Global.network_servers.empty() || Global.network_client.has_value())
	{
		ErrorLog("Multiplayer: network.server and network.client of eu07.ini are off in a session.");
		return;
	}
	Stop();
	running = true;
	authenticated = false;
	rejected = false;
	muted = false;
	adminStopped = false;
	riding = false;
	passengerVehicle = nullptr;
	needTrackMap = false;
	trackMapSent = false;
	dispatcherCount = 0;
	role = "driver";
	chatMessages.clear();
	dispatcherChanges = {};
	sceneryNames.Clear();
	roomEpoch.clear();
	wipe(sessionToken);
	reconnectTimer = 0.0;
	retryDelay.Reset();
	busyText.clear();
	silence = 0.0;
	playing = false;
	sendTimer = 0.0;
	pingTimer = 0.0;
	sentConsist.clear();
	vehicleBudget = {};
	radioSounds.clear();

	if (Global.multiplayer.password.empty())
	{
		askPassword();
		return;
	}
	waitingPassword = false;
	connectWs();
}

void SessionClient::askPassword()
{
	waitingPassword = true;
	statusText = STR("Password needed...");
	WriteLog("Multiplayer: waiting for the password");
}

void SessionClient::send(nlohmann::json const &message)
{
	socket.SendText(wire::Dump(message));
}

void SessionClient::connectWs()
{
	// longer than a handshake may take: a failed one ends with an event, which sets the wait before the next
	reconnectTimer = 0.0;
	reconnectWait = limits::handshakeSeconds + limits::firstRetrySeconds;
	silence = 0.0;
	statusText = FormatText(STRN("Connecting to {}:{}..."), Global.multiplayer.host, Global.multiplayer.port);
	WriteLog(std::format("Multiplayer: connecting to {}://{}:{} as \"{}\" on scenery \"{}\"",
	    Global.multiplayer.useTls ? "wss" : "ws",
	    Global.multiplayer.host,
	    Global.multiplayer.port,
	    EnsureUtf8(Global.multiplayer.login),
	    data_text_to_utf8(Global.SceneryFile)));
	if (IsUnencrypted())
	{
		ErrorLog("Multiplayer: the connection isn't encrypted (--insecure-ws): the password and everything else can be read and changed on the way");
	}
	socket.Connect(Global.multiplayer.host, Global.multiplayer.port, Global.multiplayer.useTls);
}

bool SessionClient::IsUnencrypted() const
{
	return !Global.multiplayer.useTls && !IsLoopbackHost(Global.multiplayer.host);
}

void SessionClient::logRemote(std::string const &text, bool const error)
{
	if (!logLimit.Take())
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

void SessionClient::showNotice(std::string const &text, float const seconds)
{
	if (noticeLimit.Take())
	{
		ui::Transcripts().AddLine(text, 0.0, seconds, false);
	}
}

void SessionClient::SubmitPassword(std::string password)
{
	wipe(Global.multiplayer.password);
	Global.multiplayer.password = std::move(password);
	waitingPassword = false;
	rejected = false;
	if (running && !socket.IsConnected())
	{
		connectWs();
	}
}

bool SessionClient::NeedsPassword() const noexcept
{
	return running && waitingPassword;
}

void SessionClient::Stop()
{
	forgetPlayers();
	waitingScenery.clear();
	dispatcherChanges.Drop();
	refusedVehicles.clear();
	socket.Disconnect();
	wipe(sessionToken);
	running = false;
	authenticated = false;
	waitingPassword = false;
	adminStopped = false;
	riding = false;
	passengerVehicle = nullptr;
	statusText = STR("Disconnected");
	sentConsist.clear();
}

void SessionClient::Update(double dt)
{
	if (!running || !Global.multiplayer.enabled)
	{
		return;
	}

	for (RateLimit *limit : {&logLimit, &noticeLimit, &vehicleLimit, &radioCallLimit, &radioEventLimit, &radioMessageLimit, &radioStopLimit})
	{
		limit->Refill(dt);
	}
	vehicleBudget.Refill(dt);

	auto const events = socket.PollEvents(limits::bytesPerFrame);
	for (auto const &ev : events)
	{
		handleWsEvent(ev);
		if (dispatcherChanges.Waiting() > limits::dispatcherChanges)
		{
			// one left out would leave the switches here other than the dispatcher's: all are asked for again, the server sends
			// those after the last one run here
			dispatcherChanges.Drop();
			dropConnection("too many changes of the dispatcher waiting", 1008);
			break;
		}
	}
	watchServer(dt);

	if (!socket.IsConnected() && !rejected && !waitingPassword)
	{
		reconnectTimer += dt;
		if (reconnectTimer >= reconnectWait)
		{
			reconnectTimer = 0.0;
			WriteLog("Multiplayer: reconnecting...");
			connectWs();
		}
	}

	if (simulation::is_ready && Global.fTimeSpeed != 1.0)
	{
		// faster than its own speed says a train goes only in a game that was changed, and the server disconnects it for that
		Global.fTimeSpeed = 1.0;
		WriteLog("Multiplayer: the time acceleration is turned off, it isn't possible in a session");
		addSystemMessage(STR("The time can't go faster in a multiplayer session: the server would take it for cheating."));
	}

	// what the dispatcher changed, kept while the scenery loads: the loader throws posted commands away
	if (simulation::is_ready)
	{
		applyDispatcherChanges();
	}

	if (authenticated && socket.IsConnected() && simulation::is_ready)
	{
		sendTrackMapIfNeeded();

		holdStoppedTrain();

		sendTimer += dt;
		if (sendTimer >= SEND_INTERVAL)
		{
			sendTimer = 0.0;
			sendLocalConsistIfChanged();
			sendLocalState();
		}

		pingTimer += dt;
		if (pingTimer >= PING_INTERVAL)
		{
			pingTimer = 0.0;
			playing = true;
			send({{"type", "ping"}, {"t", steadyMilliseconds()}});
		}
	}

	updateRemotePlayers(dt);
}

void SessionClient::holdStoppedTrain() const
{
	if (false == adminStopped || simulation::Train == nullptr || simulation::Train->Occupied() == nullptr)
	{
		return;
	}
	auto &vehicle = *simulation::Train->Occupied();
	vehicle.BrakeLevelSet(5.0);
	while (vehicle.DirActive < 0 && vehicle.DirectionForward()) {} // NOSONAR: cpp:S108 - each call moves the reverser by one
	while (vehicle.DirActive > 0 && vehicle.DirectionBackward()) {} // NOSONAR: cpp:S108 - as above
}

void SessionClient::watchServer(double const dt)
{
	if (false == socket.IsConnected() || rejected)
	{
		return;
	}
	// a game which stood still for a while (a scenery being loaded) didn't ask the server for anything either
	silence += std::min(dt, 1.0);
	if (false == authenticated && silence > limits::loginAnswerSeconds)
	{
		dropConnection("no answer to the login", 1006);
	}
	else if (playing && silence > limits::silenceSeconds)
	{
		dropConnection("the server is silent", 1006);
	}
}

void SessionClient::dropConnection(std::string const &reason, std::uint16_t const code)
{
	socket.Disconnect();
	handleWsEvent({SocketEvent::Kind::disconnected, reason, code});
}

void SessionClient::handleWsEvent(SocketEvent const &ev)
{
	silence = 0.0;
	if (ev.kind == SocketEvent::Kind::connected)
	{
		statusText = STR("Logging in...");
		WriteLog("Multiplayer: WebSocket connected, authenticating...");
		sendAuth();
	}
	else if (ev.kind == SocketEvent::Kind::message)
	{
		handleJsonMessage(ev.text);
	}
	else if (ev.kind == SocketEvent::Kind::disconnected)
	{
		handleDisconnect(ev);
	}
}

void SessionClient::handleDisconnect(SocketEvent const &ev)
{
	std::string const reason = CleanText(ev.text, limits::textBytes);
	authenticated = false;
	adminStopped = false;
	playing = false;
	sentConsist.clear();
	dispatcherChanges.Drop();
	reconnectTimer = 0.0;
	WriteLog(std::format("Multiplayer disconnected ({}): {}", ev.closeCode, reason));

	if (rejected || waitingPassword)
	{
		forgetPlayers();
		return; // told already, by the message before
	}
	// a short break in the line isn't seen: the trains of the others wait where they are for it to come back
	for (auto &[id, rp] : remotePlayers)
	{
		holdPlayer(rp);
	}
	// longer each time and not the same for all, so that the players don't come back at once to a server which has just started
	reconnectWait = std::max(retryDelay.Next(LocalRandom()), static_cast<double>(std::exchange(retryAfter, 0)));
	int const seconds = static_cast<int>(reconnectWait);
	if (!busyText.empty())
	{
		statusText = FormatText(STRN("{} Trying again in {} s."), busyText, seconds);
		busyText.clear();
		return;
	}
	// refused by the server, or wss:// in a build without TLS (1015): connecting again won't help
	if (ev.closeCode == 4001 || ev.closeCode == 4002 || ev.closeCode == 4003 || ev.closeCode == 1015)
	{
		rejected = true;
		forgetPlayers();
		std::string const shown = reason.empty() ? STR("no access") : reason;
		statusText = FormatText(STRN("Refused ({}): {}"), ev.closeCode, shown);
		ErrorLog("Multiplayer: the server refused the connection");
		return;
	}
	std::string const shown = reason.empty() ? STR("no connection") : reason;
	auto const text = FormatText(STRN("Disconnected: {}."), shown);
	statusText = FormatText(STRN("{} Trying again in {} s."), text, seconds);
}

// a login the server didn't take, or a player it disconnects
void SessionClient::handleRefusal(ServerMessage const &msg)
{
	bool const login = msg.type == "auth_error";
	authenticated = false;
	adminStopped = false;
	logRemote(std::format("Multiplayer {}: {} {}", msg.type, CleanText(msg.code, limits::nameBytes), CleanText(msg.reason, limits::textBytes)), true);
	std::string const shown = ReasonText(msg, STR("no access"));
	if (login && IsPassingRefusal(msg.code))
	{
		// the status tells when it tries again, once the server closed the connection
		busyText = shown;
		retryAfter = msg.retryAfter;
		statusText = shown;
		return;
	}
	if (login && (msg.code == "bad_credentials" || msg.code == "token_expired"))
	{
		wipe(sessionToken);
		wipe(Global.multiplayer.password);
		askPassword();
		statusText = shown;
		return;
	}
	rejected = true;
	statusText = FormatText(STRN("Error: {}"), shown);
	addSystemMessage(shown);
	// the chat may be closed, and only its window has the status
	showNotice(std::format("Multiplayer: {}", shown), 15.0f);
}

void SessionClient::handleJsonMessage(std::string const &text)
{
	using Handler = void (SessionClient::*)(ServerMessage const &);
	static std::unordered_map<std::string_view, Handler> const handlers{
	    {"auth_ok", &SessionClient::handleAuthOk},
	    {"auth_error", &SessionClient::handleRefusal},
	    {"kicked", &SessionClient::handleRefusal},
	    {"consist_rejected", &SessionClient::handleConsistRejected},
	    {"rejected", &SessionClient::handleRejected},
	    {"player_joined", &SessionClient::handlePlayerJoined},
	    {"player_left", &SessionClient::handlePlayerLeft},
	    {"player_consist", &SessionClient::handlePlayerConsist},
	    {"player_state", &SessionClient::handlePlayerState},
	    {"chat", &SessionClient::handleChat},
	    {"chat_error", &SessionClient::handleChatError},
	    {"mute_status", &SessionClient::handleMuteStatus},
	    {"role_status", &SessionClient::handleRoleStatus},
	    {"dispatcher_presence", &SessionClient::handleDispatcherPresence},
	    {"admin_stop", &SessionClient::handleAdminStop},
	    {"dispatcher_event", &SessionClient::handleDispatcherEvent},
	    {"dispatcher_light", &SessionClient::handleDispatcherLight},
	    {"dispatcher_ack", &SessionClient::handleDispatcherAck},
	    {"radio_call", &SessionClient::handleRadio},
	    {"radio_stop", &SessionClient::handleRadio},
	    {"radio_msg", &SessionClient::handleRadio},
	    {"server_stopping", &SessionClient::handleServerStopping},
	};
	auto const msg = ParseServerMessage(text);
	if (false == msg.has_value() || rejected)
	{
		return;
	}
	if (auto const handler = handlers.find(msg->type); handler != handlers.end())
	{
		(this->*handler->second)(*msg);
	}
}

void SessionClient::handleConsistRejected(ServerMessage const &msg)
{
	std::string const reason = ReasonText(msg, STR("The vehicle you chose is already taken by another player."));
	showNotice(std::format("Multiplayer: {}", reason), 8.0f);
	refusedVehicles = msg.rejectedVehicles;
	addSystemMessage(reason);
}

void SessionClient::handleRejected(ServerMessage const &msg)
{
	logRemote(std::format("Multiplayer: the server refused a message {} {} ({})", msg.what, msg.eventName, msg.reason));
	addSystemMessage(RefusalText(msg));
	if (msg.what.starts_with("dispatcher_"))
	{
		dispatcherChanges.Came({DispatcherChange::Kind::refusal});
	}
}

void SessionClient::handlePlayerJoined(ServerMessage const &msg)
{
	if (RemotePlayer *rp = playerWith(msg.playerId, msg.login); rp != nullptr)
	{
		rp->login = msg.login;
		logRemote(std::format("Multiplayer: {} joined the scenery", rp->login));
	}
}

void SessionClient::handlePlayerLeft(ServerMessage const &msg)
{
	auto const it = remotePlayers.find(msg.playerId);
	if (it == remotePlayers.end())
	{
		return;
	}
	logRemote(std::format("Multiplayer: {} left the scenery", it->second.login));
	// the train stays for a while: it may be only the line of the player, who comes back at once then
	holdPlayer(it->second);
	// the vehicles the player had may have been refused to this one: asked for again
	if (!refusedVehicles.empty())
	{
		sentConsist.clear();
	}
}

void SessionClient::handlePlayerConsist(ServerMessage const &msg)
{
	RemotePlayer *rp = playerWith(msg.playerId, msg.login);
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
		setConsist(*rp, msg.consist);
	}
}

void SessionClient::handleChat(ServerMessage const &msg)
{
	if (IsPlayerMuted(msg.login) || msg.text.empty())
	{
		return;
	}
	ChatLine cm;
	cm.login = msg.login.empty() ? "?" : msg.login;
	cm.role = msg.role.empty() ? "driver" : msg.role;
	cm.text = msg.text;
	if (msg.time.size() >= 19 && msg.time[10] == 'T')
	{
		cm.time = msg.time.substr(11, 8);
	}
	appendChatEntry(chatMessages, std::move(cm), chatScroll);
}

void SessionClient::handleChatError(ServerMessage const &msg)
{
	addSystemMessage(ReasonText(msg, STR("The message can't be sent.")));
}

void SessionClient::handleMuteStatus(ServerMessage const &msg)
{
	muted = msg.muted;
	addSystemMessage(muted ? STR("An administrator has muted your account.") : STR("An administrator has unmuted your account."));
}

void SessionClient::handleRoleStatus(ServerMessage const &msg)
{
	role = msg.role.empty() ? "driver" : msg.role;
	addSystemMessage(IsDispatcher() ? STR("You are a dispatcher now.") : STR("You are a driver now."));
}

void SessionClient::handleDispatcherPresence(ServerMessage const &msg)
{
	dispatcherCount = msg.dispatcherCount;
}

void SessionClient::handleAdminStop(ServerMessage const &msg)
{
	adminStopped = msg.active;
	showNotice(adminStopped ? STR("!! STOPPED BY THE ADMINISTRATOR !!") : STR("The administrator lets you go on."), 10.0f);
}

void SessionClient::handleDispatcherEvent(ServerMessage const &msg)
{
	dispatcherChanges.Came({DispatcherChange::Kind::event, msg.eventName, 0, 0.0f, msg.seq});
}

void SessionClient::handleDispatcherLight(ServerMessage const &msg)
{
	dispatcherChanges.Came({DispatcherChange::Kind::light, msg.model, msg.index, msg.level, msg.seq});
}

// in the queue like the others, so that its number counts as run only after those before it
void SessionClient::handleDispatcherAck(ServerMessage const &msg)
{
	dispatcherChanges.Came({DispatcherChange::Kind::answer, {}, 0, 0.0f, msg.seq});
}

void SessionClient::handleServerStopping(ServerMessage const &)
{
	busyText = STR("The server is stopping.");
	addSystemMessage(busyText);
}

RemotePlayer *SessionClient::playerWith(std::string const &id, std::string const &login)
{
	if (id == playerId)
	{
		return nullptr;
	}
	auto it = remotePlayers.find(id);
	if (it == remotePlayers.end())
	{
		// one whose line was lost comes back under a new id, to the train which waits
		auto const lost = std::ranges::find_if(remotePlayers, [&login](auto const &entry) { return entry.second.leftFor.has_value() && entry.second.login == login; });
		if (lost != remotePlayers.end())
		{
			auto node = remotePlayers.extract(lost);
			node.key() = id;
			it = remotePlayers.insert(std::move(node)).position;
		}
	}
	if (it == remotePlayers.end())
	{
		if (remotePlayers.size() >= limits::players)
		{
			logRemote("Multiplayer: too many players, one more is left out", true);
			return nullptr;
		}
		it = remotePlayers.try_emplace(id).first;
	}
	it->second.id = id;
	it->second.leftFor.reset();
	return &it->second;
}

void SessionClient::holdPlayer(RemotePlayer &rp)
{
	if (rp.leftFor.has_value())
	{
		return;
	}
	rp.leftFor = 0.0;
	auto states = rp.targetState;
	for (auto &state : states)
	{
		state.vel = 0.0;
		state.horn = 0;
	}
	if (false == states.empty())
	{
		takeStates(rp, std::move(states));
	}
}

void SessionClient::forgetPlayers()
{
	for (auto &[id, rp] : remotePlayers)
	{
		despawnRemoteConsist(rp);
	}
	remotePlayers.clear();
}

void SessionClient::forgetLeftPlayers(double const dt)
{
	double const longest = authenticated ? limits::leftPlayerSeconds : limits::lostLineSeconds;
	for (auto it = remotePlayers.begin(); it != remotePlayers.end();)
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
		despawnRemoteConsist(rp);
		it = remotePlayers.erase(it);
	}
}

void SessionClient::setConsist(RemotePlayer &rp, std::vector<RemoteVehicleDescription> const &consist)
{
	// another player has taken a vehicle of the train which waited: that one won't come back to it
	for (auto it = remotePlayers.begin(); it != remotePlayers.end();)
	{
		if (&it->second == &rp || false == it->second.leftFor.has_value() || false == shareVehicle(it->second.consist, consist))
		{
			++it;
			continue;
		}
		despawnRemoteConsist(it->second);
		it = remotePlayers.erase(it);
	}
	rp.consist = consist;
	rp.statesMissing = false;
	rp.wanted.clear();
	rp.missingVehicles.clear();
	if (consist.empty())
	{
		rp.consistDirty = false;
		despawnRemoteConsist(rp);
		return;
	}
	for (auto const &desc : consist)
	{
		if (vehicleAssetsExist(desc.basedir, desc.typeName))
		{
			rp.wanted.push_back(desc);
			continue;
		}
		rp.missingVehicles.push_back(std::format("{}/{}", desc.basedir, desc.typeName));
		logRemote(std::format("Multiplayer: missing local vehicle {}/{} for player {}", desc.basedir, desc.typeName, rp.login));
	}
	rp.consistDirty = true;
}

void SessionClient::addSystemMessage(std::string text)
{
	ChatLine cm;
	cm.login = "SYSTEM";
	cm.text = std::move(text);
	cm.isSystem = true;
	appendChatEntry(chatMessages, std::move(cm), chatScroll);
}

void SessionClient::handleRadio(ServerMessage const &msg)
{
	// what a call sets off in the scenery happens in every game, whoever hears the call: it's so in the one of the player calling
	if (msg.type == "radio_call" && simulation::is_ready && radioEventLimit.Take())
	{
		simulation::Events.queue_receivers(msg.call == 1 ? radio_message::call1 : radio_message::call3, msg.pos);
	}
	if (IsPlayerMuted(msg.login) || simulation::Train == nullptr || simulation::Train->Occupied() == nullptr || !simulation::Train->Occupied()->RadioPowered() ||
	    simulation::Train->RadioChannel() != msg.channel)
	{
		return;
	}
	double const distance = glm::distance(simulation::Train->Dynamic()->GetPosition(), msg.pos);
	if (msg.type == "radio_call")
	{
		hearRadioCall(msg, distance);
	}
	else if (msg.type == "radio_stop")
	{
		hearRadioStop(msg, distance);
	}
	else
	{
		hearRadioMessage(msg, distance);
	}
}

void SessionClient::hearRadioCall(ServerMessage const &msg, double const distance)
{
	if (distance > RADIO_RANGE || !radioCallLimit.Take())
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

void SessionClient::hearRadioStop(ServerMessage const &msg, double const distance)
{
	if (simulation::Train->RadioChannel() == 10 || distance > RADIO_STOP_RANGE || !radioStopLimit.Take())
	{
		return;
	}
	for (TDynamicObject *v : collectLocalConsist())
	{
		v->RadioStop(msg.channel);
	}
}

void SessionClient::hearRadioMessage(ServerMessage const &msg, double const distance)
{
	if (distance > RADIO_RANGE || !radioMessageLimit.Take() || !soundFileExists(msg.sound))
	{
		return;
	}
	// with the folder in front of it the name is looked for there only
	std::string const file = std::string(paths::sounds) + stripSoundsPrefix(msg.sound);
	if (!radioSounds.contains(file) && radioSounds.size() >= limits::radioSounds)
	{
		logRemote("Multiplayer: too many different radio messages, this one isn't played", true);
		return;
	}
	radioSounds.insert(file);
	// where the sender was, with no range of its own: the distance is checked above
	sound_source src(sound_placement::internal, 0.0f);
	src.offset(glm::vec3(msg.pos));
	src.deserialize(file, sound_type::single);
	simulation::Train->radio_message(&src, msg.channel);
}

void SessionClient::handleAuthOk(ServerMessage const &msg)
{
	if (msg.protocol != protocolVersion)
	{
		ServerMessage mismatch;
		mismatch.type = "auth_error";
		mismatch.code = "protocol_mismatch";
		handleRefusal(mismatch);
		dropConnection("another version of the protocol", 1002);
		return;
	}
	authenticated = true;
	adminStopped = false;
	muted = msg.muted;
	role = msg.role.empty() ? "driver" : msg.role;
	dispatcherCount = msg.dispatcherCount;
	needTrackMap = msg.needTrackMap;
	trackMapSent = false;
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
	pingTimer = PING_INTERVAL;
	chatMessages.clear();
	playerId = msg.playerId;
	std::string const sceneryLabel = msg.scenery.empty() ? data_text_to_utf8(Global.SceneryFile) : msg.scenery;
	statusText = FormatText(STRN("Connected ({})"), sceneryLabel);

	addSystemMessage(playerCollisions ? STR("The trains of the players collide in this session.") : STR("The trains of the players don't collide in this session: they pass through each other."));
	if (IsUnencrypted())
	{
		addSystemMessage(STR("The connection to this server isn't encrypted: others on the network can read your password and change what you see."));
	}

	logRemote(std::format("Multiplayer: authenticated as \"{}\" in scenery \"{}\"",
	    msg.login.empty() ? EnsureUtf8(Global.multiplayer.login) : msg.login,
	    sceneryLabel));

	for (auto const &p : msg.players)
	{
		RemotePlayer *rp = playerWith(p.playerId, p.login);
		if (rp == nullptr)
		{
			continue;
		}
		rp->login = p.login;
		if (rp->consist != p.consist)
		{
			setConsist(*rp, p.consist);
		}
		if (!p.state.empty())
		{
			takeStates(*rp, p.state);
		}
	}
	if (simulation::is_ready)
	{
		sendLocalConsistIfChanged();
		sendLocalState();
	}
}

// only what the windows of the map can do: any other event of the scenery, or a light of any model, isn't the dispatcher's
void SessionClient::runDispatcherChange(DispatcherChange const &change)
{
	bool const light = change.kind == DispatcherChange::Kind::light;
	auto const name = light ? nameHere(change.name, mapHasSignalModel) : nameHere(change.name, mapLaunchesEvent);
	command_relay relay;
	if (false == name.has_value())
	{
		logRemote(std::format("Multiplayer: dispatcher's {} \"{}\" isn't on the map, ignored", light ? "light" : "event", CleanText(change.name, limits::nameBytes)), true);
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

void SessionClient::applyDispatcherChanges()
{
	for (std::size_t applied = 0; applied < limits::dispatcherChangesPerFrame && dispatcherChanges.Waiting() > 0; ++applied)
	{
		if (auto const change = dispatcherChanges.Take(); change.has_value())
		{
			runDispatcherChange(*change);
		}
	}
}

void SessionClient::handlePlayerState(ServerMessage const &msg)
{
	if (msg.playerId == playerId || msg.states.empty())
	{
		return;
	}
	auto it = remotePlayers.find(msg.playerId);
	if (it == remotePlayers.end())
	{
		return;
	}
	takeStates(it->second, msg.states);
}

void SessionClient::takeStates(RemotePlayer &rp, std::vector<RemoteVehicleState> states)
{
	if (rp.hasState)
	{
		// on from where they are drawn; one which wasn't drawn begins at its new state
		rp.prevState = rp.renderedState;
		rp.clock.StateCame();
	}
	else
	{
		rp.prevState = states;
		rp.clock.Restart();
		rp.hasState = true;
	}
	rp.targetState = std::move(states);
	if (rp.statesMissing && std::ranges::all_of(rp.wanted, [&rp](RemoteVehicleDescription const &desc) { return desc.typeName.empty() || findState(rp.targetState, desc.name) != nullptr; }))
	{
		rp.statesMissing = false;
		rp.consistDirty = true;
	}
}

void SessionClient::sendAuth()
{
	nlohmann::json msg{
	    {"type", "auth"},
	    {"protocol", protocolVersion},
	    {"login", EnsureUtf8(Global.multiplayer.login)},
	    {"scenery", data_text_to_utf8(Global.SceneryFile)},
	    {"epoch", roomEpoch},
	    {"last_seq", dispatcherChanges.Last()}};
	if (sessionToken.empty())
	{
		msg["password"] = EnsureUtf8(Global.multiplayer.password);
	}
	else
	{
		msg["token"] = sessionToken;
	}
	send(msg);
}

std::vector<TDynamicObject *> SessionClient::collectLocalConsist() const
{
	// a passenger's own train goes on being sent: left out for a while, it would jump for the server and the others
	TDynamicObject *lead = simulation::Train ? simulation::Train->Dynamic() : nullptr;
	if (!lead && !riding && !Global.local_start_vehicle.empty() && Global.local_start_vehicle != "ghostview")
	{
		lead = simulation::Vehicles.find(Global.local_start_vehicle);
	}
	if (!lead)
	{
		return {};
	}

	// what is coupled to it, from its front to its rear. not what only stands near, least of all the train of another player: the
	// games would send each other's vehicles back and forth as their own
	std::vector<TDynamicObject *> consist = coupledFrom(*lead, VehicleEnd::front);
	std::ranges::reverse(consist);
	consist.push_back(lead);
	for (TDynamicObject *v : coupledFrom(*lead, VehicleEnd::rear))
	{
		if (std::ranges::find(consist, v) == consist.end())
		{
			consist.push_back(v);
		}
	}
	return consist;
}

// as every game of the session has them: by their order in the scenery, whatever was driven, hidden or made since
void SessionClient::readSceneryNames()
{
	std::vector<SceneryVehicle> vehicles;
	auto const &all = simulation::Vehicles.sequence();
	for (std::size_t index = 0; index < all.size(); ++index)
	{
		if (TDynamicObject *v = all[index]; v != nullptr && false == v->isRemote)
		{
			vehicles.push_back({v, sentName(v->name()), simulation::Vehicles.order(index)});
		}
	}
	sceneryNames.Read(std::move(vehicles));
}

std::vector<std::string> SessionClient::sentNames(std::vector<TDynamicObject *> const &consist)
{
	if (sceneryNames.Empty())
	{
		readSceneryNames();
	}
	std::vector<std::string> names;
	for (TDynamicObject const *v : consist)
	{
		auto name = sceneryNames.NameOf(v);
		if (name.empty())
		{
			// made in this game only: nobody else has one to stand for
			name = std::format("{}#{}-{}", sentName(v->name()), playerId, names.size());
		}
		names.push_back(std::move(name));
	}
	return names;
}

void SessionClient::sendLocalConsistIfChanged()
{
	auto const consist = collectLocalConsist();
	if (consist.empty())
	{
		return;
	}

	std::vector<TDynamicObject const *> ptrs(consist.begin(), consist.end());
	if (ptrs == sentConsist)
	{
		return;
	}
	sentConsist = std::move(ptrs);
	// the server answers again if it still refuses some
	refusedVehicles.clear();

	if (consist.size() > limits::vehiclesPerConsist)
	{
		addSystemMessage(FormatText(STRN("Your train has more than {} vehicles: the other players don't see the rest of it."), limits::vehiclesPerConsist));
	}
	auto names = sentNames(consist);
	std::vector<RemoteVehicleDescription> vehicles;
	for (std::size_t i = 0; i < std::min(consist.size(), limits::vehiclesPerConsist); ++i)
	{
		TDynamicObject const &v = *consist[i];
		vehicles.push_back({std::move(names[i]), EnsureUtf8(v.mpBasedir), EnsureUtf8(v.mpSkin), EnsureUtf8(v.type_name()), v.iDirection == 0, v.GetLength()});
	}
	send({{"type", "consist"}, {"vehicles", wire::ConsistJson(vehicles)}});
}

void SessionClient::sendLocalState()
{
	auto const consist = collectLocalConsist();
	if (consist.empty())
	{
		return;
	}
	auto names = sentNames(consist);
	std::vector<RemoteVehicleState> states;
	for (std::size_t i = 0; i < std::min(consist.size(), limits::vehiclesPerConsist); ++i)
	{
		states.push_back(state_of(*consist[i], std::move(names[i])));
	}
	send({{"type", "state"}, {"t", steadyMilliseconds()}, {"vehicles", wire::StatesJson(states)}});
}

void SessionClient::spawnRemoteConsist(RemotePlayer &rp)
{
	if (!rp.hasState || rp.targetState.empty() || rp.consist.empty())
	{
		return;
	}
	rp.consistDirty = false;
	rp.statesMissing = false;
	rp.respawnDelay = 0.0;
	rememberScenery(rp);

	// the vehicles of the consist before: those of the same kind stand in again where they are
	std::vector<TDynamicObject *> previous = std::move(rp.vehicles);
	previous.insert(previous.end(), rp.leaving.begin(), rp.leaving.end());
	rp.leaving.clear();
	rp.vehicles.clear();
	rp.vehicleNames.clear();
	rp.placing.clear();
	rp.renderedState.clear();
	for (RemoteVehicleDescription &desc : rp.wanted)
	{
		if (desc.typeName.empty())
		{
			continue; // given up
		}
		RemoteVehicleState const *st = findState(rp.targetState, desc.name);
		if (st == nullptr)
		{
			// the states which came are those of the consist before: it's made with the next ones
			rp.statesMissing = true;
			continue;
		}
		TDynamicObject *vehicle = takeRemoteVehicle(rp, previous, desc, *st);
		if (vehicle == nullptr)
		{
			continue;
		}
		rp.vehicles.push_back(vehicle);
		rp.vehicleNames.push_back(desc.name);
		rp.placing.emplace_back();
		vehicle->SetRemoteTransform(st->pos, st->front, st->up, st->left);
		placeRemoteVehicle(*vehicle, *st, st->pos, st->front, rp.placing.back(), rp.searchLimit);
	}
	// the vehicles of this scenery the player drives go once their stand-ins are on the tracks, and the stand-ins left over
	// after that: the sections they leave don't show free in between
	if (rp.consistDirty || rp.statesMissing)
	{
		// not all are made yet, it goes on in the next frame, or once the states are here
		rp.leaving = std::move(previous);
		return;
	}
	hideClaimedScenery(rp, previous);
	for (TDynamicObject *v : previous)
	{
		rp.motion.erase(v);
		rp.trackEvents.erase(v);
		parkRemoteVehicle(v);
	}
}

void SessionClient::giveUpVehicle(RemotePlayer &rp, RemoteVehicleDescription &desc) const
{
	rp.missingVehicles.push_back(std::format("{}/{}", desc.basedir, desc.typeName));
	desc.typeName.clear();
}

TDynamicObject *SessionClient::takeRemoteVehicle(RemotePlayer &rp, std::vector<TDynamicObject *> &previous, RemoteVehicleDescription &desc, RemoteVehicleState const &st)
{
	auto const kind = [&desc](TDynamicObject const *v) { return v != nullptr && same_kind(*v, desc); };
	if (auto const it = std::ranges::find_if(previous, kind); it != previous.end())
	{
		TDynamicObject *vehicle = *it;
		previous.erase(it);
		return vehicle;
	}
	// one taken off the tracks before, hidden until it's placed
	if (auto const it = std::ranges::find_if(vehiclePool, kind); it != vehiclePool.end())
	{
		TDynamicObject *vehicle = *it;
		vehiclePool.erase(it);
		return vehicle;
	}
	if (!rp.vehicleLimit.Ready() || !vehicleLimit.Ready())
	{
		// one after another over the frames, the loading of a whole train at once would stop the game
		rp.consistDirty = true;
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
	if (vehicleBudget.Spent(rp.login))
	{
		if (!rp.budgetTold)
		{
			rp.budgetTold = true;
			addSystemMessage(FormatText(STRN("Too many vehicles were made for other players in this session, new ones of {} aren't shown."), rp.login));
		}
		giveUpVehicle(rp, desc);
		return nullptr;
	}
	rp.vehicleLimit.Take();
	vehicleLimit.Take();
	vehicleBudget.Count(rp.login);
	// made on the track of its front axle, then put where it is (placeRemoteVehicle())
	TTrack *track = (*places)[0].track;
	double const half_length = 0.5 * (desc.length > 0.0 ? desc.length : 20.0);
	auto *vehicle = new TDynamicObject();
	vehicle->isRemote = true; // before Init(), which puts it on the track without moving along the tracks then
	std::string const unique_name = std::format("mp_{}", ++spawnedCount);
	double const len = vehicle->Init(
	    unique_name,
	    desc.basedir,
	    desc.skin,
	    desc.typeName,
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
		giveUpVehicle(rp, desc);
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

void SessionClient::parkRemoteVehicle(TDynamicObject *v)
{
	if (v == nullptr)
	{
		return;
	}
	if (passengerVehicle == v)
	{
		// the player is a passenger of nothing until the driver mode takes the camera off the vehicle, which may be another player's by then
		passengerVehicle = nullptr;
	}
	v->StopRemoteSounds();
	v->Hide();
	v->SetCollides(false);
	vehiclePool.push_back(v);
}

void SessionClient::rememberScenery(RemotePlayer &rp) const
{
	if (false == rp.leftScenery.empty())
	{
		return; // the consist is being made, over several frames
	}
	for (std::size_t i = 0; i < rp.vehicles.size(); ++i)
	{
		TDynamicObject const *standIn = rp.vehicles[i];
		TDynamicObject *v = sceneryNames.Find(rp.vehicleNames[i]);
		if (standIn != nullptr && false == standIn->IsHidden() && std::ranges::find(rp.shadowedScenery, v) != rp.shadowedScenery.end())
		{
			rp.leftScenery.push_back({v, standIn->AxlePlaces(), standIn->GetPosition(), standIn->VectorFront()});
		}
	}
}

// the vehicles of this scenery the player drives, to be hidden or hidden already
std::vector<TDynamicObject *> SessionClient::claimedScenery(RemotePlayer const &rp)
{
	if (sceneryNames.Empty())
	{
		readSceneryNames();
	}
	auto const localConsist = collectLocalConsist();
	auto const shadowed = [&rp](TDynamicObject const *v) { return std::ranges::find(rp.shadowedScenery, v) != rp.shadowedScenery.end(); };
	std::vector<TDynamicObject *> claimed;
	std::vector<TDynamicObject *> seen;
	int trains = 0;
	for (auto const &desc : rp.consist)
	{
		TDynamicObject *v = sceneryNames.Find(desc.name);
		if (v == nullptr || std::ranges::find(localConsist, v) != localConsist.end())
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
			auto const train = coupledConsist(v);
			seen.insert(seen.end(), train.begin(), train.end());
			++trains;
		}
		claimed.push_back(v);
	}
	// a player drives one train, put together of a few at most: nobody can make every train of the scenery vanish by naming them
	if (trains > limits::claimedTrains)
	{
		logRemote(std::format("Multiplayer: player {} drives vehicles of too many trains of the scenery; no more are hidden", rp.login), true);
		std::erase_if(claimed, [&shadowed](TDynamicObject const *v) { return false == shadowed(v); });
	}
	return claimed;
}

void SessionClient::hideClaimedScenery(RemotePlayer &rp, std::vector<TDynamicObject *> const &leaving)
{
	auto const claimed = claimedScenery(rp);
	auto const isClaimed = [&claimed](TDynamicObject const *v) { return std::ranges::find(claimed, v) != claimed.end(); };
	// those no longer driven stay where the player left them
	auto const left = std::exchange(rp.leftScenery, {});
	std::vector<ReturningVehicle> returned;
	for (TDynamicObject *v : rp.shadowedScenery)
	{
		if (isClaimed(v))
		{
			continue;
		}
		auto const place = std::ranges::find(left, v, &ReturningVehicle::vehicle);
		returned.push_back(place != left.end() ? *place : ReturningVehicle{v, std::nullopt, v->GetPosition(), v->VectorFront()});
	}
	rp.shadowedScenery = claimed;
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
			if (TDynamicObject *next = coupledAt(*v, end); next != nullptr && false == isClaimed(next))
			{
				cutCouplings.Cut(*v, end);
				checkDrivers({next});
			}
		}
		v->StopRemoteSounds();
		v->Hide();
	}
	showScenery(returned, leaving);
}

void SessionClient::showScenery(std::vector<ReturningVehicle> const &vehicles, std::vector<TDynamicObject *> const &leaving)
{
	if (vehicles.empty())
	{
		return;
	}
	std::vector<TDynamicObject *> blocked;
	for (auto const &back : vehicles)
	{
		if (placeTaken(back, leaving))
		{
			blocked.push_back(back.vehicle);
		}
	}
	// those coupled together come back together
	std::vector<TDynamicObject *> shown;
	std::vector<ReturningVehicle> waiting;
	for (auto const &back : vehicles)
	{
		auto const train = coupledConsist(back.vehicle);
		if (std::ranges::any_of(train, [&blocked](TDynamicObject const *v) { return std::ranges::find(blocked, v) != blocked.end(); }))
		{
			waiting.push_back(back);
			continue;
		}
		// but not with those a player still drives
		for (auto const end : {VehicleEnd::front, VehicleEnd::rear})
		{
			if (TDynamicObject const *next = coupledAt(*back.vehicle, end); next != nullptr && next->IsHidden() && std::ranges::find(vehicles, next, &ReturningVehicle::vehicle) == vehicles.end())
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
	checkDrivers(changed);
}

void SessionClient::despawnRemoteConsist(RemotePlayer &rp)
{
	for (auto const *vehicles : {&rp.vehicles, &rp.leaving})
	{
		for (TDynamicObject *v : *vehicles)
		{
			parkRemoteVehicle(v);
		}
	}
	rp.vehicles.clear();
	rp.leaving.clear();
	rp.motion.clear();
	rp.trackEvents.clear();
	rp.vehicleNames.clear();
	rp.placing.clear();

	std::vector<ReturningVehicle> home;
	for (TDynamicObject *v : std::exchange(rp.shadowedScenery, {}))
	{
		home.push_back({v, std::nullopt, v->GetPosition(), v->VectorFront()});
	}
	rp.leftScenery.clear();
	showScenery(home);
}

void SessionClient::updateRemotePlayers(double dt)
{
	if (!simulation::is_ready)
	{
		return;
	}
	forgetLeftPlayers(dt);
	for (auto &[id, rp] : remotePlayers)
	{
		updateRemotePlayer(rp, dt);
	}
	waitingSceneryTimer += dt;
	if (waitingSceneryTimer >= SCENERY_RETRY)
	{
		waitingSceneryTimer = 0.0;
		showScenery(std::exchange(waitingScenery, {}));
	}
}

void SessionClient::updateRemotePlayer(RemotePlayer &rp, double dt)
{
	if (!rp.hasState || rp.consist.empty())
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
			rp.consistDirty = true;
		}
	}
	if (rp.consistDirty)
	{
		spawnRemoteConsist(rp);
	}
	if (rp.vehicles.empty())
	{
		return;
	}

	rp.clock.Advance(dt);
	rp.renderedState.resize(rp.vehicles.size());
	for (std::size_t i = 0; i < rp.vehicles.size(); ++i)
	{
		moveRemoteVehicle(rp, i, dt);
	}
}

void SessionClient::moveRemoteVehicle(RemotePlayer &rp, std::size_t const index, double const dt)
{
	TDynamicObject *v = rp.vehicles[index];
	RemoteVehicleState const *dst = findState(rp.targetState, rp.vehicleNames[index]);
	if (v == nullptr || dst == nullptr)
	{
		return;
	}
	RemoteVehicleState const *src = findState(rp.prevState, rp.vehicleNames[index]);
	auto drawn = DrawnState(src != nullptr ? *src : *dst, *dst, rp.clock);
	v->SetRemoteTransform(drawn.pos, drawn.front, drawn.up, drawn.left);
	bool const on_track = placeRemoteVehicle(*v, *dst, drawn.pos, drawn.front, rp.placing[index], rp.searchLimit);
	glm::dvec3 const position = drawn.pos;
	rp.renderedState[index] = std::move(drawn);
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
	updateCollisions(*v, motion);
	v->ApplyRemoteState(*dst);
	v->UpdateRemote(dt);
	if (on_track && false == rp.leftFor.has_value())
	{
		rp.trackEvents[v].Placed(*v, dst->vel / 3.6, dst->driver);
	}
}

// where the server has the players' trains collide, one takes part only while it moves as a vehicle does, and from a place where
// nothing stands: one which appears in the player's train or jumps into it would throw the train off the track
void SessionClient::updateCollisions(TDynamicObject &v, MotionCheck &motion) const
{
	if (!playerCollisions || !motion.Steady())
	{
		v.SetCollides(false);
	}
	else if (!v.Collides())
	{
		if (runsIntoLocal(v))
		{
			motion.Postpone();
		}
		else
		{
			v.SetCollides(true);
		}
	}
}

std::vector<RemotePlayerSummary> SessionClient::RemotePlayersSummary() const
{
	std::vector<RemotePlayerSummary> out;
	out.reserve(remotePlayers.size());
	for (auto const &[id, rp] : remotePlayers)
	{
		RemotePlayerSummary s;
		s.login = rp.login;
		s.missingVehicles = rp.missingVehicles;
		for (size_t i = 0; i < rp.consist.size(); ++i)
		{
			if (i > 0)
			{
				s.consistLabel += " + ";
			}
			s.consistLabel += rp.consist[i].typeName;
		}
		if (!rp.vehicles.empty() && rp.vehicles[0] != nullptr)
		{
			s.position = rp.vehicles[0]->GetPosition();
			s.hasPosition = true;
			if (rp.vehicles[0]->physics != nullptr)
			{
				s.speedKmh = rp.vehicles[0]->physics->Vel;
			}
		}
		else if (rp.hasState && !rp.targetState.empty())
		{
			s.position = rp.targetState[0].pos;
			s.speedKmh = rp.targetState[0].vel;
			s.hasPosition = true;
		}
		out.push_back(std::move(s));
	}
	std::ranges::sort(out, [](RemotePlayerSummary const &a, RemotePlayerSummary const &b) {
		return a.login < b.login;
	});
	return out;
}

void SessionClient::SendChat(std::string const &text)
{
	if (!authenticated || !socket.IsConnected() || muted)
	{
		return;
	}
	std::string const clean = CleanText(text, 300);
	if (clean.empty())
	{
		return;
	}
	nlohmann::json msg{
	    {"type", "chat"},
	    {"text", clean}};
	send(msg);
}

bool SessionClient::ConsumeChatScroll() noexcept
{
	bool const v = chatScroll;
	chatScroll = false;
	return v;
}

void SessionClient::MutePlayer(std::string const &login, bool const mute)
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

bool SessionClient::IsPlayerMuted(std::string const &login) const
{
	return mutedLogins.contains(login);
}

bool SessionClient::RefuseMove()
{
	if (!running || rejected)
	{
		return false;
	}
	showNotice(STR("The train can't be moved by hand in a multiplayer session: the server would take it for cheating."), 5.0f);
	return true;
}

bool SessionClient::RefuseSave()
{
	if (!Global.multiplayer.enabled)
	{
		return false;
	}
	showNotice(STR("The game can't be saved in a multiplayer session: the trains of the other players would be missing in it."), 5.0f);
	return true;
}

bool SessionClient::RefuseSignalChange()
{
	if (!running || rejected)
	{
		return false;
	}
	if (IsDispatcher() && !(authenticated && socket.IsConnected()))
	{
		showNotice(STR("There is no connection to the server: the switches and signals can't be changed until it's back."), 5.0f);
		return true;
	}
	return HasDispatchers() && !IsDispatcher();
}

void SessionClient::SetPassengerMode(bool passenger, TDynamicObject *target)
{
	riding = passenger;
	passengerVehicle = passenger ? target : nullptr;
}

bool SessionClient::IsVehicleDrivenByRemote(TDynamicObject const *v) const
{
	if (!v)
	{
		return false;
	}
	if (v->isRemote)
	{
		return true;
	}
	// those hidden for the player, not all that the player names: nobody can lock the vehicles of the scenery by naming them
	return std::ranges::any_of(remotePlayers, [v](auto const &entry) { return std::ranges::find(entry.second.shadowedScenery, v) != entry.second.shadowedScenery.end(); });
}

bool SessionClient::IsLocalVehicle(TDynamicObject const *v) const
{
	if (v == nullptr || !authenticated)
	{
		return false;
	}
	auto const consist = collectLocalConsist();
	return std::ranges::find(consist, v) != consist.end();
}

void SessionClient::SendDispatcherEvent(std::string const &eventName)
{
	if (!authenticated || !socket.IsConnected() || !IsDispatcher() || eventName.empty())
	{
		return;
	}
	auto name = data_text_to_utf8(eventName);
	send({{"type", "dispatcher_event"}, {"event", name}});
	dispatcherChanges.Sent({DispatcherChange::Kind::event, std::move(name)});
}

void SessionClient::SendDispatcherLight(std::string const &modelName, int index, float level)
{
	if (!authenticated || !socket.IsConnected() || !IsDispatcher() || modelName.empty())
	{
		return;
	}
	auto name = data_text_to_utf8(modelName);
	send({{"type", "dispatcher_light"}, {"model", name}, {"index", index}, {"level", level}});
	dispatcherChanges.Sent({DispatcherChange::Kind::light, std::move(name), index, level});
}

void SessionClient::SendRadioCall(int callNum, int channel, glm::dvec3 const &pos)
{
	if (!authenticated || !socket.IsConnected())
	{
		return;
	}
	nlohmann::json msg{{"type", "radio_call"}, {"call", callNum}, {"channel", channel}, {"pos", {pos.x, pos.y, pos.z}}};
	send(msg);
}

void SessionClient::SendRadioStop(int channel, glm::dvec3 const &pos)
{
	if (!authenticated || !socket.IsConnected())
	{
		return;
	}
	nlohmann::json msg{{"type", "radio_stop"}, {"channel", channel}, {"pos", {pos.x, pos.y, pos.z}}};
	send(msg);
}

void SessionClient::SendRadioMsg(std::string const &soundName, int channel, glm::dvec3 const &pos)
{
	if (!authenticated || !socket.IsConnected() || soundName.empty())
	{
		return;
	}
	nlohmann::json msg{{"type", "radio_msg"}, {"sound", EnsureUtf8(soundName)}, {"channel", channel}, {"pos", {pos.x, pos.y, pos.z}}};
	send(msg);
}

void SessionClient::sendTrackMapIfNeeded()
{
	if (!needTrackMap || trackMapSent || !authenticated || !socket.IsConnected())
	{
		return;
	}
	trackMapSent = true;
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
