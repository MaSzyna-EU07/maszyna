#include "stdafx.h"
#include "scripting/lua.h"
#include "utilities/Globals.h"
#include "world/Event.h"
#include "utilities/Logs.h"
#include "world/MemCell.h"
#include "vehicle/Driver.h"
#include "simulation/simulation.h"
#include "scripting/luasandbox.h"
#include "utilities/utilities.h"
#include "physics/vehicle.h"
#include "vehicle/cabdefinitions.h"
#include "world/Track.h"
#include "model/AnimModel.h"
#include "rendering/renderer.h"

#include <algorithm>
#include <cmath>
#include <map>
#include <memory>
#include <string_view>
#include <unordered_set>

#include <string_view>

lua::lua()
{
    state = luaL_newstate();
    if (!state)
        throw std::runtime_error("cannot create lua state");
    lua_atpanic(state, atpanic);
    // sandboxed as the script screens are: no io, ffi, debug, require or load*, and of os only the clock.
    // lua.fulllibraries in eu07.ini opens the rest when the scenery loads its first script (interpret())
    lua_sandbox::open_safe_libraries(state);
    lua_sandbox::open_clock_library(state);
    // the events, tracks, isolated circuits, vehicles and memcells a script holds: a userdata of a metatable of each
    // kind, which the functions check
    lua_sandbox::open_handles(state);

	static constexpr luaL_Reg api[] =
	{
		{"event_create", scriptapi_event_create},
		{"event_find", scriptapi_event_find},
		{"event_exists", scriptapi_event_exists},
		{"event_getname", scriptapi_event_getname},
		{"event_dispatch", scriptapi_event_dispatch},
		{"event_dispatch_n", scriptapi_event_dispatch_n},
		{"track_find", scriptapi_track_find},
		{"track_isoccupied", scriptapi_track_isoccupied},
		{"track_isoccupied_n", scriptapi_track_isoccupied_n},
		{"isolated_find", scriptapi_isolated_find},
		{"isolated_isoccupied", scriptapi_isolated_isoccupied},
		{"isolated_isoccupied_n", scriptapi_isolated_isoccupied_n},
		{"isolated_getlength", scriptapi_isolated_getlength},
		{"train_getname", scriptapi_train_getname},
		{"dynobj_getname", scriptapi_dynobj_getname},
		{"dynobj_putvalues", scriptapi_dynobj_putvalues},
		{"dynobj_settimetable", scriptapi_dynobj_settimetable},
		{"dynobj_getnextisolated", scriptapi_dynobj_getnextisolated},
		{"dynobj_getcabs", scriptapi_dynobj_getcabs},
		{"dynobj_getlength", scriptapi_dynobj_getlength},
		{"dynobj_getenginetype", scriptapi_dynobj_getenginetype},
		{"dynobj_getvelocity", scriptapi_dynobj_getvelocity},
		{"dynobj_getcoupler", scriptapi_dynobj_getcoupler},
		{"spawn_trainset", scriptapi_spawn_trainset},
		{"model_settexture_n", scriptapi_model_settexture_n},
		{"memcell_find", scriptapi_memcell_find},
		{"memcell_read", scriptapi_memcell_read},
		{"memcell_read_n", scriptapi_memcell_read_n},
		{"memcell_update", scriptapi_memcell_update},
		{"memcell_update_n", scriptapi_memcell_update_n},
		{"random", scriptapi_random},
		{"writelog", scriptapi_writelog},
		{"writeerrorlog", scriptapi_writeerrorlog},
		{nullptr, nullptr}
	};
	luaL_register(state, "eu07.events", api);
	lua_pop(state, 1);
	// eu07.read_file, eu07.write_file and eu07.read_data_file, the files of the scenery in place of io
	lua_sandbox::open_file_library(state, &files);
}

lua::~lua()
{
    lua_close(state);
    state = nullptr;
}

std::string lua::get_error() const
{
	auto const *error = lua_tostring(state, -1);
	return error ? error : "unknown error";
}

void lua::interpret(const std::string &folder, const std::string &file)
{
	m_scripted = true;
	if (Global.lua_fulllibraries && !full_libraries) {
		// all of LuaJIT's libraries, as before the sandbox: the scripts may then reach files, programs and ffi
		luaL_openlibs(state);
		full_libraries = true;
		WriteLog("lua: lua.fulllibraries is on, the scenery scripts run with all libraries (io, os, ffi, require...)", logtype::lua);
	}
	// the scripts read the files of the scenery folder, and write theirs into a folder of the scenery among the
	// player's files (%APPDATA%/MaSzyna, ~/.config/MaSzyna), never into the game
	files.scenery = folder;
	if (auto data = lua_sandbox::scenery_data_folder(user_config_path("scenery_data"), Global.SceneryFile); data != files.data) {
		files.data = std::move(data);
		auto const name = files.data.u8string();
		if (!name.empty())
			WriteLog("lua: the scenery scripts write their files (eu07.write_file) to \"" + std::string(name.begin(), name.end()) + "\"", logtype::lua);
	}
	// a relative path inside the scenery folder, a file of text, run in protected mode: a script that fails stops
	// there, and the scenery goes on loading
	if (auto const error = lua_sandbox::run_script_file(state, folder, file)) {
		ErrorLog("lua: " + *error, logtype::lua);
	}
}

int lua::atpanic(lua_State *s)
{
	auto const *err = lua_tostring(s, -1);
	ErrorLog(std::string("lua: Runtime error: ") + (err ? err : "unknown error"), logtype::lua);
    return 0;
}

/// Dereferences the function handler from the Lua registry.
void lua::unref(lua_State *L, const int ref)
{
	luaL_unref(L, LUA_REGISTRYINDEX, ref);
}

namespace {

struct event_call {
	int handler;
	basic_event *event;
	TDynamicObject *activator;
};

// calls the handler of the event (event_call) with the handles of the event and its activator (nil when there is none)
int call_handler(lua_State *L)
{
	auto const &call = *static_cast<event_call const *>(lua_touserdata(L, 1));
	lua_rawgeti(L, LUA_REGISTRYINDEX, call.handler);
	lua_sandbox::push_handle(L, lua_sandbox::handle_kind::event, call.event);
	lua_sandbox::push_handle(L, lua_sandbox::handle_kind::vehicle, call.activator);
	lua_call(L, 2, 0);
	return 0;
}

} // namespace

/// Executes the callback function of an event created with `scriptapi_event_create`.
void lua::dispatch_event(lua_State *L, const int handler, basic_event *event, const TDynamicObject *activator)
{
	event_call call{handler, event, const_cast<TDynamicObject *>(activator)};
	// in protected mode, the handles made as well: a handler that fails is logged, and the simulation goes on
	if (lua_cpcall(L, call_handler, &call) != 0) {
		auto const *error = lua_tostring(L, -1);
		ErrorLog("lua: event " + (event ? event->m_name : std::string("?")) + ": " + (error ? error : "unknown error"), logtype::lua);
		lua_pop(L, 1);
	}
}

void lua::push_memcell_values(lua_State *L, const TMemCell *mc)
{
	lua_createtable(L, 0, 3);
	lua_pushstring(L, "str");
	lua_pushstring(L, mc ? mc->Text().c_str() : nullptr);
	lua_settable(L, -3);
	lua_pushstring(L, "num1");
	lua_pushnumber(L, mc ? mc->Value1() : 0.0);
	lua_settable(L, -3);
	lua_pushstring(L, "num2");
	lua_pushnumber(L, mc ? mc->Value2() : 0.0);
	lua_settable(L, -3);
}

memcell_values lua::get_memcell_values(lua_State *L, int idx)
{
	// For negative indices, we need to account for the extra item that is the key name/value extracted from the table.
	if (idx < 0)
		idx--;
	luaL_checktype(L, idx, LUA_TTABLE);
	// no text in the table is an empty one: the memcell and the vehicle take the text as a string. copied: the text of
	// a number is made on the stack, and gone with it
	memcell_values mc{"", 0.0, 0.0};
	lua_pushstring(L, "str");
	lua_gettable(L, idx);
	if (lua_isstring(L, -1)) {
		std::size_t length = 0;
		auto const *text = lua_tolstring(L, -1, &length);
		mc.str.assign(text, length);
	}
	lua_pop(L, 1);
	lua_pushstring(L, "num1");
	lua_gettable(L, idx);
	if (lua_isnumber(L, -1))
		mc.num1 = lua_tonumber(L, -1);
	lua_pop(L, 1);
	lua_pushstring(L, "num2");
	lua_gettable(L, idx);
	if (lua_isnumber(L, -1))
		mc.num2 = lua_tonumber(L, -1);
	lua_pop(L, 1);
	return mc;
}

int lua::scriptapi_event_create(lua_State *L)
{
	std::string name = luaL_checkstring(L, 1);
	double delay = lua_tonumber(L, 2);
	double randomdelay = lua_tonumber(L, 3);
	lua_pushvalue(L, 4);
	int funcRef = luaL_ref(L, LUA_REGISTRYINDEX);

	auto made = std::make_unique<lua_event>(L, funcRef);
	made->m_name = name;
	made->m_delay = delay;
	made->m_delayrandom = randomdelay;
	// one the table doesn't take (a second of a name which keeps the first only) goes with its function
	if (false == simulation::Events.insert(made.get()))
	{
		return 0;
	}
	basic_event *event = made.release();
	lua_sandbox::push_handle(L, lua_sandbox::handle_kind::event, event);
	return 1;
}

int lua::scriptapi_event_find(lua_State *L)
{
	std::string name = luaL_checkstring(L, 1);
	basic_event *foundevent = simulation::Events.FindEvent(name);
	if (foundevent)
	{
		lua_sandbox::push_handle(L, lua_sandbox::handle_kind::event, foundevent);
		return 1;
	}
	ErrorLog("lua: missing event: " + name);
	return 0;
}

int lua::scriptapi_event_exists(lua_State *L)
{
	std::string name = luaL_checkstring(L, 1);
	basic_event *foundevent = simulation::Events.FindEvent(name);
	lua_pushboolean(L, foundevent != nullptr);
	return 1;
}

int lua::scriptapi_event_getname(lua_State *L)
{
	auto *event = lua_sandbox::check_handle<basic_event>(L, 1, lua_sandbox::handle_kind::event);
	if (event)
	{
		lua_pushstring(L, event->m_name.c_str());
		return 1;
	}
	return 0;
}

int lua::scriptapi_event_dispatch(lua_State *L)
{
	auto *event = lua_sandbox::check_handle<basic_event>(L, 1, lua_sandbox::handle_kind::event);
	auto *activator = lua_sandbox::check_handle<TDynamicObject>(L, 2, lua_sandbox::handle_kind::vehicle);
	double delay = lua_tonumber(L, 3);
	if (event)
		simulation::Events.AddToQuery(event, activator, delay);
	return 0;
}

int lua::scriptapi_event_dispatch_n(lua_State *L)
{
	std::string name = luaL_checkstring(L, 1);
	auto *activator = lua_sandbox::check_handle<TDynamicObject>(L, 2, lua_sandbox::handle_kind::vehicle);
	double delay = lua_tonumber(L, 3);
	basic_event *foundevent = simulation::Events.FindEvent(name);
	if (foundevent)
		simulation::Events.AddToQuery(foundevent, activator, delay);
	else
		ErrorLog("lua: missing event: " + name);
	return 0;
}

int lua::scriptapi_track_find(lua_State *L)
{
	std::string name = luaL_checkstring(L, 1);
	TTrack *track = simulation::Paths.find(name);
	if (track)
	{
		lua_sandbox::push_handle(L, lua_sandbox::handle_kind::track, track);
		return 1;
	}
	ErrorLog("lua: missing track: " + name);
	return 0;
}

int lua::scriptapi_track_isoccupied(lua_State *L)
{
	auto *track = lua_sandbox::check_handle<TTrack>(L, 1, lua_sandbox::handle_kind::track);
	if (track)
	{
		lua_pushboolean(L, !track->IsEmpty());
		return 1;
	}
	return 0;
}

int lua::scriptapi_track_isoccupied_n(lua_State *L)
{
	std::string name = luaL_checkstring(L, 1);
	TTrack *track = simulation::Paths.find(name);
	if (track)
	{
		lua_pushboolean(L, !track->IsEmpty());
		return 1;
	}
	ErrorLog("lua: missing track: " + name);
	return 0;
}

int lua::scriptapi_isolated_find(lua_State *L)
{
	std::string name = luaL_checkstring(L, 1);
	TIsolated *isolated = TIsolated::Find(name);
	if (isolated)
	{
		lua_sandbox::push_handle(L, lua_sandbox::handle_kind::isolated, isolated);
		return 1;
	}
	ErrorLog("lua: missing isolated: " + name);
	return 0;
}

int lua::scriptapi_isolated_isoccupied(lua_State *L)
{
	auto *isolated = lua_sandbox::check_handle<TIsolated>(L, 1, lua_sandbox::handle_kind::isolated);
	if (isolated)
	{
		lua_pushboolean(L, isolated->Busy());
		return 1;
	}
	return 0;
}

int lua::scriptapi_isolated_isoccupied_n(lua_State *L)
{
	std::string name = luaL_checkstring(L, 1);
	TIsolated *isolated = TIsolated::Find(name);
	if (isolated)
	{
		lua_pushboolean(L, isolated->Busy());
		return 1;
	}
	ErrorLog("lua: missing isolated: " + name);
	return 0;
}

// the length of the isolated circuit: isolated_getlength(name) gives the sum of the lengths of the pieces of track which are in the
// circuit of that name, in metres, nil when no track is in it. A circuit isn't looked for by TIsolated::Find(), which would make
// a new one for a name not known
int lua::scriptapi_isolated_getlength(lua_State *L)
{
	std::string const name = luaL_checkstring(L, 1);
	auto length{0.0};
	for (auto const *track : simulation::Paths.sequence())
	{
		auto const inCircuit = std::ranges::any_of(track->Isolated, [&name](TIsolated const *isolated) { return isolated->asName == name; });
		if (inCircuit)
			length += track->Length();
	}
	if (length <= 0.0)
		return 0;
	lua_pushnumber(L, length);
	return 1;
}

int lua::scriptapi_train_getname(lua_State *L)
{
	auto *dyn = lua_sandbox::check_handle<TDynamicObject>(L, 1, lua_sandbox::handle_kind::vehicle);
	if (dyn && dyn->Mechanik)
	{
		lua_pushstring(L, dyn->Mechanik->TrainName().c_str());
		return 1;
	}
	return 0;
}

// the name of the vehicle as in the scenery, e.g. "754_028-9'17"; train_getname gives the name of the train of its driver
int lua::scriptapi_dynobj_getname(lua_State *L)
{
	auto const *dyn = lua_sandbox::check_handle<TDynamicObject>(L, 1, lua_sandbox::handle_kind::vehicle);
	if (!dyn)
		return 0;
	lua_pushlstring(L, dyn->name().data(), dyn->name().size());
	return 1;
}

int lua::scriptapi_dynobj_putvalues(lua_State *L)
{
	auto *dyn = lua_sandbox::check_handle<TDynamicObject>(L, 1, lua_sandbox::handle_kind::vehicle);
	auto [str, num1, num2] = get_memcell_values(L, 2);
	if (!dyn)
		return 0;
	TLocation loc{};
	if (dyn->Mechanik)
		dyn->Mechanik->PutCommand(str, num1, num2, loc);
	else
		dyn->physics->PutCommand(str, num1, num2, loc);
	return 0;
}

/// Places the trainsets of a definition written as in a scenery file (`trainset ... endtrainset`), for example one copied
/// from the scenario starter. They're placed at the start of the next simulation update, and the log says why if they can't be.
int lua::scriptapi_spawn_trainset(lua_State *L)
{
	simulation::State.queue_trainsets(luaL_checkstring(L, 1));
	return 0;
}

namespace
{

// gives the driver of the vehicle the timetable of the text. returns why not, empty when they took it
std::string giveTimetable(TDynamicObject const *vehicle, std::string_view const text, double const speed, double const shift)
{
	if (!vehicle)
		return "no vehicle";
	if (!vehicle->Mechanik)
		return "the vehicle has no driver";
	if (false == std::isfinite(speed))
		return "bad speed";
	// the times of a timetable are those of a day
	if (constexpr auto minutesOfDay{24 * 60}; false == std::isfinite(shift) || std::abs(shift) > minutesOfDay)
		return "bad shift";
	return vehicle->Mechanik->PutTimetableText(text, speed, static_cast<int>(std::floor(shift + 0.5)));
}

} // namespace

// a new timetable for the driver of the vehicle, read from its text, as the command Timetable sent with dynobj_putvalues
// gives one from a file next to the scenery: dynobj_settimetable(vehicle, text[, speed[, shift]]), speed and shift being
// the two values of the command. the driver keeps their direction. returns true, or nil and why not: the driver then keeps
// the timetable they had
int lua::scriptapi_dynobj_settimetable(lua_State *L)
{
	auto const *dyn = lua_sandbox::check_handle<TDynamicObject>(L, 1, lua_sandbox::handle_kind::vehicle);
	std::size_t length{0};
	auto const *text{luaL_checklstring(L, 2, &length)};
	auto const speed{luaL_optnumber(L, 3, 0.0)};
	auto const shift{luaL_optnumber(L, 4, 0.0)};
	auto const reason{giveTimetable(dyn, std::string_view{text, length}, speed, shift)};
	if (reason.empty())
	{
		lua_pushboolean(L, 1);
		return 1;
	}
	lua_pushnil(L);
	lua_pushlstring(L, reason.data(), reason.size());
	return 2;
}

namespace
{

// how many pieces of track the search of dynobj_getnextisolated goes over at most: enough for a long single-track line, and it stops
// soon in a large station without isolated circuits
constexpr int maxIsolatedSearch{1000};

// the first isolated circuit past the given track, going along it in the given direction (1 towards its Point2, -1 towards its
// Point1), which that track isn't in. nullptr at the end of the tracks, on a track passed already (a loop), or past maxIsolatedSearch
// pieces of track
TIsolated const *nextIsolated(TTrack const *start, double direction)
{
	std::unordered_set<TTrack const *> visited{start};
	auto const *track{start};
	for (auto step{0}; step < maxIsolatedSearch; ++step)
	{
		track = track->Connected(direction > 0 ? 1 : -1, direction);
		if (track == nullptr || false == visited.insert(track).second)
			return nullptr;
		for (auto const *isolated : track->Isolated)
		{
			if (std::ranges::find(start->Isolated, isolated) == start->Isolated.end())
				return isolated;
		}
	}
	return nullptr;
}

} // namespace

// the isolated circuit past the end of the vehicle (0 front, 1 rear): dynobj_getnextisolated(vehicle, end) gives the name of the first
// one past that end which the track of the axle at that end isn't in, nil when there's none within the reach of the search
int lua::scriptapi_dynobj_getnextisolated(lua_State *L)
{
	auto const *dyn = lua_sandbox::check_handle<TDynamicObject>(L, 1, lua_sandbox::handle_kind::vehicle);
	auto const end{luaL_checkinteger(L, 2)};
	luaL_argcheck(L, end == 0 || end == 1, 2, "0 (front) or 1 (rear) expected");
	if (!dyn)
		return 0;
	// the axle at that end, and the way along its track that end of the vehicle faces
	auto const &axle{end == 0 ? dyn->Axle0 : dyn->Axle1};
	auto const *track{axle.GetTrack()};
	if (track == nullptr)
		return 0;
	auto const *isolated{nextIsolated(track, end == 0 ? axle.GetDirection() : -axle.GetDirection())};
	if (isolated == nullptr)
		return 0;
	lua_pushlstring(L, isolated->asName.data(), isolated->asName.size());
	return 1;
}

namespace
{

// the cabs the .mmd of the vehicle defines. a script may ask for every vehicle of a train time and again, so the file is read
// once for a type of vehicle; the scripts run on the main thread only, so it needs no lock
cab_definitions::Definitions const &cabsOf(TDynamicObject const &vehicle)
{
	static std::map<std::string, cab_definitions::Definitions, std::less<>> known;
	auto const file{vehicle.physics->TypeName + ".mmd"};
	auto const [entry, added]{known.try_emplace(vehicle.asBaseDir + file)};
	if (added)
		entry->second = cab_definitions::Find(file, vehicle.asBaseDir);
	return entry->second;
}

} // namespace

// the driver's cabs of the vehicle, as its .mmd defines them (cab1definition:, cab2definition:): dynobj_getcabs(vehicle) gives
// whether it has one at its front end and at its rear end, and the end of the cab its driver sits in (0 front, 1 rear), nil
// for a vehicle without a driver or a driver in no end cab
int lua::scriptapi_dynobj_getcabs(lua_State *L)
{
	auto const *dyn = lua_sandbox::check_handle<TDynamicObject>(L, 1, lua_sandbox::handle_kind::vehicle);
	if (!dyn)
		return 0;
	auto const &cabs{cabsOf(*dyn)};
	lua_pushboolean(L, cabs.Has(1));
	lua_pushboolean(L, cabs.Has(-1));
	auto const occupied{dyn->Mechanik ? dyn->physics->CabOccupied() : 0};
	if (occupied == 1)
		lua_pushinteger(L, 0);
	else if (occupied == -1)
		lua_pushinteger(L, 1);
	else
		lua_pushnil(L);
	return 3;
}

// the length of the vehicle in metres, as the simulator counts it: over the buffers, with the adapters of its couplers
int lua::scriptapi_dynobj_getlength(lua_State *L)
{
	auto const *dyn = lua_sandbox::check_handle<TDynamicObject>(L, 1, lua_sandbox::handle_kind::vehicle);
	if (!dyn)
		return 0;
	lua_pushnumber(L, dyn->GetLength() + dyn->CouplerAdapterLength(VehicleEnd::front) + dyn->CouplerAdapterLength(VehicleEnd::rear));
	return 1;
}

// the kind of drive of the vehicle, as its .fiz names it
int lua::scriptapi_dynobj_getenginetype(lua_State *L)
{
	auto const *dyn = lua_sandbox::check_handle<TDynamicObject>(L, 1, lua_sandbox::handle_kind::vehicle);
	if (!dyn)
		return 0;
	auto const name{EngineTypeName(dyn->physics->EngineType)};
	lua_pushlstring(L, name.data(), name.size());
	return 1;
}

// the speed of the vehicle in km/h, either way it goes, e.g. to tell a train standing at a station from one still braking there
int lua::scriptapi_dynobj_getvelocity(lua_State *L)
{
	auto const *dyn = lua_sandbox::check_handle<TDynamicObject>(L, 1, lua_sandbox::handle_kind::vehicle);
	if (!dyn)
		return 0;
	lua_pushnumber(L, dyn->GetVelocity());
	return 1;
}

// what is coupled to the end of the vehicle (0 front, 1 rear): dynobj_getcoupler(vehicle, end) gives the vehicle coupled to it, the
// end of that vehicle facing this one, and what the coupling joins (the bits of the couplings of the scenery). nil when nothing is
// coupled to that end, also after the coupling broke: the broken coupler still points at the vehicle torn off, with nothing joined
int lua::scriptapi_dynobj_getcoupler(lua_State *L)
{
	auto const *dyn = lua_sandbox::check_handle<TDynamicObject>(L, 1, lua_sandbox::handle_kind::vehicle);
	auto const end{luaL_checkinteger(L, 2)};
	luaL_argcheck(L, end == 0 || end == 1, 2, "0 (front) or 1 (rear) expected");
	if (!dyn)
		return 0;
	auto const vehicleEnd{EndOf(static_cast<int>(end))};
	auto const &coupler{dyn->physics->Couplers[vehicleEnd]};
	auto *other{dyn->physics->Neighbours[vehicleEnd].vehicle};
	if (coupler.Connected == nullptr || coupler.CouplingFlag.Empty() || other == nullptr || other->physics != coupler.Connected)
		return 0;
	lua_sandbox::push_handle(L, lua_sandbox::handle_kind::vehicle, other);
	lua_pushinteger(L, coupler.ConnectedNr);
	lua_pushinteger(L, coupler.CouplingFlag.Bits());
	return 3;
}

// what a texture event does: model_settexture_n(name, index, texture) puts the texture (a material, as the scenery names it) in place of
// the replaceable skin of that index (1 to 4) of the model of that name. by name only: the editor can delete a model a script would hold
int lua::scriptapi_model_settexture_n(lua_State *L)
{
	std::string const name = luaL_checkstring(L, 1);
	auto const index{luaL_checkinteger(L, 2)};
	luaL_argcheck(L, index >= 1 && index <= 4, 2, "1 to 4 expected");
	std::string const texture = luaL_checkstring(L, 3);
	auto *model = simulation::Instances.find(name);
	if (!model)
	{
		ErrorLog("lua: missing model: " + name);
		return 0;
	}
	model->SkinSet(static_cast<int>(index), GfxRenderer->Fetch_Material(texture));
	return 0;
}

int lua::scriptapi_memcell_find(lua_State *L)
{
	std::string str = luaL_checkstring(L, 1);
	TMemCell *mc = simulation::Memory.find(str);
	if (mc)
	{
		lua_sandbox::push_handle(L, lua_sandbox::handle_kind::memcell, mc);
		return 1;
	}
	ErrorLog("lua: missing memcell: " + str);
	return 0;
}

int lua::scriptapi_memcell_read(lua_State *L)
{
	auto *mc = lua_sandbox::check_handle<TMemCell>(L, 1, lua_sandbox::handle_kind::memcell);
	push_memcell_values(L, mc);
	return 1;
}

int lua::scriptapi_memcell_read_n(lua_State *L)
{
	std::string str = luaL_checkstring(L, 1);
	TMemCell *mc = simulation::Memory.find(str);
	push_memcell_values(L, mc);
	if (!mc)
		ErrorLog("lua: missing memcell: " + str);
	return 1;
}

int lua::scriptapi_memcell_update(lua_State *L)
{
	auto *mc = lua_sandbox::check_handle<TMemCell>(L, 1, lua_sandbox::handle_kind::memcell);
	auto [str, num1, num2] = get_memcell_values(L, 2);
	if (mc)
		mc->UpdateValues(str, num1, num2,
					 basic_event::flags::text | basic_event::flags::value1 | basic_event::flags::value2);
	return 0;
}

int lua::scriptapi_memcell_update_n(lua_State *L)
{
	std::string mstr = luaL_checkstring(L, 1);
	auto [str, num1, num2] = get_memcell_values(L, 2);
	TMemCell *mc = simulation::Memory.find(mstr);
	if (mc)
		mc->UpdateValues(str, num1, num2,
					 basic_event::flags::text | basic_event::flags::value1 | basic_event::flags::value2);
	else
		ErrorLog("lua: missing memcell: " + mstr);
	return 0;
}

int lua::scriptapi_random(lua_State *L)
{
	double a = lua_tonumber(L, 1);
	double b = lua_tonumber(L, 2);
	lua_pushnumber(L, Random(a, b));
	return 1;
}

int lua::scriptapi_writelog(lua_State *L)
{
	std::string txt = luaL_checkstring(L, 1);
	WriteLog("lua: log: " + txt, logtype::lua);
	return 0;
}

int lua::scriptapi_writeerrorlog(lua_State *L)
{
	std::string txt = luaL_checkstring(L, 1);
	ErrorLog("lua: log: " + txt, logtype::lua);
	return 0;
}
