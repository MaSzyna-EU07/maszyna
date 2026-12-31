/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "simulation/simulation.h"
#include "simulation/simulationtime.h"
#include "simulation/simulationenvironment.h"
#include "simulation/simulationtest.h"
#include "simulation/simulationsnapshotworld.h"
#include "simulation/simulationstateserializer.h"
#include "simulation/blackboxrecorder.h"
#include "physics/bufferstop.h"

#include "utilities/globalsession.h"
#include "world/Event.h"
#include "world/MemCell.h"
#include "world/Track.h"
#include "world/Road.h"
#include "world/Sweep.h"
#include "world/RoadPoint.h"
#include "world/TrackPoint.h"
#include "world/powerline_node.h"
#include "world/powerline_pole.h"
#include "world/Traction.h"
#include "world/TractionPower.h"
#include "audio/sound.h"
#include "model/AnimModel.h"
#include "vehicle/DynObj.h"
#include "rendering/lightarray.h"
#include "rendering/particles.h"
#include "scene/scene.h"
#include "scene/scenelayers.h"
#include "simulation/scenerychunks.h"
#include "vehicle/Train.h"
#include "widgets/map_objects.h"
#include "application/application.h"
#include "rendering/renderer.h"
#include "utilities/Logs.h"
#include "utilities/Timer.h"
#include "vehicle/Driver.h"
#include "world/catenary_scene.h"
#include "world/catenary_power_scene.h"
#include "physics/vehicle.h"
#include "input/commandbounds.h"
#include "input/commandmodels.h"

#include <cmath>
#include <format>
#include <memory>
#include <optional>
#include <string>
#include <unordered_map>
#include <utility>

namespace simulation {

state_manager State;
event_manager Events;
memory_table Memory;
path_table Paths;
road_table Roads;
sweep_table Sweeps;
junction_table Junctions;
roadpoint_table Roadpoints;
TrackPointTable TrackPoints;
powerline_table PowerLines;
powerpole_table PowerPoles;
traction_table Traction;
powergridsource_table Powergrid;
instance_table Instances;
vehicle_table Vehicles;
train_table Trains;
light_array Lights;

#ifdef WITH_LUA
lua Lua;
#endif

scene::basic_region *Region { nullptr };
TTrain *Train { nullptr };

bool is_ready { false };

state_manager::state_manager() :
    m_serializer { std::make_unique<state_serializer>() }
{}

state_manager::~state_manager() = default;

namespace {

// what the simulation keeps. made whole at the first use, in the order of the members, and gone in the reverse one: a member
// others use while they are destroyed goes before them. the constructor of none may ask for this structure
struct simulation_world {
	particle_manager particles;
};

simulation_world &world() {
	static simulation_world instance;
	return instance;
}

} // namespace

particle_manager &particles() {
	return world().particles;
}

std::shared_ptr<deserializer_state>
state_manager::deserialize_begin(std::string const &Scenariofile) {

	// the tracks the heat buckles are those of this scenery, not of one loaded before in the same run
	TTrack::reset_buckling();
	return m_serializer->deserialize_begin( Scenariofile );
}

bool
state_manager::deserialize_continue(std::shared_ptr<deserializer_state> state) {

	return m_serializer->deserialize_continue(state);
}

void
state_manager::update_regions( double const Deltatime ) {

    m_serializer->update_regions( Deltatime );
}

void
state_manager::UpdateCameraRegions( glm::dvec3 const &Camera, double const RealTime ) {

    m_serializer->UpdateCameraRegions( Camera, RealTime );
}

std::optional<std::vector<std::vector<std::uint64_t>>> const &
state_manager::late_regions() const {

    return m_serializer->late_regions();
}

std::map<std::uint64_t, released_region> const &
state_manager::released_regions() const {

    return m_serializer->released_regions();
}

void
state_manager::release_restored( std::map<std::uint64_t, region_release::region_state> States ) {

    m_serializer->release_restored( std::move( States ) );
}

// stores class data in specified file, in legacy (text) format
std::string
state_manager::export_as_text( std::string const &Scenariofile ) const {

    return m_serializer->export_as_text( Scenariofile );
}

namespace {

// a memory cell of the simulation itself, for the events and the scripts of the scenery
void insert_simulation_cell( std::string const &Name ) {

    auto *cell { std::make_unique<TMemCell>( scene::node_data { 0, -1, Name, "memcell" } ).release() };
    simulation::Memory.insert( cell );
    simulation::Region->insert( cell );
}

} // namespace

void
state_manager::init_scripting_interface() const {

    // create scenario data memory cells
    insert_simulation_cell( "__simulation.weather" );
    insert_simulation_cell( "__simulation.time" );
    insert_simulation_cell( "__simulation.date" );
    // the weather as a report: text a weather report (METAR) or entries of the weather section, value1 the time of the
    // change in seconds. holds the report of the weather it goes to
    insert_simulation_cell( "__simulation.metar" );
    // the cell a test scenery reports its result to
    simulation::test().init_result_cell();
}

namespace {

// the cell of the name gets the notice at once, its event runs later (Events.update()): each with a cell of its own
// for the events of one vehicle, which the derailment of another one in the same frame doesn't overwrite
void tellDerailment( std::string const &Name, std::string const &Text, derailment::notice const &Notice, TDynamicObject const &Vehicle ) {

    if( auto *cell { Memory.find( Name ) } ) {
        cell->UpdateValues(
            Text,
            Notice.velocity,
            static_cast<double>( static_cast<int>( Notice.why ) ),
            basic_event::flags::text | basic_event::flags::value1 | basic_event::flags::value2 );
    }
    if( auto *launched { Events.FindEvent( Name ) } ) {
        Events.AddToQuery( launched, &Vehicle );
    }
}

} // namespace

void
state_manager::report_derailment( TDynamicObject const &Vehicle, derailment::notice const &Notice ) const {

    WriteLog( "derailment: " + derailment::describe( Notice ) );
    auto const text { derailment::cell_text( Notice ) };
    tellDerailment( std::string( derailment_name ), text, Notice, Vehicle );
    tellDerailment( derailment::derailed_name( Vehicle.name() ), text, Notice, Vehicle );
    Blackbox.derailed( &Vehicle, Notice );
    test().vehicle_derailed( Vehicle, Notice );
}

void
state_manager::report_buffer_stop( TDynamicObject const &Vehicle, bufferstop::notice const &Notice ) const {

    auto const text { bufferstop::cell_text( Notice ) };
    auto const velocity { Notice.velocity };
    auto const result { static_cast<double>( static_cast<int>( Notice.result ) ) };
    auto const tell { [ &text, velocity, result, &Vehicle ]( std::string const &Name ) {
        if( auto *cell { Memory.find( Name ) } ) {
            cell->UpdateValues(
                text,
                velocity,
                result,
                basic_event::flags::text | basic_event::flags::value1 | basic_event::flags::value2 );
        }
        if( auto *launched { Events.FindEvent( Name ) } ) {
            Events.AddToQuery( launched, &Vehicle );
        }
    } };
    tell( std::string( bufferstop_name ) );
    tell( bufferstop::cell_name( Notice.track ) );
}

void
state_manager::report_run_through( TTrack const &Switch, TDynamicObject const &Vehicle, double const Speed ) const {

    auto const name { std::string( run_through_name ) };
    if( auto *cell { Memory.find( name ) } ) {
        cell->UpdateValues(
            ( Switch.name().empty() ? std::string( "none" ) : Switch.name() ) + " " + Vehicle.name(),
            Speed,
            static_cast<double>( Switch.SwitchExtension != nullptr ? Switch.SwitchExtension->CurrentIndex : 0 ),
            basic_event::flags::text | basic_event::flags::value1 | basic_event::flags::value2 );
    }
    if( auto *launched { Events.FindEvent( name ) } ) {
        Events.AddToQuery( launched, &Vehicle );
    }
}

// legacy method, calculates changes in simulation state over specified time
void
state_manager::update( double const Deltatime, int Iterationcount ) {
    // aktualizacja animacji krokiem FPS: dt=krok czasu [s], dt*iter=czas od ostatnich przeliczeń
    if (Deltatime == 0.0) { return; }

    // ahead of everything which goes through the vehicles, as the added ones change their list
    place_queued_trainsets();

    auto const totaltime { Deltatime * Iterationcount };
    // NOTE: we perform animations first, as they can determine factors like contact with powergrid
    Timer::subsystem.sim_animations.start();
    TAnimModel::AnimUpdate( totaltime ); // wykonanie zakolejkowanych animacji
    Timer::subsystem.sim_animations.stop();

    Timer::subsystem.sim_powergrid.start();
    simulation::Powergrid.update( totaltime );
    // nowa sieć (łańcuchy): obwód prądu stałego z poborem pojazdów z poprzedniego kroku
    catenary_power_update( totaltime );
    // rozebrana sieć: luźne wysięgniki przy kamerze kołyszą się na wietrze. Pogoda z podanym wiatrem przy ziemi (METAR, panel
    // pogody): sam wiatr otoczenia, bo to już on. Bez niego wiatr otoczenia jest losowy (0-4 m/s) i dochodzi jako podmuchy do wiatru
    // chmur / 1,5
    {
        glm::dvec3 surface { 0.0 };
        if( false == simulation::Environment.weather().conditions().wind_described ) {
            auto const clouds { simulation::Environment.weather().cloud_velocity() };
            surface = glm::dvec3 { clouds.x / 1.5, 0.0, clouds.y / 1.5 };
        }
        catenary_scene_sway( totaltime, Global.pCamera.Pos, surface + glm::dvec3 { simulation::Environment.wind() } );
    }
    // sieć za zmianą temperatury: po kawałku, najbliższa kamery najpierw
    catenary_scene_frame( Global.pCamera.Pos );
    // odłączniki przełączone eventem albo kliknięciem: kołyska / nóż i wajcha dochodzą do nowego położenia
    catenary_disconnector_animate( totaltime );
    Timer::subsystem.sim_powergrid.stop();
    // road junctions, level crossings and the points road vehicles appear at; ahead of the vehicles, so the drivers act on what these decide
    Timer::subsystem.sim_roads.start();
    simulation::Junctions.update( totaltime );
    simulation::Roads.update( totaltime );
    simulation::Roadpoints.update( totaltime );
    Timer::subsystem.sim_roads.stop();
    simulation::Vehicles.update( Deltatime, Iterationcount );
    // the tracks the heat buckles, by itself or under the trains just moved
    TTrack::update_buckling( totaltime );
}

void
state_manager::queue_trainsets( std::string Definition ) {

    m_queuedtrainsets.emplace_back( std::move( Definition ) );
}

void
state_manager::place_queued_trainsets() {

    if( true == m_queuedtrainsets.empty() ) { return; }
    // taken out of the queue first, so that what placing the vehicles leads to can queue more for the next update
    auto const queued { std::exchange( m_queuedtrainsets, {} ) };
    for( auto const &definition : queued ) {
        if( auto const vehicles { m_serializer->insert_trainsets( definition ) }; false == vehicles.empty() ) {
            WriteLog( std::format( "Placed {} vehicle(s) of the trainsets given while the simulation runs, the first of them \"{}\"", vehicles.size(), vehicles.front()->name() ) );
        }
    }
}

void
state_manager::update_clocks() const {

    // Ra 2014-07: przeliczenie kąta czasu (do animacji zależnych od czasu)
    auto const &time = simulation::Time.data();
    Global.fTimeAngleDeg = time.wHour * 15.0 + time.wMinute * 0.25 + (time.wSecond + 0.001 * time.wMilliseconds) / 240.0;
    Global.fClockAngleDeg[ 0 ] = static_cast<float>( 36.0 * ( time.wSecond % 10 ) ); // jednostki sekund
    Global.fClockAngleDeg[ 1 ] = static_cast<float>( 36.0 * ( time.wSecond / 10 ) ); // dziesiątki sekund
    Global.fClockAngleDeg[ 2 ] = static_cast<float>( 36.0 * ( time.wMinute % 10 ) ); // jednostki minut
    Global.fClockAngleDeg[ 3 ] = static_cast<float>( 36.0 * ( time.wMinute / 10 ) ); // dziesiątki minut
    Global.fClockAngleDeg[ 4 ] = static_cast<float>( 36.0 * ( time.wHour % 10 ) ); // jednostki godzin
    Global.fClockAngleDeg[ 5 ] = static_cast<float>( 36.0 * ( time.wHour / 10 ) ); // dziesiątki godzin
}

namespace {

// the weather report of the conditions, put together again only when they or the air temperature it reads change: the
// scripting interface is brought up to date every frame, and the conditions change seldom
std::string const &metar_of( weather_conditions const &Conditions ) {

    struct made_of {
        weather_conditions conditions;
        float airtemperature { 0.f };
        std::string report;
        bool made { false };
    };
    static made_of last;
    if( false == last.made
     || Conditions != last.conditions
     || Global.AirTemperature != last.airtemperature ) {
        last.conditions = Conditions;
        last.airtemperature = Global.AirTemperature;
        last.report = to_metar( Conditions );
        last.made = true;
    }
    return last.report;
}

} // namespace

void
state_manager::update_scripting_interface() {

    auto *weather{ Memory.find( "__simulation.weather" ) };
    auto *time{ Memory.find( "__simulation.time" ) };
    auto *date{ Memory.find( "__simulation.date" ) };
    auto *metar{ Memory.find( "__simulation.metar" ) };

    if( weather == nullptr || time == nullptr || date == nullptr ) {
        // scripting interface cells weren't created, nothing to synchronize
        return;
    }

    if( simulation::is_ready ) {
        // potentially adjust weather
        if( weather->Value1() != m_scriptinginterface.weather->Value1() ) {
            Global.Overcast = std::clamp( (float)weather->Value1(), 0.f, 2.f );
            simulation::Environment.compute_weather();
        }
        if( weather->Value2() != m_scriptinginterface.weather->Value2() ) {
			Global.fFogEnd = std::clamp( (float)weather->Value2(), 10.f, 25000.f );
        }
    }
    else {
        m_scriptinginterface.weather = std::make_shared<TMemCell>( scene::node_data() );
        m_scriptinginterface.date = std::make_shared<TMemCell>( scene::node_data() );
        m_scriptinginterface.time = std::make_shared<TMemCell>( scene::node_data() );
        m_scriptinginterface.metar.clear();
    }

    if( metar != nullptr ) {
        if( ( true == simulation::is_ready )
         && ( metar->Text() != m_scriptinginterface.metar ) ) {
            // a script or an event put a report or weather entries in, the change takes value1 seconds
            simulation::Environment.weather().apply_text( metar->Text(), static_cast<float>( metar->Value1() ) );
        }
        auto const &report { metar_of( simulation::Environment.weather().target() ) };
        if( report != metar->Text() ) {
            metar->UpdateValues( report, 0, 0, basic_event::flags::text );
        }
        m_scriptinginterface.metar = report;
    }

    // update scripting interface
    weather->UpdateValues(
        Global.Weather,
        Global.Overcast,
        Global.fFogEnd,
        basic_event::flags::text | basic_event::flags::value1 | basic_event::flags::value2 );

    time->UpdateValues(
        Global.Period,
        Time.data().wHour,
        Time.data().wMinute,
        basic_event::flags::text | basic_event::flags::value1 | basic_event::flags::value2 );

    date->UpdateValues(
        Global.Season,
        Time.year_day(),
        0,
        basic_event::flags::text | basic_event::flags::value1 );

    // cache cell state to detect potential script-issued changes on next cycle
    *m_scriptinginterface.weather = *weather;
    *m_scriptinginterface.time = *time;
    *m_scriptinginterface.date = *date;
}

namespace {

// the vehicle at the far end of the consist, going by its Next(); null for null
TDynamicObject *last_vehicle(TDynamicObject *Vehicle) {
	if (Vehicle == nullptr) {
		return nullptr;
	}
	while (auto *next{Vehicle->Next()}) {
		Vehicle = next;
	}
	return Vehicle;
}

// the releaser of the brakes of the whole consist
void release_consist(command_data const &Command) {
	auto const release = [state = Command.action != GLFW_RELEASE ? 1 : 0](TDynamicObject const &Vehicle) {
		if (Vehicle.physics->brakes.distributor != nullptr)
			Vehicle.physics->brakes.distributor->Releaser(state);
	};
	TDynamicObject const *found{Vehicles.find(Command.payload)};
	for (auto const *vehicle{found}; vehicle != nullptr; vehicle = vehicle->Next()) {
		release(*vehicle);
	}
	for (auto const *vehicle{found}; vehicle != nullptr; vehicle = vehicle->Prev()) {
		release(*vehicle);
	}
}

void toggle_pause() {
	if( Global.iPause & 1 ) {
		// jeśli pauza startowa
		// odpauzowanie, gdy po wczytaniu miało nie startować
		Global.iPause ^= 1;
	}
	else {
		Global.iPause ^= 2; // zmiana stanu zapauzowania
	}
}

// the player of the train goes over to the vehicle. returns: false when the train is in it already
bool move_player(TTrain &Senderlocaltrain, TDynamicObject *Targetvehicle) {
	auto *currentvehicle { Senderlocaltrain.Dynamic() };
	if( currentvehicle == Targetvehicle ) {
		// we already control desired vehicle so don't overcomplicate things
		return false;
	}

	// two vehicles with no owner have nothing in common
	auto const sameconsist{
		Targetvehicle->ctOwner != nullptr
	 && ( Targetvehicle->ctOwner == currentvehicle->Mechanik
	   || Targetvehicle->ctOwner == currentvehicle->ctOwner ) };
	// a vehicle without its driver is in no one's charge
	auto const isincharge{ ( currentvehicle->Mechanik != nullptr ) && currentvehicle->Mechanik->primary() };
	auto const aidriveractive{ ( currentvehicle->Mechanik != nullptr ) && currentvehicle->Mechanik->AIControllFlag() };
	if( !sameconsist && isincharge ) {
		// oddajemy dotychczasowy AI
		currentvehicle->Mechanik->TakeControl( true );
	}

	if( sameconsist && !aidriveractive ) {
		// since we're consist owner we can simply move to the destination vehicle
		Senderlocaltrain.MoveToVehicle( Targetvehicle );
		if (Senderlocaltrain.Dynamic()->Mechanik != nullptr)
			Senderlocaltrain.Dynamic()->Mechanik->TakeControl( false, true );
	}
	return true;
}

// a cab for the vehicle
void make_train(TDynamicObject *Targetvehicle) {
	auto train{std::make_unique<TTrain>()};
	// setting up the cab puts the dimmer of the headlights to its default, also over the position a snapshot brought back
	auto const dimmer{Targetvehicle->physics->DimmerPosition()};
	if (train->Init(Targetvehicle)) {
		auto &cab{*train};
		Trains.insert(train.release());
		snapshot::cab_made(cab, dimmer);
		return;
	}
	train.reset();
	if( Targetvehicle->name() == Global.local_start_vehicle ) {
		ErrorLog( "Failed to initialize player train, \"" + Global.local_start_vehicle + "\"" );
		Global.local_start_vehicle = "ghostview";
	}
}

// przesiadka do innego pojazdu
void enter_vehicle(command_data const &Command) {
	// only available in free fly mode
	if( Command.payload == "ghostview" || !Command.freefly ) {
		return;
	}

	// NOTE: because malformed scenario can have vehicle name duplicates we first try to locate vehicle in world, with name search as fallback
	TDynamicObject *targetvehicle = std::get<TDynamicObject *>( Region->find_vehicle( Command.location, 50, false, false ) );
	if( targetvehicle == nullptr || targetvehicle->name() != Command.payload ) {
		targetvehicle = Vehicles.find( Command.payload );
	}
	if (!targetvehicle)
		return;

	if( targetvehicle->MyTrack == nullptr ) {
		// a car of the road traffic waiting at its spawn point, as the one the player sat in is after a saved game loads
		if( targetvehicle->name() == Global.local_start_vehicle ) {
			WriteLog( "The vehicle of the player, \"" + Global.local_start_vehicle + "\", isn't on the road now, the player starts outside" );
			Global.local_start_vehicle = "ghostview";
		}
		return;
	}

	if( auto *senderlocaltrain { Trains.find_id( command_bounds::Train( Command.param2 ) ) };
	    senderlocaltrain != nullptr && false == move_player( *senderlocaltrain, targetvehicle ) ) {
		return;
	}

	if( Trains.find( targetvehicle->name() ) == nullptr ) {
		make_train( targetvehicle );
	}
}

// two texts of the payload, with the separator between them
std::pair<std::string, std::string> split_payload(command_data const &Command, char const Separator) {
	std::istringstream ss(Command.payload);
	std::pair<std::string, std::string> parts;
	std::getline(ss, parts.first, Separator);
	std::getline(ss, parts.second, Separator);
	return parts;
}

void queue_event(command_data const &Command) {
	auto const [event_name, vehicle_name]{split_payload(Command, '%')};
	TDynamicObject const *vehicle = nullptr;
	if (!vehicle_name.empty())
		vehicle = Vehicles.find(vehicle_name);

	if (basic_event *ev{Events.FindEvent(event_name)}; ev != nullptr)
		Events.AddToQuery(ev, vehicle);
	else
		// an event in a region of the logic not loaded yet (world.regions) runs when the region loads
		Events.launch_deferred(event_name, vehicle);
}

void set_light(command_data const &Command) {
	// checked before it's made a whole number: one which isn't a number, or is beyond an int, can't be
	auto const light{std::round(Command.param1)};
	auto const state{static_cast<float>(Command.param2)};
	if (auto *model{Instances.find(Command.payload)}; model != nullptr && light >= 0.0 && light < iMaxNumLights && std::isfinite(state))
		model->LightSet(static_cast<int>(light), state);
}

void set_datetime(command_data const &Command) {
	if (Global.ClockLocked) {
		// the live weather keeps the clock and the date of the system (weather.live.locktime)
		WriteLog("Time: not set, the live weather keeps the clock of the system (weather.live.locktime)");
		return;
	}
	auto const day{command_bounds::Integer(Command.param1)};
	auto const time{command_bounds::Integer(Command.param2)};
	if (false == day.has_value() || false == time.has_value()) {
		return;
	}
	// a day of the year and a minute of the day
	int yearday = std::clamp(*day, 0, 366);
	int minute = std::clamp(*time, 0, 24 * 60 - 1);
	Time.set_time(yearday, minute);

	auto const weather { Global.Weather };
	// of the day taken, which the year has
	Environment.compute_season(Time.year_day());
	if( weather != Global.Weather ) {
		// HACK: force re-calculation of precipitation
		Global.Overcast = std::clamp( Global.Overcast - 0.0001f, 0.0f, 2.0f );
	}

	Environment.update_moon();
}

command_models<TAnimModel> &inserted_models() {
	static command_models<TAnimModel> models;
	return models;
}

void insert_model(command_data const &Command) {
	auto const [name, data]{split_payload(Command, ':')};
	if (name.empty() || Instances.find(name) != nullptr) {
		WriteLog("Model \"" + name + "\" not put in: it has no name, or one of a model which is there");
		return;
	}
	auto const *model{State.create_model(data, name, Command.location)};
	if (model == nullptr)
		return;
	inserted_models().put_in(name, model);
	State.create_eventlauncher("node -1 0 launcher eventlauncher 0 0 0 0.8 none -10000.0 obstacle_collision traintriggered end", name + "_snd", Command.location);
}

void remove_model(command_data const &Command) {
	auto *model{inserted_models().take_out(Command.payload, Instances.find(Command.payload))};
	if (model == nullptr)
		return;
	State.delete_model(model);
	if (auto *launcher{Events.FindEventlauncher(Command.payload + "_snd")}; launcher != nullptr)
		State.delete_eventlauncher(launcher);
}

// the pantographs of the vehicle, the broken ones whole again and folded
void repair_pantographs(TDynamicObject const &Vehicle) {
	for( auto idx = 0; idx < Vehicle.iAnimType[ ANIM_PANTS ]; ++idx ) {
		auto &pantograph { *Vehicle.pants[idx].fParamPants };
		if( pantograph.PantWys >= 0.0 )  // negative value means pantograph is broken
			continue;
		pantograph.fAngleL = pantograph.fAngleL0;
		pantograph.fAngleU = pantograph.fAngleU0;
		pantograph.PantWys =
			pantograph.fLenL1 * std::sin( pantograph.fAngleL )
			+ pantograph.fLenU1 * std::sin( pantograph.fAngleU )
			+ pantograph.fHeight;
	}
}

void reset_consist(command_data const &Command) {
	for (TDynamicObject const *vehicle{last_vehicle(Vehicles.find(Command.payload))}; vehicle != nullptr; vehicle = vehicle->Prev()) {
		// no damage, back on the rails with the state of the derailment cleared
		vehicle->physics->repair_damage();
		vehicle->physics->SetV(0.000001); // HACK: force vehicle position re-calculation
		vehicle->physics->SetDistCounter(0.0);
		vehicle->physics->SetOffsetTrackH(0.0);
		vehicle->physics->SetOffsetTrackV(0.0);

		repair_pantographs(*vehicle);
	}
}

void teleport_consist(command_data const &Command) {
	auto const [vehicle_name, track_name]{split_payload(Command, '%')};
	TTrack *track = Paths.find(track_name);
	if (track == nullptr) {
		// not loaded, or its region of the logic was let go of (world.regions)
		WriteLog("Consist of \"" + vehicle_name + "\" not moved: no track \"" + track_name + "\"");
		return;
	}

	double offset = 0.0;
	for (auto *vehicle{last_vehicle(Vehicles.find(vehicle_name))}; vehicle != nullptr; vehicle = vehicle->Prev()) {
		offset += vehicle->physics->Dim.L;
		vehicle->place_on_track(track, offset, false);
	}
}

void send_ai_command(command_data const &Command) {
	auto const [vehicle_name, command]{split_payload(Command, '%')};
	TDynamicObject const *vehicle = Vehicles.find(vehicle_name);
	glm::dvec3 location = Command.location;
	if (vehicle && vehicle->Mechanik)
		vehicle->Mechanik->PutCommand(command, Command.param1, Command.param2, &location);
}

// the commands to a single vehicle, named by the payload
void vehicle_command(command_data const &Command) {
	using enum user_command;
	auto *vehicle{Vehicles.find(Command.payload)};
	if (vehicle == nullptr) {
		return;
	}
	switch (Command.command) {
	case repaircoupler: {
		using enum VehicleEnd;
		vehicle->physics->repair_coupler(EndOf(command_bounds::Integer(Command.param1).value_or(0)) == rear ? rear : front);
		break;
	}
	case fillcompressor:
		vehicle->physics->air.Fill(8.0f * vehicle->physics->air.config.mainReservoirVolume);
		break;
	case dynamicmove:
		vehicle->move_set(command_bounds::Move(Command.param1));
		break;
	case pullalarmchain:
		vehicle->physics->AlarmChainSwitch(true);
		break;
	default:
		break;
	}
}

// the commands to the weather and the time
void environment_command(command_data const &Command) {
	using enum user_command;
	switch (Command.command) {
	case setdatetime:
		set_datetime(Command);
		break;
	case setweather:
		Global.fFogEnd = command_bounds::Fog(Command.param1);
		Global.Overcast = command_bounds::Overcast(Command.param2);
		Environment.compute_weather();
		break;
	case settemperature:
		Global.AirTemperature = command_bounds::Temperature(Command.param1);
		Global.Overcast = command_bounds::Overcast(Command.param2);
		Environment.compute_weather();
		catenary_scene_temperature_later(); // ciężary kotwień i wysięgniki idą za temperaturą po kawałku (catenary_scene_frame)
		break;
	default:
		break;
	}
}

// the commands of the debug mode
void debug_command(command_data const &Command) {
	using enum user_command;
	if (Command.command == timejump) {
		Time.update(command_bounds::TimeJump(Command.param1));
	}
	else if (Command.command == timejumplarge) {
		Time.update(20.0 * 60.0);
	}
	else if (Command.command == timejumpsmall) {
		Time.update(5.0 * 60.0);
	}
}

// carries out a command given by a key pressed or held, or by another machine
void run_command(command_data const &Command) {
	using enum user_command;
	switch (Command.command) {
	case focuspauseset:
		if( Command.param1 == 1.0 )
			Global.iPause &= ~4; // odpauzowanie, gdy jest na pierwszym planie
		else
			Global.iPause |= 4; // włączenie pauzy, gdy nieaktywy
		break;
	case entervehicle:
		enter_vehicle(Command);
		break;
	case queueevent:
		queue_event(Command);
		break;
	case setlight:
		set_light(Command);
		break;
	case setdatetime:
	case setweather:
	case settemperature:
		environment_command(Command);
		break;
	case insertmodel:
		insert_model(Command);
		break;
	case deletemodel:
		remove_model(Command);
		break;
	case globalradiostop:
		Region->RadioStop( Command.location );
		break;
	case resetconsist:
		reset_consist(Command);
		break;
	case repaircoupler:
	case fillcompressor:
	case dynamicmove:
	case pullalarmchain:
		vehicle_command(Command);
		break;
	case consistteleport:
		teleport_consist(Command);
		break;
	case sendaicommand:
		send_ai_command(Command);
		break;
	case snapshotsave:
		// the command comes to each computer of a network game: its server saves for all
		if (Command.action == GLFW_PRESS && false == Application.is_client())
			snapshot::save_now();
		break;
	case quitsimulation:
		// TBD: allow clients to go into offline mode?
		Application.queue_quit(true);
		break;
	default:
		// spawntrainset too: the command is known, but nothing is spawned by it
		break;
	}
}

} // namespace

void state_manager::process_commands() const {
	command_data commanddata;
	while( Commands.pop( commanddata, (uint32_t)command_target::simulation )) {
		Blackbox.command( nullptr, commanddata.command, commanddata.action, commanddata.param1, commanddata.param2 );
		if (commanddata.command == user_command::consistreleaser) {
			release_consist(commanddata);
		}

		if (commanddata.action == GLFW_RELEASE) {
			if (commanddata.command == user_command::debugtoggle)
				DebugModeFlag = !DebugModeFlag;

			if (commanddata.command == user_command::pausetoggle)
				toggle_pause();
			continue;
		}

		run_command(commanddata);

		if (DebugModeFlag) {
			debug_command(commanddata);
		}
	}
}

TAnimModel * state_manager::create_model(const std::string &src, const std::string &name, const glm::dvec3 &position, scene::layer_handle const Layer) {
	return m_serializer->create_model(src, name, position, Layer);
}

std::vector<TDynamicObject *> state_manager::insert_trainset(std::string const &Name, TTrack *Path, double const Offset, std::string const &Consist, bool const Reversed) {
	return m_serializer->insert_trainset(Name, Path, Offset, Consist, Reversed);
}

TEventLauncher * state_manager::create_eventlauncher(const std::string &src, const std::string &name, const glm::dvec3 &position) {
	return m_serializer->create_eventlauncher(src, name, position);
}

std::pair<int, int> state_manager::preview_include(std::string const &Directive, scene::layer_context const &Context, scene::layer_handle Layer, scene::instance_handle Instance) {
	return m_serializer->preview_include(Directive, Context, Layer, Instance);
}

std::pair<int, int> state_manager::rebuild_include(scene::instance_handle const Instance, std::vector<TAnimModel *> &Retired) {
	if (false == scene::Layers.tracked(Instance)) {
		return { 0, 0 };
	}
	auto const &included { scene::Layers.instance(Instance) };
	// the models the include was loaded with don't match it anymore.
	// NOTE: done ahead of retiring the models made by the editor, which are told from the loaded ones by their preview flag
	scene::Layers.rebuilt(Instance);
	for (auto *model : Instances.sequence()) {
		if (model == nullptr || model->m_instance != Instance || false == model->m_preview) {
			continue;
		}
		if (false == included.removed) {
			scene::Layers.count(model->layer(), scene::layer_item::model, -1);
		}
		Region->erase(model);
		scene::Hierarchy.erase(model->uuid.to_string());
		model->visible(false);
		model->m_preview = false;
		Retired.emplace_back(model);
	}
	if (included.dead) {
		return { 0, 0 };
	}
	auto const layer { scene::Layers.resolve(included.layer) };
	auto const result { m_serializer->preview_include(scene::Layers.directive(Instance), included.context, layer, Instance) };
	// what's shown for an include which is out of sight at the moment goes out of sight as well
	if (auto const layerhidden { scene::Layers.valid(layer) && false == scene::Layers.layer(layer).visible }; included.removed || layerhidden) {
		for (auto *model : Instances.sequence()) {
			if (model == nullptr || model->m_instance != Instance || false == model->m_preview) {
				continue;
			}
			if (included.removed) {
				scene::Layers.count(model->layer(), scene::layer_item::model, -1);
			}
			if (model->visible()) {
				model->visible(false);
				model->m_layerhidden = true;
			}
		}
	}
	return result;
}

void state_manager::delete_model(TAnimModel *model) const {
	if (model == nullptr) {
		return;
	}
	map::Objects.forget(model);
	Events.forget(model);
	Paths.forget(model);
	delete_unreferenced_model(model);
}

void state_manager::delete_unreferenced_model(TAnimModel *model) const {
	if (model == nullptr) {
		return;
	}
	if (GfxRenderer) {
		GfxRenderer->Forget_Node(model);
	}
	scene::Layers.count(model->layer(), scene::layer_item::model, -1);
	scene::Layers.forget(model);
	particles().forget(model);
	Region->erase(model);
	// a named instance of a tile of the surroundings: the tile lets go of it, which the table deletes now
	ForgetStreamed(model);
	Instances.purge(model);
}

bool state_manager::rename_model(TAnimModel *model, std::string const &name) const {
	auto const before{model != nullptr ? model->name() : std::string{}};
	if (model == nullptr || false == Instances.rename(model, name)) {
		return false;
	}
	model->m_name = (name == "none" ? std::string{} : name);
	// the shelter of a bay for the buses is found by its name. a road on a locked layer keeps what it has
	if (false == before.empty() && before != "none") {
		auto const isshelter = [&before](road_busbay::entry const &Bay) { return Bay.shelter == before; };
		for (auto *road : Roads.sequence()) {
			if (road != nullptr && std::ranges::any_of(road->definition().busbays, isshelter) && scene::Layers.editable(road)) {
				road->rename_shelter(before, model->m_name);
			}
		}
	}
	scene::Layers.renamed(model);
	return true;
}

void state_manager::delete_eventlauncher(TEventLauncher *launcher) const {
	if (launcher == nullptr) {
		return;
	}
	launcher->disable();
}

// passes specified sound to all vehicles within range as a radio message broadcasted on specified channel
void
radio_message( sound_source const *Message, int const Channel ) {

    if( Train != nullptr ) {
        Train->radio_message( Message, Channel );
    }
}

} // simulation

//---------------------------------------------------------------------------
