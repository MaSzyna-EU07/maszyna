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
#include "simulation/blackboxrecorder.h"
#include "physics/bufferstop.h"

#include "utilities/Globals.h"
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
#include "vehicle/Train.h"
#include "application/application.h"
#include "rendering/renderer.h"
#include "utilities/Logs.h"
#include "utilities/Timer.h"
#include "vehicle/Driver.h"
#include "world/catenary_scene.h"
#include "world/catenary_power_scene.h"
#include "physics/vehicle.h"

#include <cmath>
#include <format>
#include <optional>
#include <utility>

namespace {

// a whole number of a parameter of a command, which may come from another machine (network.server): nothing for one which
// isn't finite or is beyond any number the commands use
std::optional<int> command_integer(double const Value) {
	if (false == std::isfinite(Value) || std::abs(Value) > 1.0e9) {
		return std::nullopt;
	}
	return static_cast<int>(std::round(Value));
}

} // namespace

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
particle_manager Particles;

#ifdef WITH_LUA
lua Lua;
#endif

scene::basic_region *Region { nullptr };
TTrain *Train { nullptr };

uint16_t prev_train_id { 0 };
bool is_ready { false };

std::shared_ptr<deserializer_state>
state_manager::deserialize_begin(std::string const &Scenariofile) {

	// the tracks the heat buckles are those of this scenery, not of one loaded before in the same run
	TTrack::reset_buckling();
	return m_serializer.deserialize_begin( Scenariofile );
}

bool
state_manager::deserialize_continue(std::shared_ptr<deserializer_state> state) {

	return m_serializer.deserialize_continue(state);
}

// stores class data in specified file, in legacy (text) format
void
state_manager::export_as_text( std::string const &Scenariofile ) const {

    return m_serializer.export_as_text( Scenariofile );
}

void
state_manager::init_scripting_interface() const {

    // create scenario data memory cells
    {
        auto *memorycell = new TMemCell( {
            0, -1,
            "__simulation.weather",
            "memcell" } );
        simulation::Memory.insert( memorycell );
        simulation::Region->insert( memorycell );
    }
    {
        auto *memorycell = new TMemCell( {
            0, -1,
            "__simulation.time",
            "memcell" } );
        simulation::Memory.insert( memorycell );
        simulation::Region->insert( memorycell );
    }
    {
        auto *memorycell = new TMemCell( {
            0, -1,
            "__simulation.date",
            "memcell" } );
        simulation::Memory.insert( memorycell );
        simulation::Region->insert( memorycell );
    }
    {
        // the weather as a report: text a weather report (METAR) or entries of the weather section, value1 the time of the
        // change in seconds. holds the report of the weather it goes to
        auto *memorycell = new TMemCell( {
            0, -1,
            "__simulation.metar",
            "memcell" } );
        simulation::Memory.insert( memorycell );
        simulation::Region->insert( memorycell );
    }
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
    // the rail joints near the camera, open as far as the rails are cold
    TTrack::update_rail_joints( Global.pCamera.Pos );
    // odłączniki przełączone eventem albo kliknięciem: kołyska / nóż i wajcha dochodzą do nowego położenia
    catenary_disconnector_animate( totaltime );
    Timer::subsystem.sim_powergrid.stop();
    // road junctions, level crossings and the points road vehicles appear at; ahead of the vehicles, so the drivers act on what these decide
    Timer::subsystem.sim_roads.start();
    simulation::Junctions.update( totaltime );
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
        if( auto const vehicles { m_serializer.insert_trainsets( definition ) }; false == vehicles.empty() ) {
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

void state_manager::process_commands() {
	command_data commanddata;
	while( Commands.pop( commanddata, (uint32_t)command_target::simulation )) {
		Blackbox.command( nullptr, commanddata.command, commanddata.action, commanddata.param1, commanddata.param2 );
		if (commanddata.command == user_command::consistreleaser) {
			TDynamicObject const *found_vehicle = simulation::Vehicles.find(commanddata.payload);
			TDynamicObject const *vehicle = found_vehicle;

			while (vehicle) {
				if (vehicle->physics->brakes.distributor != nullptr)
					vehicle->physics->brakes.distributor->Releaser(commanddata.action != GLFW_RELEASE ? 1 : 0);
				vehicle = vehicle->Next();
			}

			vehicle = found_vehicle;
			while (vehicle) {
				if (vehicle->physics->brakes.distributor != nullptr)
					vehicle->physics->brakes.distributor->Releaser(commanddata.action != GLFW_RELEASE ? 1 : 0);
				vehicle = vehicle->Prev();
			}
		}

		if (commanddata.action == GLFW_RELEASE) {
			if (commanddata.command == user_command::debugtoggle)
				DebugModeFlag = !DebugModeFlag;

			if (commanddata.command == user_command::pausetoggle) {
				if( Global.iPause & 1 ) {
					// jeśli pauza startowa
					// odpauzowanie, gdy po wczytaniu miało nie startować
					Global.iPause ^= 1;
				}
				else {
					Global.iPause ^= 2; // zmiana stanu zapauzowania
				}
			}
			continue;
		}

		if (commanddata.command == user_command::focuspauseset) {
			if( commanddata.param1 == 1.0 )
				Global.iPause &= ~4; // odpauzowanie, gdy jest na pierwszym planie
			else
				Global.iPause |= 4; // włączenie pauzy, gdy nieaktywy
		}

		if (commanddata.command == user_command::entervehicle) {
			// przesiadka do innego pojazdu
            if( commanddata.payload == "ghostview" ) {
                continue;
            }

            if (!commanddata.freefly)
                // only available in free fly mode
                continue;

            // NOTE: because malformed scenario can have vehicle name duplicates we first try to locate vehicle in world, with name search as fallback
            TDynamicObject *targetvehicle = std::get<TDynamicObject *>( simulation::Region->find_vehicle( commanddata.location, 50, false, false ) );
            if( targetvehicle == nullptr || targetvehicle->name() != commanddata.payload ) {
                targetvehicle = simulation::Vehicles.find( commanddata.payload );
            }

			if (!targetvehicle)
				continue;

            auto *senderlocaltrain { simulation::Trains.find_id( static_cast<std::uint16_t>( commanddata.param2 ) ) };
            if( senderlocaltrain  ) {
                auto *currentvehicle { senderlocaltrain->Dynamic() };
                auto const samevehicle { currentvehicle == targetvehicle };

                if( samevehicle ) {
                    // we already control desired vehicle so don't overcomplicate things
                    continue;
                }

                // two vehicles with no owner have nothing in common
                auto const sameconsist{
                    targetvehicle->ctOwner != nullptr
                 && ( targetvehicle->ctOwner == currentvehicle->Mechanik
                   || targetvehicle->ctOwner == currentvehicle->ctOwner ) };
                // a vehicle without its driver is in no one's charge
                auto const isincharge{ ( currentvehicle->Mechanik != nullptr ) && currentvehicle->Mechanik->primary() };
                auto const aidriveractive{ ( currentvehicle->Mechanik != nullptr ) && currentvehicle->Mechanik->AIControllFlag() };
                if( !sameconsist && isincharge ) {
                    // oddajemy dotychczasowy AI
                    currentvehicle->Mechanik->TakeControl( true );
                }

                if( sameconsist && !aidriveractive ) {
                    // since we're consist owner we can simply move to the destination vehicle
                    senderlocaltrain->MoveToVehicle( targetvehicle );
                    if (senderlocaltrain->Dynamic()->Mechanik != nullptr)
                        senderlocaltrain->Dynamic()->Mechanik->TakeControl( false, true );
                }
            }

            auto *train { simulation::Trains.find( targetvehicle->name() ) };

            if (train)
                continue;

			train = new TTrain();
			if (train->Init(targetvehicle)) {
				simulation::Trains.insert(train);
			}
			else {
				delete train;
				train = nullptr;
                if( targetvehicle->name() == Global.local_start_vehicle ) {
                    ErrorLog( "Failed to initialize player train, \"" + Global.local_start_vehicle + "\"" );
                    Global.local_start_vehicle = "ghostview";
                }
			}

        }

		if (commanddata.command == user_command::queueevent) {
			std::istringstream ss(commanddata.payload);

			std::string event_name;
			std::string vehicle_name;
			std::getline(ss, event_name, '%');
			std::getline(ss, vehicle_name, '%');

			basic_event *ev = Events.FindEvent(event_name);
			TDynamicObject const *vehicle = nullptr;
			if (!vehicle_name.empty())
				vehicle = simulation::Vehicles.find(vehicle_name);

			if (ev)
				Events.AddToQuery(ev, vehicle);
			else
				// an event in a region of the logic not loaded yet (world.regions) runs when the region loads
				Events.launch_deferred(event_name, vehicle);
		}

		if (commanddata.command == user_command::setlight) {
			// checked before it's made a whole number: one which isn't a number, or is beyond an int, can't be
			auto const light{std::round(commanddata.param1)};
			auto const state{static_cast<float>(commanddata.param2)};
			if (auto *model{simulation::Instances.find(commanddata.payload)}; model != nullptr && light >= 0.0 && light < iMaxNumLights && std::isfinite(state))
				model->LightSet(static_cast<int>(light), state);
		}

		if ((commanddata.command == user_command::setdatetime) && Global.ClockLocked) {
			// the live weather keeps the clock and the date of the system (weather.live.locktime)
			WriteLog("Time: not set, the live weather keeps the clock of the system (weather.live.locktime)");
		}
		else if (commanddata.command == user_command::setdatetime
		      && command_integer(commanddata.param1).has_value() && command_integer(commanddata.param2).has_value()) {
			// a day of the year and a minute of the day
			int yearday = std::clamp(*command_integer(commanddata.param1), 0, 366);
			int minute = std::clamp(*command_integer(commanddata.param2), 0, 24 * 60 - 1);
			simulation::Time.set_time(yearday, minute);

            auto const weather { Global.Weather };
            // of the day taken, which the year has
            simulation::Environment.compute_season(simulation::Time.year_day());
            if( weather != Global.Weather ) {
                // HACK: force re-calculation of precipitation
                Global.Overcast = std::clamp( Global.Overcast - 0.0001f, 0.0f, 2.0f );
            }

            simulation::Environment.update_moon();
        }

		if (commanddata.command == user_command::setweather) {
			Global.fFogEnd = static_cast<float>(commanddata.param1);
			Global.Overcast = static_cast<float>(commanddata.param2);

			simulation::Environment.compute_weather();
		}

		if (commanddata.command == user_command::settemperature) {
			Global.AirTemperature = static_cast<float>(commanddata.param1);
			Global.Overcast = static_cast<float>(commanddata.param2);
			simulation::Environment.compute_weather();
			catenary_scene_temperature_later(); // ciężary kotwień i wysięgniki idą za temperaturą po kawałku (catenary_scene_frame)
		}

		if (commanddata.command == user_command::insertmodel) {
			std::istringstream ss(commanddata.payload);

			std::string name;
			std::string data;
			std::getline(ss, name, ':');
			std::getline(ss, data, ':');

			simulation::State.create_model(data, name, commanddata.location);
            simulation::State.create_eventlauncher("node -1 0 launcher eventlauncher 0 0 0 0.8 none -10000.0 obstacle_collision traintriggered end", name + "_snd", commanddata.location);
		}

		if (commanddata.command == user_command::deletemodel) {
			// a model of another name, or one already deleted, isn't there
			if (auto *model{simulation::Instances.find(commanddata.payload)}; model != nullptr)
				simulation::State.delete_model(model);
			if (auto *launcher{simulation::Events.FindEventlauncher(commanddata.payload + "_snd")}; launcher != nullptr)
				simulation::State.delete_eventlauncher(launcher);
		}

		if (commanddata.command == user_command::globalradiostop) {
			simulation::Region->RadioStop( commanddata.location );
		}

		if (commanddata.command == user_command::resetconsist) {
			TDynamicObject const *found_vehicle = simulation::Vehicles.find(commanddata.payload);
			TDynamicObject const *vehicle = found_vehicle;

			while (vehicle) {
				if (vehicle->Next())
					vehicle = vehicle->Next();
				else
					break;
			}

			while (vehicle) {
				// no damage, back on the rails with the state of the derailment cleared
				vehicle->physics->repair_damage();
				vehicle->physics->SetV(0.000001); // HACK: force vehicle position re-calculation
				vehicle->physics->SetDistCounter(0.0);
				vehicle->physics->SetOffsetTrackH(0.0);
				vehicle->physics->SetOffsetTrackV(0.0);

				// pantographs
				for( auto idx = 0; idx < vehicle->iAnimType[ ANIM_PANTS ]; ++idx ) {
					auto &pantograph { *vehicle->pants[idx].fParamPants };
					if( pantograph.PantWys >= 0.0 )  // negative value means pantograph is broken
						continue;
					pantograph.fAngleL = pantograph.fAngleL0;
					pantograph.fAngleU = pantograph.fAngleU0;
					pantograph.PantWys =
					pantograph.fLenL1 * std::sin( pantograph.fAngleL )
						+ pantograph.fLenU1 * std::sin( pantograph.fAngleU )
						+ pantograph.fHeight; 
				}

				vehicle = vehicle->Prev();
			}
		}

		if (commanddata.command == user_command::repaircoupler) {
			if (auto *vehicle{simulation::Vehicles.find(commanddata.payload)}; vehicle != nullptr) {
				using enum VehicleEnd;
				vehicle->physics->repair_coupler(EndOf(command_integer(commanddata.param1).value_or(0)) == rear ? rear : front);
			}
		}

		if (commanddata.command == user_command::fillcompressor) {
			TDynamicObject *vehicle = simulation::Vehicles.find(commanddata.payload);
			if (vehicle)
				vehicle->physics->air.Fill(8.0f * vehicle->physics->air.config.mainReservoirVolume);
		}

		if (commanddata.command == user_command::dynamicmove) {
			TDynamicObject *vehicle = simulation::Vehicles.find(commanddata.payload);
			if (vehicle)
				vehicle->move_set(commanddata.param1);
		}

		if (commanddata.command == user_command::consistteleport) {
			std::istringstream ss(commanddata.payload);

			std::string track_name;
			std::string vehicle_name;
			std::getline(ss, vehicle_name, '%');
			std::getline(ss, track_name, '%');

			TTrack *track = simulation::Paths.find(track_name);
			TDynamicObject *vehicle = simulation::Vehicles.find(vehicle_name);
			if (track == nullptr) {
				// not loaded, or its region of the logic was let go of (world.regions)
				WriteLog("Consist of \"" + vehicle_name + "\" not moved: no track \"" + track_name + "\"");
				vehicle = nullptr;
			}

			while (vehicle) {
				if (vehicle->Next())
					vehicle = vehicle->Next();
				else
					break;
			}

			double offset = 0.0;

			while (vehicle) {
				offset += vehicle->physics->Dim.L;
				vehicle->place_on_track(track, offset, false);
				vehicle = vehicle->Prev();
			}
		}

		if (commanddata.command == user_command::spawntrainset) {
			// the command is known, but nothing is spawned by it
		}

		if (commanddata.command == user_command::pullalarmchain) {
			TDynamicObject *vehicle = simulation::Vehicles.find(commanddata.payload);
			if (vehicle)
				vehicle->physics->AlarmChainSwitch(true);
		}

		if (commanddata.command == user_command::sendaicommand) {
			std::istringstream ss(commanddata.payload);

			std::string vehicle_name;
			std::string command;
			std::getline(ss, vehicle_name, '%');
			std::getline(ss, command, '%');

			TDynamicObject *vehicle = simulation::Vehicles.find(vehicle_name);
			glm::dvec3 location = commanddata.location;
			if (vehicle && vehicle->Mechanik)
				vehicle->Mechanik->PutCommand(command, commanddata.param1, commanddata.param2, &location);
		}

		if (commanddata.command == user_command::snapshotsave && commanddata.action == GLFW_PRESS) {
			snapshot::save_now();
		}

		if (commanddata.command == user_command::quitsimulation) {
            // TBD: allow clients to go into offline mode?
            Application.queue_quit(true);
		}

		if (DebugModeFlag) {
			using enum user_command;
			if (commanddata.command == timejump) {
				Time.update(commanddata.param1);
			}
			else if (commanddata.command == timejumplarge) {
				Time.update(20.0 * 60.0);
			}
			else if (commanddata.command == timejumpsmall) {
				Time.update(5.0 * 60.0);
			}
		}
	}
}

TAnimModel * state_manager::create_model(const std::string &src, const std::string &name, const glm::dvec3 &position, scene::layer_handle const Layer) {
	return m_serializer.create_model(src, name, position, Layer);
}

std::vector<TDynamicObject *> state_manager::insert_trainset(std::string const &Name, TTrack *Path, double const Offset, std::string const &Consist, bool const Reversed) {
	return m_serializer.insert_trainset(Name, Path, Offset, Consist, Reversed);
}

TEventLauncher * state_manager::create_eventlauncher(const std::string &src, const std::string &name, const glm::dvec3 &position) {
	return m_serializer.create_eventlauncher(src, name, position);
}

std::pair<int, int> state_manager::preview_include(std::string const &Directive, scene::layer_context const &Context, scene::layer_handle Layer, scene::instance_handle Instance) {
	return m_serializer.preview_include(Directive, Context, Layer, Instance);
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
	auto const result { m_serializer.preview_include(scene::Layers.directive(Instance), included.context, layer, Instance) };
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
	if (GfxRenderer) {
		GfxRenderer->Forget_Node(model);
	}
	scene::Layers.count(model->layer(), scene::layer_item::model, -1);
	scene::Layers.forget(model);
	Region->erase(model);
	Instances.purge(model);
}

bool state_manager::rename_model(TAnimModel *model, std::string const &name) const {
	if (model == nullptr || false == Instances.rename(model, name)) {
		return false;
	}
	model->m_name = (name == "none" ? std::string{} : name);
	scene::Layers.renamed(model);
	return true;
}

void state_manager::delete_eventlauncher(TEventLauncher *launcher) const {
	if (launcher == nullptr) {
		return;
	}
	launcher->dRadius = 0.0f; // disable it
}

// passes specified sound to all vehicles within range as a radio message broadcasted on specified channel
void
radio_message( sound_source *Message, int const Channel ) {

    if( Train != nullptr ) {
        Train->radio_message( Message, Channel );
    }
}

} // simulation

//---------------------------------------------------------------------------
