/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/
/*
    MaSzyna EU07 locomotive simulator
    Copyright (C) 2001-2004  Marcin Wozniak, Maciej Czapkiewicz and others

*/

// all the vehicles of the scenery and their update

#include "stdafx.h"
#include "vehicle/DynObj.h"
#include "physics/vehicle.h"
#include "vehicle/lightsprogrammer.h"
#include "simulation/simulation.h"
#include "simulation/blackboxrecorder.h"
#include "rendering/lightarray.h"
#include "vehicle/Camera.h"
#include "vehicle/Train.h"
#include "vehicle/odometer.h"
#include "vehicle/pulleemode.h"
#include "vehicle/Driver.h"
#include "world/worldgeometry.h"
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <format>
#include <functional>
#include <random>
#include <iterator>
#include <limits>
#include <numbers>
#include <numeric>
#include <optional>
#include <string_view>
#include <unordered_set>
#include <utility>
#include <vector>
#include "utilities/Globals.h"
#include "utilities/Timer.h"
#include "utilities/workerpool.h"
#include "utilities/lazyrandom.h"
#include "physics/components/hosetrains.h"
#include "utilities/Logs.h"
#include "utilities/glmHelpers.h"
#include "Console.h"
#include "world/Traction.h"
#include "audio/sound.h"
#include "model/MdlMngr.h"
#include "model/Model3d.h"
#include "vehicle/doorwings.h"
#include "rendering/renderer.h"
#include "editor/editorTerrainStreamer.hpp"
#include "application/uitranscripts.h"
#include "input/messaging.h"
#include "application/application.h"
#include "vehicle/Driver.h"
#include "vehicle/dynamic/internal.h"
#include "vehicle/dynamic/flankzones.h"
#include "vehicle/flankcontact.h"
#include "world/Fouling.h"

namespace
{


// a train on the same track this close to the end of the player's train is taken into the physical coupler model [m]
constexpr double coupler_physics_reach { 200.0 };
// and let go of once none of its vehicles is this close to the player's train [m]; farther than the reach, so that
// the trains don't switch to and fro between the models
constexpr double coupler_physics_release { 500.0 };

// the vehicle and those coupled with it, one after the other
std::vector<TDynamicObject *>
coupled_train( TDynamicObject *Vehicle ) {

    std::vector<TDynamicObject *> train { Vehicle };
    for (auto const direction : VehicleEnds) {
        auto *vehicle { Vehicle };
        auto side { direction };
        // a train of more vehicles than are on the tracks would be one coupled into a ring
        while( train.size() < 10000 ) {
            auto const &physics { *vehicle->physics };
            auto *next { physics.Neighbours[ side ].vehicle };
            if( next == nullptr
             || false == physics.Couplers[ side ].CouplingFlag.HasAny(Coupling::coupler)
             || std::ranges::find( train, next ) != train.end() ) {
                break;
            }
            train.emplace_back( next );
            // onwards from the end of the next vehicle away from this one
            side = EndOf( 1 - physics.Neighbours[ side ].vehicle_end );
            vehicle = next;
        }
    }
    return train;
}

// the trains on the same track the player's train is closing in on: those found at its free ends, near enough
std::vector<TDynamicObject *>
trains_closing_in( std::vector<TDynamicObject *> const &Train ) {

    std::vector<TDynamicObject *> trains;
    for( auto *vehicle : Train ) {
        for (auto const side : VehicleEnds) {
            auto const &physics { *vehicle->physics };
            auto const &neighbour { physics.Neighbours[ side ] };
            if( neighbour.vehicle == nullptr
             || physics.Couplers[ side ].CouplingFlag.HasAny(Coupling::coupler)
             || neighbour.distance > coupler_physics_reach
             || std::ranges::find( Train, neighbour.vehicle ) != Train.end() ) {
                continue;
            }
            std::ranges::copy( coupled_train( neighbour.vehicle ), std::back_inserter( trains ) );
        }
    }
    return trains;
}

// whether any vehicle of the train is within the distance of any vehicle of the other one
bool
trains_within( std::vector<TDynamicObject *> const &Train, std::vector<TDynamicObject *> const &Other, double const Distance ) {

    return std::ranges::any_of( Train, [&]( TDynamicObject const *Vehicle ) {
        return std::ranges::any_of( Other, [&]( TDynamicObject const *Othervehicle ) {
            return glm::distance( Vehicle->GetPosition(), Othervehicle->GetPosition() ) <= Distance; } ); } );
}

} // namespace

namespace {

// the seed of the engines a test run without the assets draws from in a frame (vehicle_table::m_owndraws), see own_draw_seed()
std::uint32_t frame_draw_seed( std::uint64_t const Frame, std::uint32_t const Phase ) {

    return own_draw_seed( Frame, Phase );
}

// the part of the seed of a vehicle's engine which is its own: of its name, the same whatever else the scenery has. made once,
// the hash of the names of all the vehicles in each frame took a fiftieth of it
std::uint32_t vehicle_draw_key( TDynamicObject const &Vehicle ) {

    if( false == Vehicle.m_drawkey.has_value() ) {
        Vehicle.m_drawkey = own_draw_key( Vehicle.name() );
    }
    return *Vehicle.m_drawkey;
}

// the time of the step of the vehicle at Index in vehicle_table::update(): the ones going by one step take it with the time of all
// the steps (Coarse)
double step_time( std::vector<std::uint8_t> const &Coarse, std::size_t const Index, double const Deltatime, double const Totaltime ) {

    return ( ( Index < Coarse.size() ) && ( Coarse[ Index ] != 0 ) ) ? Totaltime : Deltatime;
}

// the loops over all the vehicles of the table on the threads of worker_pool go by parts of VEHICLES_PER_PART vehicles, with a thread
// for each VEHICLES_PER_THREAD vehicles, up to all the cores: with fewer, waking the threads takes longer than the work
std::size_t constexpr VEHICLES_PER_PART { 16 };
std::size_t constexpr VEHICLES_PER_THREAD { 64 };

// Range( first, last ) for each part of Itemcount vehicles, on the threads of worker_pool when they are worth it
void for_each_part( std::size_t const Itemcount, std::function<void( std::size_t, std::size_t )> const &Range ) {

    auto const parts { ( Itemcount + VEHICLES_PER_PART - 1 ) / VEHICLES_PER_PART };
    auto const part = [ Itemcount, &Range ]( std::size_t const Part ) {
        Range( Part * VEHICLES_PER_PART, std::min( Itemcount, ( Part + 1 ) * VEHICLES_PER_PART ) ); };
    if( auto const threads { std::min( { worker_pool::capacity(), parts, Itemcount / VEHICLES_PER_THREAD } ) }; threads > 1 ) {
        Workers().run( parts, threads, part );
        return;
    }
    for( std::size_t index = 0; index < parts; ++index ) {
        part( index );
    }
}

// Work(), its time added to Time in milliseconds when there is one
template <typename Job>
void timed( float *const Time, Job const &Work ) {

    if( Time == nullptr ) {
        Work();
        return;
    }
    auto const started { std::chrono::steady_clock::now() };
    Work();
    *Time += std::chrono::duration<float, std::milli>( std::chrono::steady_clock::now() - started ).count();
}

} // namespace

// the physical coupler model covers the player's train and the trains it closes in on, on the same track; the others
// keep the legacy model, as the AI drives them in it
void
vehicle_table::update_coupler_physics() const {

    if( false == Global.coupler_physics
     || true == Global.coupler_physics_all ) {
        return;
    }
    auto *player { simulation::Train != nullptr ? simulation::Train->Dynamic() : nullptr };
    std::vector<TDynamicObject *> train;
    if( player != nullptr ) {
        train = coupled_train( player );
    }
    std::unordered_set<TDynamicObject *> covered { train.begin(), train.end() };
    for( auto *vehicle : trains_closing_in( train ) ) {
        covered.insert( vehicle );
    }

    std::unordered_set<TDynamicObject *> checked;
    for( auto *vehicle : m_items ) {
        if( covered.contains( vehicle ) ) {
            vehicle->physics->SetCouplerPhysics(true);
            continue;
        }
        if( false == vehicle->physics->CouplerPhysics()
         || checked.contains( vehicle ) ) {
            continue;
        }
        // a train taken in before stays in the model until it's far from the player's one, all of it alike
        auto const other { coupled_train( vehicle ) };
        checked.insert( other.begin(), other.end() );
        if( false == trains_within( other, train, coupler_physics_release ) ) {
            for( auto *othervehicle : other ) {
                othervehicle->physics->SetCouplerPhysics(false);
            }
        }
    }
}

// the constants of the physics of each vehicle and the vehicles next to it, on the threads of worker_pool: a vehicle
// changes only its own, and the others are looked at where they are, which nothing changes here (the wires of
// update_traction() don't count). so the results are those of doing the vehicles one after another. then the facts of
// each vehicle the loops of update() go by (vehicle_facts), once the places of all of them are known. a thread for each
// VEHICLES_PER_THREAD vehicles, up to all the cores: with fewer, waking the threads takes longer than the work
void
vehicle_table::update_neighbours_and_facts() {

    m_facts.resize( m_items.size() );
    for_each_part( m_items.size(), [ this ]( std::size_t const First, std::size_t const Last ) {
        for( auto index { First }; index < Last; ++index ) {
            auto *vehicle { m_items[ index ] };
            vehicle->m_tableindex = static_cast<std::uint32_t>( index );
            if( false == vehicle->bEnabled ) { continue; }
            vehicle->physics->ComputeConstans();
            vehicle->update_neighbours();
        } } );
    take_all_facts();
}

// the facts of all the vehicles (take_facts()), on the threads of worker_pool as update_neighbours_and_facts() does its part: each
// vehicle writes only its own facts and reads only the places of the others
void
vehicle_table::take_all_facts() {

    for_each_part( m_items.size(), [ this ]( std::size_t const First, std::size_t const Last ) {
        for( auto index { First }; index < Last; ++index ) {
            take_facts( index );
        } } );
}

// the facts of the vehicle at Index in the table (vehicle_facts), once the places of all of them (m_tableindex) are set
void
vehicle_table::take_facts( std::size_t const Index ) {

    auto const itemcount { m_items.size() };
    auto const *vehicle { m_items[ Index ] };
    auto const *physics { vehicle->physics };
    auto &fact { m_facts[ Index ] };
    fact.active = physics->PhysicActivation() || vehicle->MechInside;
    fact.loading = ( physics->LoadStatus() != 0 ) || ( vehicle->LoadExchangeTime() > 0.f );
    for( auto const side : VehicleEnds ) {
        auto const *neighbour { physics->Neighbours[ side ].vehicle };
        auto &place { fact.neighbours[ side == VehicleEnd::front ? 0 : 1 ] };
        place = vehicle_facts::nowhere;
        if( ( physics->Couplers[ side ].Connected != nullptr )
         && ( ( neighbour == nullptr ) || ( neighbour->physics != physics->Couplers[ side ].Connected ) ) ) {
            place = vehicle_facts::unseen;
            continue;
        }
        if( neighbour == nullptr ) { continue; }
        auto const other { neighbour->m_tableindex };
        place = ( ( other >= itemcount ) || ( m_items[ other ] != neighbour ) ) ? vehicle_facts::unseen : other;
    }
}

// legacy method, calculates changes in simulation state over specified time
void
vehicle_table::update( double Deltatime, int Iterationcount ) {
    // Ra: w zasadzie to trzeba by utworzyć oddzielną listę taboru do liczenia fizyki
    //    na którą by się zapisywały wszystkie pojazdy będące w ruchu
    //    pojazdy stojące nie potrzebują aktualizacji, chyba że np. ktoś im zmieni nastawę hamulca
    //    oddzielną listę można by zrobić na pojazdy z napędem, najlepiej posortowaną wg typu napędu
    // what the update goes through, for the debug panel. the counts are of the last call in the frame
    // a test run without the assets draws from engines of the vehicles' own, see m_owndraws
    m_owndraws = Global.test.skip_assets();
    ++m_drawframe;
    auto &counts { Timer::subsystem.vehicles };
    counts.all = static_cast<unsigned int>( m_items.size() );
    counts.enabled = counts.road = counts.ai = counts.active = 0;
    counts.kind = {};
    counts.standing = {};
    counts.awake = {};
    counts.steps += static_cast<unsigned int>( std::max( Iterationcount, 1 ) );
    // the kind of each vehicle: rail or road, near the camera or farther. the time of each vehicle in the loops below goes to its
    // kind, measured from the end of the one before it
    static std::vector<std::uint8_t> kinds;
    kinds.resize( m_items.size() );
    // road vehicles far from the camera with nobody inside go by one step of the physics in the frame, as long as all the steps
    // together (Global.physics_roadlod): their movement goes on, in coarser steps nobody is close enough to tell
    // not in a network session: which vehicles go coarse depends on the camera of each machine, so their movement and the draws of
    // Random() they make would part ways between the machines. nor with physics.fullphysics off, whose steps are long already: one
    // step for all of them would be the time of the whole frame, with the collisions looked at once in it
    static std::vector<std::uint8_t> coarse;
    coarse.assign( m_items.size(), 0 );
    auto const roadlod {
        Global.physics_roadlod
        && Global.FullPhysics
        && Global.network_servers.empty()
        && ( false == Global.network_client.has_value() ) };
    auto const camera { Global.pCamera.Pos };
    // the counts and the times by kind are for the debug panel only, which the test mode doesn't show: there the loop is
    // gone through only for the coarse steps, and the vehicles aren't timed
    auto const counted { false == Global.test.enabled };
    for( std::size_t index = 0; ( counted || roadlod ) && index < m_items.size(); ++index ) {
        auto const *vehicle { m_items[ index ] };
        auto const road { ( vehicle->physics->CategoryFlag & 2 ) != 0 };
        auto const distant { glm::length2( vehicle->GetPosition() - camera ) > Timer::subsystem.VEHICLE_NEAR * Timer::subsystem.VEHICLE_NEAR };
        kinds[ index ] = static_cast<std::uint8_t>( ( road ? 2 : 0 ) + ( distant ? 1 : 0 ) );
        coarse[ index ] = static_cast<std::uint8_t>( roadlod && road && distant && ( false == vehicle->MechInside ) && ( Iterationcount > 1 ) );
        if( false == counted ) { continue; }
        if( false == vehicle->bEnabled ) { continue; }
        ++counts.kind[ kinds[ index ] ];
        auto const *physics { vehicle->physics };
        if( physics->Vel < 0.01 ) {
            ++counts.standing[ kinds[ index ] ];
            if( ( false == road ) && physics->PhysicActivation() ) {
                // the test of physics::Vehicle::ComputeTotalForce(), part by part
                auto const moving = []( neighbour_data const &Neighbour ) {
                    return ( Neighbour.vehicle != nullptr )
                        && ( ( Neighbour.vehicle->physics->Vel > 0.0001 ) || Neighbour.vehicle->physics->accelerating() ); };
                auto &awake { counts.awake };
                ++awake.vehicles;
                if( physics->CabActive != 0 ) { ++awake.cab; }
                if( physics->Vel > 0.0001 ) { ++awake.speed; }
                if( physics->accelerating() ) { ++awake.acceleration; }
                if( physics->LastSwitchingTime < 5 ) { ++awake.switching; }
                if( physics->is_multiple_unit() ) { ++awake.multipleunit; }
                if( moving( physics->Neighbours[ VehicleEnd::front ] ) || moving( physics->Neighbours[ VehicleEnd::rear ] ) ) { ++awake.neighbour; }
            }
        }
    }
    auto const lap = [ & ]( std::size_t const Index, std::array<Timer::frame_stopwatch, 4> &Times, std::chrono::steady_clock::time_point &Mark ) {
        if( false == counted ) { return; }
        auto const now { std::chrono::steady_clock::now() };
        if( Index < kinds.size() ) {
            Times[ kinds[ Index ] ].add( std::chrono::duration<float, std::milli>( now - Mark ).count() );
        }
        Mark = now;
    };
    for( auto const *vehicle : m_items ) {
        if( false == counted ) { break; }
        if( false == vehicle->bEnabled ) { continue; }
        ++counts.enabled;
        if( vehicle->physics->CategoryFlag & 2 ) { ++counts.road; }
        if( ( vehicle->Mechanik != nullptr ) && vehicle->Mechanik->AIControllFlag() ) { ++counts.ai; }
        if( vehicle->physics->PhysicActivation() || vehicle->MechInside ) { ++counts.active; }
    }

    Timer::subsystem.vehicles_prepare.start();
    for( auto *vehicle : m_items ) {
        if( false == vehicle->bEnabled ) { continue; }
        // Ra: zmienić warunek na sprawdzanie pantografów w jednej zmiennej: czy pantografy i czy podniesione
        if( vehicle->physics->EnginePowerSource.SourceType == TPowerSource::CurrentCollector ) {
            update_traction( vehicle );
        }
    }
    update_neighbours_and_facts();
    // the buffer stops ahead of the free ends: on the main thread, it reports to the scenery
    for( auto *vehicle : m_items ) {
        if( vehicle->bEnabled ) {
            vehicle->update_track_ends();
        }
    }
    update_coupler_physics();
    Timer::subsystem.vehicles_prepare.stop();
    Timer::subsystem.vehicles_forces.start();
    auto const totaltime { Deltatime * Iterationcount }; // całkowity czas
    // the steps of the physics on many threads (Global.performance_multithreading), as many as the work is worth: a thread for each
    // STEPS_PER_THREAD steps of vehicles with the physics on, up to all the cores. not in a network session (network.server,
    // .client), which keeps the draws of Random() in step across the machines: the threads have engines of their own. the messages
    // to external programs (Global.iMultiplayer) don't mind
    auto constexpr STEPS_PER_THREAD { 128 };
    std::size_t work { 0 };
    for( std::size_t index = 0; index < m_items.size(); ++index ) {
        if( m_facts[ index ].active ) {
            work += ( coarse[ index ] != 0 ? 1 : static_cast<std::size_t>( std::max( Iterationcount, 1 ) ) );
        }
    }
    auto const network { ( false == Global.network_servers.empty() ) || Global.network_client.has_value() };
    auto const threads { (
        network ?
            1 :
            std::min( worker_pool::capacity(), std::max<std::size_t>( 1, ( work + STEPS_PER_THREAD / 2 ) / STEPS_PER_THREAD ) ) ) };
    // what keeps them in one thread, for the debug panel
    counts.capacity = static_cast<unsigned int>( worker_pool::capacity() );
    counts.singlethread = (
        false == Global.performance_multithreading ? std::string{ "performance.multithreading off" } :
        network ? std::string{ "network session" } :
        threads <= 1 ? std::string{ "too little work" } :
        std::string{} );
    counts.threads = 1;
    // with the engines of their own the groups are made with one thread too: the draws are the same whether it is one or more
    auto const parallel { ( ( threads > 1 ) || m_owndraws ) && update_steps_parallel( Deltatime, Iterationcount, coarse, threads ) };
    if( parallel ) {
        counts.threads = static_cast<unsigned int>( threads );
    }
    else {
    if( threads > 1 ) {
        counts.singlethread = "a vehicle coupled with one it doesn't see";
    }
    // a test run without the assets: each vehicle draws from an engine of its own for all its steps of the frame
    std::vector<lazy_random_engine> engines( m_owndraws ? m_items.size() : 0 );
    for( std::size_t index = 0; index < engines.size(); ++index ) {
        engines[ index ].seed[ 0 ] = frame_draw_seed( m_drawframe, 1 );
        engines[ index ].seed[ 1 ] = vehicle_draw_key( *m_items[ index ] );
    }
    auto *const mainengine { thread_lazy_random_engine() };
    auto const draws = [ & ]( std::size_t const Index ) {
        if( Index < engines.size() ) {
            set_thread_lazy_random_engine( &engines[ Index ] );
        } };
    auto mark { counted ? std::chrono::steady_clock::now() : std::chrono::steady_clock::time_point {} };
    if( Iterationcount > 1 ) {
        // ABu: ponizsze wykonujemy tylko jesli wiecej niz jedna iteracja
        for( int iteration = 0; iteration < Iterationcount - 1; ++iteration ) {
            std::size_t index { 0 };
            for( auto *vehicle : m_items ) {
                if( ( index >= coarse.size() ) || ( coarse[ index ] == 0 ) ) {
                    draws( index );
                    vehicle->UpdateForce( Deltatime );
                }
                lap( index++, Timer::subsystem.vehicles_forces_kind, mark );
            }
            index = 0;
            for( auto *vehicle : m_items ) {
                if( ( index >= coarse.size() ) || ( coarse[ index ] == 0 ) ) {
                    draws( index );
                    vehicle->FastUpdate( Deltatime );
                }
                lap( index++, Timer::subsystem.vehicles_forces_kind, mark );
            }
            update_brake_pipes( Deltatime );
        }
    }
    {
        std::size_t index { 0 };
        for( auto *vehicle : m_items ) {
            // the vehicles going by one step take it with the time of all of them
            auto const coarsestep { ( index < coarse.size() ) && ( coarse[ index ] != 0 ) };
            draws( index );
            vehicle->UpdateForce( coarsestep ? totaltime : Deltatime );
            lap( index++, Timer::subsystem.vehicles_forces_kind, mark );
        }
    }
    set_thread_lazy_random_engine( mainengine );
    }
    Timer::subsystem.vehicles_forces.stop();

    update_off_track_contacts( totaltime );
    update_flank_contacts( totaltime );

    Timer::subsystem.vehicles_update.start();
    if( Global.physics_parallelupdate && false == network ) {
        update_staged( Deltatime, totaltime, coarse, counted );
        for( std::size_t index = 0; index < m_updatetimes.size(); ++index ) {
            Timer::subsystem.vehicles_update_kind[ kinds[ index ] ].add( m_updatetimes[ index ] );
        }
    }
    else {
        std::size_t index { 0 };
        // a test run without the assets: each vehicle draws from an engine of its own, see m_owndraws
        lazy_random_engine engine;
        auto *const mainengine { thread_lazy_random_engine() };
        auto mark { counted ? std::chrono::steady_clock::now() : std::chrono::steady_clock::time_point {} };
        // the vehicles whose hoses exchange their air after the loop are taken right after their update, while their memory
        // is at hand: only the step of a vehicle itself leaves its hoses to exchange, and nothing else in the loop clears them
        m_brakepipes.clear();
        for( auto *vehicle : m_items ) {
            auto const coarsestep { ( index < coarse.size() ) && ( coarse[ index ] != 0 ) };
            if( m_owndraws ) {
                engine.engine.reset();
                engine.seed[ 0 ] = frame_draw_seed( m_drawframe, 2 );
                engine.seed[ 1 ] = vehicle_draw_key( *vehicle );
                set_thread_lazy_random_engine( &engine );
            }
            // Ra 2015-01: tylko tu przelicza sieć trakcyjną
            vehicle->Update( coarsestep ? totaltime : Deltatime, totaltime );
            collect_brake_pipes( vehicle );
            lap( index++, Timer::subsystem.vehicles_update_kind, mark );
        }
        set_thread_lazy_random_engine( mainengine );
    }
    exchange_brake_pipes( Deltatime );
    Timer::subsystem.vehicles_update.stop();

    report_derailments();

    // jeśli jest coś do usunięcia z listy, to trzeba na końcu
    erase_disabled();

    // the odometers are saved now and then, a crash doesn't lose more than the last minute
    m_odometersavetimer += totaltime;
    if( m_odometersavetimer >= 60.0 ) {
        save_odometers();
    }
}
namespace
{


// the body of the vehicle as it stands, for the contacts: off the track by its motion, on the track upright on it
derail_motion::footprint footprint_of( TDynamicObject const &Vehicle ) {

    auto const &physics { *Vehicle.physics };
    derail_motion::pose pose;
    if( physics.OffTrack.active() ) {
        pose = physics.OffTrack.current();
    }
    else {
        // in the plan, as the motion off the track is (world_geometry::plan_point)
        pose.position = world_geometry::plan_point( Vehicle.GetPosition() );
        pose.front = world_geometry::plan_vector( Vehicle.VectorFront() );
        pose.left = world_geometry::plan_vector( Vehicle.VectorLeft() );
        pose.up = world_geometry::plan_vector( Vehicle.VectorUp() );
    }
    auto const &shape { physics.OffTrack.shape() };
    return derail_motion::footprint_of(
        pose, physics.Dim.L,
        physics.OffTrack.active() ? shape.width : ( physics.Dim.W > 0.5 ? physics.Dim.W : 3.0 ),
        physics.OffTrack.active() ? shape.height : ( physics.Dim.H > 2.0 ? physics.Dim.H : 4.0 ) );
}

// the vehicle as a body in a contact
derail_motion::contact_body contact_body_of( TDynamicObject const &Vehicle ) {

    auto const &physics { *Vehicle.physics };
    derail_motion::contact_body body;
    body.mass = physics.TotalMass();
    if( physics.OffTrack.active() ) {
        body.base = physics.OffTrack.base();
        body.velocity = physics.OffTrack.velocity();
        body.yaw_rate = physics.OffTrack.yaw_rate();
        body.gyration = physics.OffTrack.gyration();
    }
    else {
        // on the rails it goes along them only
        // in the plan, as the motion off the track is
        auto const planfront { world_geometry::plan_vector( Vehicle.VectorFront() ) };
        glm::dvec3 const front { planfront.x, 0.0, planfront.z };
        auto const length { glm::length( front ) };
        body.guided = true;
        body.guide = length > 1e-6 ? front / length : glm::dvec3 { 0.0, 0.0, 1.0 };
        body.base = world_geometry::plan_point( Vehicle.GetPosition() );
        body.velocity = body.guide * physics.V();
    }
    return body;
}

// how the two came to overlap, for the log
std::string_view overlap_kind( TDynamicObject const &First, TDynamicObject const &Second ) {

    auto const offtrack { First.physics->OffTrack.active() && Second.physics->OffTrack.active() };
    for (auto const end : VehicleEnds) {
        if( First.physics->Couplers[ end ].Connected == Second.physics
         && First.physics->Couplers[ end ].CouplingFlag != Coupling::none ) {
            return offtrack ? "coupled, both off the track" : "coupled, one on the rails";
        }
        if( First.physics->Neighbours[ end ].vehicle == &Second ) {
            return offtrack ? "neighbours, both off the track" : "neighbours, one on the rails";
        }
    }
    return offtrack ? "not neighbours, both off the track" : "not neighbours, one on the rails";
}

} // namespace

void
vehicle_table::report_derailments() {

    for( auto *vehicle : m_items ) {
        if( false == vehicle->bEnabled ) { continue; }
        if( auto const *notice { vehicle->new_derailment() } ) {
            simulation::State.report_derailment( *vehicle, *notice );
        }
    }
}

void
vehicle_table::update_off_track_contacts( double const Deltatime ) {

    if( Global.derailment != global_settings::derailment_model::physical || Deltatime <= 0.0 ) {
        return;
    }
    // by their places in the table: the order the pairs are taken in is the same in every run
    std::vector<std::size_t> offtrack;
    for( std::size_t index = 0; index < m_items.size(); ++index ) {
        if( m_items[ index ]->bEnabled && m_items[ index ]->physics->OffTrack.active() ) {
            offtrack.push_back( index );
        }
    }
    if( offtrack.empty() ) {
        return;
    }
    auto const started { off_track_clock::now() };
    auto deepest { 0.0 };
    std::string deepestpair;
    auto resting { true };
    for( auto const place : offtrack ) {
        auto *vehicle { m_items[ place ] };
        resting = resting && vehicle->physics->OffTrack.at_rest();
        auto const print { footprint_of( *vehicle ) };
        auto const reach { std::hypot( print.half_length, print.half_width ) };
        for( std::size_t otherplace = 0; otherplace < m_items.size(); ++otherplace ) {
            auto *other { m_items[ otherplace ] };
            if( otherplace == place || false == other->bEnabled ) {
                continue;
            }
            // each pair of two off the track once
            auto const otheroff { other->physics->OffTrack.active() };
            if( otheroff && otherplace < place ) {
                continue;
            }
            // the bounding circles first
            auto const apart { world_geometry::plan_vector( other->GetPosition() - vehicle->GetPosition() ) };
            auto const otherreach { 0.5 * other->physics->Dim.L + std::max( other->physics->Dim.W, other->physics->Dim.H ) };
            if( glm::length( glm::dvec3 { apart.x, 0.0, apart.z } ) > reach + otherreach + 1.0 ) {
                continue;
            }
            auto const otherprint { footprint_of( *other ) };
            auto const hit { derail_motion::collide( print, otherprint ) };
            if( false == hit.has_value() ) {
                continue;
            }
            if( hit->depth > deepest ) {
                deepest = hit->depth;
                deepestpair = std::format( "{} and {}, {}", vehicle->physics->Name, other->physics->Name, overlap_kind( *vehicle, *other ) );
            }
            auto const body { contact_body_of( *vehicle ) };
            auto const otherbody { contact_body_of( *other ) };
            auto const impulse { derail_motion::contact_impulse( *hit, body, otherbody ) };
            // the one off the track: kicked, and moved out of the other one (half of the way when both are off it)
            auto const [ velocity, yawrate ] { derail_motion::impulse_change( body, -impulse, hit->point ) };
            auto &motion { vehicle->physics->OffTrack };
            auto const share { otheroff ? 0.5 : 1.0 };
            auto const correction { derail_motion::contact_correction * std::max( 0.0, hit->depth - derail_motion::contact_slop ) };
            if( glm::length( impulse ) > 0.0 ) {
                motion.kick( velocity, yawrate );
                vehicle->physics->SetV(motion.speed());
            }
            if( correction > 0.0 ) {
                motion.nudge( -hit->normal * ( share * correction ) );
                vehicle->place_off_track();
            }
            if( otheroff ) {
                auto const [ othervelocity, otheryawrate ] { derail_motion::impulse_change( otherbody, impulse, hit->point ) };
                auto &othermotion { other->physics->OffTrack };
                if( glm::length( impulse ) > 0.0 ) {
                    othermotion.kick( othervelocity, otheryawrate );
                    other->physics->SetV(othermotion.speed());
                }
                if( correction > 0.0 ) {
                    othermotion.nudge( hit->normal * ( share * correction ) );
                    other->place_off_track();
                }
                continue;
            }
            // one on the rails: along them into its speed, across them on its wheels, as a coupling pulls them off
            auto &otherPhysics { *other->physics };
            otherPhysics.SetV( otherPhysics.V() + glm::dot( impulse, otherbody.guide ) / std::max( otherPhysics.TotalMass(), 1.0 ) );
            if( otherPhysics.DamageFlag.HasAll(VehicleDamage::derailed) ) {
                continue;
            }
            glm::dvec3 const otherleft { otherbody.guide.z, 0.0, -otherbody.guide.x };
            auto const across { glm::dot( impulse, otherleft ) / Deltatime };
            auto const mass { otherPhysics.TotalMass() - otherPhysics.Mred() };
            auto const ratio { derail_motion::pull_ratio( std::abs( across ), 0.5 * std::numbers::pi, mass, otherPhysics.NAxles() ) };
            // held over the window of the climbing as the bodies slide along each other, or a hit three times as hard
            // at once: the wheels jump the rail
            auto const sliding { glm::length( derail_motion::velocity_at( body, hit->point ) - otherbody.velocity ) * Deltatime };
            if( other->m_struck.update( ratio >= derailment::climbing_limit, sliding ) || ratio >= 3.0 * derailment::climbing_limit ) {
                otherPhysics.pull_off(
                    across >= 0.0 ? 1 : -1,
                    mass > 0.0 ? std::abs( across ) / mass : 0.0,
                    std::format( "Y/Q {:.2f} from {} running into it, {:.0f} kN across", ratio, vehicle->physics->Name, std::abs( across ) / 1000.0 ) );
                other->m_struck.reset();
            }
        }
    }
    // the log: every second the most the bodies overlapped by, once more when all of them are at rest
    if( deepest > m_overlapmost ) {
        m_overlapmost = deepest;
        m_overlappair = deepestpair;
    }
    m_overlapdue -= Deltatime;
    if( ( m_overlapdue <= 0.0 && false == resting ) || ( resting && false == m_overlaplogged ) ) {
        WriteLog( std::format(
            "derailment: the bodies overlap by up to {:.2f} m{} over the last second, {:.2f} m now{}",
            m_overlapmost, m_overlapmost > 0.0 ? " (" + m_overlappair + ")" : std::string {}, deepest, resting ? ", all at rest" : "" ) );
        m_overlapmost = 0.0;
        m_overlappair.clear();
        m_overlapdue = 1.0;
        m_overlaplogged = resting;
    }
    if( false == resting ) {
        m_overlaplogged = false;
    }
    auto const took { vehicle_dynamic::seconds_since( started ) };
    if( took > off_track_slow ) {
        ErrorLog( std::format( "derailment: warning: the contacts of {} vehicles off the track took {:.0f} ms", offtrack.size(), took * 1000.0 ) );
    }
}

namespace {

// a vehicle on the rails of the flank contacts: enabled, on rails, not off them
bool on_rails( TDynamicObject const &Vehicle ) {

    return Vehicle.bEnabled
        && TestFlag( Vehicle.physics->CategoryFlag, 1 )
        && ( false == Vehicle.physics->OffTrack.active() );
}

// coupled to each other, or the neighbours the search along the track found: their ends meet, not their sides. without
// Neighbours (physics.collisions monitor) only the couplings: the legacy search takes a vehicle on the other way of a switch,
// beside this one, for one ahead of it, and the monitor is to tell what the flank contacts would make of such a pair
bool joined( TDynamicObject const &First, TDynamicObject const &Second, bool const Neighbours ) {

    for( auto const end : VehicleEnds ) {
        if( auto const &coupler { First.physics->Couplers[ end ] }; coupler.Connected == Second.physics && coupler.CouplingFlag != Coupling::none ) { return true; }
        if( false == Neighbours ) { continue; }
        if( First.physics->Neighbours[ end ].vehicle == &Second ) { return true; }
        if( Second.physics->Neighbours[ end ].vehicle == &First ) { return true; }
    }
    return false;
}

// two vehicles in line meeting by their buffers: the collision of their ends (collision.cpp) takes them, as in the search for
// the neighbours on a switch, also after it broke their couplers or lost them as neighbours
bool ends_meet( TDynamicObject const &First, TDynamicObject const &Second ) {

    auto const placed = []( TDynamicObject const &Vehicle ) {
        return flank::Placed { Vehicle.GetPosition(), Vehicle.VectorFront(), Vehicle.physics->Dim.L, Vehicle.physics->Dim.W > 0.5 ? Vehicle.physics->Dim.W : 3.0 }; };
    return flank::EndsMeet( placed( First ), placed( Second ) );
}

// the vehicle in a flank contact
flank::Body flank_body( TDynamicObject const &Vehicle, derail_motion::footprint const &Print ) {

    auto const &physics { *Vehicle.physics };
    flank::Body body;
    body.mass = physics.TotalMass();
    body.wheelMass = physics.TotalMass() - physics.Mred();
    body.axles = physics.NAxles() > 0 ? physics.NAxles() : 4;
    body.pivots = physics.BDist();
    body.print = Print;
    glm::dvec3 const front { Vehicle.VectorFront().x, 0.0, Vehicle.VectorFront().z };
    auto const length { glm::length( front ) };
    body.guide = length > 1e-6 ? front / length : glm::dvec3 { 0.0, 0.0, 1.0 };
    body.speed = physics.V();
    return body;
}

// the change of the speed along the rails by the force through the step
void push_along( TDynamicObject &Vehicle, double const Force, double const Deltatime ) {

    auto &physics { *Vehicle.physics };
    if( Force == 0.0 || physics.TotalMass() <= 0.0 ) { return; }
    physics.SetV( physics.V() + Force * Deltatime / physics.TotalMass() );
}

// whether the wheels of the vehicle climbed the rail in the contact: then it leaves the rails
void climb_off( TDynamicObject &Vehicle, flank::Climb &Climb, flank::Load const &Load, double const Deltatime, std::string_view const Other ) {

    auto &physics { *Vehicle.physics };
    if( physics.DamageFlag.HasAll( VehicleDamage::derailed ) || false == Global.crash_damage || DebugModeFlag ) {
        Climb.Reset();
        return;
    }
    if( auto const travel { std::abs( physics.V() ) * Deltatime }; false == Climb.Update( Load, travel ) ) { return; }
    auto const mass { physics.TotalMass() - physics.Mred() };
    auto const how { ( Load.corner && Load.ratio < 3.0 * derailment::climbing_limit ) ? std::format( ", the flange climbing over {:.2f} m", Climb.Distance() ) : std::string { ", at once" } };
    physics.DerailFlank(
        Load.across >= 0.0 ? 1 : -1,
        mass > 0.0 ? std::abs( Load.across ) / mass : 0.0,
        std::format( "Y/Q {:.2f} from {}, {:.0f} kN across{}", std::min( Load.ratio, 99.0 ), Other, std::abs( Load.across ) / 1000.0, how ) );
    Climb.Reset();
}

// which of the two hit the other: the one with its end in the contact, of two such or none the faster one
bool first_strikes( flank::Response const &Response, TDynamicObject const &First, TDynamicObject const &Second ) {

    if( Response.first.corner != Response.second.corner ) {
        return Response.first.corner;
    }
    return std::abs( First.physics->V() ) >= std::abs( Second.physics->V() );
}

// how the two met, for the log
std::string_view meeting_of( flank::Response const &Response ) {

    if( Response.first.corner && Response.second.corner ) { return "corner to corner"; }
    if( Response.first.corner || Response.second.corner ) { return "an end into a side"; }
    return "side to side";
}

// [m] from the axis of a way the room of a vehicle on it reaches at the fouling point: half the spacing of the axes there
constexpr double foulRoom { 0.5 * fouling::kNominal };

// the corners of the body of the vehicle, level
std::array<glm::dvec3, 4> corners_of( TDynamicObject const &Vehicle ) {

    auto const print { footprint_of( Vehicle ) };
    glm::dvec3 const side { print.axis.z, 0.0, -print.axis.x };
    std::array<glm::dvec3, 4> corners;
    for( std::size_t corner = 0; corner < corners.size(); ++corner ) {
        corners[ corner ] = print.centre + print.axis * ( corner < 2 ? print.half_length : -print.half_length ) + side * ( corner % 2 == 0 ? print.half_width : -print.half_width );
    }
    return corners;
}

// how far the body of the vehicle reaches into the room of the other way of a switch whose zone it stands in [m], by the
// switch: a corner of it closer to the axis of that way, up to its fouling point, than foulRoom
std::vector<std::pair<TTrack const *, double>> foul_of( TDynamicObject const &Vehicle, flank_zones const &Zones ) {

    std::vector<std::pair<TTrack const *, double>> result;
    auto const corners { corners_of( Vehicle ) };
    for( auto const *axle : { &Vehicle.Axle0, &Vehicle.Axle1 } ) {
        auto const *zones { Zones.zones_of( axle->GetTrack() ) };
        if( zones == nullptr ) { continue; }
        for( auto const &zone : *zones ) {
            auto const way { zone.path >= 0 ? zone.path : axle->GetPath() };
            if( way < 0 ) { continue; }
            auto nearest { std::numeric_limits<double>::max() };
            for( auto const &corner : corners ) {
                nearest = std::min( nearest, Zones.clearance( zone.track, 1 - way, corner ) );
            }
            if( nearest >= foulRoom ) { continue; }
            if( auto const known { std::ranges::find( result, zone.track, &std::pair<TTrack const *, double>::first ) }; known != result.end() ) {
                known->second = std::max( known->second, foulRoom - nearest );
            }
            else {
                result.emplace_back( zone.track, foulRoom - nearest );
            }
        }
    }
    return result;
}

} // namespace

void
vehicle_table::prepare_flank_zones() {

    if( m_flankzones == nullptr ) {
        m_flankzones = std::make_shared<flank_zones>();
    }
    if( false == m_flankzones->built_for( simulation::Paths ) ) {
        auto const started { off_track_clock::now() };
        m_flankzones->build( simulation::Paths );
        WriteLog( std::format( "flank contacts: the fouling zones of {} switches, made in {:.0f} ms", m_flankzones->switch_count(), vehicle_dynamic::seconds_since( started ) * 1000.0 ) );
    }
}

void
vehicle_table::log_foul_vehicles() const {

    std::size_t count { 0 };
    for( auto const *vehicle : m_items ) {
        if( false == on_rails( *vehicle ) ) { continue; }
        auto const foul { foul_of( *vehicle, *m_flankzones ) };
        for( auto const &[ track, depth ] : foul ) {
            WriteLog( std::format( "trackcheck: {}: stands foul of the switch {}, {:.2f} m into the room of its other way", vehicle->name(), track->name(), depth ) );
        }
        count += foul.empty() ? 0 : 1;
    }
    WriteLog( std::format( "trackcheck: {} vehicles stand foul of a switch, short of its fouling point", count ) );
}

void
vehicle_table::tracks_changed() {

    if( m_flankzones != nullptr ) {
        m_flankzones->invalidate();
    }
}

void
vehicle_table::update_flank_contacts( double const Deltatime ) {

    // physics.collisions new: the contacts act; monitor: the log tells of them, the vehicles go through each other as before
    auto const acting { Global.collisions == global_settings::collision_model::physical && Global.collisions_flank };
    auto const watching { Global.collisions == global_settings::collision_model::monitor && Global.collisions_flank };
    // physics.trackcheck: the vehicles standing foul of a switch, once at the start, whatever the collisions
    auto const checking { Global.track_check && false == m_foulchecked };
    if( ( false == acting && false == watching && false == checking ) || Deltatime <= 0.0 ) {
        return;
    }
    prepare_flank_zones();
    if( checking ) {
        m_foulchecked = true;
        log_foul_vehicles();
    }
    if( false == acting && false == watching ) {
        return;
    }
    // the moving vehicles with an axle in a fouling zone, with those on the other way of its switch: most have none
    m_flankpairs.clear();
    for( auto *vehicle : m_items ) {
        if( on_rails( *vehicle ) && std::abs( vehicle->physics->V() ) > 0.01 ) {
            gather_flank_pairs( vehicle );
        }
    }
    auto &contacts { m_flankzones->contacts };
    if( m_flankpairs.empty() && contacts.empty() ) {
        return;
    }
    // each pair once, in the order of the table: the same in every run
    std::unordered_map<TDynamicObject const *, std::size_t> places;
    for( std::size_t place = 0; place < m_items.size(); ++place ) {
        places.emplace( m_items[ place ], place );
    }
    for( auto &[ first, second ] : m_flankpairs ) {
        if( places[ second ] < places[ first ] ) {
            std::swap( first, second );
        }
    }
    std::ranges::sort( m_flankpairs, [ &places ]( auto const &Left, auto const &Right ) {
        return std::pair { places[ Left.first ], places[ Left.second ] } < std::pair { places[ Right.first ], places[ Right.second ] }; } );
    auto const repeated { std::ranges::unique( m_flankpairs ) };
    m_flankpairs.erase( repeated.begin(), repeated.end() );
    for( auto &[ vehicles, contact ] : contacts ) {
        contact.seen = false;
    }
    for( auto const &[ first, second ] : m_flankpairs ) {
        flank_contact( *first, *second, Deltatime, acting );
    }
    // the contacts which ended: told in the log
    std::erase_if( contacts, [ acting ]( auto const &Entry ) {
        auto const &contact { Entry.second };
        if( contact.seen ) { return false; }
        if( false == acting ) {
            WriteLog( std::format( "flank collision monitor: {} apart again, overlapped by up to {:.2f} m", contact.names, contact.depth ) );
            return true;
        }
        WriteLog( std::format(
            "flank collision: {} apart again, overlapped by up to {:.2f} m, {:.0f} kN at most, Y/Q up to {:.2f} / {:.2f}",
            contact.names, contact.depth, contact.force / 1000.0, std::min( contact.ratio1, 99.0 ), std::min( contact.ratio2, 99.0 ) ) );
        return true; } );
}

flank_zones &
vehicle_table::flank_state() {

    if( m_flankzones == nullptr ) {
        m_flankzones = std::make_shared<flank_zones>();
    }
    return *m_flankzones;
}

void
vehicle_table::gather_flank_pairs( TDynamicObject *Vehicle ) {

    for( auto const *axle : { &Vehicle->Axle0, &Vehicle->Axle1 } ) {
        auto const *zones { m_flankzones->zones_of( axle->GetTrack() ) };
        if( zones == nullptr ) { continue; }
        for( auto const &zone : *zones ) {
            // the way of the switch the vehicle is on: of its track, on the switch of its axle
            auto const way { zone.path >= 0 ? zone.path : axle->GetPath() };
            if( way < 0 ) { continue; }
            // the vehicles on the switch on the other way, and on the tracks of the other way
            for( auto *other : zone.track->Dynamics ) {
                if( other != Vehicle && other->path_on( zone.track ) != way ) {
                    m_flankpairs.emplace_back( Vehicle, other );
                }
            }
            for( auto const *track : m_flankzones->tracks_of( zone.track, 1 - way ) ) {
                for( auto *other : track->Dynamics ) {
                    if( other != Vehicle ) {
                        m_flankpairs.emplace_back( Vehicle, other );
                    }
                }
            }
        }
    }
}

void
vehicle_table::flank_contact( TDynamicObject &First, TDynamicObject &Second, double const Deltatime, bool const Acting ) const {

    if( false == on_rails( First ) || false == on_rails( Second ) || joined( First, Second, Acting ) || ends_meet( First, Second ) ) {
        return;
    }
    // the bounding circles first
    auto const apart { Second.GetPosition() - First.GetPosition() };
    if( auto const reach { 0.5 * ( First.physics->Dim.L + Second.physics->Dim.L ) + std::max( First.physics->Dim.W, Second.physics->Dim.W ) + 1.0 };
        glm::length( glm::dvec3 { apart.x, 0.0, apart.z } ) > reach ) {
        return;
    }
    auto const print { footprint_of( First ) };
    auto const otherprint { footprint_of( Second ) };
    auto const hit { derail_motion::collide( print, otherprint ) };
    if( false == hit.has_value() ) {
        return;
    }
    auto const firstbody { flank_body( First, print ) };
    auto const secondbody { flank_body( Second, otherprint ) };
    auto const response { flank::Respond( *hit, firstbody, secondbody, Deltatime ) };
    auto &contacts { m_flankzones->contacts };
    auto const key { std::pair<TDynamicObject const *, TDynamicObject const *> { &First, &Second } };
    auto found { contacts.find( key ) };
    if( found == contacts.end() ) {
        if( response.force <= 0.0 ) {
            // side by side without closing in: placed so by the scenery, or tracks too close together. nothing to tell
            return;
        }
        auto const strikes { first_strikes( response, First, Second ) };
        auto const &striker { strikes ? First : Second };
        auto const &struck { strikes ? Second : First };
        auto const relative { glm::length( secondbody.guide * secondbody.speed - firstbody.guide * firstbody.speed ) };
        WriteLog( std::format(
            "{} {} {} {} at {:.0f} km/h, {:.0f} km/h between them, closing in at {:.1f} km/h, {}",
            Acting ? "flank collision:" : "flank collision monitor:", striker.physics->Name, Acting ? "hit" : "would hit", struck.physics->Name, std::abs( striker.physics->V() ) * 3.6, relative * 3.6, response.closing * 3.6, meeting_of( response ) ) );
        found = contacts.try_emplace( key ).first;
        found->second.names = std::format( "{} and {}", First.physics->Name, Second.physics->Name );
    }
    auto &contact { found->second };
    contact.seen = true;
    contact.depth = std::max( contact.depth, hit->depth );
    if( false == Acting ) {
        // physics.collisions monitor: told only, they go through each other
        return;
    }
    contact.force = std::max( contact.force, response.force );
    contact.ratio1 = std::max( contact.ratio1, response.first.ratio );
    contact.ratio2 = std::max( contact.ratio2, response.second.ratio );
    push_along( First, response.first.along, Deltatime );
    push_along( Second, response.second.along, Deltatime );
    climb_off( First, contact.first, response.first, Deltatime, Second.physics->Name );
    climb_off( Second, contact.second, response.second, Deltatime, First.physics->Name );
}

std::shared_ptr<derail_motion::mesh_ground const>
vehicle_table::off_track_terrain( glm::dvec2 const &Min, glm::dvec2 const &Max ) {

    std::erase_if( m_offtrackterrains, []( auto const &Terrain ) { return Terrain.expired(); } );
    for( auto const &terrain : m_offtrackterrains ) {
        if( auto shared { terrain.lock() }; shared != nullptr && shared->covers( Min, Max ) ) {
            return shared;
        }
    }
    return {};
}

void
vehicle_table::share_off_track_terrain( std::shared_ptr<derail_motion::mesh_ground const> const &Terrain ) {

    if( Terrain != nullptr ) {
        m_offtrackterrains.emplace_back( Terrain );
    }
}

// the air exchange through the brake and main reservoir hoses of the vehicles which stepped their physics, after all of them did
void
vehicle_table::update_brake_pipes( double const Deltatime ) {

    m_brakepipes.clear();
    for( auto const *vehicle : m_items ) {
        collect_brake_pipes( vehicle );
    }
    exchange_brake_pipes( Deltatime );
}

void
vehicle_table::collect_brake_pipes( TDynamicObject const *Vehicle ) {

    if( ( true == Vehicle->physics->brakePipe.CouplersPending() )
     || ( true == Vehicle->physics->mainPipe.CouplersPending() ) ) {
        m_brakepipes.push_back( Vehicle->physics );
    }
}

void
vehicle_table::exchange_brake_pipes( double const Deltatime ) {

    // the clusters of the trains at once, on the threads of worker_pool: a thread for each MEMBERS_PER_THREAD vehicles
    // exchanged, up to all the cores. with fewer, waking the threads takes longer than the work, so they go one after another
    if( false == static_cast<bool>( m_hosetrains.run ) ) {
        m_hosetrains.run = []( std::size_t const Count, std::size_t const Members, std::function<void( std::size_t )> const &Work ) {
            std::size_t constexpr MEMBERS_PER_THREAD { 64 };
            if( auto const threads { std::min( { worker_pool::capacity(), Count, Members / MEMBERS_PER_THREAD } ) }; threads > 1 ) {
                Workers().run( Count, threads, Work );
                return;
            }
            for( std::size_t index = 0; index < Count; ++index ) {
                Work( index );
            }
        };
    }
    physics::UpdatePipeCouplers( m_brakepipes, Deltatime, m_hosetrains );
}

// records the odometer states of the vehicles and saves them for the next sessions (eu07/maszyna#72)
void
vehicle_table::save_odometers() {

    m_odometersavetimer = 0.0;
    auto &odometers { odometer::states() };
    for( auto const *vehicle : m_items ) {
        if( vehicle->physics != nullptr ) {
            odometer::record( odometers, vehicle->name(), vehicle->physics->HasDriverCab(), vehicle->physics->Odometer );
        }
    }
    odometer::save();
}

// the steps of the physics of vehicle_table::update() (UpdateForce() and FastUpdate() of each vehicle, Iterationcount times) on up
// to Threads threads of worker_pool. a step acts on the vehicle itself, on the ones coupled with it, and on the ones seen ahead or
// behind it (CollisionDetect() changes the speed of the other one); the movement along the tracks, the events and the sounds wait
// for Update(). so the vehicles are put in groups which act on nothing outside them, and each group goes through all its steps in
// one thread, its vehicles in their order, the groups at once: what doing them one by one gives. the groups of vehicles exchanging
// their load, which can load the models of it, are done in the main thread. Coarse: as in update(). returns false, having done
// nothing, when a vehicle is coupled with one it doesn't see next to it, which the groups don't account for
bool
vehicle_table::update_steps_parallel( double const Deltatime, int const Iterationcount, std::vector<std::uint8_t> const &Coarse, std::size_t const Threads ) {

    if( false == make_groups() ) {
        return false;
    }
    auto const groupcount { m_groupcount };
    // the groups done in the main thread, and the others largest first, for the threads to end close to one another
    m_threadgroups.clear();
    m_maingroups.clear();
    std::size_t largest { 0 };
    for( std::size_t group = 0; group < groupcount; ++group ) {
        largest = std::max( largest, m_groups[ group ].size() );
        auto const loading { std::ranges::any_of(
            m_groups[ group ],
            [ this ]( std::uint32_t const Index ) {
                return m_facts[ Index ].loading; } ) };
        ( loading ? m_maingroups : m_threadgroups ).push_back( static_cast<std::uint32_t>( group ) );
    }
    std::sort(
        std::begin( m_threadgroups ), std::end( m_threadgroups ),
        [ this ]( std::uint32_t const Left, std::uint32_t const Right ) {
            return m_groups[ Left ].size() > m_groups[ Right ].size(); } );
    auto &counts { Timer::subsystem.vehicles };
    counts.groups = static_cast<unsigned int>( groupcount );
    counts.largestgroup = static_cast<unsigned int>( largest );
    counts.maingroups = static_cast<unsigned int>( m_maingroups.size() );

    // all the steps of a group, in the order update() makes them
    auto const totaltime { Deltatime * Iterationcount };
    auto const coarse = [ & ]( std::uint32_t const Index ) {
        return ( Index < Coarse.size() ) && ( Coarse[ Index ] != 0 ); };
    // the draws of Random() a group makes come from an engine of its own, seeded from the run's engine and the group: the same in
    // every run of a seed, whichever thread takes the group (the engines of the threads are seeded at random)
    // (a test run without the assets: seeded from the frame, and by the name of the first vehicle of the group, see m_owndraws)
    auto const seed { m_owndraws ? frame_draw_seed( m_drawframe, 0 ) : static_cast<std::uint32_t>( Global.random_engine() ) };
    auto const steps = [ & ]( std::uint32_t const Group ) {
        auto const &members { m_groups[ Group ] };
        // seeded at the first draw, if the group makes one: the seeding took longer than the steps of most groups
        lazy_random_engine engine;
        engine.seed[ 0 ] = seed;
        engine.seed[ 1 ] = m_owndraws ? vehicle_draw_key( *m_items[ members.front() ] ) : members.front();
        auto *const threadengine { thread_lazy_random_engine() };
        set_thread_lazy_random_engine( &engine );
        // the hoses join only vehicles coupled with each other, which are in one group: the air they carry is exchanged
        // within the group after each step, as update_brake_pipes() does for all the vehicles in one thread
        std::vector<physics::Vehicle *> pipes;
        if( Iterationcount > 1 ) {
            // ABu: ponizsze wykonujemy tylko jesli wiecej niz jedna iteracja
            for( int iteration = 0; iteration < Iterationcount - 1; ++iteration ) {
                for( auto const index : members ) {
                    if( false == coarse( index ) ) { m_items[ index ]->UpdateForce( Deltatime ); }
                }
                for( auto const index : members ) {
                    if( false == coarse( index ) ) { m_items[ index ]->FastUpdate( Deltatime ); }
                }
                pipes.clear();
                for( auto const index : members ) {
                    auto *physics { m_items[ index ]->physics };
                    if( physics->brakePipe.CouplersPending() || physics->mainPipe.CouplersPending() ) {
                        pipes.push_back( physics );
                    }
                }
                physics::Vehicle::UpdatePipeCouplers( pipes, Deltatime );
            }
        }
        for( auto const index : members ) {
            // the vehicles going by one step take it with the time of all of them
            m_items[ index ]->UpdateForce( coarse( index ) ? totaltime : Deltatime );
        }
        set_thread_lazy_random_engine( threadengine ); };

    Workers().run(
        m_threadgroups.size(), Threads,
        [ & ]( std::size_t const Group ) {
            steps( m_threadgroups[ Group ] ); } );
    for( auto const group : m_maingroups ) {
        steps( group );
    }
    return true;
}

// the groups of the vehicles which act on nothing outside them, in m_groups (m_groupcount of them, the vehicles of each in the
// order of the table), from the vehicles each one is next to in vehicle_facts. returns false, having made none, when a vehicle
// is coupled with one it doesn't see next to it, which the groups don't account for
bool
vehicle_table::make_groups() {

    // the places of the vehicles in the table (m_tableindex) and what the groups are made of are in vehicle_facts, from update()
    auto const itemcount { m_items.size() };
    // the groups, by joining the vehicles with the ones they act on. the coupled ones are those next to them
    m_groupparent.resize( itemcount );
    std::iota( std::begin( m_groupparent ), std::end( m_groupparent ), 0u );
    auto const root = [ this ]( std::uint32_t Index ) {
        while( m_groupparent[ Index ] != Index ) {
            m_groupparent[ Index ] = m_groupparent[ m_groupparent[ Index ] ];
            Index = m_groupparent[ Index ];
        }
        return Index; };
    for( std::size_t index = 0; index < itemcount; ++index ) {
        for( auto const other : m_facts[ index ].neighbours ) {
            // coupled with one it doesn't see next to it, or (shouldn't happen) one not in the table
            if( other == vehicle_facts::unseen ) {
                return false;
            }
            if( other == vehicle_facts::nowhere ) { continue; }
            auto const left { root( static_cast<std::uint32_t>( index ) ) };
            auto const right { root( other ) };
            if( left != right ) {
                m_groupparent[ std::max( left, right ) ] = std::min( left, right );
            }
        }
    }
    auto constexpr nogroup { std::numeric_limits<std::uint32_t>::max() };
    m_groupof.assign( itemcount, nogroup );
    std::size_t groupcount { 0 };
    for( std::size_t index = 0; index < itemcount; ++index ) {
        auto &group { m_groupof[ root( static_cast<std::uint32_t>( index ) ) ] };
        if( group == nogroup ) {
            group = static_cast<std::uint32_t>( groupcount++ );
            if( m_groups.size() < groupcount ) { m_groups.emplace_back(); }
            m_groups[ group ].clear();
        }
        m_groups[ group ].push_back( static_cast<std::uint32_t>( index ) );
    }
    m_groupcount = groupcount;
    return true;
}

// the update of the vehicles (TDynamicObject::Update()) with physics.parallelupdate: its three stages, each for all the vehicles
// before the next one. what comes before the movement (the drivers among it) and what follows it (the move along the tracks, the
// events) go one vehicle after another in the order of the table, as in update(); the movement of the physics, which acts on the
// vehicle and the ones coupled with it or next to it only, goes by the groups of make_groups() on the threads of worker_pool, each
// group in one thread, its vehicles in their order. the drivers see the vehicles as the frame before left them, and the movement
// comes after all of them acted: so the results differ from those of one Update() after another, but not with the number of the
// threads. Coarse: as in update(). Timed: the time of each vehicle in all the stages is kept in m_updatetimes, for the debug panel
void
vehicle_table::update_staged( double const Deltatime, double const Totaltime, std::vector<std::uint8_t> const &Coarse, bool const Timed ) {

    auto const itemcount { m_items.size() };
    m_stages.resize( itemcount );
    m_updatetimes.assign( Timed ? itemcount : 0, 0.f );
    // a test run without the assets: each vehicle draws from an engine of its own in each stage, see m_owndraws
    lazy_random_engine engine;
    auto *const mainengine { thread_lazy_random_engine() };
    auto const owndraws = [ this, &engine ]( TDynamicObject const &Vehicle, std::uint32_t const Phase ) {
        if( false == m_owndraws ) { return; }
        engine.engine.reset();
        engine.seed[ 0 ] = frame_draw_seed( m_drawframe, Phase );
        engine.seed[ 1 ] = vehicle_draw_key( Vehicle );
        set_thread_lazy_random_engine( &engine ); };

    for( std::size_t index = 0; index < itemcount; ++index ) {
        owndraws( *m_items[ index ], 2 );
        timed( update_time( index ), [ this, index, Totaltime ]() {
            m_stages[ index ] = m_items[ index ]->UpdateBeforeMovement( Totaltime ); } );
    }
    set_thread_lazy_random_engine( mainengine );

    update_movement( Deltatime, Totaltime, Coarse );

    // the vehicles whose hoses exchange their air after the loop are taken right after their update, see update()
    m_brakepipes.clear();
    for( std::size_t index = 0; index < itemcount; ++index ) {
        auto *vehicle { m_items[ index ] };
        owndraws( *vehicle, 4 );
        // Ra 2015-01: tylko tu przelicza sieć trakcyjną
        timed( update_time( index ), [ this, vehicle, index, &Coarse, Deltatime, Totaltime ]() {
            vehicle->UpdateAfterMovement( step_time( Coarse, index, Deltatime, Totaltime ), Totaltime, m_stages[ index ] ); } );
        collect_brake_pipes( vehicle );
    }
    set_thread_lazy_random_engine( mainengine );
}

// the time of the update of the vehicle at Index in update_staged(), when it is timed
float *
vehicle_table::update_time( std::size_t const Index ) {

    return Index < m_updatetimes.size() ? &m_updatetimes[ Index ] : nullptr;
}

// the movement of the physics of update_staged(), of the vehicles whose stage before it left it to do. the drivers may have coupled
// vehicles in that stage, so the facts the groups are made of are taken again
void
vehicle_table::update_movement( double const Deltatime, double const Totaltime, std::vector<std::uint8_t> const &Coarse ) {

    take_all_facts();
    auto const itemcount { m_items.size() };
    auto const moving = [ this ]( std::uint32_t const Index ) {
        return m_stages[ Index ] == TDynamicObject::UpdateStage::moving; };
    // the draws of Random() of a group come from an engine of its own, as in update_steps_parallel(); drawn in every frame, so
    // that the draws of the run don't depend on the groups
    auto const seed { m_owndraws ? frame_draw_seed( m_drawframe, 3 ) : static_cast<std::uint32_t>( Global.random_engine() ) };
    auto &counts { Timer::subsystem.vehicles };
    counts.movementSerial = ( false == make_groups() );
    if( counts.movementSerial ) {
        // a vehicle coupled with one it doesn't see next to it: each vehicle a group of its own, with an engine of its own as in
        // update_steps_parallel(), the groups one after another in the order of the table in this thread
        m_groups.resize( std::max( m_groups.size(), itemcount ) );
        for( std::size_t index = 0; index < itemcount; ++index ) {
            m_groups[ index ].assign( 1, static_cast<std::uint32_t>( index ) );
        }
        m_groupcount = itemcount;
    }
    // the groups with a vehicle to move, the largest first, for the threads to end close to one another
    m_movinggroups.clear();
    std::size_t movingcount { 0 };
    for( std::size_t group = 0; group < m_groupcount; ++group ) {
        auto const count { static_cast<std::size_t>( std::ranges::count_if( m_groups[ group ], moving ) ) };
        if( count > 0 ) {
            m_movinggroups.push_back( static_cast<std::uint32_t>( group ) );
            movingcount += count;
        }
    }
    if( false == counts.movementSerial ) {
        std::ranges::sort(
            m_movinggroups,
            [ this ]( std::uint32_t const Left, std::uint32_t const Right ) {
                return m_groups[ Left ].size() > m_groups[ Right ].size(); } );
    }
    // the moves along the tracks made ahead need the vehicles next to each one in its group: not when they are groups of one vehicle
    // each. nor in a view (world_geometry::view_scope) of this thread, which the threads of worker_pool don't have
    auto const ahead { ( false == counts.movementSerial ) && ( world_geometry::current_view() == nullptr ) };
    m_trackmoves.assign( itemcount, TDynamicObject::TrackMove::still );
    auto const movement = [ this, &moving, &Coarse, Deltatime, Totaltime, seed, ahead ]( std::size_t const Group ) {
        auto const &members { m_groups[ m_movinggroups[ Group ] ] };
        lazy_random_engine engine;
        engine.seed[ 0 ] = seed;
        engine.seed[ 1 ] = m_owndraws ? vehicle_draw_key( *m_items[ members.front() ] ) : members.front();
        auto *const threadengine { thread_lazy_random_engine() };
        set_thread_lazy_random_engine( &engine );
        for( auto const index : members ) {
            if( moving( index ) ) {
                timed( update_time( index ), [ this, index, &Coarse, Deltatime, Totaltime ]() {
                    m_items[ index ]->UpdateMovement( step_time( Coarse, index, Deltatime, Totaltime ), Totaltime ); } );
            }
        }
        if( ahead ) {
            move_ahead( members );
        }
        set_thread_lazy_random_engine( threadengine ); };
    // a thread for each MOVING_PER_THREAD vehicles moving, up to all the cores and the groups: with fewer, waking the threads takes
    // longer than the work
    std::size_t constexpr MOVING_PER_THREAD { 32 };
    auto const threads {
        counts.movementSerial ?
            std::size_t { 1 } :
            std::min( { worker_pool::capacity(), m_movinggroups.size(), ( movingcount + MOVING_PER_THREAD / 2 ) / MOVING_PER_THREAD } ) };
    counts.movementThreads = static_cast<unsigned int>( std::max<std::size_t>( threads, 1 ) );
    counts.movementGroups = static_cast<unsigned int>( m_movinggroups.size() );
    if( threads > 1 ) {
        Workers().run( m_movinggroups.size(), threads, movement );
    }
    else {
        for( std::size_t group = 0; group < m_movinggroups.size(); ++group ) {
            movement( group );
        }
    }
    counts.movedAhead = static_cast<unsigned int>( std::ranges::count( m_trackmoves, TDynamicObject::TrackMove::alone ) );
}

// the moves along the tracks of the stage after the movement of update_staged() which touch the vehicle alone, made ahead of that
// stage for the Members of a group, right after their movement and on its thread (TDynamicObject::moveAhead()). the stage after
// the movement goes one vehicle after another in the order of the table; a vehicle whose part of it looks at the vehicles next to it
// would see those moved ahead where it would see them unmoved (track_moves::LeaveNextToWatchers()): a vehicle watching for forked
// running leaves the vehicles next to it to that stage, and a vehicle derailing leaves its whole group, the vehicles it pulls off
// the rails looking at theirs in turn. the vehicles next to each vehicle are in its group (make_groups()), so the group decides
// alone. the moves of the vehicles are then those of the stage after the movement making all of them, whatever the threads, but
// for one thing: an instant event of that stage (an updatevalues add, Lua with no delay) run by a vehicle which isn't moved ahead
// sees the vehicles after it in the table moved already
void
vehicle_table::move_ahead( std::vector<std::uint32_t> const &Members ) {

    for( auto const index : Members ) {
        m_trackmoves[ index ] = m_items[ index ]->trackMoveAhead( m_stages[ index ] );
    }
    track_moves::LeaveNextToWatchers( Members, m_trackmoves, [ this ]( std::uint32_t const Index ) {
        return m_facts[ Index ].neighbours; } );
    for( auto const index : Members ) {
        if( m_trackmoves[ index ] == TDynamicObject::TrackMove::alone ) {
            timed( update_time( index ), [ this, index ]() {
                m_items[ index ]->moveAhead(); } );
        }
    }
}

// legacy method, checks for presence and height of traction wire for specified vehicle
void
vehicle_table::update_traction( TDynamicObject *Vehicle ) {
	auto const vFront = Vehicle->VectorFront(); // wektor normalny dla płaszczyzny ruchu pantografu
	auto const vUp = Vehicle->VectorUp(); // wektor pionu pudła (pochylony od pionu na przechyłce)
	auto const vLeft = Vehicle->VectorLeft(); // wektor odległości w bok (odchylony od poziomu na przechyłce)
    auto const position = Vehicle->GetPosition(); // współrzędne środka pojazdu

    for( int pantographindex = 0; pantographindex < Vehicle->iAnimType[ ANIM_PANTS ]; ++pantographindex ) {
        // pętla po pantografach
        auto *pantograph { Vehicle->pants[ pantographindex ].fParamPants };
        if( true == Vehicle->physics->pantographs[ pantographindex ].is_active ) {
            // jeśli pantograf podniesiony
            auto const pant0 { position + vLeft * pantograph->vPos.z + vUp * pantograph->vPos.y + vFront * pantograph->vPos.x };
            if( pantograph->hvPowerWire != nullptr ) {
                // jeżeli znamy drut z poprzedniego przebiegu
                for( int attempts = 0; attempts < 30; ++attempts ) {
                    // sanity check. shouldn't happen in theory, but did happen in practice
                    if( pantograph->hvPowerWire == nullptr ) { break; }

                    // powtarzane aż do znalezienia odpowiedniego odcinka na liście dwukierunkowej
                    if( pantograph->hvPowerWire->iLast & 0x3 ) {
                        // dla ostatniego i przedostatniego przęsła wymuszamy szukanie innego
                        // nie to, że nie ma, ale trzeba sprawdzić inne
                        pantograph->hvPowerWire = nullptr;
                        break;
                    }
                    if( pantograph->hvPowerWire->hvParallel ) {
                        // jeśli przęsło tworzy bieżnię wspólną, to trzeba sprawdzić pozostałe
                        // nie to, że nie ma, ale trzeba sprawdzić inne
                        pantograph->hvPowerWire = nullptr;
                        break;
                    }
                    // obliczamy wyraz wolny równania płaszczyzny (to miejsce nie jest odpowienie)
                    // podstawiamy równanie parametryczne drutu do równania płaszczyzny pantografu
                    // TODO: investigate this routine with reardriver/negative speed, does it picks the right wire?
                    auto const fRaParam =
                        -( glm::dot( pantograph->hvPowerWire->pPoint1, vFront ) - glm::dot( pant0, vFront ) )
                         / glm::dot( pantograph->hvPowerWire->vParametric, vFront );

                    if( fRaParam < -0.001 ) {
                        // histereza rzędu 7cm na 70m typowego przęsła daje 1 promil
                        pantograph->hvPowerWire = pantograph->hvPowerWire->hvNext[ 0 ];
                        continue;
                    }
                    if( fRaParam > 1.001 ) {
                        pantograph->hvPowerWire = pantograph->hvPowerWire->hvNext[ 1 ];
                        continue;
                    }
                    // jeśli t jest w przedziale, wyznaczyć odległość wzdłuż wektorów vUp i vLeft
                    // punkt styku płaszczyzny z drutem (dla generatora łuku el.)
                    auto const vStyk { pantograph->hvPowerWire->pPoint1 + fRaParam * pantograph->hvPowerWire->vParametric };
                    auto const vGdzie { vStyk - pant0 }; // wektor
                    // odległość w pionie musi być w zasięgu ruchu "pionowego" pantografu
                    // musi się mieścić w przedziale ruchu pantografu
                    auto const fVertical { glm::dot( vGdzie, vUp ) };
                    // odległość w bok powinna być mniejsza niż pół szerokości pantografu
                    // to się musi mieścić w przedziale zależnym od szerokości pantografu
                    auto const fHorizontal { std::abs( glm::dot( vGdzie, vLeft ) ) - pantograph->fWidth };
                    // jeśli w pionie albo w bok jest za daleko, to dany drut jest nieużyteczny
                    if( fHorizontal <= 0.0 ) {
                        // koniec pętli, aktualny drut pasuje
                        pantograph->PantTraction = fVertical;
                        break;
                    }
                    else {
                        // the wire is outside contact area and as of now we don't have good detection of parallel sections
                        // as such there's no guaratee there isn't parallel section present.
                        // therefore we don't bother checking if the wire is still within range of guide horns
                        // but simply force area search for potential better option
                        pantograph->hvPowerWire = nullptr;
                        break;
                    }
                }
            }

            if( pantograph->hvPowerWire == nullptr ) {
                // look in the region for a suitable traction piece if we don't already have any
                simulation::Region->update_traction( Vehicle, pantographindex );
            }

            if( pantograph->hvPowerWire == nullptr
             && false == Global.bLiveTraction ) {
                // jeśli drut nie znaleziony ale można oszukiwać to dajemy coś tam dla picu
                Vehicle->pants[ pantographindex ].fParamPants->PantTraction = 1.4;
            }
        }
        else {
            // pantograph is down
            pantograph->hvPowerWire = nullptr;
        }
    }
}

// legacy method, sends list of vehicles over network
void
vehicle_table::DynamicList( bool const Onlycontrolled ) const {
    // odesłanie nazw pojazdów dostępnych na scenerii (nazwy, szczególnie wagonów, mogą się powtarzać!)
    for( auto const *vehicle : m_items ) {
        if( false == Onlycontrolled
         || vehicle->Mechanik != nullptr ) {
            // same nazwy pojazdów
            multiplayer::WyslijString( vehicle->asName, 6 );
        }
    }
    // informacja o końcu listy
    multiplayer::WyslijString( "none", 6 );
}

// maintenance; removes from tracks consists with vehicles marked as disabled
bool
vehicle_table::erase_disabled() {

    if( false == TDynamicObject::bDynamicRemove ) { return false; }

    // go through the list and retrieve vehicles scheduled for removal...
    type_sequence disabledvehicles;
    for( auto *vehicle : m_items ) {
        if( false == vehicle->bEnabled ) {
            disabledvehicles.emplace_back( vehicle );
        }
    }
    // ...now propagate removal flag through affected consists...
    for( auto *vehicle : disabledvehicles ) {
        TDynamicObject *coupledvehicle { vehicle };
        while( ( coupledvehicle = coupledvehicle->Next() ) != nullptr ) {
            coupledvehicle->bEnabled = false;
        }
        // (try to) run propagation in both directions, it's simpler than branching based on direction etc
        coupledvehicle = vehicle;
        while( ( coupledvehicle = coupledvehicle->Prev() ) != nullptr ) {
            coupledvehicle->bEnabled = false;
        }
    }
    // ...then actually remove all disabled vehicles...
    auto vehicleiter = std::begin( m_items );
    while( vehicleiter != std::end( m_items ) ) {

        auto *vehicle { *vehicleiter };

        if( true == vehicle->bEnabled ) {
            ++vehicleiter;
        }
        else {
            // the distance the vehicle ran goes in the odometer store now, it doesn't depend on the vehicle being
            // kept on the list until the next save (eu07/maszyna#72)
            if( vehicle->physics != nullptr ) {
                odometer::record( odometer::states(), vehicle->name(), vehicle->physics->HasDriverCab(), vehicle->physics->Odometer );
            }
            if( vehicle->MyTrack != nullptr
             && true == vehicle->MyTrack->RemoveDynamicObject(vehicle) ) {
                vehicle->MyTrack = nullptr;
            }
            if( simulation::Train != nullptr
             && simulation::Train->Dynamic() == vehicle ) {
                // clear potential train binding
                // TBD, TODO: kill vehicle sounds
				simulation::Train = nullptr;
            }
			simulation::Trains.purge(vehicle->name());
            // remove potential entries in the light array
            simulation::Lights.remove( vehicle );
            simulation::Blackbox.vehicle_removed( vehicle );
/*
            // finally get rid of the vehicle and its record themselves
            // BUG: deleting the vehicle leaves dangling pointers in event->Activator and potentially elsewhere
            // TBD, TODO: either mark 'dead' vehicles with additional flag, or delete the references as well
            SafeDelete( vehicle );
            vehicleiter = m_items.erase( vehicleiter );
*/
            ++vehicleiter; // NOTE: instead of the erase in the disabled section
        }
    }
    // ...and call it a day
    TDynamicObject::bDynamicRemove = false;

    return true;
}
