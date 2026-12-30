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
#include "scene/scene.h"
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
#include <span>
#include <iterator>
#include <limits>
#include <numbers>
#include <numeric>
#include <optional>
#include <ranges>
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
#include "Console/Console.h"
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
#include "vehicle/dynamic/internal.h"
#include "vehicle/dynamic/flankzones.h"
#include "vehicle/dynamic/roadzones.h"
#include "vehicle/flankcontact.h"
#include "world/Fouling.h"

std::size_t vehicle_dynamic::CheckThreads( std::size_t const vehicles ) {

    // in a view of the world (world_geometry::view_scope) the tracks are read as it sees them, and the view is of this thread only
    if( false == Global.physics_parallelchecks || world_geometry::current_view() != nullptr ) {
        return 1;
    }
    return std::min( worker_pool::capacity(), worker_pool::worth( vehicles, parallel_checks::vehiclesPerThread ) );
}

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

    std::vector train { Vehicle };
    for (auto const direction : VehicleEnds) {
        auto const *vehicle { Vehicle };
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
    for( auto const *vehicle : Train ) {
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

// physics.lod: how far a free end of a consist going kinematically keeps from any other vehicle [m]. nearer, the consist goes
// by its forces again, which see a collision coming
constexpr double kinematicClearance { 1000.0 };
// a consist goes kinematically from this much beyond the radius of physics.lod, at most the radius again, and stays so down to
// the radius [m]
constexpr double kinematicHysteresis { 1000.0 };
// the most the speed of a consist going kinematically changes by [m/s2]: about what a train brakes and starts with, and what it
// slows down by when the limit fell below its speed
constexpr double kinematicBraking { 1.2 };
constexpr double kinematicStarting { 0.8 };
constexpr double kinematicOverspeedBraking { 0.5 };
// a consist goes kinematically while it runs, from this speed on [km/h], and back by its forces once it stands: its driver brakes it
// to the stand and gets the vehicles ready to go on (pantographs, the main switch, the air), which the kinematic step doesn't do
constexpr double kinematicEntrySpeed { 10.0 };
// a consist which has stood by its forces this long [s] with its driver not wanting to go (a signal at stop, the departure not yet
// come) goes kinematically too, as long as its driver doesn't want to go: by then its brakes have settled, which the kinematic step
// keeps as they are. once its driver wants to go it goes by its forces again and starts the train
constexpr double kinematicStandingTime { 60.0 };
// a consist slower than this [km/h] stands
constexpr double kinematicStandingSpeed { 0.01 };
// a consist running kinematically goes by its forces again before it has to stop (a stop, a signal at stop): this far ahead of where
// it would brake to a stand at this deceleration [m/s2], and this much [m] farther. so its driver brakes it to the stand by its
// forces, its brakes and its drive are as they would be at the stand, and it starts by them
constexpr double kinematicStopBraking { 0.3 };
constexpr double kinematicStopMargin { 300.0 };
// a stop which comes up nearer than it would brake at this deceleration [m/s2], and this much [m] farther, such as a signal falling to
// stop in front of it, the consist brakes for kinematically: its air brakes would take seconds to apply, and it would run past
constexpr double kinematicLateBraking { 0.6 };
constexpr double kinematicLateMargin { 50.0 };
// the time the brakes of a consist going kinematically take to release, as a time constant [s]: once its driver stops braking they
// keep slowing it down for a while, as the air brakes do
constexpr double kinematicBrakeRelease { 10.0 };
// the share of the power of the vehicles (PWR of the .fiz) which speeds a consist going kinematically up: of a locomotive, the rest
// is lost in the drive; the motors of a multiple unit give more than their rated power for a while, which their physics has too
constexpr double kinematicPowerShare { 0.9 };
constexpr double kinematicPowerShareMultipleUnit { 1.2 };

// what speeds a train going kinematically up or slows it down, for its mass
struct KinematicForces {
    double power { 0.0 }; // of its vehicles by their data [W/kg = m2/s3], 0 if none of them gives a power
    double resistance { 0.0 }; // to its motion, as its vehicles' physics has it at their speed [m/s2]
    double gravity { 0.0 }; // along its way, by the grade under each vehicle [m/s2], positive downhill
    double braking { 0.0 }; // the most its brakes slow it down with, fully applied at its speed (physics::Vehicle::BrakeForceR()) [m/s2]
};

KinematicForces
kinematicTrainForces( std::span<TDynamicObject *const> const Train ) {

    auto power { 0.0 };
    auto mass { 0.0 };
    auto resistance { 0.0 };
    auto gravity { 0.0 };
    auto braking { 0.0 };
    for( auto const *vehicle : Train ) {
        auto const &physics { *vehicle->physics };
        power += std::max( 0.0, physics.Power ) * ( physics.is_multiple_unit() ? kinematicPowerShareMultipleUnit : kinematicPowerShare );
        mass += physics.TotalMass();
        resistance += physics.FrictionForce();
        // the force of the grade along the axis of the vehicle, as its physics has it (TTrackShape::dHtrack), turned to its way
        auto const way { physics.V() == 0.0 ? 0.0 : std::copysign( 1.0, physics.V() ) };
        // against the vertical at the vehicle: -front.y on the plane, as always; on a curved body the y of the world isn't up
        gravity += physics.WeighedMass() * ::g * world_geometry::track_gradient( world_geometry::current_body(), vehicle->VectorFront(), vehicle->GetPosition() ) * way;
        braking += physics.BrakeForceR( 1.0, physics.Vel );
    }
    if( mass <= 0.0 ) {
        return {};
    }
    return { power * 1000.0 / mass, resistance / mass, gravity / mass, braking / mass };
}
// a consist going kinematically is stepped once in this many steps of the table, and its vehicles left alone in the others: the
// ticks of the consists are spread over the steps
constexpr int kinematicPeriod { 10 };
// what updateKinematicConsists() marks a vehicle with in the Coarse of vehicle_table::update()
constexpr std::uint8_t kinematicTick { 2 };
constexpr std::uint8_t kinematicIdle { 3 };

bool
kinematic( std::vector<std::uint8_t> const &Coarse, std::size_t const Index ) {

    return ( Index < Coarse.size() ) && ( Coarse[ Index ] >= kinematicTick );
}

// whether the vehicle goes kinematically without its tick in this update: nothing to do for it, and the loops of the update go
// past it without reading it
bool
leftAlone( std::vector<std::uint8_t> const &Coarse, std::size_t const Index ) {

    return ( Index < Coarse.size() ) && ( Coarse[ Index ] == kinematicIdle );
}

// one step of the physics of the vehicle: of its forces, or else of its movement
void
make_step( TDynamicObject &Vehicle, bool const Forces, double const Deltatime ) {

    if( Forces ) {
        Vehicle.UpdateForce( Deltatime );
    }
    else {
        Vehicle.FastUpdate( Deltatime );
    }
}

// whether the vehicle can be in a consist going kinematically: a rail vehicle on the track, nobody in it, out of the physical
// coupler model
bool
kinematicVehicle( TDynamicObject const *Vehicle ) {

    auto const &physics { *Vehicle->physics };
    return Vehicle->bEnabled
        && Vehicle->MyTrack != nullptr
        && false == Vehicle->MechInside
        && ( physics.CategoryFlag & 1 ) != 0
        && false == physics.OffTrack.active()
        && false == physics.DamageFlag.HasAll( VehicleDamage::derailed )
        && false == physics.CouplerPhysics();
}

// whether the couplings of the vehicles of the train join none but the vehicles next to them in it: the vehicles a tick of the train
// sets the motion of (physics::Vehicle::SetConsistMotionKinematic(), along all the couplings) are then those of the train
bool
kinematicSeparate( std::vector<TDynamicObject *> const &Train ) {

    return std::ranges::all_of( Train, []( TDynamicObject const *Vehicle ) {
        return std::ranges::all_of( VehicleEnds, [ Vehicle ]( VehicleEnd const End ) {
            auto const &coupler { Vehicle->physics->Couplers[ End ] };
            if( coupler.Connected == nullptr || coupler.CouplingFlag == Coupling::none ) {
                return true;
            }
            auto const *next { Vehicle->physics->Neighbours[ End ].vehicle };
            return coupler.CouplingFlag.HasAny( Coupling::coupler ) && ( next != nullptr ) && ( next->physics == coupler.Connected ); } ); } );
}

// whether no other vehicle is within the Clearance [m] of the free ends of the train. a train standing (Standing) minds only those
// which move. the neighbours the vehicles keep (update_neighbours()) reach only some tens of metres, so the track is looked along
// from each free end as far as the clearance
bool
kinematicClear( std::span<TDynamicObject *const> const Train, bool const Standing, double const Clearance ) {

    return std::ranges::all_of( Train, [ Standing, Clearance ]( TDynamicObject const *Vehicle ) {
        return std::ranges::all_of( VehicleEnds, [ Vehicle, Standing, Clearance ]( VehicleEnd const End ) {
            if( Vehicle->physics->Couplers[ End ].CouplingFlag.HasAny( Coupling::coupler ) ) {
                return true;
            }
            auto const [ other, otherend, distance, found ] { Vehicle->find_vehicle( NumberOf( End ), Clearance, true ) };
            return ( false == found )
                || ( other == nullptr )
                || ( distance > Clearance )
                || ( Standing && other->physics->Vel < kinematicStandingSpeed ); } ); } );
}

// the driver of the vehicle, if it's the AI leading a consist on a plain train run or shunting: not coupling or uncoupling, changing
// the direction, banking or starting or stopping the engine, which touch other vehicles or need the circuits. a shunting consist
// coming up to other vehicles goes by its forces as any other (kinematicClear())
TController const *
kinematicDriver( TDynamicObject const *Vehicle ) {

    auto const *controller { Vehicle->Mechanik };
    if( controller == nullptr
     || false == controller->AIControllFlag()
     || false == controller->primary() ) {
        return nullptr;
    }
    using enum DriverOrder;
    auto const order { controller->order_current() };
    if( auto const others { prepareEngine | releaseEngine | changeDirection | connect | disconnect | bank };
        false == order.HasAny( obeyTrain | shunt | looseShunt ) || order.HasAny( others ) ) {
        return nullptr;
    }
    return controller;
}

// whether the consist of the driver stands with its driver not wanting to go
bool
kinematicWaiting( TController const &Driver, physics::Vehicle const &Occupied ) {

    return ( Occupied.Vel < kinematicStandingSpeed ) && ( Driver.DesiredVelocity() <= 0.0 );
}

// the distance the consist brakes to a stand in at the deceleration [m/s2], and the margin [m]
double
kinematicBrakingDistance( physics::Vehicle const &Occupied, double const Deceleration, double const Margin ) {

    auto const speed { Occupied.Vel / 3.6 };
    return speed * speed / ( 2.0 * Deceleration ) + Margin;
}

// whether the driver of the consist has to stop it soon: a speed of 0 ahead, nearer than the distance it would brake to a stand in.
// Active: the consist goes kinematically, and a stop too near to brake for by its forces doesn't count
bool
kinematicStopping( TController const &Driver, physics::Vehicle const &Occupied, bool const Active ) {

    if( Driver.NextVelocity() != 0.0 ) {
        return false;
    }
    auto const distance { Driver.ProximityDistance() };
    if( distance >= kinematicBrakingDistance( Occupied, kinematicStopBraking, kinematicStopMargin ) ) {
        return false;
    }
    return ( false == Active ) || ( distance > kinematicBrakingDistance( Occupied, kinematicLateBraking, kinematicLateMargin ) );
}

// whether the consist going kinematically brakes for a stop which came up too near to brake for by its forces (kinematicStopping()),
// or braked for one at its last tick and still runs with a stop ahead as near as it would go by its forces again for: it goes on
// kinematically till it stands, whoever comes near but a vehicle right at its ends. handed back to its forces on the way, its
// brakes, released in the kinematic step, would take seconds to apply, and it would run past the stop. a stop farther (a signal
// ahead clearing, with another at stop beyond it) ends it
bool
kinematicStoppingLate( TController const &Driver, physics::Vehicle const &Occupied, bool const Stopping ) {

    if( ( Occupied.Vel <= 0.0 ) || ( Driver.NextVelocity() != 0.0 ) ) {
        return false;
    }
    return KinematicLateStop( Stopping, Driver.ProximityDistance(), kinematicBrakingDistance( Occupied, kinematicLateBraking, kinematicLateMargin ),
        kinematicBrakingDistance( Occupied, kinematicStopBraking, kinematicStopMargin ) );
}

// whether the consist which stood kinematically after a late stop (kinematicStoppingLate()) still stands with its driver's valve
// braking: its brake cylinders, released by the kinematic step, don't say so, and handed back to its forces it would wait for them
// to apply and then to release, or roll on a grade before they apply. it goes on kinematically till its driver releases the valve
// to start, when the released cylinders are what the valve says
bool
kinematicHolding( physics::Vehicle const &Occupied ) {

    auto const &valve { Occupied.brakes.driverValve };
    return ( Occupied.Vel < kinematicStandingSpeed ) && ( valve != nullptr ) && ( Occupied.brakes.HandlePositionSmooth() > valve->GetPos( bh_RP ) + 0.2 );
}

// whether the brakes of the train are settled: the pressure in no brake cylinder changing
bool
kinematicBrakesSettled( std::vector<TDynamicObject *> const &Train ) {

    return std::ranges::all_of( Train, []( TDynamicObject const *Vehicle ) {
        return std::abs( Vehicle->physics->brakes.cylinderPressureRate ) <= 0.05; } );
}

// how long the consist has had no voltage at its raised pantographs [s]: any vehicle with it supplies the others.
// 0 for a consist with none raised, see TDynamicObject::KinematicDeadTime()
double
kinematicDeadTime( std::span<TDynamicObject *const> const Train ) {

    std::optional<double> shortest;
    for( auto const *vehicle : Train ) {
        if( auto const deadtime { vehicle->KinematicDeadTime() }; deadtime.has_value() ) {
            shortest = std::min( *deadtime, shortest.value_or( *deadtime ) );
        }
    }
    return shortest.value_or( 0.0 );
}

// whether the consist of the driver can go kinematically by its speed: running with power (KinematicPowered()) and its brakes
// released (KinematicBrakesReleased()), or waiting long enough. Standing: how long it has waited by its forces [s], negative if it
// doesn't. Deadtime: how long it has had no voltage [s] (kinematicDeadTime()). Steady: waiting kinematically,
// its driver hasn't touched the brakes since (the kinematic step keeps them as they are); about to, its brakes are settled
bool
kinematicSpeed( TController const &Driver, physics::Vehicle const &Occupied, bool const Active, bool const Waiting, double const Standing, bool const Steady, double const Deadtime ) {

    if( Active && Waiting ) {
        return Steady && kinematicWaiting( Driver, Occupied );
    }
    if( Occupied.Vel > ( Active ? 0.0 : kinematicEntrySpeed ) ) {
        if( false == KinematicPowered( Driver.EngineActive(), Deadtime ) ) {
            return false;
        }
        if( ( false == Active ) && ( false == KinematicBrakesReleased( Driver.BrakesReleaseLevel(), Steady ) ) ) {
            return false;
        }
        return false == kinematicStopping( Driver, Occupied, Active );
    }
    return ( false == Active ) && Steady && ( Standing >= kinematicStandingTime );
}

// the speed of a consist going kinematically after a step of Deltatime, and its acceleration, along the axis of the vehicle its
// driver sits in: the speed the driver wants, reached with the acceleration it wants, within what a train does
std::pair<double, double>
kinematicMotion( TController const &Driver, physics::Vehicle const &Occupied, KinematicForces const &Forces, double &Braking, double const Deltatime ) {

    auto const velocity { Occupied.V() };
    auto direction { Occupied.DirAbsolute };
    if( velocity != 0.0 ) {
        direction = ( velocity > 0.0 ? 1 : -1 );
    }
    auto const speed { std::abs( velocity ) };
    auto const limit { std::max( 0.0, Driver.DesiredVelocity() ) / 3.6 };
    // no faster than the power of the consist speeds its mass up at this speed against the resistance and the grade, which can slow
    // it down even at full power
    auto const powered { ( Forces.power > 0.0 && speed > 0.0 ) ? Forces.power / speed : kinematicStarting };
    auto const starting { std::min( kinematicStarting, powered - Forces.resistance + Forces.gravity ) };
    auto const desired { Driver.DesiredAcceleration() };
    auto acceleration { 0.0 };
    if( desired < 0.0 ) {
        // the brakes apply at once, as far as those of the consist can slow it down against the grade, and no more than a train
        // brakes with. on a grade they can't hold it on, they don't speed it up
        Braking = std::min( 0.0, std::max( { desired, -kinematicBraking, Forces.gravity - Forces.resistance - Forces.braking } ) );
        acceleration = std::min( Braking, starting );
    }
    else {
        // and release in a while
        Braking *= std::exp( -Deltatime / kinematicBrakeRelease );
        acceleration = std::min( desired, starting ) + Braking;
    }
    if( speed > limit ) {
        acceleration = std::min( acceleration, -kinematicOverspeedBraking );
    }
    // a train standing doesn't start kinematically, it goes by its forces again
    if( speed == 0.0 ) {
        acceleration = std::min( acceleration, 0.0 );
    }
    auto next { std::max( 0.0, speed + acceleration * Deltatime ) };
    if( acceleration > 0.0 ) {
        // no faster than the limit
        next = std::min( next, std::max( speed, limit ) );
    }
    else if( speed > limit ) {
        // slowing down to the limit, not below it
        next = std::max( next, limit );
    }
    return { next * direction, ( next - speed ) / Deltatime * direction };
}

// since when the consist stands by its forces with its driver not wanting to go: not at all (-1) while Going; else from the time it
// has been standing since already (Since), or from Now when it has not
double kinematicStandingSince( bool const Going, double const Since, double const Now ) {

    if( Going ) {
        return -1.0;
    }
    return Since < 0.0 ? Now : Since;
}

// whether the brakes are as they were: the driver hasn't touched them since the consist went kinematically standing (Held; the
// kinematic step keeps them as they are), else settled
bool kinematicSteady( bool const Held, physics::Vehicle const &Occupied, double const Handle, double const Independent, std::vector<TDynamicObject *> const &Train ) {

    if( Held ) {
        return ( Occupied.brakes.HandlePositionSmooth() == Handle ) && ( Occupied.brakes.IndependentPosition() == Independent );
    }
    return kinematicBrakesSettled( Train );
}

// the consist has no other driver, no vehicle unfit for it and nothing it would run up to; and it was not coupled or uncoupled
// since the last tick (Changed), which would have it go by its forces again
bool kinematicTrainFree( TDynamicObject const &Head, std::span<TDynamicObject *const> const Train, bool const Standing, bool const Late, bool const Changed ) {

    auto const others = [ &Head ]( TDynamicObject const *Vehicle ) {
        return ( Vehicle != &Head ) && ( kinematicDriver( Vehicle ) != nullptr ); };
    return std::ranges::all_of( Train, kinematicVehicle )
        && false == std::ranges::any_of( Train, others )
        && kinematicClear( Train, Standing, Late ? kinematicLateMargin : kinematicClearance )
        && false == Changed;
}

} // namespace

namespace {

// the seed of the engines a test run without the assets draws from in a frame (vehicle_table::m_owndraws), see own_draw_seed()
std::uint32_t frame_draw_seed( std::uint64_t const Frame, std::uint32_t const Phase ) {

    return own_draw_seed( Frame, Phase );
}

// the part of the seed of a vehicle's engine which is its own: of its name, the same whatever else the scenery has
std::uint32_t vehicle_draw_key( TDynamicObject const &Vehicle ) {

    return Vehicle.draw_key();
}

// the time of the step of the vehicle at Index in vehicle_table::update(): the ones going by one step take it with the time of all
// the steps (Coarse)
double step_time( std::vector<std::uint8_t> const &Coarse, std::size_t const Index, double const Deltatime, double const Totaltime ) {

    return ( ( Index < Coarse.size() ) && ( Coarse[ Index ] != 0 ) ) ? Totaltime : Deltatime;
}

// what keeps the steps of vehicle_table::update() in one thread, for the debug panel; empty when nothing does
std::string single_thread_reason( bool const Network, std::size_t const Threads ) {

    if( false == Global.performance_multithreading ) { return "performance.multithreading off"; }
    if( Network ) { return "network session"; }
    if( Threads <= 1 ) { return "too little work"; }
    return {};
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

// physics.lod: the AI consists on a train run farther than the radius from the player's train and the camera, with nobody in
// them and nothing near their ends, go kinematically: the speed their driver wants instead of the forces, the brakes and the
// circuits of their vehicles. their driver goes on as ever, and so do the commands, the doors and the stops. not in a network
// session: which consists go so depends on the camera of each machine
void
vehicle_table::updateKinematicConsists( double const Deltatime, std::vector<std::uint8_t> &Coarse ) {

    auto const network { ( false == Global.network_servers.empty() ) || Global.network_client.has_value() };
    auto const enabled { Global.physics_lod > 0.0 && false == network && Deltatime > 0.0 };
    if( ( false == enabled ) && ( m_kinematiccount == 0 ) ) {
        return;
    }
    ++m_kinematicstep;
    std::vector<glm::dvec3> observers { Global.pCamera.Pos };
    if( simulation::Train != nullptr ) {
        observers.emplace_back( simulation::Train->Dynamic()->GetPosition() );
    }
    findKinematicDrivers();
    auto &decisions { m_kinematicdecisions };
    decisions.clear();
    for( auto const place : m_kinematicdrivers ) {
        queueKinematicTick( *m_items[ place ], enabled, Deltatime );
    }
    // the ticks decide at once, as none of them changes anything: a tick sees the others as they were before the step, whatever
    // the number of the threads. a thread for each CONSISTS_PER_THREAD ticks, up to all the cores
    std::size_t constexpr CONSISTS_PER_THREAD { 8 };
    auto const decide = [ this, &decisions, enabled, &observers, Deltatime ]( std::size_t const Index ) {
        auto &decision { decisions[ Index ] };
        decision = decideKinematicConsist( *decision.head, *decision.controller, enabled && false == decision.ending, observers, Deltatime ); };
    if( auto const threads { std::min( worker_pool::capacity(), decisions.size() / CONSISTS_PER_THREAD ) }; threads > 1 ) {
        Workers().run( decisions.size(), threads, decide );
    }
    else {
        for( std::size_t index = 0; index < decisions.size(); ++index ) {
            decide( index );
        }
    }
    // then they are applied at once too, when none of them touches the vehicles of another, as each changes only the vehicles of
    // its train; else one after another in the order of the drivers
    auto const apply = [ this, &decisions ]( std::size_t const Index ) {
        updateKinematicConsist( decisions[ Index ] ); };
    if( auto const threads { std::min( worker_pool::capacity(), decisions.size() / CONSISTS_PER_THREAD ) }; ( threads > 1 ) && kinematicTicksSeparate() ) {
        Workers().run( decisions.size(), threads, apply );
    }
    else {
        for( std::size_t index = 0; index < decisions.size(); ++index ) {
            apply( index );
        }
    }
    markKinematicVehicles( Coarse );
}

// the drivers move between the vehicles seldom: one which came to another one is seen in a period at most, and its consist goes by
// its forces till then
void
vehicle_table::findKinematicDrivers() {

    if( m_kinematicdriversdue <= 0 ) {
        m_kinematicdrivers.clear();
        for( std::size_t index = 0; index < m_items.size(); ++index ) {
            if( m_items[ index ]->Mechanik != nullptr ) {
                m_kinematicdrivers.emplace_back( static_cast<std::uint32_t>( index ) );
            }
        }
        m_kinematicdriversdue = kinematicPeriod;
    }
    --m_kinematicdriversdue;
}

// the tick of the consist of the vehicle with a driver, when it's due in this step
void
vehicle_table::queueKinematicTick( TDynamicObject &Vehicle, bool const Enabled, double const Deltatime ) {

    auto const *controller { kinematicDriver( &Vehicle ) };
    // a driver which no longer leads its consist kinematically (an order which touches other vehicles, the player taking over) has
    // its last tick at once: the consist goes the time it had yet to go, and by its forces from then on
    auto const ending { ( controller == nullptr ) && Vehicle.kinematic.active && ( Vehicle.Mechanik != nullptr ) };
    if( ( controller == nullptr ) && ( false == ending ) ) {
        return;
    }
    auto &state { Vehicle.kinematic };
    if( state.phase < 0 ) {
        state.phase = m_kinematicphases;
        m_kinematicphases = ( m_kinematicphases + 1 ) % kinematicPeriod;
    }
    if( state.active ) {
        state.pending += Deltatime;
    }
    // turned off, the consists going kinematically stop to at once
    auto const due { ( Enabled && false == ending ) ? ( m_kinematicstep % kinematicPeriod ) == static_cast<std::uint64_t>( state.phase ) : state.active };
    if( due ) {
        auto &decision { m_kinematicdecisions.emplace_back() };
        decision.head = &Vehicle;
        decision.controller = ( ending ? Vehicle.Mechanik : controller );
        decision.ending = ending;
    }
}

// the vehicles of the consists without a tick in this step are left alone, but those which left their consist
void
vehicle_table::markKinematicVehicles( std::vector<std::uint8_t> &Coarse ) {

    auto count { 0u };
    for( std::size_t index = 0; index < m_items.size(); ++index ) {
        if( m_kinematicticked[ index ] == m_kinematicstep ) {
            Coarse[ index ] = kinematicTick;
            count += m_kinematicactive[ index ];
            continue;
        }
        if( m_kinematicactive[ index ] == 0 ) {
            continue;
        }
        if( m_kinematicstep - m_kinematicticked[ index ] > kinematicPeriod ) {
            m_kinematicactive[ index ] = 0;
            m_items[ index ]->EndKinematic();
            continue;
        }
        Coarse[ index ] = kinematicIdle;
        ++count;
    }
    m_kinematiccount = count;
    Timer::subsystem.vehicles.kinematic = count;
}

// what the tick of the consist of the driver's vehicle decides: it goes kinematically on, starts or stops to. a consist which stops
// to goes kinematically for the last time, the time it had yet to go. changes nothing, so the ticks decide on many threads at once
vehicle_table::KinematicDecision
vehicle_table::decideKinematicConsist( TDynamicObject &Head, TController const &Driver, bool const Enabled, std::vector<glm::dvec3> const &Observers, double const Deltatime ) const {

    KinematicDecision decision;
    decision.head = &Head;
    decision.controller = &Driver;
    auto const &state { Head.kinematic };
    decision.train = coupled_train( &Head );
    auto const &train { decision.train };
    decision.places.reserve( train.size() );
    for( auto const *vehicle : train ) {
        decision.places.emplace_back( vehicle->m_tableindex );
    }
    decision.separate = kinematicSeparate( train );
    auto const radius { Global.physics_lod + ( state.active ? 0.0 : std::min( kinematicHysteresis, Global.physics_lod ) ) };
    auto const inreach = [ &Head, radius ]( glm::dvec3 const &Observer ) {
        return glm::length2( Head.GetPosition() - Observer ) <= radius * radius; };
    // the speed is set in the frame of the vehicle the driver sits in
    auto const occupied { std::ranges::find( train, Driver.Occupied(), []( TDynamicObject const *Vehicle ) -> physics::Vehicle const * { return Vehicle->physics; } ) };
    auto *physics { occupied != train.end() ? ( *occupied )->physics : Head.physics };
    decision.occupied = physics;
    auto const now { Timer::GetTime() };
    decision.standingsince = kinematicStandingSince( state.active || ( false == kinematicWaiting( Driver, *physics ) ), state.standingsince, now );
    auto const steady { kinematicSteady( state.active && state.waiting, *physics, state.handle, state.independent, train ) };
    decision.stopping = Enabled && state.active && kinematicStoppingLate( Driver, *physics, state.stopping );
    decision.stood = Enabled && state.active && ( state.stood || state.stopping ) && kinematicHolding( *physics );
    // braking late, or standing after it: only a vehicle right at the ends of the consist hands it back to its forces
    auto const late { decision.stopping || decision.stood };
    // the consist standing (for what it would run up to), and coupled or uncoupled since the last tick
    auto const standing { state.active ? ( state.waiting || decision.stood ) : ( physics->Vel < kinematicStandingSpeed ) };
    auto const changed { state.active && ( train.size() != state.vehicles ) };
    auto const eligible {
        Enabled
        && ( late
          || ( kinematicSpeed( Driver, *physics, state.active, state.waiting, decision.standingsince >= 0.0 ? now - decision.standingsince : -1.0, steady, kinematicDeadTime( train ) )
            && false == std::ranges::any_of( Observers, inreach ) ) )
        && kinematicTrainFree( Head, train, standing, late, changed ) };
    decision.eligible = eligible;
    if( ( false == eligible ) && ( false == state.active ) ) {
        return decision;
    }
    decision.time = ( state.active ? state.pending : Deltatime );
    decision.braking = ( state.active ? state.braking : 0.0 );
    if( decision.time > 0.0 ) {
        auto const [ speed, acceleration ] { kinematicMotion( Driver, *physics, kinematicTrainForces( train ), decision.braking, decision.time ) };
        decision.speed = speed;
        decision.acceleration = acceleration;
    }
    return decision;
}

// the tick decided: the consist goes kinematically on, starts or stops to
void
vehicle_table::updateKinematicConsist( KinematicDecision const &Decision ) {

    auto &state { Decision.head->kinematic };
    state.standingsince = Decision.standingsince;
    if( ( false == Decision.eligible ) && ( false == state.active ) ) {
        return;
    }
    auto *physics { Decision.occupied };
    if( false == state.active ) {
        state.waiting = ( physics->Vel < kinematicStandingSpeed );
        state.handle = physics->brakes.HandlePositionSmooth();
        state.independent = physics->brakes.IndependentPosition();
    }
    // standing after a late stop with its driver's valve braking, handed back to its forces by a vehicle coming to its ends, the
    // player taking over or the switch turned off: with its brakes applied as the valve asks, not released by the kinematic steps
    auto const holding { state.active && state.stood && ( false == Decision.eligible ) && kinematicHolding( *physics ) };
    state.braking = Decision.braking;
    state.stopping = Decision.eligible && Decision.stopping;
    state.stood = Decision.eligible && Decision.stood;
    state.pending = 0.0;
    state.vehicles = Decision.train.size();
    if( Decision.time > 0.0 ) {
        physics->SetConsistMotionKinematic( Decision.speed, Decision.acceleration );
    }
    if( holding ) {
        physics->SettleConsistBrakes();
    }
    for( auto *vehicle : Decision.train ) {
        if( vehicle->kinematic.active && ( false == Decision.eligible ) ) {
            vehicle->EndKinematic();
        }
        vehicle->kinematic.active = Decision.eligible;
        vehicle->kinematic.ticked = m_kinematicstep;
        vehicle->kinematic.time = Decision.time;
        m_kinematicticked[ vehicle->m_tableindex ] = m_kinematicstep;
        m_kinematicactive[ vehicle->m_tableindex ] = ( Decision.eligible ? 1 : 0 );
    }
}

// physics.lod: the vehicles of the ticks placed by their axles, on the threads of worker_pool: a vehicle is placed by nothing but
// itself. a thread for each VEHICLES_PER_THREAD of them, up to all the cores. those running onto a switch forked are looked at
// after, one after another in their order
void
vehicle_table::placeKinematicVehicles() {

    std::size_t constexpr vehiclesPerThread { 128 };
    m_forked.assign( m_placed.size(), 0 );
    auto const place = [ this ]( std::size_t const Index ) {
        auto const at { m_placed[ Index ] };
        m_forked[ Index ] = ( m_items[ at ]->PlaceKinematic() ? 1 : 0 );
        m_positions[ at ] = m_items[ at ]->GetPosition(); };
    if( auto const threads { std::min( worker_pool::capacity(), m_placed.size() / vehiclesPerThread ) }; threads > 1 ) {
        Workers().run( m_placed.size(), threads, place );
    }
    else {
        for( std::size_t index = 0; index < m_placed.size(); ++index ) {
            place( index );
        }
    }
    for( std::size_t index = 0; index < m_placed.size(); ++index ) {
        if( m_forked[ index ] != 0 ) {
            m_items[ m_placed[ index ] ]->UpdateKinematicForks();
        }
    }
}

bool
vehicle_table::kinematicTicksSeparate() {

    for( auto const &decision : m_kinematicdecisions ) {
        if( false == decision.separate ) {
            return false;
        }
        for( auto const place : decision.places ) {
            if( m_kinematicapplied[ place ] == m_kinematicstep ) {
                return false;
            }
            m_kinematicapplied[ place ] = m_kinematicstep;
        }
    }
    return true;
}

void
vehicle_table::indexNewVehicles() {

    if( m_indexed == m_items.size() ) {
        return;
    }
    for( auto index { m_indexed }; index < m_items.size(); ++index ) {
        m_items[ index ]->m_tableindex = static_cast<std::uint32_t>( index );
    }
    m_indexed = m_items.size();
    m_kinematicticked.resize( m_indexed, 0 );
    m_kinematicactive.resize( m_indexed, 0 );
    m_kinematicapplied.resize( m_indexed, 0 );
    m_positions.reserve( m_indexed );
    for( auto index { m_positions.size() }; index < m_indexed; ++index ) {
        m_positions.emplace_back( m_items[ index ]->GetPosition() );
    }
    m_kinematicdriversdue = 0;
}

// the constants of the physics of each vehicle and the vehicles next to it, on the threads of worker_pool: a vehicle
// changes only its own, and the others are looked at where they are, which nothing changes here (the wires of
// update_traction() don't count). so the results are those of doing the vehicles one after another. then the facts of
// each vehicle the loops of update() go by (vehicle_facts), once the places of all of them are known. a thread for each
// VEHICLES_PER_THREAD vehicles, up to all the cores: with fewer, waking the threads takes longer than the work
void
vehicle_table::update_neighbours_and_facts( std::vector<std::uint8_t> const &Coarse ) {

    m_facts.resize( m_items.size() );
    for_each_part( m_items.size(), [ this, &Coarse ]( std::size_t const First, std::size_t const Last ) {
        for( auto index { First }; index < Last; ++index ) {
            if( leftAlone( Coarse, index ) ) { continue; }
            auto *vehicle { m_items[ index ] };
            vehicle->m_tableindex = static_cast<std::uint32_t>( index );
            if( false == vehicle->bEnabled ) { continue; }
            if( false == kinematic( Coarse, index ) ) {
                vehicle->physics->ComputeConstans();
            }
            vehicle->update_neighbours();
        } } );
    take_all_facts( Coarse );
}

// the facts of all the vehicles (take_facts()), on the threads of worker_pool as update_neighbours_and_facts() does its part: each
// vehicle writes only its own facts and reads only the places of the others
void
vehicle_table::take_all_facts( std::vector<std::uint8_t> const &Coarse ) {

    for_each_part( m_items.size(), [ this, &Coarse ]( std::size_t const First, std::size_t const Last ) {
        for( auto index { First }; index < Last; ++index ) {
            if( leftAlone( Coarse, index ) ) { continue; }
            take_facts( index );
        } } );
}

namespace {

// the vehicle exchanges its load or may begin to in the next step: it can load the model of it then, which only the main thread does
bool
exchangesLoad( TDynamicObject const &Vehicle ) {

    return Vehicle.physics->may_change_load() || ( Vehicle.LoadExchangeTime() > 0.f );
}

} // namespace

// the facts of the vehicle at Index in the table (vehicle_facts), once the places of all of them (m_tableindex) are set
void
vehicle_table::take_facts( std::size_t const Index ) {

    auto const itemcount { m_items.size() };
    auto const *vehicle { m_items[ Index ] };
    auto const *physics { vehicle->physics };
    auto &fact { m_facts[ Index ] };
    fact.active = physics->PhysicActivation() || vehicle->MechInside;
    fact.loading = exchangesLoad( *vehicle );
    fact.stopnotice = Global.physics_parallelchecks && vehicle->bEnabled && vehicle->HasTrackEndNotice();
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

// the buffer stops ahead of the free ends. a hit of the frame before is told to the scenery first, on the main thread, vehicle after
// vehicle: the events of the scenery can run at once and change the tracks the vehicles after it look along. with none to tell, as
// in almost every frame, the vehicles look for their stops at once, each on its own (physics.parallelchecks)
void
vehicle_table::updateTrackEnds( std::vector<std::uint8_t> const &Coarse ) {

    auto const looks { [ this, &Coarse ]( std::size_t const index ) {
        return ( false == leftAlone( Coarse, index ) ) && m_items[ index ]->bEnabled; } };
    auto const untold { [ this, &Coarse ]( std::size_t const index ) {
        return ( false == leftAlone( Coarse, index ) ) && m_facts[ index ].stopnotice; } };
    if( auto const threads { vehicle_dynamic::CheckThreads( m_items.size() ) };
        threads > 1 && std::ranges::none_of( std::views::iota( std::size_t { 0 }, m_items.size() ), untold ) ) {
        parallel_checks::Each( m_items.size(), threads, Workers(), [ this, &looks ]( std::size_t const index ) {
            if( looks( index ) ) {
                m_items[ index ]->FindTrackEnds();
            } } );
        return;
    }
    for( std::size_t index = 0; index < m_items.size(); ++index ) {
        if( looks( index ) ) {
            m_items[ index ]->update_track_ends();
        }
    }
    // an event run at once can have sent a command of the load to any vehicle, after the facts were taken
    for( std::size_t index = 0; index < m_items.size(); ++index ) {
        if( looks( index ) ) {
            m_facts[ index ].loading = exchangesLoad( *m_items[ index ] );
        }
    }
}

// a rail vehicle standing still with the physics on: what keeps it on
static void count_awake( Timer::subsystem_stopwatches::vehicle_counts::awake_reasons &Awake, physics::Vehicle const &Physics ) {
    // the test of physics::Vehicle::ComputeTotalForce(), part by part
    auto const moving = []( neighbour_data const &Neighbour ) {
        return ( Neighbour.vehicle != nullptr )
            && ( ( Neighbour.vehicle->physics->Vel > 0.0001 ) || Neighbour.vehicle->physics->accelerating() ); };
    ++Awake.vehicles;
    if( Physics.CabActive != 0 ) { ++Awake.cab; }
    if( Physics.Vel > 0.0001 ) { ++Awake.speed; }
    if( Physics.accelerating() ) { ++Awake.acceleration; }
    if( Physics.LastSwitchingTime < 5 ) { ++Awake.switching; }
    if( Physics.is_multiple_unit() ) { ++Awake.multipleunit; }
    if( moving( Physics.Neighbours[ VehicleEnd::front ] ) || moving( Physics.Neighbours[ VehicleEnd::rear ] ) ) { ++Awake.neighbour; }
}

// an update of the table and its marks of the vehicles, by their places in the table
struct vehicle_table::update_frame {
    double deltatime;
    double totaltime; // of all the steps
    int iterations;
    std::vector<std::uint8_t> &kinds; // rail or road, near the camera or farther
    std::vector<std::uint8_t> &coarse; // not zero for the ones not going by each step
    bool counted; // the counts and the times by kind are kept, for the debug panel

    void
        lap( std::size_t const Index, std::array<Timer::frame_stopwatch, 4> &Times, std::chrono::steady_clock::time_point &Mark ) const;
};

// a vehicle in the counts for the debug panel
static void count_vehicle( TDynamicObject const &Vehicle, std::uint8_t const Kind ) {

    auto &counts { Timer::subsystem.vehicles };
    auto const road { ( Vehicle.physics->CategoryFlag & 2 ) != 0 };
    ++counts.kind[ Kind ];
    auto const *physics { Vehicle.physics };
    ++counts.enabled;
    if( road ) { ++counts.road; }
    if( ( Vehicle.Mechanik != nullptr ) && Vehicle.Mechanik->AIControllFlag() ) { ++counts.ai; }
    if( physics->PhysicActivation() || Vehicle.MechInside ) { ++counts.active; }
    if( physics->Vel < 0.01 ) {
        ++counts.standing[ Kind ];
        if( ( false == road ) && physics->PhysicActivation() ) { count_awake( counts.awake, *physics ); }
    }
}

// the kind of each vehicle and the ones going by one step, with the counts for the debug panel. a road vehicle goes so only with Roadlod
void
vehicle_table::mark_vehicles( update_frame const &Frame, bool const Roadlod ) {

    auto &counts { Timer::subsystem.vehicles };
    auto const camera { Global.pCamera.Pos };
    for( std::size_t index = 0; index < m_items.size(); ++index ) {
        if( m_kinematicactive[ index ] != 0 ) {
            // physics.lod: a rail vehicle going kinematically in the last update, with nobody in it, isn't read: counted by the
            // kind it had, not among the standing ones
            if( Frame.counted ) {
                ++counts.kind[ Frame.kinds[ index ] ];
                ++counts.enabled;
                ++counts.active;
            }
            continue;
        }
        auto const *vehicle { m_items[ index ] };
        auto const road { ( vehicle->physics->CategoryFlag & 2 ) != 0 };
        auto const distant { glm::length2( vehicle->GetPosition() - camera ) > Timer::subsystem_stopwatches::VEHICLE_NEAR * Timer::subsystem_stopwatches::VEHICLE_NEAR };
        Frame.kinds[ index ] = static_cast<std::uint8_t>( ( road ? 2 : 0 ) + ( distant ? 1 : 0 ) );
        Frame.coarse[ index ] = static_cast<std::uint8_t>( Roadlod && road && distant && ( false == vehicle->MechInside ) && ( Frame.iterations > 1 ) );
        if( Frame.counted && vehicle->bEnabled ) {
            count_vehicle( *vehicle, Frame.kinds[ index ] );
        }
    }
}

// the drivers of the consists going kinematically, in the counts for the debug panel
void
vehicle_table::count_kinematic_drivers() const {

    for( auto const place : m_kinematicdrivers ) {
        // the drivers of the consists not read above
        auto const *controller { m_items[ place ]->Mechanik };
        if( ( m_kinematicactive[ place ] != 0 ) && ( controller != nullptr ) && controller->AIControllFlag() ) { ++Timer::subsystem.vehicles.ai; }
    }
}

// the time of a vehicle in a loop, from the end of the one before it, goes to its kind
void
vehicle_table::update_frame::lap( std::size_t const Index, std::array<Timer::frame_stopwatch, 4> &Times, std::chrono::steady_clock::time_point &Mark ) const {

    if( false == counted ) { return; }
    auto const now { std::chrono::steady_clock::now() };
    if( Index < kinds.size() ) {
        Times[ kinds[ Index ] ].add( std::chrono::duration<float, std::milli>( now - Mark ).count() );
    }
    Mark = now;
}

// the wires over the vehicles drawing their power from them
void
vehicle_table::update_tractions( std::vector<std::uint8_t> const &Coarse ) {

    for( std::size_t index = 0; index < m_items.size(); ++index ) {
        if( leftAlone( Coarse, index ) ) { continue; }
        auto *vehicle { m_items[ index ] };
        if( false == vehicle->bEnabled ) { continue; }
        // Ra: zmienić warunek na sprawdzanie pantografów w jednej zmiennej: czy pantografy i czy podniesione
        if( kinematic( Coarse, index ) ) {
            // physics.lod: only the neighbours, which the tick of the consist looks at (update_neighbours_and_facts()), and whether
            // the wires have a voltage
            vehicle->WatchKinematicSupply();
            continue;
        }
        if( vehicle->physics->EnginePowerSource.SourceType == TPowerSource::CurrentCollector ) {
            update_traction( vehicle );
        }
    }
}

// the steps of the physics the vehicles make in the update, Steps of them for a vehicle not going by one step
std::size_t
vehicle_table::count_steps( std::vector<std::uint8_t> const &Coarse, int const Steps ) const {

    std::size_t work { 0 };
    for( std::size_t index = 0; index < m_items.size(); ++index ) {
        if( kinematic( Coarse, index ) ) {
            // physics.lod: no steps
            continue;
        }
        if( m_facts[ index ].active ) {
            work += ( Coarse[ index ] != 0 ? 1 : static_cast<std::size_t>( Steps ) );
        }
    }
    return work;
}

// the steps of the physics one vehicle after another, in the thread of the update
void
vehicle_table::update_steps_in_order( update_frame const &Frame ) {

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
    auto mark { Frame.counted ? std::chrono::steady_clock::now() : std::chrono::steady_clock::time_point {} };
    auto const makestep = [ & ]( bool const Forces ) {
        std::size_t index { 0 };
        for( auto *vehicle : m_items ) {
            if( leftAlone( Frame.coarse, index ) ) { ++index; continue; }
            if( ( index >= Frame.coarse.size() ) || ( Frame.coarse[ index ] == 0 ) ) {
                draws( index );
                make_step( *vehicle, Forces, Frame.deltatime );
            }
            Frame.lap( index++, Timer::subsystem.vehicles_forces_kind, mark );
        } };
    // ABu: ponizsze wykonujemy tylko jesli wiecej niz jedna iteracja
    for( int iteration = 0; iteration < Frame.iterations - 1; ++iteration ) {
        makestep( true );
        makestep( false );
        update_brake_pipes( Frame.deltatime, Frame.coarse );
    }
    {
        std::size_t index { 0 };
        for( auto *vehicle : m_items ) {
            if( leftAlone( Frame.coarse, index ) ) { ++index; continue; }
            // the vehicles going by one step take it with the time of all of them
            auto const coarsestep { ( index < Frame.coarse.size() ) && ( Frame.coarse[ index ] != 0 ) };
            if( false == kinematic( Frame.coarse, index ) ) {
                draws( index );
                vehicle->UpdateForce( coarsestep ? Frame.totaltime : Frame.deltatime );
            }
            Frame.lap( index++, Timer::subsystem.vehicles_forces_kind, mark );
        }
    }
    set_thread_lazy_random_engine( mainengine );
}

// the update of the vehicles one after another
void
vehicle_table::update_in_order( update_frame const &Frame ) {

    std::size_t index { 0 };
    // a test run without the assets: each vehicle draws from an engine of its own, see m_owndraws
    lazy_random_engine engine;
    auto *const mainengine { thread_lazy_random_engine() };
    auto mark { Frame.counted ? std::chrono::steady_clock::now() : std::chrono::steady_clock::time_point {} };
    // the vehicles whose hoses exchange their air after the loop are taken right after their update, while their memory
    // is at hand: only the step of a vehicle itself leaves its hoses to exchange, and nothing else in the loop clears them
    m_brakepipes.clear();
    m_placed.clear();
    for( auto *vehicle : m_items ) {
        if( leftAlone( Frame.coarse, index ) ) { ++index; continue; }
        auto const coarsestep { ( index < Frame.coarse.size() ) && ( Frame.coarse[ index ] != 0 ) };
        if( m_owndraws ) {
            engine.engine.reset();
            engine.seed[ 0 ] = frame_draw_seed( m_drawframe, 2 );
            engine.seed[ 1 ] = vehicle_draw_key( *vehicle );
            set_thread_lazy_random_engine( &engine );
        }
        if( kinematic( Frame.coarse, index ) ) {
            if( Frame.coarse[ index ] == kinematicTick ) {
                vehicle->UpdateKinematic( vehicle->kinematic.time );
                m_placed.emplace_back( static_cast<std::uint32_t>( index ) );
            }
        }
        else {
            // Ra 2015-01: tylko tu przelicza sieć trakcyjną
            vehicle->Update( coarsestep ? Frame.totaltime : Frame.deltatime, Frame.totaltime );
        }
        collect_brake_pipes( vehicle );
        m_positions[ index ] = vehicle->GetPosition();
        Frame.lap( index++, Timer::subsystem.vehicles_update_kind, mark );
    }
    set_thread_lazy_random_engine( mainengine );
}

// legacy method, calculates changes in simulation state over specified time
void
vehicle_table::update( double Deltatime, int Iterationcount ) {
    // Ra: w zasadzie to trzeba by utworzyć oddzielną listę taboru do liczenia fizyki
    //    na którą by się zapisywały wszystkie pojazdy będące w ruchu
    //    pojazdy stojące nie potrzebują aktualizacji, chyba że np. ktoś im zmieni nastawę hamulca
    //    oddzielną listę można by zrobić na pojazdy z napędem, najlepiej posortowaną wg typu napędu
    // what the update goes through, for the debug panel. the counts are of the last call in the frame
    // a test run without the assets, and world.regions, draw from engines of the vehicles' own, see m_owndraws
    auto const totaltime { Deltatime * Iterationcount }; // całkowity czas
    m_owndraws = Global.own_draws();
    ++m_drawframe;
    auto &counts { Timer::subsystem.vehicles };
    counts.all = static_cast<unsigned int>( m_items.size() );
    counts.active = 0;
    counts.ai = 0;
    counts.road = 0;
    counts.enabled = 0;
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
    // the counts and the times by kind are for the debug panel only, which the test mode doesn't show: there the loop is
    // gone through only for the coarse steps, and the vehicles aren't timed. nor are they while the panel isn't shown
    auto const counted { false == Global.test.enabled && Timer::subsystem.vehicleswatched > 0 };
    indexNewVehicles();
    update_frame const frame { Deltatime, totaltime, Iterationcount, kinds, coarse, counted };
    if( counted || roadlod ) {
        mark_vehicles( frame, roadlod );
    }
    if( counted ) {
        count_kinematic_drivers();
    }

    Timer::subsystem.vehicles_prepare.start();
    updateKinematicConsists( totaltime, coarse );
    update_tractions( coarse );
    update_neighbours_and_facts( coarse );
    updateTrackEnds( coarse );
    update_coupler_physics();
    Timer::subsystem.vehicles_prepare.stop();
    Timer::subsystem.vehicles_forces.start();
    // the steps of the physics on many threads (Global.performance_multithreading), as many as the work is worth: a thread for each
    // STEPS_PER_THREAD steps of vehicles with the physics on, up to all the cores. not in a network session (network.server,
    // .client), which keeps the draws of Random() in step across the machines: the threads have engines of their own. the messages
    // to external programs (Global.iMultiplayer) don't mind. the groups of update_steps_parallel() draw from engines of their own,
    // the steps one after another from the run's engine, which the events draw from as well: so the work alone decides between the
    // two (worker_pool::worth()), and a scenery worth the threads makes its groups on one thread when the machine gives no more
    // (performance.multithreading off, one core), as worker_pool::run() takes no more threads than there are
    auto constexpr STEPS_PER_THREAD { 128 };
    auto const work { count_steps( coarse, std::max( Iterationcount, 1 ) ) };
    auto const network { ( false == Global.network_servers.empty() ) || Global.network_client.has_value() };
    auto const threads { (
        network ?
            1 :
            worker_pool::worth( work, STEPS_PER_THREAD ) ) };
    counts.capacity = static_cast<unsigned int>( worker_pool::capacity() );
    counts.singlethread = single_thread_reason( network, threads );
    counts.threads = 1;
    // with the engines of their own the groups are made with one thread too: the draws are the same whether it is one or more
    if( auto const parallel { ( ( threads > 1 ) || m_owndraws ) && update_steps_parallel( Deltatime, Iterationcount, coarse, threads ) }; parallel ) {
        counts.threads = static_cast<unsigned int>( std::min( threads, worker_pool::capacity() ) );
    }
    else {
        if( threads > 1 ) {
            counts.singlethread = "a vehicle coupled with one it doesn't see";
        }
        update_steps_in_order( frame );
    }
    Timer::subsystem.vehicles_forces.stop();

    update_off_track_contacts( totaltime );
    update_flank_contacts( totaltime );
    updateRoadContacts( totaltime );

    Timer::subsystem.vehicles_update.start();
    if( Global.physics_parallelupdate && ( false == network ) ) {
        update_staged( Deltatime, totaltime, coarse, counted );
        for( std::size_t index = 0; index < m_updatetimes.size(); ++index ) {
            Timer::subsystem.vehicles_update_kind[ kinds[ index ] ].add( m_updatetimes[ index ] );
        }
    }
    else {
        update_in_order( frame );
    }
    placeKinematicVehicles();
    exchange_brake_pipes( Deltatime );
    Timer::subsystem.vehicles_update.stop();

    report_derailments( coarse );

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
    if( false == physics.OffTrack.active() && vehicle_dynamic::RoadWreckMeets( Vehicle ) ) {
        // a road vehicle on its lane, which meets the one off the track by the rules of the road collisions
        return vehicle_dynamic::RoadPrintOf( Vehicle );
    }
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
        // its ends as crushed as those of one off the track: the room a crushed end left is no contact of the bodies
        pose.crushed_front = physics.Couplers[ VehicleEnd::front ].crush;
        pose.crushed_rear = physics.Couplers[ VehicleEnd::rear ].crush;
    }
    auto const &shape { physics.OffTrack.shape() };
    // off the track, the length of its shape: of a road vehicle with no buffers longer than its definition
    double length { physics.Dim.L };
    double width { physics.Dim.W > 0.5 ? physics.Dim.W : 3.0 };
    double height { physics.Dim.H > 2.0 ? physics.Dim.H : 4.0 };
    if( physics.OffTrack.active() ) {
        length = shape.length;
        width = shape.width;
        height = shape.height;
    }
    return derail_motion::footprint_of( pose, length, width, height );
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
vehicle_table::report_derailments( std::vector<std::uint8_t> const &Coarse ) {

    auto const looks { [ this, &Coarse ]( std::size_t const index ) {
        return ( false == leftAlone( Coarse, index ) ) && m_items[ index ]->bEnabled; } };
    // true: told
    auto const tell { [ this, &looks ]( std::size_t const index ) {
        if( false == looks( index ) ) { return false; }
        auto *vehicle { m_items[ index ] };
        auto const *notice { vehicle->new_derailment() };
        if( notice == nullptr ) { return false; }
        simulation::State.report_derailment( *vehicle, *notice );
        return true; } };
    auto const threads { vehicle_dynamic::CheckThreads( m_items.size() ) };
    if( threads <= 1 ) {
        for( std::size_t index = 0; index < m_items.size(); ++index ) {
            tell( index );
        }
        return;
    }
    // new_derailment() does nothing for most of the vehicles. the events the scenery has for a derailment can run at once, so after
    // one is told the vehicles after it are looked at anew
    parallel_checks::InOrder( m_flagged, m_items.size(), threads, Workers(), [ this, &looks ]( std::size_t const first, std::size_t const last, auto &flagged ) {
        for( auto index { first }; index < last; ++index ) {
            if( looks( index ) && m_items[ index ]->DerailmentUntold() ) {
                flagged.push_back( static_cast<std::uint32_t>( index ) );
            }
        } } );
    parallel_checks::VisitFlagged( m_flagged, m_items.size(), tell );
}

// a vehicle off the track kicked by a contact and moved out of the other body, each only when there is something of it
void
vehicle_table::pushOffTrack( TDynamicObject &vehicle, std::pair<glm::dvec3, double> const &change, bool const struck, glm::dvec3 const &shift, bool const shifted ) {
    auto &motion { vehicle.physics->OffTrack };
    if( struck ) {
        motion.kick( change.first, change.second );
        vehicle.physics->SetV( motion.speed() );
    }
    if( shifted ) {
        motion.nudge( shift );
        vehicle.place_off_track();
    }
}

// a vehicle on the rails (Other) hit by one off the track: along the rails into its speed, across them on its wheels. the bodies are as
// they were before the hit
void
vehicle_table::pushOnRails( TDynamicObject const &Vehicle, derail_motion::contact_body const &Body, TDynamicObject &Other, derail_motion::contact_body const &Otherbody, glm::dvec3 const &Impulse, derail_motion::contact const &Hit, double const Deltatime ) {

    // one on the rails: along them into its speed, across them on its wheels, as a coupling pulls them off
    auto &otherPhysics { *Other.physics };
    otherPhysics.SetV( otherPhysics.V() + glm::dot( Impulse, Otherbody.guide ) / std::max( otherPhysics.TotalMass(), 1.0 ) );
    if( otherPhysics.DamageFlag.HasAll(VehicleDamage::derailed) ) {
        return;
    }
    glm::dvec3 const otherleft { Otherbody.guide.z, 0.0, -Otherbody.guide.x };
    auto const across { glm::dot( Impulse, otherleft ) / Deltatime };
    auto const mass { otherPhysics.TotalMass() - otherPhysics.Mred() };
    auto const ratio { derail_motion::pull_ratio( std::abs( across ), 0.5 * std::numbers::pi, mass, otherPhysics.NAxles() ) };
    // held over the window of the climbing as the bodies slide along each other, or a hit three times as hard
    // at once: the wheels jump the rail
    auto const sliding { glm::length( derail_motion::velocity_at( Body, Hit.point ) - Otherbody.velocity ) * Deltatime };
    if( Other.m_struck.update( ratio >= derailment::climbing_limit, sliding ) || ratio >= 3.0 * derailment::climbing_limit ) {
        otherPhysics.pull_off(
            across >= 0.0 ? 1 : -1,
            mass > 0.0 ? std::abs( across ) / mass : 0.0,
            std::format( "Y/Q {:.2f} from {} running into it, {:.0f} kN across", ratio, Vehicle.physics->Name, std::abs( across ) / 1000.0 ) );
        Other.m_struck.reset();
    }
}

// every second the most the bodies overlapped by, once more when all of them are at rest
void
vehicle_table::log_overlaps( double const Deltatime, double const deepest, std::string_view const deepestpair, bool const resting ) {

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
}

// a vehicle off the track, of the footprint print, and one close to it. deepest: the most the bodies overlap by, and which ones
void
vehicle_table::offTrackContact( TDynamicObject &vehicle, derail_motion::footprint const &print, TDynamicObject &other, double const Deltatime, std::pair<double, std::string> &deepest ) {

    auto const otheroff { other.physics->OffTrack.active() };
    auto const otherprint { footprint_of( other ) };
    auto const hit { derail_motion::collide( print, otherprint ) };
    if( false == hit.has_value() ) {
        return;
    }
    if( hit->depth > deepest.first ) {
        deepest.first = hit->depth;
        deepest.second = std::format( "{} and {}, {}", vehicle.physics->Name, other.physics->Name, overlap_kind( vehicle, other ) );
    }
    if( false == otheroff && vehicle_dynamic::RoadWreckMeets( other ) ) {
        // a road vehicle on its lane: by the rules of the road collisions
        roadWreckContact( vehicle, print, other, otherprint, *hit );
        return;
    }
    auto const body { contact_body_of( vehicle ) };
    auto const otherbody { contact_body_of( other ) };
    auto const impulse { derail_motion::contact_impulse( *hit, body, otherbody ) };
    // the one off the track: kicked, and moved out of the other one (half of the way when both are off it)
    auto const share { otheroff ? 0.5 : 1.0 };
    auto const correction { derail_motion::contact_correction * std::max( 0.0, hit->depth - derail_motion::contact_slop ) };
    auto const struck { glm::length( impulse ) > 0.0 };
    auto const shifted { correction > 0.0 };
    pushOffTrack( vehicle, derail_motion::impulse_change( body, -impulse, hit->point ), struck, -hit->normal * ( share * correction ), shifted );
    if( otheroff ) {
        pushOffTrack( other, derail_motion::impulse_change( otherbody, impulse, hit->point ), struck, hit->normal * ( share * correction ), shifted );
        return;
    }
    pushOnRails( vehicle, body, other, otherbody, impulse, *hit, Deltatime );
}

void
vehicle_table::update_off_track_contacts( double const Deltatime ) {

    if( Global.derailment != global_settings::derailment_model::physical || Deltatime <= 0.0 ) {
        return;
    }
    // by their places in the table: the order the pairs are taken in is the same in every run
    std::vector<std::size_t> offtrack;
    parallel_checks::InOrder( offtrack, m_items.size(), vehicle_dynamic::CheckThreads( m_items.size() ), Workers(), [ this ]( std::size_t const first, std::size_t const last, auto &places ) {
        for( auto index { first }; index < last; ++index ) {
            if( m_items[ index ]->bEnabled && m_items[ index ]->physics->OffTrack.active() ) {
                places.push_back( index );
            }
        } } );
    if( offtrack.empty() ) {
        return;
    }
    auto const started { off_track_clock::now() };
    std::pair<double, std::string> deepest { 0.0, std::string {} };
    auto resting { true };
    for( auto const place : offtrack ) {
        auto *vehicle { m_items[ place ] };
        resting = resting && vehicle->physics->OffTrack.at_rest();
        auto const print { footprint_of( *vehicle ) };
        auto const reach { std::hypot( print.half_length, print.half_width ) };
        for( std::size_t otherplace = 0; otherplace < m_items.size(); ++otherplace ) {
            auto *other { m_items[ otherplace ] };
            // each pair of two off the track once
            if( otherplace == place || false == other->bEnabled || ( otherplace < place && other->physics->OffTrack.active() ) ) {
                continue;
            }
            // the bounding circles first
            auto const apart { world_geometry::plan_vector( other->GetPosition() - vehicle->GetPosition() ) };
            if( auto const otherreach { 0.5 * other->physics->Dim.L + std::max( other->physics->Dim.W, other->physics->Dim.H ) };
                glm::length( glm::dvec3 { apart.x, 0.0, apart.z } ) > reach + otherreach + 1.0 ) {
                continue;
            }
            offTrackContact( *vehicle, print, *other, Deltatime, deepest );
        }
    }
    log_overlaps( Deltatime, deepest.first, deepest.second, resting );
    if( false == resting ) {
        m_overlaplogged = false;
    }
    auto const took { vehicle_dynamic::seconds_since( started ) };
    if( took > off_track_slow ) {
        WriteLog( std::format( "derailment: warning: the contacts of {} vehicles off the track took {:.0f} ms", offtrack.size(), took * 1000.0 ) );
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
vehicle_table::tracks_changed() const {

    if( m_flankzones != nullptr ) {
        m_flankzones->invalidate();
    }
    if( roadZones != nullptr ) {
        roadZones->Invalidate();
    }
}

namespace {

// each pair once, in the order of the table; placeOf: the place of a vehicle in the table
template <typename PlaceOf>
void order_pairs( std::vector<std::pair<TDynamicObject *, TDynamicObject *>> &pairs, PlaceOf const placeOf ) {

    for( auto &[ first, second ] : pairs ) {
        if( placeOf( second ) < placeOf( first ) ) {
            std::swap( first, second );
        }
    }
    std::ranges::sort( pairs, {}, [ &placeOf ]( auto const &pair ) { return std::pair { placeOf( pair.first ), placeOf( pair.second ) }; } );
    auto const repeated { std::ranges::unique( pairs ) };
    pairs.erase( repeated.begin(), repeated.end() );
}

// whether the contact ended, and tells of it in the log
bool contact_over( flank_zones::contact const &contact, bool const acting ) {

    if( contact.seen ) { return false; }
    if( false == acting ) {
        WriteLog( std::format( "flank collision monitor: {} apart again, overlapped by up to {:.2f} m", contact.names, contact.depth ) );
        return true;
    }
    WriteLog( std::format(
        "flank collision: {} apart again, overlapped by up to {:.2f} m, {:.0f} kN at most, Y/Q up to {:.2f} / {:.2f}",
        contact.names, contact.depth, contact.force / 1000.0, std::min( contact.ratio1, 99.0 ), std::min( contact.ratio2, 99.0 ) ) );
    return true;
}

} // namespace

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
    parallel_checks::InOrder( m_flankpairs, m_items.size(), vehicle_dynamic::CheckThreads( m_items.size() ), Workers(), [ this ]( std::size_t const first, std::size_t const last, auto &pairs ) {
        for( auto index { first }; index < last; ++index ) {
            if( auto *vehicle { m_items[ index ] }; on_rails( *vehicle ) && std::abs( vehicle->physics->V() ) > 0.01 ) {
                gather_flank_pairs( vehicle, pairs );
            }
        } } );
    auto &contacts { m_flankzones->contacts() };
    if( m_flankpairs.empty() && contacts.empty() ) {
        return;
    }
    // each pair once, in the order of the table: the same in every run
    order_pairs( m_flankpairs, []( TDynamicObject const *Vehicle ) { return Vehicle->m_tableindex; } );
    for( auto &[ vehicles, contact ] : contacts ) {
        contact.seen = false;
    }
    for( auto const &[ first, second ] : m_flankpairs ) {
        flank_contact( *first, *second, Deltatime, acting );
    }
    // the contacts which ended: told in the log
    std::erase_if( contacts, [ acting ]( auto const &Entry ) { return contact_over( Entry.second, acting ); } );
}

flank_zones &
vehicle_table::flank_state() {

    if( m_flankzones == nullptr ) {
        m_flankzones = std::make_shared<flank_zones>();
    }
    return *m_flankzones;
}

namespace {

// the vehicle with those on the tracks
void pair_on( TDynamicObject *Vehicle, std::vector<TTrack const *> const &Tracks, std::vector<std::pair<TDynamicObject *, TDynamicObject *>> &Pairs ) {

    for( auto const *track : Tracks ) {
        for( auto *other : track->Dynamics ) {
            if( other != Vehicle ) {
                Pairs.emplace_back( Vehicle, other );
            }
        }
    }
}

// the vehicle with those on the switch on another way of it; onOtherWay: tells it of a vehicle
template <typename OnOtherWay>
void pair_on_other_way( TDynamicObject *vehicle, TTrack const &track, OnOtherWay const onOtherWay, std::vector<std::pair<TDynamicObject *, TDynamicObject *>> &pairs ) {

    for( auto *other : track.Dynamics ) {
        if( other != vehicle && onOtherWay( *other ) ) {
            pairs.emplace_back( vehicle, other );
        }
    }
}

} // namespace

void
vehicle_table::gather_flank_pairs( TDynamicObject *Vehicle, std::vector<std::pair<TDynamicObject *, TDynamicObject *>> &Pairs ) const {

    for( auto const *axle : { &Vehicle->Axle0, &Vehicle->Axle1 } ) {
        auto const *zones { m_flankzones->zones_of( axle->GetTrack() ) };
        if( zones == nullptr ) { continue; }
        for( auto const &zone : *zones ) {
            // the way of the switch the vehicle is on: of its track, on the switch of its axle
            auto const way { zone.path >= 0 ? zone.path : axle->GetPath() };
            if( way < 0 ) { continue; }
            // the vehicles on the switch on the other way, and on the tracks of the other way
            auto const onotherway = [ track = zone.track, way ]( TDynamicObject const &Other ) { return Other.path_on( track ) != way; };
            pair_on_other_way( Vehicle, *zone.track, onotherway, Pairs );
            pair_on( Vehicle, m_flankzones->tracks_of( zone.track, 1 - way ), Pairs );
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
    auto &contacts { m_flankzones->contacts() };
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
vehicle_table::update_brake_pipes( double const Deltatime, std::vector<std::uint8_t> const &Coarse ) {

    // the vehicles going kinematically step no air: none of them has any to exchange
    m_brakepipes.clear();
    for( std::size_t index = 0; index < m_items.size(); ++index ) {
        if( leftAlone( Coarse, index ) ) { continue; }
        collect_brake_pipes( m_items[ index ] );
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

// the groups done in the main thread, and the others for the threads
void
vehicle_table::share_groups() {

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
    std::ranges::sort(
        m_threadgroups,
        [ this ]( std::uint32_t const Left, std::uint32_t const Right ) {
            return m_groups[ Left ].size() > m_groups[ Right ].size(); } );
    auto &counts { Timer::subsystem.vehicles };
    counts.groups = static_cast<unsigned int>( groupcount );
    counts.largestgroup = static_cast<unsigned int>( largest );
    counts.maingroups = static_cast<unsigned int>( m_maingroups.size() );
}

// all the steps of a group, in the order update() makes them. Seed: of the draws of Random() in the groups
void
vehicle_table::update_group( std::vector<std::uint32_t> const &Members, double const Deltatime, int const Iterationcount, std::vector<std::uint8_t> const &Coarse, std::uint32_t const Seed ) {

    auto const totaltime { Deltatime * Iterationcount };
    auto const coarse = [ & ]( std::uint32_t const Index ) {
        return ( Index < Coarse.size() ) && ( Coarse[ Index ] != 0 ); };
    // seeded at the first draw, if the group makes one: the seeding took longer than the steps of most groups
    lazy_random_engine engine;
    engine.seed[ 0 ] = Seed;
    engine.seed[ 1 ] = m_owndraws ? vehicle_draw_key( *m_items[ Members.front() ] ) : Members.front();
    auto *const threadengine { thread_lazy_random_engine() };
    set_thread_lazy_random_engine( &engine );
    // the hoses join only vehicles coupled with each other, which are in one group: the air they carry is exchanged
    // within the group after each step, as update_brake_pipes() does for all the vehicles in one thread
    std::vector<physics::Vehicle *> pipes;
    // ABu: ponizsze wykonujemy tylko jesli wiecej niz jedna iteracja
    for( int iteration = 0; iteration < Iterationcount - 1; ++iteration ) {
        for( auto const index : Members ) {
            if( false == coarse( index ) ) { m_items[ index ]->UpdateForce( Deltatime ); }
        }
        for( auto const index : Members ) {
            if( false == coarse( index ) ) { m_items[ index ]->FastUpdate( Deltatime ); }
        }
        pipes.clear();
        for( auto const index : Members ) {
            auto *physics { m_items[ index ]->physics };
            if( physics->brakePipe.CouplersPending() || physics->mainPipe.CouplersPending() ) {
                pipes.push_back( physics );
            }
        }
        physics::Vehicle::UpdatePipeCouplers( pipes, Deltatime );
    }
    for( auto const index : Members ) {
        // the vehicles going by one step take it with the time of all of them
        if( false == kinematic( Coarse, index ) ) {
            m_items[ index ]->UpdateForce( coarse( index ) ? totaltime : Deltatime );
        }
    }
    set_thread_lazy_random_engine( threadengine );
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

    if( false == make_groups( Coarse ) ) {
        return false;
    }
    share_groups();

    // the draws of Random() a group makes come from an engine of its own, seeded from the run's engine and the group: the same in
    // every run of a seed, whichever thread takes the group (the engines of the threads are seeded at random)
    // (a test run without the assets: seeded from the frame, and by the name of the first vehicle of the group, see m_owndraws)
    auto const seed { m_owndraws ? frame_draw_seed( m_drawframe, 0 ) : static_cast<std::uint32_t>( Global.random_engine() ) };
    auto const steps = [ & ]( std::uint32_t const Group ) {
        update_group( m_groups[ Group ], Deltatime, Iterationcount, Coarse, seed ); };

    Workers().run(
        m_threadgroups.size(), Threads,
        [ this, &steps ]( std::size_t const Group ) {
            steps( m_threadgroups[ Group ] ); } );
    for( auto const group : m_maingroups ) {
        steps( group );
    }
    return true;
}

// the groups of the vehicles which act on nothing outside them, in m_groups (m_groupcount of them, the vehicles of each in the
// order of the table), from the vehicles each one is next to in vehicle_facts. returns false, having made none, when a vehicle
// is coupled with one it doesn't see next to it, which the groups don't account for. Coarse: as in update(); the vehicles going
// kinematically without their tick are in no group
bool
vehicle_table::make_groups( std::vector<std::uint8_t> const &Coarse ) {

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
        if( leftAlone( Coarse, index ) ) { continue; }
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
        if( leftAlone( Coarse, index ) ) { continue; }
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
// threads. the vehicles going kinematically (physics.lod) have no movement of the physics: those with their tick make the whole of it
// in the stage after the movement, where the axles of the others move as well, and the rest are left alone. Coarse: as in update().
// Timed: the time of each vehicle in all the stages is kept in m_updatetimes, for the debug panel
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

    if( Totaltime != 0.0 ) {
        take_track_shapes_ahead( Coarse );
    }
    for( std::size_t index = 0; index < itemcount; ++index ) {
        if( kinematic( Coarse, index ) ) {
            m_stages[ index ] = TDynamicObject::UpdateStage::finished;
            continue;
        }
        owndraws( *m_items[ index ], 2 );
        timed( update_time( index ), [ this, index, Totaltime ]() {
            m_stages[ index ] = m_items[ index ]->UpdateBeforeMovement( Totaltime ); } );
    }
    set_thread_lazy_random_engine( mainengine );

    update_movement( Deltatime, Totaltime, Coarse );

    // the vehicles whose hoses exchange their air after the loop are taken right after their update, see update()
    m_brakepipes.clear();
    m_placed.clear();
    for( std::size_t index = 0; index < itemcount; ++index ) {
        if( leftAlone( Coarse, index ) ) { continue; }
        auto *vehicle { m_items[ index ] };
        owndraws( *vehicle, 4 );
        if( kinematic( Coarse, index ) ) {
            timed( update_time( index ), [ vehicle ]() {
                vehicle->UpdateKinematic( vehicle->kinematic.time ); } );
            m_placed.emplace_back( static_cast<std::uint32_t>( index ) );
        }
        else {
            // Ra 2015-01: tylko tu przelicza sieć trakcyjną
            timed( update_time( index ), [ this, vehicle, index, &Coarse, Deltatime, Totaltime ]() {
                vehicle->UpdateAfterMovement( step_time( Coarse, index, Deltatime, Totaltime ), Totaltime, m_stages[ index ] ); } );
        }
        collect_brake_pipes( vehicle );
        m_positions[ index ] = vehicle->GetPosition();
    }
    set_thread_lazy_random_engine( mainengine );
}

// the shapes of the track under the vehicles of the stage before the movement of update_staged(), taken ahead of it on the threads of
// worker_pool, the vehicles in runs of TRACK_SHAPES_PER_JOB (TDynamicObject::TakeTrackShapeAhead()). they read the vehicles' own
// axles and the tracks and write only what each vehicle keeps aside, so they can go in any order; the stage takes each where the tracks
// didn't change since (TDynamicObject::updateTrackParameters()). not in a view of the thread (world_geometry::view_scope), which the
// threads don't share. Coarse: as in update(), the vehicles going kinematically take none
void
vehicle_table::take_track_shapes_ahead( std::vector<std::uint8_t> const &Coarse ) {

    auto const itemcount { m_items.size() };
    std::size_t constexpr TRACK_SHAPES_PER_JOB { 16 };
    auto const jobs { ( itemcount + TRACK_SHAPES_PER_JOB - 1 ) / TRACK_SHAPES_PER_JOB };
    // with fewer than two jobs a thread for them takes longer to wake than the work
    auto const threads { std::min( worker_pool::capacity(), jobs ) };
    if( threads < 2 || world_geometry::current_view() != nullptr ) {
        return;
    }
    Workers().run( jobs, threads, [ this, itemcount, &Coarse ]( std::size_t const Job ) {
        auto const end { std::min( itemcount, ( Job + 1 ) * TRACK_SHAPES_PER_JOB ) };
        for( auto index { Job * TRACK_SHAPES_PER_JOB }; index < end; ++index ) {
            if( false == kinematic( Coarse, index ) ) {
                m_items[ index ]->TakeTrackShapeAhead();
            }
        } } );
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

    take_all_facts( Coarse );
    auto const itemcount { m_items.size() };
    auto const moving = [ this ]( std::uint32_t const Index ) {
        return m_stages[ Index ] == TDynamicObject::UpdateStage::moving; };
    // the draws of Random() of a group come from an engine of its own, as in update_steps_parallel(); drawn in every frame, so
    // that the draws of the run don't depend on the groups
    auto const seed { m_owndraws ? frame_draw_seed( m_drawframe, 3 ) : static_cast<std::uint32_t>( Global.random_engine() ) };
    auto &counts { Timer::subsystem.vehicles };
    counts.movementSerial = ( false == make_groups( Coarse ) );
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

namespace {

// the wire over the pantograph, from the one it had: the next ones along the span are tried until one is in reach of it, or it
// loses the wire (hvPowerWire left empty) for the search in the region
void followPantographWire( TAnimPant &Pantograph, glm::dvec3 const &pant0, glm::dvec3 const &vFront, glm::dvec3 const &vUp, glm::dvec3 const &vLeft ) {

    for( int attempts = 0; attempts < 30; ++attempts ) {
        // sanity check. shouldn't happen in theory, but did happen in practice
        if( Pantograph.hvPowerWire == nullptr ) { return; }

        // powtarzane aż do znalezienia odpowiedniego odcinka na liście dwukierunkowej
        if( Pantograph.hvPowerWire->iLast & 0x3 ) {
            // dla ostatniego i przedostatniego przęsła wymuszamy szukanie innego
            // nie to, że nie ma, ale trzeba sprawdzić inne
            Pantograph.hvPowerWire = nullptr;
            return;
        }
        if( Pantograph.hvPowerWire->hvParallel ) {
            // jeśli przęsło tworzy bieżnię wspólną, to trzeba sprawdzić pozostałe
            // nie to, że nie ma, ale trzeba sprawdzić inne
            Pantograph.hvPowerWire = nullptr;
            return;
        }
        // obliczamy wyraz wolny równania płaszczyzny (to miejsce nie jest odpowienie)
        // podstawiamy równanie parametryczne drutu do równania płaszczyzny pantografu
        auto const fRaParam =
            -( glm::dot( Pantograph.hvPowerWire->pPoint1, vFront ) - glm::dot( pant0, vFront ) )
             / glm::dot( Pantograph.hvPowerWire->vParametric, vFront );

        if( fRaParam < -0.001 ) {
            // histereza rzędu 7cm na 70m typowego przęsła daje 1 promil
            Pantograph.hvPowerWire = Pantograph.hvPowerWire->hvNext[ 0 ];
            continue;
        }
        if( fRaParam > 1.001 ) {
            Pantograph.hvPowerWire = Pantograph.hvPowerWire->hvNext[ 1 ];
            continue;
        }
        // jeśli t jest w przedziale, wyznaczyć odległość wzdłuż wektorów vUp i vLeft
        // punkt styku płaszczyzny z drutem (dla generatora łuku el.)
        // where the wind blows the wire to (TTraction::sway_at(), drawn so by traction.vert)
        auto const vStyk { Pantograph.hvPowerWire->pPoint1 + fRaParam * Pantograph.hvPowerWire->vParametric + Pantograph.hvPowerWire->sway_at( fRaParam ) };
        auto const vGdzie { vStyk - pant0 }; // wektor
        // odległość w pionie musi być w zasięgu ruchu "pionowego" pantografu
        // musi się mieścić w przedziale ruchu pantografu
        auto const fVertical { glm::dot( vGdzie, vUp ) };
        // odległość w bok powinna być mniejsza niż pół szerokości pantografu
        // to się musi mieścić w przedziale zależnym od szerokości pantografu
        auto const fHorizontal { std::abs( glm::dot( vGdzie, vLeft ) ) - Pantograph.fWidth };
        // jeśli w pionie albo w bok jest za daleko, to dany drut jest nieużyteczny
        if( fHorizontal <= 0.0 ) {
            // koniec pętli, aktualny drut pasuje
            Pantograph.PantTraction = fVertical;
            return;
        }
        else {
            // the wire is outside contact area and as of now we don't have good detection of parallel sections
            // as such there's no guaratee there isn't parallel section present.
            // therefore we don't bother checking if the wire is still within range of guide horns
            // but simply force area search for potential better option
            Pantograph.hvPowerWire = nullptr;
            return;
        }
    }
}

} // namespace

// legacy method, checks for presence and height of traction wire for specified vehicle
void
vehicle_table::update_traction( TDynamicObject *Vehicle ) const {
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
                followPantographWire( *pantograph, pant0, vFront, vUp, vLeft );
            }

            if( pantograph->hvPowerWire == nullptr ) {
                // look in the region for a suitable traction piece if we don't already have any
                simulation::Region->update_traction( Vehicle, pantographindex );
            }

            if( ( pantograph->hvPowerWire == nullptr )
             && pantograph->clip.has_value() ) {
                // a pantograph shown by a clip goes up to MaxH without a wire over it
                pantograph->PantTraction = pantograph->clip->MaxHeight();
            }
            else if( pantograph->hvPowerWire == nullptr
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
            // a portal takes the whole consist, with the vehicles still on the tracks before it: without this their isolated
            // sections would stay occupied for good. a vehicle removed before is counted out already
            vehicle->Axle0.CountOut();
            vehicle->Axle1.CountOut();
            if( simulation::Train != nullptr
             && simulation::Train->Dynamic() == vehicle ) {
                // clear potential train binding
				simulation::Train = nullptr;
            }
            // the sounds go quiet on their own: those of the vehicle have it for their owner, and sound_source::update()
            // stops a sound of a disabled owner at the next audio update; those of the cab go with the TTrain deleted here
			simulation::Trains.purge(vehicle->name());
            // remove potential entries in the light array
            simulation::Lights.remove( vehicle );
            simulation::Blackbox.vehicle_removed( vehicle );
            // the vehicle itself stays in the table, disabled, and is deleted with the table at the end of the scenario.
            // it can't be deleted here:
            // - the road traffic spawn points (roadpoint_node::m_pool) keep their cars and put them back on the road,
            //   bEnabled set again; the snapshots save a disabled vehicle as removed and look it up by name to take
            //   the scenery's copy of it off the tracks (TDynamicObject::snapshot_place(), waits_off_the_road())
            // - raw pointers to it stay with nothing to clear them: basic_event::m_activator of the events it ran over
            //   (kept after the launch too, and read by the queued ones), the camera (TCamera::m_owner), the drivers
            //   and their scans of other trains, the panels of the user interface, the particles, the renderer caches
            ++vehicleiter;
        }
    }
    // ...and call it a day
    TDynamicObject::bDynamicRemove = false;

    return true;
}
