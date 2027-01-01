/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the contacts of the vehicles of the scenery off the track (physics.derailment) and at the switches (physics.collisions), see
// vehicle/dynamic/vehiclecontacts.h. those of the road collisions are in vehicle/dynamic/roadcontacts.cpp

#include "stdafx.h"
#include "vehicle/dynamic/vehiclecontacts.h"

#include "vehicle/DynObj.h"
#include "physics/vehicle.h"
#include "simulation/simulation.h"
#include "utilities/Globals.h"
#include "utilities/Logs.h"
#include "utilities/workerpool.h"
#include "vehicle/dynamic/flankzones.h"
#include "vehicle/dynamic/internal.h"
#include "vehicle/dynamic/parallelchecks.h"
#include "vehicle/dynamic/roadzones.h"
#include "vehicle/flankcontact.h"
#include "world/Fouling.h"
#include "world/Track.h"
#include "world/worldgeometry.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <format>
#include <limits>
#include <memory>
#include <numbers>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

void
vehicle_contacts::update( vehicle_list const &Vehicles, double const Deltatime ) {

    update_off_track( Vehicles, Deltatime );
    update_flank( Vehicles, Deltatime );
    updateRoad( Vehicles, Deltatime );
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

// a vehicle off the track kicked by a contact and moved out of the other body, each only when there is something of it
void
vehicle_contacts::pushOffTrack( TDynamicObject &vehicle, std::pair<glm::dvec3, double> const &change, bool const struck, glm::dvec3 const &shift, bool const shifted ) {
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
vehicle_contacts::pushOnRails( TDynamicObject const &Vehicle, derail_motion::contact_body const &Body, TDynamicObject &Other, derail_motion::contact_body const &Otherbody, glm::dvec3 const &Impulse, derail_motion::contact const &Hit, double const Deltatime ) {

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
    if( auto const sliding { glm::length( derail_motion::velocity_at( Body, Hit.point ) - Otherbody.velocity ) * Deltatime };
        Other.m_struck.update( ratio >= derailment::climbing_limit, sliding ) || ratio >= 3.0 * derailment::climbing_limit ) {
        otherPhysics.pull_off(
            across >= 0.0 ? 1 : -1,
            mass > 0.0 ? std::abs( across ) / mass : 0.0,
            std::format( "Y/Q {:.2f} from {} running into it, {:.0f} kN across", ratio, Vehicle.physics->Name, std::abs( across ) / 1000.0 ) );
        Other.m_struck.reset();
    }
}

// every second the most the bodies overlapped by, once more when all of them are at rest
void
vehicle_contacts::log_overlaps( double const Deltatime, double const deepest, std::string_view const deepestpair, bool const resting ) {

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
vehicle_contacts::offTrackContact( TDynamicObject &vehicle, derail_motion::footprint const &print, TDynamicObject &other, double const Deltatime, std::pair<double, std::string> &deepest ) {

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
vehicle_contacts::update_off_track( vehicle_list const &Vehicles, double const Deltatime ) {

    if( Global.derailment != global_settings::derailment_model::physical || Deltatime <= 0.0 ) {
        return;
    }
    // by their places in the table: the order the pairs are taken in is the same in every run
    std::vector<std::size_t> offtrack;
    parallel_checks::InOrder( offtrack, Vehicles.size(), vehicle_dynamic::CheckThreads( Vehicles.size() ), Workers(), [ &Vehicles ]( std::size_t const first, std::size_t const last, auto &places ) {
        for( auto index { first }; index < last; ++index ) {
            if( Vehicles[ index ]->bEnabled && Vehicles[ index ]->physics->OffTrack.active() ) {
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
        auto *vehicle { Vehicles[ place ] };
        resting = resting && vehicle->physics->OffTrack.at_rest();
        auto const print { footprint_of( *vehicle ) };
        auto const reach { std::hypot( print.half_length, print.half_width ) };
        for( std::size_t otherplace = 0; otherplace < Vehicles.size(); ++otherplace ) {
            auto *other { Vehicles[ otherplace ] };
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
    if( auto const took { vehicle_dynamic::seconds_since( started ) }; took > off_track_slow ) {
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
vehicle_contacts::prepare_flank_zones() {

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
vehicle_contacts::log_foul_vehicles( vehicle_list const &Vehicles ) const {

    std::size_t count { 0 };
    for( auto const *vehicle : Vehicles ) {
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
vehicle_contacts::tracks_changed() const {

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
vehicle_contacts::update_flank( vehicle_list const &Vehicles, double const Deltatime ) {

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
        log_foul_vehicles( Vehicles );
    }
    if( false == acting && false == watching ) {
        return;
    }
    // the moving vehicles with an axle in a fouling zone, with those on the other way of its switch: most have none
    parallel_checks::InOrder( m_flankpairs, Vehicles.size(), vehicle_dynamic::CheckThreads( Vehicles.size() ), Workers(), [ this, &Vehicles ]( std::size_t const first, std::size_t const last, auto &pairs ) {
        for( auto index { first }; index < last; ++index ) {
            if( auto *vehicle { Vehicles[ index ] }; on_rails( *vehicle ) && std::abs( vehicle->physics->V() ) > 0.01 ) {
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
vehicle_contacts::flank_state() {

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
vehicle_contacts::gather_flank_pairs( TDynamicObject *Vehicle, std::vector<std::pair<TDynamicObject *, TDynamicObject *>> &Pairs ) const {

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
vehicle_contacts::flank_contact( TDynamicObject &First, TDynamicObject &Second, double const Deltatime, bool const Acting ) const {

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
