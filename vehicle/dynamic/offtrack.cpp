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

// a derailed vehicle off the track, on the ground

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
#include <algorithm>
#include <chrono>
#include <cmath>
#include <format>
#include <random>
#include <iterator>
#include <numbers>
#include <optional>
#include <string_view>
#include <unordered_set>
#include <utility>
#include <vector>
#include "utilities/globalsession.h"
#include "utilities/Timer.h"
#include "utilities/workerpool.h"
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
#include "vehicle/dynamic/sceneryground.h"
#include "world/worldgeometry.h"

namespace
{


using ground_triangles = std::vector<derail_motion::mesh_ground::triangle>;

bool outside( glm::dvec3 const &Centre, double const Radius, glm::dvec2 const &Min, glm::dvec2 const &Max ) {
    return Centre.x + Radius < Min.x || Centre.x - Radius > Max.x || Centre.z + Radius < Min.y || Centre.z - Radius > Max.y;
}

} // namespace
namespace
{

void add_triangle( glm::dvec3 const &A, glm::dvec3 const &B, glm::dvec3 const &C, glm::dvec2 const &Min, glm::dvec2 const &Max, ground_triangles &Out ) {
    if( std::max( { A.x, B.x, C.x } ) < Min.x || std::min( { A.x, B.x, C.x } ) > Max.x
     || std::max( { A.z, B.z, C.z } ) < Min.y || std::min( { A.z, B.z, C.z } ) > Max.y ) {
        return;
    }
    derail_motion::mesh_ground::triangle const corners { A, B, C };
    Out.push_back( corners );
}

// the triangles of a piece of the scenery's geometry within the rectangle (x, z), as the editor gathers the ground. the
// motion off the track goes on in the plan (world_geometry::plan_point): the world itself on the plane, the tangent plane at
// the zero of the scenery on a curved body; the geometry is taken into it
void add_shape( scene::shape_node const &Shape, glm::dvec2 const &Min, glm::dvec2 const &Max, ground_triangles &Out ) {
    if( Shape.Restored() ) {
        // made of the cache of the shapes, whose ground of the logic stands for it (addGround())
        return;
    }
    auto const &data { Shape.data() };
    if( data.area.radius >= 0.f && outside( world_geometry::plan_point( glm::dvec3 { data.area.center } ), data.area.radius, Min, Max ) ) {
        return;
    }
    if( false == data.vertices.empty() ) {
        auto const vertex = [ &data ]( std::size_t const Index ) { return world_geometry::plan_point( glm::dvec3 { data.vertices[ Index ].position } ); };
        for( std::size_t i = 0; i + 2 < data.vertices.size(); i += 3 ) {
            add_triangle( vertex( i ), vertex( i + 1 ), vertex( i + 2 ), Min, Max, Out );
        }
        return;
    }
    // once the shape is uploaded its world-space source is released; the renderer keeps an origin-relative copy
    if( data.geometry.bank == 0 && data.geometry.chunk == 0 ) {
        return;
    }
    auto const &vertices { GfxRenderer->Vertices( data.geometry ) };
    auto const &indices { GfxRenderer->Indices( data.geometry ) };
    auto const point = [ &data, &vertices ]( std::size_t const Index ) { return world_geometry::plan_point( data.origin + glm::dvec3 { vertices[ Index ].position } ); };
    if( indices.empty() ) {
        for( std::size_t i = 0; i + 2 < vertices.size(); i += 3 ) {
            add_triangle( point( i ), point( i + 1 ), point( i + 2 ), Min, Max, Out );
        }
        return;
    }
    for( std::size_t i = 0; i + 2 < indices.size(); i += 3 ) {
        if( std::max( { indices[ i ], indices[ i + 1 ], indices[ i + 2 ] } ) >= vertices.size() ) {
            continue;
        }
        add_triangle( point( indices[ i ] ), point( indices[ i + 1 ] ), point( indices[ i + 2 ] ), Min, Max, Out );
    }
}

// the same of a shape of the ground of the logic of a section (world.terrain): the triangles in the numbers of an uploaded shape, its
// origin and the floats of the offsets, whatever was drawn. the translucent ones, of water, aren't ground to the vehicles
void addGround( scene::shape_blocks::GroundShape const &Shape, glm::dvec2 const &Min, glm::dvec2 const &Max, ground_triangles &Out ) {
    if( auto const centre { Shape.origin + glm::dvec3 { 0.5f * ( Shape.lowest + Shape.highest ) } }; Shape.translucent || outside( world_geometry::plan_point( centre ), 0.5 * glm::length( glm::dvec3 { Shape.highest - Shape.lowest } ) + 1.0, Min, Max ) ) {
        return;
    }
    auto const point = [ &Shape ]( gfx::basic_index const Index ) { return world_geometry::plan_point( Shape.Point( Index ) ); };
    for( std::size_t i = 0; i + 2 < Shape.indices.size(); i += 3 ) {
        add_triangle( point( Shape.indices[ i ] ), point( Shape.indices[ i + 1 ] ), point( Shape.indices[ i + 2 ] ), Min, Max, Out );
    }
}

// the ground of the scenery within the rectangle (x, z) of the plan: its terrain and the other opaque geometry of its
// sections, and the heightmap terrain where it is loaded, in the plan. the models aren't ground. with world.terrain the
// geometry of the sections is their ground of the logic, and the heightmap chunks there are read, whatever was drawn
ground_triangles scenery_ground( glm::dvec2 const &Min, glm::dvec2 const &Max ) {
    ground_triangles triangles;
    if( simulation::Region == nullptr ) {
        return triangles;
    }
    auto const centre { 0.5 * ( Min + Max ) };
    std::vector<scene::basic_section *> sections;
    simulation::Region->sections( world_geometry::plan_on_body( glm::dvec3 { centre.x, 0.0, centre.y } ), static_cast<float>( 0.5 * glm::length( Max - Min ) ), sections );
    for( auto *section : sections ) {
        // the geometry the region file keeps for the section, if it waits there, so the ground doesn't depend on what was drawn
        section->load_region_blocks();
        if( auto const *ground { section->StoredGround() }; ground != nullptr ) {
            for( auto const &shape : *ground ) {
                addGround( shape, Min, Max, triangles );
            }
        }
        for( auto const &shape : section->m_shapes ) {
            add_shape( shape, Min, Max, triangles );
        }
        for( auto const &cell : section->m_cells ) {
            if( outside( world_geometry::plan_point( glm::dvec3 { cell.m_area.center } ), cell.m_area.radius, Min, Max ) ) {
                continue;
            }
            for( auto const &shape : cell.m_shapesopaque ) {
                add_shape( shape, Min, Max, triangles );
            }
        }
    }
    if( EditorTerrain.active() ) {
        if( simulation::Region->StoresGround() ) {
            // world.terrain: the chunks there, whatever the camera loaded
            EditorTerrain.LoadPlanChunks( Min, Max );
        }
        EditorTerrain.gather_plan_triangles( Min, Max, triangles );
    }
    return triangles;
}

glm::dvec3 level_left_of( glm::dvec3 const &Front ) {
    return glm::dvec3 { Front.z, 0.0, -Front.x };
}

// the end of the vehicle where it meets the one coupled to it: the middle of its buffer beam, the way it faces. off the
// track, over its base on the ground as it stands: rolled over, its ends go with it as far as the coupling holds them,
// and the buffers of the side it rolled to miss those of an upright one
derail_motion::end_point end_point_of( TDynamicObject const &Vehicle, VehicleEnd const End ) {
    auto const facing { End == VehicleEnd::front ? 1.0 : -1.0 };
    auto const &motion { Vehicle.physics->OffTrack };
    // in the plan, as the motion off the track is
    auto const planfront { world_geometry::plan_vector( Vehicle.VectorFront() ) };
    glm::dvec3 const front { planfront.x, 0.0, planfront.z };
    auto const length { glm::length( front ) };
    auto const axis { length > 1e-6 ? front / length : glm::dvec3 { 0.0, 0.0, 1.0 } };
    auto const middle { motion.active() ? motion.base() : world_geometry::plan_point( Vehicle.GetPosition() ) };
    return derail_motion::end_point {
        middle + glm::dvec3 { 0.0, derail_motion::buffer_height, 0.0 } + axis * ( facing * 0.5 * Vehicle.physics->Dim.L ),
        axis * facing,
        motion.active() ? motion.tipping() : 0.0,
        Vehicle.physics->Couplers[ End ].crush };
}

// the push of the buffers on the end of the vehicle [N], negative the pull of its coupling
double compression_of( physics::Vehicle const &Vehicle, VehicleEnd const End ) {
    return ( End == VehicleEnd::front ? -1.0 : 1.0 ) * Vehicle.Couplers[ End ].CForce;
}

} // namespace

std::vector<derail_motion::mesh_ground::triangle> vehicle_dynamic::SceneryGround( glm::dvec2 const &Min, glm::dvec2 const &Max ) {
    return scenery_ground( Min, Max );
}

double vehicle_dynamic::seconds_since( off_track_clock::time_point const Start ) {
    return std::chrono::duration<double>( off_track_clock::now() - Start ).count();
}
namespace
{

std::string_view side_name( int const Side ) {
    if( Side > 0 ) {
        return "left";
    }
    return Side < 0 ? "right" : "none";
}

// the level unit vector the vehicle moves along with a positive V, its front, in the plan
glm::dvec3 level_front_of( TDynamicObject const &Vehicle ) {
    auto const planfront { world_geometry::plan_vector( Vehicle.VectorFront() ) };
    glm::dvec3 const front { planfront.x, 0.0, planfront.z };
    auto const length { glm::length( front ) };
    return length > 1e-6 ? front / length : glm::dvec3 { 0.0, 0.0, 1.0 };
}

} // namespace

void vehicle_dynamic::measure_off_track( neighbour_data &Neighbour, TDynamicObject const &Self, VehicleEnd const End ) {
    auto const &other { *Neighbour.vehicle };
    auto const meeting { derail_motion::meet( end_point_of( Self, End ), end_point_of( other, Neighbour.FacingEnd() ) ) };
    // pressed into each other the buffers give along the bisector of the bend, apart the coupling between the beams
    auto const direction { meeting.gap < 0.0 ? meeting.push : meeting.pull };
    Neighbour.distance = static_cast<float>( meeting.gap );
    Neighbour.off_track = true;
    Neighbour.own_share = -glm::dot( direction, level_front_of( Self ) );
    Neighbour.other_share = glm::dot( direction, level_front_of( other ) );
}

derailment::notice const *TDynamicObject::new_derailment() {

    if( false == physics->DamageFlag.HasAll( VehicleDamage::derailed ) ) {
        m_derailment.reset();
        return nullptr;
    }
    if( m_derailment ) {
        return nullptr;
    }
    // what derailed it, at the speed it had then; the flag of the damage set by something else (SetDamage) is other
    auto const known { physics->DerailedBy() != derailment::reason::none };
    auto const *track { RaTrackGet() };
    // off the rails where they are missing: a derailer closed is under the leading axle, the one tied to the track may not
    // have got to it yet
    if( auto const *norail { track_without_rails() }; ( physics->DerailedBy() == derailment::reason::end_of_track ) && ( norail != nullptr ) ) {
        track = norail;
    }
    // run off the end of a track it's on the piece made past the end (TTrack::NullCreate(), auto_null): the track it ran off
    if( ( track != nullptr ) && ( ( track->iCategoryFlag & 0x80 ) != 0 ) && ( track->CurrentPrev() != nullptr ) ) {
        track = track->CurrentPrev();
    }
    m_derailment = derailment::notice {
        asName,
        known ? physics->DerailedBy() : derailment::reason::other,
        track != nullptr ? track->name() : std::string(),
        known ? physics->DerailVelocity() : std::abs( physics->V() ) * 3.6 };
    return &*m_derailment;
}

bool TDynamicObject::DerailmentUntold() const {

    return physics->DamageFlag.HasAll( VehicleDamage::derailed ) != m_derailment.has_value();
}

double TDynamicObject::off_track_offset() const {

    if( false == physics->OffTrack.active() ) {
        return 0.0;
    }
    auto const offset { world_geometry::plan_point( vPosition ) - track_bed().point };
    return glm::dot( glm::dvec3 { offset.x, 0.0, offset.z }, level_left_of( track_front() ) );
}

TTrackFollower const *TDynamicObject::forked_leading_axle() const {

    if( m_forkbogies.Switch == nullptr
     || vehicle_dynamic::same_way( Axle0, Axle1 ) ) {
        return nullptr;
    }
    return ( physics->V() >= 0.0 ? &Axle0 : &Axle1 );
}

glm::dvec3 TDynamicObject::track_front() const {

    // in the plan, as the motion off the track is
    auto const along { world_geometry::plan_vector( Axle0.pPosition - Axle1.pPosition ) };
    glm::dvec3 const flat { along.x, 0.0, along.z };
    auto const length { glm::length( flat ) };
    auto const chord { length > 1e-6 ? flat / length : glm::dvec3 { 0.0, 0.0, 1.0 } };
    // forked, the line between the axles is a chord across the two ways: the track of the leading axle instead
    if( auto const *leading { forked_leading_axle() }; leading != nullptr ) {
        if( auto const way { world_geometry::plan_vector( leading->PathDirection() ) }; glm::length( way ) > 0.5 ) {
            return glm::dot( way, chord ) >= 0.0 ? way : -way;
        }
    }
    return chord;
}

derail_motion::formation TDynamicObject::track_bed() const {

    derail_motion::formation bed;
    auto const *leading { forked_leading_axle() };
    bed.point = world_geometry::plan_point( leading != nullptr ? leading->pPosition : 0.5 * ( Axle0.pPosition + Axle1.pPosition ) );
    bed.direction = track_front();
    if( auto const *track { RaTrackGet() }; track != nullptr ) {
        // the ballast out of the rails, as wide as the track draws it
        bed.half_width = std::clamp( 0.5 * std::abs( track->fTrackWidth ) + std::abs( track->fTexWidth ), 1.2, 3.5 );
    }
    if( false == TestFlag( physics->CategoryFlag, 1 ) ) {
        // a road: its surface is where the wheels are, no ballast under them, as wide as the road and its sides, and past
        // them a slope of 1:3, the gentlest of the usual 1:1.5 to 1:3 of the embankments of roads: a car sliding across 1:1.5
        // at the friction of its tyres would trip over
        bed.depth = 0.0;
        bed.slope = 3.0;
        if( auto const *track { RaTrackGet() }; track != nullptr ) {
            bed.half_width = std::max( 0.5 * std::abs( track->fTrackWidth ) + std::abs( track->fTexWidth ), 1.2 );
        }
    }
    return bed;
}

int TDynamicObject::outward_side() const {

    // the track as designed turns from the rear axle to the front one: the outside of its curve, or its inside where a
    // buckle bends the line the other way more than the curve does (the criteria of derailment, physics/derailment.h)
    if( auto const design { std::sin( Axle1.vAngles.z - Axle0.vAngles.z ) }; std::abs( design ) >= 1e-4 ) {
        auto const outside { design > 0.0 ? -1 : 1 };
        return physics->DerailAcceleration() < 0.0 ? -outside : outside;
    }
    // a straight track: the path under the vehicle as it is, a buckle on it, turns from the rear axle to the front one
    auto const front { world_geometry::plan_vector( Axle0.PathDirection() ) };
    auto const rear { world_geometry::plan_vector( Axle1.PathDirection() ) };
    auto const turn { glm::dot( front, level_left_of( rear ) ) };
    // a turn under a tenth of a milliradian is a straight track
    if( std::abs( turn ) < 1e-4 ) {
        return 0;
    }
    // turning left, the outside of the curve is on the right
    return turn > 0.0 ? -1 : 1;
}

void TDynamicObject::gather_off_track_terrain() {

    // in the plan, as the motion off the track is
    auto const position { physics->OffTrack.active() ? physics->OffTrack.current().position : world_geometry::plan_point( vPosition ) };
    // as far as it may slide, and some
    auto const slide { derail_motion::stopping_distance( physics->V(), derailment::off_rails_friction ).value_or( 0.0 ) };
    auto const reach { std::min( slide + physics->Dim.L + 50.0, 600.0 ) };
    m_offtrackgathered = m_offtracktotal;
    m_offtrackcropped = false;
    // the terrain of another vehicle, where it covers the way this one goes: around it and around where it stops going
    // straight on, by its length and the margin the terrain is gathered again at
    auto const planfront { world_geometry::plan_vector( vFront ) };
    glm::dvec3 heading { planfront.x, 0.0, planfront.z };
    if( physics->OffTrack.active() ) {
        heading = physics->OffTrack.heading();
    }
    auto const length { glm::length( heading ) };
    auto const stop { length > 1e-6 ? position + heading * ( std::copysign( std::max( reach - physics->Dim.L - 50.0, 0.0 ), physics->V() ) / length ) : position };
    auto const margin { physics->Dim.L + 30.0 };
    if( auto shared { simulation::Vehicles.off_track_terrain(
            glm::dvec2 { std::min( position.x, stop.x ) - margin, std::min( position.z, stop.z ) - margin },
            glm::dvec2 { std::max( position.x, stop.x ) + margin, std::max( position.z, stop.z ) + margin } ) };
        shared != nullptr ) {
        m_offtrackterrain = std::move( shared );
        m_offtrackmin = m_offtrackterrain->minimum();
        m_offtrackmax = m_offtrackterrain->maximum();
        m_offtracksite.terrain( m_offtrackterrain.get() );
        return;
    }
    m_offtrackmin = glm::dvec2 { position.x - reach, position.z - reach };
    m_offtrackmax = glm::dvec2 { position.x + reach, position.z + reach };
    auto const started { off_track_clock::now() };
    auto triangles { scenery_ground( m_offtrackmin, m_offtrackmax ) };
    auto const trimmed { triangles.size() > off_track_triangles };
    if( trimmed ) {
        // a scenery dense enough to make it slow: the triangles nearest to it are enough
        std::ranges::nth_element( triangles, triangles.begin() + off_track_triangles,
            [ &position ]( auto const &Left, auto const &Right ) {
                auto const distance = [ &position ]( auto const &Triangle ) {
                    auto const middle { ( Triangle[ 0 ] + Triangle[ 1 ] + Triangle[ 2 ] ) / 3.0 };
                    return std::max( std::abs( middle.x - position.x ), std::abs( middle.z - position.z ) ); };
                return distance( Left ) < distance( Right ); } );
        triangles.resize( off_track_triangles );
        ErrorLog( std::format( "derailment: warning: {} found more than {} triangles of terrain around it, took the nearest", physics->Name, off_track_triangles ) );
    }
    if( triangles.empty() ) {
        // a scenery without terrain: level with the top of the ballast
        m_offtrackterrain.reset();
    }
    else {
        m_offtrackterrain = std::make_shared<derail_motion::mesh_ground const>( triangles, m_offtrackmin, m_offtrackmax );
        // the vehicles sliding over it take it as it is; the nearest triangles of a dense scenery are its own
        if( false == trimmed ) {
            simulation::Vehicles.share_off_track_terrain( m_offtrackterrain );
        }
    }
    m_offtracksite.terrain( m_offtrackterrain.get() );
    auto const took { vehicle_dynamic::seconds_since( started ) };
    if( took > off_track_slow ) {
        WriteLog( std::format( "derailment: warning: gathering the terrain of {:.0f} m around {} took {:.0f} ms ({} triangles)", reach, physics->Name, took * 1000.0, triangles.size() ) );
    }
}

void TDynamicObject::crop_off_track_terrain() {

    if( m_offtrackcropped || m_offtrackterrain == nullptr ) {
        return;
    }
    m_offtrackcropped = true;
    // the ground under it, and as far around as it gathers the terrain anew once it moves again
    auto const &position { physics->OffTrack.current().position };
    auto const reach { 0.5 * physics->Dim.L + 40.0 };
    m_offtrackmin = glm::dvec2 { position.x - reach, position.z - reach };
    m_offtrackmax = glm::dvec2 { position.x + reach, position.z + reach };
    m_offtrackterrain = std::make_shared<derail_motion::mesh_ground const>( m_offtrackterrain->cropped( m_offtrackmin, m_offtrackmax ) );
    m_offtracksite.terrain( m_offtrackterrain.get() );
}

void TDynamicObject::begin_off_track() {

    derail_motion::vehicle_shape shape;
    shape.length = physics->Dim.L;
    shape.width = physics->Dim.W > 0.5 ? physics->Dim.W : 3.0;
    // a height up to 2 m in the definition is the height of the floor, the older meaning of the key
    shape.height = physics->Dim.H > 2.0 ? physics->Dim.H : 4.0;
    shape.centre_of_gravity = physics->centre_of_gravity();
    shape.contact_spacing = derailment::contact_spacing( physics->TrackW );
    if( false == TestFlag( physics->CategoryFlag, 1 ) ) {
        // a road vehicle (a wreck of a road collision): no buffers, which the footprint takes off the length, and its own
        // height, of a car under 2 m
        shape.length = physics->Dim.L + 2.0 * derail_motion::buffer_length;
        shape.width = physics->Dim.W > 0.5 ? physics->Dim.W : 1.8;
        shape.height = physics->Dim.H > 0.5 ? physics->Dim.H : 1.5;
        // the wheels some 0.85 of its width apart, the centre of gravity at some 0.38 of its height: the static stability
        // factor (half the track over the height of the centre of gravity) of a car of 1.45 m comes to some 1.3, of the
        // 1.1 to 1.5 of the cars of the rollover ratings of NHTSA. estimates, not a measurement of a vehicle
        shape.contact_spacing = 0.85 * shape.width;
        shape.centre_of_gravity = 0.38 * shape.height;
    }
    shape.base = std::max( static_cast<double>( fAxleDist ), 1.0 );
    shape.mass = physics->TotalMass();

    derail_motion::start start;
    // the motion off the track goes on in the plan
    start.position = world_geometry::plan_point( vPosition );
    start.front = world_geometry::plan_vector( vFront );
    start.line = track_front();
    start.speed = physics->V();
    start.reason = physics->DerailCause();
    start.outward = ( physics->DerailSide() != 0 ? physics->DerailSide() : outward_side() );
    start.acceleration = physics->DerailAcceleration();

    // the terrain as far as it may slide, and some
    m_offtracktotal = 0.0;
    gather_off_track_terrain();
    m_offtracksite = derail_motion::site { m_offtrackterrain.get(), track_bed() };
    // each vehicle its own way of going off, from the seed of the run (the same seed, the same way)
    auto scatter { derail_motion::draw_scatter( derail_motion::seed_of( Global.random_seed, physics->Name ) ) };
    if( false == TestFlag( physics->CategoryFlag, 1 ) ) {
        // the wheels of a road vehicle roll on the asphalt, nothing to dig into
        scatter.dig_in = -1.0;
    }
    physics->OffTrack.begin( start, shape, m_offtracksite, scatter );
    // its ends as crushed in the collision that derailed it, if one did
    physics->OffTrack.crushed( physics->Couplers[ VehicleEnd::front ].crush, physics->Couplers[ VehicleEnd::rear ].crush );
    m_pulledoff = {};
    m_offtracklogdue = 0.0;
    m_offtrackslowdue = 0.0;
    m_offtrackaxles = 0.0;
    m_offtrackfrom = physics->OffTrack.current().position;

    auto const heading { physics->OffTrack.heading() };
    auto const front { glm::dvec3 { start.front.x, 0.0, start.front.z } };
    auto const turn { std::asin( std::clamp( glm::dot( heading, level_left_of( glm::normalize( front ) ) ), -1.0, 1.0 ) ) };
    std::string terrain { "no terrain, level ground" };
    if( m_offtrackterrain != nullptr ) {
        terrain = std::format( "{} triangles of terrain", m_offtrackterrain->size() );
    }
    WriteLog( std::format(
        "derailment: {} leaves the track at {:.0f} km/h on track {}, heading turned {:.1f} deg to the {}, the outside of the curve to the {}; {} around it",
        physics->Name, std::abs( physics->V() ) * 3.6, MyTrack != nullptr ? MyTrack->name() : std::string { "(none)" },
        std::abs( glm::degrees( turn ) ), side_name( turn >= 0.0 ? 1 : -1 ), side_name( start.outward ), terrain ) );
    WriteLog( std::format(
        "derailment: {} scattered by {:+.2f} deg of departure, {:+.2f} deg of yaw at {:+.3f} rad/s, the friction under its ends x{:.2f} / x{:.2f}{}",
        physics->Name, glm::degrees( scatter.departure ), glm::degrees( scatter.yaw ), scatter.yaw_rate, scatter.friction_front, scatter.friction_rear,
        scatter.dig_in >= 0.0 ? std::format( ", its leading end digs in after {:.2f} s, x{:.2f} for {:.2f} s", scatter.dig_in, scatter.dig_in_friction, scatter.dig_in_time ) : std::string {} ) );
}

void TDynamicObject::move_off_track( double const Distance ) {

    auto const started { off_track_clock::now() };
    auto &motion { physics->OffTrack };
    auto const time { std::exchange( m_offtracktime, 0.0 ) };
    m_offtracktotal += time;
    // near the edge of the terrain gathered, the terrain further on; not more than once a second, whatever happens
    if( m_offtrackterrain != nullptr && Distance != 0.0 && m_offtracktotal - m_offtrackgathered >= 1.0 ) {
        auto const &position { motion.current().position };
        constexpr double margin { 30.0 };
        if( position.x - margin < m_offtrackmin.x || position.x + margin > m_offtrackmax.x
         || position.z - margin < m_offtrackmin.y || position.z + margin > m_offtrackmax.y ) {
            gather_off_track_terrain();
        }
    }
    m_offtracksite.bed( track_bed() );
    // the buffers and the couplings of its ends push and pull it, at an angle to it where the vehicle coupled there is
    std::array<derail_motion::end_force, 2> ends {};
    for (auto const end : VehicleEnds) {
        auto const *neighbour { physics->Neighbours[ end ].vehicle };
        auto const compression { compression_of( *physics, end ) };
        if( neighbour == nullptr || compression == 0.0 ) {
            continue;
        }
        ends[ NumberOf( end ) ] = derail_motion::force_on(
            derail_motion::meet( end_point_of( *this, end ), end_point_of( *neighbour, physics->Neighbours[ end ].FacingEnd() ) ), compression );
    }
    auto const reversals { motion.reversals() };
    motion.step( time, Distance, physics->V(), m_offtracksite, ends );
    if( ( motion.reversals() - reversals ) % 2 != 0 ) {
        // the body turned about against the way it goes: the vehicle goes rear first, its speed the other way along it
        physics->SetV(-physics->V());
    }
    auto const &pose { motion.current() };
    // the axles go along the track as far as the vehicle went along it, for the track nearest to it: the vehicles on it
    // find it there, the events of the track are passed. by 10 cm at least: a body turning or rocking in place moves
    // the axles back and forth by millimetres, which over the end of a track would fire its events every frame. from
    // where it was the last time, so the moves out of the other bodies between the frames go into the axles too
    m_offtrackaxles += glm::dot( pose.position - std::exchange( m_offtrackfrom, pose.position ), track_front() );
    if( std::abs( m_offtrackaxles ) >= 0.1 ) {
        move_axles( std::exchange( m_offtrackaxles, 0.0 ) );
        // off the rails it runs on no way of a switch: the switches its axles went over are not watched for forked running
        Axle0.TakeFacingEntry();
        Axle1.TakeFacingEntry();
    }

    place_off_track();
    if( motion.at_rest() ) {
        crop_off_track_terrain();
    }

    pull_neighbours( time );

    // what it cost: a frame of the vehicle off the track should take well under a millisecond
    auto const took { vehicle_dynamic::seconds_since( started ) };
    m_offtrackslowdue -= time;
    if( took > off_track_slow && m_offtrackslowdue <= 0.0 ) {
        m_offtrackslowdue = 1.0;
        WriteLog( std::format( "derailment: warning: moving {} off the track took {:.0f} ms in a frame of {:.3f} s", physics->Name, took * 1000.0, time ) );
    }
}

void TDynamicObject::place_off_track() {

    // the pose of the motion off the track is in the plan, back in the world
    auto const &pose { physics->OffTrack.current() };
    vPosition = world_geometry::plan_world_point( pose.position );
    vFront = world_geometry::plan_world_vector( pose.front );
    vLeft = world_geometry::plan_world_vector( pose.left );
    vUp = world_geometry::plan_world_vector( pose.up );
    // the heading in the plan, as place_by_axles() takes it
    modelRot.z = static_cast<float>( std::atan2( -pose.front.x, pose.front.z ) );
    mMatrix = glm::inverse( BasisChange( vLeft, vUp, vFront ) );
    auto const half { 0.5 * physics->Dim.L * vFront };
    vCoulpler[ VehicleEnd::front ] = vPosition + half;
    vCoulpler[ VehicleEnd::rear ] = vPosition - half;
    m_offtrackplaced = true;
}

void TDynamicObject::pull_neighbours( double const Time ) {

    for (auto const end : VehicleEnds) {
        auto const &coupler { physics->Couplers[ end ] };
        auto *neighbour { physics->Neighbours[ end ].vehicle };
        if( coupler.CouplingFlag == Coupling::none || neighbour == nullptr || neighbour->physics->OffTrack.active()
         || neighbour->physics->DamageFlag.HasAll(VehicleDamage::derailed) ) {
            m_pulledoff[ end ].reset();
            continue;
        }
        auto &other { *neighbour->physics };
        auto const otherend { physics->Neighbours[ end ].FacingEnd() };
        auto const otherplanfront { world_geometry::plan_vector( neighbour->vFront ) };
        glm::dvec3 const otherfront { otherplanfront.x, 0.0, otherplanfront.z };
        if( glm::length( otherfront ) < 1e-6 ) {
            continue;
        }
        // the coupling pulls the end of the other vehicle towards the beam of this one, the buffers push it along the
        // bisector of the bend between them: at an angle to its axis, the part across it on its leading wheels
        auto const compression { compression_of( other, otherend ) };
        auto const force { derail_motion::force_on( derail_motion::meet( end_point_of( *neighbour, otherend ), end_point_of( *this, end ) ), compression ).force };
        auto const axis { glm::normalize( otherfront ) };
        auto const across { glm::dot( force, level_left_of( axis ) ) };
        auto const angle { std::atan2( std::abs( across ), std::abs( glm::dot( force, axis ) ) ) };
        auto const magnitude { glm::length( glm::dvec3 { force.x, 0.0, force.z } ) };
        auto const mass { other.TotalMass() - other.Mred() };
        auto const ratio { derail_motion::pull_ratio( magnitude, angle, mass, other.NAxles() ) };
        // the flange climbs the rail over the distance the wheels of the vehicle pulled run along it, whatever this one
        // does: lying at rest beside the track, it went on pulling the vehicle running past it, which then never got
        // the distance the climb takes
        if( false == m_pulledoff[ end ].update( ratio >= derailment::climbing_limit, std::abs( other.V() ) * Time ) ) {
            continue;
        }
        // the way the force across it goes: towards this one pulled, away from it pushed
        auto const side { across >= 0.0 ? 1 : -1 };
        other.pull_off(
            side,
            mass > 0.0 ? std::abs( across ) / mass : 0.0,
            std::format( "Y/Q {:.2f} from the {} of {} at {:.0f} deg, {:.0f} kN", ratio, compression > 0.0 ? "buffers" : "coupling", physics->Name, glm::degrees( angle ), magnitude / 1000.0 ) );
        m_pulledoff[ end ].reset();
    }
}

void TDynamicObject::update_off_track( double const Deltatime ) {

    auto const &motion { physics->OffTrack };
    if( false == motion.active() || m_offtracklogdue < 0.0 ) {
        // on the track, or came to rest and told so
        return;
    }
    m_offtracklogdue -= Deltatime;
    auto const resting { motion.at_rest() };
    if( m_offtracklogdue > 0.0 && false == resting ) {
        return;
    }
    m_offtracklogdue = ( resting ? -1.0 : 1.0 );
    WriteLog( std::format(
        "derailment: {} {} {:.1f} m from where it left the rails, {:.1f} m from the axis of the track, at {:.1f} km/h, sliding sideways at {:.1f} m/s, tipped {:.0f} deg, roll {:.0f} deg, yaw {:+.1f} deg turning at {:+.1f} deg/s{}",
        physics->Name, resting ? "came to rest" : "off the track", motion.travelled(), off_track_offset(), std::abs( physics->V() ) * 3.6, motion.sideways(),
        glm::degrees( motion.tipping() ), glm::degrees( motion.roll() ), glm::degrees( motion.yaw() ), glm::degrees( motion.yaw_rate() ), motion.lying() ? ", lying on its side" : "" ) );
}
