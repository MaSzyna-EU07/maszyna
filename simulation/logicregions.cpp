/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "simulation/logicregions.h"

#include "simulation/simulation.h"
#include "utilities/Globals.h"
#include "vehicle/DynObj.h"
#include "physics/vehicle.h"
#include "world/Event.h"
#include "world/MemCell.h"
#include "world/RoadPoint.h"
#include "world/Track.h"
#include "world/worldimport.h"
#include "world/worldlogiccache.h"
#include "world/worldtiles.h"

#include <algorithm>
#include <cmath>
#include <format>
#include <functional>
#include <set>
#include <unordered_map>
#include <unordered_set>
#include <utility>

namespace simulation {

namespace {

std::uint64_t region_of( glm::dvec3 const &Point ) {
    return LogicRegionOf( Point );
}

struct region_counts {
    std::size_t tracks { 0 };
    std::size_t memorycells { 0 };
};

// a neighbour of a tile with the corners: the neighbours of the neighbour along the other axis
void insert_with_corners( std::unordered_set<std::uint64_t> &Regions, world_geometry::tile_id const &Side ) {

    Regions.insert( Side.raw() );
    for( auto const corner : Side.edge_neighbours() ) {
        if( corner.valid() ) { Regions.insert( corner.raw() ); }
    }
}

// the region of the point and those around it
void insert_around( std::unordered_set<std::uint64_t> &Regions, glm::dvec3 const &Point ) {

    auto const tile { world_geometry::tile_id::from_raw( region_of( Point ) ) };
    if( false == tile.valid() ) { return; }
    Regions.insert( tile.raw() );
    for( auto const side : tile.edge_neighbours() ) {
        if( side.valid() ) { insert_with_corners( Regions, side ); }
    }
}

std::vector<std::uint64_t> in_order( std::unordered_set<std::uint64_t> const &Regions ) {

    std::vector<std::uint64_t> result { Regions.begin(), Regions.end() };
    std::ranges::sort( result );
    return result;
}

// the regions around the vehicles, as a set
std::unordered_set<std::uint64_t> regions_around_vehicles_set() {

    std::unordered_set<std::uint64_t> result;
    for( auto const *vehicle : Vehicles.sequence() ) {
        if( keeps_regions( *vehicle ) ) { insert_around( result, vehicle->GetPosition() ); }
    }
    return result;
}

// the events by the number of regions their targets lie in: none (no target with a place), one, more
struct event_reach {
    std::size_t none { 0 };
    std::size_t one { 0 };
    std::size_t more { 0 };
    std::size_t most { 0 };
};

event_reach reach_of_events() {

    event_reach result;
    for( auto const *queuedEvent : Events.sequence() ) {
        if( queuedEvent == nullptr ) { continue; }
        std::set<std::uint64_t> regions;
        for( auto const *target : queuedEvent->target_nodes() ) {
            if( target != nullptr ) { regions.insert( region_of( target->location() ) ); }
        }
        if( regions.empty() ) { ++result.none; }
        else if( regions.size() == 1 ) { ++result.one; }
        else { ++result.more; }
        result.most = std::max( result.most, regions.size() );
    }
    return result;
}

} // namespace

bool keeps_regions( TDynamicObject const &Vehicle ) {

    // a vehicle gone keeps its driver, and the speed it left with: it isn't updated anymore
    if( left_for_good( Vehicle ) ) { return false; }
    return Vehicle.Mechanik != nullptr || ( Vehicle.physics != nullptr && std::abs( Vehicle.physics->Vel ) > 0.01 );
}

bool left_for_good( TDynamicObject const &Vehicle ) {

    return false == Vehicle.bEnabled && Vehicle.MyTrack == nullptr && false == Roadpoints.pools( Vehicle );
}

std::vector<std::uint64_t> regions_around_vehicles() {

    return in_order( regions_around_vehicles_set() );
}

std::vector<std::uint64_t> RegionsAround( glm::dvec3 const &Point ) {

    std::unordered_set<std::uint64_t> regions;
    insert_around( regions, Point );
    return in_order( regions );
}

std::string logic_regions_report() {

    if( false == Global.world_binary ) { return {}; }

    std::unordered_map<std::uint64_t, region_counts> regions;
    // the joins across the edges, each once: a join is seen from both of its tracks, or from one only when the other is a switch
    // set the other way. a switch shows only the join of its current position
    std::set<std::pair<TTrack const *, TTrack const *>> crossing;
    for( auto const *track : Paths.sequence() ) {
        if( track == nullptr ) { continue; }
        auto const region { region_of( track->location() ) };
        ++regions[ region ].tracks;
        for( TTrack const *neighbour : { track->trPrev, track->trNext } ) {
            if( neighbour == nullptr || region_of( neighbour->location() ) == region ) { continue; }
            crossing.insert( std::less<TTrack const *>{}( track, neighbour ) ? std::pair { track, neighbour } : std::pair { neighbour, track } );
        }
    }
    for( auto const *cell : Memory.sequence() ) {
        if( cell == nullptr ) { continue; }
        ++regions[ region_of( cell->location() ) ].memorycells;
    }
    std::size_t largest { 0 };
    for( auto const &[ region, counts ] : regions ) {
        largest = std::max( largest, counts.tracks );
    }
    auto const around { regions_around_vehicles_set() };
    std::size_t tracksaround { 0 };
    for( auto const region : around ) {
        if( auto const lookup { regions.find( region ) }; lookup != regions.end() ) { tracksaround += lookup->second.tracks; }
    }
    auto const events { reach_of_events() };
    auto const tracks { Paths.sequence().size() };
    return std::format(
        "regions of the logic (8192 m): {}, the largest with {} tracks; {} joins of tracks across their edges; events reaching no "
        "region {}, one {}, more {} (at most {}); around the vehicles {} regions with {} of {} tracks ({:.1f}%)\n",
        regions.size(), largest, crossing.size(), events.none, events.one, events.more, events.most, around.size(), tracksaround, tracks,
        ( tracks > 0 ? 100.0 * static_cast<double>( tracksaround ) / static_cast<double>( tracks ) : 0.0 ) );
}

std::uint64_t LogicRegionOf( glm::dvec3 const &Point ) {

    if( auto const *placement { world_geometry::session_scenery_placement() }; placement != nullptr ) {
        auto const local { placement->locate( Point ) };
        return world_logic_cache::statement_region( local.x, local.z );
    }
    return world_logic_cache::statement_region( Point.x, Point.z );
}

} // simulation
