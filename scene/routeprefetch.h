/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <glm/glm.hpp>

#include <algorithm>
#include <cstddef>
#include <unordered_set>
#include <vector>

// world.streaming, S4 (docs/world-streaming.md): the shapes of the sections the train reaches soon are asked of the geometry streamer
// ahead of the ring around the camera, along the route of the train, in the order it reaches them
namespace scene::route_prefetch {

// how far ahead in time the route is followed, in seconds
inline constexpr double horizon { 60.0 };
// the sections of the route not made yet which are asked of the streamer at once at most: the next ones are asked for as these are made,
// so the route doesn't fill the queue of the streamer ahead of the ring and the models
inline constexpr std::size_t inFlight { 4 };
// the step of the points of the route the sections are looked for at, in metres
inline constexpr double step { 200.0 };

// how far along its route the train gets within the horizon at Speed (m/s); nothing while it stands
constexpr double Reach( double const Speed ) {
    return std::max( 0.0, Speed ) * horizon; }

// a point of the route ahead of the train, Distance metres along it
struct RoutePoint {
    glm::dvec3 position;
    double distance { 0.0 };
};

// a section the route meets: how far along it, whether the ring around the camera holds it already, whether its shapes are made
template <typename Section>
struct Hit {
    Section *section { nullptr };
    double distance { 0.0 };
    bool inRing { false };
    bool made { false };
};

// what is asked for along the route: the sections the route meets, each once where the route meets it first, in the order the train
// reaches them; those the ring holds are left to the ring, and of those not made only the first InFlight are kept
template <typename Section>
std::vector<Hit<Section>>
    Requests( std::vector<Hit<Section>> Hits, std::size_t const InFlight ) {

    std::ranges::stable_sort( Hits, {}, &Hit<Section>::distance );
    std::vector<Hit<Section>> requests;
    std::unordered_set<Section const *> seen;
    std::size_t asked { 0 };
    for( auto const &hit : Hits ) {
        if( ( false == seen.insert( hit.section ).second ) || hit.inRing ) { continue; }
        if( false == hit.made ) {
            if( asked == InFlight ) { continue; }
            ++asked;
        }
        requests.push_back( hit );
    }
    return requests;
}

} // namespace scene::route_prefetch
