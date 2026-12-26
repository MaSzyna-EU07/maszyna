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
#include <cmath>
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

// the way a vehicle moves, told by where it went since it was asked last: the cab it's driven from doesn't say which way it goes
template <typename Vehicle_>
class Heading {

public:
    // the Vehicle at Position; another vehicle than the last one starts anew. returns: the way it moves, a unit vector, or zero till it
    // went a metre
    glm::dvec3 Update( Vehicle_ const *Vehicle, glm::dvec3 const &Position ) {
        if( Vehicle != vehicle ) {
            vehicle = Vehicle;
            from = Position;
            heading = {};
        }
        else if( auto const moved { Position - from }; glm::length( moved ) >= 1.0 ) {
            heading = glm::normalize( moved );
            from = Position;
        }
        return heading; }
    // no vehicle: the next one starts anew
    void Reset() {
        vehicle = nullptr; }

private:
    Vehicle_ const *vehicle { nullptr };
    glm::dvec3 from {};
    glm::dvec3 heading {};
};

// the route from Position on Track the way Heading points, along the tracks as their switches lie, till a track ends or Reach metres
// are gone, a point every step metres; the first point is Position. Track_ is TTrack, or a stand-in of the tests with what it takes:
// CurrentSegment() with FastGetPoint(), CurrentNext(), CurrentPrev(), ActiveLength() and Next() of the track it's entered from
template <typename Track_>
std::vector<RoutePoint>
    Follow( Track_ *Track, glm::dvec3 const &Position, glm::dvec3 const &Heading, double const Reach ) {

    std::vector<RoutePoint> route;
    route.emplace_back( Position, 0.0 );
    // the end of the track ahead: the one its path runs to (Point2, trNext) or from (Point1, trPrev)
    auto const segment { Track->CurrentSegment() };
    auto const forward { glm::dot( segment->FastGetPoint( 1.0 ) - segment->FastGetPoint( 0.0 ), Heading ) >= 0.0 };
    auto here { forward ? segment->FastGetPoint( 1.0 ) : segment->FastGetPoint( 0.0 ) };
    auto distance { glm::length( here - Position ) };
    auto *previous { Track };
    auto *next { forward ? Track->CurrentNext() : Track->CurrentPrev() };
    auto sinceLast { distance };
    // a few thousand tracks at most, in case the route runs in a loop shorter than the reach
    for( int count = 0; count < 10000; ++count ) {
        if( ( next == nullptr ) || ( false == ( distance < Reach ) ) ) { break; }
        auto const path { next->CurrentSegment() };
        auto const start { path->FastGetPoint( 0.0 ) };
        auto const end { path->FastGetPoint( 1.0 ) };
        auto const along { glm::length( start - here ) <= glm::length( end - here ) };
        auto const length { next->ActiveLength() };
        // the track gone along in pieces of step metres at most, a point of the route kept every step metres
        auto const steps { std::max( 1, static_cast<int>( std::ceil( length / step ) ) ) };
        for( int index = 1; index <= steps; ++index ) {
            auto const fraction { static_cast<double>( index ) / steps };
            auto const point { path->FastGetPoint( along ? fraction : 1.0 - fraction ) };
            distance += glm::length( point - here );
            sinceLast += glm::length( point - here );
            here = point;
            if( sinceLast >= step ) {
                route.emplace_back( point, distance );
                sinceLast = 0.0;
            }
        }
        auto *after { next->Next( previous ) };
        previous = next;
        next = after;
    }
    return route;
}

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
