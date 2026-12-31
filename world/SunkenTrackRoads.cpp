/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"

#include "world/SunkenTrackRoads.h"

#include "world/Road.h"
#include "world/RoadCrossing.h"
#include "world/Track.h"

#include <algorithm>
#include <array>
#include <cmath>

namespace {

double constexpr step { 0.5 }; // m between the places along the track looked at
double constexpr past { 2.0 }; // m looked at past the ends of the track, for a road ending near a joint
double constexpr apart { 0.6 }; // m, a road further over the rails or under them is on a bridge

// a place along the track, going on straight past its ends
void place_at( TSegment const &Path, double const Length, double const Distance, glm::dvec3 &Point, glm::dvec3 &Across ) {

    auto const inside { std::clamp( Distance, 0.0, Length ) };
    Path.plan_frame( inside, Point, Across );
    glm::dvec3 const along { Across.z, 0.0, -Across.x };
    Point += along * ( Distance - inside );
}

bool within( std::vector<glm::dvec2> const &Outline, glm::dvec2 const &Point ) {

    auto inside { false };
    for( std::size_t index = 0; index < Outline.size(); ++index ) {
        auto const &a { Outline[ index ] };
        auto const &b { Outline[ ( index + 1 ) % Outline.size() ] };
        if( ( a.y > Point.y ) != ( b.y > Point.y ) && Point.x < ( b.x - a.x ) * ( Point.y - a.y ) / ( b.y - a.y ) + a.x ) {
            inside = !inside;
        }
    }
    return inside;
}

} // namespace

std::vector<track_bed::ClearZone> RoadsOver( TTrack const &Track ) {

    std::vector<track_bed::ClearZone> result;
    auto const &path { *Track.CurrentSegment() };
    auto const length { path.GetLength() };
    glm::dvec3 middle;
    glm::dvec3 across;
    place_at( path, length, 0.5 * length, middle, across );
    auto const reach { 0.5 * length + past + 5.0 };
    auto const roads { crossing_roads_near( middle, reach ) };
    auto const panels { crossing_panels_near( glm::dvec2 { middle.x, middle.z } - reach, glm::dvec2 { middle.x, middle.z } + reach ) };
    if( roads.empty() && panels.empty() ) {
        return result;
    }
    auto const covered = [ & ]( double const Distance ) {
        glm::dvec3 point;
        place_at( path, length, Distance, point, across );
        return std::ranges::any_of( std::array { -1.5, -0.75, 0.0, 0.75, 1.5 }, [ & ]( double const Side ) {
            auto const at { point + across * Side };
            glm::dvec2 const place { at.x, at.z };
            return std::ranges::any_of( roads, [ & ]( crossing_road const &Road ) {
                    auto height { 0.0 };
                    return road_crossing::surface_at( Road.axis, Road.reach, place, height ) && std::abs( height - at.y ) < apart; } )
                || std::ranges::any_of( panels, [ & ]( road_crossing::panel const &Panel ) {
                    return std::abs( Panel.top - at.y ) < apart && within( Panel.outline, place ); } );
        } );
    };
    auto const count { static_cast<int>( std::ceil( ( length + 2.0 * past ) / step ) ) };
    auto open { false };
    for( int index = 0; index <= count; ++index ) {
        auto const distance { -past + index * step };
        if( false == covered( distance ) ) {
            open = false;
            continue;
        }
        if( false == open ) {
            result.push_back( { static_cast<float>( distance - step ), static_cast<float>( distance + step ) } );
            open = true;
        }
        result.back().to = static_cast<float>( distance + step );
    }
    return result;
}
