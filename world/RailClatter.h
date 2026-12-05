/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <algorithm>
#include <cmath>
#include <iterator>
#include <span>
#include <utility>
#include <vector>
#include <glm/glm.hpp>

// The clatter of the wheels: the gaps they run over where other rails cross the rail, as at the frog of a switch and the frogs and crossings
// of a double slip, and the volume of the clatter of a vehicle heard inside it; see test_wheel_clatter.cpp.
namespace rail_clatter {

// two rails crossing at less than this run together, as from the common end of a switch, and leave no gap, rad
inline constexpr double leastAngle { 0.01 };
// gaps closer than this along a path are run over as one, as the two of an obtuse crossing, m
inline constexpr double gapMerge { 0.3 };
// the volume trim of the clatter heard inside a vehicle is passed on when it changes by more than this share of itself
inline constexpr double trimStep { 0.01 };

// a rail of a path in plan: points of its gauge line and their distances along the path
struct Rail {
    std::vector<glm::dvec2> points;
    std::vector<double> distances;
};

// the places along the rail Ours where the rail Theirs crosses it, added to Gaps
inline void AddGaps( Rail const &ours, Rail const &theirs, std::vector<double> &gaps ) {

    for( std::size_t i = 1; i < ours.points.size(); ++i ) {
        auto const a0 { ours.points[ i - 1 ] };
        auto const a { ours.points[ i ] - a0 };
        for( std::size_t j = 1; j < theirs.points.size(); ++j ) {
            auto const b0 { theirs.points[ j - 1 ] };
            auto const b { theirs.points[ j ] - b0 };
            auto const denominator { a.x * b.y - a.y * b.x };
            if( auto const lengths { glm::length( a ) * glm::length( b ) }; lengths <= 0.0 || std::abs( denominator ) < std::sin( leastAngle ) * lengths ) {
                // parallel, or crossing at too small an angle to leave a gap
                continue;
            }
            auto const w { b0 - a0 };
            auto const u { ( w.x * b.y - w.y * b.x ) / denominator };
            if( auto const v { ( w.x * a.y - w.y * a.x ) / denominator }; u < 0.0 || u > 1.0 || v < 0.0 || v > 1.0 ) {
                continue;
            }
            gaps.push_back( std::lerp( ours.distances[ i - 1 ], ours.distances[ i ], u ) );
        }
    }
}

// the gaps in order along the path, those closer together than gapMerge taken as one
inline std::vector<double> MergeGaps( std::vector<double> gaps ) {

    std::ranges::sort( gaps );
    std::vector<double> merged;
    for( auto const gap : gaps ) {
        if( merged.empty() || gap - merged.back() > gapMerge ) {
            merged.push_back( gap );
        }
    }
    return merged;
}

// the gaps of a path whose rails are crossed by the Others
inline std::vector<double> PathGaps( std::span<Rail const> ours, std::span<Rail const> others ) {

    std::vector<double> gaps;
    for( auto const &theirs : others ) {
        for( auto const &rail : ours ) {
            AddGaps( rail, theirs, gaps );
        }
    }
    return MergeGaps( std::move( gaps ) );
}

// whether going from From to To along a path passes the place At, either way
inline bool Passes( double const from, double const to, double const at ) {

    return ( from < at ) != ( to < at );
}

// whether going from From to To along a path passes any of the Gaps
inline bool PassesAny( std::span<double const> gaps, double const from, double const to ) {

    return std::ranges::any_of( gaps, [ from, to ]( double const at ) { return Passes( from, to, at ); } );
}

// the volume of a sound at the Distance from its listener against its full volume, as OpenAL's inverse distance clamped model gives it
inline double Fade( double const distance, double const reference, double const rolloff ) {

    if( distance <= reference ) {
        return 1.0;
    }
    return reference / std::max( std::lerp( reference, distance, rolloff ), 1e-9 );
}

// the volume trim of sounds faded with rolloffInside instead of rolloffOutside, which keeps the power of all of them together at their
// distances from the listener: the same loudness, laid out more evenly over the places they come from
inline double PowerTrim( std::span<double const> distances, double const reference, double const rolloffOutside, double const rolloffInside ) {

    auto outside { 0.0 };
    auto inside { 0.0 };
    for( auto const distance : distances ) {
        outside += Fade( distance, reference, rolloffOutside ) * Fade( distance, reference, rolloffOutside );
        inside += Fade( distance, reference, rolloffInside ) * Fade( distance, reference, rolloffInside );
    }
    return ( inside > 0.0 ? std::sqrt( outside / inside ) : 1.0 );
}

// the member that stands for a group: the part of the least name, the same whichever member the group was looked for from. Members
// that aren't parts may be unnamed and tie, so they're taken only where there are no parts
template <typename Member, typename IsPart, typename Name>
Member Representative( std::span<Member const> members, IsPart const &isPart, Name const &name ) {

    std::vector<Member> parts;
    std::ranges::copy_if( members, std::back_inserter( parts ), isPart );
    if( parts.empty() ) {
        return *std::ranges::min_element( members, {}, name );
    }
    return *std::ranges::min_element( parts, {}, name );
}

// the tracks of a double slip found from its part Start, up to about Limit of them. Neighbours gives the tracks joined to a track that may
// belong to a slip: its parts and the short plain tracks at them. The walk goes on through the parts, and through a plain track with
// parts at both its ends, as the parts are joined to each other directly or through such tracks. Not through a track leading to the
// slip, as the one beyond it may lead to another slip
template <typename Member, typename Neighbours, typename IsPart>
std::vector<Member> SlipWalk( Member const start, std::size_t const limit, Neighbours const &neighbours, IsPart const &isPart ) {

    auto const walked { [ &neighbours, &isPart ]( Member const member ) {
        if( isPart( member ) ) {
            return true;
        }
        auto const joined { neighbours( member ) };
        return joined.size() == 2 && std::ranges::all_of( joined, isPart ); } };
    std::vector group { start };
    std::size_t index { 0 };
    while( index < group.size() && group.size() < limit ) {
        // the group grows as it's walked, so it's looked up by the index
        if( auto const member { group[ index ] }; walked( member ) ) {
            std::ranges::copy_if( neighbours( member ), std::back_inserter( group ), [ &group ]( Member const other ) {
                return std::ranges::find( group, other ) == group.end(); } );
        }
        ++index;
    }
    return group;
}

} // namespace rail_clatter
