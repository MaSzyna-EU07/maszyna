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
#include <array>
#include <cassert>
#include <cmath>
#include <cstddef>
#include <initializer_list>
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

// takes the last point off the End of the rail (0 its start) where it's joined to ours. The rails of two tracks joined at a slight angle cross
// by a hair at the join, as where a short curve is laid straight, but they are one rail there and leave no gap
inline void CutJoinedEnd( Rail &rail, int const end ) {

    if( rail.points.size() < 3 ) {
        return;
    }
    if( end == 0 ) {
        rail.points.erase( rail.points.begin() );
        rail.distances.erase( rail.distances.begin() );
    }
    else {
        rail.points.pop_back();
        rail.distances.pop_back();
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

// the place along a rail of an axle that has Run past the end of a switch, where the rails start, going Forward along the vehicle or back
inline double CountedPast( double const run, double const railLength, bool const forward ) {

    auto const place { std::fmod( run, railLength ) };
    return forward ? place : railLength - place;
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

// An axle on the tracks. A Layout tells of the Member tracks: paths( track ), the number of its paths, 2 on a switch, 1 elsewhere;
// setPath( track ), the path a switch is set to; length( track, path ); and neighbour( track, path, end ), the track joined to the end
// of a path (0 its start, 1 its end) that the wheels can run onto, Member {} where there is none

// a place along a path of a track
template <typename Member>
struct Place {
    Member track {};
    int path { 0 };
    double along { 0.0 };
};

// the place along a path of a track of its End
template <typename Member, typename Layout>
double EndAlong( Layout const &layout, Member const track, int const path, int const end ) {

    return end == 0 ? 0.0 : layout.length( track, path );
}

// the end of the Path of the Track that the Other is joined to, -1 where it isn't joined to it
template <typename Member, typename Layout>
int JoinedEnd( Layout const &layout, Member const track, int const path, Member const other ) {

    if( layout.neighbour( track, path, 0 ) == other ) {
        return 0;
    }
    if( layout.neighbour( track, path, 1 ) == other ) {
        return 1;
    }
    return -1;
}

// the path of a track that an axle runs onto from the track From, and the end of it the axle comes in at
struct Entry {
    int path { -1 }; // -1: the track isn't joined to From
    int end { 0 };
};

// the axle runs onto the path joined to the track From. At the points of a switch both paths are: there it keeps the path Known it was on,
// or else it takes the path the switch is set to
template <typename Member, typename Layout>
Entry EntryFrom( Layout const &layout, Member const track, Member const from, int const known ) {

    auto const first { known >= 0 ? known : layout.setPath( track ) };
    for( auto const path : { first, 1 - first } ) {
        if( path < 0 || path >= layout.paths( track ) ) {
            continue;
        }
        if( auto const end { JoinedEnd( layout, track, path, from ) }; end >= 0 ) {
            return { path, end };
        }
    }
    return {};
}

// the place under the point Along of the Path of the Track, which may lie past one of its ends: a few tracks on at most, as a track can be
// shorter than the distance of the axle from its follower. Before is the place the axle was at before, whose path it keeps on the same
// track. No track where none is joined there, nor where the place lies further on than the tracks walked
template <typename Member, typename Layout>
Place<Member> PlaceAt( Layout const &layout, Member const track, int const path, double const along, Place<Member> const &before ) {

    int constexpr tracksOn { 8 };
    Place<Member> place { track, path, along };
    for( auto passed { 0 }; passed <= tracksOn; ++passed ) {
        auto const length { layout.length( place.track, place.path ) };
        if( place.along >= 0.0 && place.along <= length ) {
            return place;
        }
        auto const end { place.along < 0.0 ? 0 : 1 };
        auto const other { layout.neighbour( place.track, place.path, end ) };
        if( other == Member {} || passed == tracksOn ) {
            return {};
        }
        auto const entry { EntryFrom( layout, other, place.track, before.track == other ? before.path : -1 ) };
        if( entry.path < 0 ) {
            return {};
        }
        auto const past { end == 0 ? -place.along : place.along - length };
        place = { other, entry.path, entry.end == 0 ? past : layout.length( other, entry.path ) - past };
    }
    return {};
}

// the joint of a switch near an axle Along the Path of the Track of its follower, looked for from the track the axle itself is on. The track of
// the follower may have none to tell of there: past a part of a double slip the end of its blades can't be seen any more, though the other axle
// of the bogie is yet to run over it. Before is as in PlaceAt(). The Layout tells besides of the joint( place ) near a place
template <typename Member, typename Layout>
auto JointUnder( Layout const &layout, Member const track, int const path, double const along, Place<Member> const &before ) {

    auto const place { PlaceAt( layout, track, path, along, before ) };
    return place.track == Member {} ? decltype( layout.joint( place ) ) {} : layout.joint( place );
}

// whether a double slip goes on past the End of its Part (as in SwitchJoint, 0 its start), on a short plain track leading to it, so that the
// slip has its joint at the far end of that track and none here. Not where that track or the one beyond it is without clatter: the axles
// aren't followed with the vehicle on it, and the joint at the far end would be missed. The Layout tells besides of leadsToSlip( track ),
// whether it's such a short track, and silent( track ), whether it's without clatter
template <typename Member, typename Layout>
bool SlipGoesOn( Layout const &layout, Member const part, int const end ) {

    if( end != 0 ) {
        return false;
    }
    auto const beside { layout.neighbour( part, 0, 0 ) };
    if( beside == decltype( beside ) {} || false == layout.leadsToSlip( beside ) || layout.silent( beside ) ) {
        return false;
    }
    return std::ranges::none_of( std::array { 0, 1 }, [ &layout, beside ]( int const side ) {
        auto const beyond { layout.neighbour( beside, 0, side ) };
        return beyond != decltype( beyond ) {} && layout.silent( beyond ); } );
}

// a stretch of a path an axle ran over
template <typename Member>
struct Stretch {
    Member track {};
    int path { 0 };
    double from { 0.0 };
    double to { 0.0 };
};

// the tracks between the places of an axle on two steps that Route() walks through at most
inline constexpr int routeTracksBetween { 3 };

// the stretches an axle ran over on a step, on the tracks of its places and those between: kept in place, as every moving axle takes
// them in every frame
template <typename Member>
class Stretches {
public:
    Stretches() = default;
    Stretches( std::initializer_list<Stretch<Member>> const stretches ) :
        count { stretches.size() } {
        assert( stretches.size() <= capacity );
        std::ranges::copy( stretches, items.begin() );
    }
    void Add( Stretch<Member> const &stretch ) {
        assert( count < capacity );
        items[ count ] = stretch;
        ++count;
    }
    void RemoveLast() {
        assert( count > 0 );
        --count;
    }
    void Clear() {
        count = 0;
    }
    auto begin() const { return items.begin(); }
    auto end() const { return items.begin() + static_cast<std::ptrdiff_t>( count ); }
    std::size_t size() const { return count; }
    bool empty() const { return count == 0; }
    Stretch<Member> const &operator[]( std::size_t const index ) const { return items[ index ]; }

private:
    static constexpr std::size_t capacity { routeTracksBetween + 2 };
    std::array<Stretch<Member>, capacity> items {};
    std::size_t count { 0 };
};

// adds to Route the stretches from the Track, which the axle ran onto from the track From, to the place Next, through Left tracks between
// at most, which together are no longer than Reach; on a switch along whichever path is joined to From, however it is set, the path set
// first. Whether Next was reached so
template <typename Member, typename Layout>
bool RouteOn( Layout const &layout, Stretches<Member> &route, Member const from, Member const track, Place<Member> const &next, int const left,
    double const reach ) {

    if( track == Member {} ) {
        return false;
    }
    if( track == next.track ) {
        auto const entered { JoinedEnd( layout, next.track, next.path, from ) };
        if( entered < 0 ) {
            return false;
        }
        route.Add( { next.track, next.path, EndAlong( layout, next.track, next.path, entered ), next.along } );
        return true;
    }
    if( left == 0 ) {
        return false;
    }
    auto const set { layout.setPath( track ) };
    for( auto const path : { set, 1 - set } ) {
        if( path < 0 || path >= layout.paths( track ) || layout.length( track, path ) > reach ) {
            continue;
        }
        auto const in { JoinedEnd( layout, track, path, from ) };
        if( in < 0 ) {
            continue;
        }
        route.Add( { track, path, EndAlong( layout, track, path, in ), EndAlong( layout, track, path, 1 - in ) } );
        if( RouteOn( layout, route, track, layout.neighbour( track, path, 1 - in ), next, left - 1, reach - layout.length( track, path ) ) ) {
            return true;
        }
        route.RemoveLast();
    }
    return false;
}

// the stretches an axle ran over going from the place Last to the place Next, in order: on one track, on two joined to each other, or on
// those of a few tracks between, as where the axle ran over tracks shorter than its Step. None where they aren't joined so, or where the
// tracks between are longer than the step: the vehicle was moved
template <typename Member, typename Layout>
Stretches<Member> Route( Layout const &layout, Place<Member> const &last, Place<Member> const &next, double const step ) {

    if( last.track == next.track ) {
        return { { next.track, next.path, last.along, next.along } };
    }
    // the fewest tracks between first, out of either end: a way round through short tracks doesn't stand for a join
    Stretches<Member> route;
    for( auto between { 0 }; between <= routeTracksBetween; ++between ) {
        for( auto const end : { 0, 1 } ) {
            route.Clear();
            route.Add( { last.track, last.path, last.along, EndAlong( layout, last.track, last.path, end ) } );
            if( RouteOn( layout, route, last.track, layout.neighbour( last.track, last.path, end ), next, between, step ) ) {
                return route;
            }
        }
    }
    return {};
}

} // namespace rail_clatter
