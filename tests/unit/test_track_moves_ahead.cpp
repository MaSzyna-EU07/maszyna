#include "stdafx.h"
#include "doctest.h"
#include "world/pathmove.h"
#include "vehicle/dynamic/trackmoves.h"

#include <array>
#include <cstdint>
#include <vector>

// physics.parallelupdate: the moves along the tracks which touch the vehicle alone, made ahead of the stage after the movement on
// the threads of the movement: when an axle's move stays on its path (world/pathmove.h, TTrackFollower::StaysOnPath()), and which
// vehicles are left to that stage because a vehicle next to them looks at them in it (vehicle/dynamic/trackmoves.h,
// vehicle_table::move_ahead())

namespace {

// an axle along a path 100 m long, over a track with no events
path_move::axle on_straight( double const Distance = 40.0, double const Direction = 1.0 ) {
    path_move::axle axle;
    axle.track = true;
    axle.segment = true;
    axle.distance = Distance;
    axle.direction = Direction;
    axle.length = 100.0;
    return axle;
}

using track_moves::kind;
constexpr std::uint32_t nowhere { 0xFFFFFFFF };

} // namespace

TEST_CASE("track moves ahead: an axle staying on its path, over a track with no events") {
    auto const axle { on_straight() };
    CHECK( path_move::stays( axle, 10.0 ) );
    CHECK( path_move::stays( axle, -40.0 ) ); // to the very start of the path
    CHECK( path_move::stays( axle, 60.0 ) ); // to its very end
    CHECK( path_move::stays( axle, 0.0 ) );
    CHECK( path_move::leaves( axle, 10.0 ) == false );
}

TEST_CASE("track moves ahead: an axle running off an end of its path leaves it") {
    auto const axle { on_straight() };
    CHECK( path_move::stays( axle, 60.5 ) == false );
    CHECK( path_move::leaves( axle, 60.5 ) );
    CHECK( path_move::stays( axle, -40.5 ) == false );
    CHECK( path_move::leaves( axle, -40.5 ) );
}

TEST_CASE("track moves ahead: an axle set against the path goes the other way along it") {
    auto const axle { on_straight( 40.0, -1.0 ) };
    // forwards along the vehicle is towards the start of the path
    CHECK( path_move::stays( axle, 40.0 ) );
    CHECK( path_move::leaves( axle, 40.5 ) );
    CHECK( path_move::stays( axle, -60.0 ) );
    CHECK( path_move::leaves( axle, -60.5 ) );
    CHECK( path_move::end( 40.0, 15.0, -1.0 ) == 25.0 );
}

TEST_CASE("track moves ahead: the place on the path is the one of TTrackFollower::Move()") {
    // Move() turns the distance by the direction, then adds it to the place: the same arithmetic, bit for bit
    for( double const distance : { 0.1, 12.345678901234, 99.999999999 } ) {
        for( double const move : { 0.0, 1e-9, 0.0333333333, -2.718281828 } ) {
            for( double const direction : { 1.0, -1.0 } ) {
                double turned { move };
                turned *= direction;
                CHECK( path_move::end( distance, move, direction ) == distance + turned );
            }
        }
    }
}

TEST_CASE("track moves ahead: a track with events is left to the stage after the movement, the axle doesn't leave its path") {
    auto axle { on_straight() };
    axle.events = true;
    CHECK( path_move::stays( axle, 10.0 ) == false );
    CHECK( path_move::leaves( axle, 10.0 ) == false );
    // running off the path it still leaves it
    CHECK( path_move::leaves( axle, 70.0 ) );
}

TEST_CASE("track moves ahead: a switch run onto from the points is for the vehicle to look at") {
    auto axle { on_straight() };
    axle.facing_entry = true;
    CHECK( path_move::stays( axle, 10.0 ) == false );
    CHECK( path_move::leaves( axle, 10.0 ) );
    CHECK( path_move::leaves( axle, 0.0 ) );
}

TEST_CASE("track moves ahead: no track or no path, nothing to move ahead and nothing left") {
    path_move::axle axle;
    CHECK( path_move::stays( axle, 1.0 ) == false );
    CHECK( path_move::leaves( axle, 1.0 ) == false );
    axle.track = true; // a track with no path
    CHECK( path_move::stays( axle, 1.0 ) == false );
    CHECK( path_move::leaves( axle, 1.0 ) == false );
}

TEST_CASE("track moves ahead: the vehicles next to one which looks at them are left to the stage after the movement") {
    // a train of five: 0-1-2-3-4, the vehicle 2 off the track (looks at 1 and 3)
    std::vector<std::array<std::uint32_t, 2>> const next { { nowhere, 1 }, { 0, 2 }, { 1, 3 }, { 2, 4 }, { 3, nowhere } };
    auto const neighbours = [ &next ]( std::uint32_t const Index ) { return next[ Index ]; };
    std::vector<std::uint32_t> const members { 0, 1, 2, 3, 4 };
    std::vector<kind> moves { kind::alone, kind::alone, kind::neighbours, kind::alone, kind::alone };
    track_moves::leave_next_to_watchers( members, moves, neighbours );
    CHECK( moves == std::vector<kind> { kind::alone, kind::own, kind::neighbours, kind::own, kind::alone } );
}

TEST_CASE("track moves ahead: what isn't moved ahead stays so, and the order of the members doesn't count") {
    std::vector<std::array<std::uint32_t, 2>> const next { { nowhere, 1 }, { 0, 2 }, { 1, 3 }, { 2, nowhere } };
    auto const neighbours = [ &next ]( std::uint32_t const Index ) { return next[ Index ]; };
    std::vector<kind> const before { kind::neighbours, kind::none, kind::alone, kind::neighbours };
    std::vector<kind> forwards { before };
    track_moves::leave_next_to_watchers( std::vector<std::uint32_t> { 0, 1, 2, 3 }, forwards, neighbours );
    std::vector<kind> backwards { before };
    track_moves::leave_next_to_watchers( std::vector<std::uint32_t> { 3, 2, 1, 0 }, backwards, neighbours );
    CHECK( forwards == std::vector<kind> { kind::neighbours, kind::none, kind::own, kind::neighbours } );
    CHECK( backwards == forwards );
}

TEST_CASE("track moves ahead: only the members of the group are looked at") {
    std::vector<std::array<std::uint32_t, 2>> const next { { nowhere, 1 }, { 0, nowhere }, { nowhere, 3 }, { 2, nowhere } };
    auto const neighbours = [ &next ]( std::uint32_t const Index ) { return next[ Index ]; };
    std::vector<kind> moves { kind::alone, kind::alone, kind::neighbours, kind::alone };
    track_moves::leave_next_to_watchers( std::vector<std::uint32_t> { 0, 1 }, moves, neighbours );
    CHECK( moves == std::vector<kind> { kind::alone, kind::alone, kind::neighbours, kind::alone } );
}
