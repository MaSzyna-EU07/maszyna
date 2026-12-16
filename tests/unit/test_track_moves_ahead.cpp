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
path_move::Axle onStraight( double const Distance = 40.0, double const Direction = 1.0 ) {
    path_move::Axle axle;
    axle.track = true;
    axle.segment = true;
    axle.distance = Distance;
    axle.direction = Direction;
    axle.length = 100.0;
    return axle;
}

using track_moves::Kind;
constexpr std::uint32_t nowhere { 0xFFFFFFFF };

} // namespace

TEST_CASE("track moves ahead: an axle staying on its path, over a track with no events") {
    auto const axle { onStraight() };
    CHECK( path_move::Stays( axle, 10.0 ) );
    CHECK( path_move::Stays( axle, -40.0 ) ); // to the very start of the path
    CHECK( path_move::Stays( axle, 60.0 ) ); // to its very end
    CHECK( path_move::Stays( axle, 0.0 ) );
    CHECK( path_move::Leaves( axle, 10.0 ) == false );
}

TEST_CASE("track moves ahead: an axle running off an end of its path leaves it") {
    auto const axle { onStraight() };
    CHECK( path_move::Stays( axle, 60.5 ) == false );
    CHECK( path_move::Leaves( axle, 60.5 ) );
    CHECK( path_move::Stays( axle, -40.5 ) == false );
    CHECK( path_move::Leaves( axle, -40.5 ) );
}

TEST_CASE("track moves ahead: an axle set against the path goes the other way along it") {
    auto const axle { onStraight( 40.0, -1.0 ) };
    // forwards along the vehicle is towards the start of the path
    CHECK( path_move::Stays( axle, 40.0 ) );
    CHECK( path_move::Leaves( axle, 40.5 ) );
    CHECK( path_move::Stays( axle, -60.0 ) );
    CHECK( path_move::Leaves( axle, -60.5 ) );
    CHECK( path_move::End( 40.0, 15.0, -1.0 ) == 25.0 );
}

TEST_CASE("track moves ahead: the place on the path is the one of TTrackFollower::Move()") {
    // Move() turns the distance by the direction, then adds it to the place: the same arithmetic, bit for bit
    for( double const distance : { 0.1, 12.345678901234, 99.999999999 } ) {
        for( double const move : { 0.0, 1e-9, 0.0333333333, -2.718281828 } ) {
            for( double const direction : { 1.0, -1.0 } ) {
                double turned { move };
                turned *= direction;
                CHECK( path_move::End( distance, move, direction ) == distance + turned );
            }
        }
    }
}

TEST_CASE("track moves ahead: a track with events is left to the stage after the movement, the axle doesn't leave its path") {
    auto axle { onStraight() };
    axle.events = true;
    CHECK( path_move::Stays( axle, 10.0 ) == false );
    CHECK( path_move::Leaves( axle, 10.0 ) == false );
    // running off the path it still leaves it
    CHECK( path_move::Leaves( axle, 70.0 ) );
}

TEST_CASE("track moves ahead: a switch run onto from the points is for the vehicle to look at") {
    auto axle { onStraight() };
    axle.facingEntry = true;
    CHECK( path_move::Stays( axle, 10.0 ) == false );
    CHECK( path_move::Leaves( axle, 10.0 ) );
    CHECK( path_move::Leaves( axle, 0.0 ) );
}

TEST_CASE("track moves ahead: no track or no path, nothing to move ahead and nothing left") {
    path_move::Axle axle;
    CHECK( path_move::Stays( axle, 1.0 ) == false );
    CHECK( path_move::Leaves( axle, 1.0 ) == false );
    axle.track = true; // a track with no path
    CHECK( path_move::Stays( axle, 1.0 ) == false );
    CHECK( path_move::Leaves( axle, 1.0 ) == false );
}

TEST_CASE("track moves ahead: the vehicles next to one which looks at them are left to the stage after the movement") {
    // a train of five: 0-1-2-3-4, the vehicle 2 watching for forked running (looks at 1 and 3)
    std::vector<std::array<std::uint32_t, 2>> const next { { nowhere, 1 }, { 0, 2 }, { 1, 3 }, { 2, 4 }, { 3, nowhere } };
    auto const neighbours = [ &next ]( std::uint32_t const Index ) { return next[ Index ]; };
    std::vector<std::uint32_t> const members { 0, 1, 2, 3, 4 };
    std::vector<Kind> moves { Kind::alone, Kind::alone, Kind::neighbours, Kind::alone, Kind::alone };
    track_moves::LeaveNextToWatchers( members, moves, neighbours );
    CHECK( moves == std::vector<Kind> { Kind::alone, Kind::own, Kind::neighbours, Kind::own, Kind::alone } );
}

TEST_CASE("track moves ahead: a vehicle derailing leaves its whole group to the stage after the movement") {
    // a train A-B-C (0-1-2) in the order of the table, A off the track: A's move_off_track() can pull B off the rails, and B's
    // then looks at C, which so mustn't be moved ahead either (C two vehicles away from A)
    std::vector<std::array<std::uint32_t, 2>> const next { { nowhere, 1 }, { 0, 2 }, { 1, nowhere } };
    auto const neighbours = [ &next ]( std::uint32_t const Index ) { return next[ Index ]; };
    std::vector<Kind> moves { Kind::derailing, Kind::alone, Kind::alone };
    track_moves::LeaveNextToWatchers( std::vector<std::uint32_t> { 0, 1, 2 }, moves, neighbours );
    CHECK( moves == std::vector<Kind> { Kind::derailing, Kind::own, Kind::own } );
}

TEST_CASE("track moves ahead: a vehicle derailing anywhere in the group, in any order of the members") {
    // a train of five, the last one settling on the ground: the first one, four vehicles away, isn't moved ahead
    std::vector<std::array<std::uint32_t, 2>> const next { { nowhere, 1 }, { 0, 2 }, { 1, 3 }, { 2, 4 }, { 3, nowhere } };
    auto const neighbours = [ &next ]( std::uint32_t const Index ) { return next[ Index ]; };
    std::vector<Kind> const before { Kind::alone, Kind::still, Kind::alone, Kind::neighbours, Kind::derailing };
    std::vector<Kind> forwards { before };
    track_moves::LeaveNextToWatchers( std::vector<std::uint32_t> { 0, 1, 2, 3, 4 }, forwards, neighbours );
    std::vector<Kind> backwards { before };
    track_moves::LeaveNextToWatchers( std::vector<std::uint32_t> { 4, 3, 2, 1, 0 }, backwards, neighbours );
    CHECK( forwards == std::vector<Kind> { Kind::own, Kind::still, Kind::own, Kind::neighbours, Kind::derailing } );
    CHECK( backwards == forwards );
}

TEST_CASE("track moves ahead: a vehicle derailing in another group doesn't count") {
    std::vector<std::array<std::uint32_t, 2>> const next { { nowhere, 1 }, { 0, nowhere }, { nowhere, 3 }, { 2, nowhere } };
    auto const neighbours = [ &next ]( std::uint32_t const Index ) { return next[ Index ]; };
    std::vector<Kind> moves { Kind::alone, Kind::alone, Kind::derailing, Kind::alone };
    track_moves::LeaveNextToWatchers( std::vector<std::uint32_t> { 0, 1 }, moves, neighbours );
    CHECK( moves == std::vector<Kind> { Kind::alone, Kind::alone, Kind::derailing, Kind::alone } );
}

TEST_CASE("track moves ahead: what isn't moved ahead stays so, and the order of the members doesn't count") {
    std::vector<std::array<std::uint32_t, 2>> const next { { nowhere, 1 }, { 0, 2 }, { 1, 3 }, { 2, nowhere } };
    auto const neighbours = [ &next ]( std::uint32_t const Index ) { return next[ Index ]; };
    std::vector<Kind> const before { Kind::neighbours, Kind::still, Kind::alone, Kind::neighbours };
    std::vector<Kind> forwards { before };
    track_moves::LeaveNextToWatchers( std::vector<std::uint32_t> { 0, 1, 2, 3 }, forwards, neighbours );
    std::vector<Kind> backwards { before };
    track_moves::LeaveNextToWatchers( std::vector<std::uint32_t> { 3, 2, 1, 0 }, backwards, neighbours );
    CHECK( forwards == std::vector<Kind> { Kind::neighbours, Kind::still, Kind::own, Kind::neighbours } );
    CHECK( backwards == forwards );
}

TEST_CASE("track moves ahead: only the members of the group are looked at") {
    std::vector<std::array<std::uint32_t, 2>> const next { { nowhere, 1 }, { 0, nowhere }, { nowhere, 3 }, { 2, nowhere } };
    auto const neighbours = [ &next ]( std::uint32_t const Index ) { return next[ Index ]; };
    std::vector<Kind> moves { Kind::alone, Kind::alone, Kind::neighbours, Kind::alone };
    track_moves::LeaveNextToWatchers( std::vector<std::uint32_t> { 0, 1 }, moves, neighbours );
    CHECK( moves == std::vector<Kind> { Kind::alone, Kind::alone, Kind::neighbours, Kind::alone } );
}
