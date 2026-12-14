/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

// the move of an axle along its path by TTrackFollower::Move(), told apart without the track (physics.parallelupdate: the moves
// along the tracks which touch the vehicle alone, made ahead on the threads of the movement, TTrackFollower::StaysOnPath())

namespace path_move {

// the place along its path Move() gives an axle at Distance on it after a move by Move, the axle set along the path (Direction 1)
// or against it (-1)
[[nodiscard]] inline double End( double const Distance, double const Move, double const Direction ) {
    return Distance + Move * Direction;
}

// the place along the path is on the path of the Length: neither of the two tests of Move() of running off it
[[nodiscard]] inline bool OnPath( double const Distance, double const Length ) {
    return ( false == ( Distance < 0 ) ) && ( false == ( Distance > Length ) );
}

// what of the axle and its track the move looks at
struct Axle {
    bool track { false }; // the axle is on a track
    bool segment { false }; // the track has its path
    bool facingEntry { false }; // a switch it ran onto from the points, for its vehicle to look at (TakeFacingEntry())
    bool events { false }; // the track has events (TTrack::has_events())
    double distance { 0.0 }; // the place along the path
    double direction { 1.0 }; // along the path (1) or against it (-1)
    double length { 0.0 }; // of the path
};

// the move by Move keeps the axle on its path, over a track with no events, with no switch to look at: it changes nothing but the
// axle then
[[nodiscard]] inline bool Stays( Axle const &State, double const Move ) {
    if( ( false == State.track ) || ( false == State.segment ) || State.facingEntry || State.events ) {
        return false;
    }
    return OnPath( End( State.distance, Move, State.direction ), State.length );
}

// the move by Move takes the axle off its path, onto the next track, or there is a switch it ran onto from the points to look at
[[nodiscard]] inline bool Leaves( Axle const &State, double const Move ) {
    if( false == State.track ) {
        return false;
    }
    if( State.facingEntry ) {
        return true;
    }
    if( false == State.segment ) {
        return false;
    }
    return ( false == OnPath( End( State.distance, Move, State.direction ), State.length ) );
}

} // namespace path_move
