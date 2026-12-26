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
#include <cstdint>
#include <vector>

// physics.parallelupdate: which moves along the tracks of the stage after the movement are made ahead of it, on the threads of the
// movement (vehicle_table::move_ahead(), TDynamicObject::trackMoveAhead())

namespace track_moves {

// what the move of a vehicle along the tracks in the stage after the movement touches
enum class Kind : std::uint8_t {
    still, // no move along the tracks
    alone, // the vehicle alone: its axles stay on their paths, over tracks with no events (TTrackFollower::StaysOnPath())
    own, // the vehicle and the scenery (events, tracks, switches), not the vehicles next to it
    neighbours, // the vehicles next to it too: an axle running onto the next track may come onto a switch from its points and
                // watch for forked running, which looks at the coupled vehicle
    derailing // off the track, settling on the ground or leaving the track: its move_off_track() pushes and pulls the vehicles
              // next to it and can pull them off the rails, and those then pull theirs, along the whole train
};

// the stage after the movement goes one vehicle after another; a vehicle of the Members whose part of it looks at the vehicles
// next to it would see them moved ahead where it would see them unmoved. so:
// - with a vehicle derailing among the Members (a group: the vehicles coupled or next to each other), none of them is moved
//   ahead: the vehicles it pulls off the rails look at the vehicles next to them in their turn, and so on along the train;
// - else the vehicles next to (Neighbours( index ), indices into Moves) a vehicle which looks at them (neighbours) which would be
//   moved ahead (alone) are left to that stage (own).
// the order of the Members doesn't count
template <typename Next>
void LeaveNextToWatchers( std::vector<std::uint32_t> const &Members, std::vector<Kind> &Moves, Next const &Neighbours ) {
    auto const derailing { std::ranges::any_of( Members, [ &Moves ]( std::uint32_t const Index ) {
        return Moves[ Index ] == Kind::derailing; } ) };
    for( auto const index : Members ) {
        if( derailing && ( Moves[ index ] == Kind::alone ) ) {
            Moves[ index ] = Kind::own;
        }
        if( derailing || ( Moves[ index ] != Kind::neighbours ) ) {
            continue;
        }
        for( auto const other : Neighbours( index ) ) {
            if( ( other < Moves.size() ) && ( Moves[ other ] == Kind::alone ) ) {
                Moves[ other ] = Kind::own;
            }
        }
    }
}

} // namespace track_moves
