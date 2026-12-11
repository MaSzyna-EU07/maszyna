/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <cstdint>
#include <vector>

// physics.parallelupdate: which moves along the tracks of the stage after the movement are made ahead of it, on the threads of the
// movement (vehicle_table::move_ahead(), TDynamicObject::TrackMoveAhead())

namespace track_moves {

// what the move of a vehicle along the tracks in the stage after the movement touches
enum class kind : std::uint8_t {
    none, // no move along the tracks
    alone, // the vehicle alone: its axles stay on their paths, over tracks with no events (TTrackFollower::StaysOnPath())
    own, // the vehicle and the scenery (events, tracks, switches), not the vehicles next to it
    neighbours // the vehicles next to it too: off the track it pushes and pulls them, an axle running onto the next track may
               // come onto a switch from its points and watch for forked running, which looks at the coupled vehicle
};

// the stage after the movement goes one vehicle after another; a vehicle of the Members whose part of it looks at the vehicles
// next to it (Next( index ), indices into Moves) would see them moved ahead where it would see them unmoved: so those of them
// which would be moved ahead (alone) are left to that stage (own). the order of the Members doesn't count
template <typename Next>
void leave_next_to_watchers( std::vector<std::uint32_t> const &Members, std::vector<kind> &Moves, Next const &Neighbours ) {
    for( auto const index : Members ) {
        if( Moves[ index ] != kind::neighbours ) {
            continue;
        }
        for( auto const other : Neighbours( index ) ) {
            if( ( other < Moves.size() ) && ( Moves[ other ] == kind::alone ) ) {
                Moves[ other ] = kind::own;
            }
        }
    }
}

} // namespace track_moves
