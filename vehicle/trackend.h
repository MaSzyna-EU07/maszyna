/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

// the end of the railway track the AI's speed table ends with, as a place to stop at
// (TController::tableUpdateTrackEnd)
namespace track_end {

// the acceleration [m/s2] that brings a train running at Velocity [km/h] to a stop at the end of the track,
// Distance [m] ahead of its head. a standing train needs none: 0
inline double stop_acceleration( double const Velocity, double const Distance ) {
    return -1.0 * Velocity * Velocity / ( 25.92 * Distance );
}

// whether the end of the track becomes the place the train is to stop at: it asks for no more acceleration
// (Stopacceleration) than the positions of the table before it (Acceleration [m/s2]). a standing train, with
// nothing before it asking for anything, takes it as well. it didn't, with a comparison which held only when
// moving: the last track, which imposes no speed, then became the target, at its beginning and with no speed, and
// a train standing within fMaxProximityDist of that beginning took no power for good (a derailer 4 m long opened
// in front of a train standing before it, the end of the track some 200 m on)
inline bool is_target( double const Stopacceleration, double const Acceleration ) {
    return Stopacceleration <= Acceleration;
}

} // namespace track_end
