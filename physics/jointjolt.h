/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

// the jolt of an axle over a rail joint of a damaged track (a damage flag in the .scn, a derailer set by an event, a
// track made on a derailment), see TDynamicObject::applyJointJolt(). a crude bump: down on the even axles, back up on
// the odd ones. the figures are those of 26.05.1, the order of the operations kept, so they come out the same to the bit
namespace joint_jolt {

// the strength of the jolt [m/s2]: the headroom Vmax - (Vel + 0.32 Vmax), times 0.05 and a quarter of the damage
// flag. Vmax and Velocity in km/h, Velocity the modulus of the speed.
// it has no lower limit: above 68% of the top speed the headroom, and with it the jolt, goes below zero and grows with
// the speed. that is how 26.05.1 had it (restored in #412, its clamps had 0 in place of the value); a lower limit
// would change the ride on damaged track at speed, so it waits for a decision of its own
double strength(double Vmax, double Velocity, int Damage);

// what the jolt adds to the accelerations of the vehicle [m/s2]
struct shake {
	double vertical{0.0};
	double horizontal{0.0}; // along and across alike, see physics::Vehicle::ShakeHorizontally()
};

// on a plain track: up and down only, at most 4. capped from above only, as the strength is
shake on_plain_track(double Strength);
// on a switch: at most 2 up and down, and at most 1 sideways, to the one side on the odd axles (counted from 0) and
// to the other on the even ones
shake on_switch(double Strength, int Axle);

} // namespace joint_jolt
