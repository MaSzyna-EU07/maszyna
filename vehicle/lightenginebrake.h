/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

// the AI brakes a light engine with the independent brake of the vehicle it drives from (TController::IncBrake()), and a
// train with the train brake. the independent brake acts on its own vehicle alone: in a consist of several powered
// vehicles coupled by control (two EU07 in multiple) it left all but the occupied one unbraked, and the pair ran past a
// signal at stop slowing at half the rate of one EU07 (eu07/maszyna#733). only a vehicle with induction motors spreads
// its braking over the vehicles coupled to it by control (TDynamicObject::distributeInductionBraking(),
// physics::ConsistBrakeBlending), so only behind one of those is such a consist still a light engine
namespace light_engine_brake {

// what a coupler of a vehicle of the consist has on its other side
struct neighbour {
	bool present{false}; // a vehicle is coupled there
	bool control{false}; // by the control coupling
	bool powered{false}; // a powered vehicle (Power > 1)
};

// whether the brake of the light engine reaches the vehicle on this side of a vehicle of the consist, or there is none.
// Blended: the occupied vehicle spreads its braking over the vehicles coupled to it by control
constexpr bool reaches(neighbour const &Side, bool const Blended)
{
	return false == Side.present || (Blended && Side.control && Side.powered);
}

} // namespace light_engine_brake
