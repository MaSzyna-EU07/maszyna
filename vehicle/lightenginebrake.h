/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include "vehicle/brakecharge.h"

// the AI brakes a light engine with the independent brake of the vehicle it drives from (TController::IncBrake()), and a
// train with the train brake. the independent brake acts on its own vehicle alone: in a consist of several powered
// vehicles coupled by control (two EU07 in multiple, the two halves of an ET40) it left all but the occupied one
// unbraked, and the pair ran past a signal at stop slowing at half the rate of one EU07 (eu07/maszyna#733). only a
// vehicle with induction motors spreads its braking over the vehicles coupled to it by control
// (TDynamicObject::distributeInductionBraking(), physics::ConsistBrakeBlending); any other such consist is braked with
// the train brake, once that acts
namespace light_engine_brake {

// what a coupler of a vehicle of the consist has on its other side
struct Neighbour {
	bool present{false}; // a vehicle is coupled there
	bool control{false}; // by the control coupling
	bool powered{false}; // a powered vehicle (Power > 1)
};

// whether the consist stays a light engine on this side of one of its vehicles: nothing is coupled there, or a powered
// vehicle by the control coupling. anything else makes it a train
constexpr bool LightEngineSide(Neighbour const &Side)
{
	return false == Side.present || (Side.control && Side.powered);
}

// whether the train brake of a vehicle acts: its distributor applies only once the pipe drops below its control reservoir
// (Controlreservoir [bar]), which a vehicle started cold fills well after the pipe and the auxiliary reservoir: an EU07
// moves off with it at 3.0-3.5 bar and the pipe at 5, and a service application doesn't brake it at all. Working: the
// pressure the pipe is charged to [bar]
constexpr bool TrainBrakeActs(double const Controlreservoir, double const Working)
{
	return Controlreservoir >= Working - brake_charge::margin;
}

// whether a light engine of several powered vehicles coupled by control is braked with the independent brake of the
// occupied one: when that vehicle spreads its braking over the others (Blended), or while the train brake doesn't act
// on all of them yet (Trainbrakeacts false), as the independent brake of one vehicle still beats no brake at all
constexpr bool IndependentBrake(bool const Blended, bool const Trainbrakeacts)
{
	return Blended || false == Trainbrakeacts;
}

} // namespace light_engine_brake
