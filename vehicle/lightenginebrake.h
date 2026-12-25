/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include "physics/vehicletypes.h"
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

// what the distributor of a vehicle of the consist has to brake with
struct Distributor {
	double reservoir{0.0}; // its control reservoir, or the auxiliary one of a valve without (TBrake::GetCRP()) [bar]
	bool control{true}; // it has a control reservoir (TBrake::HasControlReservoir())
	bool applied{false}; // it's applied, the brake on or in lap (b_hld)
};

// whether the train brake of a vehicle acts: its distributor applies only once the pipe drops below its control reservoir,
// which a vehicle started cold fills well after the pipe and the auxiliary reservoir: an EU07 moves off with it at
// 3.0-3.5 bar and the pipe at 5, and a service application doesn't brake it at all. a Westinghouse valve (TWest, of the
// EU04 and ET21) has no control reservoir and goes by the auxiliary one, which fills the cylinders and follows the pipe
// down as the brake applies: low, it doesn't act only while it isn't applied. Working: the pressure the pipe is charged
// to [bar]
constexpr bool TrainBrakeActs(Distributor const &Valve, double const Working)
{
	return Valve.reservoir >= Working - brake_charge::margin || (false == Valve.control && Valve.applied);
}

// whether a light engine of several powered vehicles coupled by control is braked with the independent brake of the
// occupied one: when that vehicle spreads its braking over the others (Blended), or while the train brake doesn't act
// on all of them yet (Trainbrakeacts false), as the independent brake of one vehicle still beats no brake at all
constexpr bool IndependentBrake(bool const Blended, bool const Trainbrakeacts)
{
	return Blended || false == Trainbrakeacts;
}

// whether the independent brake of a vehicle brakes it at all: a hydraulic one does by itself, any other through its
// valve (LocBrakeHandle of the .fiz). without the valve its handle moves and nothing more comes of it
constexpr bool IndependentBrakeActs(TLocalBrake const Kind, TBrakeHandle const Valve)
{
	return Kind == TLocalBrake::HydraulicBrake || Valve != TBrakeHandle::NoHandle;
}

// whether the AI brakes with the independent brake of the vehicle it drives from instead of the train brake: as a light
// engine (Lightengine), unless the pneumatic brake is asked for (Pneumaticforced), with an independent brake which acts
// (Acts) or the braking part of a controller of induction motors (Inductioncontroller), which is no brake of its own
constexpr bool TakesIndependentBrake(bool const Lightengine, bool const Pneumaticforced, bool const Inductioncontroller, bool const Acts)
{
	return Lightengine && false == Pneumaticforced && (Inductioncontroller || Acts);
}

} // namespace light_engine_brake
