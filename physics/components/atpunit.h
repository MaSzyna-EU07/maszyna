/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// a unit of the automatic train protection on board (physics/components/atp.h): what it gets of the vehicle each step and what
// it asks of it

#pragma once

#include "physics/atp.h"

namespace physics
{

// what a unit asks of the vehicle while it protects the train
struct AtpDemand
{
	bool emergencyBrake{false}; // the brake pipe vented, as the alerter does
	bool serviceBrake{false}; // a full service application of the train brake
	bool tractionCutOff{false}; // no traction force
	// the order of a track condition to a vehicle whose train interface carries it out: a powerless section
	bool lowerPantographs{false};
};

// what the vehicle tells the units each step
struct AtpInputs
{
	double velocity{0.0}; // [km/h]
	bool powered{false}; // the low voltage the equipment runs on is there
	int cab{0}; // the cab driven from: 1, -1, 0 for none
	double moved{0.0}; // [m] in the step, positive the way the cab driven from faces
	double brakePipe{0.0}; // [bar] the pressure of the brake pipe
	// a person drives from the cab of this vehicle and works its DMI. the ETCS on standby holds the train only then: not when the
	// AI drives, which doesn't work the DMI, nor in the far cab of a unit, which takes the activation of the cab driven from
	bool personDriving{false};
};

// a system of the train protection on board
class AtpUnit
{
  public:
	virtual ~AtpUnit() = default;
	virtual AtpSystem System() const = 0;
	// a point of the system run over. returns: true if the unit acts on it
	virtual bool Read(AtpTelegram const &Telegram) = 0;
	// a step of the simulation
	virtual AtpDemand Update(AtpInputs const &Inputs, double const dt) = 0;

  protected:
	AtpUnit() = default;
	AtpUnit(AtpUnit const &) = default;
	AtpUnit &operator=(AtpUnit const &) = default;
};

} // namespace physics
