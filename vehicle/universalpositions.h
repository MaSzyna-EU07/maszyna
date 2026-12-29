/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include "physics/vehicle.h"

// the positions of the universal controller (EIMCtrlType 3, the rows of its UCList) the AI goes to. it stays out of the emergency
// brake one (UniCtrlEmergency); a vehicle without it has all the rows to choose from
namespace universalpositions {

// the full service braking
int FullBrake(physics::Vehicle const &Occupied);

// where the drive of a diesel railcar goes down
int PowerDown(physics::Vehicle const &Controlling);

// where it goes down fast, one position lower
int PowerDownFast(physics::Vehicle const &Controlling);

// where it stays as it is
int PowerHold(physics::Vehicle const &Controlling);

// where the power of a diesel-electric goes down and where it stays
struct Settling
{
	int keep{0};
	int down{0};
};
Settling PowerSettling(physics::Vehicle const &Controlling);

// the position the AI leaves the controller of any vehicle at with the power off: 0, but for a vehicle with the emergency brake
// position, whose row 0 it is
int PowerOff(physics::Vehicle const &Controlling);

// takes the controller down to that position, notch by notch; the braking ones under it stay as they are
void SwitchPowerOff(physics::Vehicle &Controlling);

// takes the controller down by Amount (see DecMainCtrl()), not under that position; false when it does nothing
bool StepDown(physics::Vehicle &Controlling, int Amount);

} // namespace universalpositions
