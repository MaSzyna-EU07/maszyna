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

// the lights of the instruments, i-instrumentlight*: in the .mmd. The kind of them (TTrain::InstrumentLightType) tells what they are
// switched on with: 3 (i-instrumentlight_a:) with the activation of the cab, 4 (i-instrumentlight_l:) with the external lights,
// the others with their own switch
namespace instrument_light {

// whether the lights are switched on, with Switch the state of their own switch
inline bool IsSwitchedOn(int const Type, physics::Vehicle const &Occupied, bool const Switch)
{
	switch (Type)
	{
	case 3:
		return Occupied.IsCabMaster();
	case 4:
		return Occupied.LitLights()[VehicleEnd::front] != 0 || Occupied.LitLights()[VehicleEnd::rear] != 0;
	default:
		return Switch;
	}
}

} // namespace instrument_light
