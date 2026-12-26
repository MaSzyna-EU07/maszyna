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

// the compartment lights get two requests: on (CompartmentLights.is_enabled) and off (is_disabled), and the off one
// wins. each command of the cab withdraws the request of the other: a two-state compartmentlights_sw: holds one of
// them, and the push buttons withdraw only their own when they're released, but the other one may come from the AI,
// which leaves its request behind for the player taking over, or from a cab with none of these controls (the keyboard
// toggle, ctrl+;, is all there is).
namespace compartment_lights_switch {

// the command for the lights on (State) or off
inline void request(physics::Vehicle &Vehicle, bool const State) {
	Vehicle.CompartmentLightsSwitch(State);
	Vehicle.CompartmentLightsSwitchOff(false == State);
}

} // namespace compartment_lights_switch
