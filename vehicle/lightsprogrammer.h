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

#include <optional>

// the lights the light preset selector (programmer) of the occupied cab gives one vehicle of the consist
namespace lights_programmer {

// the lights for the vehicle's two ends, in the terms of TDynamicObject::RaLightsSet(): head is the end
// towards the head of the consist (TDynamicObject::Prev()), rear the end towards its tail (Next())
struct consist_lights {
	int head;
	int rear;
};

// Cablights: the selector's lights for the occupied cab's front and back (Lights[VehicleEnd::front / VehicleEnd::rear]).
// Cabfacinghead: the occupied cab faces the head of the consist.
// Direction: the vehicle's iDirection, 1 when its VehicleEnd::front is towards the head of the consist.
// Coupled: whether another vehicle is coupled at the vehicle's VehicleEnd::front / VehicleEnd::rear; an end with a coupled
// vehicle stays dark
inline consist_lights vehicle_lights(ByEnd<int> const &Cablights, bool const Cabfacinghead, int const Direction, ByEnd<bool> const &Coupled) {
	using enum VehicleEnd;
	auto const headlights{Cablights[Cabfacinghead ? front : rear]};
	auto const rearlights{Cablights[Cabfacinghead ? rear : front]};
	// the head lights go to the vehicle's end towards the head of the consist whichever way the cab faces,
	// so the coupling which keeps them dark is the one at that same end (eu07/maszyna#395)
	auto const headend{Direction > 0 ? front : rear};
	auto const rearend{Direction > 0 ? rear : front};
	return {Coupled[headend] ? 0 : headlights, Coupled[rearend] ? 0 : rearlights};
}

// which ends of the vehicle have their lamps switched off by the dimmer of the driver.
// Current: as they are. Dimmeroff: the dimmer in its off position.
// Cabend: the end of the active cab, whose lamps the dimmer works; the other end gives up what the dimmer did to it when the driver
// was there, or its red markers would stay dark. with no active cab both stay as they are
inline ByEnd<bool> ends_off(ByEnd<bool> const &Current, bool const Dimmeroff, std::optional<VehicleEnd> const Cabend) {
	using enum VehicleEnd;
	if (false == Cabend.has_value())
		return Current;
	return {Dimmeroff && *Cabend == front, Dimmeroff && *Cabend == rear};
}

} // namespace lights_programmer
