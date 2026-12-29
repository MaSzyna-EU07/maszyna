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

// the selector of the pantographs of a cab (pantselect_sw:): each of its places is a setup of the two pantographs, seen from
// the cab. a cab without one works the valve of each pantograph with its own switch or cock
namespace pantograph_selector {

// the valves of the pantographs of the vehicle set as the selector of the cab at the end Cab stands
inline void set_valves(physics::Vehicle &Vehicle, VehicleEnd const Cab) {
	using enum VehicleEnd;
	using operation_t::enable;
	using operation_t::disable;

	auto const &presets{Vehicle.pantographCircuit.presets.first};
	auto const &selection{Vehicle.pantographCircuit.presets.second[Cab]};

	auto const preset{presets[selection] - '0'};
	auto const swapends{Cab != front};
	// check desired states for both pantographs; value: whether the pantograph should be raised
	auto const frontstate{preset & (swapends ? 2 : 1)};
	auto const rearstate{preset & (swapends ? 1 : 2)};
	Vehicle.OperatePantographValve(front, frontstate ? enable : disable);
	Vehicle.OperatePantographValve(rear, rearstate ? enable : disable);
}

// the switch of the selected pantographs (pantselected_sw:) pressed: the selector may not have been moved since the cab was
// entered, so the valves are set by it. a cab without a selector leaves them to the switches and the cocks of the pantographs,
// and one with pantvalves_sw: sets them by that
inline void selected_switch_pressed(physics::Vehicle &Vehicle, VehicleEnd const Cab, bool const Hasselector, bool const Hasvalvesswitch) {
	if (Hasselector && false == Hasvalvesswitch) {
		set_valves(Vehicle, Cab);
	}
}

} // namespace pantograph_selector
