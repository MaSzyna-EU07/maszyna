/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "vehicle/multipletraction.h"
#include "physics/vehicle.h"

namespace {

// calls the Function for the Controlled vehicle and for each one coupled with it by the control cable, telling whether the high
// voltage line goes all the way there
template <typename Vehicle_, typename Function_>
void for_each_controlled(Vehicle_ &Controlled, Function_ const Function) {
	Function(Controlled, true);
	for (auto const side : VehicleEnds) {
		auto end{side};
		auto line{true};
		auto const *coupler{&Controlled.Couplers[end]};
		while (coupler->Connected != nullptr && coupler->CouplingFlag.HasAll(Coupling::control)) {
			line = line && coupler->CouplingFlag.HasAll(Coupling::highVoltage);
			Vehicle_ &vehicle{*coupler->Connected};
			Function(vehicle, line);
			end = Opposite(coupler->ConnectedEnd());
			coupler = &vehicle.Couplers[end];
		}
	}
}

bool can_run(physics::genset_device const &Genset) {
	return Genset.fitted() && Genset.has_fuel() && Genset.fault == physics::genset_device::fault_t::none;
}

} // namespace

namespace multiple_traction {

bool runs_on_genset(physics::Vehicle const &Controlled) {
	auto all{true};
	for_each_controlled(Controlled, [&all, &Controlled](physics::Vehicle const &Vehicle, bool const Line) {
		if (Vehicle.Power <= 0.01 || Vehicle.EnginePowerSource.SourceType != TPowerSource::CurrentCollector) {
			return;
		}
		auto const fedbyline{Line && Controlled.Genset.voltage_nominal > Vehicle.EnginePowerSource.CollectorParameters.MinV};
		all = all && (Vehicle.Genset.fitted() ? can_run(Vehicle.Genset) : fedbyline);
	});
	return all && can_run(Controlled.Genset);
}

bool drives_wait_for_zero(physics::Vehicle &Controlled) {
	auto wait{false};
	for_each_controlled(Controlled, [&wait](physics::Vehicle &Vehicle, bool) {
		if (Vehicle.ShuntDriveOn()) {
			Vehicle.MaxCurrentSwitch(false, range_t::local);
		}
		// one with no power in its main circuit doesn't take the zero, and isn't to hold the others back
		wait = wait || (Vehicle.tractionCut.WaitsForZero(Vehicle.Vel) && Vehicle.MainCircuitPowered());
	});
	return wait;
}

} // namespace multiple_traction
