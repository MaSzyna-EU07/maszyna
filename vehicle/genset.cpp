/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "vehicle/genset.h"

#include "physics/vehicle.h"

namespace genset {

indicators shown(physics::Vehicle const &Vehicle) {
	auto const &genset{Vehicle.Genset};
	if (false == genset.fitted()) {
		return {};
	}
	return {
	    .running = genset.is_active,
	    .starting = genset.is_cranking,
	    .fuel_reserve = genset.fuel_reserve(),
	    .fault = genset.fault != physics::genset_device::fault_t::none,
	    .on_genset = Vehicle.GensetSelected(),
	    .on_catenary = false == Vehicle.GensetSelected(),
	};
}

} // namespace genset
