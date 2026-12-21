/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

namespace physics { class Vehicle; }

// what the cab shows of the genset of a dual-mode vehicle (eu07/maszyna#536): its lamps
namespace genset {

// the lamps of the genset and of the traction selector; all off on a vehicle without a genset
struct indicators {
	bool running{false}; // i-genset:, i-gensetb: the genset runs
	bool starting{false}; // i-gensetstart: the starter turns it
	bool fuel_reserve{false}; // i-gensetfuel: a tenth of its tank or less left
	bool fault{false}; // with i-malfunction:, i-malfunctionb: stopped by a fault (out of fuel)
	bool on_genset{false}; // i-tractiongenset: the traction selector on the genset
	bool on_catenary{false}; // i-tractioncatenary: the traction selector on the catenary
};

indicators shown(physics::Vehicle const &Vehicle);

} // namespace genset
