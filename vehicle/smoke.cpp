/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "vehicle/smoke.h"

#include "physics/vehicle.h"

namespace smoke {

namespace {

// how hard the engine works, scaling the spawn rate of the source
double engine_load(physics::Vehicle const &Physics) {
	if (Physics.Genset.fitted()) {
		// the genset of a dual-mode vehicle: the more of its power it gives, the more smoke
		return Physics.Genset.smoke_load();
	}
	if (Physics.diesel.spinningUp) {
		// starting up, it puffs harder the faster it turns
		return ((Physics.enrot / 4) * 0.01);
	}
	// up to the revolutions of the last position, or those its drive rates a diesel-electric's engine at: those of the
	// last position too, unless its main circuit sets them itself
	auto const maxRpm{Physics.EngineType == TEngineType::DieselElectric ? Physics.EngineMaxRPM() : Physics.DElist[Physics.MainCtrlPosNo].RPM};
	auto const rpmrise{(maxRpm - Physics.enrot) / 60};
	if (Physics.DirAbsolute == 0 || Physics.Im == 0) {
		// idling: speeding up to the revolutions of the master controller
		return ((rpmrise * 0.02) * (Physics.EnginePower * 0.005));
	}
	// under load: the more current the traction motors draw, the more smoke
	return ((rpmrise * (std::sqrt(Physics.Im) * 0.01) * 0.02) * (Physics.EnginePower * 0.005));
}

} // namespace

float vehicle_spawn_count(physics::Vehicle const &Physics, bool const Ontracks, spawn_rate const &Rate, double const Timedelta) {
	if (false == Ontracks || Physics.diesel.firingCountdown > 0.0 || (Physics.Genset.fitted() && false == Physics.Genset.is_active)) {
		return 0.f;
	}
	// the steady rate of the source, the way a source of the scenery spawns...
	auto const steady{std::min<float>(static_cast<float>(Rate.pending + (Rate.rate * Timedelta * Rate.fidelity)), Rate.limit)};
	// ...and on top of it the share of the engine
	return std::min<float>(static_cast<float>(steady + (Rate.rate * Timedelta * Rate.fidelity * engine_load(Physics))), Rate.limit);
}

} // namespace smoke
