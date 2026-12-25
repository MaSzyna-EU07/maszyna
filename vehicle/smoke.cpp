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
#include "physics/components/drive.h"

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
	// up to the revolutions its drive rates the smoke against
	auto const maxRpm{Physics.Drive().SmokeRatedRpm(Physics)};
	auto const rpmrise{(maxRpm - Physics.enrot) / 60};
	if (Physics.DirAbsolute == 0 || Physics.Im == 0) {
		// idling: speeding up to the revolutions of the master controller
		return ((rpmrise * 0.02) * (Physics.EnginePower * 0.005));
	}
	// under load: the more current the traction motors draw, or give back while they brake, the more smoke
	return ((rpmrise * (std::sqrt(std::abs(Physics.Im)) * 0.01) * 0.02) * (Physics.EnginePower * 0.005));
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

int particle_limit(float const Rate, float const Opacitychange, float const Limit) {
	if (Rate <= 0.f) {
		return 0;
	}
	// compared as they are, before the count is made a whole number: it's infinite with no change of the opacity
	return static_cast<int>(std::min(Limit, Rate / std::abs(Opacitychange)));
}

} // namespace smoke
