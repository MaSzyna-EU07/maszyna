/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "physics/roadmotion.h"

#include <algorithm>
#include <cmath>

namespace road_motion {

Limits LimitsOf(double const Mass, double const Vmax) {

	auto const heaviness{std::clamp((Mass - lightMass) / (heavyMass - lightMass), 0.0, 1.0)};
	Limits limits;
	limits.acceleration = std::lerp(lightAcceleration, heavyAcceleration, heaviness);
	limits.braking = std::lerp(lightBraking, heavyBraking, heaviness);
	limits.speed = std::max(Vmax, 0.0) / 3.6;
	return limits;
}

double Acceleration(double const Speed, Demand const &Demand, Limits const &Limits, double const Dt) {

	if (Dt <= 0.0) {
		return 0.0;
	}
	auto const speed{std::max(Speed, 0.0)};
	auto acceleration{-coasting};
	if (Demand.power && Demand.acceleration > 0.0) {
		// the engine gives less as the vehicle comes near its top speed, none at it
		auto const share{Limits.speed > 0.0 ? 1.0 - (speed / Limits.speed) * (speed / Limits.speed) : 0.0};
		auto const most{std::min(Demand.acceleration, Limits.acceleration * std::max(share, 0.0))};
		// up to the speed allowed and no further; above it, it rolls down to it
		auto const allowed{std::min(Demand.speed, Limits.speed)};
		acceleration = std::max(std::min(most, (allowed - speed) / Dt), -coasting);
	}
	else if (Demand.acceleration < 0.0) {
		acceleration = std::max(Demand.acceleration, -Limits.braking);
	}
	if (Demand.speed <= 0.0 && false == Demand.power) {
		acceleration = std::min(acceleration, -standBraking);
	}
	// it stops, and doesn't go back
	return std::max(acceleration, -speed / Dt);
}

} // namespace road_motion
