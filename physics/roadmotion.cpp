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
	limits.drive = std::lerp(lightDrive, heavyDrive, heaviness);
	limits.power = std::lerp(lightPower, heavyPower, heaviness);
	limits.braking = std::lerp(lightBraking, heavyBraking, heaviness);
	limits.speed = std::max(Vmax, 0.0) / 3.6;
	return limits;
}

double Traction(double const Speed, Limits const &Limits) {

	return std::min(Limits.drive, Limits.power / std::max(Speed, powerSpeed));
}

bool GivesPower(Driver const &Driver) {
	return Driver.engine && Driver.asks && (false == Driver.pressing) && (false == Driver.waiting) && (false == Driver.doors);
}

double Acceleration(double const Speed, Demand const &Demand, Limits const &Limits, double const Dt, double const Outside) {

	if (Dt <= 0.0) {
		return 0.0;
	}
	auto const speed{std::max(Speed, 0.0)};
	if (speed == 0.0 && false == Demand.power) {
		// held by the brakes
		return 0.0;
	}
	auto acceleration{Outside - coasting};
	if (Demand.power && Demand.acceleration > 0.0) {
		// the engine gives what makes up for the slope and the resistance and what the driver asks for on top, as far as it can,
		// and speeds it up no more than the vehicle does
		auto const drive{std::clamp(Demand.acceleration - Outside, 0.0, Traction(speed, Limits))};
		acceleration = std::min(Outside + drive, Limits.acceleration);
		// up to the speed allowed and no further. past it the driver lets go of the power, and where the slope would speed it up
		// still, holds it with the brakes; it slows down to the speed allowed as it rolls, down a hill as on the flat
		auto const allowed{std::min(Demand.speed, Limits.speed)};
		auto const reach{(allowed - speed) / Dt};
		if (acceleration > reach) {
			acceleration = std::max(reach, std::min(Outside, 0.0) - coasting);
		}
	}
	else if (Demand.acceleration < 0.0) {
		// the brakes give what the slope and the resistance don't
		acceleration = std::min(std::max(Demand.acceleration, Outside - Limits.braking), Outside);
	}
	if (Demand.speed <= 0.0 && false == Demand.power) {
		acceleration = std::min(acceleration, std::max(-standBraking, Outside - Limits.braking));
	}
	// it stops, and doesn't go back
	return std::max(acceleration, -speed / Dt);
}

} // namespace road_motion
