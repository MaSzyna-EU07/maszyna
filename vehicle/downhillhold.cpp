/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "vehicle/downhillhold.h"

#include <algorithm>
#include <limits>

double downhill_hold::LastingAcceleration(double const acceleration, double const gravity) {

	return std::min(acceleration, gravity);
}

double downhill_hold::LastingTime(double const horizon, bool const quickBrake) {

	if (!quickBrake) {
		return horizon;
	}
	return std::min(horizon, quickBrakeResponseTime);
}

double downhill_hold::HandOffTime(double const power, double const rampRate, double const delay) {

	if (power <= 0.0) {
		return 0.0;
	}
	if (rampRate <= 0.0) {
		return std::numeric_limits<double>::infinity();
	}
	return delay + 0.5 * power / rampRate;
}

double downhill_hold::RemainingDelay(double const delay, double const sinceSwitch, bool const switched) {

	if (!switched) {
		return delay;
	}
	return std::max(0.0, delay - sinceSwitch);
}

double downhill_hold::ForecastSpeed(double const velocity, double const acceleration, double const lastingAcceleration,
	double const lastingTime, double const horizon, double const handOff) {

	auto const powerPart{std::max(0.0, acceleration - lastingAcceleration)};
	return velocity + 3.6 * (lastingTime * lastingAcceleration + std::min(handOff, horizon) * powerPart);
}
