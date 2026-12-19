/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "vehicle/crossingyield.h"

#include "vehicle/carfollowing.h"

#include <algorithm>

namespace crossing_yield {

bool closed(std::span<train const> const Trains) {
	return std::ranges::any_of(Trains, [](train const &Train) {
		if (Train.distance <= 0.0) {
			// on the crossing
			return true;
		}
		return Train.closing > standing && Train.distance / Train.closing < warning_time;
	});
}

bool stops(double const Own, double const Front) {
	if (Front < committed) {
		return false;
	}
	auto const speed{std::max(Own, 0.0) / 3.6};
	// the braking to stop before it is committed
	auto const room{Front - committed};
	return speed * speed / (2.0 * room) <= car_following::hardest_braking;
}

double stopping_gap(double const Front) {
	return Front - stop_short + car_following::standstill_gap;
}

car_following::advice advise(double const Own, double const Front) {
	auto result{car_following::follow(Own, 0.0, stopping_gap(Front))};
	if (Front - stop_short < creep) {
		result.velocity = 0.0;
	}
	return result;
}

} // namespace crossing_yield
