/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "vehicle/carfollowing.h"

#include <algorithm>
#include <cmath>

namespace car_following {

advice follow(double const Own, double const Ahead, double const Gap) {
	auto const own{std::max(Own, 0.0) / 3.6};
	auto const ahead{std::max(Ahead, 0.0) / 3.6};
	// the room to come down to the speed of the one ahead in: the gap less what is kept behind it at that speed
	auto const room{Gap - standstill_gap - ahead * time_gap};
	advice result;
	// the speed it can still come down from to the speed of the one ahead within the room, braking comfortably
	result.velocity = 3.6 * (ahead + std::sqrt(2.0 * comfortable_braking * std::max(room, 0.0)));
	if (own <= ahead) {
		// it isn't closing in
		return result;
	}
	auto const closing{own - ahead};
	// within the gap kept at the speed of the one ahead, closing in a little: it is to shed that before the standstill gap,
	// not at once
	auto const left{room > 0.0 ? room : Gap - standstill_gap};
	auto const needed{left > 0.0 ? closing * closing / (2.0 * left) : hardest_braking};
	if (needed >= least_braking) {
		result.acceleration = -std::min(needed, hardest_braking);
	}
	return result;
}

} // namespace car_following
