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

Advice Follow(double const Own, double const Ahead, double const Gap) {
	auto const own{std::max(Own, 0.0) / 3.6};
	auto const ahead{std::max(Ahead, 0.0) / 3.6};
	// the room to come down to the speed of the one ahead in: the gap less what is kept behind it at that speed
	auto const room{Gap - standstillGap - ahead * timeGap};
	Advice result;
	// the speed it can still come down from to the speed of the one ahead within the room, braking comfortably; inside the gap
	// kept a little slower than the one ahead, to open it again within the time gap. without that a car that came into the gap a
	// little faster stayed there at the speed of the one ahead, and its gap ran down to the standstill gap
	result.velocity = 3.6 * (room >= 0.0 ? ahead + std::sqrt(2.0 * comfortableBraking * room) : std::max(ahead + room / timeGap, 0.0));
	if (own <= ahead) {
		// it isn't closing in
		return result;
	}
	auto const closing{own - ahead};
	// within the gap kept at the speed of the one ahead, closing in a little: it is to shed that before the standstill gap,
	// not at once. outside it the braking that sheds the closing speed in the room, at its edge over at least leastRoom, so
	// the braking doesn't jump as the room runs out (at 32 km/h behind one at 30 it went from 6 m/s² just outside the kept
	// gap to nothing just inside it), and deeper in over what is left above the standstill gap
	auto const left{std::max(room, std::min(leastRoom, Gap - standstillGap))};
	if (auto const needed{left > 0.0 ? closing * closing / (2.0 * left) : hardestBraking}; needed >= leastBraking) {
		result.acceleration = -std::min(needed, hardestBraking);
	}
	return result;
}

} // namespace car_following
