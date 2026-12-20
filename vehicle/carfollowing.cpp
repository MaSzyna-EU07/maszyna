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
	// not at once. outside it, the braking that brings it down to that speed by the edge of the room, as hard as that takes as
	// the room runs out, so the braking jumps at the edge. that is meant: reckoned over a floor of the room instead, a car stopping
	// and going 3 m behind a tractor at 3 km/h braked at 1.6 m/s² in the last decimetres instead of 4, and a 73a of the game's
	// data (Ftmax 82.4 kN, its AI deciding every 0.5 s there) surged into the tractor (tomaszewo_roj44212: at 15 km/h with a
	// floor of 1 m, at 17 km/h with one of 0.25 m)
	auto const left{room > 0.0 ? room : Gap - standstillGap};
	if (auto const needed{left > 0.0 ? closing * closing / (2.0 * left) : hardestBraking}; needed >= leastBraking) {
		result.acceleration = -std::min(needed, hardestBraking);
	}
	return result;
}

} // namespace car_following
