/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <algorithm>
#include <cmath>
#include <memory>
#include <span>

#include "utilities/utilities.h"

class TSegment;

// how fast the AI drives a road vehicle through crossroads it turns at (eu07/maszyna#637)
namespace road_turn {

// the way through the crossroads
struct Way {
	double length{0.0}; // [m]
	double turn{0.0}; // how far the road turns from its start to its end [rad]
};

// [m/s2] the acceleration to the side a driver turns with in the town: about a quarter of what the tyres hold on a dry road
inline constexpr double comfort{2.5};
// [km/h] the most at a turn, however wide it is: the one speed there was before
inline constexpr double fastest{30.0};
// [km/h] the least: the control points of a scenery can make a corner sharper than any car can turn
inline constexpr double slowest{10.0};

// the speed [km/h] for the way: the comfortable one on its mean radius. the mean, as the tightest one of a curve given by its control
// points is often that of a kink no driver follows
inline double Speed(Way const &Through) {
	auto const turn{std::abs(Through.turn)};
	if (Through.length <= 0.0 || turn <= 0.0) {
		return fastest;
	}
	return std::clamp(3.6 * std::sqrt(comfort * Through.length / turn), slowest, fastest);
}

// the way by the segment of the number TTrack::CrossSegment() gave, its sign the direction; none for a segment the crossroads don't have
Way Through(std::span<std::shared_ptr<TSegment> const> Segments, int Route);

// the speed [km/h] at crossroads with the limit (negative: none) for a route through them. the turn never lifts the limit, a stop there
// among them. 1 is straight on, 0 no route picked
inline double Limit(double const Allowed, int const Route, Way const &Through) {
	return Route != 0 && Route != 1 ? min_speed(Allowed, Speed(Through)) : Allowed;
}

} // namespace road_turn
