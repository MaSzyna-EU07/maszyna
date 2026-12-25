/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "vehicle/banking.h"

#include <algorithm>
#include <cmath>

namespace banking {

bool leader_pulls(double const Force, double const Velocity) {

	constexpr double pulls{5000.0}; // [N] less is no pull to follow
	constexpr double starting{1.5}; // [m/s]
	return std::abs(Force) > pulls && (std::abs(Velocity) < starting || Force * Velocity > 0.0);
}

action decide(view const &View) {

	using enum action;

	constexpr double brakes_on{0.2}; // [bar] in the cylinders; less is what is left of a release
	constexpr double pipe_falls{0.3}; // [bar] the leader brakes, the cylinders fill in a moment
	constexpr double margin{5.0}; // [km/h] below the limit the power comes off, step by step

	// the leader brakes, or doesn't pull: a push would run the wagons up against the leader
	if (View.cylinder > brakes_on || View.pipe_drop > pipe_falls || false == View.leader_pulls || View.velocity >= View.limit) {
		return power_off;
	}
	if (View.velocity > View.limit - margin || View.push > View.push_allowed) {
		return ease;
	}
	// near the force allowed the controller is left alone, for the steps not to go back and forth
	constexpr double enough{0.85};
	return View.push > enough * View.push_allowed ? hold : push;
}

double allowed_push(double const Mass, double const Gradient, double const Power, double const Leaderpower, double const Strength) {

	if (Power <= 0.0) {
		return 0.0;
	}
	// what the train needs on the slope, and to gain speed: 0.1 m/s2, about what a heavy train starts with
	constexpr double gain{0.1};
	auto const needed{std::max(0.0, Mass) * (std::max(0.0, Gradient) + gain)};
	// half of what the buffers bear leaves room for the slack running in
	return std::min(needed * Power / (Power + std::max(0.0, Leaderpower)), 0.5 * std::max(0.0, Strength));
}

} // namespace banking
