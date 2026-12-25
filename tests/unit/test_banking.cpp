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

#include "doctest.h"

using banking::action;

namespace {

// a train on the move with the leader pulling and nothing in the way of a push
banking::view pushing() {
	banking::view view;
	view.velocity = 30.0;
	view.limit = 60.0;
	view.leader_pulls = true;
	view.push = 50e3;
	view.push_allowed = 100e3;
	return view;
}

} // namespace

TEST_CASE("banking: the bank engine pushes while the leader pulls, and starts with it") {
	auto view{pushing()};
	CHECK(banking::decide(view) == action::push);
	view.velocity = 0.0;
	view.push = 0.0;
	CHECK(banking::decide(view) == action::push);
	view.leader_pulls = false;
	CHECK(banking::decide(view) == action::power_off);
}

TEST_CASE("banking: the leader pulls by the force on its wheels, not by its electrodynamic brake") {
	CHECK(banking::leader_pulls(100e3, 10.0));
	CHECK(banking::leader_pulls(-100e3, -10.0)); // the other way
	CHECK_FALSE(banking::leader_pulls(-100e3, 10.0)); // the brake
	CHECK_FALSE(banking::leader_pulls(100e3, -10.0));
	CHECK_FALSE(banking::leader_pulls(1e3, 10.0)); // coasting
	CHECK(banking::leader_pulls(100e3, 0.0)); // at the start
	CHECK(banking::leader_pulls(100e3, -0.3)); // and rolling back in it
}

TEST_CASE("banking: the power goes off with the brake of the train") {
	auto view{pushing()};
	view.pipe_drop = 0.5; // the pipe falls before the cylinders fill
	CHECK(banking::decide(view) == action::power_off);
	view.pipe_drop = 0.0;
	view.cylinder = 1.0;
	CHECK(banking::decide(view) == action::power_off);
	view.cylinder = 0.1; // the rest of a release
	CHECK(banking::decide(view) == action::push);
}

TEST_CASE("banking: the power comes off before a speed limit") {
	auto view{pushing()};
	view.limit = 33.0;
	CHECK(banking::decide(view) == action::ease);
	view.limit = 30.0;
	CHECK(banking::decide(view) == action::power_off);
}

TEST_CASE("banking: the wagons are pushed no harder than allowed") {
	auto view{pushing()};
	view.push = 90e3;
	CHECK(banking::decide(view) == action::hold);
	view.push = 101e3;
	CHECK(banking::decide(view) == action::ease);
	view.push = -20e3; // the train drags the bank engine
	CHECK(banking::decide(view) == action::push);
}

TEST_CASE("banking: the push allowed is the share of the bank engine in what the train needs") {
	// 2000 t up 10 per mille, two engines alike: half of 2000 t * (0.098 + 0.1)
	CHECK(banking::allowed_push(2.0e6, 0.098, 2000.0, 2000.0, 1.0e6) == doctest::Approx(198e3));
	// a weaker one takes less
	CHECK(banking::allowed_push(2.0e6, 0.098, 1000.0, 3000.0, 1.0e6) == doctest::Approx(99e3));
	// downhill what is left is the gain of speed
	CHECK(banking::allowed_push(2.0e6, -0.2, 2000.0, 2000.0, 1.0e6) == doctest::Approx(100e3));
	// never more than half of what the buffers bear
	CHECK(banking::allowed_push(2.0e6, 0.098, 2000.0, 2000.0, 200e3) == doctest::Approx(100e3));
	CHECK(banking::allowed_push(2.0e6, 0.098, 0.0, 2000.0, 1.0e6) == doctest::Approx(0.0));
}
