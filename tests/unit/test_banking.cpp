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

#include "physics/vehicle.h"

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

constexpr auto wagon_coupling{Coupling::coupler | Coupling::brakeHose};
constexpr auto control_coupling{wagon_coupling | Coupling::control};
constexpr auto section_coupling{control_coupling | Coupling::permanent};

void couple(physics::Vehicle &First, VehicleEnd const Firstend, physics::Vehicle &Second, VehicleEnd const Secondend, CouplingSet const Coupling) {
	auto &first{First.Couplers[Firstend]};
	first.Connected = &Second;
	first.ConnectedNr = NumberOf(Secondend);
	first.CouplingFlag = Coupling;
	auto &second{Second.Couplers[Secondend]};
	second.Connected = &First;
	second.ConnectedNr = NumberOf(Firstend);
	second.CouplingFlag = Coupling;
}

// an engine of two sections, their rear ends together as in an ET41 with its cabs outwards, and a wagon for each end of it
struct two_sections {
	physics::Vehicle a{0.0, "section", "a", 0};
	physics::Vehicle b{0.0, "section", "b", 0};
	physics::Vehicle wagon{0.0, "wagon", "wagon", 0};
	physics::Vehicle other{0.0, "wagon", "other", 0};

	two_sections() {
		couple(a, VehicleEnd::rear, b, VehicleEnd::rear, section_coupling);
		a.Power = 2000.0;
		b.Power = 2000.0;
	}
};

// whether the train is found at the end given
bool found_at(std::optional<banking::vehicle_end> const &Found, physics::Vehicle const &Vehicle, VehicleEnd const End) {
	return Found.has_value() && Found->vehicle == &Vehicle && Found->end == End;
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

TEST_CASE("banking: an engine of one vehicle is at the end of the train it has a coupled end of") {
	using enum VehicleEnd;
	physics::Vehicle engine{0.0, "engine", "engine", 0};
	physics::Vehicle wagon{0.0, "wagon", "wagon", 0};
	physics::Vehicle other{0.0, "wagon", "other", 0};
	CHECK_FALSE(banking::train_end(engine).has_value()); // alone
	couple(engine, front, wagon, rear, wagon_coupling);
	CHECK(found_at(banking::train_end(engine), engine, front));
	couple(engine, rear, other, front, wagon_coupling); // inside the train
	CHECK_FALSE(banking::train_end(engine).has_value());
	engine.Couplers[front] = {};
	CHECK(found_at(banking::train_end(engine), engine, rear));
}

TEST_CASE("banking: the sections of an engine are at the end of the train together") {
	using enum VehicleEnd;
	two_sections engine;
	CHECK_FALSE(banking::train_end(engine.a).has_value()); // nothing but the sections
	CHECK_FALSE(banking::train_end(engine.b).has_value());
	couple(engine.a, front, engine.wagon, rear, wagon_coupling);
	CHECK(found_at(banking::train_end(engine.a), engine.a, front)); // the driver next to the train
	CHECK(found_at(banking::train_end(engine.b), engine.a, front)); // and in the section away from it
	couple(engine.b, front, engine.other, front, wagon_coupling); // inside the train
	CHECK_FALSE(banking::train_end(engine.a).has_value());
	CHECK_FALSE(banking::train_end(engine.b).has_value());
	engine.a.Couplers[front] = {}; // the train at the other section
	CHECK(found_at(banking::train_end(engine.a), engine.b, front));
	CHECK(found_at(banking::train_end(engine.b), engine.b, front));
}

TEST_CASE("banking: a section turned around in the engine is found by its end towards the train") {
	using enum VehicleEnd;
	physics::Vehicle a{0.0, "section", "a", 0};
	physics::Vehicle b{0.0, "section", "b", 0};
	physics::Vehicle wagon{0.0, "wagon", "wagon", 0};
	couple(a, rear, b, front, section_coupling);
	couple(b, rear, wagon, front, wagon_coupling);
	CHECK(found_at(banking::train_end(a), b, rear));
	CHECK(found_at(banking::train_end(b), b, rear));
}

TEST_CASE("banking: an engine coupled by control alone is another one") {
	using enum VehicleEnd;
	physics::Vehicle next{0.0, "engine", "next", 0};
	physics::Vehicle last{0.0, "engine", "last", 0};
	physics::Vehicle wagon{0.0, "wagon", "wagon", 0};
	next.Power = 2000.0;
	last.Power = 2000.0;
	couple(next, front, wagon, rear, wagon_coupling);
	couple(next, rear, last, front, control_coupling);
	CHECK_FALSE(banking::train_end(next).has_value());
	CHECK(found_at(banking::train_end(last), last, front));
	CHECK(banking::engine_power(last) == doctest::Approx(2000.0));
}

TEST_CASE("banking: the power of an engine is that of its sections") {
	two_sections engine;
	engine.wagon.Power = 500.0;
	couple(engine.a, VehicleEnd::front, engine.wagon, VehicleEnd::rear, wagon_coupling);
	CHECK(banking::engine_power(engine.a) == doctest::Approx(4000.0));
	CHECK(banking::engine_power(engine.b) == doctest::Approx(4000.0));
	CHECK(banking::engine_power(engine.wagon) == doctest::Approx(500.0));
}

TEST_CASE("banking: sections coupled into a ring are gone through once") {
	two_sections engine;
	couple(engine.a, VehicleEnd::front, engine.b, VehicleEnd::front, section_coupling);
	CHECK_FALSE(banking::train_end(engine.a).has_value());
	CHECK(banking::engine_power(engine.a) == doctest::Approx(4000.0));
}
