#include "stdafx.h"

#include <algorithm>
#include <cmath>

#include "consist.h"
#include "doctest.h"
#include "drive.h"

#include "physics/brakes.h"
#include "physics/components/shuntcurrentrelay.h"

// the SM31 (Fablok 411D) as its book gives it (S. Węclewski, "Lokomotywy spalinowe serii SM31"): data/sm31_book.json,
// a definition made from the documentation of the locomotive, not a file of the game. the game's own SM31 crawls at
// 0.3 km/h at full power (COVERAGE.md); this one is the base the work on the physics of the diesel-electrics measures
// itself against. the reference values are those of the physics model the definition comes from

using test::definition;
using test::vehicle;

namespace {

constexpr test::track level{0.15, 0.0};

// started up the way the driver does it, the brakes released and the direction forward
void get_going(test::driven const &Driven) {
	REQUIRE(test::start_up(Driven, level));
	test::release_brakes(Driven.cab);
	for (int i = 0; i < 3 && Driven.controlling.DirActive <= 0; ++i) {
		Driven.controlling.DirectionForward();
	}
	test::drive(Driven, level, 20.0);
}

// the master controller to its first position, waiting there for the line contactors as the AI does, then up a notch a
// second to full power
void notch_up(test::driven const &Driven) {
	auto &loco{Driven.controlling};
	loco.IncMainCtrl(1);
	for (int i = 0; i < 90 && false == loco.lineContactors.IsClosed(); ++i) {
		test::drive(Driven, level, 1.0);
	}
	for (int i = 0; i < 60 && false == loco.IsMainCtrlMaxPowerPos(); ++i) {
		loco.IncMainCtrl(1);
		test::drive(Driven, level, 1.0);
	}
}

} // namespace

TEST_CASE("sm31: the book's definition reads as written") {
	vehicle loco{definition::load("sm31_book"), 0.0, "sm31", 1};
	CHECK(loco->EngineType == TEngineType::DieselElectric);
	CHECK(loco->MainCtrlPosNo == 11);
	CHECK(loco->ScndCtrlPosNo() == 2);
	CHECK(loco->NPoweredAxles() == 6);
	CHECK(loco->Transmision.Ratio == doctest::Approx(75.0 / 16.0));
	CHECK(loco->DElist[11].RPM == doctest::Approx(1000.0));
	CHECK(loco->DElist[11].Imax == doctest::Approx(3151.0));
	CHECK(loco->ImaxLo() == 3300);
}

TEST_CASE("sm31: alone at full power on a level track, it runs off and shunts its field") {
	vehicle loco{definition::load("sm31_book"), 0.0, "sm31", 1};
	auto const driven{test::driving(loco)};
	get_going(driven);
	notch_up(driven);
	REQUIRE(loco->IsMainCtrlMaxPowerPos());
	REQUIRE(loco->lineContactors.IsClosed());
	int stage{0};
	for (int second = 0; second < 60; ++second) {
		test::drive(driven, level, 1.0);
		stage = std::max(stage, loco->ScndCtrlPos());
		REQUIRE_FALSE(loco->FuseFlag);
	}
	// the model: 69.8 km/h 60 s after the start (w6_rozped_0t.csv); the running resistance of the simulator is its own,
	// so only a floor
	CHECK(loco.speed() > 50.0);
	CHECK(stage == 2);
}

TEST_CASE("sm31: the emergency brake fills the cylinders to the book's 4.3 bar") {
	vehicle loco{definition::load("sm31_book"), 40.0, "sm31", 1};
	auto const driven{test::driving(loco)};
	REQUIRE(test::start_up(driven, level));
	loco->BrakeLevelSet(loco->brakes.driverValve->GetPos(bh_EB));
	test::drive(driven, level, 30.0);
	// the model 4.23 bar (the auxiliary reservoir fed from the supply pipe, book p. 48), the book 4.3
	CHECK(loco->brakes.cylinderPressure > 4.1);
	CHECK(loco->brakes.cylinderPressure < 4.4);
}

// --------------------------------------------------------------------------------------------- K1, RelayType 3

namespace {

// the relays of the book: the speed contacts SZ1 and SZ2 at 30 and 43 km/h (sm31_book.json, MotorParamTable), the current
// relay PB of a motor up at 272.5 A and down at 180 A, 3 s to go up a stage
definition sm31_relays() {
	return definition::load("sm31_book")
	    .set("Engine", "RelayType", 3)
	    .set("Engine", "ShuntCurrentBlock", 272.5)
	    .set("Engine", "ShuntCurrentRelease", 180)
	    .set("Engine", "ShuntDelay", 3)
	    .set("Engine", "ShuntSpeedHysteresis", 2);
}

// the locomotive with a train of 1000 t behind it: twenty wagons of 50 t
void with_train(test::consist &Train) {
	Train.add(sm31_relays(), 1);
	for (int i = 0; i < 20; ++i) {
		Train.add(definition::load("wagon").set("Param", "M", 50000));
	}
}
constexpr double block_current{272.5};
constexpr double step_time{0.01};

// what the relays did through a run at full power
struct shunting_run {
	double up1{-1.0}; // the speed stage 1 came at [km/h]
	double up2{-1.0};
	double longest_blocked_shunting{0.0}; // the longest a motor took over the block current with the field shunted [s]
	double blocked_shunting{0.0};
	int highest{0};
	int last{0};
	bool blocked{false}; // the current relay picked up at some point
	double down_speed{-1.0}; // the speed the field went back to full at [km/h]

	void record(physics::Vehicle const &Loco) {
		auto const motor{std::abs(Loco.Im) / Loco.NPoweredAxles()};
		auto const stage{Loco.ScndCtrlPos()};
		if (stage > 0 && motor >= block_current) {
			blocked_shunting += step_time;
			longest_blocked_shunting = std::max(longest_blocked_shunting, blocked_shunting);
		}
		else {
			blocked_shunting = 0.0;
		}
		if (up1 < 0.0 && stage >= 1) {
			up1 = Loco.Vel;
		}
		if (up2 < 0.0 && stage >= 2) {
			up2 = Loco.Vel;
		}
		blocked = blocked || Loco.ShuntRelay().IsBlocked();
		if (down_speed < 0.0 && last > 0 && stage == 0) {
			down_speed = Loco.Vel;
		}
		highest = std::max(highest, stage);
		last = stage;
	}
};

// the run stepped by step_time to see each step of the relays, the vigilance acknowledged once a second as test::drive() does
shunting_run run_at_full_power(test::driven const &Driven, test::track const &Track, double const Seconds) {
	shunting_run run;
	auto const steps{static_cast<int>(std::lround(Seconds / step_time))};
	auto const steps_a_second{static_cast<int>(std::lround(1.0 / step_time))};
	for (int i = 0; i < steps; ++i) {
		if (i % steps_a_second == 0 && Driven.cab.SecuritySystem.is_blinking()) {
			Driven.cab.SecuritySystemReset();
		}
		Driven.run(step_time, Track);
		run.record(Driven.controlling);
		REQUIRE_FALSE(Driven.controlling.FuseFlag);
	}
	return run;
}

} // namespace

TEST_CASE("sm31 relays: the current relay picks up and drops out with its hysteresis") {
	physics::ShuntCurrentRelay relay;
	relay.config = {.currentBlock = 272.5, .currentRelease = 180.0, .delay = 3.0, .speedHysteresis = 2.0};
	physics::ShuntCurrentRelay::Inputs in{.motorCurrent = 300.0, .speed = 35.0, .stage = 1, .stages = 2, .upSpeed = 43.0, .downSpeed = 28.0, .dt = 0.05};
	// picked up: back to the full field, after the moment going down takes
	CHECK(relay.Update(in) == 1);
	CHECK(relay.IsBlocked());
	in.motorCurrent = 200.0; // between the two currents: still picked up
	CHECK(relay.Update(in) == 0);
	in.stage = 0;
	in.upSpeed = 30.0;
	CHECK(relay.Update(in) == 0);
	CHECK(relay.IsBlocked());
	CHECK_FALSE(relay.IsExcitationMin());
	in.motorCurrent = 180.0; // dropped out: the stage waits its 3 s, the excitation at its minimum meanwhile
	CHECK(relay.Update(in) == 0);
	CHECK_FALSE(relay.IsBlocked());
	CHECK(relay.IsExcitationMin());
	int stage{0};
	int steps{1};
	while (stage == 0 && steps < 100) {
		stage = relay.Update(in);
		++steps;
	}
	CHECK(stage == 1);
	CHECK(steps * in.dt == doctest::Approx(3.0).epsilon(0.02));
	CHECK_FALSE(relay.IsExcitationMin());
}

TEST_CASE("sm31 relays: down by the speed under its threshold less the hysteresis") {
	physics::ShuntCurrentRelay relay;
	relay.config = {.currentBlock = 272.5, .currentRelease = 180.0, .delay = 3.0, .speedHysteresis = 2.0};
	physics::ShuntCurrentRelay::Inputs in{.motorCurrent = 100.0, .speed = 27.0, .stage = 1, .stages = 2, .upSpeed = 43.0, .downSpeed = 28.0, .dt = 0.05};
	for (int i = 0; i < 10; ++i) {
		CHECK(relay.Update(in) == 1); // 27 km/h is over 28 - 2
	}
	in.speed = 26.0;
	CHECK(relay.Update(in) == 1);
	CHECK_FALSE(relay.IsExcitationMin()); // going down leaves the excitation as it is
	CHECK(relay.Update(in) == 0); // 0.1 s
}

TEST_CASE("sm31 relays: without ShuntCurrentBlock there is no current relay and no delay") {
	physics::ShuntCurrentRelay relay;
	physics::ShuntCurrentRelay::Inputs const in{.motorCurrent = 5000.0, .speed = 31.0, .stage = 0, .stages = 2, .upSpeed = 30.0, .downSpeed = 0.0, .dt = 0.01};
	CHECK(relay.Update(in) == 1);
	CHECK_FALSE(relay.IsBlocked());
	CHECK_FALSE(relay.IsExcitationMin());
}

TEST_CASE("sm31 relays: a definition without the new keys reads none of them") {
	vehicle loco{definition::load("sm31_book"), 0.0, "sm31", 1};
	CHECK(loco->RelayType == 1);
	CHECK(loco->ShuntRelay().config.currentBlock == 0.0);
	CHECK(loco->ShuntRelay().config.currentRelease == 0.0);
	CHECK(loco->ShuntRelay().config.delay == 0.0);
	CHECK(loco->ShuntRelay().config.speedHysteresis == 0.0);
}

TEST_CASE("sm31 relays: with a train of 1000 t the field is shunted at the speed contacts, never over the block current") {
	test::consist train;
	with_train(train);
	auto &loco{train[0]};
	REQUIRE(loco->ShuntRelay().config.currentBlock == doctest::Approx(272.5));
	auto const driven{test::driving(train)};
	get_going(driven);
	notch_up(driven);
	REQUIRE(loco->IsMainCtrlMaxPowerPos());
	auto const run{run_at_full_power(driven, level, 600.0)};
	MESSAGE("stage 1 at ", run.up1, " km/h, stage 2 at ", run.up2, " km/h, ", loco.speed(), " km/h after 600 s, the current relay ", run.blocked ? "picked up" : "released");
	// the model: 30.4 and 43.1 km/h (w6_rozped_1000t.csv)
	CHECK(run.up1 == doctest::Approx(30.0).epsilon(0.1));
	CHECK(run.up2 == doctest::Approx(43.0).epsilon(0.07));
	CHECK(run.last == 2);
	// over the block current the relay takes the field back within its 0.1 s
	CHECK(run.longest_blocked_shunting <= physics::ShuntCurrentRelay::downDelay + 2 * step_time);
}

TEST_CASE("sm31 relays: on a 10 per mille grade with a train of 1000 t the field goes back to full") {
	test::consist train;
	with_train(train);
	auto &loco{train[0]};
	auto const driven{test::driving(train)};
	get_going(driven);
	notch_up(driven);
	// up to speed on the level, shunted
	auto const level_run{run_at_full_power(driven, level, 600.0)};
	REQUIRE(level_run.last == 2);
	constexpr test::track grade{0.15, -0.01}; // up: the gradient of the tests is the fall of the track
	auto const grade_run{run_at_full_power(driven, grade, 300.0)};
	MESSAGE("full field at ", grade_run.down_speed, " km/h, the current relay ", grade_run.blocked ? "picked up" : "released", "; ", loco.speed(), " km/h after 300 s on the grade, ", std::abs(loco->Im) / loco->NPoweredAxles(), " A a motor");
	CHECK(grade_run.last == 0);
	// at full power the current of a motor stays under the block current here, so the speed contact takes the last stage
	// off: under its 28 km/h less the hysteresis of 2
	CHECK(grade_run.down_speed == doctest::Approx(26.0).epsilon(0.03));
	CHECK(grade_run.longest_blocked_shunting <= physics::ShuntCurrentRelay::downDelay + 2 * step_time);
}

