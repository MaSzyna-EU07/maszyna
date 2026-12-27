#include "stdafx.h"
#include "doctest.h"
#include "vehicle.h"

#include <string>

// the shunt field relays of the diesel-electrics (RelayType of Engine:), each kind its own conditions on the current, the
// speed or the power: physics::Vehicle::ShuntFieldRelaysCheck(). the expected stages are worked out by hand from the
// conditions and the rows below. types 3 and 4, with relays of their own, are in test_sm31.cpp

using test::definition;
using test::vehicle;

namespace {

// Iup and Idown of the rows of MotorParamTable, one for each stage of the field
using rows = std::array<std::pair<double, double>, 5>;

vehicle locomotive(int const Relay, rows const &Rows) {
	auto table = nlohmann::ordered_json::array();
	int stage{0};
	for (auto const &[up, down] : Rows) {
		// the stage, the four figures of the motors, which the relays don't look at, Iup, Idown
		table.push_back(nlohmann::ordered_json::array({stage, 17.0, 100, 2000, 24.0, up, down}));
		++stage;
	}
	vehicle result{definition::load("diesel_electric").set("Engine", "RelayType", Relay).set("MotorParamTable", "rows", table)};
	REQUIRE(result->RelayType == Relay);
	REQUIRE(result->ScndCtrlPosNo() == 4);
	REQUIRE(result->MainCtrlPosNo == 15);
	return result;
}

struct relay_case {
	char const *name;
	int before; // the stage of the field before the step
	int after;
	int position; // of the master controller
	double current; // Im [A]
	double speed; // [km/h]
};

// one step of the relays: the stage they come to, and their sound whenever it isn't the one before
void check(vehicle &Loco, relay_case const &Case, double const PosRatio = 1.0, double const Power = 1000.0) {
	CAPTURE(Case.name);
	Loco->SetMainCtrlPos(Case.position);
	Loco->SetScndCtrlPos(Case.before);
	Loco->Im = Case.current;
	Loco->Vel = Case.speed;
	Loco->ClearSoundFlags();
	Loco->ShuntFieldRelaysCheck(Case.speed / 3.6, PosRatio, Power, 0.01);
	CHECK(Loco->ScndCtrlPos() == Case.after);
	CHECK(Loco->SoundFlag() == (Case.after != Case.before ? (sound::relay | sound::shuntfield) : sound::none));
}

// a stage up under Iup, down over Idown [A]
rows const by_current{{{1000, 0}, {800, 2000}, {600, 1800}, {400, 1600}, {0, 1400}}};
// a stage up over Iup, down under Idown [km/h]
rows const by_speed{{{30, 0}, {50, 25}, {70, 45}, {90, 65}, {0, 85}}};
// a stage up over Iup [km/h], down over Idown [A]
rows const by_speed_and_current{{{30, 0}, {50, 2000}, {70, 1800}, {90, 1600}, {0, 1400}}};

} // namespace

TEST_CASE("shunt field relays: type 0, by the current") {
	auto loco{locomotive(0, by_current)};
	for (auto const &tried : {
	         relay_case{"up at the current of the stage", 0, 1, 5, 1000, 40},
	         relay_case{"not over it", 0, 0, 5, 1001, 40},
	         relay_case{"one stage at a time", 1, 2, 5, 0, 40},
	         relay_case{"none past the last", 4, 4, 5, 0, 40},
	         relay_case{"down at the current of the stage", 3, 2, 5, 1600, 40},
	         relay_case{"not under it", 3, 3, 5, 1599, 40},
	         relay_case{"none under the full field", 0, 0, 5, 9000, 40},
	     }) {
		check(loco, tried);
	}
	// both currents go with the share of the power the position gives
	check(loco, {"up at half the current", 0, 1, 5, 500, 40}, 0.5);
	check(loco, {"not over half of it", 0, 0, 5, 501, 40}, 0.5);
	check(loco, {"down at half the current", 3, 2, 5, 800, 40}, 0.5);
	// no power and no current: up, and at once down again, without a sound
	check(loco, {"no share at all", 0, 0, 0, 0, 0}, 0.0);
}

TEST_CASE("shunt field relays: type 1, by the speed") {
	auto loco{locomotive(1, by_speed)};
	for (auto const &tried : {
	         relay_case{"up over the speed of the stage", 0, 1, 5, 0, 30.5},
	         relay_case{"not at it", 0, 0, 5, 0, 30},
	         relay_case{"one stage at a time", 0, 1, 5, 0, 120},
	         relay_case{"none past the last", 4, 4, 5, 0, 120},
	         relay_case{"down under the speed of the stage", 1, 0, 5, 0, 24.5},
	         relay_case{"not at it", 1, 1, 5, 0, 25},
	         relay_case{"down from the last", 4, 3, 5, 0, 84.5},
	         relay_case{"whatever the current", 2, 2, 5, 9000, 60},
	     }) {
		check(loco, tried);
	}
}

TEST_CASE("shunt field relays: type 2, up by the speed with power to spare, down by the current") {
	auto loco{locomotive(2, by_speed_and_current)};
	loco->EnginePower = 980.0;
	check(loco, {"up over the speed, the engine giving more than the motors take", 0, 1, 5, 500, 30.5});
	check(loco, {"not at the speed", 0, 0, 5, 500, 30});
	check(loco, {"none past the last", 4, 4, 5, 500, 120});
	check(loco, {"down over the current of the stage", 1, 0, 5, 2000.5, 40});
	check(loco, {"not at it", 1, 1, 5, 2000, 40});
	loco->EnginePower = 995.0; // over 0.99 of the 1000 it gives
	check(loco, {"no power to spare, no stage up", 0, 0, 5, 500, 120});
	check(loco, {"the stage down needs none", 3, 2, 5, 1600.5, 80});
}

TEST_CASE("shunt field relays: type 41, up at the last position by the speed, the engine slowed down") {
	auto loco{locomotive(41, by_speed_and_current)};
	auto const engine = [&loco](relay_case const &Case) {
		loco->enrot = 20.0;
		check(loco, Case);
		return loco->enrot;
	};
	CHECK(engine({"up over the speed", 0, 1, 15, 500, 36}) == doctest::Approx(20.0 * 0.73));
	CHECK(engine({"not under it", 0, 0, 15, 500, 29}) == doctest::Approx(20.0));
	CHECK(engine({"nor under the last position", 0, 0, 14, 500, 36}) == doctest::Approx(20.0));
	CHECK(engine({"none past the last stage", 4, 4, 15, 500, 120}) == doctest::Approx(20.0));
	CHECK(engine({"down over the current, at any position", 1, 0, 3, 2000.5, 40}) == doctest::Approx(20.0));
	CHECK(engine({"not at it", 1, 1, 3, 2000, 40}) == doctest::Approx(20.0));
	// today the engine is slowed down even when the current takes the new stage back in the same step
	CHECK(engine({"up and at once back", 0, 0, 15, 2500, 36}) == doctest::Approx(20.0 * 0.73));
}

TEST_CASE("shunt field relays: type 45") {
	// Iup [A]; Idown of the first row [A], of the others [km/h]
	auto loco{locomotive(45, {{{1000, 1900}, {800, 25}, {600, 45}, {400, 65}, {0, 85}}})};
	for (auto const &tried : {
	         relay_case{"from the 11th position up under the current", 0, 1, 11, 999, 10},
	         relay_case{"not at it", 0, 0, 11, 1000, 10},
	         relay_case{"a second stage up", 1, 2, 11, 700, 60},
	         relay_case{"up and at once back under the speed of the stage left", 1, 1, 11, 700, 20},
	         relay_case{"down from the third stage by the speed", 3, 2, 11, 5000, 44},
	         relay_case{"not by the current", 3, 3, 11, 5000, 60},
	         relay_case{"the first stage stays", 1, 1, 11, 5000, 0},
	         // the last stage is left out of it, at these positions
	         relay_case{"the last stage stays, whatever the speed", 4, 4, 11, 5000, 0},
	         relay_case{"no stage up under the 11th position", 0, 0, 10, 0, 10},
	         relay_case{"under it the first stage goes by the current", 1, 0, 10, 1901, 60},
	         relay_case{"not at it", 1, 1, 10, 1900, 60},
	         relay_case{"the second by the speed", 2, 1, 10, 0, 44},
	         relay_case{"not at it", 2, 2, 10, 0, 45},
	         relay_case{"no more than two stages under the 11th position", 4, 2, 10, 0, 120},
	         relay_case{"two at the 8th", 2, 2, 8, 0, 120},
	         relay_case{"none under it", 2, 0, 7, 0, 120},
	     }) {
		check(loco, tried);
	}
}

TEST_CASE("shunt field relays: type 46") {
	// the even rows [A], the odd ones [km/h]
	auto loco{locomotive(46, {{{1000, 0}, {40, 35}, {900, 2000}, {80, 70}, {0, 1800}}})};
	for (auto const &tried : {
	         relay_case{"from the 12th position up under the current", 0, 1, 12, 999, 10},
	         relay_case{"not at it", 0, 0, 12, 1000, 10},
	         relay_case{"not under the 12th", 0, 0, 11, 0, 60},
	         relay_case{"the second stage under the current of the one before, over the speed", 1, 2, 12, 999, 41},
	         relay_case{"not at the speed", 1, 1, 12, 999, 40},
	         relay_case{"nor at the current", 1, 1, 12, 1000, 41},
	         relay_case{"the third by the current", 2, 3, 12, 899, 10},
	         relay_case{"the fourth by both", 3, 4, 12, 899, 81},
	         relay_case{"not at the speed", 3, 3, 12, 899, 80},
	         relay_case{"none past it", 4, 4, 12, 0, 120},
	         relay_case{"none down from the 12th position up", 2, 2, 12, 5000, 10},
	         relay_case{"under it the fourth down over the current", 4, 3, 11, 1801, 49},
	         relay_case{"not at it", 4, 4, 11, 1800, 49},
	         relay_case{"nor from 50 km/h up", 4, 4, 11, 5000, 50},
	         relay_case{"the third over the current of the fourth, under its own speed", 3, 2, 11, 1801, 49},
	         relay_case{"not at the current", 3, 3, 11, 1800, 49},
	         relay_case{"the second over the current", 2, 1, 11, 2001, 49},
	         relay_case{"the first over the current of the second, under its own speed", 1, 0, 11, 2001, 34},
	         relay_case{"not at the speed", 1, 1, 11, 2001, 35},
	         relay_case{"no more than two stages under the 11th position", 4, 2, 10, 0, 120},
	         relay_case{"two at the 8th", 2, 2, 8, 0, 120},
	         relay_case{"none under it", 2, 0, 7, 0, 120},
	     }) {
		check(loco, tried);
	}
}

TEST_CASE("shunt field relays: the kinds which do nothing by themselves") {
	// 3 and 4 without the keys of their relays (ShuntCurrentBlock, ShuntResistanceOn), and a number no kind has
	for (auto const relay : {3, 4, 99}) {
		CAPTURE(relay);
		auto loco{locomotive(relay, by_current)};
		check(loco, {"no stage up", 0, 0, 15, 0, 120});
		check(loco, {"nor down", 3, 3, 0, 9000, 0});
	}
}
