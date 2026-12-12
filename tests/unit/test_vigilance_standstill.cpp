#include "stdafx.h"

#include <vector>

#include "doctest.h"
#include "drive.h"

// the vigilance device of the SM31 resets itself every 15 s standing or slow (under 30 km/h) with the direction controller
// in neutral, so that it gives no alarm (S. Weclewski, "Lokomotywy spalinowe serii SM31", p. 102-105): Security:
// StandAwareDelay and StandMaxSpeed. without them it alarms as it always did

using test::definition;
using test::vehicle;

namespace {

constexpr test::track level{0.15, 0.0};

definition sm31_standing() {
	return definition::load("sm31_book").set("Security", "StandAwareDelay", 15).set("Security", "StandMaxSpeed", 30);
}

// started up, the direction controller left in neutral or put forward
void get_ready(vehicle &Loco, bool const Forward) {
	auto const driven{test::driving(Loco)};
	REQUIRE(test::start_up(driven, level));
	for (int i = 0; i < 3 && Loco->DirActive > 0; ++i) {
		Loco->DirectionBackward();
	}
	for (int i = 0; i < 3 && Forward && Loco->DirActive <= 0; ++i) {
		Loco->DirectionForward();
	}
	REQUIRE(Loco->DirActive == (Forward ? 1 : 0));
	Loco->SecuritySystemReset();
}

// whether the vigilance device alarms in the given time, nobody acknowledging it
bool alarms(vehicle &Loco, double const Seconds) {
	for (int second = 0; second < static_cast<int>(Seconds); ++second) {
		Loco.run(1.0, level);
		if (Loco->SecuritySystem.is_vigilance_blinking()) {
			return true;
		}
	}
	return false;
}

} // namespace

TEST_CASE("vigilance standing: in neutral, rolling slowly for two minutes, no alarm") {
	vehicle loco{sm31_standing(), 10.0, "sm31", 1};
	get_ready(loco, false);
	CHECK_FALSE(alarms(loco, 120.0));
}

TEST_CASE("vigilance standing: in forward, rolling slowly, the alarm after AwareDelay as before") {
	vehicle loco{sm31_standing(), 10.0, "sm31", 1};
	get_ready(loco, true);
	CHECK(alarms(loco, 70.0));
}

TEST_CASE("vigilance standing: standing, no alarm in forward either, as before: the time counts over AwareMinSpeed only") {
	vehicle loco{sm31_standing(), 0.0, "sm31", 1};
	get_ready(loco, true);
	CHECK_FALSE(alarms(loco, 70.0));
}

TEST_CASE("vigilance standing: in neutral at speed, the alarm as before") {
	vehicle loco{sm31_standing().set("Param", "M", 5000000), 50.0, "sm31", 1};
	get_ready(loco, false);
	REQUIRE(loco.speed() > 30.0);
	CHECK(alarms(loco, 70.0));
}

TEST_CASE("vigilance standing: without the keys, in neutral rolling slowly, the alarm as before") {
	vehicle loco{definition::load("sm31_book"), 10.0, "sm31", 1};
	get_ready(loco, false);
	CHECK(alarms(loco, 70.0));
}

TEST_CASE("vigilance standing: the state of a snapshot of the builds before reads, the cab last") {
	vehicle loco{sm31_standing(), 0.0, "sm31", 1};
	auto const state{loco->SecuritySystem.state()};
	REQUIRE(state.size() == 13);
	std::vector<double> older(state.begin(), state.begin() + 10);
	older.push_back(1.0); // the cab
	loco->SecuritySystem.state(older);
	auto const read{loco->SecuritySystem.state()};
	CHECK(read.back() == 1.0);
	CHECK(read[10] == 0.0); // no time standing
}

TEST_CASE("vigilance standing: without the keys, the state of a snapshot is that of the builds before") {
	vehicle loco{definition::load("sm31_book"), 0.0, "sm31", 1};
	CHECK(loco->SecuritySystem.state().size() == 11);
}
