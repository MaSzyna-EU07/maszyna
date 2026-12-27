#include "stdafx.h"
#include "doctest.h"
#include "scenery_stubs.h"

#include "simulation/simulationtime.h"
#include "utilities/Globals.h"
#include "utilities/parser.h"
#include "world/EvLaunch.h"

#include <memory>
#include <string>

// TEventLauncher::check_activation() and what it's asked by (world/EvLaunch.cpp) as they work today: when a launcher goes off by its
// interval, by the hour and once at the start of the scenery

namespace {

// the clock of the simulation, the time a frame takes and the shift of the scenario, put back at the end
struct clock_guard {
	clock_guard() {
		Global.ScenarioTimeOffset = 0.f;
		test::delta_time() = 0.0;
	}
	~clock_guard() {
		simulation::Time.data() = time;
		test::delta_time() = delta;
		Global.ScenarioTimeOffset = offset;
	}
	clock_guard(clock_guard const &) = delete;
	clock_guard &operator=(clock_guard const &) = delete;
	SYSTEMTIME time{simulation::Time.data()};
	double delta{test::delta_time()};
	float offset{Global.ScenarioTimeOffset};
};

void set_clock(int const Hour, int const Minute) {
	simulation::Time.data().wHour = static_cast<WORD>(Hour);
	simulation::Time.data().wMinute = static_cast<WORD>(Minute);
}

std::unique_ptr<TEventLauncher> launcher(std::string const &Definition) {
	auto result{std::make_unique<TEventLauncher>(scene::node_data{})};
	cParser parser{Definition};
	result->Load(&parser);
	return result;
}

} // namespace

TEST_CASE("event launcher: one with an interval goes off each time more than it has gone by") {
	clock_guard const guard;
	auto const every{launcher("50 none -2 first end")};
	test::delta_time() = 0.5;
	// the time is counted by the calls: five make it 2.5 s, the sixth sees it's over 2 s and begins anew
	for (auto round{0}; round < 3; ++round) {
		CAPTURE(round);
		for (auto call{0}; call < 5; ++call) {
			CAPTURE(call);
			CHECK_FALSE(every->check_activation());
		}
		CHECK(every->timer() == doctest::Approx(2.5));
		CHECK(every->check_activation());
		CHECK(every->timer() == doctest::Approx(0.0));
	}
	// with the time stopped it waits
	test::delta_time() = 0.0;
	for (auto call{0}; call < 10; ++call) {
		CHECK_FALSE(every->check_activation());
	}
	// the time counted so far is put back by a snapshot of the simulation
	every->timer(2.25);
	CHECK(every->check_activation());
}

TEST_CASE("event launcher: one with the interval of 10000 goes off once, at the start") {
	clock_guard const guard;
	auto const once{launcher("50 none -10000 first end")};
	test::delta_time() = 5000.0;
	CHECK(once->check_activation());
	for (auto call{0}; call < 5; ++call) {
		CHECK_FALSE(once->check_activation());
	}
}

TEST_CASE("event launcher: one with an hour goes off once in its minute, and again the next day") {
	clock_guard const guard;
	auto const timed{launcher("-1 none 1205 first end")};
	set_clock(11, 5);
	CHECK_FALSE(timed->check_activation());
	set_clock(12, 4);
	CHECK_FALSE(timed->check_activation());
	set_clock(12, 5);
	CHECK(timed->check_activation());
	CHECK_FALSE(timed->check_activation());
	set_clock(12, 6);
	CHECK_FALSE(timed->check_activation());
	// the minute gone by, in the same hour it stays off
	set_clock(12, 5);
	CHECK_FALSE(timed->check_activation());
	// another hour makes it ready again
	set_clock(13, 5);
	CHECK_FALSE(timed->check_activation());
	set_clock(12, 5);
	CHECK(timed->check_activation());
	// a minute jumped over is missed
	auto const missed{launcher("-1 none 1205 first end")};
	set_clock(12, 4);
	CHECK_FALSE(missed->check_activation());
	set_clock(12, 6);
	CHECK_FALSE(missed->check_activation());
}

TEST_CASE("event launcher: one with no time never goes off by itself") {
	clock_guard const guard;
	auto const never{launcher("50 none 0 first end")};
	test::delta_time() = 100.0;
	for (auto hour{0}; hour < 24; ++hour) {
		CAPTURE(hour);
		set_clock(hour, 0);
		CHECK_FALSE(never->check_activation());
	}
}

TEST_CASE("event launcher: only one with an hour and no radius is a launcher of the whole scenery") {
	clock_guard const guard;
	CHECK(launcher("-1 none 1205 first end")->IsGlobal());
	CHECK(launcher("-1 none 0.5 first end")->IsGlobal());
	CHECK_FALSE(launcher("50 none 1205 first end")->IsGlobal());
	CHECK_FALSE(launcher("0 none 1205 first end")->IsGlobal());
	CHECK_FALSE(launcher("-1 none -5 first end")->IsGlobal());
	CHECK_FALSE(launcher("-1 none 0 first end")->IsGlobal());
}

TEST_CASE("event launcher: the messages of the radio aren't keys") {
	clock_guard const guard;
	for (std::string const message : {"radio_call1", "radio_call3"}) {
		CAPTURE(message);
		auto const called{launcher("50 " + message + " -5 first end")};
		CHECK(called->IsRadioActivated());
		// no key of the keyboard is asked about
		CHECK_FALSE(called->check_activation_key());
	}
	auto const none{launcher("50 none -5 first end")};
	CHECK_FALSE(none->IsRadioActivated());
	CHECK_FALSE(none->check_activation_key());
	CHECK_FALSE(launcher("50 a -5 first end")->IsRadioActivated());
}

TEST_CASE("event launcher: with no memory cell bound its condition is met") {
	clock_guard const guard;
	test::memcellQuestions().clear();
	CHECK(launcher("50 none -5 first condition cell text 1 2 end")->check_conditions());
	CHECK(launcher("50 none -5 first end")->check_conditions());
	CHECK(test::memcellQuestions().empty());
}
