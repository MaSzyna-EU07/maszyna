#include "stdafx.h"
#include "doctest.h"

#include "simulation/scenarioshift.h"

// the shift of the hours of the scenario, kept in hours, in the minutes the clock, the timetables and the launchers go by

TEST_CASE("scenario shift: a scenario asked to start at any minute of the day starts at it") {
	for (auto const scenario : {0, 8 * 60, 10 * 60 + 30, 23 * 60 + 59}) {
		for (auto asked = 0; asked < 24 * 60; ++asked) {
			// as the loader of the scenery works it out, from the time the setting gives in hours (state_serializer::init_time())
			auto const hours{static_cast<float>(asked / 60) + static_cast<float>(asked % 60) / 60.0f};
			auto const fromsetting{(hours * 60 - static_cast<float>(scenario)) / 60.f};
			CAPTURE(scenario);
			CAPTURE(asked);
			CHECK(scenario + scenario_shift::Minutes(fromsetting) == asked);
			// and from the clock of the system
			CHECK(scenario + scenario_shift::Minutes(static_cast<float>(asked - scenario) / 60.f) == asked);
		}
	}
}

TEST_CASE("scenario shift: less than half a minute is none") {
	CHECK(scenario_shift::Minutes(0.f) == 0);
	CHECK(scenario_shift::Minutes(0.005f) == 0);
	CHECK(scenario_shift::Minutes(-0.005f) == 0);
}
