#include "stdafx.h"
#include "doctest.h"

#include "world/Event.h"

#include <array>
#include <cmath>

// the free event of an isolated section (TIsolated::Modify): a section entered and left in one step, as a fast train or a consist
// going kinematically with physics.lod leaves it, has its busy event, which may have a delay, still in the queue when the free one is
// added. event_manager::AddToQuery() puts the free one at Delay + its own delay + now and behind the events of an equal or earlier
// time, so the delay given by QueueDelayBehind() has to bring it to the time of the busy one at least, or a script sees the section
// freed and then taken for good. the queue itself isn't in the unit tests' build, so its time is worked out here the way
// AddToQuery() does it

namespace {

// the time AddToQuery() gives an event with its own delay Own, added at Now with Delay
double launchTime(double const Delay, double const Own, double const Now) {
	return Delay + std::abs(Own) + Now;
}

} // namespace

TEST_CASE("isolated section: the free event added without a delay ran before the busy event still in the queue") {
	auto const now{100.0};
	auto const busy{now + 0.001}; // the delay of busy as the dispatcher scripts have it
	CHECK(launchTime(0.0, 0.0, now) < busy);
	CHECK(launchTime(QueueDelayBehind(busy, now), 0.0, now) >= busy);
}

TEST_CASE("isolated section: the free event goes behind the busy event at any time of the simulation") {
	auto const delays{std::to_array({0.001, 0.25, 1.0, 2.0, 7.3, 60.0})};
	auto now{0.0};
	while (now < 400000.0) {
		for (auto const delay : delays) {
			auto const busy{now + delay};
			CHECK(launchTime(QueueDelayBehind(busy, now), 0.0, now) >= busy);
		}
		now = now * 1.37 + 0.123;
	}
}

TEST_CASE("isolated section: a busy event due already adds no delay to the free one") {
	CHECK(QueueDelayBehind(99.5, 100.0) == 0.0);
	CHECK(QueueDelayBehind(100.0, 100.0) == 0.0);
	CHECK(QueueDelayBehind(102.0, 100.0) == 2.0);
}
