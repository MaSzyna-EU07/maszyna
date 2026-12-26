#include "stdafx.h"
#include "doctest.h"
#include "world/switchspeed.h"

// the speed limits of the two paths of a switch (world/switchspeed.h): "velocity" as it always was read, the optional
// "velocitystraight" of the main path over it

namespace ss = switch_speed;

TEST_CASE("switch speed: velocity alone limits the paths as it always did") {
	SUBCASE("none") {
		ss::Entries const speeds{-1.f, -1.f};
		CHECK(ss::PathLimit(speeds, 0) == -1.f);
		CHECK(ss::PathLimit(speeds, 1) == -1.f);
		CHECK(ss::EventCap(speeds, 0) == -1.f);
		CHECK(ss::EventCap(speeds, 1) == -1.f);
	}
	SUBCASE("above 0: both paths") {
		ss::Entries const speeds{60.f, -1.f};
		CHECK(ss::PathLimit(speeds, 0) == 60.f);
		CHECK(ss::PathLimit(speeds, 1) == 60.f);
		CHECK(ss::EventCap(speeds, 0) == 60.f);
		CHECK(ss::EventCap(speeds, 1) == 60.f);
	}
	SUBCASE("-2 and below: the diverging path only") {
		ss::Entries const speeds{-40.f, -1.f};
		CHECK(ss::PathLimit(speeds, 0) == -1.f);
		CHECK(ss::PathLimit(speeds, 1) == 40.f);
		CHECK(ss::EventCap(speeds, 0) == -1.f);
		CHECK(ss::EventCap(speeds, 1) == 40.f);
	}
}

TEST_CASE("switch speed: velocitystraight limits the main path, velocity the diverging one") {
	ss::Entries const speeds{-40.f, 100.f};
	CHECK(ss::PathLimit(speeds, 0) == 100.f);
	CHECK(ss::PathLimit(speeds, 1) == 40.f);
	CHECK(ss::EventCap(speeds, 0) == 100.f);
	CHECK(ss::EventCap(speeds, 1) == 40.f);
	SUBCASE("with no velocity the diverging path has no limit") {
		ss::Entries const main{-1.f, 80.f};
		CHECK(ss::PathLimit(main, 1) == -1.f);
		CHECK(ss::EventCap(main, 1) == -1.f);
	}
}

TEST_CASE("switch speed: the entries written for the limits of the two paths read back as them") {
	struct limits {
		float main;
		float diverging;
	};
	for (auto const [main, diverging] : {limits{-1.f, -1.f}, limits{60.f, 60.f}, limits{-1.f, 40.f}, limits{100.f, 40.f}, limits{40.f, -1.f}, limits{40.f, 60.f}}) {
		CAPTURE(main);
		CAPTURE(diverging);
		auto const entries{ss::EntriesFor(main, diverging)};
		CHECK(ss::PathLimit(entries, 0) == main);
		CHECK(ss::PathLimit(entries, 1) == diverging);
	}
	// a release which doesn't read velocitystraight keeps the limit of the diverging path
	CHECK(ss::EntriesFor(100.f, 40.f).velocity == -40.f);
	// the same limit on both: velocity alone, as before
	CHECK(ss::EntriesFor(60.f, 60.f).straight == -1.f);
	CHECK(ss::EntriesFor(-1.f, 40.f).straight == -1.f);
}
