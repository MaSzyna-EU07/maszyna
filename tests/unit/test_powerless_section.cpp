#include "stdafx.h"
#include "doctest.h"
#include "vehicle/powerlesssection.h"

// the sections run without power, as the AI sees them ahead (vehicle/powerlesssection.h)

using powerless_section::AskedBy;
using powerless_section::Before;
using powerless_section::Running;

TEST_CASE("the attribute overhead of a track asks for running without current, above zero with the pantographs down") {
	CHECK(AskedBy(-1.f) == Running::usual);
	CHECK(AskedBy(0.f) == Running::coasting);
	CHECK(AskedBy(60.f) == Running::lowered);
}

TEST_CASE("the current is shut off a few seconds before a section, the pantographs are lowered earlier") {
	// 72 km/h: 20 m/s
	CHECK(Before(Running::coasting, 500.0, 72.0) == Running::usual);
	CHECK(Before(Running::coasting, 110.0, 72.0) == Running::usual);
	CHECK(Before(Running::coasting, 90.0, 72.0) == Running::coasting);
	CHECK(Before(Running::lowered, 260.0, 72.0) == Running::usual);
	CHECK(Before(Running::lowered, 200.0, 72.0) == Running::lowered);
	CHECK(Before(Running::usual, 10.0, 72.0) == Running::usual);
	// the head on it
	CHECK(Before(Running::coasting, 0.0, 72.0) == Running::coasting);
	CHECK(Before(Running::lowered, 0.0, 72.0) == Running::lowered);
}

TEST_CASE("a train standing or crawling before a section, or with its head on it, keeps its power to get through") {
	CHECK(Before(Running::coasting, 5.0, 0.0) == Running::usual);
	CHECK(Before(Running::coasting, 0.0, 0.0) == Running::usual);
	CHECK(Before(Running::lowered, 5.0, 15.0) == Running::usual);
}
