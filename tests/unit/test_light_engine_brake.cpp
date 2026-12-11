#include "stdafx.h"
#include "doctest.h"

#include "vehicle/lightenginebrake.h"

// which consists the AI brakes as a light engine, with the independent brake of the occupied vehicle (TController::IncBrake())

using light_engine_brake::neighbour;
using light_engine_brake::reaches;

namespace {
auto const none{neighbour{}};
auto const powered_by_control{neighbour{true, true, true}};
auto const wagon_by_control{neighbour{true, true, false}};
auto const powered_by_screw{neighbour{true, false, true}};
} // namespace

TEST_CASE("light engine brake: a locomotive on its own is a light engine") {
	CHECK(reaches(none, false));
	CHECK(reaches(none, true));
}

TEST_CASE("light engine brake: two locomotives coupled by control are a train unless the brake is blended over them") {
	// eu07/maszyna#733: two EU07 in multiple, braked by the independent brake of the occupied one only, ran past a
	// signal at stop slowing at half the rate of one EU07
	CHECK_FALSE(reaches(powered_by_control, false));
	// induction motor vehicles spread their braking over the vehicles coupled to them by control
	CHECK(reaches(powered_by_control, true));
}

TEST_CASE("light engine brake: an unpowered vehicle or a coupling without control makes a train") {
	CHECK_FALSE(reaches(wagon_by_control, false));
	CHECK_FALSE(reaches(wagon_by_control, true));
	CHECK_FALSE(reaches(powered_by_screw, false));
	CHECK_FALSE(reaches(powered_by_screw, true));
}
