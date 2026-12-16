#include "stdafx.h"
#include "doctest.h"

#include "vehicle/lightenginebrake.h"

// which consists the AI brakes as a light engine, with the independent brake of the occupied vehicle (TController::IncBrake())

using light_engine_brake::IndependentBrake;
using light_engine_brake::LightEngineSide;
using light_engine_brake::Neighbour;
using light_engine_brake::TrainBrakeActs;

namespace {
auto const none{Neighbour{}};
auto const poweredByControl{Neighbour{true, true, true}};
auto const wagonByControl{Neighbour{true, true, false}};
auto const poweredByScrew{Neighbour{true, false, true}};
} // namespace

// constexpr in earnest: Clang takes a constexpr function which no constant expression can call for an error
static_assert(TrainBrakeActs(5.0, 5.0));
static_assert(false == IndependentBrake(false, TrainBrakeActs(5.0, 5.0)));

TEST_CASE("light engine brake: nothing coupled, or a powered vehicle coupled by control, keeps a light engine") {
	CHECK(LightEngineSide(none));
	CHECK(LightEngineSide(poweredByControl));
}

TEST_CASE("light engine brake: an unpowered vehicle or a coupling without control makes a train") {
	CHECK_FALSE(LightEngineSide(wagonByControl));
	CHECK_FALSE(LightEngineSide(poweredByScrew));
}

TEST_CASE("light engine brake: locomotives coupled by control take the train brake unless the brake is blended over them") {
	// eu07/maszyna#733: two EU07 in multiple, braked by the independent brake of the occupied one only, ran past a
	// signal at stop slowing at half the rate of one EU07
	CHECK_FALSE(IndependentBrake(false, true));
	// induction motor vehicles spread their braking over the vehicles coupled to them by control
	CHECK(IndependentBrake(true, true));
	CHECK(IndependentBrake(true, false));
}

TEST_CASE("light engine brake: locomotives coupled by control started cold keep the independent brake until the train brake acts") {
	// eu07/maszyna#733: two EU07 moving off from cold, the control reservoirs at 3.0-3.5 bar and the pipe at 5: a
	// service application of the train brake didn't brake them, and they passed a signal at stop at 34 km/h
	CHECK_FALSE(TrainBrakeActs(3.3, 5.0));
	CHECK(IndependentBrake(false, TrainBrakeActs(3.3, 5.0)));
	// charged to within the margin the charge check of a start goes by, the train brake takes over
	CHECK(TrainBrakeActs(5.0 - brake_charge::margin, 5.0));
	CHECK(TrainBrakeActs(5.0, 5.0));
	CHECK_FALSE(IndependentBrake(false, TrainBrakeActs(4.9, 5.0)));
}
