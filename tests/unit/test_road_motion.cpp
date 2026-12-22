#include "stdafx.h"
#include "doctest.h"

#include "physics/roadmotion.h"

#include <cmath>

// physics.roadsimple: the light model of a road vehicle the AI drives (physics/roadmotion.h), the rule alone

namespace {

struct run {
	double speed{0.0}; // [m/s] at the end
	double fastest{0.0}; // [m/s] on the way
	double distance{0.0}; // [m]
	double hardest{0.0}; // [m/s²] the hardest braking on the way, positive
	double quickest{0.0}; // [m/s²] the quickest speeding up on the way
};

// a vehicle going at Speed [m/s] for Time [s] in steps of Dt [s], by one demand all the time
run go(double Speed, road_motion::Demand const &Demand, road_motion::Limits const &Limits, double const Time, double const Dt = 0.01) {
	run result;
	auto const steps{static_cast<int>(std::lround(Time / Dt))};
	for (auto count{0}; count < steps; ++count) {
		auto const acceleration{road_motion::Acceleration(Speed, Demand, Limits, Dt)};
		auto const before{Speed};
		Speed += acceleration * Dt;
		result.distance += (before + Speed) * 0.5 * Dt;
		result.fastest = std::max(result.fastest, Speed);
		result.hardest = std::max(result.hardest, -acceleration);
		result.quickest = std::max(result.quickest, acceleration);
	}
	result.speed = Speed;
	return result;
}

road_motion::Demand speed_up(double const Speedkmh, double const Acceleration = 2.0) {
	return {Speedkmh / 3.6, Acceleration, true};
}

} // namespace

TEST_CASE("road motion: the limits come from the mass and the top speed, not from the tractive force of the .fiz") {
	auto const car{road_motion::LimitsOf(580.0, 120.0)}; // 73a.fiz, Ftmax 82.4 kN
	CHECK(car.acceleration == doctest::Approx(road_motion::lightAcceleration));
	CHECK(car.braking == doctest::Approx(road_motion::lightBraking));
	CHECK(car.speed == doctest::Approx(120.0 / 3.6));
	auto const bus{road_motion::LimitsOf(12000.0, 90.0)}; // nl293.fiz
	CHECK(bus.acceleration == doctest::Approx(road_motion::heavyAcceleration));
	CHECK(bus.braking == doctest::Approx(road_motion::heavyBraking));
	auto const van{road_motion::LimitsOf(6000.0, 90.0)};
	CHECK(van.acceleration < car.acceleration);
	CHECK(van.acceleration > bus.acceleration);
	CHECK(van.braking < car.braking);
	CHECK(van.braking > bus.braking);
}

TEST_CASE("road motion: a car told 2 m/s² up to 30 km/h gets there in about 4 s and goes no faster") {
	auto const limits{road_motion::LimitsOf(580.0, 120.0)};
	auto const result{go(0.0, speed_up(30.0), limits, 10.0)};
	CHECK(result.fastest <= doctest::Approx(30.0 / 3.6));
	CHECK(result.speed == doctest::Approx(30.0 / 3.6));
	CHECK(result.quickest <= doctest::Approx(2.0));
	// 4.2 s at 2 m/s² (a little more as the engine gives less with the speed), then 30 km/h
	CHECK(result.distance == doctest::Approx(8.33 * 10.0 - 8.33 * 8.33 / 4.0).epsilon(0.03));
}

TEST_CASE("road motion: however long the driver takes to decide again, the speed comes up to what it allowed and no further") {
	// the AI decided once a frame, about 0.5 s of the test mode, and the throttle it left on took a car past the speed it allowed
	auto const limits{road_motion::LimitsOf(990.0, 167.0)};
	for (auto const dt : {0.01, 0.1, 0.5, 2.0}) {
		CAPTURE(dt);
		auto const result{go(20.0 / 3.6, speed_up(26.0, 2.0), limits, 6.0, dt)};
		CHECK(result.fastest <= doctest::Approx(26.0 / 3.6));
		CHECK(result.speed == doctest::Approx(26.0 / 3.6));
	}
}

TEST_CASE("road motion: no faster than the vehicle can") {
	SUBCASE("asked for more than it has, it speeds up with what it has") {
		auto const limits{road_motion::LimitsOf(12000.0, 90.0)};
		auto const result{go(0.0, speed_up(50.0, 2.0), limits, 1.0)};
		CHECK(result.quickest <= doctest::Approx(road_motion::heavyAcceleration));
	}
	SUBCASE("near its top speed it speeds up hardly at all, and never past it") {
		auto const limits{road_motion::LimitsOf(1000.0, 60.0)};
		auto const result{go(0.0, speed_up(200.0, 2.0), limits, 30.0)};
		CHECK(result.fastest < 60.0 / 3.6);
		CHECK(result.speed > 58.0 / 3.6);
	}
}

TEST_CASE("road motion: braking") {
	auto const limits{road_motion::LimitsOf(990.0, 167.0)};
	SUBCASE("it brakes with what the driver asks for, to a stand and not back") {
		auto const result{go(50.0 / 3.6, {50.0 / 3.6, -3.0, false}, limits, 10.0)};
		CHECK(result.hardest == doctest::Approx(3.0));
		CHECK(result.speed == 0.0);
		// 13.9 m/s at 3 m/s²
		CHECK(result.distance == doctest::Approx(13.89 * 13.89 / 6.0).epsilon(0.01));
	}
	SUBCASE("no harder than the vehicle can") {
		auto const result{go(50.0 / 3.6, {50.0 / 3.6, -20.0, false}, limits, 10.0)};
		CHECK(result.hardest == doctest::Approx(road_motion::lightBraking));
		CHECK(result.speed == 0.0);
	}
	SUBCASE("told to stand, it brakes at least as an ordinary stop does") {
		auto const result{go(30.0 / 3.6, {0.0, -0.05, false}, limits, 0.5)};
		CHECK(result.hardest == doctest::Approx(road_motion::standBraking));
	}
	SUBCASE("a standing one stays standing") {
		auto const result{go(0.0, {0.0, -2.0, false}, limits, 5.0)};
		CHECK(result.fastest == 0.0);
		CHECK(result.speed == 0.0);
	}
}

TEST_CASE("road motion: without power it rolls and slows down a little") {
	auto const limits{road_motion::LimitsOf(990.0, 167.0)};
	SUBCASE("the driver gives no power") {
		auto const result{go(50.0 / 3.6, {50.0 / 3.6, 0.0, false}, limits, 10.0)};
		CHECK(result.speed == doctest::Approx(50.0 / 3.6 - road_motion::coasting * 10.0));
	}
	SUBCASE("faster than it may go, with power on: it rolls down to that speed and holds it") {
		auto const result{go(60.0 / 3.6, speed_up(50.0), limits, 60.0)};
		CHECK(result.hardest == doctest::Approx(road_motion::coasting));
		CHECK(result.speed == doctest::Approx(50.0 / 3.6));
	}
	SUBCASE("asked to speed up but held by a stop ahead, it doesn't set off") {
		auto const result{go(0.0, {30.0 / 3.6, 1.0, false}, limits, 5.0)};
		CHECK(result.fastest == 0.0);
	}
}

TEST_CASE("road motion: no step at all, no change") {
	auto const limits{road_motion::LimitsOf(990.0, 167.0)};
	CHECK(road_motion::Acceleration(10.0, speed_up(50.0), limits, 0.0) == 0.0);
}
