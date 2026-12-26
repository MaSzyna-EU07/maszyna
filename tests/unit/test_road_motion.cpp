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

// a vehicle going at Speed [m/s] for Time [s] in steps of Dt [s], by one demand all the time, Outside [m/s²] what the slope and
// the resistance give it along its way
run go(double Speed, road_motion::Demand const &Demand, road_motion::Limits const &Limits, double const Time, double const Dt = 0.01, double const Outside = 0.0) {
	run result;
	auto const steps{static_cast<int>(std::lround(Time / Dt))};
	for (auto count{0}; count < steps; ++count) {
		auto const acceleration{road_motion::Acceleration(Speed, Demand, Limits, Dt, Outside)};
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

// a vehicle and its driver, who looks at it every 0.5 s (a decision of the AI in the test mode) and gives power by
// road_motion::GivesPower() from what it sees then; the steps of the physics between are of 0.02 s, as in the test mode
struct driven {
	double speed{0.0}; // [m/s] at the end
	double slowest{1.0e9}; // [m/s] after the settling time
	double fastest{0.0}; // [m/s] after the settling time
	double fastestBefore{0.0}; // [m/s] before it
	int swings{0}; // how often the acceleration changed its sign after the settling time
};

struct ride {
	double allowed; // [m/s] the speed the driver allows
	double asked; // [m/s²] what it asks for
	double grade; // the rise of the road along its way, below 0 down a hill
	double time; // [s] how long it takes
	double settle; // [s] how much of it isn't measured yet
	double speed{0.0}; // [m/s] at the start
};

// Sees the time [s] -> what the driver sees then (road_motion::Driver)
template <typename Seen>
driven drive(road_motion::Limits const &Limits, ride const &Ride, Seen const &Sees) {
	auto speed{Ride.speed};
	auto constexpr decision{0.5};
	auto constexpr dt{0.02};
	driven result;
	road_motion::Demand demand;
	auto sign{0};
	auto const steps{static_cast<int>(std::lround(Ride.time / dt))};
	auto const every{static_cast<int>(std::lround(decision / dt))};
	for (auto count{0}; count < steps; ++count) {
		auto const time{count * dt};
		if (count % every == 0) {
			demand = {Ride.allowed, Ride.asked, road_motion::GivesPower(Sees(time))};
		}
		// the slope, and the resistance of the air of a car: about 0.3 x 2 m² for 1200 kg
		auto const outside{-9.81 * Ride.grade - 0.0005 * speed * speed};
		auto const acceleration{road_motion::Acceleration(speed, demand, Limits, dt, outside)};
		speed += acceleration * dt;
		if (time < Ride.settle) {
			result.fastestBefore = std::max(result.fastestBefore, speed);
			continue;
		}
		result.slowest = std::min(result.slowest, speed);
		result.fastest = std::max(result.fastest, speed);
		int now{0};
		if (acceleration > 1.0e-9)
			now = 1;
		else if (acceleration < -1.0e-9)
			now = -1;
		if (now != 0) {
			result.swings += (sign != 0 && now != sign) ? 1 : 0;
			sign = now;
		}
	}
	result.speed = speed;
	return result;
}

road_motion::Driver ready() {
	road_motion::Driver driver;
	driver.engine = true;
	driver.asks = true;
	return driver;
}

road_motion::Demand speed_up(double const Speedkmh, double const Acceleration = 2.0) {
	return {Speedkmh / 3.6, Acceleration, true};
}

} // namespace

TEST_CASE("road motion: the limits come from the mass and the top speed, not from the tractive force of the .fiz") {
	auto const car{road_motion::LimitsOf(580.0, 120.0)}; // 73a.fiz, Ftmax 82.4 kN
	CHECK(car.acceleration == doctest::Approx(road_motion::lightAcceleration));
	CHECK(car.power == doctest::Approx(road_motion::lightPower));
	CHECK(car.braking == doctest::Approx(road_motion::lightBraking));
	CHECK(car.speed == doctest::Approx(120.0 / 3.6));
	auto const bus{road_motion::LimitsOf(12000.0, 90.0)}; // nl293.fiz
	CHECK(bus.acceleration == doctest::Approx(road_motion::heavyAcceleration));
	CHECK(bus.power == doctest::Approx(road_motion::heavyPower));
	CHECK(bus.braking == doctest::Approx(road_motion::heavyBraking));
	auto const van{road_motion::LimitsOf(6000.0, 90.0)};
	CHECK(van.acceleration < car.acceleration);
	CHECK(van.acceleration > bus.acceleration);
	CHECK(van.power < car.power);
	CHECK(van.power > bus.power);
	CHECK(van.braking < car.braking);
	CHECK(van.braking > bus.braking);
}

TEST_CASE("road motion: the engine pushes by its power at speed, by the lowest gear below") {
	auto const car{road_motion::LimitsOf(1000.0, 170.0)};
	CHECK(road_motion::Traction(0.0, car) == doctest::Approx(road_motion::lightDrive));
	CHECK(road_motion::Traction(5.0, car) == doctest::Approx(road_motion::lightDrive));
	// 45 W/kg at 72 km/h
	CHECK(road_motion::Traction(20.0, car) == doctest::Approx(2.25));
	auto const bus{road_motion::LimitsOf(12000.0, 90.0)};
	CHECK(road_motion::Traction(5.0, bus) == doctest::Approx(road_motion::heavyDrive));
	// 12 W/kg at 60 km/h: what the train model of nl293.fiz gives the AI there, with its resistance on top
	CHECK(road_motion::Traction(60.0 / 3.6, bus) == doctest::Approx(0.72));
}

TEST_CASE("road motion: a car told 2 m/s² up to 30 km/h gets there in about 4 s and goes no faster") {
	auto const limits{road_motion::LimitsOf(580.0, 120.0)};
	auto const result{go(0.0, speed_up(30.0), limits, 10.0)};
	CHECK(result.fastest <= doctest::Approx(30.0 / 3.6));
	CHECK(result.speed == doctest::Approx(30.0 / 3.6));
	CHECK(result.quickest <= doctest::Approx(2.0));
	// 4.2 s at 2 m/s², then 30 km/h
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
	SUBCASE("at speed it speeds up by its power") {
		auto const limits{road_motion::LimitsOf(12000.0, 90.0)};
		auto const result{go(60.0 / 3.6, speed_up(80.0, 2.0), limits, 0.5)};
		CHECK(result.quickest <= doctest::Approx(0.72));
		CHECK(result.quickest > 0.68);
	}
	SUBCASE("never past its top speed, whatever the driver allows") {
		auto const limits{road_motion::LimitsOf(1000.0, 60.0)};
		auto const result{go(0.0, speed_up(200.0, 2.0), limits, 30.0)};
		CHECK(result.fastest <= doctest::Approx(60.0 / 3.6));
		CHECK(result.speed == doctest::Approx(60.0 / 3.6));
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

TEST_CASE("road motion: the slope and the resistance") {
	auto const bus{road_motion::LimitsOf(12000.0, 90.0)};
	auto const car{road_motion::LimitsOf(1000.0, 170.0)};
	// 5 % up, and the resistance of a bus at 40 km/h
	auto const uphill{-9.81 * 0.05 - 0.06};
	SUBCASE("the engine makes up for them: up a hill a bus holds the speed its driver allows") {
		auto const result{go(40.0 / 3.6, speed_up(40.0), bus, 30.0, 0.01, uphill)};
		CHECK(result.speed == doctest::Approx(40.0 / 3.6));
	}
	SUBCASE("as far as it can: up a steep one it slows down to what its power holds") {
		// 12 % up: 1.18 m/s², which 12 W/kg hold at 10 m/s
		auto const result{go(50.0 / 3.6, speed_up(50.0), bus, 120.0, 0.01, -9.81 * 0.12)};
		CHECK(result.speed == doctest::Approx(12.0 / (9.81 * 0.12)).epsilon(0.02));
	}
	SUBCASE("up a hill it speeds up as its driver asks while its engine has the power for it, slower when it hasn't") {
		// from standing the lowest gear takes the slope too
		auto const start{go(0.0, speed_up(50.0, 1.0), bus, 3.0, 0.01, -9.81 * 0.05)};
		CHECK(start.speed == doctest::Approx(3.0));
		// at 50 km/h 12 W/kg give 0.86 m/s², of which the slope takes 0.49
		auto const flat{go(50.0 / 3.6, speed_up(80.0, 1.0), bus, 0.1)};
		auto const hill{go(50.0 / 3.6, speed_up(80.0, 1.0), bus, 0.1, 0.01, -9.81 * 0.05)};
		CHECK(flat.quickest == doctest::Approx(12.0 * 3.6 / 50.0).epsilon(0.01));
		CHECK(hill.quickest == doctest::Approx(12.0 * 3.6 / 50.0 - 9.81 * 0.05).epsilon(0.01));
	}
	SUBCASE("down a hill, with the power on, the driver holds the speed it allows with the brakes") {
		auto const result{go(40.0 / 3.6, speed_up(40.0), car, 30.0, 0.01, 9.81 * 0.06)};
		CHECK(result.fastest <= doctest::Approx(40.0 / 3.6));
		CHECK(result.speed == doctest::Approx(40.0 / 3.6));
	}
	SUBCASE("down a hill, with neither power nor the brakes, it speeds up") {
		auto const result{go(40.0 / 3.6, {40.0 / 3.6, 0.0, false}, car, 10.0, 0.01, 9.81 * 0.06)};
		CHECK(result.speed == doctest::Approx(40.0 / 3.6 + (9.81 * 0.06 - road_motion::coasting) * 10.0));
	}
	SUBCASE("the brakes give what the driver asks for, the slope in") {
		auto const down{go(50.0 / 3.6, {50.0 / 3.6, -3.0, false}, car, 1.0, 0.01, 9.81 * 0.06)};
		CHECK(down.hardest == doctest::Approx(3.0));
		// up a hill the slope alone slows it down more than the driver asks for: no brakes, the slope
		auto const up{go(50.0 / 3.6, {50.0 / 3.6, -0.5, false}, car, 1.0, 0.01, -9.81 * 0.1)};
		CHECK(up.hardest == doctest::Approx(0.981));
		// no harder than the brakes and the slope together
		auto const hard{go(50.0 / 3.6, {50.0 / 3.6, -20.0, false}, car, 0.5, 0.01, 9.81 * 0.06)};
		CHECK(hard.hardest == doctest::Approx(road_motion::lightBraking - 9.81 * 0.06));
	}
	SUBCASE("rolling without power it slows down by the resistance too") {
		auto const result{go(50.0 / 3.6, {50.0 / 3.6, 0.0, false}, car, 10.0, 0.01, -0.2)};
		CHECK(result.speed == doctest::Approx(50.0 / 3.6 - (0.2 + road_motion::coasting) * 10.0));
	}
	SUBCASE("standing on a slope, its brakes hold it") {
		auto const down{go(0.0, {0.0, 0.0, false}, car, 10.0, 0.01, 9.81 * 0.08)};
		CHECK(down.fastest == 0.0);
		// and up a slope too steep for its engine it doesn't roll back
		auto const up{go(0.0, speed_up(30.0), bus, 10.0, 0.01, -9.81 * 0.25)};
		CHECK(up.fastest == 0.0);
		CHECK(up.speed == 0.0);
	}
}

TEST_CASE("road motion: the driver gives power as it would to the controllers, the speed aside") {
	CHECK(road_motion::GivesPower(ready()));
	auto driver{ready()};
	SUBCASE("not with the engine off") {
		driver.engine = false;
	}
	SUBCASE("not when it doesn't ask to speed up") {
		driver.asks = false;
	}
	SUBCASE("not while it presses the buffers") {
		driver.pressing = true;
	}
	SUBCASE("not while it is told to wait: the warning of the closing doors and the time after") {
		driver.waiting = true;
	}
	SUBCASE("not with a door open or the permit to open one on") {
		driver.doors = true;
	}
	CHECK_FALSE(road_motion::GivesPower(driver));
}

TEST_CASE("road motion: a bus leaves a stop with its doors closed, after the warning and the wait") {
	auto const bus{road_motion::LimitsOf(12000.0, 70.0)};
	// the doors open till 5 s, then the warning and the wait after closing them till 8 s
	auto const sees{[](double const Time) {
		auto driver{ready()};
		driver.doors = Time < 5.0;
		driver.waiting = Time < 8.0;
		return driver;
	}};
	auto const result{drive(bus, {40.0 / 3.6, 1.0, 0.0, 20.0, 8.0}, sees)};
	CHECK(result.fastestBefore == 0.0);
	CHECK(result.speed > 30.0 / 3.6);
	// the same on a slope, up and down: it doesn't roll while it waits
	CHECK(drive(bus, {40.0 / 3.6, 1.0, 0.06, 20.0, 8.0}, sees).fastestBefore == 0.0);
	CHECK(drive(bus, {40.0 / 3.6, 1.0, -0.06, 20.0, 8.0}, sees).fastestBefore == 0.0);
}

TEST_CASE("road motion: deciding every 0.5 s, the driver holds the speed it allows and doesn't saw around it") {
	auto const always{[](double) { return ready(); }};
	for (auto const mass : {1200.0, 12000.0}) {
		auto const limits{road_motion::LimitsOf(mass, 120.0)};
		for (auto const grade : {0.0, 0.06, -0.06}) {
			CAPTURE(mass);
			CAPTURE(grade);
			auto const result{drive(limits, {50.0 / 3.6, 1.0, grade, 120.0, 60.0}, always)};
			CHECK(result.fastest <= doctest::Approx(50.0 / 3.6));
			CHECK(result.slowest >= doctest::Approx(50.0 / 3.6));
			CHECK(result.swings == 0);
		}
	}
	// and down a hill it comes down to it from a higher speed, by the braking of its engine (about 40 s from 70 km/h), and holds
	// it there, not above
	auto const result{drive(road_motion::LimitsOf(1200.0, 120.0), {50.0 / 3.6, 1.0, -0.06, 90.0, 50.0, 70.0 / 3.6}, always)};
	CHECK(result.fastest <= doctest::Approx(50.0 / 3.6));
	CHECK(result.slowest >= doctest::Approx(50.0 / 3.6));
}
