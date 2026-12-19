#include "stdafx.h"
#include "doctest.h"

#include "vehicle/carfollowing.h"
#include "vehicle/crossingyield.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <vector>

// the AI driver of a road vehicle at a level crossing a train comes to (vehicle/crossingyield.h)

namespace {

// a car going at Own [km/h] with its front Front [m] short of the room of the rails of a closed crossing, for Time [s]: it takes the
// advice of the stop once in Reaction [s] as speed.cpp does, brakes with what it asks for, and otherwise speeds up at 1.5 m/s² up to
// the speed it may go at, at most 70 km/h. the front where it ends, its speed, and whether it went on over the crossing
struct approach {
	double front{0.0};
	double speed{0.0};
	bool wentOn{false};
};

approach approach_for(double Own, double Front, double const Time, double const Reaction = 0.1) {
	constexpr double step{0.02};
	approach result;
	double velocity{Own / 3.6};
	double braking{0.0};
	double cap{70.0};
	double sinceAdvice{Reaction};
	bool decided{false};
	bool stopping{false};
	auto const steps{static_cast<int>(std::ceil(Time / step))};
	for (auto count{0}; count < steps; ++count) {
		sinceAdvice += step;
		if (sinceAdvice >= Reaction) {
			sinceAdvice = 0.0;
			if (false == decided || stopping) {
				stopping = crossing_yield::stops(velocity * 3.6, Front);
				decided = true;
			}
			cap = 70.0;
			braking = 0.0;
			if (stopping) {
				auto const advice{crossing_yield::advise(velocity * 3.6, Front)};
				cap = std::min(cap, std::floor(advice.velocity));
				braking = advice.acceleration;
			}
		}
		double acceleration{0.0};
		if (braking < 0.0) {
			acceleration = braking;
		} else if (velocity * 3.6 > cap + 1.0) {
			acceleration = -car_following::comfortable_braking;
		} else if (velocity * 3.6 < cap) {
			acceleration = 1.5;
		}
		velocity = std::max(0.0, velocity + acceleration * step);
		Front -= velocity * step;
	}
	result.front = Front;
	result.speed = velocity * 3.6;
	result.wentOn = Front < 0.0;
	return result;
}

} // namespace

TEST_CASE("crossing_yield: a train on the crossing closes it") {
	std::array const trains{crossing_yield::train{-1.0, 0.0}};
	CHECK(crossing_yield::closed(trains));
}

TEST_CASE("crossing_yield: no train, an open crossing") {
	std::vector<crossing_yield::train> const none;
	CHECK_FALSE(crossing_yield::closed(none));
}

TEST_CASE("crossing_yield: a train coming within the warning time closes it, one further off doesn't") {
	// 120 km/h, 600 m off: 18 s
	std::array const soon{crossing_yield::train{600.0, 120.0 / 3.6}};
	CHECK(crossing_yield::closed(soon));
	// 120 km/h, 1400 m off: 42 s
	std::array const later{crossing_yield::train{1400.0, 120.0 / 3.6}};
	CHECK_FALSE(crossing_yield::closed(later));
}

TEST_CASE("crossing_yield: a train standing near the crossing, or going away from it, leaves it open") {
	std::array const standing{crossing_yield::train{20.0, 0.0}};
	CHECK_FALSE(crossing_yield::closed(standing));
	std::array const leaving{crossing_yield::train{5.0, -15.0}};
	CHECK_FALSE(crossing_yield::closed(leaving));
}

TEST_CASE("crossing_yield: any one of the trains closes it") {
	std::array const trains{crossing_yield::train{30.0, -20.0}, crossing_yield::train{300.0, 25.0}};
	CHECK(crossing_yield::closed(trains));
}

TEST_CASE("crossing_yield: a car stops where it still can, and goes on where it can't or is on the crossing") {
	// 50 km/h, 60 m short: about 1.6 m/s²
	CHECK(crossing_yield::stops(50.0, 60.0));
	// standing short of it
	CHECK(crossing_yield::stops(0.0, crossing_yield::stop_short));
	// 50 km/h, 5 m short: 21 m/s² would be needed
	CHECK_FALSE(crossing_yield::stops(50.0, 5.0));
	// its front already in the room of the rails
	CHECK_FALSE(crossing_yield::stops(0.0, -1.0));
	CHECK_FALSE(crossing_yield::stops(10.0, 0.2));
}

TEST_CASE("crossing_yield: a car closing in stops short of the rails and stays") {
	for (double const own : {30.0, 50.0, 70.0}) {
		CAPTURE(own);
		auto const result{approach_for(own, 150.0, 60.0)};
		CHECK_FALSE(result.wentOn);
		CHECK(result.speed < 0.5);
		CHECK(result.front > crossing_yield::committed);
		CHECK(result.front < crossing_yield::stop_short + crossing_yield::creep + 0.5);
	}
}

TEST_CASE("crossing_yield: a slow car near the rails comes up to the stop") {
	auto const result{approach_for(10.0, 15.0, 30.0)};
	CHECK_FALSE(result.wentOn);
	CHECK(result.front > crossing_yield::stop_short - 0.5);
	CHECK(result.front < crossing_yield::stop_short + crossing_yield::creep + 0.5);
}

TEST_CASE("crossing_yield: a car standing near the stop doesn't creep up to it") {
	// clikox on Tomaszewo stood 3.3 m short of the room of the rails while a train went over, was let go at 5 km/h, looked again
	// only two seconds later and went into the side of the train at 13 km/h
	CHECK(crossing_yield::advise(0.0, 3.3).velocity == doctest::Approx(0.0));
	auto const result{approach_for(0.0, 3.3, 30.0, 2.0)};
	CHECK_FALSE(result.wentOn);
	CHECK(result.front == doctest::Approx(3.3));
}

TEST_CASE("crossing_yield: further off a standing car moves up to the stop") {
	CHECK(crossing_yield::advise(0.0, 20.0).velocity > 10.0);
	auto const result{approach_for(0.0, 20.0, 60.0, 2.0)};
	CHECK_FALSE(result.wentOn);
	CHECK(result.front < 10.0);
}

TEST_CASE("crossing_yield: a car too near to stop goes on over it") {
	auto const result{approach_for(60.0, 8.0, 5.0)};
	CHECK(result.wentOn);
}

TEST_CASE("crossing_yield: the gap of the stop puts the front stop_short of the rails") {
	auto const gap{crossing_yield::stopping_gap(20.0)};
	CHECK(gap - car_following::standstill_gap == doctest::Approx(20.0 - crossing_yield::stop_short));
	// standing there, it is told to stand
	CHECK(car_following::follow(0.0, 0.0, crossing_yield::stopping_gap(crossing_yield::stop_short)).velocity == doctest::Approx(0.0));
}
