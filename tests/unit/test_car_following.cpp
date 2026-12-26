#include "stdafx.h"
#include "doctest.h"

#include "vehicle/carfollowing.h"
#include "drive.h"

#include <algorithm>
#include <cmath>

// the AI driver of a road vehicle behind another one going the same way (vehicle/carfollowing.h)

namespace {

struct run {
	double closest{1e9}; // [m] the least gap on the way
	double speed{0.0}; // [km/h] the speed of the follower at the end
	double gap{0.0}; // [m] the gap at the end
};

// a follower going at Own [km/h] Gap [m] behind one going steadily at Ahead [km/h], for Time [s]: it takes the advice once in
// Reaction [s], brakes with what the advice asks for, and otherwise speeds up at 1.5 m/s² up to the speed it may go at, at most
// Limit [km/h], or brakes comfortably down to it, as the AI does with VelDesired
run follow_for(double Own, double const Ahead, double Gap, double const Time, double const Reaction = 0.1, double const Limit = 70.0) {
	auto constexpr step{0.01};
	run result;
	car_following::Advice advice;
	auto since{Reaction};
	auto const steps{static_cast<int>(std::ceil(Time / step))};
	for (auto count{0}; count < steps; ++count) {
		if (since >= Reaction) {
			advice = car_following::Follow(Own, Ahead, Gap);
			since = 0.0;
		}
		since += step;
		auto acceleration{advice.acceleration};
		if (acceleration == 0.0) {
			auto const cap{std::min(advice.velocity, Limit)};
			if (Own > cap + 1.0) {
				acceleration = -car_following::comfortableBraking;
			} else if (Own < cap) {
				acceleration = 1.5;
			}
		}
		Own = std::max(Own + 3.6 * acceleration * step, 0.0);
		Gap += (Ahead - Own) / 3.6 * step;
		result.closest = std::min(result.closest, Gap);
	}
	result.speed = Own;
	result.gap = Gap;
	return result;
}

} // namespace

TEST_CASE("car following: no braking for one going as fast or faster") {
	CHECK(car_following::Follow(50.0, 50.0, 10.0).acceleration == 0.0);
	CHECK(car_following::Follow(40.0, 60.0, 5.0).acceleration == 0.0);
	CHECK(car_following::Follow(0.0, 0.0, 1.0).acceleration == 0.0);
}

TEST_CASE("car following: at200 behind a slower one the car may go fast and needn't brake") {
	auto const advice{car_following::Follow(70.0, 27.0, 400.0)};
	CHECK(advice.acceleration == 0.0);
	CHECK(advice.velocity > 150.0);
}

TEST_CASE("car following: closing in on a slower one it brakes early and gently") {
	// the cars of $tomaszewo_eie1411.scn: 70 km/h behind one at 27 km/h
	auto const at200{car_following::Follow(70.0, 27.0, 200.0)};
	auto const at100{car_following::Follow(70.0, 27.0, 100.0)};
	CHECK(at200.acceleration < 0.0);
	CHECK(at200.acceleration > -car_following::comfortableBraking / 2.0);
	CHECK(at100.acceleration < at200.acceleration);
	CHECK(at100.acceleration > -car_following::comfortableBraking);
}

TEST_CASE("car following: too close for a gentle stop it brakes as hard as it may, and no harder") {
	// 72 km/h 20 m behind one at 18.5 km/h, as the AI of the cars found itself before
	auto const advice{car_following::Follow(72.0, 18.5, 20.0)};
	CHECK(advice.acceleration == doctest::Approx(-car_following::hardestBraking));
	CHECK(car_following::Follow(72.0, 18.5, 1.0).acceleration == doctest::Approx(-car_following::hardestBraking));
}

TEST_CASE("car following: within the gap it keeps it may go no faster than the one ahead") {
	auto const ahead{30.0};
	auto const kept{car_following::standstillGap + ahead / 3.6 * car_following::timeGap};
	CHECK(car_following::Follow(30.0, ahead, kept).velocity == doctest::Approx(ahead));
	// inside it a little slower, to open it again within the time gap
	CHECK(car_following::Follow(30.0, ahead, kept - 1.0).velocity == doctest::Approx(ahead - 3.6 / car_following::timeGap));
	CHECK(car_following::Follow(30.0, ahead, kept + 10.0).velocity > ahead);
}

TEST_CASE("car following: at the edge of the gap it keeps the braking is reckoned over the room that is really left") {
	// a 73a stopping and going 3.65 m behind a tractor at 3 km/h on Tomaszewo (tomaszewo_roj44212): reckoned over a floor of 1 m
	// of room it braked at 1.58 m/s² there, didn't stop in time and ran into the tractor at 15 km/h
	CHECK(car_following::Follow(9.4, 3.0, 3.65).acceleration < -3.5);
	// at 32 km/h behind one at 30 it brakes hard just outside the 14.5 m kept, not at all just inside it
	auto const ahead{30.0};
	auto const kept{car_following::standstillGap + ahead / 3.6 * car_following::timeGap};
	CHECK(car_following::Follow(ahead + 2.0, ahead, kept + 0.01).acceleration == doctest::Approx(-car_following::hardestBraking));
	CHECK(car_following::Follow(ahead + 2.0, ahead, kept - 0.01).acceleration > -car_following::comfortableBraking / 2.0);
}

TEST_CASE("car following: a car that came into the gap a little faster opens it again") {
	// 34 km/h right at the 14.5 m kept behind one at 30: going at the speed of the one ahead inside the gap, its gap ran down to
	// 2.2 m in 120 s
	auto const ahead{30.0};
	auto const kept{car_following::standstillGap + ahead / 3.6 * car_following::timeGap};
	auto const result{follow_for(34.0, ahead, kept, 120.0)};
	CHECK(result.closest > car_following::standstillGap);
	CHECK(result.gap == doctest::Approx(kept).epsilon(0.1));
}

TEST_CASE("car following: a little inside the gap it keeps and a little faster, it eases off rather than stamps on the brake") {
	auto const ahead{30.0};
	auto const kept{car_following::standstillGap + ahead / 3.6 * car_following::timeGap};
	auto const advice{car_following::Follow(ahead + 2.0, ahead, kept - 2.0)};
	CHECK(advice.acceleration > -car_following::comfortableBraking / 2.0);
}

TEST_CASE("car following: a car coming up at 70 km/h on one at 27 km/h falls in behind it without touching it") {
	auto const result{follow_for(70.0, 27.0, 250.0, 120.0)};
	CHECK(result.closest > car_following::standstillGap);
	CHECK(result.speed == doctest::Approx(27.0).epsilon(0.05));
	// at about the gap it keeps at that speed
	CHECK(result.gap == doctest::Approx(car_following::standstillGap + 27.0 / 3.6 * car_following::timeGap).epsilon(0.25));
}

TEST_CASE("car following: a car at 60 km/h stops short of one standing ahead") {
	auto const result{follow_for(60.0, 0.0, 120.0, 60.0)};
	CHECK(result.speed == doctest::Approx(0.0));
	CHECK(result.closest > 0.5);
	CHECK(result.closest <= car_following::standstillGap + 0.5);
}

TEST_CASE("car following: a slow reaction of the AI (0.5 s) still keeps it off the one ahead") {
	auto const result{follow_for(70.0, 27.0, 250.0, 120.0, 0.5)};
	CHECK(result.closest > 0.5);
}

TEST_CASE("car_following: right behind one setting off, it may go no faster than that one") {
	// clikox on Tomaszewo stood 3 m behind a4xld setting off at 5 km/h and was let go at 30 km/h: the precaution for trains looks
	// only at a vehicle ahead not notably faster
	auto const advice{car_following::Follow(0.0, 5.1, 3.1)};
	CHECK(advice.velocity <= 5.1);
	CHECK(advice.velocity > 0.0);
	CHECK(advice.acceleration == doctest::Approx(0.0));
}


TEST_CASE("car following: the AI holds the traction of a road vehicle to a brisk acceleration, whatever force its data gives") {
	// the bus at full power on a level road for 5 s, the traction held to Cap [m/s²] (0: not held); what it gains [km/h]
	auto const gain = [](double const Cap) {
		test::reseed_random();
		test::vehicle bus{test::definition::fiz("road/man/nl293"), 0.0, "bus", 1};
		test::track const road{0.6, 0.0, 0.0, 2};
		auto driven{test::driving(bus)};
		REQUIRE(test::start_up(driven, road));
		test::release_brakes(driven.cab);
		while (driven.controlling.IncMainCtrl(1)) {
			// up to the last position
		}
		driven.controlling.AccelerationCap(Cap);
		auto const before{std::abs(bus.speed())};
		driven.run(5.0, road);
		return std::abs(bus.speed()) - before;
	};
	// it speeds up harder than the cap without it (about 26 km/h), and no harder than the cap with it: 0.5 m/s² for 5 s is 9 km/h
	CHECK(gain(0.0) > 15.0);
	auto const held{gain(0.5)};
	CHECK(held > 7.0);
	CHECK(held <= 9.0);
	// the AI's own cap leaves a car the speeding up of one in traffic
	CHECK(car_following::briskAcceleration >= 2.0);
	CHECK(car_following::briskAcceleration <= 4.0);
}
