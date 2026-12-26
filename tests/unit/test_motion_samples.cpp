#include "stdafx.h"
#include "doctest.h"

#include "utilities/motionsamples.h"

namespace
{

double const deg{glm::radians(1.0)};

} // namespace

TEST_CASE("motion samples: a steady run gives no acceleration, whatever the time between the samples") {
	motion_samples<int> samples;
	int const vehicle{0};
	// far from the origin of the scenery; samples three and four frames apart
	double time{100.0};
	for (auto const step : {0.0, 0.05, 1.0 / 15.0, 0.05, 1.0 / 15.0})
	{
		time += step;
		auto const motion{samples.add(time, &vehicle, {5000.0 + 20.0 * time, 200.0, -7000.0}, 0.0)};
		CHECK(glm::length(motion.acceleration) == doctest::Approx(0.0).epsilon(1e-6));
		CHECK(motion.yawSpeed == doctest::Approx(0.0));
	}
}

TEST_CASE("motion samples: an acceleration comes with the third sample") {
	motion_samples<int> samples;
	int const vehicle{0};
	auto const at = [&](double const Time) { return samples.add(Time, &vehicle, {0.5 * Time * Time, 0.0, 0.0}, 0.0).acceleration.x; };
	CHECK(at(10.0) == 0.0);
	CHECK(at(10.1) == 0.0);
	CHECK(at(10.2) == doctest::Approx(1.0));
	CHECK(at(10.3) == doctest::Approx(1.0));
}

TEST_CASE("motion samples: another vehicle starts them anew") {
	motion_samples<int> samples;
	int const first{0};
	int const second{0};
	samples.add(1.0, &first, {0.0, 0.0, 0.0}, 0.0);
	samples.add(1.1, &first, {1.0, 0.0, 0.0}, 0.0);
	for (auto const time : {1.2, 1.3})
	{
		auto const motion{samples.add(time, &second, {900.0, 0.0, 0.0}, 2.0)};
		CHECK(glm::length(motion.acceleration) == 0.0);
		CHECK(motion.yawSpeed == 0.0);
	}
}

TEST_CASE("motion samples: the heading passes the half turn the shorter way") {
	motion_samples<int> samples;
	int const vehicle{0};
	samples.add(1.0, &vehicle, {}, 179.0 * deg);
	CHECK(samples.add(1.5, &vehicle, {}, -179.0 * deg).yawSpeed == doctest::Approx(4.0 * deg));
	CHECK(samples.add(2.0, &vehicle, {}, 179.0 * deg).yawSpeed == doctest::Approx(-4.0 * deg));
}

TEST_CASE("motion samples: with no time between two samples the motion stays") {
	motion_samples<int> samples;
	int const vehicle{0};
	// the first sample tells nothing yet
	samples.add(10.0, &vehicle, {50.0, 0.0, 0.0}, 0.0);
	CHECK(samples.add(10.0, &vehicle, {50.0, 0.0, 0.0}, 0.0).acceleration.x == 0.0);
	// two pictures to each step of the simulation
	for (auto const time : {10.1, 10.2, 10.3, 10.4})
	{
		for (auto const picture : {0, 1})
		{
			CAPTURE(time);
			CAPTURE(picture);
			auto const motion{samples.add(time, &vehicle, {0.5 * time * time, 0.0, 0.0}, 0.2 * (time - 10.0))};
			CHECK(motion.acceleration.x == doctest::Approx(time < 10.15 ? 0.0 : 1.0));
			CHECK(motion.yawSpeed == doctest::Approx(0.2));
		}
	}
}

TEST_CASE("motion samples: the time going back starts them anew") {
	motion_samples<int> samples;
	int const vehicle{0};
	samples.add(5.0, &vehicle, {}, 0.0);
	samples.add(5.1, &vehicle, {1.0, 0.0, 0.0}, 0.0);
	auto const motion{samples.add(1.0, &vehicle, {900.0, 0.0, 0.0}, 1.0)};
	CHECK(glm::length(motion.acceleration) == 0.0);
	CHECK(motion.yawSpeed == 0.0);
}
