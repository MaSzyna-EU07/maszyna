#include "stdafx.h"
#include "doctest.h"

#include "world/tracknoise.h"

// how loud the vehicles are heard by the quality of the track and by what is around it

TEST_CASE("track noise: the quality flag of the track, for the noise of running")
{
	CHECK(track_noise::Quality(0) == 0.8);
	CHECK(track_noise::Quality(10) == doctest::Approx(1.0));
	CHECK(track_noise::Quality(20) == 1.2);
	// out of the range it stays at its ends
	CHECK(track_noise::Quality(-5) == 0.8);
	CHECK(track_noise::Quality(100) == 1.2);
}

TEST_CASE("track noise: the clatter of the wheels takes the flag twice as strongly")
{
	CHECK(track_noise::ClatterQuality(0) == 0.8);
	CHECK(track_noise::ClatterQuality(5) == doctest::Approx(1.0));
	CHECK(track_noise::ClatterQuality(10) == 1.2);
	CHECK(track_noise::ClatterQuality(15) == doctest::Approx(1.4));
	CHECK(track_noise::ClatterQuality(20) == doctest::Approx(1.4));
	CHECK(track_noise::ClatterQuality(-5) == 0.8);
}

TEST_CASE("track noise: louder in a tunnel and on a bridge")
{
	CHECK(track_noise::Environment(e_tunnel) == 1.3);
	CHECK(track_noise::Environment(e_bridge) == 1.5);
	for (auto const environment : {e_unknown, e_flat, e_mountains, e_canyon, e_bank})
	{
		CAPTURE(environment);
		CHECK(track_noise::Environment(environment) == 1.0);
	}
}
