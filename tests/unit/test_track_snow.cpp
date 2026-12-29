#include "stdafx.h"
#include "doctest.h"
#include "vehicle/wheelreach.h"
#include "world/drawnsnow.h"

// the stretches of a track the wheels cleared of the snow drawn on it (DrawnSnow), and which wheels go over it (WheelReach())

TEST_CASE("drawn snow: cleared where the wheels went and no further")
{
	DrawnSnow snow;
	CHECK(snow.BroughtAt(0.0) == 0.0);
	CHECK(snow.Clear(20.0, 23.0, 0.3));
	CHECK(snow.Clear(22.0, 60.0, 0.3));
	CHECK(snow.Count() == 1);
	CHECK(snow.BroughtAt(20.0) == 0.3);
	CHECK(snow.BroughtAt(60.0) == 0.3);
	CHECK(snow.BroughtAt(19.9) == 0.0);
	CHECK(snow.BroughtAt(60.1) == 0.0);
	// the same wheels once more: nothing to clear
	CHECK_FALSE(snow.Clear(30.0, 40.0, 0.301));
}

TEST_CASE("drawn snow: two vehicles far apart leave the snow between them")
{
	DrawnSnow snow;
	snow.Clear(5.0, 10.0, 0.3);
	snow.Clear(450.0, 455.0, 0.3);
	CHECK(snow.Count() == 2);
	CHECK(snow.BroughtAt(7.0) == 0.3);
	CHECK(snow.BroughtAt(452.0) == 0.3);
	CHECK(snow.BroughtAt(200.0) == 0.0);
}

TEST_CASE("drawn snow: the locomotive goes away from the wagons standing, and their track stays cleared")
{
	DrawnSnow snow;
	snow.Clear(0.0, 300.0, 0.3);
	snow.Clear(296.0, 310.0, 0.3);
	CHECK(snow.BroughtAt(200.0) == 0.3);
	CHECK(snow.BroughtAt(270.0) == 0.3);
	CHECK(snow.BroughtAt(305.0) == 0.3);
}

TEST_CASE("drawn snow: what falls after a passage lies there until the next one")
{
	DrawnSnow snow;
	snow.Clear(0.0, 100.0, 0.10);
	CHECK(snow.Clear(40.0, 60.0, 0.20));
	CHECK(snow.Count() == 3);
	CHECK(snow.BroughtAt(20.0) == 0.10);
	CHECK(snow.BroughtAt(50.0) == 0.20);
	CHECK(snow.BroughtAt(80.0) == 0.10);
	// the next train over all of it
	snow.Clear(0.0, 100.0, 0.30);
	CHECK(snow.Count() == 1);
	CHECK(snow.BroughtAt(50.0) == 0.30);
}

TEST_CASE("drawn snow: a train in a heavy fall leaves few stretches, each within a step of the snow of its time")
{
	DrawnSnow snow;
	for (auto metre = 0; metre < 1000; ++metre)
		snow.Clear(metre, metre + 1.0, 0.1 + metre * 0.0001);
	CHECK(snow.Count() < 30);
	for (auto metre = 0; metre < 1000; metre += 37)
	{
		CAPTURE(metre);
		CHECK(std::abs(snow.BroughtAt(metre + 0.5) - (0.1 + metre * 0.0001)) <= DrawnSnow::STEP + 1.0e-9);
	}
}

TEST_CASE("drawn snow: no strip left at the end by the single precision of the maps")
{
	auto const length{87.654321987};
	DrawnSnow snow;
	snow.Clear(30.0, length, 0.3);
	CHECK(snow.BroughtAt(static_cast<double>(static_cast<float>(length)) + 1.0e-5) == 0.3);
}

TEST_CASE("drawn snow: from a saved simulation")
{
	DrawnSnow snow;
	snow.Clear(0.0, 5.0, 0.4);
	snow.Restore(track_snow{0.1, 0.3, 20.0, 60.0, 5.0});
	CHECK(snow.BroughtAt(3.0) == 0.1);
	CHECK(snow.BroughtAt(19.5) == 0.3);
	CHECK(snow.BroughtAt(60.5) == 0.3);
	CHECK(snow.BroughtAt(500.0) == 0.1);
	snow.Restore(track_snow{});
	CHECK(snow.Count() == 0);
}

TEST_CASE("wheel reach: the first wheels of a bogie stand half of its axle base from the pivot")
{
	CHECK(WheelReach(8.55, 3.05, 15.24) == doctest::Approx(1.525));
	CHECK(WheelReach(17.2, 2.5, 24.5) == doctest::Approx(1.25));
	// two axles and no bogies
	CHECK(WheelReach(0.0, 6.0, 10.0) == 0.0);
	CHECK(WheelReach(2.6, 12.22, 14.3) == 0.0);
	// what doesn't fit into the vehicle
	CHECK(WheelReach(10.3, 1.75, 11.3) == doctest::Approx(0.5));
	CHECK(WheelReach(12.0, 1.75, 11.3) == 0.0);
}
