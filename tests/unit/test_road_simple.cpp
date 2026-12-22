#include "stdafx.h"
#include "doctest.h"

#include "vehicle.h"
#include "physics/roadmotion.h"

#include <cmath>

// physics.roadsimple: a road vehicle going by the light model of physics/roadmotion.h in the physics steps of the mover
// (physics::Vehicle::ComputeTotalForce(), ComputeMovement(), FastComputeMovement()), as the AI hands it what it asks for

using namespace test;

namespace {

road_motion::Demand speed_up(double const Speedkmh, double const Acceleration = 2.0) {
	return {Speedkmh / 3.6, Acceleration, true};
}

// [m] the distance a vehicle goes in Seconds, by its counter
double distance_of(vehicle &Vehicle, double const Seconds, track const &Track = {}) {
	auto const before{Vehicle->DistCounter()};
	Vehicle.run(Seconds, Track);
	return (Vehicle->DistCounter() - before) * 1000.0;
}

} // namespace

TEST_CASE("road simple: a bus speeds up to the speed its driver allows, and no further, without its engine and brakes stepped") {
	vehicle bus{definition::fiz("road/man/nl293"), 0.0, "bus", 1};
	auto const cylinder{bus->brakes.cylinderPressure};
	auto const power{bus->EnginePower};
	bus->SetRoadSimple(true);
	REQUIRE(bus->RoadSimple());
	bus->SetRoadDemand(speed_up(40.0), 1);
	auto fastest{0.0};
	for (int second = 0; second < 30; ++second) {
		bus.run(1.0);
		fastest = std::max(fastest, bus.speed());
	}
	CHECK(fastest <= doctest::Approx(40.0));
	CHECK(bus.speed() == doctest::Approx(40.0));
	CHECK(bus->Vel == doctest::Approx(40.0));
	CHECK(bus->V() > 0.0);
	CHECK(bus->AccS() == doctest::Approx(0.0));
	CHECK(bus->brakes.cylinderPressure == cylinder);
	CHECK(bus->EnginePower == power);
}

TEST_CASE("road simple: a bus speeds up as a bus can, not as its tractive force would") {
	vehicle bus{definition::fiz("road/man/nl293"), 0.0, "bus", 1};
	bus->SetRoadSimple(true);
	bus->SetRoadDemand(speed_up(50.0, 2.0), 1);
	bus.run(1.0);
	CHECK(bus->AccS() == doctest::Approx(bus->RoadLimits().acceleration).epsilon(0.05));
	CHECK(bus->RoadLimits().acceleration == doctest::Approx(road_motion::heavyAcceleration));
	CHECK(bus->RoadLimits().speed == doctest::Approx(90.0 / 3.6));
}

TEST_CASE("road simple: the steps of a frame but the last go by the light model too") {
	vehicle bus{definition::fiz("road/man/nl293"), 0.0, "bus", 1};
	bus->SetRoadSimple(true);
	bus->SetRoadDemand(speed_up(30.0), 1);
	track frames;
	frames.iterations = 10;
	auto const distance{distance_of(bus, 20.0, frames)};
	CHECK(bus.speed() == doctest::Approx(30.0));
	// 30 km/h after 6.9 s at 1.2 m/s²
	CHECK(distance == doctest::Approx(8.33 * 20.0 - 8.33 * 8.33 / 2.4).epsilon(0.02));
}

TEST_CASE("road simple: its driver brakes it to a stand, and it stays standing") {
	vehicle bus{definition::fiz("road/man/nl293"), 40.0, "bus", 1};
	bus->SetRoadSimple(true);
	bus->SetRoadDemand({40.0 / 3.6, -3.0, false}, 1);
	auto const distance{distance_of(bus, 10.0)};
	CHECK(bus.speed() == 0.0);
	CHECK(distance == doctest::Approx(11.11 * 11.11 / 6.0).epsilon(0.02));
	bus.run(5.0);
	CHECK(bus.speed() == 0.0);
}

TEST_CASE("road simple: going the other way along its axis") {
	vehicle bus{definition::fiz("road/man/nl293"), 0.0, "bus", 1};
	bus->SetRoadSimple(true);
	bus->SetRoadDemand(speed_up(30.0), -1);
	bus.run(20.0);
	CHECK(bus->V() == doctest::Approx(-30.0 / 3.6));
	CHECK(bus->Vel == doctest::Approx(30.0));
}

TEST_CASE("road simple: back to its forces it goes on from the speed it had") {
	vehicle bus{definition::fiz("road/man/nl293"), 0.0, "bus", 1};
	bus->SetRoadSimple(true);
	bus->SetRoadDemand(speed_up(40.0), 1);
	bus.run(20.0);
	REQUIRE(bus.speed() == doctest::Approx(40.0));
	bus->SetRoadSimple(false);
	CHECK_FALSE(bus->RoadSimple());
	bus.step();
	CHECK(bus.speed() == doctest::Approx(40.0).epsilon(0.01));
	// its forces are its own again: with no power given, it slows down
	bus.run(1.0);
	CHECK(bus.speed() < 40.0);
}
