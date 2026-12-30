#include "stdafx.h"
#include "doctest.h"

#include "vehicle.h"
#include "vehicle/carfollowing.h"
#include "vehicle/enginelessbraking.h"

#include <cmath>

// the AI driver of a vehicle whose engine has stopped on the way (vehicle/enginelessbraking.h)

using test::definition;
using test::track;
using test::vehicle;

TEST_CASE("engineless braking: the driver of a rolling vehicle keeps to the brakes") {
	CHECK(engineless_braking::DriverBrakes(true, true, false, 18.0));
	CHECK(engineless_braking::DriverBrakes(true, true, false, 0.5));
}

TEST_CASE("engineless braking: a vehicle standing keeps the brakes it stands on") {
	CHECK_FALSE(engineless_braking::DriverBrakes(true, true, false, 0.0));
	CHECK_FALSE(engineless_braking::DriverBrakes(true, true, false, 0.04));
}

TEST_CASE("engineless braking: trains not driven yet, slipping wheels and human drivers are left as they were") {
	CHECK_FALSE(engineless_braking::DriverBrakes(true, false, false, 60.0));
	CHECK_FALSE(engineless_braking::DriverBrakes(true, true, true, 18.0));
	CHECK_FALSE(engineless_braking::DriverBrakes(false, true, false, 18.0));
}

TEST_CASE("engineless braking: the brake is not let off with the last of the air in the main reservoir") {
	CHECK(engineless_braking::KeepsBrake({.main_reservoir = 5.9, .distance = 1000.0}));
	CHECK_FALSE(engineless_braking::KeepsBrake({.main_reservoir = 6.1, .distance = 1000.0}));
	// the electro-pneumatic brake leaves the pipe filled
	CHECK(engineless_braking::KeepsBrake({.main_reservoir = 5.2, .electro_pneumatic = true, .distance = 1000.0}));
	CHECK_FALSE(engineless_braking::KeepsBrake({.main_reservoir = 5.4, .electro_pneumatic = true, .distance = 1000.0}));
}

TEST_CASE("engineless braking: a brake not worked by air is let off whatever is in the main reservoir") {
	CHECK_FALSE(engineless_braking::KeepsBrake({.main_reservoir = 0.0, .worked_by_air = false, .distance = 1000.0}));
	CHECK_FALSE(engineless_braking::KeepsBrake({.main_reservoir = 0.0, .worked_by_air = false, .slow_brake = true, .stop_ahead = true, .distance = 90.0}));
}

TEST_CASE("engineless braking: a slow brake is not let off right before a stop") {
	CHECK(engineless_braking::KeepsBrake({.main_reservoir = 8.0, .slow_brake = true, .stop_ahead = true, .distance = 90.0}));
	CHECK_FALSE(engineless_braking::KeepsBrake({.main_reservoir = 8.0, .slow_brake = true, .stop_ahead = true, .distance = 110.0}));
	CHECK_FALSE(engineless_braking::KeepsBrake({.main_reservoir = 8.0, .slow_brake = true, .stop_ahead = false, .distance = 90.0}));
	CHECK_FALSE(engineless_braking::KeepsBrake({.main_reservoir = 8.0, .slow_brake = false, .stop_ahead = true, .distance = 90.0}));
}

TEST_CASE("engineless braking: a bus with its engine stopped stops short of the vehicle standing ahead") {
	test::reseed_random();
	// a diesel engine and a hydraulic brake of BrakeSystem=Individual, as the tractor of issue 980 has
	vehicle bus{definition::fiz("road/man/nl293"), 18.0, "bus", 1};
	REQUIRE(bus->EngineType == TEngineType::DieselEngine);
	REQUIRE(bus->brakes.config.kind == TBrakeSystem::Individual);
	REQUIRE_FALSE(bus->lineBreaker.IsClosed());
	bus->CabActivisation();

	auto constexpr reaction{0.1}; // [s]
	auto gap{40.0}; // [m]
	auto constexpr most{600};
	for (auto count{0}; count < most && bus.speed() > 0.05; ++count) {
		auto const before{bus.speed()};
		if (engineless_braking::DriverBrakes(true, true, bus->SlippingWheels(), before)) {
			auto const advice{car_following::Follow(before, 0.0, gap)};
			// the pedal, as TController::IncBrake() and DecBrake() work it
			if (advice.acceleration < 0.0 && bus->AccS() > advice.acceleration) {
				bus->IncLocalBrakeLevel(static_cast<float>(std::floor(1.5 - advice.acceleration)));
			}
			else if (advice.acceleration == 0.0) {
				bus->DecLocalBrakeLevel(1.0F);
			}
		}
		bus.run(reaction, track{0.6, 0.0, 0.0, 2});
		gap -= 0.5 * (before + bus.speed()) / 3.6 * reaction;
	}

	CHECK(bus.speed() <= 0.05);
	CHECK(gap > 0.5);
}
