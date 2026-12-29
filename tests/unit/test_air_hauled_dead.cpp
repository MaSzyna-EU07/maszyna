#include "stdafx.h"
#include "doctest.h"

#include "vehicle.h"

#include "physics/components/airsupply.h"

// the air of a vehicle hauled dead with the brake pipe alone (HaulSupply), and of its air springs (SuspVolume)

using test::definition;
using test::vehicle;

namespace {

definition impuls() { return definition::fiz("impuls_v1/31we-a_pr"); }

// the main pipe of an empty vehicle after five minutes in a train whose brake pipe is at 5 bar
double main_pipe(definition const &Definition, bool const Hauled) {
	vehicle car{Definition};
	car->mainPipe.reservoir->CreatePress(0.0);
	car->air.Fill(0.0);
	car.hold_brake_pipe(5.0);
	if (Hauled) {
		REQUIRE(car->PulleeModeSwitch(true));
	}
	car.run(300.0);
	return car->mainPipe.Pressure();
}

} // namespace

TEST_CASE("hauled dead: the brake pipe feeds the main pipe through a check valve") {
	auto const hauled{main_pipe(impuls().set("Brake", "HaulSupply", 0.1), true)};
	CHECK(hauled > 4.0);
	CHECK(hauled <= 5.01);
	// neither without the key, nor in a vehicle which isn't prepared for it
	CHECK(main_pipe(impuls(), true) < 0.5);
	CHECK(main_pipe(impuls().set("Brake", "HaulSupply", 0.1), false) < 0.5);
}

TEST_CASE("air suspension: takes air over its pressure only, and gives none back") {
	physics::AirSuspension springs;
	CHECK_FALSE(springs.IsFitted());
	CHECK_FALSE(springs.Takes(10.0));
	springs.config = {.volume = 75.0, .minPressure = 6.2};
	CHECK_FALSE(springs.Takes(6.2));
	CHECK(springs.Takes(6.3));
	springs.Fill(8.0);
	CHECK(springs.Pressure() == doctest::Approx(8.0));
	CHECK_FALSE(springs.Takes(7.0));
}

TEST_CASE("air suspension: the brakes fill before it") {
	auto const filled = [](double const Pipe) {
		vehicle car{impuls().set("Brake", "SuspVolume", 75).set("Brake", "SuspMinPress", 6.2)};
		car->air.suspension.Fill(0.0);
		for (auto step{0}; step < 6000; ++step) {
			car->mainPipe.reservoir->CreatePress(Pipe);
			car->mainPipe.SetPressure(Pipe);
			car->air.Fill(car->air.config.mainReservoirVolume * Pipe);
			car.step();
		}
		return car->air.suspension.Pressure();
	};
	CHECK(filled(6.0) == 0.0);
	CHECK(filled(8.0) > 7.0);
	CHECK(filled(8.0) <= 8.01);
}

TEST_CASE("air suspension: at the start it has the pressure of the unit in a car without a main reservoir too") {
	for (auto const speed : {0.0, 60.0}) {
		CAPTURE(speed);
		auto const filled = [speed](double const Reservoir) {
			vehicle car{impuls().set("Brake", "SuspVolume", 75).set("Brake", "SuspMinPress", 6.2).set("Brake", "MinCP", 8.5).set("Brake", "Vv", Reservoir), speed};
			return car->air.suspension.Pressure();
		};
		CHECK(filled(0.25) > 4.0);
		CHECK(filled(0.0) == doctest::Approx(filled(0.25)));
	}
}
