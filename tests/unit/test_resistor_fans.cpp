#include "stdafx.h"
#include "doctest.h"
#include "drive.h"

#include "physics/brakes.h"

// when the fans of the braking resistors of an induction motor drive run: by the current of the resistors against
// Imaxrpc, through all of the electrodynamic braking without the key

using test::definition;
using test::track;
using test::vehicle;

namespace {

// an electrodynamic braking under the wire of the voltage [V]
bool fans_run(definition const &Definition, double const Voltage, double const Speed = 80.0) {
	vehicle locomotive{Definition, 0.0, "test", 1};
	auto driver{test::driving(locomotive)};
	auto &cab{locomotive.physics()};
	track const start{0.3, 0.0, 3000.0};
	REQUIRE(test::start_up(driver, start));
	test::release_brakes(cab);
	test::await_release(driver, start);
	CHECK_FALSE(cab.brakes.electrodynamic.resistorFansRunning);
	cab.BrakeLevelSet(cab.brakes.driverValve->GetPos(bh_FB));
	for (auto step = 0; step < 1500; ++step) {
		cab.SetSpeedForTest(Speed);
		locomotive.step({0.3, 0.0, Voltage});
		if (step % 100 == 0 && cab.SecuritySystem.is_blinking()) {
			cab.SecuritySystemReset();
		}
	}
	REQUIRE(cab.lineBreaker.IsClosed());
	REQUIRE(cab.inductionMotor.state.lineCurrent < -300.0);
	return cab.brakes.electrodynamic.resistorFansRunning;
}

} // namespace

TEST_CASE("resistor fans: by the current the resistors take, with Imaxrpc") {
	auto const definition{definition::fiz("e6act_v2/e6acta").set("Engine", "Imaxrpc", 300)};
	CHECK_FALSE(fans_run(definition, 3000.0)); // the line takes all of it
	CHECK(fans_run(definition, 4650.0)); // the resistors do
	CHECK(fans_run(definition, 4790.0)); // and just under the overvoltage trip
}

TEST_CASE("resistor fans: from Imaxrpc on, not above it") {
	// a braking of 3000 kW at the wheels, all of it to the resistors: about 490 A at 4790 V
	CHECK(fans_run(definition::fiz("e6act_v2/e6acta").set("Engine", "Imaxrpc", 450), 4790.0));
	CHECK_FALSE(fans_run(definition::fiz("e6act_v2/e6acta").set("Engine", "Imaxrpc", 550), 4790.0));
}

TEST_CASE("resistor fans: a vehicle without resistors has none") {
	CHECK_FALSE(fans_run(definition::fiz("e6act_v2/e6acta").set("Engine", "PhRes", 0), 3000.0));
}

TEST_CASE("resistor fans: through all of the electrodynamic braking without Imaxrpc") {
	auto const definition{definition::fiz("e6act_v2/e6acta")};
	CHECK(fans_run(definition, 3000.0));
	CHECK(fans_run(definition, 4650.0));
}
