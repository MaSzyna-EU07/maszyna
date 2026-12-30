#include "stdafx.h"
#include "doctest.h"
#include "drive.h"

#include "physics/brakes.h"
#include "physics/consistbraking.h"

#include <algorithm>
#include <cmath>

// where the energy of the electrodynamic brake of induction motors goes: PhRes, RecupOff and RecupVMax of the Engine
// section. the vehicles are the game's own, the values of the keys made up here to tell the cases apart

using test::definition;
using test::track;
using test::vehicle;

namespace {

definition dragon() {
	return definition::fiz("e6act_v2/e6acta"); // Ph=3000, Fh=200, MaxVoltage=4600
}

// what the braking settles at with the speed held
struct settled {
	double power{0.0}; // at the wheels [kW], positive braking
	double current{0.0}; // of the vehicle from the line [A], negative back to it
	double motor_current{0.0}; // the part of the drive, before the resistors take theirs [A]
};

// the locomotive braked with the train brake, fully or to the end of its handle, held at the speed [km/h] under the wire of
// the voltage [V]
settled brake_at(definition const &Definition, double const Speed, double const Voltage, int const Delays = bdelay_P, int const Handle = bh_FB) {
	vehicle locomotive{Definition, 0.0, "test", 1};
	auto &cab{locomotive.physics()};
	auto driver{test::driving(locomotive)};
	REQUIRE(test::start_up(driver, {0.3, 0.0, 3000.0}));
	test::release_brakes(cab);
	test::await_release(driver, {0.3, 0.0, 3000.0});
	cab.BrakeDelaySwitch(Delays);
	REQUIRE(cab.brakes.delaySetting == Delays);
	cab.DynamicBrakeSwitch(true);
	cab.BrakeLevelSet(cab.brakes.driverValve->GetPos(Handle));
	for (auto second = 0; second < 40; ++second) {
		for (auto step = 0; step < 100; ++step) {
			cab.SetSpeedForTest(Speed);
			locomotive.step({0.3, 0.0, Voltage});
		}
		if (cab.SecuritySystem.is_blinking()) {
			cab.SecuritySystemReset();
		}
	}
	REQUIRE(cab.lineBreaker.IsClosed());
	REQUIRE(cab.inductionMotor.forceShare < 0.0);
	return {-cab.Ft() * cab.V() / 1000.0, cab.Itot, cab.inductionMotor.state.lineCurrent};
}

double const speed{100.0}; // Ph over the force limit: 3000 kW give 108 kN here
double const quiet{3000.0}; // the line takes everything back
double const high{4650.0}; // over MaxVoltage of the locomotive, under the overvoltage trip
double const none{50.0}; // [A]: next to nothing against the 1000 A of the brake

} // namespace

TEST_CASE("induction braking: without the keys Ph is the limit whoever takes the energy") {
	auto const line{brake_at(dragon(), speed, quiet)};
	auto const resistor{brake_at(dragon(), speed, high)};
	CHECK(line.power == doctest::Approx(3000.0).epsilon(0.01));
	CHECK(resistor.power == doctest::Approx(3000.0).epsilon(0.01));
	CHECK(line.current == doctest::Approx(line.motor_current).epsilon(0.01));
	CHECK(line.current < -500.0);
	CHECK(std::abs(resistor.current) < none);
}

TEST_CASE("induction braking: PhRes limits what the resistors take, not what the line does") {
	auto const definition{dragon().set("Engine", "PhRes", 1200)};
	auto const line{brake_at(definition, speed, quiet)};
	auto const resistor{brake_at(definition, speed, high)};
	CHECK(line.power == doctest::Approx(3000.0).epsilon(0.01));
	CHECK(line.current == doctest::Approx(line.motor_current).epsilon(0.001));
	CHECK(resistor.power == doctest::Approx(1200.0).epsilon(0.01));
	CHECK(std::abs(resistor.current) < none);
}

TEST_CASE("induction braking: PhRes over Ph doesn't raise the brake") {
	auto const braked{brake_at(dragon().set("Engine", "PhRes", 5000), speed, high)};
	CHECK(braked.power == doctest::Approx(3000.0).epsilon(0.01));
}

TEST_CASE("induction braking: PhRes=0 is a vehicle without resistors, whose brake goes with the line") {
	auto const definition{dragon().set("Engine", "PhRes", 0)};
	auto const line{brake_at(definition, speed, quiet)};
	auto const refused{brake_at(definition, speed, high)};
	CHECK(line.power == doctest::Approx(3000.0).epsilon(0.01));
	CHECK(line.current == doctest::Approx(line.motor_current).epsilon(0.001));
	CHECK(refused.power < 100.0);
}

TEST_CASE("induction braking: PhRes=0 gives way without swinging as the voltage nears the trip") {
	vehicle locomotive{dragon().set("Engine", "PhRes", 0), 0.0, "test", 1};
	auto &cab{locomotive.physics()};
	auto driver{test::driving(locomotive)};
	REQUIRE(test::start_up(driver, {0.3, 0.0, quiet}));
	test::release_brakes(cab);
	test::await_release(driver, {0.3, 0.0, quiet});
	cab.BrakeLevelSet(cab.brakes.driverValve->GetPos(bh_FB));
	auto least{1e9};
	auto most{-1e9};
	for (auto step = 0; step < 3000; ++step) {
		cab.SetSpeedForTest(speed);
		locomotive.step({0.3, 0.0, high});
		if (step % 100 == 0 && cab.SecuritySystem.is_blinking()) {
			cab.SecuritySystemReset();
		}
		if (step >= 2500) {
			least = std::min(least, cab.Ft());
			most = std::max(most, cab.Ft());
		}
	}
	REQUIRE(cab.lineBreaker.IsClosed());
	CHECK(most - least < 500.0); // [N]
}

TEST_CASE("induction braking: RecupOff sends nothing back, the resistors take it all") {
	SUBCASE("within PhRes") {
		auto const braked{brake_at(dragon().set("Engine", "RecupOff", "Yes").set("Engine", "PhRes", 1200), speed, quiet)};
		CHECK(braked.power == doctest::Approx(1200.0).epsilon(0.01));
		CHECK(std::abs(braked.current) < none);
	}
	SUBCASE("without PhRes within Ph") {
		auto const braked{brake_at(dragon().set("Engine", "RecupOff", "Yes"), speed, quiet)};
		CHECK(braked.power == doctest::Approx(3000.0).epsilon(0.01));
		CHECK(std::abs(braked.current) < none);
	}
}

TEST_CASE("induction braking: RecupVMax moves the voltage from which the line takes no more") {
	double const between{3900.0}; // over RecupVMax, well under MaxVoltage
	auto const plain{brake_at(dragon(), speed, between)};
	auto const early{brake_at(dragon().set("Engine", "RecupVMax", 3800), speed, between)};
	CHECK(plain.current == doctest::Approx(plain.motor_current).epsilon(0.01));
	CHECK(early.motor_current < -500.0);
	CHECK(std::abs(early.current) < none);
	CHECK(early.power == doctest::Approx(plain.power).epsilon(0.01));
}

TEST_CASE("induction braking: EimEDLevel, the most force by the setting of the delays") {
	auto const levels{dragon().set("Cntrl", "BrakeDelays", "GPR").set("EimEDLevel", "G", 120).set("EimEDLevel", "P", 130)};
	double const slow{40.0}; // Ph gives 270 kN here
	auto const force{[&levels, slow](int const Delays, int const Handle) {
		return brake_at(levels, slow, quiet, Delays, Handle).power / (slow / 3.6);
	}};
	CHECK(force(bdelay_G, bh_FB) == doctest::Approx(120.0).epsilon(0.02));
	CHECK(force(bdelay_P, bh_FB) == doctest::Approx(130.0).epsilon(0.02));
	CHECK(force(bdelay_P, bh_EB) == doctest::Approx(130.0).epsilon(0.02)); // an emergency application has the same
	CHECK(force(bdelay_R, bh_FB) == doctest::Approx(200.0).epsilon(0.02)); // without R the whole of Fh
}

TEST_CASE("induction braking: the air gives what EimEDLevel holds back of a force the blending shares out") {
	// the force the blending asks of the air: the lever fills the cylinders of this locomotive by itself too
	struct braked {
		double electrodynamic; // [kN]
		double air; // asked for [kN]
	};
	auto const brake{[](definition const &Definition) {
		vehicle locomotive{Definition, 0.0, "test", 1};
		auto &cab{locomotive.physics()};
		auto driver{test::driving(locomotive)};
		REQUIRE(test::start_up(driver, {0.3, 0.0, quiet}));
		test::release_brakes(cab);
		test::await_release(driver, {0.3, 0.0, quiet});
		cab.BrakeDelaySwitch(bdelay_P);
		cab.IncLocalBrakeLevel(LocalBrakePosNo);
		physics::ConsistBrakeBlending blending;
		for (auto step = 0; step < 4000; ++step) {
			cab.SetSpeedForTest(40.0);
			locomotive.step({0.3, 0.0, quiet});
			blending.Update(cab, {&cab}, {}, 0.01);
			if (step % 100 == 0 && cab.SecuritySystem.is_blinking()) {
				cab.SecuritySystemReset();
			}
		}
		return braked{-cab.Ft() / 1000.0, blending.Figures()[6]};
	}};
	auto const shared{dragon().set("Cntrl", "ScndS", "No")}; // the lever asks for a deceleration, not for a share of Fh
	auto const whole{brake(shared)};
	auto const held{brake(definition{shared}.set("EimEDLevel", "P", 60))};
	REQUIRE(whole.electrodynamic > 80.0);
	CHECK(held.electrodynamic == doctest::Approx(60.0).epsilon(0.02));
	CHECK(whole.air == doctest::Approx(0.0).epsilon(1.0));
	CHECK(held.electrodynamic + held.air == doctest::Approx(whole.electrodynamic + whole.air).epsilon(0.02));
}

TEST_CASE("induction braking: EimEDLevel holds the lever of the electrodynamic brake too") {
	auto blended{false}; // by the blending of the consist, as the game runs it for one vehicle too
	SUBCASE("alone") { blended = false; }
	SUBCASE("with the blending") { blended = true; }
	vehicle locomotive{dragon().set("Cntrl", "ScndS", "Yes").set("EimEDLevel", "P", 130), 0.0, "test", 1};
	physics::ConsistBrakeBlending blending;
	auto &cab{locomotive.physics()};
	auto driver{test::driving(locomotive)};
	REQUIRE(test::start_up(driver, {0.3, 0.0, quiet}));
	test::release_brakes(cab);
	test::await_release(driver, {0.3, 0.0, quiet});
	cab.BrakeDelaySwitch(bdelay_P);
	REQUIRE(cab.brakes.delaySetting == bdelay_P);
	cab.brakes.electrodynamic.splitFromPneumatic = true;
	cab.DynamicBrakeLevelSet(1.0);
	REQUIRE(cab.DynamicBrakeRatio() == 1.0);
	for (auto step = 0; step < 1500; ++step) {
		cab.SetSpeedForTest(40.0);
		locomotive.step({0.3, 0.0, quiet});
		if (blended) {
			blending.Update(cab, {&cab}, {}, 0.01);
		}
		if (step % 100 == 0 && cab.SecuritySystem.is_blinking()) {
			cab.SecuritySystemReset();
		}
	}
	CHECK(-cab.Ft() / 1000.0 == doctest::Approx(130.0).epsilon(0.02));
}
