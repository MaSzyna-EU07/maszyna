#include "stdafx.h"
#include "doctest.h"

#include <algorithm>
#include <cmath>

#include "drive.h"
#include "vehicle.h"

// the energy of the electrodynamic brake of an induction motor drive: what the motors take off the wheels, what they give
// back to the line, and the losses of the gear between them (TransEff) and of the motors

using test::definition;
using test::vehicle;

namespace {

test::track const wired{0.3, 0.0, test::catenary_3kv};

// a Traxx, running with its electrodynamic brake at the share asked of it for a second
struct braking_car {
	explicit braking_car(definition const &Definition, double const Velocity, double const Share = 1.0) : car{Definition, 0.0, "eu47", 1} {
		ready = test::start_up(test::driving(car), wired);
		while (car->DirActive <= 0 && car->DirectionForward()) {
			// up to forward
		}
		test::release_brakes(car.physics());
		car.run(5.0, wired);
		car->SetAnPos(Share);
		for (auto step{0}; step < 200; ++step) {
			// the speed held, so that the drive settles
			car->SetSpeedForTest(Velocity);
			car.step(wired);
		}
	}
	auto const &state() { return car->inductionMotor.state; }
	// the power the brake takes off the wheels [kW]
	double wheel_power() { return std::abs(car->Ft() * car->V()) * 0.001; }
	// the power of the current given back, without the one the drive draws with no load [kW]
	double returned_power() {
		return -(state().lineCurrent - car->inductionMotor.converter.noLoadCurrent) * car->EngineVoltage * 0.001;
	}
	vehicle car;
	bool ready{false};
};

definition traxx() { return definition::fiz("e186_v2/eu47"); }

} // namespace

TEST_CASE("induction brake: without EDLosses the current of the braking comes from the formula of the driving") {
	for (auto const *type : {"e186_v2/eu47", "e6act_v2/e6acta", "vectron_v1/wariant_7w"}) {
		for (auto const gear : {1.0, 0.9}) {
			CAPTURE(type);
			CAPTURE(gear);
			braking_car braked{definition::fiz(type).set("Engine", "TransEff", gear), 60.0};
			REQUIRE(braked.ready);
			REQUIRE(braked.returned_power() > 0.0);
			auto const &drive{braked.car->inductionMotor};
			auto const &state{drive.state};
			// to the bit
			CHECK(state.lineCurrent == state.torqueCurrent * braked.car->NPoweredAxles() * drive.inverterRatio * state.voltage / (braked.car->EngineVoltage - drive.converter.voltageDrop) + drive.converter.noLoadCurrent);
			CHECK(state.efficiency == state.mechanicalPower / state.electricalPower);
		}
	}
}

TEST_CASE("induction brake: with EDLosses less energy goes back to the line than the wheels give") {
	for (auto const *type : {"e186_v2/eu47", "e6act_v2/e6acta", "vectron_v1/wariant_7w"}) {
		for (auto const speed : {40.0, 60.0, 90.0, 120.0}) {
			CAPTURE(type);
			CAPTURE(speed);
			braking_car braked{definition::fiz(type).set("Engine", "EDLosses", "Yes"), speed};
			REQUIRE(braked.ready);
			REQUIRE(braked.wheel_power() > 100.0);
			// the losses of the motors of these are some 4% of what the wheels give, and those of their slip
			auto const returned{braked.returned_power() / braked.wheel_power()};
			CHECK(returned < 0.97);
			CHECK(returned > 0.9);
			CHECK(braked.state().efficiency < 1.0); // eta: of the diagnostics
			CHECK(braked.state().efficiency > 0.5);
		}
	}
}

TEST_CASE("induction brake: with EDLosses the gear's losses help the brake, so the wheels get the whole force of the definition") {
	for (auto const speed : {40.0, 140.0}) {
		// under the force limit (Fh) and under the power limit (Ph)
		CAPTURE(speed);
		braking_car lossless{traxx().set("Engine", "EDLosses", "Yes"), speed};
		braking_car geared{traxx().set("Engine", "EDLosses", "Yes").set("Engine", "TransEff", 0.9), speed};
		REQUIRE(lossless.ready);
		REQUIRE(geared.ready);
		CHECK(std::abs(geared.car->Ft()) == doctest::Approx(std::abs(lossless.car->Ft())).epsilon(0.002));
		// what the wheels give and the gear loses doesn't come to the motors
		CHECK(std::abs(geared.state().torque) == doctest::Approx(0.9 * std::abs(lossless.state().torque)).epsilon(0.002));
		CHECK(geared.returned_power() < lossless.returned_power());
	}
}

TEST_CASE("induction brake: driving, the gear's losses still come off the force of the motors") {
	auto const pull = [](definition const &Definition) {
		vehicle car{Definition, 0.0, "eu47", 1};
		REQUIRE(test::start_up(test::driving(car), wired));
		while (car->DirActive <= 0 && car->DirectionForward()) {
			// up to forward
		}
		test::release_brakes(car.physics());
		car.run(30.0, wired);
		car->SetMainCtrlPos(car->MainCtrlPosNo);
		for (auto step{0}; step < 500; ++step) {
			car->SetSpeedForTest(40.0);
			car.step(wired);
		}
		return car->Ft();
	};
	auto const lossless{pull(traxx())};
	REQUIRE(lossless > 10000.0);
	CHECK(pull(traxx().set("Engine", "TransEff", 0.9)) == doctest::Approx(0.9 * lossless).epsilon(0.002));
	CHECK(pull(traxx().set("Engine", "TransEff", 0.9).set("Engine", "EDLosses", "Yes")) == pull(traxx().set("Engine", "TransEff", 0.9)));
}
