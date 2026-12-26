#include "stdafx.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <format>
#include <span>
#include <string>
#include <utility>
#include <vector>

#include "doctest.h"
#include "br285.h"
#include "dieselelectric.h"
#include "drive.h"
#include "logcapture.h"
#include "physics/components/br285/brakingresistor.h"
#include "physics/components/br285/maincircuit.h"
#include "physics/components/br285/tractioncontroller.h"
#include "scratch.h"

// the dynamic brake of the BR 285 (Bombardier TRAXX F140 DE) and its braking resistor: docs/br285_v1/br285.fiz read by
// the parser of the game, against the maker's papers and the physics model built from them (Python), whose numbers the
// tests name

using test::definition;
using test::vehicle;
using namespace test::br285;

namespace {

// between the rims and the DC link: the gear, the motors, the converters
constexpr double tractionEfficiency{0.985 * 0.940057 * 0.98};

// the envelope of the dynamic brake at the rims, of the maker's papers [kN] by the speed [km/h]: 150 kN from 10 km/h up,
// falling evenly to none at rest under it, and no more than 1600 kW
double brake_envelope(double const Speed) {
	return std::min(150.0 * std::min(Speed / 10.0, 1.0), 1600.0 * 3.6 / Speed);
}

// the locomotive started, rolling on a rig, the controller at no effort
struct rolling {
	vehicle loco{definition::source(br285_fiz), 0.0, "br285", 1};
	test::driven driven{test::driving(loco)};
	rolling() {
		rig(loco);
		make_ready(driven);
	}
	physics::br285::MainCircuit const &circuit() { return circuit_of(loco); }
	physics::br285::MainCircuit &circuit_for_test() {
		auto *main{dynamic_cast<physics::br285::MainCircuit *>(loco->DieselCircuitForTest())};
		REQUIRE(main != nullptr);
		return *main;
	}
};

// the braking resistor of the file by itself
physics::br285::BrakingResistor resistor_of_file() {
	vehicle loco{definition::source(br285_fiz), 0.0, "br285", 1};
	physics::br285::BrakingResistor resistor;
	resistor.config = circuit_of(loco).Resistor().config;
	REQUIRE(resistor.config.IsValid());
	return resistor;
}

} // namespace

TEST_CASE("br285: dynamic brake envelope") {
	// the reference model with the speed held and the controller at the full dynamic brake in air of 20 degrees: 75 /
	// 150 / 150 / 150 / 96 / 72 / 57.6 / 41.14 kN at 5 / 10 / 20 / 38.4 / 60 / 80 / 100 / 140 km/h, the engine idling at
	// 600 rpm, the DC link at 1800 V, the converters giving it 52.5 / 210.1 / 420.1 A and 806.6 A from 38.4 km/h up
	struct point {
		double speed; // [km/h]
		double force; // [kN]
		double current; // of the converters into the DC link [A]
	};
	constexpr std::array<point, 8> reference{{
	    {5.0, 75.0, 52.51},
	    {10.0, 150.0, 210.05},
	    {20.0, 150.0, 420.11},
	    {38.4, 150.0, 806.61},
	    {60.0, 96.0, 806.61},
	    {80.0, 72.0, 806.61},
	    {100.0, 57.6, 806.61},
	    {140.0, 41.143, 806.61},
	}};
	air_temperature const air{20.f};
	std::string measured;
	for (auto const &expected : reference) {
		rolling run;
		auto &loco{run.loco};
		test::HoldSpeed(run.driven, expected.speed, 5.0);
		CHECK(loco->Ft() == doctest::Approx(0.0));
		CHECK_FALSE(loco->brakes.electrodynamic.on);
		full_brake(run.driven);
		// the effort goes down to the whole in 4 s, the force with it and no faster than 150 kN/s
		auto previous{loco->Ft()};
		auto fastest{0.0};
		test::HoldSpeed(run.driven, expected.speed, 15.0, [&loco, &previous, &fastest](double) {
			fastest = std::max(fastest, std::abs(loco->Ft() - previous) / test::heldStep);
			previous = loco->Ft();
		});
		auto const &circuit{run.circuit()};
		auto const &resistor{circuit.Resistor()};
		auto const force{-loco->Ft() / 1000.0};
		measured += std::format("{} km/h {:.3f} kN {:.1f} A {:.1f} kW; ", expected.speed, force, -circuit.Link().TractionCurrent(), resistor.Power() / 1000.0);
		INFO(expected.speed, " km/h: ", force, " kN, ", 60.0 * loco->enrot, " rpm, ", circuit.Voltage(), " V, ", circuit.Link().TractionCurrent(), " A, ", resistor.Power() / 1000.0, " kW to the resistor of ",
		     resistor.Temperature(), " deg C");
		CHECK(loco->EimicReal() == doctest::Approx(-1.0));
		CHECK(force == doctest::Approx(expected.force).epsilon(0.02));
		CHECK(force == doctest::Approx(brake_envelope(expected.speed)).epsilon(0.02));
		CHECK(fastest <= 150000.0 * 1.001);
		// against the motion through the gear: the moment of a motor is the smaller by its losses
		CHECK(circuit.MotorMoment(0) < 0.0);
		CHECK(4.0 * circuit.MotorMoment(0) * (115.0 / 22.0) / 0.98 / 0.605 == doctest::Approx(loco->Ft()).epsilon(0.0001));
		// the engine idles, the chopper holds the DC link at 1800 V, the rectifier gives nothing
		CHECK(60.0 * loco->enrot == doctest::Approx(600.0).epsilon(0.01));
		CHECK(circuit.Voltage() == doctest::Approx(1800.0));
		CHECK(circuit.Current() == 0.0);
		CHECK(-circuit.Link().TractionCurrent() == doctest::Approx(expected.current).epsilon(0.02));
		// the auxiliaries of the DC link (18.2 kW, the force being under 120 kN, or 30 kW) and the fans of the resistor
		// take theirs of what the motors give, the resistor the rest: the reference model sends it all, 1451.9 kW
		auto const given{force * expected.speed / 3.6 * tractionEfficiency};
		auto const auxiliaries{circuit.AuxiliaryPower(loco->Ft()) / 1000.0 + resistor.FanDraw() / 1000.0};
		CHECK(resistor.Power() / 1000.0 == doctest::Approx(given - auxiliaries).epsilon(0.0001));
		CHECK(resistor.Power() / 1000.0 <= 1451.9 * 1.001);
		CHECK(circuit.ShaftPower() == doctest::Approx(test::br285::cooling_of(loco).FanPower()).epsilon(0.0001));
		// the vehicle shows the brake, and the fans of the resistor run
		CHECK(circuit.IsDynamicBraking());
		CHECK(loco->brakes.electrodynamic.on);
		CHECK(circuit.BrakingResistorFanStage() == (given > 2.0 * 400.0 ? 2 : 1));
		CHECK(loco->brakes.electrodynamic.resistorFansRunning);
		CHECK(std::isfinite(loco->Im));
	}
	MESSAGE(measured);
}

TEST_CASE("br285: the dynamic brake by the effort set, the way the wheels turn and what it needs") {
	air_temperature const air{20.f};
	SUBCASE("the effort is the share of what the brake gives at the speed") {
		// the reference model with the controller at -0.5 at 100 km/h: 28.8 kN, half of the 57.6 kN there
		rolling run;
		auto &loco{run.loco};
		test::HoldSpeed(run.driven, 100.0, 2.0);
		full_brake(run.driven);
		// the effort goes down by 0.25 a second: held after 2 s by the next position of the controller
		test::HoldSpeed(run.driven, 100.0, 2.0);
		loco->IncMainCtrl(1);
		REQUIRE(loco->MainCtrlPos() == 1);
		test::HoldSpeed(run.driven, 100.0, 10.0);
		INFO("effort ", loco->EimicReal(), ", ", loco->Ft() / 1000.0, " kN");
		CHECK(loco->EimicReal() == doctest::Approx(-0.5).epsilon(0.02));
		CHECK(-loco->Ft() / 1000.0 == doctest::Approx(-loco->EimicReal() * 57.6).epsilon(0.001));
		CHECK(-loco->Ft() / 1000.0 == doctest::Approx(28.8).epsilon(0.02));
		// back at no effort the brake lets go
		no_effort(loco.physics());
		test::HoldSpeed(run.driven, 100.0, 6.0);
		CHECK(loco->Ft() == doctest::Approx(0.0));
		CHECK_FALSE(loco->brakes.electrodynamic.on);
	}
	SUBCASE("standing it gives nothing, and it brakes against the motion whichever way the reverser is set") {
		rolling run;
		auto &loco{run.loco};
		full_brake(run.driven);
		test::HoldSpeed(run.driven, 0.0, 6.0);
		CHECK(loco->EimicReal() == doctest::Approx(-1.0));
		CHECK(loco->Ft() == 0.0);
		CHECK_FALSE(loco->brakes.electrodynamic.on);
		// rolling back with the reverser forwards: the force forwards
		test::HoldSpeed(run.driven, -60.0, 6.0);
		CHECK(loco->Ft() / 1000.0 == doctest::Approx(96.0).epsilon(0.02));
		CHECK(loco->brakes.electrodynamic.on);
		CHECK(run.circuit().Resistor().Power() > 0.0);
		// and forwards again, through a stop: no speed turns round at once
		test::HoldSpeed(run.driven, 0.0, 3.0);
		CHECK(loco->Ft() == 0.0);
		test::HoldSpeed(run.driven, 60.0, 6.0);
		CHECK(loco->Ft() / 1000.0 == doctest::Approx(-96.0).epsilon(0.02));
	}
	SUBCASE("backwards with the reverser it brakes the same") {
		vehicle loco{definition::source(br285_fiz), 0.0, "br285", 1};
		auto const driven{test::driving(loco)};
		rig(loco);
		REQUIRE(test::start_up(driven, test::heldTrack));
		release_brakes(driven);
		for (int i = 0; i < 6 && loco->DirActive >= 0; ++i) {
			loco->DirectionBackward();
		}
		REQUIRE(loco->DirActive < 0);
		full_brake(driven);
		test::HoldSpeed(driven, -80.0, 10.0);
		CHECK(loco->Ft() / 1000.0 == doctest::Approx(72.0).epsilon(0.02));
		CHECK(loco->brakes.electrodynamic.on);
	}
	SUBCASE("with the reverser in neutral or the engine stopped there is no brake") {
		rolling run;
		auto &loco{run.loco};
		full_brake(run.driven);
		test::HoldSpeed(run.driven, 80.0, 8.0);
		REQUIRE(-loco->Ft() / 1000.0 == doctest::Approx(72.0).epsilon(0.02));
		for (int i = 0; i < 3 && loco->DirActive != 0; ++i) {
			loco->DirectionBackward();
		}
		REQUIRE(loco->DirActive == 0);
		test::HoldSpeed(run.driven, 80.0, 3.0);
		CHECK(loco->Ft() == 0.0);
		CHECK_FALSE(loco->brakes.electrodynamic.on);
		CHECK(run.circuit().Resistor().Power() == 0.0);
		for (int i = 0; i < 3 && loco->DirActive <= 0; ++i) {
			loco->DirectionForward();
		}
		test::HoldSpeed(run.driven, 80.0, 8.0);
		REQUIRE(-loco->Ft() / 1000.0 == doctest::Approx(72.0).epsilon(0.02));
		// the engine stopped: no control of the converters to brake by
		loco->MainSwitch(false);
		test::HoldSpeed(run.driven, 80.0, 30.0);
		INFO(60.0 * loco->enrot, " rpm, ", loco->Ft(), " N");
		CHECK(loco->Ft() == 0.0);
		CHECK_FALSE(loco->brakes.electrodynamic.on);
		CHECK(run.circuit().Resistor().Power() == 0.0);
	}
	SUBCASE("the reverser turned round while it brakes: the force never drives") {
		// at the full brake the reverser may be moved (DirChangeMaxPos): through neutral to backwards in two steps, the
		// force of the step before is then one in the direction of the motion, which converters that brake don't give
		rolling run;
		auto &loco{run.loco};
		full_brake(run.driven);
		test::HoldSpeed(run.driven, 60.0, 8.0);
		REQUIRE(-loco->Ft() / 1000.0 == doctest::Approx(96.0).epsilon(0.02));
		auto const &circuit{run.circuit()};
		auto const idling{circuit.ShaftPower()};
		auto greatestForce{0.0};
		auto greatestShaft{0.0};
		auto const watch{[&loco, &circuit, &greatestForce, &greatestShaft](double) {
			greatestForce = std::max(greatestForce, loco->Ft());
			greatestShaft = std::max(greatestShaft, circuit.ShaftPower());
		}};
		REQUIRE(loco->DirectionBackward());
		REQUIRE(loco->DirActive == 0);
		test::HoldSpeed(run.driven, 60.0, test::heldStep, watch);
		CHECK(loco->Ft() == 0.0);
		REQUIRE(loco->DirectionBackward());
		REQUIRE(loco->DirActive < 0);
		test::HoldSpeed(run.driven, 60.0, 3.0, watch);
		INFO("the greatest force forwards ", greatestForce, " N, the greatest power on the shaft ", greatestShaft, " W, idling ", idling, " W");
		// never forwards, the way it rolls, and the engine is never loaded with the power of a tractive force: its shaft
		// carries the fan of the cooling and at most the auxiliaries of the DC link (30 kW and the 16 kW of the fan of
		// the resistor)
		CHECK(greatestForce <= 0.0);
		CHECK(greatestShaft <= idling + 46.0e3 / 0.9728 + 1.0);
		// and it brakes on, backwards by the reverser
		CHECK(loco->Ft() / 1000.0 == doctest::Approx(-96.0).epsilon(0.02));
		CHECK(loco->brakes.electrodynamic.on);
		CHECK(60.0 * loco->enrot == doctest::Approx(600.0).epsilon(0.01));
	}
	SUBCASE("a file without the numbers of the brake and without the resistor drives, and doesn't brake") {
		test::scratch_folder const folder{"br285_no_dynamic_brake"};
		test::log_capture const log;
		auto const path{test::FizChanged(folder, br285_fiz, "br285.fiz", {{" DynBrakeForce=150 DynBrakePower=1600 DynBrakeFullSpeed=10", ""}, {"\nTraxxBrakeResistor:", "\n//TraxxBrakeResistor:"}})};
		vehicle loco{definition::source(path), 0.0, "br285", 1};
		CHECK_FALSE(test::Logged(log, "the main circuit of the BR 285 needs"));
		auto const &circuit{circuit_of(loco)};
		CHECK(circuit.IsDefined());
		CHECK_FALSE(circuit.Resistor().config.IsValid());
		auto const driven{test::driving(loco)};
		rig(loco);
		make_ready(driven);
		full_brake(driven);
		auto greatest{0.0};
		test::HoldSpeed(driven, 80.0, 10.0, [&loco, &greatest](double) { greatest = std::max(greatest, std::abs(loco->Ft())); });
		CHECK(loco->EimicReal() == doctest::Approx(-1.0));
		CHECK(greatest == 0.0);
		CHECK_FALSE(loco->brakes.electrodynamic.on);
		CHECK_FALSE(loco->brakes.electrodynamic.resistorFansRunning);
		full_effort(driven);
		test::HoldSpeed(driven, 80.0, 40.0);
		CHECK(loco->Ft() / 1000.0 == doctest::Approx(2042.8 * 3.6 / 80.0).epsilon(0.01));
	}
}

TEST_CASE("br285: the control of the dynamic brake never gives a force which drives") {
	// the part by itself, with the numbers of the brake of the file: 150 kN from 10 km/h up, 1600 kW
	physics::br285::PowerChain const chain{.generatorEfficiency = 0.9728, .tractionEfficiency = tractionEfficiency, .auxiliaryPower = 18.2e3, .fanPower = 2.38e3};
	physics::br285::TractionController control;
	control.config.startingForce = 300.09e3;
	control.config.wheelPower = 2042.8e3;
	control.config.forceRate = 150.0e3;
	control.config.loadLine.points = {{0.0, 600.0}, {1.0, 1800.0}};
	control.config.brakeForce = 150.0e3;
	control.config.brakePower = 1600.0e3;
	control.config.brakeFullSpeed = 10.0 / 3.6;
	// the engine idling with what it can give there, or at its rated revolutions with its whole power
	auto const stepped{[&control, chain](double const effort, double const speed, double const enginePower = 150.0e3) {
		control.Update({.effort = effort,
		                .speed = speed,
		                .engineRpm = enginePower > 1.0e6 ? 1800.0 : 600.0,
		                .enginePower = enginePower,
		                .ratedPower = 2.4e6,
		                .chain = chain,
		                .dt = 0.01,
		                .resistorShare = 1.0,
		                .generatedLimit = 1.8e6});
	}};
	auto const settled{[&stepped](double const effort, double const speed) {
		for (int step = 0; step < 300; ++step) {
			stepped(effort, speed);
		}
	}};
	SUBCASE("resistors which take half their power cap the power of the brake, not its force") {
		auto const halved{[&control, chain](double const speed) {
			for (int step = 0; step < 300; ++step) {
				control.Update({.effort = -1.0, .speed = speed, .engineRpm = 600.0, .enginePower = 150.0e3, .ratedPower = 2.4e6, .chain = chain, .dt = 0.01, .resistorShare = 0.5, .generatedLimit = 1.8e6});
			}
		}};
		// at 10 km/h the whole force needs 417 kW, under the 800 kW left
		halved(10.0 / 3.6);
		CHECK(control.Force() == doctest::Approx(-150.0e3));
		// at 72 km/h the envelope is 1600 kW, 80 kN: half the power is 40 kN
		halved(20.0);
		CHECK(control.Force() == doctest::Approx(-40.0e3));
	}
	SUBCASE("the engine stopped: no control of the converters, no brake") {
		settled(-1.0, 20.0);
		REQUIRE(control.Force() == doctest::Approx(-80.0e3));
		REQUIRE(control.IsBraking());
		stepped(-1.0, 20.0, 0.0);
		CHECK(control.BrakeDemand() == doctest::Approx(80.0e3));
		CHECK(control.Force() == 0.0);
		CHECK(control.WheelPower() == 0.0);
		CHECK_FALSE(control.IsBraking());
	}
	SUBCASE("the speed turned round at once, as by the reverser: no force the way of the motion") {
		settled(-1.0, 20.0);
		REQUIRE(control.Force() == doctest::Approx(-80.0e3));
		stepped(-1.0, -20.0);
		// nothing is left of the force against the reverser, and the brake builds up against the motion at its pace
		CHECK(control.Force() == doctest::Approx(1500.0));
		CHECK(control.WheelPower() <= 0.0);
		CHECK(control.ShaftDemand() <= chain.ShaftFromWheel(0.0));
		settled(-1.0, -20.0);
		CHECK(control.Force() == doctest::Approx(80.0e3));
		// and back
		stepped(-1.0, 20.0);
		CHECK(control.Force() == doctest::Approx(-1500.0));
		CHECK(control.WheelPower() <= 0.0);
	}
	SUBCASE("the brake let go as the speed turns round: the force against the reverser doesn't push") {
		settled(-1.0, 20.0);
		stepped(0.0, -20.0);
		CHECK(control.Force() == 0.0);
		CHECK(control.WheelPower() == 0.0);
	}
	SUBCASE("the brake let go otherwise, the force goes at its pace, and so does a tractive one") {
		settled(-1.0, 20.0);
		stepped(0.0, 20.0);
		CHECK(control.Force() == doctest::Approx(-78.5e3));
		settled(0.0, 20.0);
		CHECK(control.Force() == doctest::Approx(0.0));
		stepped(1.0, 20.0, 2.4e6);
		stepped(1.0, 20.0, 2.4e6);
		CHECK(control.Force() == doctest::Approx(3000.0));
		stepped(0.0, 20.0, 2.4e6);
		CHECK(control.Force() == doctest::Approx(1500.0));
	}
	SUBCASE("standing it gives nothing, whatever the envelope of its numbers gives at rest") {
		// a brake with its whole force down to rest and under no power (a file can't have it: the circuit needs
		// DynBrakeFullSpeed)
		control.config.brakeFullSpeed = 0.0;
		control.config.brakePower = 0.0;
		CHECK(control.BrakeEnvelope(0.0) == doctest::Approx(150.0e3));
		settled(-1.0, 0.0);
		CHECK(control.Force() == 0.0);
		CHECK(control.WheelPower() == 0.0);
		CHECK_FALSE(control.IsBraking());
		// moving it brakes against the motion, either way
		settled(-1.0, 0.01);
		CHECK(control.Force() == doctest::Approx(-150.0e3));
		CHECK(control.IsBraking());
		stepped(-1.0, -0.01);
		CHECK(control.Force() == doctest::Approx(1500.0));
		settled(-1.0, -0.01);
		CHECK(control.Force() == doctest::Approx(150.0e3));
		CHECK(control.IsBraking());
		// and stopped again the force goes, at its pace
		stepped(-1.0, 0.0);
		CHECK(control.Force() == doctest::Approx(148.5e3));
		settled(-1.0, 0.0);
		CHECK(control.Force() == doctest::Approx(0.0));
	}
}

TEST_CASE("br285: braking resistor") {
	// the reference model: a branch with 800 kW for an hour in air of 40 degrees ends at 300.0 deg C with 3.800 ohm,
	// taking 852.6 kW at most at the 1800 V of the DC link; cold, 2.77 ohm and 1169.7 kW
	using physics::br285::BrakingResistor;
	auto resistor{resistor_of_file()};
	auto const branches{resistor.config.branches};
	SUBCASE("an hour of the rated power in air of 40 degrees") {
		resistor.Update({.power = 0.0, .ambient = 40.0, .dt = 0.1});
		CHECK(resistor.Temperature() == doctest::Approx(40.0));
		CHECK(resistor.FanState() == BrakingResistor::Fan::standing);
		auto greatest{0.0};
		for (int step = 0; step < 36000; ++step) {
			resistor.Update({.power = 800.0e3 * branches, .ambient = 40.0, .dt = 0.1});
			greatest = std::max(greatest, resistor.Temperature());
		}
		MESSAGE(std::format("after an hour {:.3f} deg C, {:.4f} ohm, {:.2f} kW at most at 1800 V", resistor.Temperature(), resistor.Resistance(), resistor.GreatestPower(1800.0) / 1000.0));
		CHECK(greatest <= 300.0);
		CHECK(resistor.Temperature() == doctest::Approx(300.0).epsilon(0.001));
		CHECK(resistor.Resistance() == doctest::Approx(3.8).epsilon(0.01));
		CHECK(resistor.GreatestPower(1800.0) / 1000.0 == doctest::Approx(852.63).epsilon(0.01));
		CHECK(resistor.FanState() == BrakingResistor::Fan::fast);
		// one fan for both branches
		CHECK(resistor.FanDraw() == doctest::Approx(16.0e3));
		CHECK(resistor.Power() == doctest::Approx(800.0e3 * branches));
		CHECK(resistor.Duty(1800.0) == doctest::Approx(800.0 / 852.63).epsilon(0.01));
		// left alone it cools: the fan fast down to 200 deg C, slow down to 60 deg C, then standing
		auto slowAt{0.0};
		auto standingAt{0.0};
		for (int step = 0; step < 36000 && resistor.FanState() != BrakingResistor::Fan::standing; ++step) {
			auto const before{resistor.FanState()};
			auto const temperature{resistor.Temperature()};
			resistor.Update({.power = 0.0, .ambient = 40.0, .dt = 0.1});
			if (before == BrakingResistor::Fan::fast && resistor.FanState() == BrakingResistor::Fan::slow) {
				slowAt = temperature;
			}
			if (before == BrakingResistor::Fan::slow && resistor.FanState() == BrakingResistor::Fan::standing) {
				standingAt = temperature;
			}
		}
		CHECK(slowAt == doctest::Approx(200.0).epsilon(0.01));
		CHECK(standingAt == doctest::Approx(60.0).epsilon(0.01));
		CHECK(resistor.FanDraw() == 0.0);
	}
	SUBCASE("the step doesn't change where it ends") {
		// half a minute of the rated power in air of 40 degrees, a little over the 26.6 s its heat and its fan make
		// (Capacity / UA), by steps of 0.1 s and of 0.001 s
		auto fine{resistor};
		for (int step = 0; step < 300; ++step) {
			resistor.Update({.power = 800.0e3 * branches, .ambient = 40.0, .dt = 0.1});
		}
		for (int step = 0; step < 30000; ++step) {
			fine.Update({.power = 800.0e3 * branches, .ambient = 40.0, .dt = 0.001});
		}
		MESSAGE(std::format("after 30 s by steps of 0.1 s {:.4f} deg C, of 0.001 s {:.4f} deg C", resistor.Temperature(), fine.Temperature()));
		CHECK(resistor.Temperature() > 150.0);
		CHECK(resistor.Temperature() < 250.0);
		CHECK(resistor.Temperature() == doctest::Approx(fine.Temperature()).epsilon(0.002));
		CHECK(resistor.FanState() == fine.FanState());
	}
	SUBCASE("cold, and the resistance by the temperature") {
		resistor.SetTemperatureForTest(20.0);
		CHECK(resistor.Resistance() == doctest::Approx(2.77));
		CHECK(resistor.GreatestPower(1800.0) / 1000.0 == doctest::Approx(1169.68).epsilon(0.001));
		CHECK(resistor.Share(1800.0) == 1.0);
		CHECK(resistor.Capacity(1800.0) == doctest::Approx(800.0e3 * branches));
		resistor.SetTemperatureForTest(300.0);
		CHECK(resistor.Resistance() == doctest::Approx(3.8).epsilon(0.0001));
		resistor.SetTemperatureForTest(-40.0);
		CHECK(resistor.Resistance() == doctest::Approx(2.77 * (1.0 - 60.0 * 1.328e-3)));
	}
	SUBCASE("the power it may take is taken back over the last 20 K") {
		for (auto const &[temperature, allowed] : std::vector<std::pair<double, double>>{{270.0, 1.0}, {280.0, 1.0}, {285.0, 0.75}, {290.0, 0.5}, {300.0, 0.0}, {320.0, 0.0}}) {
			CAPTURE(temperature);
			resistor.SetTemperatureForTest(temperature);
			CHECK(resistor.Allowed() == doctest::Approx(allowed));
			// at 1800 V a warm branch could take more than its 800 kW, so the share of the brake's force is the smaller
			// by less than what it may take
			CHECK(resistor.Share(1800.0) == doctest::Approx(std::min(1.0, allowed * resistor.GreatestPower(1800.0) / 800.0e3)));
		}
		resistor.SetTemperatureForTest(290.0);
		CHECK(resistor.Share(1800.0) == doctest::Approx(0.5381).epsilon(0.001));
	}
	SUBCASE("the fan by the power and by the temperature") {
		struct state {
			double temperature;
			double power; // of a branch [kW]
			BrakingResistor::Fan before;
			BrakingResistor::Fan after;
		};
		using enum BrakingResistor::Fan;
		for (auto const &[temperature, power, before, after] : std::vector<state>{
		         {20.0, 0.0, standing, standing},
		         {20.0, 19.0, standing, standing},
		         {20.0, 21.0, standing, slow},
		         {20.0, 399.0, standing, slow},
		         {20.0, 401.0, standing, fast},
		         {81.0, 0.0, standing, slow},
		         {201.0, 0.0, standing, fast},
		         // between 60 and 80 deg C without a power it runs on as it did
		         {70.0, 0.0, slow, slow},
		         {70.0, 0.0, standing, standing},
		         {59.0, 0.0, slow, standing},
		     }) {
			CAPTURE(temperature);
			CAPTURE(power);
			auto saved{resistor.Save()};
			saved.temperature = temperature;
			saved.fan = before;
			saved.warmed = true;
			resistor.Restore(saved);
			resistor.Update({.power = power * 1000.0 * branches, .ambient = 20.0, .dt = 1.0e-6});
			CHECK(resistor.FanState() == after);
		}
	}
	SUBCASE("without its numbers it takes nothing and stays as it is") {
		BrakingResistor none;
		CHECK_FALSE(none.config.IsValid());
		none.Update({.power = 1.0e6, .ambient = 40.0, .dt = 1.0});
		CHECK(none.Temperature() == doctest::Approx(20.0));
		CHECK(none.Power() == 0.0);
		CHECK(none.Share(1800.0) == 0.0);
		CHECK(none.Capacity(1800.0) == 0.0);
		CHECK(none.Duty(1800.0) == 0.0);
		CHECK(none.FanDraw() == 0.0);
	}
	SUBCASE("in the vehicle a hot resistor takes the force of the brake back") {
		// at 60 km/h the brake gives 96 kN; at 290 deg C the branches may take half of what they can at 1800 V, 0.538 of
		// their rated power, as in the reference model; at 300 deg C nothing, under 280 deg C all
		air_temperature const air{20.f};
		rolling run;
		auto &loco{run.loco};
		full_brake(run.driven);
		test::HoldSpeed(run.driven, 60.0, 8.0);
		REQUIRE(-loco->Ft() / 1000.0 == doctest::Approx(96.0).epsilon(0.02));
		auto &circuit{run.circuit_for_test()};
		for (auto const &[temperature, share] : std::vector<std::pair<double, double>>{{290.0, 0.5381}, {300.0, 0.0}, {279.0, 1.0}}) {
			CAPTURE(temperature);
			auto const held{temperature};
			test::HoldSpeed(run.driven, 60.0, 3.0, [&circuit, held](double) { circuit.SetResistorTemperatureForTest(held); });
			INFO("the force ", loco->Ft() / 1000.0, " kN");
			CHECK(-loco->Ft() / 1000.0 == doctest::Approx(share * 96.0).epsilon(0.02).scale(1.0));
			CHECK(loco->brakes.electrodynamic.on == (share > 0.0));
		}
	}
}

TEST_CASE("br285: long descent on the dynamic brake") {
	// the reference model: 20 minutes at 80 km/h (the speed held, as there) with the controller at the full dynamic brake
	// in air of 20 degrees: 72.0 kN, the fan of the resistor at its second speed, 1451.9 kW to the resistor, whose
	// branches end at 255.9 deg C with 3.638 ohm. here the auxiliaries of the DC link (18.2 kW) and the fan of the
	// resistor (16 kW, one for both branches) are fed from what the motors give, so the resistor gets 1417.7 kW and ends
	// at 250.4 deg C
	air_temperature const air{20.f};
	rolling run;
	auto &loco{run.loco};
	test::HoldSpeed(run.driven, 80.0, 5.0);
	full_brake(run.driven);
	auto const &circuit{run.circuit()};
	auto const &resistor{circuit.Resistor()};
	auto greatest{0.0};
	auto fansAlways{true};
	test::HoldSpeed(run.driven, 80.0, 1200.0, [&loco, &resistor, &greatest, &fansAlways](double const time) {
		greatest = std::max(greatest, resistor.Temperature());
		fansAlways = fansAlways && (time < 5.0 || loco->brakes.electrodynamic.resistorFansRunning);
	});
	MESSAGE(std::format("after 20 min at 80 km/h: {:.2f} kN, {:.1f} kW to the resistor, {:.2f} deg C (the greatest {:.2f}), {:.4f} ohm, the chopper closed {:.3f} of the time, the fan at speed {}, the engine at {:.1f} rpm",
	                    -loco->Ft() / 1000.0, resistor.Power() / 1000.0, resistor.Temperature(), greatest, resistor.Resistance(), resistor.Duty(circuit.Voltage()), circuit.BrakingResistorFanStage(), 60.0 * loco->enrot));
	CHECK(greatest <= 300.0);
	CHECK(circuit.BrakingResistorFanStage() == 2);
	CHECK(fansAlways);
	// nothing is taken back of the force: the resistor stays under 280 deg C
	CHECK(-loco->Ft() / 1000.0 == doctest::Approx(72.0).epsilon(0.02));
	CHECK(resistor.Allowed() == 1.0);
	// the balance of a branch: its power against the 3.077 kW/K of its fan
	CHECK(resistor.Power() / 1000.0 == doctest::Approx(1600.0 * tractionEfficiency - 18.2 - 16.0).epsilon(0.001));
	CHECK(resistor.Temperature() == doctest::Approx(250.37).epsilon(0.002));
	CHECK(resistor.Temperature() == doctest::Approx(20.0 + resistor.Power() / 2000.0 / 3.077).epsilon(0.001));
	// within 4 % of the reference model's 255.9 deg C, under it by what the auxiliaries take
	CHECK(resistor.Temperature() == doctest::Approx(255.93).epsilon(0.04));
	CHECK(resistor.Temperature() < 255.93);
	CHECK(60.0 * loco->enrot == doctest::Approx(600.0).epsilon(0.01));
	// the brake let go, the fans run on until the resistor has cooled to 60 deg C, and the engine carries them with the
	// other auxiliaries meanwhile
	no_effort(loco.physics());
	test::HoldSpeed(run.driven, 80.0, 10.0);
	CHECK(loco->Ft() == doctest::Approx(0.0));
	CHECK_FALSE(loco->brakes.electrodynamic.on);
	CHECK(resistor.Power() == 0.0);
	CHECK(loco->brakes.electrodynamic.resistorFansRunning);
	CHECK(circuit.ShaftPower() == doctest::Approx((18.2e3 + resistor.FanDraw()) / 0.9728 + test::br285::cooling_of(loco).FanPower()).epsilon(0.0001));
	auto seconds{0};
	while (seconds < 1800 && loco->brakes.electrodynamic.resistorFansRunning) {
		test::HoldSpeed(run.driven, 80.0, 1.0);
		++seconds;
	}
	MESSAGE("the fans of the resistor stop ", 10 + seconds, " s after the brake, at ", resistor.Temperature(), " deg C");
	CHECK_FALSE(loco->brakes.electrodynamic.resistorFansRunning);
	CHECK(circuit.BrakingResistorFanStage() == 0);
	CHECK(resistor.Temperature() == doctest::Approx(60.0).epsilon(0.01));
}

TEST_CASE("br285: the state of the braking resistor goes through the numbers of a snapshot") {
	air_temperature const air{20.f};
	rolling run;
	full_brake(run.driven);
	test::HoldSpeed(run.driven, 80.0, 30.0);
	auto const &circuit{run.circuit()};
	auto const numbers{circuit.SaveNumbers()};
	REQUIRE(numbers.size() == physics::br285::MainCircuit::snapshotNumbers);
	CHECK(numbers[0] == doctest::Approx(-72000.0).epsilon(0.02));
	CHECK(numbers[6] == circuit.Resistor().Temperature());
	CHECK(numbers[7] == circuit.Resistor().Power());
	CHECK(numbers[8] == 2.0);
	CHECK(numbers[9] == 1.0);
	// another vehicle takes them
	vehicle other{definition::source(br285_fiz), 0.0, "br285", 1};
	auto *restored{dynamic_cast<physics::br285::MainCircuit *>(other->DieselCircuitForTest())};
	REQUIRE(restored != nullptr);
	auto const taken{restored->NumbersOf(numbers)};
	CHECK(taken.count == numbers.size());
	CHECK(taken.whole);
	restored->RestoreNumbers(numbers);
	CHECK(restored->SaveNumbers() == numbers);
	CHECK(restored->BrakingResistorFanStage() == 2);
	// numbers which are no state of it aren't taken: too few, a fan of no speed, a power under 0
	CHECK(restored->NumbersOf(std::span{numbers}.first(6)).count == 0);
	auto wrong{numbers};
	wrong[8] = 3.0;
	CHECK(restored->NumbersOf(wrong).count == 0);
	wrong = numbers;
	wrong[7] = -1.0;
	CHECK(restored->NumbersOf(wrong).count == 0);
	wrong = numbers;
	wrong[9] = 0.5;
	CHECK(restored->NumbersOf(wrong).count == 0);
}
