#include "stdafx.h"

#include <algorithm>
#include <cmath>
#include <format>
#include <string>
#include <utility>
#include <vector>

#include "doctest.h"
#include "br285.h"
#include "consist.h"
#include "dieselelectric.h"
#include "drive.h"
#include "input/heldcontrols.h"
#include "physics/brakes.h"
#include "physics/components/br285/maincircuit.h"
#include "physics/components/br285/slipcontroller.h"
#include "physics/components/independentwatch.h"
#include "physics/components/wheelsetadhesion.h"
#include "physics/components/br285/tractioncontroller.h"
#include "physics/components/springreturn.h"
#include "scratch.h"

// the controls of the BR 285 (Bombardier TRAXX F140 DE): its master controller, the interlocks of its traction, the
// engine started cold, the train protection braking over 145 km/h and the independent brake. docs/br285_v1/br285.fiz
// read by the parser of the game, against the maker's papers (the operating manual 3EGK000001N0607 and the short
// description 3EGK000051N0607) and the physics model built from them (Python)

using test::definition;
using test::vehicle;
using namespace test::br285;

namespace {

std::string br285_changed(test::scratch_folder const &Folder, std::vector<std::pair<std::string, std::string>> const &Changes) {
	return test::FizChanged(Folder, br285_fiz, "br285.fiz", Changes);
}

// the locomotive started on a rig, the controller at no effort
struct rolling {
	vehicle loco;
	test::driven driven;
	explicit rolling(std::string const &File = br285_fiz) : loco{definition::source(File), 0.0, "br285", 1}, driven{test::driving(loco)} {
		rig(loco);
		make_ready(driven);
	}
	physics::br285::MainCircuit const &circuit() { return circuit_of(loco); }
	// at the rims, in the direction driven in [kN]
	double force() { return loco->Ft() / 1000.0; }
	// the greatest force of a run at the speed held [kN]
	double greatest_force(double const Speed, double const Seconds) {
		auto greatest{-1.0e9};
		test::HoldSpeed(driven, Speed, Seconds, [this, &greatest](double) { greatest = std::max(greatest, force()); });
		return greatest;
	}
	double position(int const Of) { return loco->brakes.driverValve->GetPos(Of); }
};

// the controller at the position, moved there one position at a time with no step between
void to_position(physics::Vehicle &Loco, int const Position) {
	for (int i = 0; i < 10 && Loco.MainCtrlPos() < Position; ++i) {
		Loco.IncMainCtrl(1);
	}
	for (int i = 0; i < 10 && Loco.MainCtrlPos() > Position; ++i) {
		Loco.DecMainCtrl(1);
	}
	REQUIRE(Loco.MainCtrlPos() == Position);
}

// the control by itself with the numbers of the file, its train brake given the forces or not
physics::br285::TractionController controller(bool const TrainBrake) {
	physics::br285::TractionController control;
	control.config.startingForce = 300.09e3;
	control.config.forceSlope = -1.0534e3 * 3.6;
	control.config.wheelPower = 2042.8e3;
	control.config.forceRate = 150.0e3;
	control.config.loadLine.points = {{0.0, 600.0}, {0.15, 900.0}, {0.40, 1200.0}, {0.70, 1500.0}, {1.0, 1800.0}};
	control.config.brakeForce = 150.0e3;
	control.config.brakePower = 1600.0e3;
	control.config.brakeFullSpeed = 10.0 / 3.6;
	control.config.trainBrakeForceRapid = TrainBrake ? 130.0e3 : 0.0;
	control.config.trainBrakeForce = TrainBrake ? 100.0e3 : 0.0;
	control.config.trainBrakeLeastDrop = 0.15;
	control.config.emergencyBrakeForce = TrainBrake ? 30.0e3 : 0.0;
	control.config.emergencyPipePressure = 2.5;
	control.config.brakePipeHigh = 5.0;
	control.config.brakePipeLow = 3.4;
	control.config.mainAirOff = 6.0;
	control.config.mainAirOn = 7.5;
	control.config.brakedTractionSpeed = 3.0 / 3.6;
	control.config.coldWaterTemperature = 40.0;
	control.config.coldRevolutions = 800.0;
	return control;
}

// what the control is given in a step: full effort, the engine at its rated revolutions, all released and warm
struct state {
	double effort{1.0};
	double speed{10.0}; // [km/h]
	double pipe{5.0};
	double mainAir{10.0};
	bool held{false};
	bool running{true}; // the handle of the train brake at running
	double water{80.0};
	bool edButton{false}; // the button on the head of the brake handle held
};
void settle(physics::br285::TractionController &Control, state const &At, int const Steps = 300) {
	physics::br285::PowerChain const chain{.generatorEfficiency = 0.9728, .tractionEfficiency = 0.985 * 0.940057 * 0.98, .auxiliaryPower = 18.2e3, .fanPower = 0.0};
	for (int step = 0; step < Steps; ++step) {
		Control.Update({.effort = At.effort,
		                .speed = At.speed / 3.6,
		                .engineRpm = 1800.0,
		                .enginePower = 2.4e6,
		                .ratedPower = 2.4e6,
		                .chain = chain,
		                .dt = 0.01,
		                .resistorShare = 1.0,
		                .generatedLimit = 1.8e6,
		                .brakePipePressure = At.pipe,
		                .rapidBrakeSetting = false,
		                .driveReady = true,
		                .tractionHeld = At.held,
		                .mainAirPressure = At.mainAir,
		                .brakeHandleRunning = At.running,
		                .engineWaterTemperature = At.water,
		                .edPriorityButton = At.edButton});
	}
}

} // namespace

TEST_CASE("br285: the controller table") {
	// the integrated controller of the TRAXX (UCList:), A (the operating manual of the E186 D-A-PL, table 3-10): EB+,
	// EBconst, EB-, 0, T-, Tconst, T+, Tmax; the effort goes between none and the whole in 4 s (A), held where the
	// controller is left at const
	air_temperature const air{20.f};
	rolling run;
	auto &loco{run.loco};
	REQUIRE(loco->MainCtrlPosNo == 7);
	REQUIRE(loco->MainCtrlPos() == 3);
	CHECK(loco->MainCtrlNoPowerPos() == 3);
	auto const effort_after{[&run, &loco](int const Position, double const Seconds) {
		to_position(loco.physics(), Position);
		test::HoldSpeed(run.driven, 30.0, Seconds);
		return loco->EimicReal();
	}};
	CHECK(effort_after(3, 1.0) == 0.0);
	// T+: up by a quarter a second, a step of 0.01 as the controller is moved there; Tconst holds
	CHECK(effort_after(6, 2.0) == doctest::Approx(0.51).epsilon(0.02));
	CHECK(effort_after(5, 2.0) == doctest::Approx(0.51).epsilon(0.02));
	// Tmax goes on to the whole
	CHECK(effort_after(7, 3.0) == 1.0);
	// T- down by a quarter a second, Tconst holds again
	CHECK(effort_after(4, 2.0) == doctest::Approx(0.49).epsilon(0.02));
	CHECK(effort_after(5, 2.0) == doctest::Approx(0.49).epsilon(0.02));
	// 0 takes the effort away at once
	to_position(loco.physics(), 3);
	test::HoldSpeed(run.driven, 30.0, test::heldStep);
	CHECK(loco->EimicReal() == 0.0);
	// EB+: down to the whole dynamic brake in 4 s; EBconst holds; EB- back up by a quarter a second
	CHECK(effort_after(0, 2.0) == doctest::Approx(-0.51).epsilon(0.02));
	CHECK(effort_after(0, 2.0) == -1.0);
	CHECK(effort_after(1, 2.0) == -1.0);
	CHECK(effort_after(2, 2.0) == doctest::Approx(-0.49).epsilon(0.02));
	CHECK(effort_after(1, 2.0) == doctest::Approx(-0.49).epsilon(0.02));
	CHECK(effort_after(3, 1.0) == 0.0);
}

TEST_CASE("br285: the positions of the controls which spring back") {
	// A (the operating manual of the E186 D-A-PL, tables 3-10 and 3-11, Z/S): the positions marked S spring back when
	// let go, the controller to its const, the handle of the train brake to 5 bar and to const, the handle of the
	// independent brake to const
	air_temperature const air{20.f};
	rolling run;
	auto &loco{run.loco};
	SUBCASE("the master controller") {
		// EB+, EBconst, EB-, 0, T-, Tconst, T+, Tmax
		std::vector<int> const returns{1, 1, 1, 3, 5, 5, 5, 7};
		for (int position = 0; position <= loco->MainCtrlPosNo; ++position) {
			CAPTURE(position);
			to_position(loco.physics(), position);
			CHECK(loco->MainCtrlReturnPos() == returns[static_cast<std::size_t>(position)]);
		}
	}
	SUBCASE("the handle of the train brake") {
		REQUIRE(loco->brakes.config.driverValveSprings);
		auto &valve{*loco->brakes.driverValve};
		// >5 bar, 5 bar, B-, const, B+, SOS
		std::vector<std::pair<double, double>> const positions{{-1.0, 0.0}, {0.0, 0.0}, {1.0, 2.0}, {2.0, 2.0}, {3.0, 2.0}, {4.0, 4.0}};
		for (auto const &[at, to] : positions) {
			CAPTURE(at);
			CHECK(physics::springs::TrainBrakeHandle(valve, at) == to);
		}
	}
	SUBCASE("the handle of the independent brake") {
		REQUIRE(loco->brakes.config.independentSprings);
		// released, less, const, more, applied, by the keys one at a time
		std::vector<double> const steps{0.0, 0.25, 0.5, 0.75, 1.0};
		auto position{0.0};
		for (std::size_t i = 1; i < steps.size(); ++i) {
			position = physics::springs::IndependentBrakeStep(position, true);
			CHECK(position == steps[i]);
		}
		CHECK(physics::springs::IndependentBrakeStep(1.0, true) == 1.0);
		CHECK(physics::springs::IndependentBrakeStep(0.6, false) == 0.5);
		CHECK(physics::springs::IndependentBrakeStep(0.0, false) == 0.0);
		for (auto const &[at, to] : std::vector<std::pair<double, double>>{{0.0, 0.0}, {0.25, 0.5}, {0.5, 0.5}, {0.75, 0.5}, {1.0, 1.0}, {0.1, 0.0}, {0.95, 1.0}}) {
			CAPTURE(at);
			CHECK(physics::springs::IndependentBrake(at) == to);
		}
	}
	SUBCASE("the independent brake at its five positions") {
		// released and less let the air go, const holds it, more and applied put it in
		test::HoldSpeed(run.driven, 0.0, 1.0);
		auto const cylinders_after{[&run, &loco](double const Position, double const Seconds) {
			loco->brakes.SetIndependentPosition(Position);
			test::HoldSpeed(run.driven, 0.0, Seconds);
			return loco->brakes.cylinderPressure;
		}};
		auto const more{cylinders_after(0.75, 3.0)};
		CHECK(more > 0.5);
		// held, once the air has caught up with what the handle had asked for, it stays
		auto const held{cylinders_after(0.5, 5.0)};
		CHECK(held < 3.5);
		CHECK(cylinders_after(0.5, 5.0) == doctest::Approx(held).epsilon(0.01));
		CHECK(cylinders_after(1.0, 20.0) == doctest::Approx(3.6).epsilon(0.02));
		auto const less{cylinders_after(0.25, 3.0)};
		CHECK(less < 3.4);
		CHECK(less > 0.1);
		CHECK(cylinders_after(0.0, 30.0) < 0.05);
	}
	SUBCASE("a vehicle without the keys keeps its controls where they are let go") {
		test::scratch_folder const folder{"br285_springs"};
		rolling other{br285_changed(folder, {{" ReturnPositions=Yes", ""}, {" BrakeHandleSprings=Yes LocBrakeHandleSprings=Yes", ""}})};
		to_position(other.loco.physics(), 6);
		CHECK(other.loco->MainCtrlReturnPos() == 6);
		CHECK_FALSE(other.loco->brakes.config.driverValveSprings);
		CHECK_FALSE(other.loco->brakes.config.independentSprings);
	}
}

TEST_CASE("br285: the button on the head of the brake handle turns the precedence of the dynamic brake off") {
	// A (the operating manual of the E186 D-A-PL, table 3-11, 4.3): a press turns the precedence of the dynamic brake
	// over the train brake off, the controller at 0; the friction brake then takes the whole train brake. a press again
	// turns it on
	SUBCASE("the control by itself") {
		auto control{controller(true)};
		settle(control, {.effort = 0.0, .speed = 60.0, .pipe = 3.4});
		REQUIRE(control.Force() < -50.0e3);
		REQUIRE(control.BlendedBrakeForce() >= 0.0);
		// pressed with the controller off 0 it does nothing
		settle(control, {.effort = -0.5, .speed = 60.0, .pipe = 3.4, .edButton = true}, 1);
		settle(control, {.effort = -0.5, .speed = 60.0, .pipe = 3.4}, 1);
		CHECK_FALSE(control.IsEDPriorityOff());
		// at 0 a press turns it off, holding the button changes nothing more
		settle(control, {.effort = 0.0, .speed = 60.0, .pipe = 3.4, .edButton = true}, 10);
		CHECK(control.IsEDPriorityOff());
		settle(control, {.effort = 0.0, .speed = 60.0, .pipe = 3.4});
		CHECK(control.Force() == 0.0);
		CHECK(control.BlendedBrakeForce() < 0.0);
		// it goes through the state the control saves
		auto other{controller(true)};
		other.Restore(control.Save());
		CHECK(other.IsEDPriorityOff());
		// a press again turns it on, at any position of the controller
		settle(control, {.effort = -0.5, .speed = 60.0, .pipe = 3.4, .edButton = true}, 1);
		CHECK_FALSE(control.IsEDPriorityOff());
	}
	SUBCASE("the locomotive: the first universal brake button") {
		air_temperature const air{20.f};
		rolling run;
		REQUIRE(run.loco->brakes.config.universalButtonActions[0] == TUniversalBrake::ub_EDPriority);
		test::HoldSpeed(run.driven, 60.0, 1.0);
		run.loco->UniversalBrakeButton(0, 1);
		test::HoldSpeed(run.driven, 60.0, test::heldStep);
		run.loco->UniversalBrakeButton(0, 0);
		test::HoldSpeed(run.driven, 60.0, test::heldStep);
		REQUIRE(run.circuit().Controller().IsEDPriorityOff());
		run.loco->BrakeLevelSet(run.position(bh_FB));
		test::HoldSpeed(run.driven, 60.0, 15.0);
		// no force of the motors, the cylinders filled by the train brake
		CHECK(std::abs(run.force()) < 0.5);
		CHECK(run.loco->brakes.cylinderPressure > 2.0);
	}
}

TEST_CASE("springs: the time a control has been let go") {
	physics::springs::Release release;
	CHECK_FALSE(release.Due());
	release.Update(true, 1.0);
	CHECK_FALSE(release.Due());
	release.Update(false, 0.3);
	CHECK_FALSE(release.Due());
	release.Update(false, 0.3);
	CHECK(release.Due());
	// held again it starts over
	release.Update(true, 0.1);
	release.Update(false, 0.4);
	CHECK_FALSE(release.Due());
}

TEST_CASE("springs: a notch of the mouse wheel moves a control and lets it go at once") {
	// the wheel posts a press and never a release (drivermouse_input::scroll()): taken as held, the control would
	// stay where the notch put it, the BR 285's controller at T+ with the effort rising to the whole
	using enum user_command;
	SUBCASE("the press of a notch says so to the commands of the three controls, and to no other") {
		for (auto const command : {mastercontrollerincrease, mastercontrollerincreasefast, mastercontrollerdecrease, mastercontrollerdecreasefast, mastercontrollerset}) {
			CHECK(input::HeldControlOf(command) == input::HeldControl::masterController);
			CHECK(input::NotchParam2(command) == input::pressWithoutRelease);
		}
		for (auto const command : {trainbrakeincrease, trainbrakedecrease, trainbrakeset, trainbrakecharging, trainbrakerelease, trainbrakefirstservice, trainbrakeservice,
		                           trainbrakefullservice, trainbrakehandleoff, trainbrakeemergency}) {
			CHECK(input::HeldControlOf(command) == input::HeldControl::trainBrake);
			CHECK(input::NotchParam2(command) == input::pressWithoutRelease);
		}
		for (auto const command : {independentbrakeincrease, independentbrakeincreasefast, independentbrakedecrease, independentbrakedecreasefast, independentbrakeset}) {
			CHECK(input::HeldControlOf(command) == input::HeldControl::independentBrake);
			CHECK(input::NotchParam2(command) == input::pressWithoutRelease);
		}
		// lightsset and etcsdmi read their param2
		for (auto const command : {none, secondcontrollerincrease, jointcontrollerset, dynamicbrakecontrollerincrease, lightsset, etcsdmi}) {
			CHECK(input::HeldControlOf(command) == input::HeldControl::none);
			CHECK(input::NotchParam2(command) == 0.0);
		}
	}
	SUBCASE("a key holds its control from the press to the release, a notch doesn't") {
		CHECK(input::HoldOf(GLFW_PRESS, 0.0) == input::Hold::held);
		CHECK(input::HoldOf(GLFW_REPEAT, 0.0) == input::Hold::held);
		CHECK(input::HoldOf(GLFW_RELEASE, 0.0) == input::Hold::letGo);
		CHECK(input::HoldOf(GLFW_PRESS, input::pressWithoutRelease) == input::Hold::notch);
		CHECK(input::HoldOf(GLFW_RELEASE, input::pressWithoutRelease) == input::Hold::letGo);
	}
	SUBCASE("a notch lets a control go now unless a key holds it, a key held or let go doesn't") {
		for (auto const wasHeld : {false, true}) {
			CAPTURE(wasHeld);
			CHECK(input::AfterCommand(input::Hold::held, wasHeld).held);
			CHECK_FALSE(input::AfterCommand(input::Hold::held, wasHeld).letGoNow);
			CHECK_FALSE(input::AfterCommand(input::Hold::letGo, wasHeld).held);
			CHECK_FALSE(input::AfterCommand(input::Hold::letGo, wasHeld).letGoNow);
			CHECK(input::AfterCommand(input::Hold::notch, wasHeld).held == wasHeld);
			CHECK(input::AfterCommand(input::Hold::notch, wasHeld).letGoNow == (false == wasHeld));
		}
	}
	SUBCASE("the time of the control counts from the notch, however long it was left before") {
		physics::springs::Release release;
		release.Update(false, 10.0);
		REQUIRE(release.Due());
		REQUIRE(input::AfterCommand(input::HoldOf(GLFW_PRESS, input::pressWithoutRelease), false).letGoNow);
		release.LetGo();
		CHECK_FALSE(release.Due());
		release.Update(false, 0.3);
		CHECK_FALSE(release.Due());
		release.Update(false, 0.3);
		CHECK(release.Due());
	}
}

TEST_CASE("br285: traction interlocks") {
	// A (S1 9-7/9-8, S2 1-49, 1-68, the operating manual of the E186 D-A-PL 4.3 and 9.3.1): no tractive force with the
	// brake pipe under 3.0 bar, with the main reservoir under 6.0 bar until it is back at 7.5 bar, from the handle of the
	// train brake set off running (B-, const, B+, SOS) until it is back at running with the controller at 0, with the
	// train brake applied over 3 km/h, nor with the spring brake applied. the force goes away at the pace of the control
	// (150 kN/s)
	air_temperature const air{20.f};
	SUBCASE("the brake pipe under 3.0 bar, standing and at 10 km/h") {
		rolling run;
		full_effort(run.driven);
		// standing with the train brake applied the locomotive pulls against it, to start on a gradient
		run.loco.hold_brake_pipe(3.1);
		test::HoldSpeed(run.driven, 0.0, 10.0);
		CHECK(run.force() == doctest::Approx(300.09).epsilon(0.01));
		CHECK_FALSE(run.circuit().Controller().IsTractionLocked());
		run.loco.hold_brake_pipe(2.9);
		test::HoldSpeed(run.driven, 0.0, 3.0);
		CHECK(run.circuit().Controller().IsTractionLocked());
		CHECK(run.greatest_force(0.0, 10.0) <= 0.0);
		// the pressure switch lets go with the pipe back at 3.0 bar
		run.loco.hold_brake_pipe(3.1);
		test::HoldSpeed(run.driven, 0.0, 5.0);
		CHECK(run.force() == doctest::Approx(300.09).epsilon(0.01));
		CHECK_FALSE(run.loco->protection.PressureSwitchTripped());
		// at 10 km/h a pipe at 3.1 bar holds the traction already, as the train brake applied over 3 km/h; that it is
		// the pressure switch which holds it under 3.0 bar shows on the switch itself
		test::HoldSpeed(run.driven, 10.0, 5.0);
		CHECK_FALSE(run.loco->protection.PressureSwitchTripped());
		run.loco.hold_brake_pipe(2.9);
		test::HoldSpeed(run.driven, 10.0, 3.0);
		CHECK(run.loco->protection.PressureSwitchTripped());
		CHECK(run.circuit().Controller().IsTractionLocked());
		CHECK(run.greatest_force(10.0, 10.0) <= 0.0);
	}
	SUBCASE("the main reservoir under 6.0 bar, until it is back at 7.5 bar") {
		for (auto const speed : {0.0, 10.0}) {
			CAPTURE(speed);
			rolling run;
			full_effort(run.driven);
			test::HoldSpeed(run.driven, speed, 10.0);
			auto const full{run.force()};
			CHECK(full == doctest::Approx(300.09 - 1.0534 * speed).epsilon(0.01));
			run.loco.hold_main_reservoir(5.9);
			test::HoldSpeed(run.driven, speed, 3.0);
			CHECK(run.circuit().Controller().IsMainAirLocked());
			CHECK(run.greatest_force(speed, 10.0) <= 0.0);
			run.loco.hold_main_reservoir(7.45);
			CHECK(run.greatest_force(speed, 10.0) <= 0.0);
			CHECK(run.circuit().Controller().IsMainAirLocked());
			run.loco.hold_main_reservoir(7.55);
			test::HoldSpeed(run.driven, speed, 5.0);
			CHECK_FALSE(run.circuit().Controller().IsMainAirLocked());
			CHECK(run.force() == doctest::Approx(full).epsilon(0.001));
		}
	}
	SUBCASE("the handle of the train brake at B+ at 10 km/h, and standing") {
		for (auto const speed : {10.0, 0.0}) {
			CAPTURE(speed);
			rolling run;
			full_effort(run.driven);
			test::HoldSpeed(run.driven, speed, 10.0);
			REQUIRE(run.force() > 280.0);
			run.loco->BrakeLevelSet(run.position(bh_FB));
			test::HoldSpeed(run.driven, speed, test::heldStep);
			// at once: the pipe hasn't moved yet
			CHECK(run.loco->brakePipe.Pressure() > 4.85);
			CHECK(run.circuit().Controller().IsTractionLocked());
			test::HoldSpeed(run.driven, speed, 3.0);
			CHECK(run.greatest_force(speed, 10.0) <= 0.0);
			// back at running the interlock holds, the controller still asking for the force
			run.loco->BrakeLevelSet(run.position(bh_RP));
			CHECK(run.greatest_force(speed, 20.0) <= 0.0);
			CHECK(run.circuit().Controller().IsHandleLocked());
			// the controller at 0 acknowledges it
			to_position(run.loco.physics(), 3);
			test::HoldSpeed(run.driven, speed, 1.0);
			CHECK_FALSE(run.circuit().Controller().IsHandleLocked());
			full_effort(run.driven);
			CHECK(run.greatest_force(speed, 5.0) > 280.0);
		}
	}
	SUBCASE("the handle at B- and at the lap hold the traction, at running and at the filling stroke not") {
		for (auto const at : {bh_NP, bh_MIN}) {
			CAPTURE(at);
			rolling run;
			full_effort(run.driven);
			test::HoldSpeed(run.driven, 0.0, 10.0);
			REQUIRE(run.force() > 280.0);
			// B- is the position between running and the lap
			run.loco->BrakeLevelSet(at == bh_NP ? run.position(bh_NP) : run.position(bh_RP) + 1.0);
			test::HoldSpeed(run.driven, 0.0, test::heldStep);
			CHECK(run.circuit().Controller().IsHandleLocked());
			// the force goes away at the pace of the control
			test::HoldSpeed(run.driven, 0.0, 3.0);
			CHECK(run.greatest_force(0.0, 5.0) <= 0.0);
		}
		rolling run;
		full_effort(run.driven);
		run.loco->BrakeLevelSet(run.position(bh_FS));
		test::HoldSpeed(run.driven, 0.0, 5.0);
		CHECK_FALSE(run.circuit().Controller().IsHandleLocked());
		CHECK(run.force() > 280.0);
	}
	SUBCASE("the train brake applied: pulling against it up to 3 km/h, none over it") {
		for (auto const speed : {2.5, 3.5}) {
			CAPTURE(speed);
			rolling run;
			run.loco->BrakeDelaySwitch(bdelay_P);
			// the handle to full service and back to running with the controller at 0: the pipe held as that of a long
			// train still releasing
			run.loco->BrakeLevelSet(run.position(bh_FB));
			test::HoldSpeed(run.driven, speed, 10.0);
			run.loco.hold_brake_pipe(run.loco->brakePipe.Pressure());
			run.loco->BrakeLevelSet(run.position(bh_RP));
			test::HoldSpeed(run.driven, speed, 1.0);
			REQUIRE_FALSE(run.circuit().Controller().IsHandleLocked());
			full_effort(run.driven);
			test::HoldSpeed(run.driven, speed, 10.0);
			REQUIRE(run.loco->brakePipe.Pressure() < 3.6);
			REQUIRE(run.loco->brakePipe.Pressure() > 3.0);
			INFO("the cylinders at ", run.loco->brakes.cylinderPressure, " bar");
			if (speed < 3.0) {
				// the whole tractive force against the whole friction brake, which the motors leave alone
				CHECK(run.force() == doctest::Approx(300.09 - 1.0534 * speed).epsilon(0.01));
				CHECK(run.circuit().BlendedBrakeForce() < 0.0);
				// the friction brake still applied, by the pipe held where the full service application left it
				CHECK(run.loco->brakes.cylinderPressure > 2.3);
			}
			else {
				CHECK(run.circuit().Controller().IsTractionLocked());
				CHECK(run.greatest_force(speed, 5.0) <= 0.0);
			}
		}
	}
	SUBCASE("the spring brake applied") {
		rolling run;
		full_effort(run.driven);
		test::HoldSpeed(run.driven, 0.0, 10.0);
		REQUIRE(run.force() > 280.0);
		run.loco->SpringBrakeActivate(true);
		// the springs apply as their cylinders let the air go
		test::HoldSpeed(run.driven, 0.0, 10.0);
		REQUIRE(run.loco->brakes.spring.isActive);
		CHECK(run.greatest_force(0.0, 10.0) <= 0.0);
		// released, the force back once the springs are (S1 4-2: up to about 30 s)
		run.loco->SpringBrakeActivate(false);
		test::HoldSpeed(run.driven, 0.0, 35.0);
		CHECK(run.force() == doctest::Approx(300.09).epsilon(0.01));
	}
	SUBCASE("the spring brake applied over 5 km/h brakes by itself") {
		// A (S1 9-4, 9-6): driven with the spring brake applied over 5 km/h the locomotive brakes by itself
		rolling run;
		run.loco->SpringBrakeActivate(true);
		test::HoldSpeed(run.driven, 0.0, 10.0);
		REQUIRE(run.loco->brakes.spring.isActive);
		CHECK(run.loco->brakes.emergencyValve.flow == 0.0);
		test::HoldSpeed(run.driven, 4.5, 2.0);
		CHECK(run.loco->brakes.emergencyValve.flow == 0.0);
		CHECK(run.loco->brakePipe.Pressure() > 4.95);
		test::HoldSpeed(run.driven, 5.5, 0.5);
		CHECK(run.loco->brakes.emergencyValve.flow > 0.0);
		test::HoldSpeed(run.driven, 5.5, 5.0);
		MESSAGE(std::format("spring brake at 5.5 km/h: the pipe at {:.2f} bar after 5 s", run.loco->brakePipe.Pressure()));
		CHECK(run.loco->brakePipe.Pressure() < 2.5);
		// with the springs let go it brakes no more by itself
		run.loco->SpringBrakeActivate(false);
		test::HoldSpeed(run.driven, 5.5, 35.0);
		CHECK_FALSE(run.loco->brakes.spring.isActive);
		CHECK(run.loco->brakes.emergencyValve.flow == 0.0);
	}
	SUBCASE("the spring brake applied over 5 km/h: a file without the key doesn't brake by itself") {
		test::scratch_folder const folder{"br285_spring_emergency"};
		auto const file{br285_changed(folder, {{" SpringBrakeDriveEmergencyVel=5", ""}})};
		rolling run{file};
		run.loco->SpringBrakeActivate(true);
		test::HoldSpeed(run.driven, 0.0, 10.0);
		REQUIRE(run.loco->brakes.spring.isActive);
		test::HoldSpeed(run.driven, 10.0, 2.0);
		CHECK(run.loco->brakes.emergencyValve.flow == 0.0);
		CHECK(run.loco->brakePipe.Pressure() > 4.95);
	}
	SUBCASE("without the keys of the interlocks only the vehicle's own ones hold") {
		test::scratch_folder const folder{"br285_interlocks"};
		auto const file{br285_changed(folder, {{" MainReservoirOff=6.0 MainReservoirOn=7.5 BrakedTractionSpeed=3", ""}})};
		rolling run{file};
		full_effort(run.driven);
		run.loco.hold_main_reservoir(5.9);
		run.loco->BrakeLevelSet(run.position(bh_FB));
		test::HoldSpeed(run.driven, 0.0, 10.0);
		CHECK_FALSE(run.circuit().Controller().IsTractionLocked());
		// near the whole: the compressor, running for the main reservoir, takes its part of the engine idling
		CHECK(run.force() > 280.0);
		// the pressure switch of the vehicle does hold it
		run.loco.hold_brake_pipe(2.9);
		test::HoldSpeed(run.driven, 0.0, 3.0);
		CHECK(run.greatest_force(0.0, 5.0) <= 0.0);
	}
}

TEST_CASE("br285: the interlocks of the traction by themselves") {
	SUBCASE("the main reservoir sets the interlock under 6.0 bar and lets it go at 7.5 bar") {
		auto control{controller(false)};
		settle(control, {});
		CHECK(control.Force() > 280.0e3);
		settle(control, {.mainAir = 6.0}, 1);
		CHECK_FALSE(control.IsMainAirLocked());
		settle(control, {.mainAir = 5.99}, 1);
		CHECK(control.IsMainAirLocked());
		CHECK(control.IsTractionLocked());
		CHECK(control.Demand() == 0.0);
		settle(control, {.mainAir = 7.49});
		CHECK(control.IsMainAirLocked());
		CHECK(control.Force() == 0.0);
		settle(control, {.mainAir = 7.5}, 1);
		CHECK_FALSE(control.IsMainAirLocked());
		CHECK_FALSE(control.IsTractionLocked());
		settle(control, {.mainAir = 6.5}, 1);
		CHECK_FALSE(control.IsMainAirLocked());
		// it goes through the state the control saves
		settle(control, {.mainAir = 5.0}, 1);
		auto const saved{control.Save()};
		CHECK(saved.mainAirLocked);
		auto other{controller(false)};
		other.Restore(saved);
		settle(other, {.mainAir = 7.0}, 1);
		CHECK(other.IsMainAirLocked());
	}
	SUBCASE("the protections of the vehicle hold the tractive force off, not the brake") {
		auto control{controller(false)};
		settle(control, {.held = true});
		CHECK(control.IsTractionLocked());
		CHECK(control.Force() == 0.0);
		settle(control, {.effort = -1.0, .speed = 60.0, .held = true});
		CHECK(control.Force() == doctest::Approx(-96.0e3).epsilon(0.001));
	}
	SUBCASE("the handle off running, at any speed, until it is back with the controller at 0") {
		for (auto const speed : {0.0, 2.0, 10.0}) {
			CAPTURE(speed);
			auto control{controller(false)};
			settle(control, {.speed = speed, .running = false}, 1);
			CHECK(control.IsTractionLocked());
			CHECK(control.IsHandleLocked());
			CHECK(control.Demand() == 0.0);
			// back at running with effort asked for it holds
			settle(control, {.speed = speed}, 10);
			CHECK(control.IsTractionLocked());
			CHECK(control.Demand() == 0.0);
			// it goes through the state the control saves
			auto other{controller(false)};
			other.Restore(control.Save());
			CHECK(other.IsHandleLocked());
			// the controller at 0, or on the side of the dynamic brake, lets it go
			settle(control, {.effort = speed == 0.0 ? 0.0 : -0.5, .speed = speed}, 1);
			CHECK_FALSE(control.IsHandleLocked());
			settle(control, {.speed = speed}, 1);
			CHECK_FALSE(control.IsTractionLocked());
			CHECK(control.Demand() > 0.0);
		}
	}
	SUBCASE("the train brake applied, over 3 km/h") {
		auto control{controller(false)};
		// the least drop of the pipe applies nothing
		settle(control, {.speed = 10.0, .pipe = 4.86}, 1);
		CHECK_FALSE(control.IsTractionLocked());
		settle(control, {.speed = 2.99, .pipe = 4.8}, 1);
		CHECK_FALSE(control.IsTractionLocked());
		settle(control, {.speed = 3.01, .pipe = 4.8}, 1);
		CHECK(control.IsTractionLocked());
		settle(control, {.speed = -3.01, .pipe = 4.8}, 1);
		CHECK(control.IsTractionLocked());
	}
	SUBCASE("up to 3 km/h the locomotive pulls against the train brake, which the motors leave to the friction brake") {
		auto control{controller(true)};
		settle(control, {.speed = 2.5, .pipe = 3.4});
		CHECK(control.Force() == doctest::Approx(300.09e3 - 1.0534e3 * 2.5).epsilon(0.001));
		CHECK(control.BlendedBrakeForce() < 0.0);
		// with no effort the motors brake by it as before
		settle(control, {.effort = 0.0, .speed = 2.5, .pipe = 3.4});
		CHECK(control.Force() == doctest::Approx(-37.5e3).epsilon(0.001));
		CHECK(control.BlendedBrakeForce() == doctest::Approx(62.5e3).epsilon(0.001));
		// over it the motors brake, whatever the effort
		settle(control, {.speed = 3.5, .pipe = 3.4});
		CHECK(control.Force() == doctest::Approx(-52.5e3).epsilon(0.001));
	}
	SUBCASE("without the keys none of them") {
		physics::br285::TractionController control{controller(false)};
		control.config.mainAirOff = 0.0;
		control.config.mainAirOn = 0.0;
		control.config.brakedTractionSpeed = -1.0;
		settle(control, {.speed = 10.0, .pipe = 3.4, .mainAir = 0.0, .running = false});
		CHECK_FALSE(control.IsTractionLocked());
		CHECK(control.Force() > 280.0e3);
	}
	SUBCASE("the engine cold, its water under 40 deg C, is held to 800 rpm") {
		auto control{controller(false)};
		settle(control, {.speed = 60.0, .water = 39.9});
		CHECK(control.IsEngineCold());
		CHECK(control.TargetRevolutions() == 800.0);
		settle(control, {.speed = 60.0, .water = 40.0});
		CHECK_FALSE(control.IsEngineCold());
		auto const warm{control.TargetRevolutions()};
		CHECK(warm > 1700.0);
		// idling it is neither raised to them nor held under its own
		settle(control, {.effort = 0.0, .speed = 60.0, .water = 40.0});
		auto const idling{control.TargetRevolutions()};
		CHECK(idling < 800.0);
		settle(control, {.effort = 0.0, .speed = 60.0, .water = 20.0});
		CHECK(control.TargetRevolutions() == idling);
		// without the key no limit
		control.config.coldRevolutions = 0.0;
		settle(control, {.speed = 60.0, .water = 20.0});
		CHECK(control.TargetRevolutions() == warm);
	}
}

TEST_CASE("br285: cold engine is held to 800 rpm") {
	// A (S1 9-37): started with the water of its engine between 25 and 40 deg C the engine is held to 800 rpm; Z: for
	// as long as the water is under 40 deg C. at 60 km/h with full effort, the water held at 30 deg C
	air_temperature const air{20.f};
	rolling run;
	auto &loco{run.loco};
	auto const cold{[&loco](double) { test::br285::set_cooling(loco, 30.0, test::br285::cooling_of(loco).Oil(), test::br285::cooling_of(loco).OilWater()); }};
	test::br285::set_cooling(loco, 30.0, 30.0, 30.0);
	full_effort(run.driven);
	auto greatest{0.0};
	test::HoldSpeed(run.driven, 60.0, 60.0, [&loco, &greatest, &cold](double const time) {
		cold(time);
		greatest = std::max(greatest, 60.0 * loco->enrot);
	});
	auto const &circuit{run.circuit()};
	auto const force{run.force()};
	MESSAGE(std::format("cold: the engine at most {:.2f} rpm, {:.2f} rpm at the end, {:.2f} kN at 60 km/h", greatest, 60.0 * loco->enrot, force));
	CHECK(circuit.Controller().IsEngineCold());
	// the control sets no more than 800 rpm, and the engine settles at them. on its way there from idling the
	// governor overshoots them for a moment (measured: 818.4 rpm, 2.3 % over; T26 asks for 800 exactly, which the
	// governor of the game doesn't give on a step of its set revolutions). the bound is the measured overshoot, so
	// that a greater one shows
	CHECK(circuit.TargetRevolutions() == 800.0);
	CHECK(greatest <= 820.0);
	CHECK(60.0 * loco->enrot == doctest::Approx(800.0).epsilon(0.005));
	// the power of the load line at 800 rpm with its margin of 15 kW, at the rims: the oracle gives 18.773 kN at 40 km/h
	// (255 kW at the shaft), the same power at 60 km/h
	CHECK(force * 60.0 / 3.6 == doctest::Approx(18.773 * 40.0 / 3.6).epsilon(0.02));
	// warm, the whole power
	test::br285::set_cooling(loco, 40.0, 40.0, 40.0);
	test::HoldSpeed(run.driven, 60.0, 40.0);
	CHECK_FALSE(circuit.Controller().IsEngineCold());
	CHECK(run.force() == doctest::Approx(2042.8 * 3.6 / 60.0).epsilon(0.01));
	CHECK(60.0 * loco->enrot > 1700.0);
}

TEST_CASE("br285: the train protection brakes at 145 km/h") {
	// A (S1 9-6): at 145 km/h the train protection (PZB) brakes by itself, and stops again under 145 km/h
	air_temperature const air{20.f};
	rolling run;
	auto &loco{run.loco};
	loco->BrakeDelaySwitch(bdelay_P);
	test::HoldSpeed(run.driven, 144.0, 10.0);
	CHECK_FALSE(loco->DieselCircuit()->BrakesForOverspeed());
	CHECK(loco->brakes.emergencyValve.flow == 0.0);
	CHECK(loco->brakePipe.Pressure() > 4.95);
	test::HoldSpeed(run.driven, 145.5, 0.5);
	CHECK(loco->DieselCircuit()->BrakesForOverspeed());
	CHECK(loco->brakes.emergencyValve.flow > 0.0);
	test::HoldSpeed(run.driven, 145.5, 5.0);
	// an emergency application: the pipe under the pressure the control takes it for, the motors give their 30 kN
	// beside the whole friction brake (2.55 bar in P)
	MESSAGE(std::format("over 145 km/h for 5 s: the brake pipe at {:.2f} bar, the cylinders at {:.3f} bar", loco->brakePipe.Pressure(), loco->brakes.cylinderPressure));
	CHECK(loco->brakePipe.Pressure() < 2.5);
	CHECK(-run.force() == doctest::Approx(30.0).epsilon(0.02));
	CHECK(loco->brakes.cylinderPressure == doctest::Approx(2.55).epsilon(0.02));
	// under it the pipe is the handle's again
	test::HoldSpeed(run.driven, 144.0, 0.5);
	CHECK_FALSE(loco->DieselCircuit()->BrakesForOverspeed());
	CHECK(loco->brakes.emergencyValve.flow == 0.0);
	test::HoldSpeed(run.driven, 144.0, 60.0);
	CHECK(loco->brakePipe.Pressure() > 4.9);
	SUBCASE("without its key it never brakes") {
		test::scratch_folder const folder{"br285_overspeed"};
		rolling other{br285_changed(folder, {{" OverspeedBrakeSpeed=145", ""}})};
		test::HoldSpeed(other.driven, 160.0, 5.0);
		CHECK_FALSE(other.loco->DieselCircuit()->BrakesForOverspeed());
		CHECK(other.loco->brakes.emergencyValve.flow == 0.0);
		CHECK(other.loco->brakePipe.Pressure() > 4.95);
	}
}

TEST_CASE("br285: the independent brake is the air brake alone") {
	// S1: the independent brake of the TRAXX is a timed air brake; its handle gives the motors nothing to brake with
	air_temperature const air{20.f};
	SUBCASE("the file: the cylinders, and no force of the motors") {
		rolling run;
		test::HoldSpeed(run.driven, 40.0, 5.0);
		run.loco->IncLocalBrakeLevel(LocalBrakePosNo);
		test::HoldSpeed(run.driven, 40.0, 20.0);
		CHECK(run.loco->brakes.cylinderPressure == doctest::Approx(3.6).epsilon(0.02));
		CHECK(run.loco->EimicReal() == 0.0);
		CHECK(run.force() == 0.0);
		CHECK_FALSE(run.loco->brakes.electrodynamic.on);
		// the controller's own dynamic brake still brakes beside it
		full_brake(run.driven);
		test::HoldSpeed(run.driven, 40.0, 10.0);
		CHECK(-run.force() == doctest::Approx(1600.0 * 3.6 / 40.0).epsilon(0.02));
	}
	SUBCASE("without LocalBrakeED=No the universal controller takes the handle for its dynamic brake too, as before") {
		test::scratch_folder const folder{"br285_localbrake"};
		rolling run{br285_changed(folder, {{" LocalBrakeED=No", ""}})};
		test::HoldSpeed(run.driven, 40.0, 5.0);
		run.loco->IncLocalBrakeLevel(LocalBrakePosNo);
		test::HoldSpeed(run.driven, 40.0, 20.0);
		CHECK(run.loco->EimicReal() == -1.0);
		CHECK(-run.force() == doctest::Approx(1600.0 * 3.6 / 40.0).epsilon(0.02));
	}
}

TEST_CASE("br285: the interlock of the main reservoir goes through the numbers of a snapshot") {
	air_temperature const air{20.f};
	rolling run;
	run.loco.hold_main_reservoir(5.9);
	test::HoldSpeed(run.driven, 0.0, 1.0);
	REQUIRE(run.circuit().Controller().IsMainAirLocked());
	auto const numbers{run.circuit().SaveNumbers()};
	REQUIRE(numbers.size() == physics::br285::MainCircuit::snapshotNumbers);
	CHECK(numbers[11] == 1.0);
	vehicle other{definition::source(br285_fiz), 0.0, "br285", 1};
	auto *restored{dynamic_cast<physics::br285::MainCircuit *>(other->DieselCircuitForTest())};
	REQUIRE(restored != nullptr);
	REQUIRE(restored->NumbersOf(numbers).whole);
	restored->RestoreNumbers(numbers);
	CHECK(restored->Controller().IsMainAirLocked());
	CHECK(restored->SaveNumbers() == numbers);
	auto wrong{numbers};
	wrong[11] = 0.5;
	CHECK(restored->NumbersOf(wrong).count == 0);
}

TEST_CASE("br285: the first stage of the train brake") {
	// A (the operating manual of the E186 D-A-PL, 4.1.2): set to B+ the brake pipe falls at once by 0.4 bar under the
	// working pressure, then further while held (BrakeHandleFirstStage)
	SUBCASE("the valve by itself") {
		TMHZ_6P with;
		with.Init(5.0);
		with.SetFirstStage(0.4);
		static_cast<void>(with.GetPF(3.0, 5.0, 10.0, 0.01, 0.0));
		CHECK(with.GetCP() == doctest::Approx(4.6).epsilon(0.002));
		TMHZ_6P without;
		without.Init(5.0);
		static_cast<void>(without.GetPF(3.0, 5.0, 10.0, 0.01, 0.0));
		CHECK(without.GetCP() > 4.99);
	}
	SUBCASE("the locomotive: B+ touched, then const") {
		air_temperature const air{20.f};
		rolling run;
		test::HoldSpeed(run.driven, 0.0, 5.0);
		REQUIRE(run.loco->brakePipe.Pressure() > 4.9);
		run.loco->BrakeLevelSet(run.position(bh_FB));
		test::HoldSpeed(run.driven, 0.0, 0.1);
		run.loco->BrakeLevelSet(run.position(bh_MB));
		test::HoldSpeed(run.driven, 0.0, 15.0);
		MESSAGE(std::format("the brake pipe at {:.3f} bar after B+ touched", run.loco->brakePipe.Pressure()));
		CHECK(run.loco->brakePipe.Pressure() < 4.65);
		CHECK(run.loco->brakePipe.Pressure() > 4.45);
	}
}

TEST_CASE("independent brake watch: the brake computer of the TRAXX over its independent brake") {
	// A (the operating manual of the E186 D-A-PL, 4.1.1, 9.2.6): applied, it brakes by itself after 4 s over 60 km/h
	// and after 700 m under it, warning after 500 m; until the vehicle stands
	physics::IndependentBrakeWatch watch;
	watch.config = {.speed = 60.0, .time = 4.0, .distance = 700.0, .warning = 500.0};
	SUBCASE("over 60 km/h after 4 s") {
		for (int i = 0; i < 39; ++i) {
			watch.Update(true, 70.0 / 3.6, 0.1);
		}
		CHECK_FALSE(watch.IsBraking());
		watch.Update(true, 70.0 / 3.6, 0.1);
		watch.Update(true, 70.0 / 3.6, 0.1);
		CHECK(watch.IsBraking());
		// held while running, released or not
		watch.Update(false, 30.0 / 3.6, 1.0);
		CHECK(watch.IsBraking());
		// ends when the vehicle stands, and starts again
		watch.Update(false, 0.0, 0.1);
		CHECK_FALSE(watch.IsBraking());
		CHECK(watch.Save().distance == 0.0);
	}
	SUBCASE("under 60 km/h after 700 m, the warning after 500 m") {
		auto const metres{[&watch](double const Distance) {
			for (int step = 0; step < static_cast<int>(std::lround(Distance / 10.0)); ++step) {
				watch.Update(true, 10.0, 1.0);
			}
		}};
		metres(490.0);
		CHECK_FALSE(watch.IsWarning());
		metres(10.0);
		CHECK(watch.IsWarning());
		CHECK_FALSE(watch.IsBraking());
		metres(190.0);
		CHECK_FALSE(watch.IsBraking());
		metres(10.0);
		CHECK(watch.IsBraking());
		CHECK_FALSE(watch.IsWarning());
	}
	SUBCASE("released, it counts again") {
		for (int i = 0; i < 30; ++i) {
			watch.Update(true, 70.0 / 3.6, 0.1);
		}
		watch.Update(false, 70.0 / 3.6, 0.1);
		for (int i = 0; i < 30; ++i) {
			watch.Update(true, 70.0 / 3.6, 0.1);
		}
		CHECK_FALSE(watch.IsBraking());
	}
	SUBCASE("without the keys, none") {
		physics::IndependentBrakeWatch none;
		none.Update(true, 70.0 / 3.6, 100.0);
		CHECK_FALSE(none.IsBraking());
	}
}

TEST_CASE("br285: the independent brake applied while running") {
	air_temperature const air{20.f};
	rolling run;
	auto &loco{run.loco.physics()};
	SUBCASE("at 80 km/h it brakes by itself after 4 s") {
		test::HoldSpeed(run.driven, 80.0, 1.0);
		loco.brakes.SetIndependentPosition(1.0);
		test::HoldSpeed(run.driven, 80.0, 3.5);
		CHECK_FALSE(loco.brakes.independentWatch.IsBraking());
		test::HoldSpeed(run.driven, 80.0, 1.5);
		CHECK(loco.brakes.independentWatch.IsBraking());
		test::HoldSpeed(run.driven, 80.0, 10.0);
		// vented under the full service brake, against the driver's valve at running which still feeds it
		CHECK(loco.brakePipe.Pressure() < 2.5);
		CHECK(loco.brakes.cylinderPressure > 2.4);
	}
	SUBCASE("braked from 100 km/h to a stand with the train brake, it doesn't brake by itself") {
		// how the AI brakes a light engine whose independent brake is watched (TController::brakesAsLightEngine())
		test::HoldSpeed(run.driven, 100.0, 1.0);
		run.loco->BrakeLevelSet(run.position(bh_FB));
		auto lowest{loco.brakePipe.Pressure()};
		auto seconds{0.0};
		auto watched{false};
		while (loco.Vel > 0.5 && seconds < 300.0) {
			run.driven.run(test::heldStep, test::heldTrack);
			seconds += test::heldStep;
			lowest = std::min(lowest, loco.brakePipe.Pressure());
			watched = watched || loco.brakes.independentWatch.IsBraking();
		}
		CHECK(loco.Vel <= 0.5);
		CHECK_FALSE(watched);
		// the full service application, not the emergency one
		CHECK(lowest > 3.0);
		MESSAGE(std::format("from 100 km/h to a stand in {:.1f} s, the brake pipe at least {:.2f} bar", seconds, lowest));
	}
	SUBCASE("the traction held, the controller from 0 lets it have it for 2 min") {
		test::HoldSpeed(run.driven, 5.0, 1.0);
		loco.brakes.SetIndependentPosition(1.0);
		test::HoldSpeed(run.driven, 5.0, 3.0);
		// moved from 0 into traction: acknowledged
		to_position(loco, 7);
		test::HoldSpeed(run.driven, 5.0, 5.0);
		CHECK(run.force() > 20.0);
		// after 2 min held again
		test::HoldSpeed(run.driven, 5.0, 120.0);
		CHECK(run.force() < 1.0);
		// to 0 and into traction again
		to_position(loco, 3);
		test::HoldSpeed(run.driven, 5.0, 1.0);
		to_position(loco, 7);
		test::HoldSpeed(run.driven, 5.0, 5.0);
		CHECK(run.force() > 20.0);
	}
}

TEST_CASE("br285: the sand") {
	// A (S2 5.7, S5): four sanders, whatever the direction of travel, the sand only before the outer wheelsets, so the
	// leading wheelset of the locomotive takes it and the others what it leaves
	SUBCASE("before the leading wheelset of the locomotive in the direction of travel") {
		CHECK(physics::WheelsetAdhesion::LeadingWheelset(4, true) == 0b0001u);
		CHECK(physics::WheelsetAdhesion::LeadingWheelset(4, false) == 0b1000u);
		CHECK(physics::WheelsetAdhesion::LeadingWheelset(6, false) == 0b100000u);
		physics::WheelsetAdhesion adhesion;
		adhesion.config.sandMu0Add = 0.0;
		auto const without{adhesion.Rail(0.1, false).mu0};
		CHECK(adhesion.Rail(0.1, true, 1.25).mu0 == doctest::Approx(1.25 * without));
		CHECK(adhesion.Rail(0.1, true, 1.12).mu0 == doctest::Approx(1.12 * without));
	}
	SUBCASE("at the emergency braking, whatever the speed") {
		physics::br285::SlipController control;
		control.config.enabled = true;
		control.config.optimum = {{0.0, 0.2}};
		control.config.sandPipe = 2.5;
		std::vector<double> const slips(4, 0.0);
		control.Update({.slip = slips, .speed = 40.0, .brakePipePressure = 5.0, .dt = 0.01});
		CHECK_FALSE(control.IsSanding());
		control.Update({.slip = slips, .speed = 40.0, .brakePipePressure = 2.0, .dt = 0.01});
		CHECK(control.IsSanding());
		physics::br285::SlipController none;
		none.config.enabled = true;
		none.config.optimum = {{0.0, 0.2}};
		none.Update({.slip = slips, .speed = 40.0, .brakePipePressure = 0.0, .dt = 0.01});
		CHECK_FALSE(none.IsSanding());
	}
	SUBCASE("the locomotive at the emergency brake") {
		air_temperature const air{20.f};
		rolling run;
		test::HoldSpeed(run.driven, 100.0, 1.0);
		REQUIRE_FALSE(run.loco->SandDose());
		run.loco->BrakeLevelSet(run.position(bh_EB));
		test::HoldSpeed(run.driven, 100.0, 3.0);
		CHECK(run.loco->SandDose());
		// not with the switch of the automatic sanding off
		rolling off;
		off.loco->SandboxAutoAllow(false);
		test::HoldSpeed(off.driven, 100.0, 1.0);
		off.loco->BrakeLevelSet(off.position(bh_EB));
		test::HoldSpeed(off.driven, 100.0, 3.0);
		CHECK_FALSE(off.loco->SandDose());
	}
}

// two BR 285 coupled for control (S2 1-64: up to four), driven from the first: the second takes the effort set from it,
// as TDynamicObject::updateDriver() sends it, and its own brake handle stays at the lap with no driver
TEST_CASE("br285: the second unit in multiple traction goes by the brake handle of the driven one") {
	air_temperature const air{20.f};
	test::consist train;
	train.add(definition::source(br285_fiz), 1);
	train.add(definition::source(br285_fiz), 0, Coupling::coupler | Coupling::brakeHose | Coupling::mainHose | Coupling::control);
	auto const driven{test::driving(train)};
	train[0].hold_main_reservoir(10.05);
	train[1].hold_main_reservoir(10.05);
	test::MakeReady(driven);
	no_effort(driven.controlling);
	auto const run{[&](double const Speed, double const Seconds) {
		for (int i = 0; i < static_cast<int>(std::lround(Seconds / test::heldStep)); ++i) {
			if (i % 100 == 0 && driven.cab.SecuritySystem.is_blinking()) {
				driven.cab.SecuritySystemReset();
			}
			if (Speed >= 0.0) {
				train[0]->SetSpeedForTest(Speed);
				train[1]->SetSpeedForTest(Speed);
			}
			driven.run(test::heldStep, test::heldTrack);
			driven.cab.SendCtrlToNext(VehicleCommand::integratedController, driven.cab.EimicReal(), driven.cab.CabActive);
		}
	}};
	run(-1.0, 60.0);
	REQUIRE(train[1]->brakes.HandlePosition() > train[1]->brakes.driverValve->GetPos(bh_RP) + 0.5);
	CHECK_FALSE(train[0]->TractionHeldByBrakeHandle());
	CHECK_FALSE(train[1]->TractionHeldByBrakeHandle());
	SUBCASE("the handle set off running holds both, until it is back and the controller at 0") {
		full_effort(driven);
		run(20.0, 10.0);
		CHECK(train[0]->Ft() > 100000.0);
		CHECK(train[1]->Ft() == doctest::Approx(train[0]->Ft()).epsilon(0.01));
		driven.cab.BrakeLevelSet(driven.cab.brakes.driverValve->GetPos(bh_NP));
		run(20.0, 1.0);
		CHECK(train[0]->TractionHeldByBrakeHandle());
		CHECK(train[1]->TractionHeldByBrakeHandle());
		driven.cab.BrakeLevelSet(driven.cab.brakes.driverValve->GetPos(bh_RP));
		run(20.0, 1.0);
		CHECK(train[0]->TractionHeldByBrakeHandle());
		CHECK(train[1]->TractionHeldByBrakeHandle());
		no_effort(driven.controlling);
		run(20.0, 2.0);
		CHECK_FALSE(train[0]->TractionHeldByBrakeHandle());
		CHECK_FALSE(train[1]->TractionHeldByBrakeHandle());
	}
	SUBCASE("the button on the head of that handle turns the precedence of the dynamic brake off in both, and on again") {
		REQUIRE(driven.cab.brakes.config.universalButtonActions[0] == TUniversalBrake::ub_EDPriority);
		auto const press{[&driven, &run] {
			driven.cab.UniversalBrakeButton(0, 1);
			run(60.0, test::heldStep);
			driven.cab.UniversalBrakeButton(0, 0);
			run(60.0, test::heldStep);
		}};
		run(60.0, 1.0);
		press();
		CHECK(circuit_of(train[0]).Controller().IsEDPriorityOff());
		CHECK(circuit_of(train[1]).Controller().IsEDPriorityOff());
		// the train brake then is the friction brake's in both: no force of the motors, the cylinders filled
		driven.cab.BrakeLevelSet(driven.cab.brakes.driverValve->GetPos(bh_FB));
		run(60.0, 15.0);
		for (std::size_t unit = 0; unit < 2; ++unit) {
			CAPTURE(unit);
			CHECK(std::abs(train[unit]->Ft()) < 500.0);
			CHECK(train[unit]->brakes.cylinderPressure > 2.0);
		}
		press();
		CHECK_FALSE(circuit_of(train[0]).Controller().IsEDPriorityOff());
		CHECK_FALSE(circuit_of(train[1]).Controller().IsEDPriorityOff());
	}
	SUBCASE("the second unit has the precedence the driven one has set, whatever its own drive does") {
		auto const press{[&driven, &run] {
			driven.cab.UniversalBrakeButton(0, 1);
			run(20.0, test::heldStep);
			driven.cab.UniversalBrakeButton(0, 0);
			run(20.0, test::heldStep);
		}};
		// the second unit's line breaker open: no effort reaches its control, which by the button itself would turn the
		// precedence off while the driven unit, under power, keeps it
		full_effort(driven);
		run(20.0, 5.0);
		train[1]->MainSwitch(false);
		run(20.0, 1.0);
		REQUIRE_FALSE(train[1]->lineBreaker.IsClosed());
		press();
		CHECK_FALSE(circuit_of(train[0]).Controller().IsEDPriorityOff());
		CHECK_FALSE(circuit_of(train[1]).Controller().IsEDPriorityOff());
		// the controller at 0: off in both, and on again in both
		no_effort(driven.controlling);
		run(20.0, 2.0);
		press();
		CHECK(circuit_of(train[0]).Controller().IsEDPriorityOff());
		CHECK(circuit_of(train[1]).Controller().IsEDPriorityOff());
		press();
		CHECK_FALSE(circuit_of(train[0]).Controller().IsEDPriorityOff());
		CHECK_FALSE(circuit_of(train[1]).Controller().IsEDPriorityOff());
	}
}
