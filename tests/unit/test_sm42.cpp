#include "stdafx.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <functional>
#include <string>

#include "dieselelectric.h"
#include "doctest.h"
#include "drive.h"
#include "logcapture.h"
#include "scratch.h"

#include "physics/components/dieselgenerator.h"
#include "physics/components/fieldshuntbutton.h"
#include "simulation/simulationsnapshot.h"
#include "simulation/simulationsnapshotmover.h"
#include "vehicle/handover.h"

// the SM42 (Fablok 6D) of dynamic/pkp/sm42_v1 as this branch proposes it for the SVN: docs/sm42_v1/sm42.fiz itself, read
// by the parser of the game, against its physics model (S. Bolewski, E. Kowalczyk, "Lokomotywy spalinowe serii SM42", the
// schematics of the SM/SP42 and the maintenance documentation; docs/sm42-physics.md). the reference values are those of
// the model, the steady state of each position with all the auxiliaries of the engine driven (the book's test, p. 321)

using test::definition;
using test::vehicle;

namespace {

constexpr char const *sm42_fiz{"docs/sm42_v1/sm42.fiz"};

// started, the brakes released, forward, with the passive vigilance device held pressed all along, as the driver holds it
// before the reverser leaves neutral (start_up() takes the reverser forward)
void make_ready(test::driven const &Driven) {
	Driven.cab.SecuritySystem.acknowledge_press();
	test::MakeReady(Driven);
}

// the speed held, the passive vigilance device held pressed all along
void hold(test::driven const &Driven, double const Speed, double const Seconds, std::function<void(double)> const &Each = {}) {
	test::HoldSpeed(Driven, Speed, Seconds, Each);
}

// standing on a rig: the wheels kept from slipping, as the book measures the current of the short circuit with the
// locomotive braked
test::track const rig{0.6, 0.0};
void hold_on_rig(test::driven const &Driven, double const Speed, double const Seconds) {
	for (int i = 0; i < static_cast<int>(std::lround(Seconds / test::heldStep)); ++i) {
		Driven.controlling.SetSpeedForTest(Speed);
		Driven.run(test::heldStep, rig);
	}
}

// a point of the tractive effort on the last position: the speed [km/h] and what the model gives [kN]
struct effort {
	double speed;
	double model;
	double current; // of the generator [A]
};

} // namespace

TEST_CASE("sm42_v1: the file reads, with every part of the new physics") {
	test::log_capture log;
	vehicle loco{definition::source(sm42_fiz), 0.0, "sm42", 1};
	CHECK(loco->EngineType == TEngineType::DieselElectric);
	CHECK(loco->MainCtrlPosNo == 11);
	CHECK(loco->ScndCtrlPosNo() == 1);
	CHECK(loco->NPoweredAxles() == 4);
	CHECK(loco->DElist[0].RPM == doctest::Approx(496.0));
	CHECK(loco->DElist[11].RPM == doctest::Approx(1000.0));
	CHECK(loco->Generator().HasTables());
	CHECK(loco->Generator().HasShuntTables());
	CHECK(loco->Generator().HasEmergencyTables());
	REQUIRE(loco->Generator().HasMotor());
	CHECK(loco->Generator().FieldShare(0) == doctest::Approx(1.0));
	CHECK(loco->Generator().FieldShare(1) == doctest::Approx(0.285));
	CHECK(loco->ShuntButton().Enabled());
	CHECK(loco->ShuntButton().config.firstPosition == 6);
	CHECK(loco->ShuntButton().config.lastPosition == 7);
	CHECK(loco->ShuntRelay().config.currentBlock == doctest::Approx(272.0));
	CHECK(loco->ShuntRelay().config.currentRelease == doctest::Approx(180.0));
	CHECK(loco->SecuritySystem.is_passive_device());
	CHECK(loco->ExcitationGuard().config.securityBraking);
	CHECK(loco->ExcitationGuard().config.securityIdle);
	CHECK(loco->HasEmergencyMotors());
	CHECK(loco->Governor().config.enabled);
	CHECK(loco->Wheelsets().config.enabled);
	CHECK_FALSE(test::Logged(log, "DEMotor:"));
	CHECK_FALSE(test::Logged(log, "ShuntButton"));
	CHECK_FALSE(test::Logged(log, "DEGenUIShunt"));
}

// the model (naped.punkt_pracy, all the auxiliaries driven): the book gives 130.4 kN at 10.2 km/h (hourly) and 112.4 kN at
// 12.5 km/h (continuous), the maintenance documentation of PKP IC 133.0 and 114.6 kN; the short circuit of the generator
// 1900 A (the book's test, p. 320)
TEST_CASE("sm42_v1: on the last position the force and the current at speed are the model's") {
	constexpr std::array efforts{effort{10.2, 132.8, 1248.0}, effort{12.5, 112.7, 1109.0}, effort{20.0, 74.5, 842.0}, effort{30.0, 50.4, 665.0}};
	for (auto const &point : efforts) {
		vehicle loco{definition::source(sm42_fiz), point.speed, "sm42", 1};
		auto const driven{test::driving(loco)};
		make_ready(driven);
		hold(driven, point.speed, 20.0);
		test::NotchUpHeld(driven, 11, point.speed);
		// the load regulator raises the excitation the slower the nearer the load is to the set one
		hold(driven, point.speed, 60.0);
		auto const force{test::MeanHeld(driven, point.speed, 10.0, [&loco] { return loco->Ft() / 1000.0; })};
		CAPTURE(point.speed);
		MESSAGE(point.speed, " km/h: ", force, " kN (model ", point.model, "), ", loco->Im, " A (model ", point.current, "), ", 60.0 * loco->enrot, " rpm, ",
		        loco->EngineVoltage * loco->Im / 1000.0, " kW");
		CHECK(force == doctest::Approx(point.model).epsilon(0.03));
		CHECK(loco->Im == doctest::Approx(point.current).epsilon(0.03));
		CHECK(60.0 * loco->enrot == doctest::Approx(1000.0).epsilon(0.02));
		CHECK_FALSE(loco->FuseFlag);
	}
}

TEST_CASE("sm42_v1: standing on the last position, the current of the book's short circuit") {
	vehicle loco{definition::source(sm42_fiz), 0.0, "sm42", 1};
	auto const driven{test::driving(loco)};
	make_ready(driven);
	// the brake cylinders let go under the 2 bar of the pressure switch
	hold_on_rig(driven, 0.5, 60.0);
	REQUIRE(loco->brakes.cylinderPressure < 0.5);
	for (int i = 0; i < 11; ++i) {
		loco->IncMainCtrl(1);
		hold_on_rig(driven, 0.5, 1.0);
	}
	hold_on_rig(driven, 0.5, 60.0);
	MESSAGE("standing: ", loco->FuseFlag, " fuse, ", loco->Im, " A, ", loco->Ft() / 1000.0, " kN");
	// the model 1878 A at 0.5 km/h, the book 1900 A; the overcurrent relays of 4 x 550 A don't trip
	CHECK(loco->Im == doctest::Approx(1878.0).epsilon(0.03));
	CHECK(loco->Ft() / 1000.0 == doctest::Approx(225.0).epsilon(0.04));
	CHECK_FALSE(loco->FuseFlag);
}

TEST_CASE("sm42_v1: the button shunts the field on positions 6 and 7 only, and the field stays shunted up to 11") {
	vehicle loco{definition::source(sm42_fiz), 40.0, "sm42", 1};
	auto const driven{test::driving(loco)};
	make_ready(driven);
	hold(driven, 40.0, 20.0);
	test::NotchUpHeld(driven, 11, 40.0);
	hold(driven, 40.0, 20.0);
	auto const full{loco->Ft() / 1000.0};
	// on 11 the button does nothing: its circuit goes through the contacts G13-G14 of positions 6 and 7
	CHECK_FALSE(loco->IncScndCtrl(1));
	CHECK(loco->ScndCtrlPos() == 0);
	CHECK(loco->FieldShuntButtonStep() == physics::FieldShuntButton::Step::notchBack);
	for (int i = 0; i < 10 && loco->MainCtrlPos() > 7; ++i) {
		loco->DecMainCtrl(1);
	}
	REQUIRE(loco->MainCtrlPos() == 7);
	hold(driven, 40.0, 1.0);
	REQUIRE(loco->IncScndCtrl(1));
	CHECK(loco->ScndCtrlPos() == 1);
	CHECK(loco->FieldShuntButtonStep() == physics::FieldShuntButton::Step::none);
	test::NotchUpHeld(driven, 11, 40.0);
	hold(driven, 40.0, 60.0);
	auto const shunted{loco->Ft() / 1000.0};
	MESSAGE("40 km/h on 11: ", full, " kN with the full field, ", shunted, " kN shunted, ", loco->Im / 4.0, " A a motor");
	CHECK(loco->ScndCtrlPos() == 1);
	// the model: 27.9 kN full, 36.0 kN shunted (the contact SB4 raising the generator's voltage), 243 A a motor. shunted the
	// generator works on the hyperbola of its power, which the load regulator holds up to its dead band (2 %) under the set
	// one, and the losses of DEMotor: are the model's to a few per cent (docs/sm42-physics.md): 4 % under the model
	CHECK(full == doctest::Approx(27.9).epsilon(0.03));
	CHECK(shunted == doctest::Approx(36.0).epsilon(0.05));
	CHECK(loco->Im / 4.0 == doctest::Approx(243.0).epsilon(0.03));
	CHECK_FALSE(loco->ShuntRelay().IsBlocked());
}

TEST_CASE("sm42_v1: the current relay PB takes the field back to full and keeps the button from shunting it again") {
	vehicle loco{definition::source(sm42_fiz), 10.0, "sm42", 1};
	auto const driven{test::driving(loco)};
	make_ready(driven);
	hold(driven, 10.0, 20.0);
	test::NotchUpHeld(driven, 7, 10.0);
	hold(driven, 10.0, 20.0);
	// the model: 208 A a motor on 7 at 10 km/h with the full field, 310 A shunted
	REQUIRE(loco->Im / 4.0 == doctest::Approx(208.0).epsilon(0.04));
	REQUIRE(loco->IncScndCtrl(1));
	auto most{0.0};
	hold(driven, 10.0, 5.0, [&loco, &most](double) { most = std::max(most, loco->Im / 4.0); });
	MESSAGE("shunted at 10 km/h: up to ", most, " A a motor, then ", loco->Im / 4.0, " A with the field ", loco->ScndCtrlPos());
	CHECK(most >= 272.0);
	CHECK(loco->ScndCtrlPos() == 0);
	CHECK(loco->ShuntRelay().IsBlocked());
	// over 180 A the relay stays picked up: the button can't shunt
	CHECK_FALSE(loco->IncScndCtrl(1));
	CHECK(loco->ScndCtrlPos() == 0);
}

// the review of #1157: from 11 at the speed of the shunting the engine still turns at 1000 rpm when the controller is back on
// 7 (712 rpm), the generator gives 40 % over the voltage of the position, and the button pressed in that very step takes
// the motors over the 272 A of PB. the steps of FieldShuntButtonStep() wait for the engine first
TEST_CASE("sm42_v1: from 11 at 33 km/h the button pressed at once trips PB, pressed by the driver's steps it doesn't") {
	using enum physics::FieldShuntButton::Step;
	for (double const step : {0.01, 0.05, 0.2}) {
		for (bool const atOnce : {true, false}) {
			CAPTURE(step);
			CAPTURE(atOnce);
			vehicle loco{definition::source(sm42_fiz), 33.0, "sm42", 1};
			auto const driven{test::driving(loco)};
			make_ready(driven);
			hold(driven, 33.0, 20.0);
			test::NotchUpHeld(driven, 11, 33.0);
			hold(driven, 33.0, 40.0);
			auto tripped{false};
			auto most{0.0};
			auto const run{[&loco, &driven, &tripped, &most, step](double const Seconds) {
				for (int i = 0; i < static_cast<int>(std::lround(Seconds / step)); ++i) {
					loco->SetSpeedForTest(33.0);
					driven.run(step, test::heldTrack); // NOSONAR(cpp:S2259) test::driving() always gives `run`, and `loco` outlives the lambda
					tripped = tripped || loco->ShuntRelay().IsBlocked();
					most = std::max(most, loco->Im / 4.0);
				}
			}};
			REQUIRE(loco->FieldShuntButtonStep() == notchBack);
			while (loco->MainCtrlPos() > 7 && loco->DecMainCtrl(1)) {
				// all work is done in the condition loop
			}
			REQUIRE(loco->MainCtrlPos() == 7);
			// the engine at 1000 rpm: not yet
			CHECK(loco->FieldShuntButtonStep() == wait);
			if (atOnce) {
				REQUIRE(loco->IncScndCtrl(1));
				run(2.0);
				// PB picked up and put the full field back; with it the current is under the 180 A it drops out at
				CHECK(loco->ScndCtrlPos() == 0);
				continue;
			}
			auto waited{0.0};
			while (loco->FieldShuntButtonStep() == wait && waited < 20.0) {
				run(step);
				waited += step;
			}
			MESSAGE("step ", step, " s: the button after ", waited, " s at ", 60.0 * loco->enrot, " rpm");
			REQUIRE(loco->FieldShuntButtonStep() == press);
			CHECK(60.0 * loco->enrot <= 712.0 + physics::DieselGenerator::raiseSpeedBand);
			REQUIRE(loco->IncScndCtrl(1));
			CHECK(loco->FieldShuntButtonStep() == none);
			run(5.0);
			// back up to 11, a position a second, and on
			for (int i = 0; i < 4; ++i) {
				loco->IncMainCtrl(1);
				run(1.0);
			}
			run(60.0);
			MESSAGE("step ", step, " s: up to ", most, " A a motor, ", loco->Im / 4.0, " A and ", loco->Ft() / 1000.0, " kN on 11 shunted");
			CHECK_FALSE(tripped);
			CHECK(most < 272.0);
			CHECK(loco->MainCtrlPos() == 11);
			CHECK(loco->ScndCtrlPos() == 1);
		}
	}
}

TEST_CASE("sm42_v1: the driver's steps of the button, by the position and the speed") {
	using enum physics::FieldShuntButton::Step;
	vehicle loco{definition::source(sm42_fiz), 40.0, "sm42", 1};
	auto const driven{test::driving(loco)};
	make_ready(driven);
	hold(driven, 40.0, 20.0);
	// notching up through 6 at the speed of the shunting: the engine under the revolutions of the position, the button at once
	test::NotchUpHeld(driven, 5, 40.0);
	CHECK(loco->FieldShuntButtonStep() == none);
	loco->IncMainCtrl(1);
	CHECK(loco->FieldShuntButtonStep() == press);
	// between the button's positions and the last one he notches on
	test::NotchUpHeld(driven, 9, 40.0);
	CHECK(loco->FieldShuntButtonStep() == none);
	test::NotchUpHeld(driven, 11, 40.0);
	CHECK(loco->FieldShuntButtonStep() == notchBack);
	// under the speed of the shunting, nothing
	hold(driven, 30.0, 5.0);
	CHECK(loco->FieldShuntButtonStep() == none);
	hold(driven, 40.0, 5.0);
	CHECK(loco->FieldShuntButtonStep() == notchBack);
	// back on 7 for the button the train slows down under the speed of the shunting while the engine runs down: having
	// begun, he goes on with the button down to 0.9 of that speed. notching up through 7, he doesn't press it under the
	// full speed, and doesn't begin from 11 under it
	while (loco->MainCtrlPos() > 7 && loco->DecMainCtrl(1)) {
		// all work is done in the condition loop
	}
	hold(driven, 32.0, 0.5);
	CHECK(loco->FieldShuntButtonStep({.begun = true}) == wait);
	CHECK(loco->FieldShuntButtonStep() == none);
	hold(driven, 30.0, 10.0);
	CHECK(loco->FieldShuntButtonStep({.begun = true}) == press);
	CHECK(loco->FieldShuntButtonStep() == none);
	hold(driven, 29.0, 1.0);
	CHECK(loco->FieldShuntButtonStep({.begun = true}) == none);
	test::NotchUpHeld(driven, 11, 32.0);
	CHECK(loco->FieldShuntButtonStep({.begun = true}) == none);
	// the relay having taken back the field he shunted, he begins again only from 1.1 of the speed, 36.3 km/h, and
	// having begun presses down to 0.9 of that, 32.7 km/h
	hold(driven, 35.0, 5.0);
	CHECK(loco->FieldShuntButtonStep() == notchBack);
	CHECK(loco->FieldShuntButtonStep({.refused = true}) == none);
	hold(driven, 37.0, 5.0);
	CHECK(loco->FieldShuntButtonStep({.refused = true}) == notchBack);
	while (loco->MainCtrlPos() > 7 && loco->DecMainCtrl(1)) {
		// all work is done in the condition loop
	}
	hold(driven, 33.0, 10.0);
	CHECK(loco->FieldShuntButtonStep({.begun = true, .refused = true}) == press);
	hold(driven, 32.0, 1.0);
	CHECK(loco->FieldShuntButtonStep({.begun = true, .refused = true}) == none);
	CHECK(loco->FieldShuntButtonStep({.begun = true}) == press);
}

// the review of #1157: up a steep gradient the train shunted on 11 slows down to where the motors take the 272 A of PB.
// the relay puts the full field back and, the current then under 180 A, drops out at once; at 33 km/h a driver who
// doesn't remember it would go back to 7 and trip it again, for the whole climb
TEST_CASE("sm42_v1: after PB has put the field back the driver begins the shunting again only from 36 km/h") {
	using enum physics::FieldShuntButton::Step;
	vehicle loco{definition::source(sm42_fiz), 33.0, "sm42", 1};
	auto const driven{test::driving(loco)};
	make_ready(driven);
	hold(driven, 33.0, 20.0);
	test::NotchUpHeld(driven, 7, 33.0);
	hold(driven, 33.0, 20.0);
	REQUIRE(loco->FieldShuntButtonStep() == press);
	REQUIRE(loco->IncScndCtrl(1));
	test::NotchUpHeld(driven, 11, 33.0);
	hold(driven, 33.0, 40.0);
	REQUIRE(loco->MainCtrlPos() == 11);
	REQUIRE(loco->ScndCtrlPos() == 1);
	physics::FieldShuntButton::Attempt attempt;
	attempt.Leave(loco->ScndCtrlPos() > 0);
	// the train slows down
	for (int i = 0; i <= 30; ++i) {
		hold(driven, 33.0 - 0.1 * i, 1.0);
	}
	MESSAGE("at 30 km/h: ", loco->Im / 4.0, " A a motor, the stage of shunting ", loco->ScndCtrlPos());
	CHECK(loco->ScndCtrlPos() == 0);
	CHECK_FALSE(loco->ShuntRelay().IsBlocked());
	CHECK(loco->lineContactors.IsClosed());
	attempt.Look(loco->ScndCtrlPos() > 0, loco->lineContactors.IsClosed());
	CHECK(attempt.refused);
	// back at the speed of the shunting: not again
	hold(driven, 34.0, 10.0);
	CHECK(loco->FieldShuntButtonStep() == notchBack);
	CHECK(loco->FieldShuntButtonStep(attempt) == none);
	hold(driven, 37.0, 10.0);
	CHECK(loco->FieldShuntButtonStep(attempt) == notchBack);
}

TEST_CASE("the button of the shunting: the driver takes the field put back by the relay for a refusal, not the one he took off himself") {
	physics::FieldShuntButton::Attempt attempt;
	// he left the field shunted and finds it full, the line contactors closed: the relay
	attempt.Leave(true);
	attempt.Look(false, true);
	CHECK(attempt.refused);
	// it stays so while he drives on with the full field
	attempt.Leave(false);
	attempt.Look(false, true);
	CHECK(attempt.refused);
	// the line contactors open: he starts anew
	attempt.Look(false, false);
	CHECK_FALSE(attempt.refused);
	// he found the field shunted and took it off himself
	attempt.Leave(true);
	attempt.Look(true, true);
	attempt.Leave(false);
	attempt.Look(false, true);
	CHECK_FALSE(attempt.refused);
	// the field he left shunted went with the line contactors
	attempt.Leave(true);
	attempt.Look(false, false);
	CHECK_FALSE(attempt.refused);
}

TEST_CASE("sm42_v1: handed over by the AI, the passive vigilance device is let go") {
	vehicle loco{definition::source(sm42_fiz), 0.0, "sm42", 1};
	auto &security{loco->SecuritySystem};
	// as TController::control_security_system() holds it
	security.acknowledge_press();
	REQUIRE(security.is_pressed());
	handover::release_ai_controls(loco.physics(), loco.physics());
	CHECK_FALSE(security.is_pressed());
	// not held by the AI, nothing to let go
	handover::release_ai_controls(loco.physics(), loco.physics());
	CHECK_FALSE(security.is_pressed());
}

TEST_CASE("sm42_v1: the passive vigilance device let go brakes after 6.5 s, the engine idling and the excitation off") {
	vehicle loco{definition::source(sm42_fiz), 20.0, "sm42", 1};
	auto const driven{test::driving(loco)};
	make_ready(driven);
	hold(driven, 20.0, 20.0);
	test::NotchUpHeld(driven, 11, 20.0);
	hold(driven, 20.0, 10.0);
	REQUIRE(loco->Ft() > 50000.0);
	auto &security{loco->SecuritySystem};
	// held, nothing happens however long
	hold(driven, 20.0, 60.0);
	CHECK_FALSE(security.is_braking());
	security.acknowledge_release();
	for (int i = 0; i < 600; ++i) {
		loco->SetSpeedForTest(20.0);
		driven.run(test::heldStep, test::heldTrack);
	}
	CHECK_FALSE(security.is_braking());
	for (int i = 0; i < 100; ++i) {
		loco->SetSpeedForTest(20.0);
		driven.run(test::heldStep, test::heldTrack);
	}
	CHECK(security.is_braking());
	for (int i = 0; i < 1500; ++i) {
		loco->SetSpeedForTest(20.0);
		driven.run(test::heldStep, test::heldTrack);
	}
	// the governor set to idling at once; the engine runs down by the moments of its own needs
	CHECK(60.0 * loco->Governor().SetRevolutions() == doctest::Approx(496.0));
	MESSAGE("let go 22 s: ", loco->Ft(), " N, ", 60.0 * loco->enrot, " rpm, brake pipe ", loco->brakePipe.Pressure(), " bar");
	CHECK(loco->Ft() == doctest::Approx(0.0));
	CHECK(60.0 * loco->enrot < 600.0);
	CHECK(loco->brakePipe.Pressure() < 2.0);
	// pressed again it lets the brake be released and the engine run up
	security.acknowledge_press();
	for (int i = 0; i < 10; ++i) {
		loco->SetSpeedForTest(20.0);
		driven.run(test::heldStep, test::heldTrack);
	}
	CHECK_FALSE(security.is_braking());
}

TEST_CASE("sm42_v1: in neutral the passive vigilance device needs no hand") {
	vehicle loco{definition::source(sm42_fiz), 0.0, "sm42", 1};
	auto const driven{test::driving(loco)};
	loco->SecuritySystem.acknowledge_press();
	REQUIRE(test::start_up(driven, test::heldTrack));
	for (int i = 0; i < 3 && loco->DirActive > 0; ++i) {
		loco->DirectionBackward();
	}
	auto &security{loco->SecuritySystem};
	REQUIRE(loco->DirActive == 0);
	security.acknowledge_release();
	REQUIRE_FALSE(security.is_pressed());
	test::drive(driven, test::heldTrack, 60.0);
	CHECK_FALSE(security.is_blinking());
	CHECK_FALSE(security.is_braking());
}

TEST_CASE("sm42_v1: on two motors, no shunting and the overcurrent relays of the two") {
	vehicle loco{definition::source(sm42_fiz), 20.0, "sm42", 1};
	auto const driven{test::driving(loco)};
	make_ready(driven);
	hold(driven, 20.0, 20.0);
	REQUIRE(loco->EmergencyMotorsSwitch(true));
	CHECK(loco->NPoweredAxles() == 2);
	test::NotchUpHeld(driven, 7, 20.0);
	CHECK_FALSE(loco->IncScndCtrl(1));
	test::NotchUpHeld(driven, 11, 20.0);
	hold(driven, 20.0, 20.0);
	MESSAGE("two motors on 11 at 20 km/h: ", loco->Im, " A, ", loco->Ft() / 1000.0, " kN");
	// the model: 410 A, 36.0 kN, the excitation with the resistor of OS 21-22 in (x 0.75, an assumption: Z-15)
	CHECK(loco->Im == doctest::Approx(410.0).epsilon(0.03));
	CHECK(loco->Ft() / 1000.0 == doctest::Approx(36.0).epsilon(0.04));
	CHECK(loco->ScndCtrlPos() == 0);
}

TEST_CASE("sm42_v1: the steps of the integration don't change the force") {
	auto const force_at{[](double const Step) {
		vehicle loco{definition::source(sm42_fiz), 30.0, "sm42", 1};
		auto const driven{test::driving(loco)};
		make_ready(driven);
		test::HoldSpeed(driven, 30.0, 20.0);
		test::NotchUpHeld(driven, 11, 30.0);
		auto const steps{static_cast<int>(std::lround(30.0 / Step))};
		for (int i = 0; i < steps; ++i) {
			loco->SetSpeedForTest(30.0);
			driven.run(Step, test::heldTrack);
		}
		return loco->Ft();
	}};
	auto const fine{force_at(0.01)};
	CHECK(force_at(0.05) == doctest::Approx(fine).epsilon(0.01));
	CHECK(force_at(0.1) == doctest::Approx(fine).epsilon(0.01));
}

TEST_CASE("sm42_v1: a snapshot keeps the generator on its shunted table, and the current relay") {
	test::reseed_random();
	vehicle first{definition::source(sm42_fiz), 40.0, "sm42", 1};
	auto const driving_first{test::driving(first)};
	make_ready(driving_first);
	test::HoldSpeed(driving_first, 40.0, 10.0);
	test::NotchUpHeld(driving_first, 7, 40.0);
	REQUIRE(first->IncScndCtrl(1));
	test::NotchUpHeld(driving_first, 11, 40.0);
	test::HoldSpeed(driving_first, 40.0, 10.0);
	REQUIRE(first->Generator().Save().shunted);
	auto const saved{test::SnapshotOf(first.physics())};
	auto const numbers{simulation::snapshot::text_numbers(saved.text("generator"))};
	CHECK(numbers.size() == 8);

	test::reseed_random();
	vehicle second{definition::source(sm42_fiz), 40.0, "sm42", 1};
	simulation::snapshot::apply_mover(second.physics(), saved);
	CHECK(second->ScndCtrlPos() == 1);
	CHECK(second->Generator().Save().shunted);
	auto const driving_second{test::driving(second)};
	for (int i = 0; i < 10; ++i) {
		test::HoldSpeed(driving_first, 40.0, test::heldStep);
		test::HoldSpeed(driving_second, 40.0, test::heldStep);
		CAPTURE(i);
		CHECK(second->Ft() == doctest::Approx(first->Ft()).epsilon(1e-6));
	}
}

TEST_CASE("sm42_v1: what the new keys need is told in the log") {
	test::scratch_folder const folder{"sm42_bad"};
	{
		// the last position of the button under the first: no button
		test::log_capture log;
		vehicle loco{definition::source(test::FizChanged(folder, sm42_fiz, "button.fiz", {{"ShuntButtonLast=7", "ShuntButtonLast=5"}})), 0.0, "sm42", 1};
		CHECK_FALSE(loco->ShuntButton().Enabled());
		CHECK(test::Logged(log, "ShuntButtonFirst=6 ShuntButtonLast=5"));
	}
	{
		// the button with the relays setting the shunting
		test::log_capture log;
		vehicle loco{definition::source(test::FizChanged(folder, sm42_fiz, "relays.fiz", {{"AutoRelay=No", "AutoRelay=Yes"}})), 0.0, "sm42", 1};
		CHECK(test::Logged(log, "with AutoRelay=No only"));
		CHECK_FALSE(loco->ShuntButton().Enabled());
	}
	{
		// the button with the master controller setting the shunting
		test::log_capture log;
		vehicle loco{definition::source(test::FizChanged(folder, sm42_fiz, "coupled.fiz", {{"CoupledCtrl=No", "CoupledCtrl=Yes"}})), 0.0, "sm42", 1};
		CHECK(test::Logged(log, "ShuntButtonFirst: with CoupledCtrl=Yes"));
		CHECK_FALSE(loco->ShuntButton().Enabled());
	}
	{
		// a share of the field which isn't one
		test::log_capture log;
		vehicle loco{definition::source(test::FizChanged(folder, sm42_fiz, "share.fiz", {{"FieldShare1=0.285", "FieldShare1=1.5"}})), 0.0, "sm42", 1};
		CHECK(test::Logged(log, "DEMotor: FieldShare1=1.5"));
		CHECK(loco->Generator().FieldShare(1) == doctest::Approx(1.0));
	}
	{
		// a motor without its resistance: the balance takes MotorParamTable
		test::log_capture log;
		vehicle loco{definition::source(test::FizChanged(folder, sm42_fiz, "motor.fiz", {{"Resistance=0.2088 ", ""}})), 0.0, "sm42", 1};
		CHECK_FALSE(loco->Generator().HasMotor());
		CHECK(test::Logged(log, "DEMotor: needs a curve"));
	}
	{
		// the shunted tables without those of the generator itself
		test::log_capture log;
		auto text{definition::source(sm42_fiz).text()};
		std::erase(text, '\r');
		auto const from{text.find("\nDEGenUI:\n") + 1};
		auto const to{text.find("END-DGU\n", from) + 8};
		REQUIRE(from != 0);
		text.erase(from, to - from);
		vehicle loco{definition::source(folder.write("no_degenui.fiz", text)), 0.0, "sm42", 1};
		CHECK_FALSE(loco->Generator().HasTables());
		CHECK(test::Logged(log, "DEGenUIShunt: without DEGenUI"));
		CHECK(test::Logged(log, "DEMotor: without DEGenUI"));
	}
}

TEST_CASE("sm42 shunt button: a vehicle without its keys shunts by the driver's second controller as before") {
	physics::FieldShuntButton button;
	CHECK_FALSE(button.Enabled());
	CHECK_FALSE(button.IsMalformed());
	button.config = {6, 7};
	CHECK(button.Enabled());
	CHECK(button.Closes(6, false));
	CHECK(button.Closes(7, false));
	CHECK_FALSE(button.Closes(5, false));
	CHECK_FALSE(button.Closes(8, false));
	CHECK_FALSE(button.Closes(6, true));
	button.config = {0, 7};
	CHECK(button.IsMalformed());
}

TEST_CASE("sm42 generator: the shunted table where the position has one, its own where not, the emergency one first") {
	physics::DieselGenerator generator;
	generator.AddPoint(3, {0.0, 200.0});
	generator.AddPoint(3, {1000.0, 100.0});
	generator.AddShuntPoint(5, {0.0, 400.0});
	generator.AddShuntPoint(5, {1000.0, 300.0});
	generator.AddPoint(5, {0.0, 350.0});
	generator.AddPoint(5, {1000.0, 250.0});
	generator.AddEmergencyPoint(5, {0.0, 150.0});
	generator.AddEmergencyPoint(5, {1000.0, 100.0});
	CHECK(generator.HasShuntTables());
	// the excitation and the field at once, no regulator: the voltage of the table at no current
	physics::DieselGenerator::Inputs in{};
	in.circuitClosed = false;
	in.engineSpeedRatio = 1.0;
	in.excited = true;
	in.dt = 0.01;
	in.position = 3;
	in.shunted = true;
	CHECK(generator.Update(in).voltage == doctest::Approx(200.0));
	in.position = 5;
	CHECK(generator.Update(in).voltage == doctest::Approx(400.0));
	CHECK(generator.Save().shunted);
	in.shunted = false;
	CHECK(generator.Update(in).voltage == doctest::Approx(350.0));
	in.emergency = true;
	in.shunted = true;
	CHECK(generator.Update(in).voltage == doctest::Approx(150.0));
}
