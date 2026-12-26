#include "stdafx.h"
#include "doctest.h"
#include "vehicle.h"

#include <numbers>

// the parts of the drive with a diesel engine and a gearbox, one at a time: the clutch by the controller's position
// (dizel_ClutchCheck()), the automatic gearbox (dizel_AutoGearCheck()), the fill with the governor (dizel_fillcheck()) and
// the retarder (dizel_MomentumRetarder()). the expected values are worked out by hand from the rules and the figures set below

using test::definition;
using test::vehicle;

namespace {

// the engine runs, the fuel pump too; the gears and the kinds of the positions are set by the tests
vehicle shunter(definition const &Definition = definition::load("diesel_shunter")) {
	vehicle result{Definition};
	REQUIRE(result->EngineType == TEngineType::DieselEngine);
	REQUIRE(result->MainCtrlPosNo == 9);
	REQUIRE(result->ScndCtrlPosNo() == 7);
	REQUIRE(result->EIMCtrlType == 0);
	result->lineBreaker.Close();
	result->FuelPump.is_active = true;
	result->diesel.minRevolutions = 15.0;
	result->diesel.maxRevolutions = 25.0;
	result->diesel.cutoffRevolutions = 25.0;
	result->diesel.governorMinRevolutions = 15.0;
	result->diesel.fullEngageMinVelocity = 3.8;
	result->diesel.automaticGearShift = 0;
	result->diesel.ignitionRequested = false;
	result->torqueConverter.present = false;
	result->retarder.present = false;
	return result;
}

// eight gears, each up to 10 km/h more than the one before, 5 km/h of overlap, shifting by themselves
vehicle automatic() {
	auto result{shunter(definition::load("diesel_shunter").set("Cntrl", "AutoRelay", "Yes"))};
	REQUIRE(result->AutoRelayFlag());
	for (int gear = 0; gear < 8; ++gear) {
		auto &row{result->MotorParam[gear]};
		row = TMotorParameters{};
		row.mIsat = 8.0 - gear; // the ratio
		row.mfi = 10.0 * (gear + 1); // up over it [km/h]
		row.fi = 10.0 * gear - 5.0; // down under it [km/h]
		row.AutoSwitch = true;
	}
	result->SetMainCtrlPos(5);
	result->RList[5].Mn = 2;
	result->RList[5].R = 0.6;
	return result;
}

} // namespace

TEST_CASE("diesel clutch: by the kind of the controller's position") {
	auto loco{shunter()};
	loco->SetScndCtrlPos(1);
	loco->ScndCtrlActualPos = 1;
	REQUIRE(loco->MotorParam[1].mIsat > 0.0);
	struct tried {
		int kind; // Mn of the position
		double fill; // R of it
		double speed; // [km/h]
		double clutch;
	};
	for (auto const &[kind, fill, speed, clutch] : {
	         tried{0, 0.5, 10.0, 0.0},
	         tried{1, 0.5, 10.0, 0.5},
	         tried{2, 0.5, 0.0, 1.0},
	         tried{3, 0.5, 3.8, 0.5},
	         tried{3, 0.5, 3.9, 1.0},
	         tried{4, 0.5, 3.8, 0.66},
	         tried{4, 0.5, 3.9, 1.0},
	         tried{5, 0.5, 3.8, 0.2625}, // 0.35 * 1.5 * 0.5
	         tried{5, 1.0, 3.8, 0.7}, // 0.35 * 2
	         tried{5, 0.5, 3.9, 1.0},
	         tried{6, 0.5, 10.0, 0.0},
	     }) {
		CAPTURE(kind);
		CAPTURE(speed);
		loco->SetMainCtrlPos(5);
		loco->RList[5].Mn = kind;
		loco->RList[5].R = fill;
		loco->Vel = speed;
		loco->diesel.clutchState = 0.9;
		loco->dizel_ClutchCheck();
		CHECK(loco->diesel.clutchState == doctest::Approx(clutch));
	}
	SUBCASE("at a position of no kind, in with the torque converter filled") {
		loco->RList[5].Mn = 0;
		loco->torqueConverter.present = true;
		loco->torqueConverter.fill = 0.5;
		loco->dizel_ClutchCheck();
		CHECK(loco->diesel.clutchState == doctest::Approx(1.0));
		loco->torqueConverter.fill = 0.0;
		loco->dizel_ClutchCheck();
		CHECK(loco->diesel.clutchState == doctest::Approx(0.0));
	}
	SUBCASE("out while the gear changes") {
		loco->RList[5].Mn = 2;
		loco->diesel.automaticGearShift = 1;
		loco->dizel_ClutchCheck();
		CHECK(loco->diesel.clutchState == doctest::Approx(0.0));
	}
	SUBCASE("out in neutral, and the gear is the one of the lever") {
		loco->RList[5].Mn = 2;
		loco->SetScndCtrlPos(2);
		loco->dizel_ClutchCheck(); // still in the first gear, for the last time
		CHECK(loco->diesel.clutchState == doctest::Approx(1.0));
		CHECK(loco->ScndCtrlActualPos == 2);
		REQUIRE(loco->MotorParam[2].mIsat == doctest::Approx(0.0));
		loco->dizel_ClutchCheck();
		CHECK(loco->diesel.clutchState == doctest::Approx(0.0));
	}
}

TEST_CASE("diesel clutch: by the integrated controller") {
	auto loco{shunter()};
	loco->SetScndCtrlPos(1);
	loco->ScndCtrlActualPos = 1;
	loco->EIMCtrlType = 1;
	loco->Vel = 40.0;
	auto const clutch = [&loco] {
		loco->diesel.clutchState = 0.9;
		loco->dizel_ClutchCheck();
		return loco->diesel.clutchState;
	};
	loco->SetEimicReal(0.0);
	CHECK(clutch() == doctest::Approx(0.0));
	loco->SetEimicReal(0.1);
	CHECK(clutch() == doctest::Approx(1.0));
	loco->diesel.automaticGearShift = -1;
	CHECK(clutch() == doctest::Approx(0.0));
	loco->diesel.automaticGearShift = 0;
	loco->SetEimicReal(-0.5);
	CHECK(clutch() == doctest::Approx(0.0));
	// half in for the retarder, over its speed
	loco->retarder.present = true;
	loco->retarder.fill = 0.5;
	loco->retarder.engageVelocity = 30.0;
	CHECK(clutch() == doctest::Approx(0.5));
	loco->Vel = 30.0;
	CHECK(clutch() == doctest::Approx(0.0));
	// in with the converter filled, whatever is asked
	loco->torqueConverter.present = true;
	loco->torqueConverter.fill = 0.5;
	CHECK(clutch() == doctest::Approx(1.0));
}

TEST_CASE("diesel gearbox: a gear up and down by the speed, once the clutch is out") {
	auto loco{automatic()};
	auto const check = [&loco](int const Gear, double const Speed) {
		loco->ScndCtrlActualPos = Gear;
		loco->Vel = Speed;
		loco->diesel.automaticGearShift = 0;
		loco->diesel.clutchState = 1.0;
		return loco->dizel_AutoGearCheck();
	};

	SUBCASE("the clutch in: the shift is asked for, the clutch goes out") {
		loco->diesel.clutchPressure = 1.0;
		CHECK(check(2, 30.5));
		CHECK(loco->diesel.automaticGearShift == doctest::Approx(1));
		CHECK(loco->ScndCtrlActualPos == 2);
		CHECK(loco->diesel.clutchState == doctest::Approx(0.0));
		// asked for already, the clutch still going out: nothing new
		CHECK_FALSE(loco->dizel_AutoGearCheck());
		CHECK(loco->ScndCtrlActualPos == 2);
		// out: the gear changes, the clutch goes in again
		loco->diesel.clutchPressure = 0.05;
		CHECK(loco->dizel_AutoGearCheck());
		CHECK(loco->ScndCtrlActualPos == 3);
		CHECK(loco->diesel.automaticGearShift == doctest::Approx(0));
		CHECK(loco->diesel.clutchState == doctest::Approx(1.0));
	}
	SUBCASE("the clutch out: at once") {
		loco->diesel.clutchPressure = 0.0;
		CHECK(check(2, 30.5));
		CHECK(loco->ScndCtrlActualPos == 3);
		CHECK(check(2, 14.5));
		CHECK(loco->ScndCtrlActualPos == 1);
	}
	SUBCASE("neither at the speeds, nor past the first and the last gear") {
		loco->diesel.clutchPressure = 0.0;
		for (auto const &[gear, speed] : {std::pair{2, 30.0}, std::pair{2, 15.0}, std::pair{7, 200.0}, std::pair{0, 0.0}}) {
			CAPTURE(gear);
			CAPTURE(speed);
			CHECK_FALSE(check(gear, speed));
			CHECK(loco->ScndCtrlActualPos == gear);
			CHECK(loco->diesel.clutchState == doctest::Approx(1.0));
		}
	}
	SUBCASE("the speeds by the power asked: up from the one without power (mfi0), down at fi0 without power") {
		loco->diesel.clutchPressure = 0.0;
		loco->MotorParam[2].mfi0 = 20.0;
		loco->MotorParam[2].fi0 = 18.0;
		loco->SetEimicReal(0.5); // up over 20 + 10 * 0.5
		CHECK_FALSE(check(2, 24.5));
		CHECK(check(2, 25.5));
		CHECK_FALSE(check(2, 15.5));
		loco->SetEimicReal(0.0);
		CHECK(check(2, 20.5));
		CHECK(loco->ScndCtrlActualPos == 3);
		CHECK(check(2, 17.5));
		CHECK(loco->ScndCtrlActualPos == 1);
	}
	SUBCASE("a position of no drive: the clutch out, and at zero of the controller down to the first gear") {
		loco->RList[5].Mn = 0;
		loco->diesel.clutchPressure = 0.0;
		CHECK_FALSE(check(2, 60.0));
		CHECK(loco->ScndCtrlActualPos == 2);
		CHECK(loco->diesel.clutchState == doctest::Approx(0.0));
		loco->SetMainCtrlPos(0);
		REQUIRE(loco->RList[0].Mn == 0);
		CHECK(check(2, 60.0));
		CHECK(loco->ScndCtrlActualPos == 1);
		CHECK(check(1, 60.0));
		CHECK(loco->ScndCtrlActualPos == 0);
		CHECK_FALSE(check(0, 60.0));
		CHECK(loco->ScndCtrlActualPos == 0);
	}
	SUBCASE("not with the engine stopped") {
		loco->diesel.clutchPressure = 0.0;
		loco->lineBreaker.Open();
		CHECK_FALSE(check(2, 60.0));
		CHECK(loco->ScndCtrlActualPos == 2);
		CHECK(loco->diesel.clutchState == doctest::Approx(1.0));
	}
	SUBCASE("nor a gear which doesn't shift by itself") {
		loco->diesel.clutchPressure = 0.0;
		loco->MotorParam[2].AutoSwitch = false;
		CHECK_FALSE(check(2, 60.0));
		CHECK(loco->ScndCtrlActualPos == 2);
	}
}

TEST_CASE("diesel governor: the revolutions the fill is cut off at, by the kind of the position") {
	auto loco{shunter()};
	loco->SetMainCtrlPos(5);
	loco->RList[5].R = 0.6;
	loco->diesel.governorMinRevolutions = 10.0; // so that the idle ones don't come in
	struct tried {
		int kind; // Mn of the position
		double speed; // [km/h]
		double limit; // the revolutions it cuts the fill off at [1/s]
	};
	for (auto const &[kind, speed, limit] : {
	         tried{0, 10.0, 15.0},
	         tried{1, 10.0, 15.0},
	         tried{2, 0.0, 25.0},
	         tried{3, 3.8, 15.0},
	         tried{3, 3.9, 25.0},
	         tried{4, 3.8, 17.5}, // 0.75 * 15 + 0.25 * 25
	         tried{4, 3.9, 25.0},
	         tried{5, 3.8, 19.8}, // 15 + 0.8 * 10 * 0.6
	         tried{5, 3.9, 25.0},
	     }) {
		CAPTURE(kind);
		CAPTURE(speed);
		loco->RList[5].Mn = kind;
		loco->Vel = speed;
		loco->enrot = limit - 0.01;
		CHECK(loco->dizel_fillcheck(5, 0.01) == doctest::Approx(0.6));
		loco->enrot = limit + 0.01;
		CHECK(loco->dizel_fillcheck(5, 0.01) == doctest::Approx(0.0));
	}
	SUBCASE("while the gear changes, at the idle ones, but for the kind 5") {
		loco->diesel.automaticGearShift = 1;
		loco->Vel = 10.0;
		loco->enrot = 17.0;
		for (auto const kind : {2, 3}) {
			CAPTURE(kind);
			loco->RList[5].Mn = kind;
			CHECK(loco->dizel_fillcheck(5, 0.01) == doctest::Approx(0.0));
		}
		loco->RList[5].Mn = 4; // up to 17.5
		CHECK(loco->dizel_fillcheck(5, 0.01) == doctest::Approx(0.6));
		loco->RList[5].Mn = 5;
		CHECK(loco->dizel_fillcheck(5, 0.01) == doctest::Approx(0.6));
	}
	SUBCASE("under the idle ones the fill is full, with some set at the position") {
		loco->diesel.governorMinRevolutions = 15.0;
		loco->enrot = 14.9;
		for (auto const kind : {0, 1, 2, 3, 4, 5, 6}) {
			CAPTURE(kind);
			loco->RList[5].Mn = kind;
			CHECK(loco->dizel_fillcheck(5, 0.01) == doctest::Approx(1.0));
		}
		loco->RList[5].R = 0.0;
		CHECK(loco->dizel_fillcheck(5, 0.01) == doctest::Approx(0.0));
	}
	SUBCASE("a kind it doesn't know: no fill over the idle ones") {
		loco->RList[5].Mn = 6;
		loco->enrot = 15.0;
		CHECK(loco->dizel_fillcheck(5, 0.01) == doctest::Approx(0.0));
	}
	SUBCASE("without the governor the fill of the position, whatever the revolutions") {
		loco->diesel.cutoffRevolutions = 0.0;
		loco->RList[5].Mn = 2;
		loco->enrot = 40.0;
		CHECK(loco->dizel_fillcheck(5, 0.01) == doctest::Approx(0.6));
	}
	SUBCASE("none without the engine running or the fuel pump") {
		loco->RList[5].Mn = 2;
		loco->enrot = 10.0;
		loco->FuelPump.is_active = false;
		CHECK(loco->dizel_fillcheck(5, 0.01) == doctest::Approx(0.0));
		loco->FuelPump.is_active = true;
		loco->lineBreaker.Open();
		CHECK(loco->dizel_fillcheck(5, 0.01) == doctest::Approx(0.0));
	}
}

TEST_CASE("diesel governor: the fill and the revolutions by the integrated controller") {
	auto loco{shunter()};
	loco->EIMCtrlType = 1;
	loco->SetMainCtrlPos(5);
	loco->RList[5].R = 0.6;
	loco->ScndCtrlActualPos = 1;
	loco->MotorParam[1].Isat = 0.3; // the gear takes 0.3 of the full fill away
	loco->diesel.hydraulicMinRevolutions = 16.0;
	loco->diesel.hydraulicMinRevolutionsFactor = 4.0;
	loco->diesel.speedMaxRevolutionsTable.clear();
	loco->enrot = 20.0;

	SUBCASE("the fill is the setting, less at a gear which takes some of it") {
		loco->SetEimicReal(0.5);
		CHECK(loco->dizel_fillcheck(5, 0.1) == doctest::Approx(0.5));
		loco->SetEimicReal(0.9);
		CHECK(loco->dizel_fillcheck(5, 0.1) == doctest::Approx(0.7));
		loco->SetEimicReal(-0.5);
		CHECK(loco->dizel_fillcheck(5, 0.1) == doctest::Approx(0.0));
	}
	SUBCASE("the idle revolutions raised by 2.5 a second with the power asked, at once back without it") {
		loco->SetEimicReal(0.5);
		loco->dizel_fillcheck(5, 0.1);
		CHECK(loco->diesel.governorMinRevolutions == doctest::Approx(15.25));
		loco->dizel_fillcheck(5, 2.0);
		CHECK(loco->diesel.governorMinRevolutions == doctest::Approx(18.0)); // 16 + 4 * 0.5
		CHECK(loco->diesel.governorMaxRevolutions == doctest::Approx(25.0));
		loco->SetEimicReal(0.0);
		loco->dizel_fillcheck(5, 0.1);
		CHECK(loco->diesel.governorMinRevolutions == doctest::Approx(15.0));
	}
	SUBCASE("or by 5 a second for the retarder, under its speed") {
		loco->SetEimicReal(-0.5);
		loco->retarder.present = true;
		loco->retarder.fill = 0.5;
		loco->retarder.engageVelocity = 30.0;
		loco->diesel.retarderRevolutions = 17.0;
		loco->Vel = 20.0;
		loco->dizel_fillcheck(5, 0.1);
		CHECK(loco->diesel.governorMinRevolutions == doctest::Approx(15.5));
		loco->dizel_fillcheck(5, 1.0);
		CHECK(loco->diesel.governorMinRevolutions == doctest::Approx(17.0));
		loco->Vel = 40.0;
		loco->dizel_fillcheck(5, 0.1);
		CHECK(loco->diesel.governorMinRevolutions == doctest::Approx(15.0));
	}
	SUBCASE("the top ones by the speed of the vehicle, let up from those the engine has") {
		loco->SetEimicReal(0.5);
		loco->diesel.speedMaxRevolutionsTable = {{0.0, 18.0}, {20.0, 24.0}};
		loco->diesel.governorAcceleration = 2.0;
		loco->diesel.governorMaxRevolutions = 25.0;
		loco->Vel = 10.0; // 21
		loco->enrot = 19.0;
		CHECK(loco->dizel_fillcheck(5, 0.5) == doctest::Approx(0.5));
		CHECK(loco->diesel.governorMaxRevolutions == doctest::Approx(20.0));
		loco->dizel_fillcheck(5, 1.5);
		CHECK(loco->diesel.governorMaxRevolutions == doctest::Approx(21.0));
	}
}

TEST_CASE("diesel retarder: its filling and its moment") {
	auto loco{shunter()};
	loco->retarder = Retarder{};
	loco->retarder.present = true;
	loco->retarder.maxTorque = 1000.0;
	loco->retarder.maxPower = 1.0e9;
	loco->retarder.torqueInIn = 100.0;
	loco->retarder.fillRateIncrease = 0.5;
	loco->retarder.fillRateDecrease = 0.25;
	loco->retarder.minVelocity = 5.0;
	loco->Vel = 50.0;
	loco->enrot = 20.0;
	loco->SetEimicReal(-0.6);

	SUBCASE("filled at its rate up to what is asked, emptied at the other") {
		CHECK(loco->dizel_MomentumRetarder(10.0, 0.2) == doctest::Approx(100.0)); // 0.1 of the moment
		CHECK(loco->retarder.fill == doctest::Approx(0.1));
		CHECK(loco->retarder.torque == doctest::Approx(100.0));
		CHECK(loco->retarder.revolutions == doctest::Approx(600.0));
		CHECK(loco->dizel_MomentumRetarder(10.0, 2.0) == doctest::Approx(600.0));
		CHECK(loco->retarder.fill == doctest::Approx(0.6));
		loco->SetEimicReal(0.5);
		CHECK(loco->dizel_MomentumRetarder(10.0, 1.0) == doctest::Approx(350.0));
		CHECK(loco->dizel_MomentumRetarder(10.0, 10.0) == doctest::Approx(0.0));
	}
	SUBCASE("the moment held down by the power and by the revolutions") {
		loco->retarder.fill = 0.6;
		loco->retarder.maxPower = 10.0 * std::numbers::pi; // half of 1000 at 10 revolutions a second [kW]
		CHECK(loco->dizel_MomentumRetarder(10.0, 0.1) == doctest::Approx(300.0));
		CHECK(loco->dizel_MomentumRetarder(-10.0, 0.1) == doctest::Approx(300.0));
		CHECK(loco->dizel_MomentumRetarder(1.0, 0.1) == doctest::Approx(100.0)); // 100 * 1 * 1
		CHECK(loco->dizel_MomentumRetarder(0.0, 0.1) == doctest::Approx(0.0));
	}
	SUBCASE("nothing asked under its speed, with the engine stopped, or before the gearbox under the idle revolutions") {
		loco->retarder.fill = 0.1;
		SUBCASE("the speed") { loco->Vel = 4.9; }
		SUBCASE("the engine") { loco->lineBreaker.Open(); }
		SUBCASE("the revolutions") {
			loco->retarder.placement = 2;
			loco->enrot = 14.9;
		}
		CHECK(loco->dizel_MomentumRetarder(10.0, 1.0) == doctest::Approx(0.0));
		CHECK(loco->retarder.fill == doctest::Approx(0.0));
	}
	SUBCASE("joined with the independent brake (a bus), it goes by that alone") {
		loco->retarder.withIndividual = true;
		loco->brakes.SetIndependentPosition(0.3);
		loco->lineBreaker.Open();
		CHECK(loco->dizel_MomentumRetarder(10.0, 2.0) == doctest::Approx(300.0));
		loco->brakes.SetIndependentPosition(0.0);
		CHECK(loco->dizel_MomentumRetarder(10.0, 2.0) == doctest::Approx(0.0));
	}
	SUBCASE("with a clutch of its own, it comes up to the revolutions") {
		loco->retarder.hasClutch = true;
		loco->retarder.clutchSpeed = 1500.0;
		loco->retarder.fill = 0.6;
		loco->dizel_MomentumRetarder(10.0, 0.2);
		CHECK(loco->retarder.clutchActive);
		CHECK(loco->retarder.revolutions == doctest::Approx(300.0));
		loco->dizel_MomentumRetarder(10.0, 0.5);
		CHECK(loco->retarder.revolutions == doctest::Approx(600.0));
		loco->SetEimicReal(0.0);
		CHECK(loco->dizel_MomentumRetarder(10.0, 0.1) == doctest::Approx(0.0));
		CHECK_FALSE(loco->retarder.clutchActive);
		CHECK(loco->retarder.revolutions == doctest::Approx(0.0));
		// without the time it takes, at once
		loco->retarder.clutchSpeed = 0.0;
		loco->SetEimicReal(-0.6);
		loco->dizel_MomentumRetarder(10.0, 0.1);
		CHECK(loco->retarder.revolutions == doctest::Approx(600.0));
	}
}
