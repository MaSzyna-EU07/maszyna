#include "stdafx.h"
#include "doctest.h"
#include "vehicle.h"

#include <array>
#include <cmath>
#include <utility>

// the setting of the integrated controller, eimic from -1 (braking) to 1 (power): physics::Vehicle::CheckEIMIC() with each kind
// of the controller (EIMCtrlType), the independent brake of the TRAXX, and what cuts the setting off. the expected values are
// worked out by hand from the rules. the steps of CtrlValStep are in test_uc_steps.cpp, the Elf's positions in test_elf_controller.cpp

using test::definition;
using test::vehicle;

namespace {

// a locomotive with the main circuit closed and the direction set, so that nothing cuts the setting off
vehicle locomotive(int const Type, definition const &Definition = definition::load("diesel_electric")) {
	vehicle result{Definition};
	REQUIRE(result->MainCtrlPosNo == 15);
	result->EIMCtrlType = Type;
	result->lineBreaker.Close();
	result->DirAbsolute = 1;
	return result;
}

// the setting after one check of Seconds, from the setting before
double checked(vehicle &Loco, int const Position, double const Before, double const Seconds = 1.0) {
	Loco->SetMainCtrlPos(Position);
	Loco->eimic = Before;
	Loco->CheckEIMIC(Seconds);
	return Loco->eimic;
}

} // namespace

TEST_CASE("integrated controller: type 0, the share of the positions") {
	auto loco{locomotive(0)};

	SUBCASE("the position, the analog setting over it, the brake over both") {
		CHECK(checked(loco, 0, 0.7) == doctest::Approx(0.0));
		CHECK(checked(loco, 3, 0.7) == doctest::Approx(0.2));
		CHECK(checked(loco, 15, 0.0) == doctest::Approx(1.0));
		loco->SetEimicAnalog(0.4);
		CHECK(checked(loco, 3, 0.0) == doctest::Approx(0.4));
		loco->brakes.SetIndependentPosition(0.5);
		CHECK(checked(loco, 15, 0.0) == doctest::Approx(-0.5));
	}
	SUBCASE("neither counts up to 0.01") {
		loco->SetEimicAnalog(0.009);
		loco->brakes.SetIndependentPosition(0.009);
		CHECK(checked(loco, 3, 0.0) == doctest::Approx(0.2));
	}
	SUBCASE("the least power of the speed control, with some power asked") {
		loco->SpeedCtrlUnit.IsActive = true;
		loco->SpeedCtrlUnit.MinPower = 0.3;
		CHECK(checked(loco, 3, 0.0) == doctest::Approx(0.3));
		CHECK(checked(loco, 6, 0.0) == doctest::Approx(0.4));
		CHECK(checked(loco, 0, 0.0) == doctest::Approx(0.0));
	}
}

TEST_CASE("integrated controller: type 0, the lever dragged between two positions") {
	auto loco{locomotive(0)};
	auto const power = [&loco] {
		loco->CheckEIMIC(1.0);
		return loco->eimic;
	};
	loco->SetMainCtrlPos(3);
	loco->HoldMainCtrlAt(3.75);
	CHECK(loco->MainCtrlPosSmooth() == doctest::Approx(3.75));
	CHECK(power() == doctest::Approx(0.25)); // 3.75 of 15

	SUBCASE("the brake and a control desk go over it") {
		loco->SetEimicAnalog(0.4);
		CHECK(power() == doctest::Approx(0.4));
		loco->brakes.SetIndependentPosition(0.5);
		CHECK(power() == doctest::Approx(-0.5));
	}
	SUBCASE("set to a position in any other way it gives the power of that one") {
		loco->SetMainCtrlPos(3);
		CHECK(power() == doctest::Approx(0.2));
	}
	SUBCASE("a step up and back leaves it on the whole position") {
		loco->CabActive = 1;
		REQUIRE(loco->IncMainCtrl(1));
		CHECK(power() == doctest::Approx(4.0 / 15.0));
		REQUIRE(loco->DecMainCtrl(1));
		CHECK(loco->MainCtrlPosSmooth() == 3.0);
		CHECK(power() == doctest::Approx(0.2));
	}
	SUBCASE("put on the lower position first when it goes down by a step") {
		CHECK(loco->LowerMainCtrlToPos());
		CHECK(loco->MainCtrlPos() == 3);
		CHECK(loco->MainCtrlPosSmooth() == 3.0);
		CHECK(power() == doctest::Approx(0.2));
		// it stands on it now: the next step is a whole one
		CHECK_FALSE(loco->LowerMainCtrlToPos());
		// a hair above the position counts as the position
		loco->HoldMainCtrlAt(3.01);
		CHECK_FALSE(loco->LowerMainCtrlToPos());
		CHECK(loco->MainCtrlPosSmooth() == 3.0);
	}
	SUBCASE("a command for the position it stands at puts it on the whole one") {
		loco->RunCommand(VehicleCommand::mainController, 3.0, 0.0);
		CHECK(loco->MainCtrlPosSmooth() == 3.0);
		CHECK(power() == doctest::Approx(0.2));
	}
	SUBCASE("no power at 0, wherever it's held") {
		loco->SetMainCtrlPos(0);
		loco->HoldMainCtrlAt(0.75);
		CHECK(loco->MainCtrlPosSmooth() == 0.0);
		CHECK(power() == doctest::Approx(0.0));
	}
	SUBCASE("a place away from the position the controller could be set to doesn't count") {
		loco->HoldMainCtrlAt(6.5);
		CHECK(loco->MainCtrlPosSmooth() == 3.0);
		loco->HoldMainCtrlAt(2.5);
		CHECK(power() == doctest::Approx(0.2));
	}
}

TEST_CASE("integrated controller: type 0 with additional zeros, the power of the dragged lever grows from nothing") {
	auto loco{locomotive(0, definition::load("diesel_electric").set("Cntrl", "EIMCtrlAddZeros", "Yes"))};
	auto before{0.0};
	for (int step = 0; step <= 1500; ++step) {
		CAPTURE(step);
		auto const place{step * 0.01};
		loco->SetMainCtrlPos(static_cast<int>(place));
		loco->HoldMainCtrlAt(place);
		loco->CheckEIMIC(1.0);
		CHECK(loco->eimic >= before);
		CHECK(loco->eimic - before <= 0.0021);
		before = loco->eimic;
	}
	CHECK(before == doctest::Approx(1.0));
}

TEST_CASE("integrated controller: type 0, the power of a control desk and that of the position it set are less than a position apart") {
	// a desk gives its lever in per cent, and moves the controller to the position nearest below (hardware/protocol/protocol_session.cpp,
	// utilities/uart.cpp). once it's gone the power goes by that position, so this is how far it jumps
	auto const definitions{std::to_array<definition>({definition::load("diesel_electric"), definition::load("diesel_electric").set("Cntrl", "EIMCtrlAddZeros", "Yes")})};
	for (auto const &given : definitions) {
		auto loco{locomotive(0, given)};
		for (int percent = 0; percent <= 100; ++percent) {
			CAPTURE(percent);
			auto const share{percent * 0.01};
			auto const position{share > 0.01 ? static_cast<int>(1.0 + (loco->MainCtrlPosNo - 1) * share) : 0};
			loco->SetEimicAnalog(share);
			auto const desk{checked(loco, position, 0.0)};
			loco->SetEimicAnalog(0.0);
			auto const left{checked(loco, position, 0.0)};
			CHECK(std::abs(desk - left) <= 1.0 / (loco->MainCtrlPosNo - 1));
		}
	}
}

TEST_CASE("integrated controller: type 0 with additional zeros and the emergency position") {
	auto const checked_at = [](definition const &Definition, int const Position, double const Brake) {
		auto loco{locomotive(0, Definition)};
		loco->brakes.SetIndependentPosition(Brake);
		return checked(loco, Position, 0.0);
	};

	SUBCASE("EIMCtrlAddZeros: the first position of each range gives next to nothing, the rest share the range") {
		auto const zeros{definition::load("diesel_electric").set("Cntrl", "EIMCtrlAddZeros", "Yes")};
		CHECK(checked_at(zeros, 0, 0.0) == doctest::Approx(0.0));
		CHECK(checked_at(zeros, 1, 0.0) == doctest::Approx(0.002));
		CHECK(checked_at(zeros, 8, 0.0) == doctest::Approx(0.5)); // 7 of 14
		CHECK(checked_at(zeros, 15, 0.0) == doctest::Approx(1.0));
		CHECK(checked_at(zeros, 0, 0.1) == doctest::Approx(-0.002));
		CHECK(checked_at(zeros, 0, 0.55) == doctest::Approx(-0.5)); // 4.5 of 9
		CHECK(checked_at(zeros, 0, 1.0) == doctest::Approx(-1.0));
	}
	SUBCASE("EIMCtrlEmergency: the full braking one position before the last") {
		auto const emergency{definition::load("diesel_electric").set("Cntrl", "EIMCtrlEmergency", "Yes")};
		CHECK(checked_at(emergency, 3, 0.0) == doctest::Approx(0.2));
		CHECK(checked_at(emergency, 0, 0.45) == doctest::Approx(-0.5)); // 4.5 of 9
		CHECK(checked_at(emergency, 0, 0.9) == doctest::Approx(-1.0));
		CHECK(checked_at(emergency, 0, 1.0) == doctest::Approx(-1.0));
	}
	SUBCASE("both") {
		auto const both{definition::load("diesel_electric").set("Cntrl", "EIMCtrlAddZeros", "Yes").set("Cntrl", "EIMCtrlEmergency", "Yes")};
		CHECK(checked_at(both, 8, 0.0) == doctest::Approx(0.5));
		CHECK(checked_at(both, 0, 0.5) == doctest::Approx(-0.5)); // 4 of 8
		CHECK(checked_at(both, 0, 0.9) == doctest::Approx(-1.0));
	}
}

TEST_CASE("integrated controller: type 0 with the lever of the electrodynamic brake of its own") {
	auto loco{locomotive(0)};
	loco->brakes.electrodynamic.splitFromPneumatic = true;
	REQUIRE(loco->DynamicBrakeLevelSet(0.8));
	// the independent brake is the air's alone
	loco->brakes.SetIndependentPosition(1.0);

	SUBCASE("without the speeds of its fading, whole at any speed") {
		loco->inductionMotor.braking.offSpeed = 0.0;
		loco->inductionMotor.braking.fullSpeed = 0.0;
		loco->Vel = 0.0;
		CHECK(checked(loco, 0, 0.0) == doctest::Approx(-0.8));
	}
	SUBCASE("between the speeds it fades") {
		loco->inductionMotor.braking.offSpeed = 10.0;
		loco->inductionMotor.braking.fullSpeed = 30.0;
		loco->Vel = 40.0;
		CHECK(checked(loco, 3, 0.0) == doctest::Approx(-0.8));
		loco->Vel = 20.0;
		CHECK(checked(loco, 3, 0.0) == doctest::Approx(-0.4));
		// under them the controller drives, though the lever brakes
		loco->Vel = 10.0;
		CHECK(checked(loco, 3, 0.0) == doctest::Approx(0.2));
	}
}

TEST_CASE("integrated controller: type 1, the positions move the setting by 0.14 a second") {
	auto loco{locomotive(1)};
	struct step {
		int position;
		double before;
		double after;
	};
	for (auto const &[position, before, after] : {
	         // 0, B+: down to -1, the power gone at once
	         step{0, 0.0, -0.14},
	         step{0, -0.95, -1.0},
	         step{0, 0.5, 0.0},
	         // 1, B: the braking stays, the power goes at once
	         step{1, -0.5, -0.5},
	         step{1, 0.5, 0.0},
	         // 2, B-: the braking eases off
	         step{2, -0.5, -0.36},
	         step{2, -0.1, 0.0},
	         step{2, 0.5, 0.0},
	         // 3, 0: both gone at once
	         step{3, -0.5, 0.0},
	         step{3, 0.5, 0.0},
	         // 4, T-: the power eases off, the braking goes at once
	         step{4, 0.5, 0.36},
	         step{4, 0.1, 0.0},
	         step{4, -0.5, 0.0},
	         // 5, T: the power stays
	         step{5, 0.5, 0.5},
	         step{5, -0.5, 0.0},
	         // 6, T+, and 7, TMax: up to 1
	         step{6, 0.5, 0.64},
	         step{6, 0.95, 1.0},
	         step{6, -0.5, 0.0},
	         step{7, 0.5, 0.64},
	         // no such position: as it was
	         step{8, 0.5, 0.5},
	     }) {
		CAPTURE(position);
		CAPTURE(before);
		CHECK(checked(loco, position, before) == doctest::Approx(after));
	}
}

TEST_CASE("integrated controller: type 2, the positions 0 to 4") {
	auto loco{locomotive(2)};
	REQUIRE(loco->InitialCtrlDelay() == doctest::Approx(0.5));
	REQUIRE(loco->CtrlDelay == doctest::Approx(0.1));

	SUBCASE("moved to a position, the setting moves by 0.01 at once, and to all of the braking in the lowest one") {
		struct step {
			int position;
			double before;
			double after;
		};
		for (auto const &[position, before, after] : {
		         step{0, 0.0, -1.0}, // full braking (eu07/maszyna#738)
		         step{0, 0.5, -1.0},
		         step{1, -0.5, -0.51},
		         step{2, 0.5, 0.49}, // the power eases off
		         step{2, -0.5, -0.5}, // the braking stays
		         step{3, -0.5, -0.49}, // the braking eases off
		         step{3, 0.5, 0.5}, // the power stays
		         step{4, 0.5, 0.51},
		         step{4, -0.5, 0.0}, // the braking goes at once
		         step{5, 0.5, 0.5}, // no such position
		     }) {
			CAPTURE(position);
			CAPTURE(before);
			loco->MainCtrlActualPos = position == 0 ? 1 : 0;
			CHECK(checked(loco, position, before) == doctest::Approx(after));
			CHECK(loco->MainCtrlActualPos == position);
		}
	}
	SUBCASE("held there, it moves on after the first delay, at the pace of the second") {
		loco->MainCtrlActualPos = 3;
		CHECK(checked(loco, 4, 0.5) == doctest::Approx(0.51));
		// 0, 0.25 and 0.5 s after the move, the delay of 0.5 s isn't over yet
		CHECK(checked(loco, 4, 0.5, 0.25) == doctest::Approx(0.5));
		CHECK(checked(loco, 4, 0.5, 0.25) == doctest::Approx(0.5));
		CHECK(checked(loco, 4, 0.5, 0.25) == doctest::Approx(0.5));
		CHECK(checked(loco, 4, 0.5, 0.25) == doctest::Approx(0.525));
		CHECK(checked(loco, 4, 0.99, 0.25) == doctest::Approx(1.0));
	}
}

TEST_CASE("integrated controller: type 3, a universal controller without a brake of its own") {
	auto loco{locomotive(3)};
	loco->UniCtrlList[1].MinCtrlVal = 0.0;
	loco->UniCtrlList[1].MaxCtrlVal = 0.8;
	loco->UniCtrlList[1].SetCtrlVal = 1.0;
	loco->UniCtrlList[1].SpeedUp = 0.2;
	loco->UniCtrlList[1].SpeedDown = 0.4;
	REQUIRE(loco->UniCtrlIntegratedBrakeCtrl == false);
	REQUIRE(loco->UniCtrlValStep() == doctest::Approx(0.0));

	// moved to: 0.01 at once
	loco->MainCtrlActualPos = 0;
	CHECK(checked(loco, 1, 0.5) == doctest::Approx(0.51));
	// held for 0.5 s, not yet over the delay, then at the pace of the position, up to its highest setting
	CHECK(checked(loco, 1, 0.5, 0.5) == doctest::Approx(0.5));
	CHECK(checked(loco, 1, 0.5, 0.5) == doctest::Approx(0.5));
	CHECK(checked(loco, 1, 0.5, 0.5) == doctest::Approx(0.6));
	CHECK(checked(loco, 1, 0.75, 0.5) == doctest::Approx(0.8));
	// down to a lower one at the pace down
	loco->UniCtrlList[1].SetCtrlVal = 0.1;
	CHECK(checked(loco, 1, 0.5, 0.5) == doctest::Approx(0.3));
	// the independent brake over it
	loco->brakes.SetIndependentPosition(0.6);
	CHECK(checked(loco, 1, 0.5, 0.5) == doctest::Approx(-0.6));
}

TEST_CASE("integrated controller: the independent brake of the TRAXX, by time") {
	// a distributor which doesn't tell the pressure of its own braking (GetEDBCP()): it would take the brake off by itself
	auto loco{locomotive(0, definition::load("diesel_electric").set("Brake", "BrakeValve", "KE"))};
	loco->brakes.config.independentTraxx = true;
	loco->brakes.config.maxCylinderPressure[0] = 4.4;
	REQUIRE(loco->brakes.distributor->GetEDBCP() == doctest::Approx(0.0));

	SUBCASE("released, it lets go by 0.17 a second, and keeps the power off meanwhile") {
		loco->eim_localbrake = 0.5;
		CHECK(checked(loco, 15, 0.0) == doctest::Approx(0.0));
		CHECK(loco->eim_localbrake == doctest::Approx(0.33));
		loco->eim_localbrake = 0.2;
		CHECK(checked(loco, 15, 0.0) == doctest::Approx(1.0));
		CHECK(loco->eim_localbrake == doctest::Approx(0.03));
		loco->eim_localbrake = 0.1;
		CHECK(checked(loco, 15, 0.0) == doctest::Approx(1.0));
		CHECK(loco->eim_localbrake == doctest::Approx(0.0));
	}
	SUBCASE("held") {
		loco->brakes.SetIndependentPosition(0.5);
		loco->eim_localbrake = 0.5;
		checked(loco, 0, 0.0);
		CHECK(loco->eim_localbrake == doctest::Approx(0.5));
	}
	SUBCASE("applied, by 0.17 a second, from the pressure the cylinders have") {
		loco->brakes.SetIndependentPosition(1.0);
		loco->brakes.cylinderPressure = 0.0;
		loco->eim_localbrake = 0.5;
		checked(loco, 0, 0.0);
		CHECK(loco->eim_localbrake == doctest::Approx(0.67));
		loco->eim_localbrake = 0.95;
		checked(loco, 0, 0.0);
		CHECK(loco->eim_localbrake == doctest::Approx(1.0));
		loco->brakes.cylinderPressure = 3.3;
		loco->eim_localbrake = 0.0;
		checked(loco, 0, 0.0);
		CHECK(loco->eim_localbrake == doctest::Approx(0.75));
	}
}

TEST_CASE("integrated controller: what cuts the setting off") {
	auto loco{locomotive(0)};
	auto const power = [&loco] {
		loco->brakes.SetIndependentPosition(0.0);
		return checked(loco, 15, 0.0);
	};
	auto const braking = [&loco] {
		loco->brakes.SetIndependentPosition(0.5);
		return checked(loco, 15, 0.0);
	};
	REQUIRE(power() == doctest::Approx(1.0));

	SUBCASE("the main circuit open") { loco->lineBreaker.Open(); }
	SUBCASE("no direction") { loco->DirAbsolute = 0; }
	SUBCASE("the spring brake applied") {
		REQUIRE(loco->brakes.spring.cutsOffDrive);
		loco->brakes.spring.isActive = true;
	}
	SUBCASE("the brake pipe locked") { loco->brakes.pipeLock.locked = true; }
	SUBCASE("the doors released on a side") { loco->Doors.instances[VehicleSide::left].open_permit = true; }
	SUBCASE("on the other") { loco->Doors.instances[VehicleSide::right].open_permit = true; }

	CHECK(power() == doctest::Approx(0.0));
	// the braking stays
	CHECK(braking() == doctest::Approx(-0.5));
}

TEST_CASE("integrated controller: what doesn't cut the setting off") {
	auto loco{locomotive(0)};
	SUBCASE("the main circuit open of a vehicle without power, a car with a cab") {
		loco->lineBreaker.Open();
		loco->Power = 0.0;
		CHECK(checked(loco, 15, 0.0) == doctest::Approx(1.0));
	}
	SUBCASE("the spring brake, where it leaves the drive on") {
		loco->brakes.spring.cutsOffDrive = false;
		loco->brakes.spring.isActive = true;
		CHECK(checked(loco, 15, 0.0) == doctest::Approx(1.0));
		// with the doors released too it leaves the least setting, enough to let the parking brake go
		loco->Doors.instances[VehicleSide::left].open_permit = true;
		CHECK(checked(loco, 15, 0.0) == doctest::Approx(0.0));
		loco->brakes.spring.releasesParkingWithDoorOpen = true;
		CHECK(checked(loco, 15, 0.0) == doctest::Approx(0.001));
	}
}
