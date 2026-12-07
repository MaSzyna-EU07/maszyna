#include "stdafx.h"

#include <algorithm>
#include <cmath>

#include "doctest.h"
#include "drive.h"

#include "physics/brakes.h"

// the SM31 (Fablok 411D) as its book gives it (S. Węclewski, "Lokomotywy spalinowe serii SM31"): data/sm31_book.json,
// a definition made from the documentation of the locomotive, not a file of the game. the game's own SM31 crawls at
// 0.3 km/h at full power (COVERAGE.md); this one is the base the work on the physics of the diesel-electrics measures
// itself against. the reference values are those of the physics model the definition comes from

using test::definition;
using test::vehicle;

namespace {

constexpr test::track level{0.15, 0.0};

// started up the way the driver does it, the brakes released and the direction forward
void get_going(test::driven const &Driven) {
	REQUIRE(test::start_up(Driven, level));
	test::release_brakes(Driven.cab);
	for (int i = 0; i < 3 && Driven.controlling.DirActive <= 0; ++i) {
		Driven.controlling.DirectionForward();
	}
	test::drive(Driven, level, 20.0);
}

// the master controller to its first position, waiting there for the line contactors as the AI does, then up a notch a
// second to full power
void notch_up(test::driven const &Driven) {
	auto &loco{Driven.controlling};
	loco.IncMainCtrl(1);
	for (int i = 0; i < 90 && false == loco.lineContactors.IsClosed(); ++i) {
		test::drive(Driven, level, 1.0);
	}
	for (int i = 0; i < 60 && false == loco.IsMainCtrlMaxPowerPos(); ++i) {
		loco.IncMainCtrl(1);
		test::drive(Driven, level, 1.0);
	}
}

} // namespace

TEST_CASE("sm31: the book's definition reads as written") {
	vehicle loco{definition::load("sm31_book"), 0.0, "sm31", 1};
	CHECK(loco->EngineType == TEngineType::DieselElectric);
	CHECK(loco->MainCtrlPosNo == 11);
	CHECK(loco->ScndCtrlPosNo() == 2);
	CHECK(loco->NPoweredAxles() == 6);
	CHECK(loco->Transmision.Ratio == doctest::Approx(75.0 / 16.0));
	CHECK(loco->DElist[11].RPM == doctest::Approx(1000.0));
	CHECK(loco->DElist[11].Imax == doctest::Approx(3151.0));
	CHECK(loco->ImaxLo() == 3300);
}

TEST_CASE("sm31: alone at full power on a level track, it runs off and shunts its field") {
	vehicle loco{definition::load("sm31_book"), 0.0, "sm31", 1};
	auto const driven{test::driving(loco)};
	get_going(driven);
	notch_up(driven);
	REQUIRE(loco->IsMainCtrlMaxPowerPos());
	REQUIRE(loco->lineContactors.IsClosed());
	int stage{0};
	for (int second = 0; second < 60; ++second) {
		test::drive(driven, level, 1.0);
		stage = std::max(stage, loco->ScndCtrlPos());
		REQUIRE_FALSE(loco->FuseFlag);
	}
	// the model: 69.8 km/h 60 s after the start (w6_rozped_0t.csv); the running resistance of the simulator is its own,
	// so only a floor
	CHECK(loco.speed() > 50.0);
	CHECK(stage == 2);
}

TEST_CASE("sm31: the emergency brake fills the cylinders to the book's 4.3 bar") {
	vehicle loco{definition::load("sm31_book"), 40.0, "sm31", 1};
	auto const driven{test::driving(loco)};
	REQUIRE(test::start_up(driven, level));
	loco->BrakeLevelSet(loco->brakes.driverValve->GetPos(bh_EB));
	test::drive(driven, level, 30.0);
	// the model 4.23 bar (the auxiliary reservoir fed from the supply pipe, book p. 48), the book 4.3
	CHECK(loco->brakes.cylinderPressure > 4.1);
	CHECK(loco->brakes.cylinderPressure < 4.4);
}
