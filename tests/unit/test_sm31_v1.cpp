#include "stdafx.h"

#include <functional>

#include "doctest.h"
#include "drive.h"

// the SM31 of dynamic/pkp/sm31_v1 as this branch proposes it for the SVN: docs/sm31_v1/411d.fiz itself, read by the
// parser of the game. the driver's actions from a dark cab to the first position that
// moves the locomotive, as docs/sm31-physics.md describes them

using test::definition;
using test::vehicle;

namespace {

test::track const level{0.15, 0.0};

// the battery, the cab, the fuel and oil pumps and the water pump, as the driver switches them on
void prepare(test::driven const &Driven) {
	auto &cab{Driven.cab};
	cab.BatterySwitch(true);
	cab.CabActivisation();
	cab.FuelPumpSwitch(true);
	cab.OilPumpSwitch(true);
	Driven.controlling.WaterPumpBreakerSwitch(true);
	Driven.controlling.WaterPumpSwitch(true);
}

// whole seconds of the simulation until Done or Limit seconds, returning the seconds it took
template <typename Done_> double seconds_until(test::driven const &Driven, Done_ const &Done, double const Limit) {
	auto time{0.0};
	while (false == Done() && time < Limit) {
		test::drive(Driven, level, 1.0);
		time += 1.0;
	}
	return time;
}

} // namespace

TEST_CASE("sm31_v1: the file reads, with every part of the new physics") {
	vehicle loco{definition::source("docs/sm31_v1/411d.fiz"), 0.0, "sm31", 1};
	CHECK(loco->EngineType == TEngineType::DieselElectric);
	CHECK(loco->MainCtrlPosNo == 11);
	CHECK(loco->DElist[11].RPM == doctest::Approx(1000.0));
	CHECK(loco->HasEmergencyMotors());
	CHECK(loco->Wheelsets().config.enabled);
	CHECK(loco->Wheelsets().config.pivotHeight == doctest::Approx(0.69));
	CHECK(loco->ExcitationGuard().config.overspeed == doctest::Approx(80.0));
	CHECK(loco->ExcitationGuard().config.securityBraking);
	CHECK(loco->diesel.heat.fan_stages == 4);
}

TEST_CASE("sm31_v1: from a dark cab to the first position that moves it") {
	vehicle loco{definition::source("docs/sm31_v1/411d.fiz"), 0.0, "sm31", 1};
	auto const driven{test::driving(loco)};
	auto &cab{driven.cab};

	prepare(driven);
	// the engine won't start before the oil has its pressure
	auto const oil{seconds_until(driven, [&loco] { return loco->OilPump.pressure >= loco->OilPump.pressure_minimum; }, 60.0)};
	CHECK(oil < 15.0);
	// the starter: the engine fires and the governor holds it at the idling revolutions of WWList
	cab.MainSwitch(true);
	auto const idle{seconds_until(driven, [&loco] { return loco->lineBreaker.IsClosed() && 60.0 * loco->enrot >= 490.0; }, 60.0)};
	// the starter turns the engine for SmokeDelay, it fires and overshoots the idling revolutions a little before the
	// governor holds them
	auto const overshoot{60.0 * loco->enrot};
	test::drive(driven, level, 10.0);
	MESSAGE("oil pressure in ", oil, " s, idling ", idle, " s after the starter at ", overshoot, " rpm, then ", 60.0 * loco->enrot, " rpm");
	CHECK(idle < 15.0);
	CHECK(loco->Governor().IsEngaged());
	CHECK(60.0 * loco->enrot == doctest::Approx(496.0).epsilon(0.01));

	// the converter starts by itself, the compressor fills the main reservoir
	cab.ConverterSwitch(true);
	cab.CompressorSwitch(true);
	auto const air{seconds_until(driven, [&loco] { return loco->air.MainReservoirPressure() >= 7.5; }, 600.0)};
	CHECK(loco->converter.IsRunning());
	CHECK(air < 180.0);

	// the brakes released: the pressure switch keeps the line contactors open over 2 bar in the cylinders
	test::release_brakes(cab);
	auto const release{seconds_until(driven, [&loco] { return loco->brakes.cylinderPressure < 2.0; }, 300.0)};
	MESSAGE("main reservoir 7.5 bar in ", air, " s, cylinders under 2 bar ", release, " s after the release");
	CHECK(release < 60.0);
	for (int i = 0; i < 3 && loco->DirActive <= 0; ++i) {
		loco->DirectionForward();
	}
	test::drive(driven, level, 30.0);

	// position 1: the line contactors close, and no power yet, the book's position 1 has none
	loco->IncMainCtrl(1);
	auto const contactors{seconds_until(driven, [&loco] { return loco->lineContactors.IsClosed(); }, 30.0)};
	CHECK(contactors <= 2.0);
	test::drive(driven, level, 3.0);
	CHECK(loco->Ft() == doctest::Approx(0.0));
	CHECK(loco->V() == doctest::Approx(0.0));

	// position 2, the first with power: it moves off at once, the engine still idling
	loco->IncMainCtrl(1);
	test::drive(driven, level, 1.0);
	MESSAGE("position 2 after 1 s: ", loco->Ft(), " N, ", loco->Im, " A, ", loco->EngineVoltage, " V, ", 60.0 * loco->enrot, " rpm");
	CHECK(loco->Ft() > 15000.0);
	test::drive(driven, level, 9.0);
	MESSAGE("position 2 after 10 s: ", loco->V() * 3.6, " km/h");
	CHECK(loco->V() * 3.6 > 2.0);
	CHECK(60.0 * loco->enrot == doctest::Approx(496.0).epsilon(0.02));
}

TEST_CASE("sm31_v1: with the brakes applied, position 1 closes no line contactors") {
	vehicle loco{definition::source("docs/sm31_v1/411d.fiz"), 0.0, "sm31", 1};
	auto const driven{test::driving(loco)};
	REQUIRE(test::start_up(driven, level));
	for (int i = 0; i < 3 && loco->DirActive <= 0; ++i) {
		loco->DirectionForward();
	}
	driven.cab.IncLocalBrakeLevel(LocalBrakePosNo);
	test::drive(driven, level, 20.0);
	REQUIRE(loco->brakes.cylinderPressure > 2.0);
	loco->IncMainCtrl(2);
	test::drive(driven, level, 5.0);
	CHECK_FALSE(loco->lineContactors.IsClosed());
	CHECK(loco->Ft() == doctest::Approx(0.0));
}

TEST_CASE("sm31_v1: started cold, the engine waits for the heater") {
	vehicle loco{definition::source("docs/sm31_v1/411d.fiz"), 0.0, "sm31", 1};
	loco->dizel_HeatSet(5.f);
	auto const driven{test::driving(loco)};
	prepare(driven);
	test::drive(driven, level, 30.0);
	driven.cab.MainSwitch(true);
	test::drive(driven, level, 30.0);
	// the water under WaterMinTemperature=40 and the oil under OilMinTemperature=20 block the start
	CHECK_FALSE(loco->lineBreaker.IsClosed());
	loco->WaterHeaterBreakerSwitch(true);
	loco->WaterHeaterSwitch(true);
	auto time{0.0};
	while (false == loco->lineBreaker.IsClosed() && time < 3600.0) {
		driven.cab.MainSwitch(true);
		test::drive(driven, level, 30.0);
		time += 30.0;
	}
	MESSAGE("from 5 degrees the engine starts after ", time / 60.0, " min of the heater, water ", loco->diesel.heat.temperatura1, ", oil ", loco->diesel.heat.To);
	CHECK(loco->lineBreaker.IsClosed());
	CHECK(time < 20.0 * 60.0);
}
