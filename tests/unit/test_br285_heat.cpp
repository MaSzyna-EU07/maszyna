#include "stdafx.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <format>
#include <string>
#include <utility>
#include <vector>

#include "doctest.h"
#include "br285.h"
#include "dieselelectric.h"
#include "drive.h"
#include "logcapture.h"
#include "physics/brakes.h"
#include "physics/components/br285/inverterheat.h"
#include "physics/components/br285/maincircuit.h"
#include "physics/components/br285/motorheat.h"
#include "scratch.h"

// the heat of the traction motors and of the traction converters of the BR 285 (Bombardier TRAXX F140 DE):
// docs/br285_v1/br285.fiz read by the parser of the game, against the physics model built from the maker's papers
// (Python, its thermal part), whose numbers the tests name

using test::definition;
using test::vehicle;
using namespace test::br285;

namespace {

constexpr double kmh{1.0 / 3.6};

// the envelope of the tractive force at the rims of the maker's papers [kN] by the speed [km/h]
double envelope(double const Speed) {
	return std::min(300.0912 - 1.053428 * Speed, 2042.836 * 3.6 / std::max(Speed, 0.5));
}

std::string br285_changed(test::scratch_folder const &Folder, std::vector<std::pair<std::string, std::string>> const &Changes) {
	return test::FizChanged(Folder, br285_fiz, "br285.fiz", Changes);
}

// the heat of the motors and of the converters of the file by themselves
physics::br285::MotorHeat motors_of_file() {
	vehicle loco{definition::source(br285_fiz), 0.0, "br285", 1};
	auto motors{circuit_of(loco).MotorsHeat()};
	REQUIRE(motors.config.IsValid());
	return motors;
}

physics::br285::InverterHeat inverters_of_file() {
	vehicle loco{definition::source(br285_fiz), 0.0, "br285", 1};
	auto inverters{circuit_of(loco).InvertersHeat()};
	REQUIRE(inverters.config.IsValid());
	return inverters;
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

} // namespace

TEST_CASE("br285: the file reads the heat of its motors and of its converters") {
	auto const motors{motors_of_file()};
	// kN, K, km/h, s, deg C
	CHECK(motors.config.continuousForce == doctest::Approx(240000.0));
	CHECK(motors.config.continuousRise == doctest::Approx(150.0));
	CHECK(motors.config.continuousSpeed == doctest::Approx(50.0 * kmh));
	CHECK(motors.config.copperShare == doctest::Approx(0.7));
	CHECK(motors.config.lossSpeedMax == doctest::Approx(140.0 * kmh));
	CHECK(motors.config.heatTime == doctest::Approx(660.0));
	CHECK(motors.config.lowFanCooling == doctest::Approx(0.6));
	CHECK(motors.config.derateFrom == doctest::Approx(180.0));
	CHECK(motors.config.derateTo == doctest::Approx(190.0));
	// the envelope's own force at rest
	CHECK(motors.config.startingForce == doctest::Approx(300091.2));
	auto const inverters{inverters_of_file()};
	// kW, K, s, deg C; the efficiency of a converter the drive's
	CHECK(inverters.config.ratedPower == doctest::Approx(1125000.0));
	CHECK(inverters.config.ratedRise == doctest::Approx(45.0));
	CHECK(inverters.config.heatTime == doctest::Approx(240.0));
	CHECK(inverters.config.uncooledShare == doctest::Approx(0.1));
	CHECK(inverters.config.tripTemperature == doctest::Approx(155.0));
	CHECK(inverters.config.resetTemperature == doctest::Approx(100.0));
	CHECK(inverters.config.efficiency == doctest::Approx(0.985));
	// the reference model: 0.375 kW/K, 90 kJ/K
	CHECK(inverters.config.Conductance() == doctest::Approx(375.0));
	CHECK(inverters.config.HeatCapacity() == doctest::Approx(90000.0));
}

TEST_CASE("br285: traction motors temperature") {
	// the reference model, the motors alone for 6 h by steps of 1 s in air of 30 degrees: 180.00 deg C at 240 kN and
	// 50 km/h with the fans fast (the point the heat is fitted to, outside the envelope: 147 kN there), 162.58 at 240 kN
	// and 30.64 km/h (the fastest the locomotive gives 240 kN at), 203.06 at 300 kN and 10 km/h, 138.66 at 91.93 kN and
	// 80 km/h with the fans slow; at 300 kN and 10 km/h they reach 180 deg C after 1330 s
	struct point {
		double force; // [kN]
		double speed; // [km/h]
		bool fansFast;
		double temperature; // [deg C]
	};
	constexpr std::array<point, 4> points{{
	    {240.0, 50.0, true, 180.0},
	    {240.0, 30.64, true, 162.58},
	    {300.0, 10.0, true, 203.06},
	    {91.93, 80.0, false, 138.66},
	}};
	SUBCASE("the motors by themselves") {
		for (auto const &at : points) {
			CAPTURE(at.force);
			CAPTURE(at.speed);
			auto motors{motors_of_file()};
			auto greatest{0.0};
			for (int second = 0; second < 6 * 3600; ++second) {
				motors.Update({.force = at.force * 1000.0, .speed = at.speed * kmh, .fansFast = at.fansFast, .ambient = 30.0, .dt = 1.0});
				greatest = std::max(greatest, motors.Temperature());
			}
			CHECK(motors.Temperature() == doctest::Approx(at.temperature).epsilon(0.001));
			CHECK(motors.SteadyRise(at.force * 1000.0, at.speed * kmh, at.fansFast) + 30.0 == doctest::Approx(at.temperature).epsilon(0.001));
			if (at.temperature <= 180.0) {
				// 240 kN for ever: no warmer than 180 deg C, and the force not taken back
				CHECK(greatest <= 180.0);
				CHECK(motors.ForceLimit() == 1.0);
			}
		}
		auto motors{motors_of_file()};
		auto seconds{0};
		while (motors.Temperature() < 180.0 && seconds < 7200) {
			motors.Update({.force = 300.0e3, .speed = 10.0 * kmh, .fansFast = true, .ambient = 30.0, .dt = 1.0});
			++seconds;
		}
		MESSAGE(std::format("at 300 kN and 10 km/h 180 deg C after {} s", seconds));
		CHECK(seconds == doctest::Approx(1330.0).epsilon(0.01));
	}
	SUBCASE("standing, and without a force they come to the air") {
		auto motors{motors_of_file()};
		motors.Update({.force = 0.0, .speed = 0.0, .fansFast = false, .ambient = -10.0, .dt = 0.01});
		CHECK(motors.Temperature() == doctest::Approx(-10.0));
		motors.SetTemperatureForTest(120.0);
		for (int second = 0; second < 6 * 3600; ++second) {
			motors.Update({.force = 0.0, .speed = 30.0 * kmh, .fansFast = false, .ambient = 20.0, .dt = 1.0});
		}
		CHECK(motors.Temperature() == doctest::Approx(20.0).epsilon(0.001));
		// braking warms them as driving does
		CHECK(motors.SteadyRise(-150.0e3, 60.0 * kmh, true) == doctest::Approx(motors.SteadyRise(150.0e3, 60.0 * kmh, true)));
	}
	SUBCASE("in the vehicle, at 240 kN as fast as it gives them") {
		// the last speed of the 240 kN of the envelope, the motors at the temperature they come to there: they stay at it,
		// and the force isn't taken back
		air_temperature const air{30.f};
		rolling run;
		full_effort(run.driven);
		test::HoldSpeed(run.driven, 30.64, 45.0);
		auto &circuit{run.circuit_for_test()};
		circuit.SetMotorTemperatureForTest(162.58);
		auto greatest{0.0};
		test::HoldSpeed(run.driven, 30.64, 600.0, [&run, &greatest](double) { greatest = std::max(greatest, run.circuit().MotorsHeat().Temperature()); });
		auto const temperature{run.circuit().MotorsHeat().Temperature()};
		MESSAGE(std::format("after 10 min at 30.64 km/h: {:.2f} kN, the motors {:.3f} deg C, {:.3f} deg C at the most", run.loco->Ft() / 1000.0, temperature, greatest));
		CHECK(run.loco->Ft() / 1000.0 == doctest::Approx(240.0).epsilon(0.01));
		CHECK(temperature == doctest::Approx(162.58).epsilon(0.003));
		CHECK(greatest <= 180.0);
		CHECK(run.circuit().MotorsHeat().ForceLimit() == 1.0);
	}
}

TEST_CASE("br285: overheated motors limit the force to the continuous one") {
	// the reference model at 190 deg C: the force asked for is 0.8 of the envelope, 239.65 / 231.65 / 217.32 / 98.06 /
	// 58.83 kN at 0.5 / 10 / 27 / 60 / 100 km/h (its envelope at rest is 300 kN; that of the file 300.09 kN, whose
	// continuous 240 kN the motors get at rest); at 185 deg C 0.9
	SUBCASE("the motors by themselves") {
		auto motors{motors_of_file()};
		for (auto const &[temperature, limit] : std::vector<std::pair<double, double>>{{20.0, 1.0}, {180.0, 1.0}, {185.0, 0.9}, {190.0, 0.8}, {220.0, 0.8}}) {
			CAPTURE(temperature);
			motors.SetTemperatureForTest(temperature);
			CHECK(motors.ForceLimit() == doctest::Approx(limit).epsilon(0.001));
		}
		motors.SetTemperatureForTest(190.0);
		CHECK(motors.ForceLimit() * 300.0912 == doctest::Approx(240.0).epsilon(0.01));
	}
	SUBCASE("in the vehicle") {
		struct point {
			double speed; // [km/h]
			double force; // of the reference model [kN]
		};
		constexpr std::array<point, 5> points{{{0.5, 239.652}, {10.0, 231.646}, {27.0, 217.319}, {60.0, 98.056}, {100.0, 58.834}}};
		air_temperature const air{20.f};
		std::string measured;
		for (auto const &at : points) {
			CAPTURE(at.speed);
			rolling run;
			auto &circuit{run.circuit_for_test()};
			full_effort(run.driven);
			test::HoldSpeed(run.driven, at.speed, 45.0, [&circuit](double) { circuit.SetMotorTemperatureForTest(190.0); });
			auto const force{run.loco->Ft() / 1000.0};
			measured += std::format("{:.1f} km/h: {:.3f} kN; ", at.speed, force);
			CHECK(force == doctest::Approx(at.force).epsilon(0.01));
			CHECK(force == doctest::Approx(0.8 * envelope(at.speed)).epsilon(0.01));
			if (at.speed < 1.0) {
				CHECK(force == doctest::Approx(240.0).epsilon(0.01));
			}
		}
		MESSAGE(measured);
	}
	SUBCASE("the dynamic brake isn't taken back") {
		// at 60 km/h the brake gives 96 kN, hot motors or not, as in the reference model
		air_temperature const air{20.f};
		rolling run;
		auto &circuit{run.circuit_for_test()};
		full_brake(run.driven);
		test::HoldSpeed(run.driven, 60.0, 10.0, [&circuit](double) { circuit.SetMotorTemperatureForTest(190.0); });
		CHECK(-run.loco->Ft() / 1000.0 == doctest::Approx(96.0).epsilon(0.02));
	}
}

TEST_CASE("br285: inverter trips and resets") {
	// the reference model, a converter alone by steps of 0.1 s in air of 40 degrees with its bogie's 1125 kW: 85.0 deg C
	// in time; without its cooling it switches the bogie off at 155 deg C after 708.3 s, and cooled with no power on
	// again after 156.2 s, at 99.98 deg C. one bogie off at 60 km/h the drive gives half its envelope, 61.285 kN, and
	// half its dynamic brake, 48.0 kN
	SUBCASE("a converter by itself") {
		auto inverters{inverters_of_file()};
		for (int second = 0; second < 3600; ++second) {
			inverters.Update({.power = {1125.0e3, 1125.0e3}, .cooled = true, .ambient = 40.0, .dt = 1.0});
		}
		CHECK(inverters.Temperature(0) == doctest::Approx(85.0).epsilon(0.001));
		CHECK(inverters.Temperature(1) == doctest::Approx(85.0).epsilon(0.001));
		CHECK(inverters.Share() == 1.0);

		inverters = inverters_of_file();
		auto tripped{0.0};
		for (int step = 1; step <= 72000 && false == inverters.IsOff(0); ++step) {
			inverters.Update({.power = {1125.0e3, 0.0}, .cooled = false, .ambient = 40.0, .dt = 0.1});
			tripped = step * 0.1;
		}
		auto const trippedAt{inverters.Temperature(0)};
		REQUIRE(inverters.IsOff(0));
		CHECK_FALSE(inverters.IsOff(1));
		CHECK(inverters.Share() == 0.5);
		auto reset{0.0};
		for (int step = 1; step <= 72000 && inverters.IsOff(0); ++step) {
			inverters.Update({.power = {0.0, 0.0}, .cooled = true, .ambient = 40.0, .dt = 0.1});
			reset = step * 0.1;
		}
		MESSAGE(std::format("off after {:.1f} s at {:.2f} deg C, on again after {:.1f} s at {:.2f} deg C", tripped, trippedAt, reset, inverters.Temperature(0)));
		CHECK(tripped == doctest::Approx(708.3).epsilon(0.01));
		CHECK(trippedAt == doctest::Approx(155.0).epsilon(0.01));
		CHECK(trippedAt >= 155.0);
		CHECK(reset == doctest::Approx(156.2).epsilon(0.01));
		CHECK(inverters.Temperature(0) < 100.0);
		CHECK(inverters.Share() == 1.0);
	}
	SUBCASE("off, a converter passes nothing on and so doesn't warm; between its limits it stays as it was") {
		auto inverters{inverters_of_file()};
		inverters.Update({.power = {0.0, 0.0}, .cooled = true, .ambient = 40.0, .dt = 0.1});
		inverters.SetTemperatureForTest(1, 156.0);
		CHECK(inverters.IsOff(1));
		auto const before{inverters.Temperature(1)};
		inverters.Update({.power = {0.0, 1125.0e3}, .cooled = true, .ambient = 40.0, .dt = 1.0});
		CHECK(inverters.Temperature(1) < before);
		inverters.SetTemperatureForTest(1, 120.0);
		CHECK(inverters.IsOff(1));
		inverters.SetTemperatureForTest(1, 99.0);
		CHECK_FALSE(inverters.IsOff(1));
		inverters.SetTemperatureForTest(1, 120.0);
		CHECK_FALSE(inverters.IsOff(1));
	}
	SUBCASE("in the vehicle one bogie off gives half the envelope") {
		air_temperature const air{20.f};
		rolling run;
		auto &circuit{run.circuit_for_test()};
		full_effort(run.driven);
		test::HoldSpeed(run.driven, 60.0, 45.0);
		REQUIRE(run.loco->Ft() / 1000.0 == doctest::Approx(envelope(60.0)).epsilon(0.01));
		circuit.SetInverterTemperatureForTest(0, 156.0);
		test::HoldSpeed(run.driven, 60.0, 20.0);
		auto const &main{run.circuit()};
		MESSAGE(std::format("one bogie off at 60 km/h: {:.3f} kN, the converter {:.1f} deg C", run.loco->Ft() / 1000.0, main.InvertersHeat().Temperature(0)));
		REQUIRE(main.InvertersHeat().IsOff(0));
		CHECK(main.InvertersHeat().Share() == 0.5);
		CHECK(run.loco->Ft() / 1000.0 == doctest::Approx(61.285).epsilon(0.01));
		CHECK(run.loco->Ft() / 1000.0 == doctest::Approx(0.5 * envelope(60.0)).epsilon(0.01));
		// the motors of the bogie off give nothing, the others the whole force
		CHECK(main.MotorMoment(0) == 0.0);
		CHECK(main.MotorMoment(1) == 0.0);
		CHECK(main.MotorMoment(2) > 0.0);
		CHECK(main.MotorMoment(3) == doctest::Approx(main.MotorMoment(2)));
		CHECK(main.ForceShare() == doctest::Approx(1.0));
		// and its converter takes nothing from the DC link, the other all there is
		CHECK(main.AmmeterCurrent(1) == 0.0);
		CHECK(main.AmmeterCurrent(2) == doctest::Approx(main.Link().TractionCurrent()));
		CHECK(main.AmmeterCurrent(0) == main.Link().TractionCurrent());
		// the two motors left give the whole force: set to the temperature all four come to at twice it, they stay at
		// it; warming by the force shared by four they would cool towards that one's, by a quarter of the way in 5 min
		auto const force{run.loco->Ft()};
		auto const fansFast{force > main.config.motorFanForce};
		auto const asFour{20.0 + main.MotorsHeat().SteadyRise(force, 60.0 * kmh, fansFast)};
		auto const asTwo{20.0 + main.MotorsHeat().SteadyRise(2.0 * force, 60.0 * kmh, fansFast)};
		circuit.SetMotorTemperatureForTest(asTwo);
		test::HoldSpeed(run.driven, 60.0, 300.0, [&circuit](double) { circuit.SetInverterTemperatureForTest(0, 156.0); });
		MESSAGE(std::format("one bogie off for 5 min: the motors {:.2f} deg C, {:.2f} as all four at twice the force, {:.2f} at the force", main.MotorsHeat().Temperature(), asTwo, asFour));
		REQUIRE(main.InvertersHeat().IsOff(0));
		CHECK(asTwo > asFour + 40.0);
		CHECK(main.MotorsHeat().Temperature() == doctest::Approx(asTwo).epsilon(0.002));
		// cooled under 100 deg C the bogie drives again
		circuit.SetInverterTemperatureForTest(0, 99.0);
		test::HoldSpeed(run.driven, 60.0, 5.0);
		CHECK(run.loco->Ft() / 1000.0 == doctest::Approx(envelope(60.0)).epsilon(0.01));
		CHECK(main.MotorMoment(0) == doctest::Approx(main.MotorMoment(2)));
	}
	SUBCASE("in the vehicle the converters warm by the power of their bogies, and without their cooling one switches its bogie off") {
		// full effort at 60 km/h in air of 40 deg C: each converter has half the power at the rims, 1021.4 kW, and comes
		// to 40 + 45 * 1021.4 / 1125 = 80.9 deg C in time. without its cooling it switches its bogie off at 155 deg C,
		// and the force is at once half the envelope
		air_temperature const air{40.f};
		rolling run;
		auto &circuit{run.circuit_for_test()};
		auto const &main{run.circuit()};
		auto const &converters{main.InvertersHeat()};
		full_effort(run.driven);
		test::HoldSpeed(run.driven, 60.0, 1500.0);
		auto const bogiePower{std::abs(main.Controller().WheelPower()) / 2.0 / 1000.0};
		MESSAGE(std::format("full effort at 60 km/h in air of 40 deg C: {:.1f} kW a bogie, the converters {:.2f} / {:.2f} deg C", bogiePower, converters.Temperature(0), converters.Temperature(1)));
		CHECK(bogiePower == doctest::Approx(1021.4).epsilon(0.01));
		for (std::size_t bogie = 0; bogie < physics::br285::InverterHeat::bogies; ++bogie) {
			CAPTURE(bogie);
			CHECK(converters.Temperature(bogie) == doctest::Approx(40.0 + 45.0 * bogiePower / 1125.0).epsilon(0.01));
			CHECK(converters.Temperature(bogie) == doctest::Approx(80.86).epsilon(0.01));
		}
		REQUIRE(converters.Share() == 1.0);
		auto const full{run.loco->Ft() / 1000.0};
		REQUIRE(full == doctest::Approx(envelope(60.0)).epsilon(0.01));
		// the converter of the second bogie a little cooler, so that the first switches off first
		circuit.SetInverterCoolingForTest(false);
		circuit.SetInverterTemperatureForTest(1, converters.Temperature(1) - 20.0);
		auto steps{0};
		for (; steps < 200000 && false == converters.IsOff(0); ++steps) {
			test::HoldSpeed(run.driven, 60.0, test::heldStep);
		}
		auto const tripped{steps * test::heldStep};
		auto const trippedAt{converters.Temperature(0)};
		auto const atTrip{run.loco->Ft() / 1000.0};
		auto const secondAt{converters.Temperature(1)};
		REQUIRE(converters.IsOff(0));
		REQUIRE_FALSE(converters.IsOff(1));
		test::HoldSpeed(run.driven, 60.0, 5.0);
		MESSAGE(std::format("uncooled, the first converter off after {:.1f} s at {:.2f} deg C: {:.3f} kN at once, {:.3f} kN after 5 s", tripped, trippedAt, atTrip, run.loco->Ft() / 1000.0));
		CHECK(trippedAt >= 155.0);
		CHECK(trippedAt == doctest::Approx(155.0).epsilon(0.01));
		// the motors of the bogie left don't take the whole force of both for a moment
		CHECK(atTrip == doctest::Approx(0.5 * full).epsilon(0.01));
		CHECK(converters.IsOff(0));
		CHECK_FALSE(converters.IsOff(1));
		CHECK(run.loco->Ft() / 1000.0 == doctest::Approx(61.285).epsilon(0.01));
		// the bogie left has the power the two had a bogie, and still warms
		CHECK(std::abs(main.Controller().WheelPower()) / 1000.0 == doctest::Approx(bogiePower).epsilon(0.01));
		CHECK(converters.Temperature(1) > secondAt);
	}
	SUBCASE("in the vehicle one bogie off with the engine derated gives half the envelope of the power it may give") {
		// the alarm of the charge air leaves the engine 0.8 of its power: the reference model gives 98.58 kN at 60 km/h
		// with the two bogies, and halves the envelope of the power the engine may give, 49.29 kN, with one
		air_temperature const air{20.f};
		rolling run;
		auto &loco{run.loco};
		auto &circuit{run.circuit_for_test()};
		auto const &main{run.circuit()};
		full_effort(run.driven);
		test::HoldSpeed(run.driven, 60.0, 40.0);
		auto nt{60.0};
		auto const held{[&loco, &nt](double) { test::br285::set_cooling(loco, test::br285::cooling_of(loco).EngineWater(), test::br285::cooling_of(loco).Oil(), nt); }};
		held(0.0);
		test::HoldSpeed(run.driven, 60.0, 60.0, held);
		REQUIRE(main.Controller().PowerShare() == 0.8);
		auto const both{loco->Ft() / 1000.0};
		CHECK(both == doctest::Approx(98.584).epsilon(0.01));
		// at half the load the charge air would cool under 76 deg C and let the alarm go: the NT water warmer holds it
		// between 76 and 81 deg C
		nt = 70.0;
		circuit.SetInverterTemperatureForTest(0, 156.0);
		test::HoldSpeed(run.driven, 60.0, 20.0, held);
		MESSAGE(std::format("0.8 of the power at 60 km/h: {:.3f} kN with two bogies, {:.3f} kN with one, the charge air {:.2f} deg C, the fan {:.2f} kW", both, loco->Ft() / 1000.0,
		                    test::br285::cooling_of(loco).ChargeAir(), test::br285::cooling_of(loco).FanPower() / 1000.0));
		REQUIRE(main.InvertersHeat().IsOff(0));
		CHECK(main.Controller().PowerShare() == 0.8);
		CHECK(loco->Ft() / 1000.0 == doctest::Approx(0.5 * 98.584).epsilon(0.01));
		CHECK(loco->Ft() / 1000.0 == doctest::Approx(0.5 * both).epsilon(0.01));
	}
	SUBCASE("in the vehicle one bogie off with the engine cold gives half the envelope of its power at 800 rpm") {
		// the reference model: the power of the load line at 800 rpm with its margin, 18.773 kN at 40 km/h with the two
		// bogies (the same power at 60 km/h), half of it with one
		air_temperature const air{20.f};
		rolling run;
		auto &loco{run.loco};
		auto &circuit{run.circuit_for_test()};
		auto const &main{run.circuit()};
		auto const cold{[&loco](double) { test::br285::set_cooling(loco, 30.0, test::br285::cooling_of(loco).Oil(), test::br285::cooling_of(loco).OilWater()); }};
		test::br285::set_cooling(loco, 30.0, 30.0, 30.0);
		full_effort(run.driven);
		test::HoldSpeed(run.driven, 60.0, 60.0, cold);
		REQUIRE(main.Controller().IsEngineCold());
		auto const both{loco->Ft() / 1000.0};
		CHECK(both * 60.0 == doctest::Approx(18.773 * 40.0).epsilon(0.02));
		circuit.SetInverterTemperatureForTest(0, 156.0);
		test::HoldSpeed(run.driven, 60.0, 20.0, cold);
		MESSAGE(std::format("cold at 60 km/h: {:.3f} kN with two bogies, {:.3f} kN with one", both, loco->Ft() / 1000.0));
		REQUIRE(main.InvertersHeat().IsOff(0));
		CHECK(main.Controller().IsEngineCold());
		CHECK(loco->Ft() / 1000.0 == doctest::Approx(0.5 * both).epsilon(0.01));
	}
	SUBCASE("in the vehicle one bogie off gives half the dynamic brake") {
		air_temperature const air{20.f};
		rolling run;
		auto &circuit{run.circuit_for_test()};
		full_brake(run.driven);
		test::HoldSpeed(run.driven, 60.0, 10.0);
		REQUIRE(-run.loco->Ft() / 1000.0 == doctest::Approx(96.0).epsilon(0.02));
		circuit.SetInverterTemperatureForTest(1, 156.0);
		test::HoldSpeed(run.driven, 60.0, 10.0);
		MESSAGE(std::format("one bogie off at 60 km/h: the dynamic brake {:.3f} kN", -run.loco->Ft() / 1000.0));
		CHECK(-run.loco->Ft() / 1000.0 == doctest::Approx(48.0).epsilon(0.01));
	}
	SUBCASE("in the vehicle the friction brake gives what the motors of one bogie leave of the train brake") {
		// in R at the full service application the locomotive brakes with 130 kN: at 60 km/h the motors of both bogies
		// give 96 kN, of one 48 kN, and the cylinders the rest
		air_temperature const air{20.f};
		rolling run;
		auto &loco{run.loco};
		loco->BrakeDelaySwitch(bdelay_R);
		REQUIRE(loco->brakes.delaySetting == bdelay_R);
		auto &circuit{run.circuit_for_test()};
		test::HoldSpeed(run.driven, 60.0, 5.0, [&circuit](double) { circuit.SetInverterTemperatureForTest(1, 156.0); });
		loco->BrakeLevelSet(loco->brakes.driverValve->GetPos(bh_FB));
		test::HoldSpeed(run.driven, 60.0, 30.0);
		REQUIRE(loco->brakePipe.Pressure() == doctest::Approx(3.4).epsilon(0.01));
		auto const &main{run.circuit()};
		REQUIRE(main.InvertersHeat().IsOff(1));
		auto const dynamic{-main.Controller().Force() / 1000.0};
		auto const friction{loco->Fb() / 1000.0};
		MESSAGE(std::format("one bogie off, R, full service at 60 km/h: {:.2f} + {:.2f} = {:.2f} kN, the cylinders {:.3f} bar, {:.2f} kN left to them", dynamic, friction, dynamic + friction,
		                    loco->brakes.cylinderPressure, main.BlendedBrakeForce() / 1000.0));
		CHECK(dynamic == doctest::Approx(48.0).epsilon(0.02));
		CHECK(main.BlendedBrakeForce() / 1000.0 == doctest::Approx(82.0).epsilon(0.02));
		CHECK(dynamic + friction == doctest::Approx(130.0).epsilon(0.05));
	}
}

TEST_CASE("br285: the heat of the motors and of the converters is the file's to give") {
	test::scratch_folder const folder{"br285_heat"};
	SUBCASE("without the sections the motors and the converters don't warm and nothing is taken back") {
		auto const file{br285_changed(folder, {{"\nTraxxMotors:", "\n//TraxxMotors:"}, {"\nTraxxInverters:", "\n//TraxxInverters:"}})};
		test::log_capture const log;
		vehicle loco{definition::source(file), 0.0, "br285", 1};
		CHECK_FALSE(test::Logged(log, "the main circuit of the BR 285 needs"));
		auto const &circuit{circuit_of(loco)};
		CHECK(circuit.IsDefined());
		CHECK_FALSE(circuit.MotorsHeat().config.IsValid());
		CHECK_FALSE(circuit.InvertersHeat().config.IsValid());
		air_temperature const air{20.f};
		auto const driven{test::driving(loco)};
		rig(loco);
		make_ready(driven);
		full_effort(driven);
		auto &main{*dynamic_cast<physics::br285::MainCircuit *>(loco->DieselCircuitForTest())};
		test::HoldSpeed(driven, 60.0, 30.0, [&main](double) {
			main.SetMotorTemperatureForTest(250.0);
			main.SetInverterTemperatureForTest(0, 200.0);
		});
		CHECK(main.InvertersHeat().Share() == 1.0);
		CHECK(main.MotorsHeat().ForceLimit() == 1.0);
		CHECK(loco->Ft() / 1000.0 == doctest::Approx(envelope(60.0)).epsilon(0.01));
	}
	struct incomplete {
		std::string from;
		std::string to;
		char const *logged;
	};
	auto const cases{std::to_array<incomplete>({
	    {" ContinuousRise=150", "", "needs TraxxMotors: with"},
	    {" CopperShare=0.7", "", "needs TraxxMotors: with"},
	    {" DerateTo=190", " DerateTo=170", "needs TraxxMotors: with"},
	    {" DerateFrom=180", "", "needs TraxxMotors: with"},
	    {" DerateTo=190", "", "needs TraxxMotors: with"},
	    {" BogieRise=45", "", "needs TraxxInverters: with"},
	    {" ResetTemp=100", " ResetTemp=160", "needs TraxxInverters: with"},
	    {" TripTemp=155", "", "needs TraxxInverters: with"},
	    {" ResetTemp=100", "", "needs TraxxInverters: with"},
	})};
	for (auto const &change : cases) {
		CAPTURE(change.from);
		test::log_capture const log;
		vehicle loco{definition::source(br285_changed(folder, {{change.from, change.to}})), 0.0, "br285", 1};
		CHECK(test::Logged(log, change.logged));
		CHECK_FALSE(circuit_of(loco).IsDefined());
	}
}
