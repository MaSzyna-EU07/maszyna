#include "stdafx.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <format>
#include <numbers>
#include <string>
#include <string_view>
#include <tuple>
#include <utility>
#include <vector>

#include "doctest.h"
#include "br285.h"
#include "dieselelectric.h"
#include "drive.h"
#include "physics/components/br285/maincircuit.h"
#include "physics/components/br285/tractioncontroller.h"
#include "physics/components/br285/enginecooling.h"
#include "logcapture.h"
#include "scratch.h"
#include "simulation/simulationsnapshot.h"
#include "simulation/simulationsnapshotmover.h"

// the engine of the BR 285 (Bombardier TRAXX F140 DE), an MTU 16V 4000 R43L: its fuel, its two circuits of the cooling
// with the charge air, the power it may give by the air and the height, and its protections. docs/br285_v1/br285.fiz read
// by the parser of the game, against the maker's papers (MTU, the operating manual 3EGK000001N0607) and the physics model
// built from them (Python), whose numbers the tests name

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
	physics::br285::TractionController const &control() { return circuit().Controller(); }
	// at the rims, in the direction driven in [kN]
	double force() { return loco->Ft() / 1000.0; }
	double rpm() { return 60.0 * loco->enrot; }
	// what the engine burns [kg/h]
	double fuel() { return loco->diesel.fuelConsumptionActual * DieselEngine::fuelDensity; }
};

// the reference model's fuel [kg/h] at the revolutions [rpm] and the power at the shaft [kW]: the friction going with
// n^1.5 (30 kg/h unloaded at 1500 rpm) and the fuel for the work, b(P) between its points
double reference_fuel(double const Rpm, double const Power) {
	constexpr double friction{5.163977794943222e-4};
	constexpr std::array<std::pair<double, double>, 4> work{{{0.0, 0.17708498}, {1000.0, 0.17708498}, {1500.0, 0.17748109}, {2400.0, 0.18856832}}};
	auto b{work.back().second};
	for (std::size_t i = 1; i < work.size(); ++i) {
		if (Power <= work[i].first) {
			b = std::lerp(work[i - 1].second, work[i].second, (Power - work[i - 1].first) / (work[i].first - work[i - 1].first));
			break;
		}
	}
	return friction * std::pow(Rpm, 1.5) + b * Power;
}

// the specific fuel the engine of the file burns at the power at the shaft [kW] on its load line [g/kWh]
double specific_fuel(physics::DieselGovernor const &Governor, physics::br285::LoadLine const &Line, double const Power) {
	auto const rpm{Line.Revolutions(Power / 2400.0)};
	auto const moment{1000.0 * Power / (2.0 * std::numbers::pi * rpm / 60.0)};
	return Governor.FuelRate(Governor.RackFor(moment, rpm), rpm) / Power * 1000.0;
}

} // namespace

TEST_CASE("br285: fuel consumption on the load line") {
	// L/A: 199, 196 and 205 g/kWh at 1000, 1500 and 2400 kW at the shaft on the load line; idling 7.6 kg/h for the engine
	// unloaded, 11.2 kg/h for the locomotive with its auxiliaries (the reference model, 18.7 kW at 615.6 rpm). the plan
	// lets T11 take either idling point: this one takes that of the locomotive, 11.2 kg/h within 5 %
	vehicle loco{definition::source(br285_fiz), 0.0, "br285", 1};
	auto const &governor{loco->Governor()};
	REQUIRE(governor.HasFuelMap());
	auto const &line{circuit_of(loco).Controller().config.loadLine};
	constexpr std::array<std::pair<double, double>, 3> papers{{{1000.0, 199.0}, {1500.0, 196.0}, {2400.0, 205.0}}};
	for (auto const &[power, sfc] : papers) {
		auto const measured{specific_fuel(governor, line, power)};
		MESSAGE(std::format("{} kW at {:.1f} rpm: {:.2f} g/kWh (papers {})", power, line.Revolutions(power / 2400.0), measured, sfc));
		CHECK(measured == doctest::Approx(sfc).epsilon(0.03));
	}
	// between them the reference model's curve, within 2 % from 100 kW up (the papers have nothing under 500 kW)
	for (auto const power : {100.0, 250.0, 500.0, 750.0, 1250.0, 1750.0, 2000.0, 2200.0}) {
		auto const rpm{line.Revolutions(power / 2400.0)};
		INFO(power, " kW");
		CHECK(specific_fuel(governor, line, power) == doctest::Approx(reference_fuel(rpm, power) / power * 1000.0).epsilon(0.02));
	}
	// the engine unloaded at 600 rpm, only told: the map holds the fuel under its least fill in proportion to the
	// indicated moment, 7.25 kg/h (measured), 4.5 % under the 7.6 kg/h of the papers, outside the 3 % of T11
	auto const unloaded{governor.FuelRate(governor.RackFor(0.0, 600.0), 600.0)};
	MESSAGE(std::format("the engine unloaded at 600 rpm: {:.2f} kg/h (papers 7.6, not asserted)", unloaded));

	SUBCASE("the locomotive idling, its auxiliaries on the engine, the compressor standing") {
		air_temperature const air{20.f};
		rolling run;
		test::HoldSpeed(run.driven, 0.0, 60.0);
		REQUIRE_FALSE(run.loco->air.compressor.IsRunning());
		MESSAGE(std::format("idling: {:.2f} kg/h at {:.1f} rpm, {:.2f} kW at the shaft", run.fuel(), run.rpm(), run.loco->Governor().ShaftPower()));
		CHECK(run.fuel() == doctest::Approx(11.2).epsilon(0.05));
	}
	SUBCASE("the locomotive at full power: the fuel of the reference model at the revolutions and the power it has") {
		air_temperature const air{20.f};
		rolling run;
		full_effort(run.driven);
		test::HoldSpeed(run.driven, 80.0, 60.0);
		auto const shaft{run.loco->Governor().ShaftPower()};
		MESSAGE(std::format("full power: {:.2f} kg/h, {:.1f} g/kWh at {:.1f} rpm and {:.1f} kW", run.fuel(), run.fuel() / shaft * 1000.0, run.rpm(), shaft));
		CHECK(run.fuel() == doctest::Approx(reference_fuel(run.rpm(), shaft)).epsilon(0.03));
	}
}

TEST_CASE("br285: power derating with heat and altitude") {
	// A (MTU): the whole power up to 1200 m in air of 30 deg C, up to 400 m in air of 40 deg C. Z: 1 % less for each 100
	// m over that, no less than a half. the part of the control, with the numbers of the file
	vehicle loco{definition::source(br285_fiz), 0.0, "br285", 1};
	auto const &derating{circuit_of(loco).Controller().config.derating};
	struct point {
		double air;
		double height;
		double share; // the reference model
	};
	constexpr std::array<point, 10> reference{{
	    {20.0, 200.0, 1.0},
	    {30.0, 1200.0, 1.0},
	    {30.0, 1300.0, 0.99},
	    {40.0, 400.0, 1.0},
	    {40.0, 800.0, 0.96},
	    {40.0, 1200.0, 0.92},
	    {45.0, 0.0, 1.0},
	    {45.0, 400.0, 0.96},
	    {30.0, 2000.0, 0.92},
	    {40.0, 6000.0, 0.5},
	}};
	for (auto const &[air, height, share] : reference) {
		INFO(air, " deg C, ", height, " m");
		CHECK(derating.Share(air, height) == doctest::Approx(share).epsilon(0.01));
	}
	SUBCASE("without the keys the engine has its whole power anywhere") {
		physics::br285::EngineDerating const none;
		CHECK(none.Share(50.0, 3000.0) == 1.0);
	}
	SUBCASE("the locomotive in air of 50 deg C: the track at the sea gives no height, the heat alone takes 4 %") {
		air_temperature const air{50.f};
		rolling run;
		full_effort(run.driven);
		test::HoldSpeed(run.driven, 60.0, 60.0);
		auto const shaft{run.circuit().ShaftPower() / 1000.0};
		MESSAGE(std::format("50 deg C: the share {:.4f}, {:.2f} kW at the shaft, {:.2f} kN at 60 km/h", run.control().PowerShare(), shaft, run.force()));
		CHECK(run.control().PowerShare() == doctest::Approx(0.96));
		// what the engine is loaded with: 0.96 of the 2400 kW with the margin of the load line, 15 kW
		CHECK(shaft == doctest::Approx(0.96 * 2400.0 + 15.0).epsilon(0.005));
		CHECK(run.force() < 2042.8 * 3.6 / 60.0 * 0.99);
	}
}

TEST_CASE("br285: a limit of the charge air or a derating without the keys that go with it leaves the circuit undefined") {
	// ChargeAirLimit without ChargeAirReset would latch the alarm for good; DeratePer100m without DerateAlt or DerateTemp
	// would take power from a height of 0 m or in air over 0 deg C
	test::scratch_folder const folder{"br285_keys"};
	struct incomplete {
		std::string_view without;
		std::string_view logged;
	};
	constexpr std::array<incomplete, 3> files{{
	    {" ChargeAirReset=76", "ChargeAirReset of TraxxDrive: with ChargeAirLimit"},
	    {" DerateTemp=30", "DerateTemp of TraxxDrive: with DeratePer100m"},
	    {" DerateAlt=1200", "DerateAlt of TraxxDrive: with DeratePer100m"},
	}};
	for (auto const &[without, logged] : files) {
		INFO(without);
		test::log_capture const log;
		vehicle loco{definition::source(br285_changed(folder, {{std::string{without}, ""}})), 0.0, "br285", 1};
		CHECK_FALSE(circuit_of(loco).IsDefined());
		CHECK(test::Logged(log, logged));
	}
	SUBCASE("without DeratePer100m the others aren't needed, and with it the whole power everywhere") {
		vehicle loco{definition::source(br285_changed(folder, {{" DerateAlt=1200 DerateTemp=30 DerateSlope=80 DeratePer100m=0.01", ""}})), 0.0, "br285", 1};
		CHECK(circuit_of(loco).IsDefined());
		CHECK(circuit_of(loco).Controller().config.derating.Share(50.0, 3000.0) == 1.0);
	}
	SUBCASE("DerateTemp of 0 deg C or under is a value given, not a key missing") {
		for (auto const *const given : {"0", "-10"}) {
			INFO(given);
			test::log_capture const log;
			vehicle loco{definition::source(br285_changed(folder, {{" DerateTemp=30", std::format(" DerateTemp={}", given)}})), 0.0, "br285", 1};
			REQUIRE(circuit_of(loco).IsDefined());
			CHECK_FALSE(test::Logged(log, "DerateTemp of TraxxDrive"));
			auto const &derating{circuit_of(loco).Controller().config.derating};
			auto const from{std::stod(given)};
			CHECK(derating.config.fullTemperature == from);
			// the whole power up to 1200 m in air no warmer; 80 m less for each degree over it, 1 % for each 100 m
			CHECK(derating.Share(from, 1200.0) == 1.0);
			CHECK(derating.Share(from + 10.0, 1200.0) == doctest::Approx(0.92));
		}
	}
}

TEST_CASE("br285: cooling at +40 deg C full power") {
	// A: at full power in air of 40 deg C the NT water no warmer than 53 deg C, the charge air under 81 deg C, the HT
	// water under its warning of 97 deg C; the reference model after 30 min at 60 km/h: 53.0, 78.0, 94.95 deg C. the
	// cooling started as the reference model's, HT 60 and NT 45 deg C. the compressor stands (rig holds the main
	// reservoir full), as the reference model never counts it: its 26.1 kW on the DC link are not in this test
	air_temperature const air{40.f};
	rolling run;
	auto &loco{run.loco};
	test::br285::set_cooling(loco, 60.0, 45.0, 45.0);
	full_effort(run.driven);
	auto hottest{0.0};
	auto warmestCharge{0.0};
	auto warmestNT{0.0};
	test::HoldSpeed(run.driven, 60.0, 1800.0, [&loco, &hottest, &warmestCharge, &warmestNT](double) {
		auto const &cooling{test::br285::cooling_of(loco)};
		hottest = std::max(hottest, cooling.EngineWater());
		warmestCharge = std::max(warmestCharge, cooling.ChargeAir());
		warmestNT = std::max(warmestNT, cooling.OilWater());
	});
	auto const &cooling{test::br285::cooling_of(loco)};
	MESSAGE(std::format("40 deg C after 30 min: HT {:.2f} (at most {:.2f}), NT {:.2f} (at most {:.2f}), charge air {:.2f} (at most {:.2f}), oil {:.2f} deg C; the fan {:.2f} kW; {:.1f} rpm, {:.2f} kW at the shaft, {:.2f} kN",
	                    cooling.EngineWater(), hottest, cooling.OilWater(), warmestNT, cooling.ChargeAir(), warmestCharge, cooling.Oil(), cooling.FanPower() / 1000.0, run.rpm(),
	                    run.circuit().ShaftPower() / 1000.0, run.force()));
	CHECK(cooling.OilWater() <= 53.0);
	CHECK(warmestNT <= 53.0);
	CHECK(warmestCharge < 81.0);
	CHECK(hottest < 97.0);
	// nothing took power away
	CHECK_FALSE(run.control().IsChargeAirAlarm());
	CHECK_FALSE(loco->LoadShed());
	CHECK(run.control().PowerShare() == 1.0);
	CHECK(run.force() == doctest::Approx(2042.8 * 3.6 / 60.0).epsilon(0.01));
	// the oil of the engine within its 60 to 95 deg C before the engine (MTU's operating instructions of the
	// 16V 4000 R43, MS15042/00E, the R43L's the same; they give no warning or alarm of the oil's temperature)
	CHECK(cooling.Oil() > 60.0);
	CHECK(cooling.Oil() < 95.0);
}

TEST_CASE("br285: cooling at +40 deg C full power with the compressor running") {
	// the case of T13 the reference model doesn't run: the compressor working all the 30 min (the main reservoir held
	// under the 8.5 bar its governor cuts it in at, so it never cuts out), its 26.1 kW taken from the DC link (A). the
	// engine is at its full power either way; the force at the rims gives way to the compressor, the heat of the engine
	// stays that of its full power
	air_temperature const air{40.f};
	rolling run;
	auto &loco{run.loco};
	loco.hold_main_reservoir(8.4);
	test::br285::set_cooling(loco, 60.0, 45.0, 45.0);
	full_effort(run.driven);
	auto hottest{0.0};
	auto warmestCharge{0.0};
	auto warmestNT{0.0};
	auto running{true};
	// an hour: the engine, with its block in the heat of its water, is still warming at 30 min, its fan short of
	// what it takes at the steady state, which the force below is of
	test::HoldSpeed(run.driven, 60.0, 3600.0, [&loco, &hottest, &warmestCharge, &warmestNT, &running](double const Time) {
		auto const &cooling{test::br285::cooling_of(loco)};
		hottest = std::max(hottest, cooling.EngineWater());
		warmestCharge = std::max(warmestCharge, cooling.ChargeAir());
		warmestNT = std::max(warmestNT, cooling.OilWater());
		running = running && (Time < 5.0 || loco->air.compressor.IsRunning());
	});
	auto const &cooling{test::br285::cooling_of(loco)};
	MESSAGE(std::format("40 deg C after 60 min, the compressor running: HT {:.2f} (at most {:.2f}), NT {:.2f} (at most {:.2f}), charge air {:.2f} (at most {:.2f}), oil {:.2f} deg C; the fan {:.2f} kW; {:.1f} rpm, {:.2f} kW at the shaft, {:.2f} kN",
	                    cooling.EngineWater(), hottest, cooling.OilWater(), warmestNT, cooling.ChargeAir(), warmestCharge, cooling.Oil(), cooling.FanPower() / 1000.0, run.rpm(),
	                    run.circuit().ShaftPower() / 1000.0, run.force()));
	CHECK(running);
	CHECK(cooling.OilWater() <= 53.0);
	CHECK(warmestNT <= 53.0);
	CHECK(warmestCharge < 81.0);
	CHECK(hottest < 97.0);
	CHECK_FALSE(run.control().IsChargeAirAlarm());
	CHECK_FALSE(loco->LoadShed());
	CHECK(run.control().PowerShare() == 1.0);
	// the 26.1 kW of the compressor are taken once, from the DC link behind the generator: through the converters, the
	// motors and the gear (0.985 * 0.940057 * 0.98) they are 23.68 kW, 1.42 kN at 60 km/h, no longer at the rims of the
	// file's Pwheel 2042.836 kW. measured 121.25 kN (without the compressor 122.57), with the fan at 52.63 kW: the fan
	// is taken from the shaft too, and each kW less of it is 0.057 kN more (121.13 kN with the fan of the engine without
	// its losses to the engine room and its oil apart from the block, 121.22 kN with the losses at 20 W/K, 121.33 kN
	// without the oil to the block). 0.15 % (0.18 kN) still tells this apart from the draw counted twice (1.42 kN more)
	// or not at all (1.42 kN less), no longer from the draw taken at the shaft (0.04 kN)
	constexpr double chain{0.985 * 0.940057 * 0.98};
	CHECK(run.force() == doctest::Approx((2042.836 - 26.1 * chain) * 3.6 / 60.0).epsilon(0.0015));
}

TEST_CASE("br285: charge air alarm and forced idle") {
	// A: the charge air over 81 deg C leaves the engine 0.8 of its power, Z: until it is under 76 deg C; the HT water at
	// 99 deg C idles the engine, Z: until it is under 95 deg C. the reference model at 60 km/h in air of 20 deg C: the NT
	// water held at 60 deg C gives 98.584 kN at 1600 rpm (1935 kW at the shaft), the HT water at 99.5 deg C no force at
	// 600 rpm
	air_temperature const air{20.f};
	SUBCASE("the charge air") {
		rolling run;
		auto &loco{run.loco};
		full_effort(run.driven);
		test::HoldSpeed(run.driven, 60.0, 40.0);
		REQUIRE(run.control().PowerShare() == 1.0);
		auto nt{60.0};
		auto const held{[&loco, &nt](double) { test::br285::set_cooling(loco, test::br285::cooling_of(loco).EngineWater(), test::br285::cooling_of(loco).Oil(), nt); }};
		held(0.0);
		test::HoldSpeed(run.driven, 60.0, 60.0, held);
		MESSAGE(std::format("NT at 60 deg C: the charge air {:.2f} deg C, the share {:.3f}, {:.3f} kN, {:.1f} rpm, {:.1f} kW at the shaft, the fan {:.2f} kW", test::br285::cooling_of(loco).ChargeAir(),
		                    run.control().PowerShare(), run.force(), run.rpm(), run.circuit().ShaftPower() / 1000.0, test::br285::cooling_of(loco).FanPower() / 1000.0));
		CHECK(run.control().IsChargeAirAlarm());
		CHECK(run.control().PowerShare() == 0.8);
		CHECK(run.circuit().TargetRevolutions() == doctest::Approx(1600.0));
		CHECK(run.rpm() == doctest::Approx(1600.0).epsilon(0.01));
		CHECK(run.circuit().ShaftPower() / 1000.0 == doctest::Approx(1935.0).epsilon(0.005));
		CHECK(run.force() == doctest::Approx(98.584).epsilon(0.01));
		// the alarm holds between 76 and 81 deg C of the charge air (the reference model: 80.12 deg C at 0.8 of the power
		// with the NT water at 60 deg C)
		CHECK(test::br285::cooling_of(loco).ChargeAir() == doctest::Approx(80.12).epsilon(0.005));
		nt = 57.0;
		test::HoldSpeed(run.driven, 60.0, 5.0, held);
		CHECK(test::br285::cooling_of(loco).ChargeAir() > 76.0);
		CHECK(run.control().IsChargeAirAlarm());
		nt = 50.0;
		test::HoldSpeed(run.driven, 60.0, 30.0, held);
		CHECK(test::br285::cooling_of(loco).ChargeAir() < 76.0);
		CHECK_FALSE(run.control().IsChargeAirAlarm());
		CHECK(run.control().PowerShare() == 1.0);
		CHECK(run.force() == doctest::Approx(2042.8 * 3.6 / 60.0).epsilon(0.01));
		SUBCASE("it goes through the numbers of a snapshot") {
			nt = 60.0;
			test::HoldSpeed(run.driven, 60.0, 10.0, held);
			auto const numbers{run.circuit().SaveNumbers()};
			REQUIRE(numbers.size() == physics::br285::MainCircuit::snapshotNumbers);
			CHECK(numbers[12] == 1.0);
			auto restored{run.circuit().Clone()};
			REQUIRE(restored->NumbersOf(numbers).whole);
			restored->RestoreNumbers(numbers);
			CHECK(restored->SaveNumbers() == numbers);
			auto wrong{numbers};
			wrong[12] = 0.5;
			CHECK(restored->NumbersOf(wrong).count == 0);
		}
	}
	SUBCASE("the HT water idles the engine") {
		rolling run;
		auto &loco{run.loco};
		full_effort(run.driven);
		test::HoldSpeed(run.driven, 60.0, 40.0);
		auto ht{99.5};
		auto const held{[&loco, &ht](double) { test::br285::set_cooling(loco, ht, test::br285::cooling_of(loco).Oil(), test::br285::cooling_of(loco).OilWater()); }};
		held(0.0);
		auto greatest{-1.0e9};
		test::HoldSpeed(run.driven, 60.0, 60.0, [&held, &greatest, &run](double const time) {
			held(time);
			if (time > 5.0) {
				greatest = std::max(greatest, run.force());
			}
		});
		MESSAGE(std::format("HT at 99.5 deg C: the share {:.3f}, greatest force after 5 s {:.3f} kN, {:.1f} rpm, {:.2f} kW at the shaft", run.control().PowerShare(), greatest, run.rpm(),
		                    run.circuit().ShaftPower() / 1000.0));
		CHECK(loco->LoadShed());
		CHECK(run.control().PowerShare() == 0.0);
		CHECK(greatest <= 0.0);
		CHECK(run.circuit().TargetRevolutions() == doctest::Approx(600.0));
		CHECK(run.rpm() == doctest::Approx(600.0).epsilon(0.01));
		// held until the water is under 95 deg C
		ht = 95.5;
		test::HoldSpeed(run.driven, 60.0, 5.0, held);
		CHECK(loco->LoadShed());
		CHECK(run.force() <= 0.0);
		ht = 94.5;
		test::HoldSpeed(run.driven, 60.0, 40.0, held);
		CHECK_FALSE(loco->LoadShed());
		CHECK(run.control().PowerShare() == 1.0);
		CHECK(run.force() == doctest::Approx(2042.8 * 3.6 / 60.0).epsilon(0.01));
	}
	SUBCASE("the HT water idles the engine without the dynamic brake going") {
		rolling run;
		auto &loco{run.loco};
		test::br285::set_cooling(loco, 99.5, test::br285::cooling_of(loco).Oil(), test::br285::cooling_of(loco).OilWater());
		full_brake(run.driven);
		test::HoldSpeed(run.driven, 60.0, 10.0, [&loco](double) { test::br285::set_cooling(loco, 99.5, test::br285::cooling_of(loco).Oil(), test::br285::cooling_of(loco).OilWater()); });
		CHECK(loco->LoadShed());
		CHECK(-run.force() == doctest::Approx(96.0).epsilon(0.01));
	}
}

TEST_CASE("br285: the charge air alarm held between its limits goes through a snapshot of the vehicle") {
	// the alarm latched with the charge air between ChargeAirReset and ChargeAirLimit (76 and 81 deg C): a vehicle
	// restored from the snapshot keeps it, which it can only if it gets the charge air back with it, as its circuit
	// steps before its cooling does
	air_temperature const air{20.f};
	rolling first;
	full_effort(first.driven);
	test::HoldSpeed(first.driven, 60.0, 40.0);
	auto nt{60.0};
	auto const holding{[&nt](vehicle &Loco) {
		return [&Loco, &nt](double) { test::br285::set_cooling(Loco, test::br285::cooling_of(Loco).EngineWater(), test::br285::cooling_of(Loco).Oil(), nt); };
	}};
	test::HoldSpeed(first.driven, 60.0, 30.0, holding(first.loco));
	REQUIRE(first.control().IsChargeAirAlarm());
	nt = 57.0;
	test::HoldSpeed(first.driven, 60.0, 5.0, holding(first.loco));
	REQUIRE(first.control().IsChargeAirAlarm());
	auto const chargeAir{test::br285::cooling_of(first.loco).ChargeAir()};
	REQUIRE(chargeAir > 76.0);
	REQUIRE(chargeAir < 81.0);
	auto const saved{test::SnapshotOf(first.loco.physics())};

	rolling second;
	full_effort(second.driven);
	REQUIRE_FALSE(second.control().IsChargeAirAlarm());
	simulation::snapshot::apply_mover(second.loco.physics(), saved);
	CHECK(test::br285::cooling_of(second.loco).ChargeAir() == doctest::Approx(chargeAir));
	CHECK(test::br285::cooling_of(second.loco).OilWater() == doctest::Approx(57.0));
	test::HoldSpeed(second.driven, 60.0, test::heldStep, holding(second.loco));
	CHECK(second.control().IsChargeAirAlarm());
	CHECK(second.control().PowerShare() == 0.8);
	// and runs on as the one it was taken of
	test::HoldSpeed(first.driven, 60.0, 10.0, holding(first.loco));
	test::HoldSpeed(second.driven, 60.0, 10.0 - test::heldStep, holding(second.loco));
	MESSAGE(std::format("the charge air {:.2f} deg C saved; after 10 s: {:.3f} kN and {:.3f} kN restored", chargeAir, first.force(), second.force()));
	CHECK(second.control().IsChargeAirAlarm());
	CHECK(second.force() == doctest::Approx(first.force()).epsilon(0.005));
	static_cast<void>(simulation::snapshot::take_refusals());
}

TEST_CASE("br285: placed with no temperature, the engine stays warm standing") {
	// the scenery gives no temperature: the water, the oil and the metal of the engine start at the 50 deg C of the heat
	// model, and half an hour standing with the engine off doesn't bring the water under the 40 deg C of a cold engine
	air_temperature const air{20.f};
	vehicle loco{definition::source(br285_fiz), 0.0, "br285", 1};
	auto const driven{test::driving(loco)};
	auto const &cooling{test::br285::cooling_of(loco)};
	CHECK(cooling.EngineWater() == doctest::Approx(50.0));
	CHECK(cooling.Block() == doctest::Approx(cooling.EngineWater()));
	driven.run(1800.0, test::heldTrack);
	CHECK(loco->enrot == 0.0);
	CHECK(cooling.EngineWater() > 45.0);
	CHECK(cooling.Block() > 45.0);
	MESSAGE(std::format("after 30 min standing at 20 deg C: the water {:.1f}, the metal {:.1f}, the oil {:.1f} deg C", cooling.EngineWater(), cooling.Block(), cooling.Oil()));
}

TEST_CASE("br285: the engine started cold") {
	// A (the operating manual of the BR 285, 7.10, 9.15): the engine starts from 25 deg C of its water, under 40 deg C
	// held to 800 rpm; colder, down to 7 deg C, only by the emergency start, the start held 5 s
	auto const held_start{[](vehicle &Loco, test::driven const &Driven) {
		// the line breaker's control held: the cab asks for the start at each of its steps
		for (int i = 0; i < 70; ++i) {
			Loco->MainSwitch(true);
			Driven.run(0.1, test::heldTrack);
		}
		Driven.run(20.0, test::heldTrack);
	}};
	SUBCASE("at 20 deg C refused, held 5 s it starts") {
		air_temperature const air{20.f};
		vehicle loco{definition::source(br285_fiz), 0.0, "br285", 1};
		auto const driven{test::driving(loco)};
		test::br285::set_cooling(loco, 20.0, 20.0, 20.0);
		CHECK_FALSE(test::start_up(driven, test::heldTrack, 30.0));
		CHECK(loco->enrot == 0.0);
		held_start(loco, driven);
		CHECK(loco->enrot > 0.0);
	}
	SUBCASE("at 30 deg C, held to the revolutions of a cold engine") {
		air_temperature const air{20.f};
		vehicle loco{definition::source(br285_fiz), 0.0, "br285", 1};
		auto const driven{test::driving(loco)};
		test::br285::set_cooling(loco, 30.0, 30.0, 30.0);
		REQUIRE(test::start_up(driven, test::heldTrack, 60.0));
		CHECK(loco->enrot > 0.0);
		CHECK(circuit_of(loco).Controller().IsEngineCold());
	}
	SUBCASE("at 5 deg C not even held") {
		air_temperature const air{5.f};
		vehicle loco{definition::source(br285_fiz), 0.0, "br285", 1};
		auto const driven{test::driving(loco)};
		test::br285::set_cooling(loco, 5.0, 5.0, 5.0);
		CHECK_FALSE(test::start_up(driven, test::heldTrack, 10.0));
		held_start(loco, driven);
		CHECK(loco->enrot == 0.0);
	}
	SUBCASE("at 10 deg C held 5 s it starts, as a cold engine") {
		air_temperature const air{10.f};
		vehicle loco{definition::source(br285_fiz), 0.0, "br285", 1};
		auto const driven{test::driving(loco)};
		test::br285::set_cooling(loco, 10.0, 10.0, 10.0);
		CHECK_FALSE(test::start_up(driven, test::heldTrack, 10.0));
		held_start(loco, driven);
		CHECK(loco->enrot > 0.0);
	}
}

TEST_CASE("br285: the Webasto warms the standing engine") {
	// A (S1 3.3.7, 6-1): with a circulation pump of its own, between its switching points, Z 40 and 45 deg C; Z 35 kW.
	// A (S1 6-1): the water warms by about 10 deg C in 10 min, up to over 40 deg C, which the start needs; the metal of
	// the engine (BlockCapacity) and its oil warm behind it. the heat to the air goes by the air of the scenery. the
	// steps of 0.1 s, as in the case below
	std::string measured;
	for (auto const [ambient, least, most] : {std::tuple{10.0, 20.0, 40.0}, std::tuple{-20.0, 45.0, 80.0}}) {
		CAPTURE(ambient);
		air_temperature const air{static_cast<float>(ambient)};
		vehicle loco{definition::source(br285_fiz), 0.0, "br285", 1};
		test::br285::set_cooling(loco, ambient, ambient, ambient);
		loco->BatterySwitch(true);
		loco->WaterHeaterBreakerSwitch(true);
		loco->WaterHeaterSwitch(true);
		REQUIRE_FALSE(loco->WaterPump.is_active);
		auto seconds{0.0};
		while (test::br285::cooling_of(loco).EngineWater() < 40.0 && seconds < 3.0 * 3600.0) {
			loco.run(10.0, test::heldTrack, 0.1);
			seconds += 10.0;
		}
		CHECK_FALSE(loco->WaterHeater.is_damaged);
		// about 1 K a minute, within a third
		CHECK(seconds / 60.0 >= least);
		CHECK(seconds / 60.0 <= most);
		measured += std::format("from {:.0f} deg C the water at 40 deg C after {:.0f} min ({:.2f} K/min), the metal {:.1f}, the oil {:.1f} deg C; ", ambient, seconds / 60.0,
		                        (40.0 - ambient) / (seconds / 60.0), test::br285::cooling_of(loco).Block(), test::br285::cooling_of(loco).Oil());
		// then held between 40 and 45 deg C for two hours, the metal and the oil warming
		auto lowest{100.0};
		auto highest{0.0};
		for (int i = 0; i < 720; ++i) {
			loco.run(10.0, test::heldTrack, 0.1);
			lowest = std::min(lowest, test::br285::cooling_of(loco).EngineWater());
			highest = std::max(highest, test::br285::cooling_of(loco).EngineWater());
		}
		CHECK(lowest > 38.0);
		CHECK(highest < 46.0);
		CHECK(test::br285::cooling_of(loco).Block() > ambient + 10.0);
		CHECK(test::br285::cooling_of(loco).Oil() > ambient + 5.0);
		measured += std::format("2 h on: the metal {:.1f}, the oil {:.1f} deg C. ", test::br285::cooling_of(loco).Block(), test::br285::cooling_of(loco).Oil());
	}
	MESSAGE(measured);
}

TEST_CASE("br285: the standing engine cools by the air") {
	// the water of the engine standing from 80 deg C after 1, 3 and 6 h (at -20 deg C what the model gave when this was
	// written, kept so that it doesn't change unnoticed); the steps of 0.1 s, the heat model being stable
	// well past them
	std::string measured;
	for (auto const [ambient, after1, after3, after6] : {std::tuple{0.0, 75.2, 59.0, 39.6}, std::tuple{-20.0, 74.0, 53.7, 29.5}}) {
		CAPTURE(ambient);
		air_temperature const air{static_cast<float>(ambient)};
		vehicle loco{definition::source(br285_fiz), 0.0, "br285", 1};
		test::br285::set_cooling(loco, 80.0, 80.0, 50.0);
		measured += std::format("at {:.0f} deg C:", ambient);
		auto const water{[&loco]() { return test::br285::cooling_of(loco).EngineWater(); }};
		loco.run(3600.0, test::heldTrack, 0.1);
		CHECK(water() == doctest::Approx(after1).epsilon(0.01));
		measured += std::format(" 1 h {:.1f}", water());
		loco.run(2.0 * 3600.0, test::heldTrack, 0.1);
		CHECK(water() == doctest::Approx(after3).epsilon(0.01));
		measured += std::format(" 3 h {:.1f}", water());
		loco.run(3.0 * 3600.0, test::heldTrack, 0.1);
		CHECK(water() == doctest::Approx(after6).epsilon(0.01));
		measured += std::format(" 6 h {:.1f}; ", water());
	}
	MESSAGE(measured);
}

TEST_CASE("br285: the second circuit of the cooling by its own water, and the charge air") {
	// the part by itself: OilThermostat=Water puts the shutters and the fan of the second circuit on its water, and
	// ChargeAirRise gives the charge air over it by the share of the rated power; without them the oil goes as before
	auto const step{[](physics::br285::EngineCooling &Cooling, double const Shaft) {
		Cooling.Update({.fuel = 0.1, .shaftPower = Shaft, .engineRpm = 1800.0, .ambient = 20.0, .dt = 0.01, .ratedShaftPower = 2400.0e3});
	}};
	physics::br285::EngineCooling oilKept;
	oilKept.config.ratedRpm = 1800.0;
	oilKept.config.oilShutterTemperature = 48.0;
	oilKept.config.oilFanFullTemperature = 53.0;
	auto byWater{oilKept};
	byWater.config.oilWaterThermostat = true;
	byWater.config.chargeAirRise = 25.0;
	// the oil warm, the water of its circuit cold: the thermostat on the oil opens, the one on the water doesn't
	for (auto *cooling : {&oilKept, &byWater}) {
		cooling->Set(20.0);
		auto state{cooling->Save()};
		state.oil = 60.0;
		state.oilWater = 40.0;
		cooling->Restore(state);
	}
	step(oilKept, 1200.0e3);
	step(byWater, 1200.0e3);
	CHECK(oilKept.OilShutters());
	CHECK_FALSE(byWater.OilShutters());
	CHECK(oilKept.ChargeAir() == doctest::Approx(oilKept.OilWater()));
	CHECK(byWater.ChargeAir() == doctest::Approx(byWater.OilWater() + 12.5));
	// the water of the circuit over its temperature opens it whatever the oil
	auto state{byWater.Save()};
	state.oil = 30.0;
	state.oilWater = 50.0;
	byWater.Restore(state);
	step(byWater, 0.0);
	CHECK(byWater.OilShutters());
	CHECK(byWater.ChargeAir() == doctest::Approx(byWater.OilWater()));
}

TEST_CASE("br285: the protections of the engine act for the BR 285 alone among the circuits without an emergency excitation") {
	vehicle br285{definition::source(br285_fiz), 0.0, "br285", 1};
	CHECK(br285->HasEngineGuard());
	CHECK_FALSE(br285->HasEmergencyExcitation());
	vehicle sp32{definition::source("docs/sp32_v1/sp32.fiz"), 0.0, "sp32", 1};
	REQUIRE(sp32->DieselCircuit() != nullptr);
	CHECK_FALSE(sp32->HasEngineGuard());
	SUBCASE("without LoadSheddingWaterTemperature the water never idles the BR 285") {
		test::scratch_folder const folder{"br285_guard"};
		air_temperature const air{20.f};
		rolling run{br285_changed(folder, {{" LoadSheddingWaterTemperature=99 LoadSheddingHysteresis=4", ""}})};
		auto &loco{run.loco};
		full_effort(run.driven);
		test::HoldSpeed(run.driven, 60.0, 40.0, [&loco](double) { test::br285::set_cooling(loco, 99.5, test::br285::cooling_of(loco).Oil(), test::br285::cooling_of(loco).OilWater()); });
		CHECK_FALSE(loco->LoadShed());
		CHECK(run.force() > 100.0);
	}
}

TEST_CASE("br285: the engine at full power stays at its revolutions for 20 minutes") {
	// the circuit moves its target a little with each step (the fan of the cooling, the power of the force); the ramp of
	// the revolutions set, 4.5 rpm a step of 0.01 s, used to go a whole step under the target coming down to it, and the
	// next step took that back: the engine swung between 1773.4 and 1768.9 rpm for minutes
	air_temperature const air{20.f};
	rolling run;
	full_effort(run.driven);
	test::HoldSpeed(run.driven, 80.0, 120.0);
	auto lowest{run.rpm()};
	auto highest{run.rpm()};
	auto furthestSet{0.0};
	test::HoldSpeed(run.driven, 80.0, 1080.0, [&run, &lowest, &highest, &furthestSet](double) {
		lowest = std::min(lowest, run.rpm());
		highest = std::max(highest, run.rpm());
		furthestSet = std::max(furthestSet, std::abs(60.0 * run.loco->Governor().SetRevolutions() - run.circuit().TargetRevolutions()));
	});
	MESSAGE(std::format("full power at 80 km/h from 2 to 20 min: {:.3f} to {:.3f} rpm, the revolutions set at most {:.4f} rpm off the target", lowest, highest, furthestSet));
	CHECK(highest - lowest <= 1.0);
	CHECK(furthestSet < 0.01);
}

