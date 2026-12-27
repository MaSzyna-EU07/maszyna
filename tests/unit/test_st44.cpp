#include "stdafx.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <format>
#include <functional>
#include <span>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "consist.h"
#include "doctest.h"
#include "drive.h"
#include "logcapture.h"
#include "scratch.h"

#include "physics/components/dieselcooling.h"
#include "physics/components/maincircuit.h"
#include "physics/components/shuntresistancerelay.h"
#include "physics/components/st44/maincircuit.h"
#include "simulation/simulationsnapshotmover.h"
#include "utilities/Globals.h"

// the ST44 (M62) with the 14D40 engine as its book gives it (E. Domański, Z. Ożóg, "Lokomotywy spalinowe serii ST44", WKiŁ
// 1984): docs/st44_v2/st44.fiz.inc, the file proposed for dynamic/pkp/st44_v2, read by the parser of the game. the reference
// values are the book's (fig. 1-2, table 11-2, p. 330) and those of the physics model the file comes from (docs/st44-physics.md)

using test::definition;
using test::vehicle;

namespace {

struct no_st44_circuit : std::logic_error {
	no_st44_circuit() : std::logic_error("the vehicle has no main circuit of the ST44") {}
};

test::track const level{0.15, 0.0};
constexpr double step_time{0.01};
char const *const st44_file{"docs/st44_v2/st44.fiz.inc"};

// the ST44's main circuit of the vehicle (physics/components/st44/maincircuit.h)
physics::st44::MainCircuit const &circuit_of(physics::Vehicle const &Mover) {
	auto const *circuit{dynamic_cast<physics::st44::MainCircuit const *>(Mover.DieselCircuit())};
	if (circuit == nullptr) {
		throw no_st44_circuit{};
	}
	return *circuit;
}

// for a test: the ST44's main circuit set otherwise
physics::st44::MainCircuit &circuit_for_test(physics::Vehicle &Mover) {
	auto *circuit{dynamic_cast<physics::st44::MainCircuit *>(Mover.DieselCircuitForTest())};
	if (circuit == nullptr) {
		throw no_st44_circuit{};
	}
	return *circuit;
}

// the vehicle's speed held, as on a roller rig, the vigilance acknowledged once a second
void hold_speed(test::driven const &Driven, double const Speed, double const Seconds, std::function<void()> const &Each = {}) {
	auto const steps{static_cast<int>(std::lround(Seconds / step_time))};
	auto const steps_a_second{static_cast<int>(std::lround(1.0 / step_time))};
	for (int i = 0; i < steps; ++i) {
		if (i % steps_a_second == 0 && Driven.cab.SecuritySystem.is_blinking()) {
			Driven.cab.SecuritySystemReset();
		}
		Driven.controlling.SetSpeedForTest(Speed);
		Driven.run(step_time, level);
		if (Each) {
			Each();
		}
	}
}

// started up, the brakes released, the direction forward
void get_going(test::driven const &Driven) {
	REQUIRE(test::start_up(Driven, level));
	test::release_brakes(Driven.cab);
	for (int i = 0; i < 3 && Driven.controlling.DirActive <= 0; ++i) {
		Driven.controlling.DirectionForward();
	}
	test::drive(Driven, level, 20.0);
}

// the master controller up a notch a second to the position, the speed held
void notch_up_held(test::driven const &Driven, double const Speed, int const Position) {
	auto &loco{Driven.controlling};
	for (int i = 0; i < 60 && loco.MainCtrlPowerPos() < Position; ++i) {
		loco.IncMainCtrl(1);
		hold_speed(Driven, Speed, 1.0);
	}
}

} // namespace

TEST_CASE("st44: the file reads, with every part of the new physics") {
	vehicle loco{definition::source(st44_file), 0.0, "st44", 1};
	CHECK(loco->EngineType == TEngineType::DieselElectric);
	CHECK(loco->MainCtrlPosNo == 15);
	CHECK(loco->DElist[15].RPM == doctest::Approx(750.0));
	CHECK(loco->DElist[1].RPM == doctest::Approx(400.0));
	CHECK(circuit_of(loco.physics()).Excitation().config.enabled);
	CHECK(circuit_of(loco.physics()).MotorCircuit().config.enabled);
	CHECK(loco->ShuntResistance().Enabled());
	CHECK(loco->Cooling().config.enabled);
	CHECK(loco->Governor().config.enabled);
	CHECK(loco->Wheelsets().config.enabled);
	CHECK(circuit_of(loco.physics()).Excitation().config.lowSettings[2] == doctest::Approx(224.0));
	CHECK(circuit_of(loco.physics()).SetPower(15, false) == doctest::Approx(1455.2));
	CHECK(loco->HasEmergencyExcitation());
}

TEST_CASE("st44 excitation: held steady, the selective node gives the three pieces of the characteristic") {
	physics::st44::SelectiveExcitation excitation;
	excitation.config.enabled = true;
	auto const s{excitation.Setting(15, 750.0, 750.0, 1.0)};
	CHECK(s == doctest::Approx(574.2).epsilon(0.002));
	// with the core of ID all in the setting is that of the selective characteristic without the regulating winding: 470 V
	CHECK(excitation.Setting(15, 750.0, 750.0, 0.0) == doctest::Approx(470.0).epsilon(0.01));
	// the first positions go with the speed of the engine alone
	excitation.config.lowSettings[1] = 147.5;
	CHECK(excitation.Setting(1, 380.0, 400.0, 0.0) == doctest::Approx(147.5 * 380.0 / 400.0));
}

TEST_CASE("st44 circuit: a branch of each motor, the slipping one taking less current, the bridge relay picking up") {
	physics::st44::TractionCircuit circuit;
	circuit.config.enabled = true;
	circuit.config.slipRelay.voltage = 2.7;
	auto const closed{std::to_array<bool>({true, true, true, true, true, true})};
	// 20 km/h on wheels of 1.05 m through 68:15; the first wheelset slipping 35 % faster
	auto const base{20.0 / 3.6 / 0.525 * 68.0 / 15.0};
	auto const omega{std::to_array<double>({1.35 * base, base, base, base, base, base})};
	for (int i = 0; i < 300; ++i) {
		circuit.Update({.emf = 340.0, .closed = closed, .omega = omega, .stage = 0, .ambient = 20.0, .dt = 0.01});
	}
	auto const currents{circuit.Currents()};
	MESSAGE("currents ", currents[0], " and ", currents[1], " A, generator ", circuit.Voltage(), " V");
	CHECK(currents[0] < 0.8 * currents[1]);
	CHECK(circuit.IsSlipping());
}

TEST_CASE("st44 circuit: on five motors the slip relay of the pair with the sixth left out doesn't pick up") {
	physics::st44::TractionCircuit circuit;
	circuit.config.enabled = true;
	circuit.config.slipRelay.voltage = 2.7;
	auto const closed{std::to_array<bool>({true, true, true, true, true, false})};
	// 20 km/h on wheels of 1.05 m through 68:15, no wheelset slipping
	auto const base{20.0 / 3.6 / 0.525 * 68.0 / 15.0};
	std::array<double, 6> omega{};
	omega.fill(base);
	for (int i = 0; i < 300; ++i) {
		circuit.Update({.emf = 340.0, .closed = closed, .omega = omega, .stage = 0, .ambient = 20.0, .dt = 0.01});
	}
	auto const currents{circuit.Currents()};
	MESSAGE("currents ", currents[4], " and ", currents[5], " A");
	REQUIRE(currents[4] > 500.0);
	CHECK(currents[5] == 0.0);
	CHECK_FALSE(circuit.IsSlipping());
}

namespace {

// a step of 0.01 s of the circuit at 340 V of the generator
void step_at_340(physics::st44::TractionCircuit &Circuit, std::span<bool const> const Closed, std::span<double const> const Omega) {
	Circuit.Update({.emf = 340.0, .closed = Closed, .omega = Omega, .stage = 0, .ambient = 20.0, .dt = 0.01});
}

} // namespace

TEST_CASE("st44 circuit: a motor run away from the generator is left out of its voltage, which agrees with its current") {
	physics::st44::TractionCircuit circuit;
	circuit.config.enabled = true;
	auto const closed{std::to_array<bool>({true, true, true, true, true, true})};
	auto const base{20.0 / 3.6 / 0.525 * 68.0 / 15.0};
	std::array<double, 6> omega{};
	omega.fill(base);
	for (int i = 0; i < 300; ++i) {
		step_at_340(circuit, closed, omega);
	}
	REQUIRE(circuit.Currents().size() == omega.size());
	REQUIRE(circuit.Currents()[0] > 500.0);
	// the first wheelset spun up five times as fast: its motor's electromotive force over the voltage, its current none
	omega[0] = 5.0 * base;
	step_at_340(circuit, closed, omega);
	CHECK(circuit.Currents()[0] == 0.0);
	auto const resistance{circuit.config.generatorResistance * (235.0 + circuit.GeneratorTemperature()) / (235.0 + 20.0)};
	CHECK(circuit.Voltage() == doctest::Approx(340.0 - circuit.config.generatorBrushDrop - resistance * circuit.Current()).epsilon(0.0005));
}

TEST_CASE("st44 relays: U/I of the generator shunts the field up and back with the delay") {
	physics::ShuntResistanceRelay relays;
	relays.config.pickUp = {0.2116, 0.2509};
	relays.config.dropOut = {0.098, 0.1067};
	auto stage{0};
	// at 35 km/h: 2450 A at 520 V, over the pick-up of the first stage; the second waits for its own
	for (int i = 0; i < 150; ++i) {
		stage = relays.Update({.voltage = 520.0, .current = 2450.0, .stage = stage, .lastStage = 2, .dt = 0.01});
	}
	CHECK(stage == 1);
	for (int i = 0; i < 200; ++i) {
		stage = relays.Update({.voltage = 566.0, .current = 2250.0, .stage = stage, .lastStage = 2, .dt = 0.01});
	}
	CHECK(stage == 2);
	for (int i = 0; i < 200; ++i) {
		stage = relays.Update({.voltage = 350.0, .current = 3500.0, .stage = stage, .lastStage = 2, .dt = 0.01});
	}
	CHECK(stage == 1);
}

TEST_CASE("st44: from a dark cab the starter turns the engine, it fires and idles at 400 rpm") {
	vehicle loco{definition::source(st44_file), 0.0, "st44", 1};
	auto const driven{test::driving(loco)};
	auto &cab{driven.cab};
	cab.BatterySwitch(true);
	cab.CabActivisation();
	cab.FuelPumpSwitch(true);
	cab.OilPumpSwitch(true);
	loco->WaterPumpBreakerSwitch(true);
	loco->WaterPumpSwitch(true);
	test::drive(driven, level, 15.0);
	cab.MainSwitch(true);
	auto peak{0.0};
	// the current 5-8 s into the cranking, as long as it lasts: the book's 400-800 A
	auto cranked{-1.0};
	auto least{1.0e9};
	auto most{0.0};
	auto time{0.0};
	while (time < 40.0 && false == (loco->Governor().IsEngaged() && std::abs(60.0 * loco->enrot - 400.0) < 15.0)) {
		hold_speed(driven, 0.0, 0.1, [&loco, &peak] { peak = std::max(peak, loco->StarterCurrent()); });
		time += 0.1;
		auto const current{loco->StarterCurrent()};
		if (cranked < 0.0 && current > 0.0) {
			cranked = time;
		}
		if (current > 0.0 && time - cranked >= 5.0 && time - cranked <= 8.0) {
			least = std::min(least, current);
			most = std::max(most, current);
		}
	}
	test::drive(driven, level, 15.0);
	MESSAGE("starter peak ", peak, " A, ", least, "-", most, " A 5-8 s into the cranking, idling after ", time, " s at ", 60.0 * loco->enrot, " rpm, battery ",
	        loco->lowVoltage.BatteryVoltage(), " of ", loco->lowVoltage.config.nominalBatteryVoltage, " V");
	CHECK(peak > 1500.0);
	REQUIRE(most > 0.0);
	CHECK(least >= 400.0);
	CHECK(most <= 800.0);
	// docs/st44-physics.md: idling 12.3 s after the start is called for (the book: 12-15 s)
	CHECK(time == doctest::Approx(12.3).epsilon(0.05));
	CHECK(60.0 * loco->enrot == doctest::Approx(400.0).epsilon(0.02));
}

TEST_CASE("st44: a starter that can't turn the engine over gives up after StarterTimeLimit, the start failed") {
	vehicle loco{definition::source(st44_file), 0.0, "st44", 1};
	auto const driven{test::driving(loco)};
	auto &cab{driven.cab};
	cab.BatterySwitch(true);
	cab.CabActivisation();
	cab.FuelPumpSwitch(true);
	cab.OilPumpSwitch(true);
	loco->WaterPumpBreakerSwitch(true);
	loco->WaterPumpSwitch(true);
	test::drive(driven, level, 15.0);
	// an engine seized against what the battery can give through the generator
	loco->EngineGuardForTest().crankingMoment = 20000.0;
	cab.MainSwitch(true);
	hold_speed(driven, 0.0, 5.0);
	REQUIRE(loco->lineBreaker.IsClosed());
	CHECK(loco->StarterCurrent() > 1500.0);
	CHECK(loco->enrot == 0.0);
	hold_speed(driven, 0.0, loco->EngineGuard().starterTimeLimit);
	CHECK_FALSE(loco->lineBreaker.IsClosed());
	CHECK(loco->StarterCurrent() == 0.0);
	CHECK_FALSE(loco->Governor().IsEngaged());
}

namespace {

// the state of the book's measurement: the engine hot with the fan of the radiators at its full (table 11-2), the compressor
// cut out, the windings at the 110 degrees of the book's characteristics (fig. 5-5)
void book_conditions(test::vehicle &Loco) {
	Loco->SetCoolingForTest(86.0, 69.0, 60.0);
	circuit_for_test(Loco.physics()).SetTemperatureForTest(110.0);
	Loco->air.AddAir(std::max(0.0, 8.6 * Loco->air.config.mainReservoirVolume - Loco->air.CompressedVolume()));
}

} // namespace

TEST_CASE("st44: accelerating on position 15 the force follows fig. 1-2 and the field is shunted at the book's speeds") {
	struct point {
		double speed;
		double force; // fig. 1-2 [kN]
	};
	// the engine at its rated 1470 kW less the 14.8 kW of the silencer; the generator then gives table 11-2's 1232 kW
	// within its 2.5 %, and the force is fig. 1-2's within 4 % at an instant (3 % in the mean)
	auto const points{std::to_array<point>({{20.0, 191.5}, {25.0, 164.0}, {30.0, 137.5}, {35.0, 118.2}, {40.0, 103.9}, {45.0, 92.1},
	                                        {50.0, 82.9}, {60.0, 68.9}, {70.0, 58.7}, {80.0, 51.2}, {90.0, 44.4}, {100.0, 38.1}})};
	vehicle loco{definition::source(st44_file), 16.0, "st44", 1};
	auto const driven{test::driving(loco)};
	get_going(driven);
	book_conditions(loco);
	notch_up_held(driven, 16.0, 15);
	auto speed{16.0};
	auto first{0.0};
	auto second{0.0};
	for (auto const &[target, force] : points) {
		while (speed < target) {
			speed = std::min(target, speed + 0.05);
			book_conditions(loco);
			hold_speed(driven, speed, 0.1);
			if (first == 0.0 && loco->ScndCtrlPos() >= 1) {
				first = speed;
			}
			if (second == 0.0 && loco->ScndCtrlPos() >= 2) {
				second = speed;
			}
		}
		for (int i = 0; i < 20; ++i) {
			book_conditions(loco);
			hold_speed(driven, speed, 1.0);
		}
		auto const generator{loco->EngineVoltage * loco->Im / 1000.0};
		INFO(speed, " km/h: ", loco->Ft() / 1000.0, " kN, ", generator, " kW, ", loco->Im, " A, ", loco->EngineVoltage, " V, stage ", loco->ScndCtrlPos());
		CHECK(loco->Ft() / 1000.0 == doctest::Approx(force).epsilon(0.04));
		if (speed <= 90.0) {
			CHECK(generator == doctest::Approx(1232.0).epsilon(0.025));
		}
	}
	// the book: the first stage at 35 km/h, the second at 50-55 km/h; 3 % less power moves them a little later
	INFO("shunting at ", first, " and ", second, " km/h");
	CHECK(first >= 34.0);
	CHECK(first <= 38.0);
	CHECK(second >= 50.0);
	CHECK(second <= 57.0);
}

TEST_CASE("st44: the power of the generator on the positions holds the book's hyperbola") {
	// table 11-2 on the locomotive: positions 8 and 15 at 20 km/h, in the hyperbola of the load regulator
	struct point {
		int position;
		double power;
	};
	for (auto const &[position, power] : {point{8, 670.0}, point{15, 1232.0}}) {
		vehicle loco{definition::source(st44_file), 20.0, "st44", 1};
		auto const driven{test::driving(loco)};
		get_going(driven);
		notch_up_held(driven, 20.0, position);
		hold_speed(driven, 20.0, 40.0);
		auto const generator{loco->EngineVoltage * loco->Im / 1000.0};
		INFO("position ", position, ": ", generator, " kW, ", loco->Im, " A, ", loco->EngineVoltage, " V, the core of ID ", circuit_of(loco.physics()).Excitation().Core());
		// the book's power with the fan of the radiators at its full; running cooler, the generator gets what the fan doesn't take
		CHECK(generator >= 0.95 * power);
		CHECK(generator <= 1.10 * power);
	}
}

TEST_CASE("st44: the pressure switch of the brake pipe takes the excitation under 3.0 bar and gives it back over 4.5") {
	vehicle loco{definition::source(st44_file), 20.0, "st44", 1};
	auto const driven{test::driving(loco)};
	get_going(driven);
	notch_up_held(driven, 20.0, 8);
	hold_speed(driven, 20.0, 10.0);
	REQUIRE(loco->Im > 1000.0);
	loco.hold_brake_pipe(2.9);
	hold_speed(driven, 20.0, 5.0);
	CHECK(loco->protection.PressureSwitchTripped());
	CHECK(loco->lineContactors.IsClosed());
	CHECK(loco->Im < 100.0);
	loco.hold_brake_pipe(4.0);
	hold_speed(driven, 20.0, 5.0);
	CHECK(loco->protection.PressureSwitchTripped());
	loco.hold_brake_pipe(4.6);
	hold_speed(driven, 20.0, 10.0);
	CHECK_FALSE(loco->protection.PressureSwitchTripped());
	CHECK(loco->Im > 1000.0);
}

TEST_CASE("st44: an hour idling burns the book's 25 kg") {
	vehicle loco{definition::source(st44_file), 0.0, "st44", 1};
	auto const driven{test::driving(loco)};
	REQUIRE(test::start_up(driven, level));
	test::drive(driven, level, 120.0);
	MESSAGE("idling: ", loco->diesel.fuelConsumptionActual * 0.85, " kg/h");
	CHECK(loco->diesel.fuelConsumptionActual * 0.85 == doctest::Approx(25.0).epsilon(0.15));
}

TEST_CASE("st44: with a train of 1500 t the relays shunt the field at the book's 35 and 50-55 km/h") {
	test::consist train;
	train.add(definition::source(st44_file), 1);
	for (int i = 0; i < 25; ++i) {
		train.add(definition::load("wagon").set("Param", "M", 60000));
	}
	auto const driven{test::driving(train)};
	get_going(driven);
	auto &loco{driven.controlling};
	auto first{0.0};
	auto second{0.0};
	auto t{0};
	while (t < 900 && second == 0.0) {
		if (loco.MainCtrlPowerPos() < 15 && t % 3 == 0) {
			loco.IncMainCtrl(1);
		}
		++t;
		test::drive(driven, level, 1.0);
		if (first == 0.0 && loco.ScndCtrlPos() >= 1) {
			first = loco.V() * 3.6;
		}
		if (second == 0.0 && loco.ScndCtrlPos() >= 2) {
			second = loco.V() * 3.6;
		}
	}
	MESSAGE("shunting at ", first, " and ", second, " km/h");
	CHECK(first == doctest::Approx(35.0).epsilon(0.10));
	CHECK(second >= 50.0);
	CHECK(second <= 57.0);
}


TEST_CASE("st44 cooling: by hand the switches of the desk work the shutters and the fan, without air they stay shut") {
	vehicle loco{definition::source(st44_file), 0.0, "st44", 1};
	auto const driven{test::driving(loco)};
	REQUIRE(test::start_up(driven, level));
	loco->dizel_HeatSet(40.f);
	REQUIRE(loco->Cooling().config.enabled);
	test::drive(driven, level, 30.0);
	// automatic and cold: shut and still
	CHECK_FALSE(loco->Cooling().EngineShutters());
	CHECK(loco->Cooling().FanRpm() < 1.0);
	loco->CoolingSwitch(physics::Vehicle::CoolingSwitchKind::automatic, false);
	loco->CoolingSwitch(physics::Vehicle::CoolingSwitchKind::waterShutters, true);
	loco->CoolingSwitch(physics::Vehicle::CoolingSwitchKind::fan, true);
	test::drive(driven, level, 30.0);
	MESSAGE("by hand: fan ", loco->Cooling().FanRpm(), " rpm at ", 60.0 * loco->enrot, " rpm of the engine");
	CHECK(loco->Cooling().EngineShutters());
	CHECK_FALSE(loco->Cooling().OilShutters());
	// the fan 1395 rpm at 750 of the engine, idling at 400
	CHECK(loco->Cooling().FanRpm() == doctest::Approx(1395.0 * 400.0 / 750.0).epsilon(0.05));
}


TEST_CASE("st44 cooling: at -10 degrees the engine is too cold to start until its water heater has warmed it") {
	// the air of a winter scenery, put back afterwards
	struct air_temperature {
		float const saved{Global.AirTemperature};
		explicit air_temperature(float const Value) { Global.AirTemperature = Value; }
		~air_temperature() { Global.AirTemperature = saved; }
		air_temperature(air_temperature const &) = delete;
		air_temperature &operator=(air_temperature const &) = delete;
	};
	air_temperature const winter{-10.f};
	vehicle loco{definition::source(st44_file), 0.0, "st44", 1};
	auto const driven{test::driving(loco)};
	loco->dizel_HeatSet(-10.f);
	// the water under WaterMinTemperature and the oil under OilMinTemperature: no start; the heater runs meanwhile
	CHECK_FALSE(test::start_up(driven, level, 30.0));
	CHECK(loco->diesel.heat.PA);
	REQUIRE(loco->WaterHeater.is_active);
	auto time{0.0};
	while (time < 4.0 * 3600.0 && loco->diesel.heat.PA) {
		loco.run(60.0, level, 0.1);
		time += 60.0;
	}
	MESSAGE("warm enough after ", time / 60.0, " min: water ", loco->Cooling().EngineWater(), ", oil ", loco->Cooling().Oil(), " degrees");
	CHECK_FALSE(loco->diesel.heat.PA);
	CHECK(test::start_up(driven, level));
	CHECK(loco->Governor().IsEngaged());
}

TEST_CASE("st44: the thermostatic relays take the load off at 93 degrees of the water and give it back 5 under") {
	vehicle loco{definition::source(st44_file), 0.0, "st44", 1};
	auto const driven{test::driving(loco)};
	REQUIRE(test::start_up(driven, level));
	auto const at{[&loco](double const Water) {
		loco->SetCoolingForTest(Water, 60.0, 50.0);
		loco.run(0.1, level);
		return loco->LoadShed();
	}};
	CHECK_FALSE(at(92.0));
	CHECK(at(93.5));
	// between: as they were, no hunting about the temperature
	CHECK(at(90.0));
	CHECK(at(88.5));
	CHECK_FALSE(at(87.5));
	CHECK_FALSE(at(90.0));
}

TEST_CASE("st44: the safety governor stops the engine over its speed, and it doesn't start again until it has stopped") {
	vehicle loco{definition::source(st44_file), 0.0, "st44", 1};
	auto const driven{test::driving(loco)};
	REQUIRE(test::start_up(driven, level));
	// set under the idling revolutions, it trips at once
	auto &guard{loco->EngineGuardForTest()};
	auto const overspeed{guard.overspeedRpm};
	guard.overspeedRpm = 390.0;
	loco.run(0.5, level);
	CHECK_FALSE(loco->lineBreaker.IsClosed());
	CHECK(loco->EngineOverspeed());
	guard.overspeedRpm = overspeed;
	// still turning: the engine doesn't start
	driven.cab.MainSwitch(true);
	loco.run(2.0, level);
	CHECK(loco->enrot > 0.0);
	CHECK_FALSE(loco->lineBreaker.IsClosed());
	CHECK(loco->EngineOverspeed());
	test::drive(driven, level, 30.0);
	CHECK(loco->enrot == 0.0);
	CHECK_FALSE(loco->EngineOverspeed());
	CHECK(test::start_up(driven, level));
}

TEST_CASE("st44 relays: RelayType=4 without ShuntResistanceOn leaves the field full, as it did before") {
	// the ST44 of the game as it is, without the keys of this branch
	vehicle loco{definition::fiz("st44_v2/m62-1151").set("Engine", "RelayType", "4"), 40.0, "m62", 1};
	REQUIRE_FALSE(loco->ShuntResistance().Enabled());
	auto const driven{test::driving(loco)};
	get_going(driven);
	notch_up_held(driven, 60.0, 15);
	hold_speed(driven, 60.0, 10.0);
	REQUIRE(loco->Im > 500.0);
	CHECK(loco->ScndCtrlPos() == 0);
}

TEST_CASE("st44 snapshot: restored on position 15 with the field shunted, the ST44 runs on like the one it was saved from") {
	namespace snapshot = simulation::snapshot;
	auto const save{[](physics::Vehicle const &Mover) {
		snapshot::record entry{"vehicle", Mover.Name};
		snapshot::capture_mover(entry, Mover);
		snapshot::document document;
		document.add("snapshot", "1");
		document.records.emplace_back(entry);
		auto const read{snapshot::parse(snapshot::to_text(document))};
		REQUIRE(read.problems.empty());
		return read.records[1];
	}};
	test::reseed_random();
	vehicle first{definition::source(st44_file), 45.0, "st44", 1};
	auto const firstdriven{test::driving(first)};
	get_going(firstdriven);
	notch_up_held(firstdriven, 45.0, 15);
	hold_speed(firstdriven, 45.0, 20.0);
	REQUIRE(first->ScndCtrlPos() >= 1);
	auto const saved{save(first.physics())};
	CHECK(saved.has("dieselcircuit"));
	CHECK(saved.has("engineguard"));
	CHECK(saved.has("shuntresistance"));
	CHECK(saved.has("cooling"));

	test::reseed_random();
	vehicle second{definition::source(st44_file), 45.0, "st44", 1};
	snapshot::apply_mover(second.physics(), saved);
	auto const seconddriven{test::driving(second)};
	CHECK(second->ScndCtrlPos() == first->ScndCtrlPos());
	CHECK(circuit_of(second.physics()).Excitation().FieldCurrent() == doctest::Approx(circuit_of(first.physics()).Excitation().FieldCurrent()));
	CHECK(circuit_of(second.physics()).Excitation().Core() == doctest::Approx(circuit_of(first.physics()).Excitation().Core()));
	CHECK(circuit_of(second.physics()).MotorCircuit().Voltage() == doctest::Approx(circuit_of(first.physics()).MotorCircuit().Voltage()));
	CHECK(circuit_of(second.physics()).MotorCircuit().Current() == doctest::Approx(circuit_of(first.physics()).MotorCircuit().Current()));
	CHECK(circuit_of(second.physics()).MotorCircuit().Temperatures()[0] == doctest::Approx(circuit_of(first.physics()).MotorCircuit().Temperatures()[0]));
	CHECK(second->Cooling().Oil() == doctest::Approx(first->Cooling().Oil()));
	CHECK(second->Cooling().EngineWater() == doctest::Approx(first->Cooling().EngineWater()));
	// a step on, the amplistat goes on from the voltage and the current the generator had
	hold_speed(firstdriven, 45.0, step_time);
	hold_speed(seconddriven, 45.0, step_time);
	CHECK(circuit_of(second.physics()).Excitation().Output() == doctest::Approx(circuit_of(first.physics()).Excitation().Output()).epsilon(0.01));
	hold_speed(firstdriven, 45.0, 10.0);
	hold_speed(seconddriven, 45.0, 10.0);
	CHECK(second->Im == doctest::Approx(first->Im).epsilon(0.02));
	CHECK(second->Ft() == doctest::Approx(first->Ft()).epsilon(0.02));
}

TEST_CASE("st44 snapshot: a count of the motors that isn't one leaves the circuit as it is") {
	namespace snapshot = simulation::snapshot;
	vehicle loco{definition::source(st44_file), 0.0, "st44", 1};
	for (auto const *count : {"-1", "nan", "2.5", "1000"}) {
		CAPTURE(count);
		snapshot::record entry{"vehicle", loco->Name};
		snapshot::capture_mover(entry, loco.physics());
		// the circuit's numbers with the generator at 80 degrees and the count of the motors replaced
		auto const numbers{snapshot::text_numbers(entry.text("dieselcircuit"))};
		REQUIRE(numbers.size() > physics::st44::MainCircuit::excitationNumbers + 2);
		std::string text;
		for (std::size_t i = 0; i < numbers.size(); ++i) {
			std::string number;
			if (i == physics::st44::MainCircuit::excitationNumbers) {
				number = "80";
			} else if (i == physics::st44::MainCircuit::excitationNumbers + 2) {
				number = count;
			} else {
				number = std::format("{}", numbers[i]);
			}
			text += (i == 0 ? "" : " ") + number;
		}
		entry.set("dieselcircuit", text);
		snapshot::apply_mover(loco.physics(), entry);
		CHECK(circuit_of(loco.physics()).MotorCircuit().GeneratorTemperature() != doctest::Approx(80.0));
	}
}

TEST_CASE("st44: the adhesion falling with the speed refuses values that would make it negative, CoolingModel takes any case") {
	vehicle loco{definition::fiz("st44_v2/m62-1151")
	                 .set("Polach", "SpeedMuA", "-0.3")
	                 .set("Polach", "SpeedMuB", "-0.2")
	                 .set("Polach", "SpeedMuC", "0")
	                 .set("Engine", "CoolingModel", "heatbalance"),
	             0.0, "m62", 1};
	auto const &adhesion{loco->Wheelsets().config};
	CHECK(adhesion.speedA == 0.0);
	CHECK(adhesion.speedB == 0.0);
	CHECK(adhesion.speedC == 1.0);
	CHECK(loco->Wheelsets().SpeedFactor(30.0) == 1.0);
	CHECK(loco->Cooling().config.enabled);
}

TEST_CASE("st44: the pressure switch with its hysteresis trips under PressureSwitchOff and picks up at PressureSwitchOn, as the one without") {
	physics::ProtectionRelays relays;
	relays.config.hasPressureSwitch = true;
	relays.config.pressureSwitchWatchesCylinders = false;
	relays.config.pipeOff = 3.0;
	relays.config.pipeOn = 4.5;
	relays.UpdatePressureSwitch(0.0, 3.0);
	CHECK_FALSE(relays.PressureSwitchTripped());
	relays.UpdatePressureSwitch(0.0, 2.99);
	CHECK(relays.PressureSwitchTripped());
	relays.UpdatePressureSwitch(0.0, 4.49);
	CHECK(relays.PressureSwitchTripped());
	relays.UpdatePressureSwitch(0.0, 4.5);
	CHECK_FALSE(relays.PressureSwitchTripped());
	// without PressureSwitchOn: under 3.6 bar, as ever
	relays.config.pipeOff = 3.6;
	relays.config.pipeOn = 3.6;
	relays.UpdatePressureSwitch(0.0, 3.6);
	CHECK_FALSE(relays.PressureSwitchTripped());
	relays.UpdatePressureSwitch(0.0, 3.59);
	CHECK(relays.PressureSwitchTripped());
}

namespace {

// from position 8 straight to 15 at 20 km/h, the steps of the physics of the length given: the current at the end, its
// greatest and the range it moves in over the last 10 s
struct excitation_run {
	double current;
	double greatest;
	double range;
};

excitation_run position_change(double const Step) {
	vehicle loco{definition::source(st44_file), 20.0, "st44", 1};
	auto const driven{test::driving(loco)};
	get_going(driven);
	notch_up_held(driven, 20.0, 8);
	hold_speed(driven, 20.0, 30.0);
	loco->IncMainCtrl(7);
	REQUIRE(loco->MainCtrlPowerPos() == 15);
	auto greatest{0.0};
	auto least{1.0e9};
	auto most{0.0};
	auto const steps{static_cast<int>(std::lround(40.0 / Step))};
	auto const steps_a_second{static_cast<int>(std::lround(1.0 / Step))};
	for (int i = 0; i < steps; ++i) {
		if (i % steps_a_second == 0 && driven.cab.SecuritySystem.is_blinking()) {
			driven.cab.SecuritySystemReset();
		}
		loco->SetSpeedForTest(20.0);
		loco.run(Step, level, Step);
		greatest = std::max(greatest, loco->Im);
		if (i >= steps - 10 * steps_a_second) {
			least = std::min(least, loco->Im);
			most = std::max(most, loco->Im);
		}
	}
	return {loco->Im, greatest, most - least};
}

} // namespace

TEST_CASE("st44 excitation: with steps of 0.05 and 0.1 s the loop settles after a change of the position as with 0.01 s") {
	auto const reference{position_change(step_time)};
	for (auto const step : {0.05, 0.1}) {
		CAPTURE(step);
		auto const run{position_change(step)};
		MESSAGE("step ", step, ": ", run.current, " A at the end (", reference.current, " with 0.01 s), at most ", run.greatest, " A, moving ", run.range,
		        " A over the last 10 s");
		CHECK(run.current == doctest::Approx(reference.current).epsilon(0.01));
		CHECK(run.greatest <= 1.02 * reference.greatest);
		CHECK(run.range <= reference.range + 0.002 * reference.current);
	}
}

namespace {

// docs/st44_v2/st44.fiz.inc with each text of Changes found in it put the other way, written to the folder; the path of the
// copy. the line ends of the checkout (CRLF on Windows) are taken out first, so a text with \n in it is found on every system
std::string st44_changed(test::scratch_folder const &Folder, std::vector<std::pair<std::string, std::string>> const &Changes) {
	auto text{definition::source(st44_file).text()};
	std::erase(text, '\r');
	for (auto const &[from, to] : Changes) {
		auto const at{text.find(from)};
		REQUIRE(at != std::string::npos);
		text.replace(at, from.size(), to);
	}
	return Folder.write("st44.fiz", text);
}

// whether a line logged has the text
bool logged(test::log_capture const &Log, std::string const &Text) {
	auto const lines{Log.lines()};
	return std::ranges::any_of(lines, [&Text](std::string_view const Line) { return Line.find(Text) != std::string::npos; });
}

// the changes of the stage of field shunting while the speed goes from one to the other half a km/h a second, on the position
struct stage_changes {
	int up{0};
	int down{0};
};
stage_changes shunting_through(test::driven const &Driven, double const From, double const To) {
	auto const &loco{Driven.controlling};
	stage_changes changes;
	auto stage{loco.ScndCtrlPos()};
	auto const count{[&loco, &stage, &changes] {
		if (loco.ScndCtrlPos() > stage) {
			++changes.up;
		}
		else if (loco.ScndCtrlPos() < stage) {
			++changes.down;
		}
		stage = loco.ScndCtrlPos();
	}};
	auto const rate{To > From ? 0.5 : -0.5};
	auto const seconds{static_cast<int>(std::lround((To - From) / rate))};
	for (int t = 0; t <= seconds; ++t) {
		hold_speed(Driven, From + rate * t, 1.0, count);
	}
	return changes;
}

} // namespace

TEST_CASE("st44: the file read without one of what the amplistat needs runs without it, and the log says what is missing") {
	test::scratch_folder const folder{"st44_incomplete"};
	struct incomplete {
		std::string from;
		std::string to;
		std::string missing;
	};
	auto const cases{std::to_array<incomplete>({
	    {"DieselTorqueModel=Yes", "DieselTorqueModel=No", "DieselTorqueModel=Yes"},
	    {"\nDEMotors:", "\n//DEMotors:", "DEMotors:"},
	    {"SelectiveExcitation=Yes", "SelectiveExcitation=No", "DEExcitation: with SelectiveExcitation=Yes"},
	})};
	for (auto const &change : cases) {
		CAPTURE(change.to);
		test::log_capture const log;
		vehicle loco{definition::source(st44_changed(folder, {{change.from, change.to}})), 0.0, "st44", 1};
		CHECK(logged(log, "the excitation by the amplistat needs " + change.missing));
		CHECK_FALSE(circuit_of(loco.physics()).Excitation().config.enabled);
		CHECK_FALSE(circuit_of(loco.physics()).MotorCircuit().config.enabled);
		CHECK_FALSE(loco->HasEmergencyExcitation());
	}
	// the whole file: nothing missing, nothing logged
	test::log_capture const log;
	vehicle loco{definition::source(st44_file), 0.0, "st44", 1};
	CHECK_FALSE(logged(log, "DEExcitation:"));
	CHECK_FALSE(logged(log, "ShuntResistanceOn:"));
	CHECK(circuit_of(loco.physics()).Excitation().config.enabled);
}

TEST_CASE("st44 relays: a stage of ShuntResistanceOn that doesn't drop out under its pick-up, or has none, shunts nothing") {
	physics::ShuntResistanceRelay relays;
	relays.config.pickUp = {0.2116, 0.0};
	relays.config.dropOut = {0.098, 0.0};
	relays.config.delay = 0.0;
	CHECK(relays.Stages() == 1);
	// only the first value given: the second stage has no relay, whatever the resistance
	auto stage{relays.Update({.voltage = 560.0, .current = 1000.0, .stage = 0, .lastStage = 2, .dt = 0.01})};
	CHECK(stage == 1);
	stage = relays.Update({.voltage = 560.0, .current = 1000.0, .stage = stage, .lastStage = 2, .dt = 0.01});
	CHECK(stage == 1);
	// a stage over those the relays have goes down
	CHECK(relays.Update({.voltage = 560.0, .current = 1000.0, .stage = 2, .lastStage = 2, .dt = 0.01}) == 1);
	// the drop-out over the pick-up: the stage would go up and down every delay
	relays.config.pickUp = {0.2116, 0.2509};
	relays.config.dropOut = {0.098, 0.3};
	CHECK(relays.Stages() == 1);

	test::scratch_folder const folder{"st44_relays"};
	test::log_capture const log;
	vehicle loco{definition::source(st44_changed(folder, {{"ShuntResistanceOff=0.098|0.1067", "ShuntResistanceOff=0.098|0.3"}})), 0.0, "st44", 1};
	CHECK(logged(log, "ShuntResistanceOn: stage 2 picks up at 0.2509 and drops out at 0.3"));
	CHECK(loco->ShuntResistance().Stages() == 1);
}

TEST_CASE("st44 relays: the field shunting goes up and down once a stage through the band, on every position, not back and forth") {
	for (auto const position : {15, 12, 9}) {
		CAPTURE(position);
		vehicle loco{definition::source(st44_file), 20.0, "st44", 1};
		auto const driven{test::driving(loco)};
		get_going(driven);
		notch_up_held(driven, 20.0, position);
		hold_speed(driven, 20.0, 10.0);
		REQUIRE(loco->ScndCtrlPos() == 0);
		auto const up{shunting_through(driven, 20.0, 90.0)};
		auto const top{loco->ScndCtrlPos()};
		auto const down{shunting_through(driven, 90.0, 15.0)};
		MESSAGE("position ", position, ": up ", up.up, " stages and down ", up.down, " accelerating to stage ", top, ", up ", down.up, " and down ", down.down, " slowing down");
		CHECK(up.up == top);
		CHECK(up.down == 0);
		CHECK(down.up == 0);
		CHECK(down.down == top);
		CHECK(loco->ScndCtrlPos() == 0);
	}
}

TEST_CASE("st44 relays: at the limit of adhesion the slip relays take the excitation off and give it back, no faster than the circuit settles") {
	vehicle loco{definition::source(st44_file), 8.0, "st44", 1};
	auto const driven{test::driving(loco)};
	get_going(driven);
	// as in the book's measurement (fig. 1-2): under about 12 km/h on position 15 the wheelsets slip at the limit of adhesion
	book_conditions(loco);
	notch_up_held(driven, 8.0, 15);
	auto picks{0};
	auto slipping{false};
	auto time{0.0};
	auto shortest{1e9};
	auto since{0.0};
	auto steps{0};
	hold_speed(driven, 8.0, 30.0, [&loco, &picks, &slipping, &time, &shortest, &since, &steps] {
		if (++steps % 100 == 0) {
			book_conditions(loco);
		}
		since += step_time;
		if (circuit_of(loco.physics()).MotorCircuit().IsSlipping() != slipping) {
			shortest = std::min(shortest, since);
			since = 0.0;
			picks += slipping ? 0 : 1;
		}
		slipping = circuit_of(loco.physics()).MotorCircuit().IsSlipping();
		time += slipping ? step_time : 0.0;
	});
	MESSAGE("the slip relays picked up ", picks, " times in 30 s, ", time, " s in all, the shortest state ", shortest, " s, the current ", loco->Im, " A");
	// the model: 51 times, each state 0.22 s at the least; the book gives no rate. not from one step to the next
	CHECK(picks > 0);
	CHECK(picks <= 60);
	CHECK(shortest >= 0.1);
}

TEST_CASE("st44 snapshot: restored while the starter turns the engine, it gives up at the same time") {
	namespace snapshot = simulation::snapshot;
	vehicle first{definition::source(st44_file), 0.0, "st44", 1};
	auto const driven{test::driving(first)};
	auto &cab{driven.cab};
	cab.BatterySwitch(true);
	cab.CabActivisation();
	cab.FuelPumpSwitch(true);
	cab.OilPumpSwitch(true);
	first->WaterPumpBreakerSwitch(true);
	first->WaterPumpSwitch(true);
	test::drive(driven, level, 15.0);
	// the engine seized, so the starter keeps turning it
	first->EngineGuardForTest().crankingMoment = 20000.0;
	cab.MainSwitch(true);
	hold_speed(driven, 0.0, 5.0);
	REQUIRE(first->lineBreaker.IsClosed());
	snapshot::record entry{"vehicle", first->Name};
	snapshot::capture_mover(entry, first.physics());
	REQUIRE(entry.has("cranking"));
	auto const cranking{snapshot::text_numbers(entry.text("cranking"))};
	REQUIRE(cranking.size() == 1);
	CHECK(cranking[0] > 0.0);
	vehicle second{definition::source(st44_file), 0.0, "st44", 1};
	second->EngineGuardForTest().crankingMoment = 20000.0;
	snapshot::apply_mover(second.physics(), entry);
	snapshot::record again{"vehicle", second->Name};
	snapshot::capture_mover(again, second.physics());
	CHECK(again.text("cranking") == entry.text("cranking"));
}

TEST_CASE("st44 cooling: with no air through the radiators, or no radiator, they give no heat and the temperatures stay numbers") {
	struct radiators {
		double natural;
		double engine;
	};
	for (auto const &[natural, engine] : std::to_array<radiators>({{0.0, 30000.0}, {1.5, 0.0}, {0.0, 0.0}})) {
		CAPTURE(natural);
		CAPTURE(engine);
		physics::DieselCooling cooling;
		cooling.config.enabled = true;
		cooling.config.naturalFlow = natural;
		cooling.config.engineRadiator = engine;
		cooling.Set(80.0);
		// the engine stopped, the fan standing, the vehicle standing: the air through the radiators only the natural one
		for (int i = 0; i < 1000; ++i) {
			cooling.Update({.ambient = 20.0, .dt = 0.01});
		}
		CHECK(std::isfinite(cooling.EngineWater()));
		CHECK(std::isfinite(cooling.Oil()));
		CHECK(std::isfinite(cooling.OilWater()));
		CHECK(cooling.EngineWater() <= 80.0);
		CHECK(cooling.EngineWater() > 20.0);
	}
}

TEST_CASE("st44: AmplistatMin over AmplistatMax is logged and the defaults taken") {
	test::scratch_folder const folder{"st44_amplistat"};
	test::log_capture const log;
	vehicle loco{definition::source(st44_changed(folder, {{"AmplistatMin=0.5 AmplistatMax=8.5", "AmplistatMin=9 AmplistatMax=8.5"}})), 0.0, "st44", 1};
	CHECK(logged(log, "DEExcitation: AmplistatMin=9 is over AmplistatMax=8.5"));
	CHECK(circuit_of(loco.physics()).Excitation().config.amplistat.outputMin == 0.5);
	CHECK(circuit_of(loco.physics()).Excitation().config.amplistat.outputMax == 8.5);
}

TEST_CASE("st44 pressure switch: a trip by the brake cylinders isn't held by the hysteresis of the brake pipe") {
	physics::ProtectionRelays relays;
	relays.config.pipeOff = 3.0;
	relays.config.pipeOn = 4.5;
	relays.UpdatePressureSwitch(0.0, 5.0);
	CHECK_FALSE(relays.PressureSwitchTripped());
	// a service application: the pipe at 4.0 bar, the cylinders at 2.5 bar
	relays.UpdatePressureSwitch(2.5, 4.0);
	CHECK(relays.PressureSwitchTripped());
	// on release the cylinders go under 2 bar with the pipe still under 4.5 bar: the pipe never went under 3.0
	relays.UpdatePressureSwitch(1.5, 4.2);
	CHECK_FALSE(relays.PressureSwitchTripped());
	// the pipe under 3.0 bar trips it, and it is held until the pipe is over 4.5 bar
	relays.UpdatePressureSwitch(0.0, 2.9);
	CHECK(relays.PressureSwitchTripped());
	relays.UpdatePressureSwitch(0.0, 4.0);
	CHECK(relays.PressureSwitchTripped());
	// a snapshot keeps the pipe's trip
	physics::ProtectionRelays restored;
	restored.config = relays.config;
	restored.RestoreSnapshot(relays.TakeSnapshot());
	restored.UpdatePressureSwitch(0.0, 4.0);
	CHECK(restored.PressureSwitchTripped());
	relays.UpdatePressureSwitch(0.0, 4.6);
	CHECK_FALSE(relays.PressureSwitchTripped());
}
