#include "stdafx.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <string>
#include <utility>
#include <vector>

#include "doctest.h"
#include "dieselelectric.h"
#include "drive.h"
#include "logcapture.h"
#include "physics/components/sp32/maincircuit.h"
#include "scratch.h"
#include "simulation/simulationsnapshot.h"
#include "simulation/simulationsnapshotmover.h"

// the SP32 as this branch proposes it: docs/sp32_v1/sp32.fiz itself, read by the parser of the game, with the main circuit
// of its own parts (physics/components/sp32/dieselcircuit.h) on an alternator with a rectifier, against the maker's manual
// ("Obsluga i utrzymanie lokomotywy spalinowej serii SP32") and the physics model built from it (Python), as
// docs/sp32-physics.md describes

using test::definition;
using test::vehicle;

namespace {

constexpr char const *sp32_fiz{"docs/sp32_v1/sp32.fiz"};
constexpr double step_time{0.01};
test::track const level{0.15, 0.0};

// started, the brakes released, forward
void make_ready(test::driven const &Driven) {
	test::MakeReady(Driven);
	// the pressure switch lets the line contactors close only with the cylinders let off
	for (int i = 0; i < 60 && Driven.controlling.brakes.cylinderPressure > 0.3; ++i) {
		test::drive(Driven, level, 1.0);
	}
	REQUIRE(Driven.controlling.brakes.cylinderPressure <= 0.3);
}

// docs/sp32_v1/sp32.fiz with each text of Changes found in it put the other way, written to the folder; the path of the copy
std::string sp32_changed(test::scratch_folder const &Folder, std::vector<std::pair<std::string, std::string>> const &Changes) {
	return test::FizChanged(Folder, sp32_fiz, "sp32.fiz", Changes);
}

// the file with the windings of the motors at the resistance of their continuous rating from the start, as the model has
// them: the file gives it at 135 degrees, and a test begins with them at the temperature of the air
std::string sp32_warm(test::scratch_folder const &Folder) {
	return sp32_changed(Folder, {{"ResistanceTemp=135", "ResistanceTemp=20"}});
}

// the SP32's circuit of the vehicle; one with nothing defined, without it
physics::sp32::DieselElectricCircuit const &circuit_of(vehicle &Loco) {
	static physics::sp32::DieselElectricCircuit const emptyCircuit;
	auto const *main{dynamic_cast<physics::sp32::MainCircuit const *>(Loco->DieselCircuit())};
	return main != nullptr ? main->Circuit() : emptyCircuit;
}

// a point of the tractive effort on the last position: the speed [km/h], what the physics model gives and what fig. 2 of
// the manual has (curve 1, new tyres) [kN]
struct effort {
	double speed;
	double model;
	double manual;
};
constexpr std::array efforts{effort{5.0, 199.9, 200.7},  effort{10.0, 199.6, 200.7}, effort{12.0, 173.2, 173.2}, effort{15.0, 148.6, 148.6}, effort{20.0, 114.8, 114.8},
                             effort{25.0, 97.3, 97.3},   effort{30.0, 85.5, 85.5},   effort{40.0, 67.6, 67.6},   effort{50.0, 52.8, 54.6},   effort{60.0, 44.5, 44.5},
                             effort{70.0, 37.9, 37.7},   effort{80.0, 31.8, 32.5},   effort{90.0, 28.3, 29.1},   effort{99.0, 25.5, 27.1}};

} // namespace

TEST_CASE("sp32: the file reads, with every part of its main circuit") {
	test::log_capture log;
	vehicle loco{definition::source(sp32_fiz), 0.0, "sp32", 1};
	CHECK(loco->EngineType == TEngineType::DieselElectric);
	CHECK(loco->MainCtrlPosNo == 16);
	CHECK(loco->DElist[16].RPM == doctest::Approx(1500.0));
	CHECK(loco->DElist[1].RPM == doctest::Approx(750.0));
	CHECK(loco->NPoweredAxles() == 4);
	auto const &circuit{circuit_of(loco)};
	REQUIRE(circuit.IsDefined());
	// Alternator: makes it the SP32's circuit, with no generator of the ST43
	CHECK(dynamic_cast<physics::sp32::MainCircuit const *>(loco->DieselCircuit()) != nullptr);
	REQUIRE(circuit.alternator.IsDefined());
	CHECK(circuit.alternator.config.limit.size() == 39);
	CHECK(circuit.alternator.config.limit.front().voltage == doctest::Approx(950.0));
	CHECK(circuit.alternator.config.limit.back().current == doctest::Approx(2168.1));
	CHECK(circuit.alternator.config.maxVoltage == doctest::Approx(950.0));
	CHECK(circuit.alternator.config.efficiency == doctest::Approx(0.955));
	CHECK(circuit.groups.config.groups == 2);
	CHECK(circuit.groups.config.inSeries == 2);
	CHECK(circuit.groups.Stages() == 2);
	CHECK(circuit.groups.FieldShare(1) == doctest::Approx(0.606));
	CHECK(circuit.groups.FieldShare(2) == doctest::Approx(0.371));
	// the regulator has its 41 plates and no resistances
	CHECK(circuit.regulator.config.plates == 41);
	CHECK(circuit.regulator.config.currentLimit == doctest::Approx(2351.0));
	CHECK(circuit.regulator.config.speedBand == doctest::Approx(0.0833));
	CHECK(circuit.config.schedule.size() == 17);
	CHECK(circuit.Schedule(16) == doctest::Approx(957.0));
	REQUIRE(circuit.voltageRelays.IsDefined());
	CHECK(circuit.voltageRelays.config.onVoltage == doctest::Approx(870.0));
	CHECK(circuit.voltageRelays.config.offVoltage == doctest::Approx(600.0));
	CHECK(circuit.voltageRelays.config.stageDelay == doctest::Approx(10.0));
	CHECK(circuit.voltageRelays.config.offDelay == doctest::Approx(3.0));
	CHECK(loco->Governor().config.enabled);
	CHECK(loco->Wheelsets().config.enabled);
	CHECK_FALSE(test::Logged(log, "the vehicle runs without it"));
}

TEST_CASE("sp32 alternator: the voltage goes by the limiting characteristic, the revolutions and the excitation") {
	vehicle loco{definition::source(sp32_fiz), 0.0, "sp32", 1};
	auto const &alternator{circuit_of(loco).alternator};
	// a row of the file, and between two of them
	CHECK(alternator.Voltage(1500.0, 1.0, 1262.7) == doctest::Approx(635.2));
	CHECK(alternator.Voltage(1500.0, 1.0, 0.5 * (1262.7 + 1285.1)) == doctest::Approx(0.5 * (635.2 + 620.3)));
	// under the first row with a current: linear from the voltage of no load
	CHECK(alternator.Voltage(1500.0, 1.0, 485.45) == doctest::Approx(0.5 * (950.0 + 867.9)));
	// past the last row the voltage stays
	CHECK(alternator.Voltage(1500.0, 1.0, 2351.0) == doctest::Approx(331.9));
	// with the revolutions and with the share of the excitation
	CHECK(alternator.Voltage(1000.0, 1.0, 1262.7) == doctest::Approx(635.2 * 1000.0 / 1500.0));
	CHECK(alternator.Voltage(1500.0, 0.5, 1262.7) == doctest::Approx(0.5 * 635.2));
	CHECK(alternator.Voltage(1500.0, 0.0, 1262.7) == doctest::Approx(0.0));
	// never over MaxVoltage, even faster than RatedSpeed
	CHECK(alternator.Voltage(1650.0, 1.0, 0.0) == doctest::Approx(950.0));
	CHECK(alternator.Slope(1650.0, 1.0, 0.0) == doctest::Approx(0.0));
	// the voltage never rises with the current
	for (int current = 0; current <= 3000; current += 25) {
		CAPTURE(current);
		CHECK(alternator.Slope(1500.0, 1.0, current) <= 0.0);
		CHECK(alternator.Voltage(1500.0, 1.0, current + 25.0) <= alternator.Voltage(1500.0, 1.0, current));
	}
	// the rectifier lets next to no current back
	CHECK(alternator.Voltage(1500.0, 1.0, -1.0) == doctest::Approx(950.0 + physics::sp32::RectifiedAlternator::blockingResistance));
	// the shaft carries the power of the terminals and the losses
	CHECK(alternator.ShaftPower(500.0, 1700.0) == doctest::Approx(500.0 * 1700.0 / 0.955));
	CHECK(alternator.ShaftPower(500.0, -1.0) == doctest::Approx(0.0));
}

TEST_CASE("sp32 circuit: the groups of motors on the alternator, against the physics model") {
	vehicle loco{definition::source(sp32_fiz), 0.0, "sp32", 1};
	auto const &circuit{circuit_of(loco)};
	// the share of the excitation, the speed [km/h], the stage, the revolutions of the engine; then what the model gives,
	// steady: the current of a motor [A], the voltage of the alternator [V] and the moment of a motor [N m]
	struct point {
		double excitation;
		double speed;
		int stage;
		double rpm;
		double current;
		double voltage;
		double moment;
	};
	constexpr std::array points{
	    point{1.0, 20.0, 0, 1500.0, 777.10, 479.30, 3520.4}, point{1.0, 45.0, 0, 1500.0, 504.04, 832.61, 1854.9}, point{0.6, 30.0, 0, 1500.0, 443.07, 525.04, 1516.4},
	    point{1.0, 60.0, 1, 1500.0, 524.06, 798.64, 1364.7}, point{1.0, 90.0, 2, 1500.0, 540.76, 771.90, 866.3},  point{0.8, 30.0, 0, 1000.0, 376.36, 472.72, 1152.2},
	    point{0.25, 2.0, 0, 1500.0, 916.72, 102.67, 4429.3}, point{1.0, 70.0, 2, 1200.0, 545.66, 611.15, 891.7},
	};
	for (auto const &at : points) {
		CAPTURE(at.speed);
		CAPTURE(at.stage);
		CAPTURE(at.excitation);
		physics::sp32::MotorGroups groups;
		groups.config = circuit.groups.config;
		// the windings at the temperature the file gives their resistance at, as the model has them
		physics::sp32::MotorGroups::State state;
		state.temperatures.fill(135.0);
		groups.Restore(state);
		physics::sp32::MotorGroups::Inputs in;
		in.stage = at.stage;
		in.dt = 1e9; // steady: no inductance
		in.closed = {true, true, false, false};
		in.ambient = 135.0;
		in.omega.fill(at.speed / 3.6 / (1.1 / 2.0) * 4.6);
		auto const result{groups.Update(in, physics::sp32::AlternatorSource{circuit.alternator, at.rpm, at.excitation}, circuit.motor)};
		MESSAGE(at.speed, " km/h, stage ", at.stage, ": ", groups.Current(0), " A (model ", at.current, "), ", result.voltage, " V (", at.voltage, "), ", result.moments[0], " N m (", at.moment, ")");
		CHECK(groups.Current(0) == doctest::Approx(at.current).epsilon(0.005));
		CHECK(groups.Current(1) == doctest::Approx(groups.Current(0)));
		CHECK(result.current == doctest::Approx(2.0 * at.current).epsilon(0.005));
		CHECK(result.voltage == doctest::Approx(at.voltage).epsilon(0.005));
		// the losses of the motor are the ST43's here (seriesmotor.h): those of the model grow with the speed to the power
		// of 1.5 whatever the field, which at a shunted field and a high speed takes up to 7 % of the moment more
		CHECK(result.moments[0] >= at.moment * 0.98);
		CHECK(result.moments[0] <= at.moment * (at.stage == 0 ? 1.02 : 1.08));
	}
}

TEST_CASE("sp32 relays: the stages of field shunting by the voltage of the alternator") {
	physics::sp32::FieldVoltageRelays relays;
	relays.config = {.onVoltage = 870.0, .offVoltage = 600.0, .stageDelay = 10.0, .offDelay = 3.0};
	auto const run = [&relays](double const Voltage, double const Seconds, int const Stages = 2) {
		for (int i = 0; i < static_cast<int>(std::lround(Seconds / 0.01)); ++i) {
			relays.Update({.voltage = Voltage, .allowed = true, .stages = Stages, .dt = 0.01});
		}
		return relays.Stage();
	};
	// under 870 V nothing
	CHECK(run(869.0, 30.0) == 0);
	// at 870 V the first stage at once; the second one only 10 s later, with the voltage at 870 V again
	CHECK(run(870.0, 0.01) == 1);
	CHECK(run(880.0, 9.9) == 1);
	CHECK(run(700.0, 20.0) == 1);
	CHECK(run(870.0, 0.01) == 2);
	// between the two voltages the stages stay
	CHECK(run(601.0, 60.0) == 2);
	// under 600 V for less than OffDelay they stay too
	CHECK(run(590.0, 2.9) == 2);
	CHECK(run(601.0, 0.01) == 2);
	// under 600 V for 3 s one stage goes out, and the other one only after 3 s more
	CHECK(run(590.0, 3.05) == 1);
	CHECK(run(590.0, 2.9) == 1);
	CHECK(run(590.0, 0.2) == 0);
	// only the stages allowed
	CHECK(run(900.0, 30.0, 1) == 1);
	// with the excitation off they all go out at once
	relays.Update({.voltage = 900.0, .allowed = false, .stages = 2, .dt = 0.01});
	CHECK(relays.Stage() == 0);
}

TEST_CASE("sp32 regulator: it holds the current of the alternator at its limit") {
	physics::sp32::FieldRegulator regulator;
	regulator.config.plates = 41;
	regulator.config.currentLimit = 2351.0;
	// the rack far under its schedule: towards the most excitation, the whole way in TravelTime
	for (int i = 0; i < 300; ++i) {
		regulator.Update({.rack = 0.2, .schedule = 0.9, .regulating = true, .current = 1000.0, .dt = 0.01});
	}
	CHECK(regulator.Excitation() == doctest::Approx(0.5).epsilon(0.01));
	// at the limit it stops, whatever the rack asks for
	auto const held{regulator.Excitation()};
	for (int i = 0; i < 300; ++i) {
		regulator.Update({.rack = 0.2, .schedule = 0.9, .regulating = true, .current = 2351.0, .dt = 0.01});
	}
	CHECK(regulator.Excitation() == doctest::Approx(held));
	// over it the excitation goes down
	for (int i = 0; i < 100; ++i) {
		regulator.Update({.rack = 0.2, .schedule = 0.9, .regulating = true, .current = 2500.0, .dt = 0.01});
	}
	CHECK(regulator.Excitation() < held - 0.1);
	// the engine under its revolutions set takes the excitation down with the rack on its schedule (SpeedBand)
	regulator.config.speedBand = 0.0833;
	auto const before{regulator.Excitation()};
	for (int i = 0; i < 100; ++i) {
		regulator.Update({.rack = 1.0, .schedule = 1.0, .regulating = true, .current = 1000.0, .revolutionsShortfall = 0.05, .dt = 0.01});
	}
	CHECK(regulator.Excitation() < before - 0.05);
}

TEST_CASE("sp32: started, the engine idles at 750 rpm and the alternator gives nothing") {
	vehicle loco{definition::source(sp32_fiz), 0.0, "sp32", 1};
	auto const driven{test::driving(loco)};
	REQUIRE(test::start_up(driven, level));
	test::drive(driven, level, 20.0);
	MESSAGE("idling at ", 60.0 * loco->enrot, " rpm, rack ", loco->Governor().Rack(), ", fuel ", loco->diesel.fuelConsumptionActual, " l/h");
	CHECK(60.0 * loco->enrot == doctest::Approx(750.0).epsilon(0.01));
	CHECK(circuit_of(loco).Current() == doctest::Approx(0.0));
	CHECK(loco->Ft() == doctest::Approx(0.0));
	CHECK(circuit_of(loco).regulator.Excitation() == doctest::Approx(0.0));
}

TEST_CASE("sp32: on the last position the tractive effort is the model's and the manual's, fig. 2") {
	test::scratch_folder const folder{"sp32_effort"};
	auto const warm{sp32_warm(folder)};
	for (auto const &point : efforts) {
		CAPTURE(point.speed);
		vehicle loco{definition::source(warm), 0.0, "sp32", 1};
		auto const driven{test::driving(loco)};
		make_ready(driven);
		// through the stages of the field shunting as a train gathering speed goes: the last 20 km/h at 1 km/h a second
		auto const from{std::max(point.speed - 20.0, 3.0)};
		test::NotchUpHeld(driven, 16, from);
		REQUIRE(loco->IsMainCtrlMaxPowerPos());
		test::HoldSpeed(driven, from, 15.0);
		for (int step = 1; step <= 20; ++step) {
			test::HoldSpeed(driven, std::lerp(from, point.speed, step / 20.0), (point.speed - from) / 20.0);
		}
		test::HoldSpeed(driven, point.speed, 25.0);
		auto const force{0.001 * test::MeanHeld(driven, point.speed, 5.0, [&loco] { return loco->Ft(); })};
		auto const &circuit{circuit_of(loco)};
		auto const power{0.001 * circuit.Voltage() * circuit.Current()};
		MESSAGE(point.speed, " km/h: ", force, " kN (model ", point.model, ", manual ", point.manual, "), ", circuit.Voltage(), " V, ", circuit.Current(), " A, ", power, " kW, stage ", circuit.Stage(),
		        ", excitation ", circuit.regulator.Excitation(), ", ", 60.0 * loco->enrot, " rpm, rack ", loco->Governor().Rack(), ", shaft ", loco->Governor().ShaftPower(), " kW");
		CHECK_FALSE(circuit.IsIdleForced());
		// with a shunted field the motor loses less here than in the model (seriesmotor.h, see the circuit above): up to
		// 60 km/h the force is the model's, over it up to 9 % more, which is no further from the manual than the model is
		CHECK(force >= point.model * 0.97);
		CHECK(force <= point.model * (point.speed <= 60.0 ? 1.035 : 1.09));
		CHECK(force == doctest::Approx(point.manual).epsilon(0.05));
		CHECK(60.0 * loco->enrot == doctest::Approx(1500.0).epsilon(0.02));
		CHECK(circuit.Current() <= 2351.0 * 1.01);
		// the voltmeter and the ammeters show the alternator and each group of motors
		CHECK(loco->EngineVoltage == doctest::Approx(circuit.Voltage()));
		CHECK(loco->ShowCurrent(1) + loco->ShowCurrent(2) == doctest::Approx(circuit.Current()).epsilon(0.01));
	}
}

TEST_CASE("sp32: with the train heating the tractive effort is the manual's, fig. 2, and the engine doesn't turn under 850 rpm") {
	test::scratch_folder const folder{"sp32_heating"};
	auto const warm{sp32_warm(folder)};
	// the speed [km/h], the force the physics model gives with 250 kW of heating and that of fig. 2, curve 2 [kN]. the model
	// counts 80 kW of auxiliaries where the power balance of the manual leaves 45 kW (AuxiliaryPower), so with the engine
	// at its full power it gives less than the manual, and than this
	constexpr std::array heated{effort{20.0, 90.2, 90.6}, effort{30.0, 61.8, 66.5}, effort{40.0, 46.5, 50.2}, effort{60.0, 30.6, 32.3}, effort{80.0, 22.0, 24.2}};
	for (auto const &point : heated) {
		CAPTURE(point.speed);
		vehicle loco{definition::source(warm), 0.0, "sp32", 1};
		auto const driven{test::driving(loco)};
		make_ready(driven);
		// switched on with the engine idling, it doesn't stall it
		loco->HeatingSwitch(true);
		auto lowest{1e9};
		for (int i = 0; i < 30; ++i) {
			test::drive(driven, level, 1.0);
			lowest = std::min(lowest, 60.0 * loco->enrot);
		}
		REQUIRE(loco->trainHeating.IsOn());
		CHECK(lowest > 600.0);
		CHECK(60.0 * loco->enrot == doctest::Approx(850.0).epsilon(0.01));
		auto const from{std::max(point.speed - 20.0, 3.0)};
		test::NotchUpHeld(driven, 16, from);
		test::HoldSpeed(driven, from, 15.0);
		for (int step = 1; step <= 20; ++step) {
			test::HoldSpeed(driven, std::lerp(from, point.speed, step / 20.0), (point.speed - from) / 20.0);
		}
		test::HoldSpeed(driven, point.speed, 25.0);
		auto const force{0.001 * test::MeanHeld(driven, point.speed, 5.0, [&loco] { return loco->Ft(); })};
		auto const &circuit{circuit_of(loco)};
		MESSAGE(point.speed, " km/h with heating: ", force, " kN (model ", point.model, ", manual ", point.manual, "), ", circuit.Voltage(), " V, ", circuit.Current(), " A, stage ", circuit.Stage(), ", excitation ",
		        circuit.regulator.Excitation(), ", ", 60.0 * loco->enrot, " rpm (the least after switching on ", lowest, "), rack ", loco->Governor().Rack());
		CHECK(force == doctest::Approx(point.manual).epsilon(0.06));
		CHECK(force >= point.model);
		CHECK(60.0 * loco->enrot == doctest::Approx(1500.0).epsilon(0.02));
	}
}

TEST_CASE("sp32: each position has its revolutions and no more than its power") {
	for (int const position : {1, 3, 6, 9, 12, 14, 16}) {
		CAPTURE(position);
		vehicle loco{definition::source(sp32_fiz), 0.0, "sp32", 1};
		auto const driven{test::driving(loco)};
		make_ready(driven);
		test::NotchUpHeld(driven, position, 30.0);
		test::HoldSpeed(driven, 30.0, 40.0);
		auto const shaft{test::MeanHeld(driven, 30.0, 5.0, [&loco] { return loco->Governor().ShaftPower(); })};
		auto const &circuit{circuit_of(loco)};
		MESSAGE("position ", position, ": ", 60.0 * loco->enrot, " rpm (set ", loco->DElist[position].RPM, "), engine ", shaft, " kW (schedule ", circuit.Schedule(position), "), ", circuit.Voltage(), " V, ",
		        circuit.Current(), " A, excitation ", circuit.regulator.Excitation(), ", rack ", loco->Governor().Rack(), ", ", 0.001 * loco->Ft(), " kN");
		// steady: the governor and the regulator don't hunt
		auto low{1e9};
		auto high{0.0};
		test::HoldSpeed(driven, 30.0, 10.0, [&low, &high, &loco](double) {
			low = std::min(low, 60.0 * loco->enrot);
			high = std::max(high, 60.0 * loco->enrot);
		});
		CHECK(high - low < 5.0);
		CHECK(60.0 * loco->enrot == doctest::Approx(loco->DElist[position].RPM).epsilon(0.01));
		CHECK(shaft <= circuit.Schedule(position) * 1.02);
		if (circuit.regulator.Excitation() < 0.999) {
			// the regulator holds the engine on its schedule wherever the alternator can take that much
			CHECK(shaft == doctest::Approx(circuit.Schedule(position)).epsilon(0.02));
		}
		CHECK(loco->Ft() > 0.0);
	}
}

TEST_CASE("sp32: the stages of field shunting come in near 49 and 71 km/h, as in the model") {
	test::scratch_folder const folder{"sp32_stages"};
	vehicle loco{definition::source(sp32_warm(folder)), 0.0, "sp32", 1};
	auto const driven{test::driving(loco)};
	make_ready(driven);
	test::NotchUpHeld(driven, 16, 30.0);
	test::HoldSpeed(driven, 30.0, 20.0);
	std::array<double, 3> in{};
	auto changes{0};
	auto stage{0};
	// 0.5 km/h a second
	for (auto step{0}; step <= 1300; ++step) {
		auto const speed{30.0 + 0.05 * step};
		test::HoldSpeed(driven, speed, 0.1);
		if (circuit_of(loco).Stage() != stage) {
			stage = circuit_of(loco).Stage();
			++changes;
			if (stage >= 1 && stage <= 2 && in[stage] == 0.0) {
				in[stage] = speed;
			}
		}
	}
	MESSAGE("stage 1 at ", in[1], " km/h (model 48.9), stage 2 at ", in[2], " km/h (model 71.2), ", changes, " changes");
	CHECK(in[1] == doctest::Approx(48.9).epsilon(0.04));
	CHECK(in[2] == doctest::Approx(71.2).epsilon(0.04));
	// no hunting: each stage came in once
	CHECK(changes == 2);
}

TEST_CASE("sp32: standing on the last position the current stays at the limit of the regulator") {
	vehicle loco{definition::source(sp32_fiz), 0.0, "sp32", 1};
	auto const driven{test::driving(loco)};
	make_ready(driven);
	auto greatest{0.0};
	for (int i = 0; i < 120; ++i) {
		if (i % 2 == 0 && loco->MainCtrlPowerPos() < 16) {
			loco->IncMainCtrl(1);
		}
		test::HoldSpeed(driven, 0.5, 0.25, [&greatest, &loco](double) { greatest = std::max(greatest, circuit_of(loco).Current()); });
	}
	auto const &circuit{circuit_of(loco)};
	MESSAGE("standing: ", circuit.Current(), " A (the most ", greatest, "), ", circuit.Voltage(), " V, ", 0.001 * loco->Ft(), " kN, excitation ", circuit.regulator.Excitation(), ", fuse ", loco->FuseFlag);
	CHECK(circuit.Current() == doctest::Approx(2351.0).epsilon(0.03));
	CHECK(greatest < 2351.0 * 1.08);
	CHECK_FALSE(loco->FuseFlag);
	CHECK_FALSE(circuit.groups.IsAnyTripped());
}

TEST_CASE("sp32: started from rest alone, it gets away and reaches its top speed") {
	vehicle loco{definition::source(sp32_fiz), 0.0, "sp32", 1};
	auto const driven{test::driving(loco)};
	make_ready(driven);
	auto time{0.0};
	auto at60{0.0};
	auto changes{0};
	auto stage{0};
	while (time < 300.0 && loco->V() * 3.6 < 98.0) {
		if (loco->MainCtrlPowerPos() < 16) {
			loco->IncMainCtrl(1);
		}
		test::drive(driven, level, 1.0);
		time += 1.0;
		if (circuit_of(loco).Stage() != stage) {
			stage = circuit_of(loco).Stage();
			++changes;
		}
		if (at60 == 0.0 && loco->V() * 3.6 >= 60.0) {
			at60 = time;
		}
	}
	MESSAGE("60 km/h after ", at60, " s, ", loco->V() * 3.6, " km/h after ", time, " s, stage ", circuit_of(loco).Stage(), ", ", changes, " changes of stage");
	CHECK(at60 > 0.0);
	CHECK(loco->V() * 3.6 >= 98.0);
	CHECK(circuit_of(loco).Stage() == 2);
	CHECK(changes == 2);
	CHECK_FALSE(loco->FuseFlag);
}

TEST_CASE("sp32: on R the second stage of the brake comes in over 60 km/h and stays until 50 km/h") {
	vehicle loco{definition::source(sp32_fiz), 0.0, "sp32", 1};
	auto const driven{test::driving(loco)};
	make_ready(driven);
	auto const [fast, between, slow, rising]{test::BrakedOnR(driven)};
	// the manual has 0.60 and 0.42 MPa, each +- 0.02 MPa, at the full service braking (vol. 1A p. 63, the cylinders of 9")
	constexpr double tolerance{0.2}; // [bar]
	CHECK(std::abs(fast - 6.0) <= tolerance);
	CHECK(std::abs(between - 6.0) <= tolerance);
	CHECK(std::abs(slow - 4.2) <= tolerance);
	CHECK(std::abs(rising - 4.2) <= tolerance);
}

// the vehicle held at the speed [km/h] with the lever of the rheostatic brake at the share given of its way, long enough
// for the time relay and the effort to settle
void brake_held(test::driven const &Driven, vehicle &Loco, double const Speed, double const Lever) {
	make_ready(Driven);
	test::HoldSpeed(Driven, Speed, 5.0);
	REQUIRE(Loco->DynamicBrakeLevelSet(Lever));
	test::HoldSpeed(Driven, Speed, 10.0);
}

TEST_CASE("sp32: the rheostatic brake gives the force and the currents of the model") {
	// the model (HamulecED): the lever, the speed [km/h], the force [kN], the current of a resistor [A]
	// and that of the fields [A]. the windings at the resistance the model has them at
	struct point {
		double lever;
		double speed;
		double force;
		double current;
		double field;
	};
	constexpr std::array points{
	    point{1.0, 30.0, 94.9, 560.0, 820.0}, point{1.0, 50.0, 122.3, 820.0, 584.0}, point{1.0, 100.0, 63.8, 820.0, 208.0},
	    point{0.5, 30.0, 50.9, 407.0, 410.0}, point{0.5, 80.0, 78.3, 820.0, 273.0},  point{0.125, 60.0, 12.0, 255.0, 102.0},
	};
	test::scratch_folder const folder{"sp32_brake"};
	for (auto const &[lever, speed, force, current, field] : points) {
		CAPTURE(lever);
		CAPTURE(speed);
		vehicle loco{definition::source(sp32_warm(folder)), 0.0, "sp32", 1};
		auto const driven{test::driving(loco)};
		brake_held(driven, loco, speed, lever);
		auto const &brake{circuit_of(loco).brake};
		MESSAGE(lever, " of the lever at ", speed, " km/h: ", 0.001 * loco->DEDynamicBrake.force, " kN (model ", force, "), resistors ", brake.Current(0), " A (", current,
		        "), fields ", brake.FieldCurrent(), " A (", field, "), ", 0.001 * brake.ResistorPower(), " kW in the resistors");
		CHECK(brake.IsBraking());
		// within 4 %, or the 1.5 kN the losses of the motors differ by: the model has them by the square of the current
		// whatever the speed, the motor of TractionMotor: by its cube and with the speed
		CHECK(std::abs(0.001 * loco->DEDynamicBrake.force - force) <= std::max(0.04 * force, 1.5));
		CHECK(brake.Current(0) == doctest::Approx(current).epsilon(0.03));
		CHECK(brake.Current(1) == doctest::Approx(brake.Current(0)).epsilon(0.001));
		CHECK(brake.FieldCurrent() == doctest::Approx(field).epsilon(0.04));
		CHECK(brake.Current(0) <= 820.0 + 0.5);
		CHECK(loco->Ft() < 0.0);
		CHECK(loco->brakes.electrodynamic.on);
	}
}

TEST_CASE("sp32: braking, the alternator feeds the fields, the ammeters show the resistors and their fans run") {
	vehicle loco{definition::source(sp32_fiz), 0.0, "sp32", 1};
	auto const driven{test::driving(loco)};
	brake_held(driven, loco, 60.0, 1.0);
	auto const &circuit{circuit_of(loco)};
	REQUIRE(circuit.brake.IsBraking());
	// the fields of the four motors in series on the alternator: a few volts a motor, the engine idling under their load
	CHECK(circuit.Current() == doctest::Approx(circuit.brake.FieldCurrent()));
	CHECK(circuit.Voltage() > 5.0);
	CHECK(circuit.Voltage() < 60.0);
	CHECK(circuit.ShaftPower() == doctest::Approx(circuit.Voltage() * circuit.Current() / circuit.alternator.config.efficiency));
	CHECK(60.0 * loco->enrot == doctest::Approx(750.0).epsilon(0.03));
	CHECK(loco->DieselCircuit()->AmmeterCurrent(1) == doctest::Approx(820.0).epsilon(0.01));
	CHECK(loco->DieselCircuit()->AmmeterCurrent(2) == doctest::Approx(820.0).epsilon(0.01));
	CHECK(loco->DieselCircuit()->AmmeterCurrent(0) == doctest::Approx(circuit.brake.FieldCurrent()));
	CHECK(loco->Im == doctest::Approx(820.0).epsilon(0.01));
	// 820 A in the 1.159 ohm of a resistor are the 950 V its fans have their rated speed at
	CHECK(circuit.brake.FanSpeed() == doctest::Approx(1.0).epsilon(0.01));
	// the lever back, the effort gone after it (EDBrakeRate): no current, no fans
	REQUIRE(loco->DynamicBrakeLevelSet(0.0));
	test::HoldSpeed(driven, 60.0, 3.0);
	CHECK_FALSE(circuit.brake.IsBraking());
	CHECK(circuit.brake.Current(0) == 0.0);
	CHECK(circuit.brake.FanSpeed() == 0.0);
	CHECK(loco->DEDynamicBrake.force == 0.0);
	CHECK_FALSE(loco->brakes.electrodynamic.on);
}

TEST_CASE("sp32: the rheostatic brake with the reverser against the travel, as the manual sets it") {
	// the manual (p. 139) wants the reverser against the direction of travel for this brake: the motors work against the
	// turning all the same, and the vehicle reports the force and the brake as on
	vehicle with{definition::source(sp32_fiz), 0.0, "sp32", 1};
	auto const drivenWith{test::driving(with)};
	brake_held(drivenWith, with, 60.0, 1.0);
	vehicle against{definition::source(sp32_fiz), 0.0, "sp32", 1};
	auto const drivenAgainst{test::driving(against)};
	brake_held(drivenAgainst, against, -60.0, 1.0);
	REQUIRE(circuit_of(against).brake.IsBraking());
	REQUIRE(with->DEDynamicBrake.force > 50000.0);
	CHECK(against->DEDynamicBrake.force == doctest::Approx(with->DEDynamicBrake.force).epsilon(0.001));
	CHECK(against->brakes.electrodynamic.on);
	// the force brakes: with the reverser forward and the vehicle running back it pushes forward
	CHECK(against->Ft() == doctest::Approx(-with->Ft()).epsilon(0.001));
	CHECK(against->Ft() > 0.0);
}

TEST_CASE("sp32: the time relays hold the change between driving and braking either way") {
	vehicle loco{definition::source(sp32_fiz), 0.0, "sp32", 1};
	auto const driven{test::driving(loco)};
	make_ready(driven);
	test::HoldSpeed(driven, 60.0, 5.0);
	auto const &circuit{circuit_of(loco)};
	REQUIRE(circuit.brake.config.switchDelay == doctest::Approx(2.0));
	REQUIRE(loco->DynamicBrakeLevelSet(1.0));
	test::HoldSpeed(driven, 60.0, 1.5);
	CHECK_FALSE(circuit.brake.IsBraking());
	CHECK(loco->DEDynamicBrake.force == 0.0);
	test::HoldSpeed(driven, 60.0, 1.0);
	CHECK(circuit.brake.IsBraking());
	CHECK(loco->DEDynamicBrake.force > 50000.0);
	// the lever back and the controller on its first position at once: the line contactors wait for the relay
	REQUIRE(loco->DynamicBrakeLevelSet(0.0));
	test::NotchUpHeld(driven, 1, 60.0);
	CHECK(circuit.Current() == doctest::Approx(0.0));
	test::HoldSpeed(driven, 60.0, 1.0);
	CHECK(circuit.Current() == doctest::Approx(0.0));
	test::HoldSpeed(driven, 60.0, 3.0);
	CHECK(circuit.Current() > 10.0);
	CHECK_FALSE(circuit.brake.HoldsTraction());
}

TEST_CASE("sp32: without RheostaticBrake: the lever brakes by the force of EDBrakeFmax and EDBrakePmax as before") {
	test::scratch_folder const folder{"sp32_lever"};
	// the speed [km/h] and the force at full effort [kN]: 138 kN up to 44 km/h, 1730 kW over it
	constexpr std::array braked{std::pair{50.0, 124.6}, std::pair{100.0, 62.3}};
	for (auto const &[speed, force] : braked) {
		CAPTURE(speed);
		vehicle loco{definition::source(sp32_changed(folder, {{"\nRheostaticBrake: ", "\n// "}})), 0.0, "sp32", 1};
		auto const driven{test::driving(loco)};
		brake_held(driven, loco, speed, 1.0);
		CHECK_FALSE(loco->DieselCircuitBrakes());
		CHECK(0.001 * loco->DEDynamicBrake.force == doctest::Approx(force).epsilon(0.01));
	}
	// a section without a resistor is told in the log and left out
	test::log_capture const log;
	vehicle loco{definition::source(sp32_changed(folder, {{"Resistance=1.159 ", ""}})), 0.0, "sp32", 1};
	CHECK_FALSE(loco->DieselCircuitBrakes());
	CHECK(test::Logged(log, "RheostaticBrake: needs Resistance and FieldCurrent"));
	// the file as it is says nothing of it
	test::log_capture const quiet;
	vehicle whole{definition::source(sp32_fiz), 0.0, "sp32", 1};
	CHECK(whole->DieselCircuitBrakes());
	CHECK_FALSE(test::Logged(quiet, "RheostaticBrake"));
}

TEST_CASE("sp32: a snapshot keeps the time relays of the rheostatic brake, one of a build without them is still read") {
	test::reseed_random();
	vehicle first{definition::source(sp32_fiz), 0.0, "sp32", 1};
	auto const driving_first{test::driving(first)};
	make_ready(driving_first);
	test::HoldSpeed(driving_first, 60.0, 5.0);
	REQUIRE(first->DynamicBrakeLevelSet(1.0));
	test::HoldSpeed(driving_first, 60.0, 1.0);
	REQUIRE_FALSE(circuit_of(first).brake.IsBraking());
	auto const saved{test::SnapshotOf(first.physics())};

	test::reseed_random();
	vehicle second{definition::source(sp32_fiz), 0.0, "sp32", 1};
	simulation::snapshot::apply_mover(second.physics(), saved);
	CHECK(circuit_of(second).brake.Save().waited == doctest::Approx(circuit_of(first).brake.Save().waited));
	CHECK(circuit_of(second).brake.Save().waited > 0.5);
	auto const driving_second{test::driving(second)};
	test::HoldSpeed(driving_first, 60.0, 0.5);
	test::HoldSpeed(driving_second, 60.0, 0.5);
	CHECK_FALSE(circuit_of(second).brake.IsBraking());
	test::HoldSpeed(driving_first, 60.0, 3.0);
	test::HoldSpeed(driving_second, 60.0, 3.0);
	CHECK(circuit_of(second).brake.IsBraking());
	CHECK(second->Ft() == doctest::Approx(first->Ft()).epsilon(1e-4));

	// the numbers of the circuit alone, then with what the vehicle writes after them: 9 or 10 numbers
	using physics::sp32::MainCircuit;
	auto const *circuit{first->DieselCircuit()};
	auto const numbers{circuit->SaveNumbers()};
	constexpr auto before{MainCircuit::stateSize + MainCircuit::outcomeSize};
	REQUIRE(numbers.size() == before + MainCircuit::brakeSize);
	for (auto const after : {std::size_t{0}, std::size_t{9}, std::size_t{10}}) {
		CAPTURE(after);
		std::vector old(numbers.begin(), numbers.begin() + static_cast<std::ptrdiff_t>(before));
		old.resize(before + after, 0.0);
		CHECK(circuit->NumbersOf(old).count == before);
		auto now{numbers};
		now.resize(numbers.size() + after, 0.0);
		CHECK(circuit->NumbersOf(now).count == numbers.size());
	}
}

TEST_CASE("sp32: restored from a snapshot with a stage of field shunting in, it runs on as the one it was saved from") {
	test::reseed_random();
	vehicle first{definition::source(sp32_fiz), 0.0, "sp32", 1};
	auto const driving_first{test::driving(first)};
	make_ready(driving_first);
	test::NotchUpHeld(driving_first, 16, 40.0);
	test::HoldSpeed(driving_first, 40.0, 15.0);
	for (auto step{0}; step <= 200; ++step) {
		test::HoldSpeed(driving_first, 40.0 + 0.1 * step, 0.1);
	}
	test::HoldSpeed(driving_first, 60.0, 4.0);
	REQUIRE(circuit_of(first).Stage() == 1);
	auto const saved{test::SnapshotOf(first.physics())};

	test::reseed_random();
	vehicle second{definition::source(sp32_fiz), 0.0, "sp32", 1};
	simulation::snapshot::apply_mover(second.physics(), saved);
	CHECK(circuit_of(second).Stage() == 1);
	CHECK(circuit_of(second).Voltage() == circuit_of(first).Voltage());
	CHECK(circuit_of(second).Current() == circuit_of(first).Current());
	CHECK(circuit_of(second).regulator.Excitation() == circuit_of(first).regulator.Excitation());
	auto const state_first{circuit_of(first).voltageRelays.Save()};
	auto const state_second{circuit_of(second).voltageRelays.Save()};
	CHECK(state_second.sinceChange == doctest::Approx(state_first.sinceChange));
	auto const driving_second{test::driving(second)};
	for (int i = 0; i < 10; ++i) {
		test::HoldSpeed(driving_first, 60.0, step_time);
		test::HoldSpeed(driving_second, 60.0, step_time);
		CAPTURE(i);
		CHECK(second->Ft() == doctest::Approx(first->Ft()).epsilon(1e-6));
		CHECK(second->enrot == doctest::Approx(first->enrot).epsilon(1e-6));
	}
}

TEST_CASE("sp32: an alternator without what it needs is told in the log and left out") {
	test::scratch_folder const folder{"sp32_missing"};
	{
		// one row is no characteristic
		auto text{definition::source(sp32_fiz).text()};
		std::erase(text, '\r');
		auto const from{text.find("\nAlternatorLimit:\n") + 1};
		auto const to{text.find("END-ALT")};
		REQUIRE(from != 0);
		REQUIRE(to != std::string::npos);
		text.replace(from, to - from, "AlternatorLimit:\n0 950\n");
		test::log_capture log;
		vehicle loco{definition::source(folder.write("one_row.fiz", text)), 0.0, "sp32", 1};
		CHECK_FALSE(circuit_of(loco).IsDefined());
		CHECK(test::Logged(log, "AlternatorLimit:"));
	}
	{
		// currents which don't rise
		test::log_capture log;
		vehicle loco{definition::source(sp32_changed(folder, {{"\nAlternatorLimit:\n", "\nAlternatorLimit:\n500 900\n"}})), 0.0, "sp32", 1};
		CHECK(test::Logged(log, "AlternatorLimit"));
	}
	{
		// the relays let go over the voltage they pick up at: no OffVoltage, a stage goes out with the excitation only
		test::log_capture log;
		vehicle loco{definition::source(sp32_changed(folder, {{"OffVoltage=600", "OffVoltage=900"}})), 0.0, "sp32", 1};
		CHECK(circuit_of(loco).voltageRelays.config.offVoltage == 0.0);
		CHECK(test::Logged(log, "OffVoltage"));
	}
	{
		// an efficiency of nothing
		test::log_capture log;
		vehicle loco{definition::source(sp32_changed(folder, {{"Efficiency=0.955", "Efficiency=0"}})), 0.0, "sp32", 1};
		CHECK(circuit_of(loco).alternator.config.efficiency == doctest::Approx(1.0));
		CHECK(test::Logged(log, "Efficiency"));
	}
	{
		// stages of field shunting and no voltage for their relays
		test::log_capture log;
		vehicle loco{definition::source(sp32_changed(folder, {{"OnVoltage=870 ", ""}})), 0.0, "sp32", 1};
		CHECK(circuit_of(loco).IsDefined());
		CHECK(test::Logged(log, "need OnVoltage of FieldWeakening:"));
	}
	{
		// the file as it is says nothing of the relays
		test::log_capture log;
		vehicle loco{definition::source(sp32_fiz), 0.0, "sp32", 1};
		CHECK_FALSE(test::Logged(log, "OnVoltage"));
	}
}

TEST_CASE("sp32: half an hour on the last position keeps the water and the oil where the manual has them") {
	vehicle loco{definition::source(sp32_fiz), 0.0, "sp32", 1};
	auto const driven{test::driving(loco)};
	auto const &heat{loco->diesel.heat};
	make_ready(driven);
	test::NotchUpHeld(driven, 16, 60.0);
	test::HoldSpeed(driven, 60.0, 20.0 * 60.0);
	std::array<std::pair<float, float>, 3> ranges{{{1000.f, 0.f}, {1000.f, 0.f}, {1000.f, 0.f}}};
	test::HoldSpeed(driven, 60.0, 10.0 * 60.0, [&heat, &ranges](double) {
		std::array const now{heat.temperatura1, heat.temperatura2, heat.To};
		for (std::size_t i = 0; i < now.size(); ++i) {
			ranges[i] = {std::min(ranges[i].first, now[i]), std::max(ranges[i].second, now[i])};
		}
	});
	MESSAGE("water ", ranges[0].first, "-", ranges[0].second, ", circuit B ", ranges[1].first, "-", ranges[1].second, ", oil ", ranges[2].first, "-", ranges[2].second, " degrees");
	// the water at 75-83 degrees and the oil at 80-90 (vol. 2 p. 17), circuit B at 61-68 (p. 79)
	CHECK(ranges[0].first >= 73.f);
	CHECK(ranges[0].second <= 83.f);
	CHECK(ranges[1].first >= 59.f);
	CHECK(ranges[1].second <= 70.f);
	CHECK(ranges[2].first >= 80.f);
	CHECK(ranges[2].second <= 91.f);
	CHECK_FALSE(heat.PA);
	CHECK_FALSE(circuit_of(loco).IsIdleForced());
	CHECK(loco->Ft() > 40000.0);
	// the oil of the running engine between 0.3 and 0.6 MPa
	CHECK(loco->OilPump.pressure == doctest::Approx(0.6).epsilon(0.02));
}

TEST_CASE("sp32: the water too hot picks the fault relay up: no drive, the engine idling") {
	vehicle loco{definition::source(sp32_fiz), 0.0, "sp32", 1};
	auto const driven{test::driving(loco)};
	auto &heat{loco->diesel.heat};
	make_ready(driven);
	test::NotchUpHeld(driven, 16, 40.0);
	test::HoldSpeed(driven, 40.0, 20.0);
	REQUIRE(loco->Ft() > 40000.0);
	CHECK_FALSE(circuit_of(loco).IsIdleForced());
	// over WaterMaxTemperature=90
	heat.Twy = 93.f;
	heat.Tsr = 93.f;
	heat.temperatura1 = 93.f;
	test::HoldSpeed(driven, 40.0, 20.0);
	CHECK(circuit_of(loco).IsIdleForced());
	CHECK(circuit_of(loco).IdleCauses().waterTemperature);
	// the motors turn without current, their losses alone hold the wheels back
	CHECK(circuit_of(loco).Current() == doctest::Approx(0.0));
	CHECK(std::abs(loco->Ft()) < 1500.0);
	CHECK(60.0 * loco->enrot == doctest::Approx(750.0).epsilon(0.03));
	CHECK(loco->lineBreaker.IsClosed());
}

TEST_CASE("sp32: the blowers of the traction motors run with the drive and stop after it") {
	vehicle loco{definition::source(sp32_fiz), 0.0, "sp32", 1};
	auto const driven{test::driving(loco)};
	make_ready(driven);
	test::HoldSpeed(driven, 0.0, 30.0);
	CHECK(loco->MotorBlowers[0].revolutions == doctest::Approx(0.0));
	test::NotchUpHeld(driven, 4, 20.0);
	test::HoldSpeed(driven, 20.0, 30.0);
	CHECK(loco->MotorBlowers[0].revolutions == doctest::Approx(2850.0).epsilon(0.01));
	CHECK(loco->MotorBlowers[1].revolutions == doctest::Approx(2850.0).epsilon(0.01));
	while (loco->MainCtrlPowerPos() > 0) {
		loco->DecMainCtrl(1);
	}
	test::HoldSpeed(driven, 0.0, 60.0);
	CHECK(loco->MotorBlowers[0].revolutions == doctest::Approx(0.0));
}

TEST_CASE("sp32: started cold, the engine waits for the heater to bring the water to 40 degrees") {
	vehicle loco{definition::source(sp32_fiz), 0.0, "sp32", 1};
	loco->dizel_HeatSet(5.f);
	auto const driven{test::driving(loco)};
	auto time{0.0};
	while (false == loco->lineBreaker.IsClosed() && time < 3600.0) {
		static_cast<void>(test::start_up(driven, level, 30.0));
		if (time == 0.0) {
			CHECK_FALSE(loco->lineBreaker.IsClosed());
			CHECK(loco->WaterHeater.is_active);
		}
		time += 30.0;
	}
	MESSAGE("from 5 degrees the engine starts after ", time / 60.0, " min of the heater, water ", loco->diesel.heat.temperatura1);
	CHECK(loco->lineBreaker.IsClosed());
	CHECK(loco->diesel.heat.temperatura1 >= 35.f);
	CHECK(time < 30.0 * 60.0);
}

TEST_CASE("sp32: the rest of the equipment reads from the file") {
	vehicle loco{definition::source(sp32_fiz), 0.0, "sp32", 1};
	CHECK(loco->wipers.config.positions == 3);
	CHECK(loco->wipers.config.drive == physics::WiperDrive::pneumatic);
	CHECK(loco->wipers.config.schemes[2].mask == 15);
	CHECK(loco->OilPump.start_type == start_t::automatic);
	CHECK(loco->FuelPump.start_type == start_t::automatic);
	CHECK(loco->WaterPump.start_type == start_t::battery);
	CHECK(loco->MotorBlowers[0].start_type == start_t::automatic);
	CHECK(loco->diesel.heat.auxiliary_water_circuit);
	CHECK(loco->diesel.heat.water.config.temp_max == doctest::Approx(90.0));
	CHECK(loco->diesel.heat.oil.config.temp_max == doctest::Approx(95.0));
	CHECK(circuit_of(loco).config.idleOnTemperature);
}
