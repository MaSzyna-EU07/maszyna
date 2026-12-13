#include "stdafx.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <functional>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "doctest.h"
#include "drive.h"
#include "logcapture.h"
#include "physics/components/dieselcircuit.h"
#include "scratch.h"
#include "simulation/simulationsnapshot.h"
#include "simulation/simulationsnapshotmover.h"

// the SP32 as this branch proposes it: docs/sp32_v1/sp32.fiz itself, read by the parser of the game, with the main circuit
// of its own parts (physics/components/dieselcircuit.h) on an alternator with a rectifier, against the maker's manual
// ("Obsluga i utrzymanie lokomotywy spalinowej serii SP32") and the physics model built from it (Python), as
// docs/sp32-physics.md describes

using test::definition;
using test::vehicle;

namespace {

constexpr char const *sp32_fiz{"docs/sp32_v1/sp32.fiz"};
constexpr double step_time{0.01};
test::track const level{0.15, 0.0};

// the vehicle's speed held, as on a roller rig, with the vigilance acknowledged once a second
void hold_speed(test::driven const &Driven, double const Speed, double const Seconds, std::function<void(double)> const &Each = {}) {
	auto const steps{static_cast<int>(std::lround(Seconds / step_time))};
	auto const steps_a_second{static_cast<int>(std::lround(1.0 / step_time))};
	for (int i = 0; i < steps; ++i) {
		if (i % steps_a_second == 0 && Driven.cab.SecuritySystem.is_blinking()) {
			Driven.cab.SecuritySystemReset();
		}
		Driven.controlling.SetSpeedForTest(Speed);
		Driven.run(step_time, level);
		if (Each) {
			Each((i + 1) * step_time);
		}
	}
}

// started, the brakes released, forward
void make_ready(test::driven const &Driven) {
	REQUIRE(test::start_up(Driven, level));
	test::release_brakes(Driven.cab);
	for (int i = 0; i < 3 && Driven.controlling.DirActive <= 0; ++i) {
		Driven.controlling.DirectionForward();
	}
	// the pressure switch lets the line contactors close only with the cylinders let off
	for (int i = 0; i < 60 && Driven.controlling.brakes.cylinderPressure > 0.3; ++i) {
		test::drive(Driven, level, 1.0);
	}
	REQUIRE(Driven.controlling.brakes.cylinderPressure <= 0.3);
}

// the controller up to the position, two positions a second, with the speed held
void notch_up_held(test::driven const &Driven, int const Position, double const Speed) {
	auto &loco{Driven.controlling};
	for (int i = 0; i < 200 && loco.MainCtrlPowerPos() < Position; ++i) {
		loco.IncMainCtrl(1);
		hold_speed(Driven, Speed, 0.5);
	}
}

// the mean of a value over the seconds of a run at the speed held
double mean_held(test::driven const &Driven, double const Speed, double const Seconds, std::function<double()> const &Value) {
	auto sum{0.0};
	auto count{0};
	hold_speed(Driven, Speed, Seconds, [&sum, &count, &Value](double) {
		sum += Value();
		++count;
	});
	return sum / count;
}

// docs/sp32_v1/sp32.fiz with each text of Changes found in it put the other way, written to the folder; the path of the copy.
// the copy's lines end in \n whatever the checkout gave the file
std::string sp32_changed(test::scratch_folder const &Folder, std::vector<std::pair<std::string, std::string>> const &Changes) {
	auto text{definition::source(sp32_fiz).text()};
	std::erase(text, '\r');
	for (auto const &[from, to] : Changes) {
		auto const at{text.find(from)};
		REQUIRE(at != std::string::npos);
		text.replace(at, from.size(), to);
	}
	return Folder.write("sp32.fiz", text);
}

// the file with the windings of the motors at the resistance of their continuous rating from the start, as the model has
// them: the file gives it at 135 degrees, and a test begins with them at the temperature of the air
std::string sp32_warm(test::scratch_folder const &Folder) {
	return sp32_changed(Folder, {{"ResistanceTemp=135", "ResistanceTemp=20"}});
}

// the entry of the vehicle in a snapshot, as a reader of the file gets it
simulation::snapshot::record snapshot_of(physics::Vehicle const &Vehicle) {
	simulation::snapshot::record entry{"vehicle", Vehicle.Name};
	simulation::snapshot::capture_mover(entry, Vehicle);
	simulation::snapshot::document document;
	document.add("snapshot", "1");
	document.records.emplace_back(entry);
	auto const read{simulation::snapshot::parse(simulation::snapshot::to_text(document))};
	REQUIRE(read.problems.empty());
	REQUIRE(read.records.size() == 2);
	return read.records[1];
}

// whether a line logged has the text
bool logged(test::log_capture const &Log, std::string_view const Text) {
	auto const lines{Log.lines()};
	return std::ranges::any_of(lines, [Text](std::string const &Line) { return Line.find(Text) != std::string::npos; });
}

// the alternator at its revolutions and a share of its excitation, as what feeds the groups
class alternator_source final : public physics::MotorGroups::Source {
  public:
	alternator_source(physics::RectifiedAlternator const &Alternator, double const Rpm, double const Excitation) : alternator{Alternator}, rpm{Rpm}, excitation{Excitation} {}
	double Voltage(double const Current) const override { return alternator.Voltage(rpm, excitation, Current); }
	double Slope(double const Current) const override { return alternator.Slope(rpm, excitation, Current); }
	double OpenVoltage() const override { return alternator.Voltage(rpm, excitation, 0.0); }

  private:
	physics::RectifiedAlternator const &alternator;
	double rpm;
	double excitation;
};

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
	auto const &circuit{loco->Circuit()};
	REQUIRE(circuit.IsDefined());
	CHECK_FALSE(circuit.generator.config.enabled);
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
	CHECK(circuit.regulator.config.steps.size() == 41);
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
	CHECK_FALSE(logged(log, "the vehicle runs without it"));
}

TEST_CASE("sp32 alternator: the voltage goes by the limiting characteristic, the revolutions and the excitation") {
	vehicle loco{definition::source(sp32_fiz), 0.0, "sp32", 1};
	auto const &alternator{loco->Circuit().alternator};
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
	CHECK(alternator.Voltage(1500.0, 1.0, -1.0) == doctest::Approx(950.0 + physics::RectifiedAlternator::blockingResistance));
	// the shaft carries the power of the terminals and the losses
	CHECK(alternator.ShaftPower(500.0, 1700.0) == doctest::Approx(500.0 * 1700.0 / 0.955));
	CHECK(alternator.ShaftPower(500.0, -1.0) == doctest::Approx(0.0));
}

TEST_CASE("sp32 circuit: the groups of motors on the alternator, against the physics model") {
	vehicle loco{definition::source(sp32_fiz), 0.0, "sp32", 1};
	auto const &circuit{loco->Circuit()};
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
		physics::MotorGroups groups;
		groups.config = circuit.groups.config;
		// the windings at the temperature the file gives their resistance at, as the model has them
		physics::MotorGroups::State state;
		state.temperatures.fill(135.0);
		groups.Restore(state);
		physics::MotorGroups::Inputs in;
		in.stage = at.stage;
		in.dt = 1e9; // steady: no inductance
		in.closed = {true, true, false, false};
		in.ambient = 135.0;
		in.omega.fill(at.speed / 3.6 / (1.1 / 2.0) * 4.6);
		alternator_source const source{circuit.alternator, at.rpm, at.excitation};
		auto const result{groups.Update(in, source, circuit.motor)};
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
	physics::FieldVoltageRelays relays;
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
	physics::FieldRegulator regulator;
	regulator.config.steps.assign(41, 0.0);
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
	CHECK(loco->Circuit().Current() == doctest::Approx(0.0));
	CHECK(loco->Ft() == doctest::Approx(0.0));
	CHECK(loco->Circuit().regulator.Excitation() == doctest::Approx(0.0));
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
		notch_up_held(driven, 16, from);
		REQUIRE(loco->IsMainCtrlMaxPowerPos());
		hold_speed(driven, from, 15.0);
		for (int step = 1; step <= 20; ++step) {
			hold_speed(driven, std::lerp(from, point.speed, step / 20.0), (point.speed - from) / 20.0);
		}
		hold_speed(driven, point.speed, 25.0);
		auto const force{0.001 * mean_held(driven, point.speed, 5.0, [&loco] { return loco->Ft(); })};
		auto const &circuit{loco->Circuit()};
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
		notch_up_held(driven, 16, from);
		hold_speed(driven, from, 15.0);
		for (int step = 1; step <= 20; ++step) {
			hold_speed(driven, std::lerp(from, point.speed, step / 20.0), (point.speed - from) / 20.0);
		}
		hold_speed(driven, point.speed, 25.0);
		auto const force{0.001 * mean_held(driven, point.speed, 5.0, [&loco] { return loco->Ft(); })};
		auto const &circuit{loco->Circuit()};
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
		notch_up_held(driven, position, 30.0);
		hold_speed(driven, 30.0, 40.0);
		auto const shaft{mean_held(driven, 30.0, 5.0, [&loco] { return loco->Governor().ShaftPower(); })};
		auto const &circuit{loco->Circuit()};
		MESSAGE("position ", position, ": ", 60.0 * loco->enrot, " rpm (set ", loco->DElist[position].RPM, "), engine ", shaft, " kW (schedule ", circuit.Schedule(position), "), ", circuit.Voltage(), " V, ",
		        circuit.Current(), " A, excitation ", circuit.regulator.Excitation(), ", rack ", loco->Governor().Rack(), ", ", 0.001 * loco->Ft(), " kN");
		// steady: the governor and the regulator don't hunt
		auto low{1e9};
		auto high{0.0};
		hold_speed(driven, 30.0, 10.0, [&low, &high, &loco](double) {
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
	notch_up_held(driven, 16, 30.0);
	hold_speed(driven, 30.0, 20.0);
	std::array<double, 3> in{};
	auto changes{0};
	auto stage{0};
	// 0.5 km/h a second
	for (auto step{0}; step <= 1300; ++step) {
		auto const speed{30.0 + 0.05 * step};
		hold_speed(driven, speed, 0.1);
		if (loco->Circuit().Stage() != stage) {
			stage = loco->Circuit().Stage();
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
		hold_speed(driven, 0.5, 0.25, [&greatest, &loco](double) { greatest = std::max(greatest, loco->Circuit().Current()); });
	}
	auto const &circuit{loco->Circuit()};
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
		if (loco->Circuit().Stage() != stage) {
			stage = loco->Circuit().Stage();
			++changes;
		}
		if (at60 == 0.0 && loco->V() * 3.6 >= 60.0) {
			at60 = time;
		}
	}
	MESSAGE("60 km/h after ", at60, " s, ", loco->V() * 3.6, " km/h after ", time, " s, stage ", loco->Circuit().Stage(), ", ", changes, " changes of stage");
	CHECK(at60 > 0.0);
	CHECK(loco->V() * 3.6 >= 98.0);
	CHECK(loco->Circuit().Stage() == 2);
	CHECK(changes == 2);
	CHECK_FALSE(loco->FuseFlag);
}

TEST_CASE("sp32: on R the second stage of the brake comes in over 60 km/h and stays until 50 km/h") {
	vehicle loco{definition::source(sp32_fiz), 0.0, "sp32", 1};
	auto const driven{test::driving(loco)};
	make_ready(driven);
	REQUIRE(loco->BrakeDelaySwitch(bdelay_R));
	hold_speed(driven, 80.0, 10.0);
	// the full service braking
	for (int i = 0; i < 4; ++i) {
		driven.cab.IncBrakeLevel();
	}
	hold_speed(driven, 80.0, 30.0);
	auto const fast{loco->brakes.cylinderPressure};
	hold_speed(driven, 55.0, 20.0);
	auto const between{loco->brakes.cylinderPressure};
	hold_speed(driven, 45.0, 30.0);
	auto const slow{loco->brakes.cylinderPressure};
	hold_speed(driven, 55.0, 20.0);
	auto const rising{loco->brakes.cylinderPressure};
	MESSAGE("cylinders at 80 km/h ", fast, " bar, at 55 km/h coming down ", between, ", at 45 km/h ", slow, ", at 55 km/h going up ", rising);
	CHECK(fast == doctest::Approx(6.0).epsilon(0.06));
	CHECK(between == doctest::Approx(6.0).epsilon(0.06));
	CHECK(slow == doctest::Approx(4.2).epsilon(0.06));
	CHECK(rising == doctest::Approx(4.2).epsilon(0.06));
}

TEST_CASE("sp32: the rheostatic brake gives the model's force") {
	// the speed [km/h] and the force of the model at full effort [kN]
	constexpr std::array braked{std::pair{50.0, 122.0}, std::pair{100.0, 64.0}};
	for (auto const &[speed, model] : braked) {
		CAPTURE(speed);
		vehicle loco{definition::source(sp32_fiz), 0.0, "sp32", 1};
		auto const driven{test::driving(loco)};
		make_ready(driven);
		hold_speed(driven, speed, 5.0);
		REQUIRE(loco->DynamicBrakeLevelSet(1.0));
		hold_speed(driven, speed, 10.0);
		MESSAGE(speed, " km/h: the rheostatic brake ", 0.001 * loco->DEDynamicBrake.force, " kN (model ", model, "), cylinders ", loco->brakes.cylinderPressure, " bar");
		CHECK(0.001 * loco->DEDynamicBrake.force == doctest::Approx(model).epsilon(0.03));
	}
}

TEST_CASE("sp32: restored from a snapshot with a stage of field shunting in, it runs on as the one it was saved from") {
	test::reseed_random();
	vehicle first{definition::source(sp32_fiz), 0.0, "sp32", 1};
	auto const driving_first{test::driving(first)};
	make_ready(driving_first);
	notch_up_held(driving_first, 16, 40.0);
	hold_speed(driving_first, 40.0, 15.0);
	for (auto step{0}; step <= 200; ++step) {
		hold_speed(driving_first, 40.0 + 0.1 * step, 0.1);
	}
	hold_speed(driving_first, 60.0, 4.0);
	REQUIRE(first->Circuit().Stage() == 1);
	auto const saved{snapshot_of(first.physics())};

	test::reseed_random();
	vehicle second{definition::source(sp32_fiz), 0.0, "sp32", 1};
	simulation::snapshot::apply_mover(second.physics(), saved);
	CHECK(second->Circuit().Stage() == 1);
	CHECK(second->Circuit().Voltage() == first->Circuit().Voltage());
	CHECK(second->Circuit().Current() == first->Circuit().Current());
	CHECK(second->Circuit().regulator.Excitation() == first->Circuit().regulator.Excitation());
	auto const state_first{first->Circuit().voltageRelays.Save()};
	auto const state_second{second->Circuit().voltageRelays.Save()};
	CHECK(state_second.sinceChange == doctest::Approx(state_first.sinceChange));
	auto const driving_second{test::driving(second)};
	for (int i = 0; i < 10; ++i) {
		hold_speed(driving_first, 60.0, step_time);
		hold_speed(driving_second, 60.0, step_time);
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
		CHECK_FALSE(loco->Circuit().IsDefined());
		CHECK(logged(log, "AlternatorLimit:"));
	}
	{
		// currents which don't rise
		test::log_capture log;
		vehicle loco{definition::source(sp32_changed(folder, {{"\nAlternatorLimit:\n", "\nAlternatorLimit:\n500 900\n"}})), 0.0, "sp32", 1};
		CHECK(logged(log, "AlternatorLimit"));
	}
	{
		// the relays let go over the voltage they pick up at: no OffVoltage, a stage goes out with the excitation only
		test::log_capture log;
		vehicle loco{definition::source(sp32_changed(folder, {{"OffVoltage=600", "OffVoltage=900"}})), 0.0, "sp32", 1};
		CHECK(loco->Circuit().voltageRelays.config.offVoltage == 0.0);
		CHECK(logged(log, "OffVoltage"));
	}
	{
		// an efficiency of nothing
		test::log_capture log;
		vehicle loco{definition::source(sp32_changed(folder, {{"Efficiency=0.955", "Efficiency=0"}})), 0.0, "sp32", 1};
		CHECK(loco->Circuit().alternator.config.efficiency == doctest::Approx(1.0));
		CHECK(logged(log, "Efficiency"));
	}
	{
		// stages of field shunting and no voltage for their relays
		test::log_capture log;
		vehicle loco{definition::source(sp32_changed(folder, {{"OnVoltage=870 ", ""}})), 0.0, "sp32", 1};
		CHECK(loco->Circuit().IsDefined());
		CHECK(logged(log, "need OnVoltage of FieldWeakening:"));
	}
	{
		// the file as it is says nothing of the relays
		test::log_capture log;
		vehicle loco{definition::source(sp32_fiz), 0.0, "sp32", 1};
		CHECK_FALSE(logged(log, "OnVoltage"));
	}
}

TEST_CASE("sp32: half an hour on the last position keeps the water and the oil where the manual has them") {
	vehicle loco{definition::source(sp32_fiz), 0.0, "sp32", 1};
	auto const driven{test::driving(loco)};
	auto const &heat{loco->diesel.heat};
	make_ready(driven);
	notch_up_held(driven, 16, 60.0);
	hold_speed(driven, 60.0, 20.0 * 60.0);
	std::array<std::pair<float, float>, 3> ranges{{{1000.f, 0.f}, {1000.f, 0.f}, {1000.f, 0.f}}};
	hold_speed(driven, 60.0, 10.0 * 60.0, [&heat, &ranges](double) {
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
	CHECK_FALSE(loco->Circuit().IsIdleForced());
	CHECK(loco->Ft() > 40000.0);
	// the oil of the running engine between 0.3 and 0.6 MPa
	CHECK(loco->OilPump.pressure == doctest::Approx(0.6).epsilon(0.02));
}

TEST_CASE("sp32: the water too hot picks the fault relay up: no drive, the engine idling") {
	vehicle loco{definition::source(sp32_fiz), 0.0, "sp32", 1};
	auto const driven{test::driving(loco)};
	auto &heat{loco->diesel.heat};
	make_ready(driven);
	notch_up_held(driven, 16, 40.0);
	hold_speed(driven, 40.0, 20.0);
	REQUIRE(loco->Ft() > 40000.0);
	CHECK_FALSE(loco->Circuit().IsIdleForced());
	// over WaterMaxTemperature=90
	heat.Twy = 93.f;
	heat.Tsr = 93.f;
	heat.temperatura1 = 93.f;
	hold_speed(driven, 40.0, 20.0);
	CHECK(loco->Circuit().IsIdleForced());
	CHECK(loco->Circuit().IdleCauses().waterTemperature);
	// the motors turn without current, their losses alone hold the wheels back
	CHECK(loco->Circuit().Current() == doctest::Approx(0.0));
	CHECK(std::abs(loco->Ft()) < 1500.0);
	CHECK(60.0 * loco->enrot == doctest::Approx(750.0).epsilon(0.03));
	CHECK(loco->lineBreaker.IsClosed());
}

TEST_CASE("sp32: the blowers of the traction motors run with the drive and stop after it") {
	vehicle loco{definition::source(sp32_fiz), 0.0, "sp32", 1};
	auto const driven{test::driving(loco)};
	make_ready(driven);
	hold_speed(driven, 0.0, 30.0);
	CHECK(loco->MotorBlowers[0].revolutions == doctest::Approx(0.0));
	notch_up_held(driven, 4, 20.0);
	hold_speed(driven, 20.0, 30.0);
	CHECK(loco->MotorBlowers[0].revolutions == doctest::Approx(2850.0).epsilon(0.01));
	CHECK(loco->MotorBlowers[1].revolutions == doctest::Approx(2850.0).epsilon(0.01));
	while (loco->MainCtrlPowerPos() > 0) {
		loco->DecMainCtrl(1);
	}
	hold_speed(driven, 0.0, 60.0);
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
	CHECK(loco->Circuit().config.idleOnTemperature);
}
