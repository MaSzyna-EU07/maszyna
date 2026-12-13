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
#include "physics/components/dieselgovernor.h"
#include "physics/components/sm41/maincircuit.h"
#include "scratch.h"
#include "simulation/simulationsnapshot.h"
#include "simulation/simulationsnapshotmover.h"

// the SM41 of dynamic/pkp/sm41_v1 as this branch proposes it for the SVN: docs/sm41_v1/sm41.fiz itself, read by the parser
// of the game, with the main circuit of its own parts excited by an exciter with a carbon-pile regulator
// (physics/components/exciterregulation.h) and the governor with steps of the fill, against the books (S. Bolewski,
// "Lokomotywy spalinowe serii SM40 i SM41", WKiL 1968: A; "Obsluga i utrzymanie lokomotywy spalinowej serii SM41", COBiRTK
// 1966: B) and the physics model built from them, as docs/sm41-physics.md describes

using test::definition;
using test::vehicle;

namespace {

constexpr char const *sm41_fiz{"docs/sm41_v1/sm41.fiz"};
constexpr double step_time{0.01};
test::track const level{0.15, 0.0};
constexpr double kilogram_force{9.80665};
// the positions of the controller: 0, S, X, 1a-1d, 2-6, 7a-7i
constexpr int position_s{1};
constexpr int position_x{2};
constexpr int position_1a{3};
constexpr int position_1d{6};
constexpr int position_2{7};
constexpr int position_7a{12};
constexpr int position_7i{20};

// the vehicle's speed held, as on a roller rig
void hold_speed(test::driven const &Driven, double const Speed, double const Seconds, std::function<void(double)> const &Each = {}) {
	auto const steps{static_cast<int>(std::lround(Seconds / step_time))};
	for (int i = 0; i < steps; ++i) {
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

// docs/sm41_v1/sm41.fiz with each text of Changes found in it put the other way, written to the folder; the path of the copy
std::string sm41_changed(test::scratch_folder const &Folder, std::vector<std::pair<std::string, std::string>> const &Changes) {
	auto text{definition::source(sm41_fiz).text()};
	std::erase(text, '\r');
	for (auto const &[from, to] : Changes) {
		auto const at{text.find(from)};
		REQUIRE(at != std::string::npos);
		text.replace(at, from.size(), to);
	}
	return Folder.write("sm41.fiz", text);
}

// whether a line logged has the text
bool logged(test::log_capture const &Log, std::string_view const Text) {
	auto const lines{Log.lines()};
	return std::ranges::any_of(lines, [Text](std::string const &Line) { return Line.find(Text) != std::string::npos; });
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

// the main circuit of the vehicle, the SM41's own; an empty one, if it has none
physics::sm41::DieselElectricCircuit const &circuit_of(vehicle &Loco) {
	static physics::sm41::DieselElectricCircuit const none;
	auto const *main{dynamic_cast<physics::sm41::MainCircuit const *>(Loco->DieselCircuit())};
	return main != nullptr ? main->Circuit() : none;
}

// the windings as after a run: those of the motors and of the generator at the temperatures given [deg C]. the books give
// their currents for a locomotive warmed up, the physics model its curves for 90 degrees
void warm(vehicle &Loco, double const Motors, double const Generator) {
	using physics::sm41::MainCircuit;
	using physics::sm41::MotorGroups;
	auto entry{snapshot_of(Loco.physics())};
	// the generator's temperature after its two field currents; the armatures' and the fields' of the motors after the
	// numbers of the circuit and the currents and the relays of the 4 groups
	auto circuit{simulation::snapshot::text_numbers(entry.text("dieselcircuit"))};
	REQUIRE(circuit.size() >= MainCircuit::stateSize + MainCircuit::outcomeSize);
	circuit[2] = Generator;
	std::fill_n(circuit.begin() + MainCircuit::stateScalars + 2 * MotorGroups::maxGroups, 2 * MotorGroups::maxMotors, Motors);
	entry.set("dieselcircuit", simulation::snapshot::numbers_text(circuit));
	simulation::snapshot::apply_mover(Loco.physics(), entry);
}

// the same of a circuit by itself
void warm(physics::sm41::DieselElectricCircuit &Circuit, double const Motors, double const Generator) {
	auto state{Circuit.Save()};
	state.groups.temperatures.fill(Motors);
	state.groups.fieldTemperatures.fill(Motors);
	state.generator.temperature = Generator;
	Circuit.Restore(state);
}

// the SM41 of the definition of the game's parts alone, for the circuit by itself
void define(physics::sm41::DieselElectricCircuit &Circuit, vehicle &Loco) {
	Circuit.motor.config = circuit_of(Loco).motor.config;
	Circuit.generator.config = circuit_of(Loco).generator.config;
	Circuit.groups.config = circuit_of(Loco).groups.config;
	Circuit.excitation.config = circuit_of(Loco).excitation.config;
	Circuit.shunting.config = circuit_of(Loco).shunting.config;
	Circuit.config = circuit_of(Loco).config;
}

// the motors turning as at the speed [km/h], those of the first bogie Faster [km/h] than the others
std::array<double, physics::sm41::MotorGroups::maxMotors> motor_speeds(double const Speed, double const Faster = 0.0) {
	std::array<double, physics::sm41::MotorGroups::maxMotors> omega{};
	for (std::size_t k = 0; k < 4; ++k) {
		omega[k] = (Speed + (k < 2 ? Faster : 0.0)) / 3.6 / 0.52 * 77.0 / 17.0;
	}
	return omega;
}

// the circuit alone on a position at a speed held, the engine held at the revolutions, for the seconds
void run_circuit(physics::sm41::DieselElectricCircuit &Circuit, int const Position, double const Rpm, std::array<double, physics::sm41::MotorGroups::maxMotors> const &Omega, double const Seconds,
                 std::array<bool, physics::sm41::MotorGroups::maxGroups> const &GroupsOut = {}) {
	physics::sm41::DieselElectricCircuit::Inputs in;
	in.position = Position;
	in.contactors = Position > 0;
	in.engineRevolutions = Rpm / 60.0;
	in.motorOmega = Omega;
	in.groupsOut = GroupsOut;
	in.dt = step_time;
	for (int i = 0; i < static_cast<int>(std::lround(Seconds / step_time)); ++i) {
		Circuit.Update(in);
	}
}

} // namespace

TEST_CASE("sm41: the file reads, with every part of its main circuit and of its governor") {
	vehicle loco{definition::source(sm41_fiz), 0.0, "sm41", 1};
	CHECK(loco->EngineType == TEngineType::DieselElectric);
	CHECK(loco->MainCtrlPosNo == 20);
	CHECK(loco->DElist[20].RPM == doctest::Approx(1100.0));
	CHECK(loco->NPoweredAxles() == 4);
	auto const &circuit{circuit_of(loco)};
	REQUIRE(circuit.IsDefined());
	REQUIRE(dynamic_cast<physics::sm41::MainCircuit const *>(loco->DieselCircuit()) != nullptr);
	REQUIRE(loco->DieselCircuitInCharge());
	CHECK(circuit.groups.config.groups == 2);
	CHECK(circuit.groups.config.inSeries == 2);
	CHECK(circuit.groups.config.byBogie);
	CHECK(circuit.groups.HasFieldsAhead());
	CHECK(circuit.groups.config.fieldShuntResistance == doctest::Approx(0.0045));
	CHECK(circuit.groups.config.bridgeResistance == doctest::Approx(0.002));
	CHECK(circuit.groups.config.overcurrent == doctest::Approx(1350.0));
	CHECK(circuit.groups.MotorOf(1, 0) == 2);
	CHECK(circuit.motor.config.froelichSlope == doctest::Approx(0.016594));
	CHECK(circuit.motor.config.fluxResidual == doctest::Approx(0.02));
	CHECK(circuit.generator.config.magnetisation.size() == 23);
	CHECK(circuit.generator.config.magnetisation.back().y == doctest::Approx(589.12));
	CHECK(circuit.generator.config.ironLoss.size() == 8);
	CHECK(circuit.generator.config.windingsFollowArmature);
	CHECK(circuit.generator.config.shuntOpenResistance == doctest::Approx(200.0));
	CHECK(circuit.excitation.config.magnetisation.size() == 21);
	CHECK(circuit.excitation.config.tachoFlux.size() == 11);
	CHECK(circuit.excitation.config.steps.size() == 21);
	CHECK(circuit.excitation.config.potentiometer == doctest::Approx(8.36));
	CHECK(circuit.excitation.config.tachoResistance == doctest::Approx(11.5466));
	CHECK(circuit.excitation.config.compliance == doctest::Approx(0.35));
	// the line contactors from X, the excitation from 1a, the last tap the whole potentiometer
	CHECK(circuit.ContactorsPosition() == position_x);
	CHECK_FALSE(circuit.excitation.StepOf(position_x).excited);
	CHECK(circuit.excitation.StepOf(position_1a).excited);
	CHECK(circuit.excitation.StepOf(position_7i).tapResistance == doctest::Approx(8.36));
	CHECK(circuit.shunting.config.pickupCurrent == doctest::Approx(16.0));
	CHECK(circuit.shunting.config.enginePosition == position_1d);
	CHECK(circuit.shunting.StandingCurrent(false) == doctest::Approx(1441.3).epsilon(0.001));
	CHECK(circuit.config.slipResetPosition == position_2);
	CHECK(circuit.config.oneGroupRack == doctest::Approx(0.6437));
	auto const &governor{loco->Governor()};
	REQUIRE(governor.config.enabled);
	REQUIRE(governor.HasFillSteps());
	CHECK(governor.config.droop == doctest::Approx(0.06));
	CHECK(governor.config.fillSteps.size() == 21);
	CHECK(governor.StepOf(position_s).noLoadRpm == doctest::Approx(900.0));
	CHECK(governor.StepOf(position_7i).rackStop == doctest::Approx(0.996329));
	CHECK(governor.config.partFills.size() == 2);
	CHECK(governor.config.partLoad.size() == governor.config.fullLoad.size());
	CHECK(governor.HasFuelMap());
	CHECK(loco->Wheelsets().config.enabled);
	CHECK(loco->Wheelsets().config.pivotHeight == doctest::Approx(0.75));
	CHECK(loco->Wheelsets().config.couplerHeight == doctest::Approx(1.055));
}

TEST_CASE("sm41 engine: the map of B p. 31 and 33, 600 KM at 1100 rpm with 175 g/KMh") {
	vehicle loco{definition::source(sm41_fiz), 0.0, "sm41", 1};
	auto const &governor{loco->Governor()};
	constexpr double horsepower{735.49875};
	auto const power{[&governor](double const Rack, double const Rpm) { return governor.Moment(Rack, Rpm) * Rpm * std::numbers::pi / 30.0 / horsepower; }};
	// the book's curves of the moment: 397 kGm at the full fill, 293 at 75 % and 175 at 50 % at 1100 rpm, 323 at 75 % and
	// 800 rpm. (its curves of the power, read off the same pages, are up to 3 % over these moments: 615, 463 and 277 KM)
	CHECK(governor.Moment(1.0, 1100.0) == doctest::Approx(397.0 * kilogram_force).epsilon(0.002));
	CHECK(governor.Moment(0.75, 1100.0) == doctest::Approx(293.0 * kilogram_force).epsilon(0.002));
	CHECK(governor.Moment(0.5, 1100.0) == doctest::Approx(175.0 * kilogram_force).epsilon(0.002));
	CHECK(governor.Moment(0.75, 800.0) == doctest::Approx(323.0 * kilogram_force).epsilon(0.002));
	// between the fills of the map in a straight line
	CHECK(governor.Moment(0.625, 1100.0) == doctest::Approx(234.0 * kilogram_force).epsilon(0.002));
	// 600 KM at 1100 rpm (B p. 14)
	CHECK(power(1.0, 1100.0) == doctest::Approx(600.0).epsilon(0.02));
	// no fuel, the friction alone
	CHECK(governor.Moment(0.0, 1100.0) == doctest::Approx(-133.3 * kilogram_force).epsilon(0.01));
	// the fuel for the work: 179.7 g/KMh at the full fill, 178.2 at 75 %, 207.6 at 50 %
	auto const consumption{[&governor, &power](double const Rack, double const Rpm) { return 1000.0 * governor.FuelRate(Rack, Rpm) / power(Rack, Rpm); }};
	CHECK(consumption(1.0, 1100.0) == doctest::Approx(179.7).epsilon(0.01));
	CHECK(consumption(0.75, 1100.0) == doctest::Approx(178.2).epsilon(0.01));
	CHECK(consumption(0.5, 1100.0) == doctest::Approx(207.6).epsilon(0.01));
	// the rack for a moment is that giving it
	CHECK(governor.Moment(governor.RackFor(2500.0, 900.0), 900.0) == doctest::Approx(2500.0).epsilon(0.001));
	// with a group of motors out the valve Tk holds the engine to about 360 KM at 1000 rpm
	CHECK(power(circuit_of(loco).config.oneGroupRack, 1000.0) == doctest::Approx(360.0).epsilon(0.01));
}

TEST_CASE("sm41 engine: under the least fill of a map giving that fill no moment the fuel is none, not a NaN") {
	vehicle loco{definition::source(sm41_fiz), 0.0, "sm41", 1};
	physics::DieselGovernor governor{loco->Governor()};
	REQUIRE(governor.HasFuelMap());
	// without DieselFullLoad: no friction, and the first fill of the map giving no moment at all
	governor.config.fullLoad.clear();
	for (auto &point : governor.config.partLoad) {
		point.moments[0] = 0.0;
	}
	auto const least{governor.config.partFills.front()};
	REQUIRE(governor.Moment(least, 1000.0) == doctest::Approx(0.0));
	auto const rate{governor.FuelRate(0.5 * least, 1000.0)};
	CHECK(std::isfinite(rate));
	CHECK(rate == doctest::Approx(0.0));
	// a moment under none there: no fuel under the least fill either, and none negative
	for (auto &point : governor.config.partLoad) {
		point.moments[0] = -100.0;
	}
	CHECK(governor.FuelRate(0.5 * least, 1000.0) == doctest::Approx(0.0));
}

TEST_CASE("sm41 circuit: the top of the generator's voltage, 510 V at 760 A with 13.2 A in its separate winding (B p. 15, 45)") {
	vehicle loco{definition::source(sm41_fiz), 0.0, "sm41", 1};
	physics::sm41::DieselElectricCircuit circuit;
	define(circuit, loco);
	// the test of B at the continuous rating: the windings at 105 degrees
	warm(circuit, 105.0, 105.0);
	// the piles let loose, as with the engine too little loaded to fall to the revolutions of its position; at the 1100 rpm
	// of 7i the tachogenerator gives the coil its 4 A, so they stay
	auto state{circuit.Save()};
	state.excitation.stroke = 1.0;
	circuit.Restore(state);
	// the motors at the speed at which they take 760 A at the top of the voltage
	auto speed{20.0};
	for (int i = 0; i < 40; ++i) {
		run_circuit(circuit, position_7i, 1100.0, motor_speeds(speed), 4.0);
		speed *= circuit.Current() / 760.0;
	}
	MESSAGE(speed, " km/h: ", circuit.Voltage(), " V, ", circuit.Current(), " A, IK ", circuit.generator.FieldCurrent(), " A, CD ", circuit.generator.ShuntCurrent(), " A, stroke ", circuit.excitation.EffectiveStroke());
	CHECK(circuit.Current() == doctest::Approx(760.0).epsilon(0.02));
	CHECK(circuit.excitation.EffectiveStroke() > 0.95);
	CHECK(circuit.Voltage() == doctest::Approx(510.0).epsilon(0.04));
	CHECK(circuit.generator.FieldCurrent() == doctest::Approx(13.2).epsilon(0.05));
	CHECK(circuit.generator.ShuntCurrent() == doctest::Approx(8.0).epsilon(0.06));
}

TEST_CASE("sm41 circuit: a bogie spinning drives a current through the bridge and picks the wheel-slip relay up") {
	vehicle loco{definition::source(sm41_fiz), 0.0, "sm41", 1};
	physics::sm41::DieselElectricCircuit circuit;
	define(circuit, loco);
	warm(circuit, 60.0, 60.0);
	// standing on 7g, as the book's test of the current the relay leaves
	constexpr int position_7g{18};
	run_circuit(circuit, position_7g, 1180.0, motor_speeds(0.0), 15.0);
	auto const before{circuit.Current()};
	// running: the bogies alike, no current in the bridge
	run_circuit(circuit, position_7g, 1100.0, motor_speeds(10.0), 15.0);
	REQUIRE_FALSE(circuit.groups.IsSlipping());
	CHECK(std::abs(circuit.groups.BridgeCurrent()) < 1.0);
	CHECK(circuit.groups.Current(0) == doctest::Approx(circuit.groups.Current(1)).epsilon(0.001));
	// the first bogie runs away, 2 km/h faster than the other
	run_circuit(circuit, position_7g, 1100.0, motor_speeds(10.0, 2.0), 0.2);
	MESSAGE("bridge ", circuit.groups.BridgeCurrent(), " A, groups ", circuit.groups.Current(0), " and ", circuit.groups.Current(1), " A, armatures ", circuit.groups.ArmatureCurrent(0), " and ",
	        circuit.groups.ArmatureCurrent(1), " A");
	// the armatures of the bogie spinning lose the current the bridge hands those of the other
	CHECK(circuit.groups.BridgeCurrent() > 265.0);
	CHECK(circuit.groups.ArmatureCurrent(0) < circuit.groups.ArmatureCurrent(1));
	CHECK(circuit.MotorMoment(0) < circuit.MotorMoment(2));
	CHECK_FALSE(circuit.groups.IsSlipping());
	run_circuit(circuit, position_7g, 1100.0, motor_speeds(10.0, 2.0), 0.3);
	CHECK(circuit.groups.IsSlipping());
	CHECK(circuit.IsSlipLatched());
	// the relay holds its resistor in the circuit of the exciter after the slip is over: standing again, the current is
	// about two thirds of what it was (the book: 1000-1350 A against 2000-2200 A; the physics model 1480 A)
	for (auto step = 40; step > 0; --step) {
		run_circuit(circuit, position_7g, 1100.0, motor_speeds(0.25 * step), 0.25);
	}
	run_circuit(circuit, position_7g, 1180.0, motor_speeds(0.0), 15.0);
	MESSAGE("standing on 7g with the resistor of the wheel-slip relay in: ", circuit.Current(), " A, before ", before, " A");
	CHECK_FALSE(circuit.groups.IsSlipping());
	CHECK(circuit.IsSlipLatched());
	CHECK(circuit.Current() < 0.8 * before);
	CHECK(circuit.Current() > 0.5 * before);
	// until the controller is back under position 2
	run_circuit(circuit, position_1d, 860.0, motor_speeds(10.0), 0.1);
	CHECK_FALSE(circuit.IsSlipLatched());
}

TEST_CASE("sm41 circuit: with BridgeDelay=0 the wheel-slip relay picks up with the current through the bridge only") {
	vehicle loco{definition::source(sm41_fiz), 0.0, "sm41", 1};
	physics::sm41::DieselElectricCircuit circuit;
	define(circuit, loco);
	circuit.groups.config.bridgeDelay = 0.0;
	warm(circuit, 60.0, 60.0);
	constexpr int position_7g{18};
	// the bogies alike: no current in the bridge, the relay stays down and puts no resistor in
	run_circuit(circuit, position_7g, 1100.0, motor_speeds(10.0), 15.0);
	CHECK(std::abs(circuit.groups.BridgeCurrent()) < 1.0);
	CHECK_FALSE(circuit.groups.IsSlipping());
	CHECK_FALSE(circuit.IsSlipLatched());
	// a bogie spinning: the relay picks up as soon as the bridge carries BridgeCurrent
	for (int i = 0; i < 100 && std::abs(circuit.groups.BridgeCurrent()) < circuit.groups.config.bridgeCurrent; ++i) {
		run_circuit(circuit, position_7g, 1100.0, motor_speeds(10.0, 2.0), step_time);
	}
	REQUIRE(std::abs(circuit.groups.BridgeCurrent()) >= circuit.groups.config.bridgeCurrent);
	CHECK(circuit.groups.IsSlipping());
}

TEST_CASE("sm41 circuit: the thermal relay takes the field shunting out, 1550 A in 10 s (A p. 183)") {
	physics::sm41::FieldShuntSequence shunting;
	shunting.config.pickupCurrent = 16.0;
	shunting.config.tripCurrent = 1550.0;
	shunting.config.tripCurrentOneGroup = 900.0;
	physics::sm41::FieldShuntSequence::Inputs in;
	in.excited = true;
	in.dt = step_time;
	// the relay Sr picks up: its valve cut at once, the first contactor 1.25 s later, the second 0.2 s after it
	in.fieldCurrent = 16.5;
	in.generatorCurrent = 700.0;
	auto first{0.0};
	auto second{0.0};
	for (int i = 1; i <= 300; ++i) {
		shunting.Update(in);
		if (i == 1) {
			CHECK(shunting.IsValveCut());
		}
		if (first == 0.0 && shunting.IsClosed(0)) {
			first = i * step_time;
		}
		if (second == 0.0 && shunting.IsClosed(1)) {
			second = i * step_time;
		}
	}
	CHECK(first == doctest::Approx(1.25).epsilon(0.02));
	CHECK(second - first == doctest::Approx(0.2).epsilon(0.1));
	// the field current falls with the shunting in: Sr drops out, the valve gets its air back, the contactors stay
	in.fieldCurrent = 5.0;
	shunting.Update(in);
	CHECK_FALSE(shunting.IsValveCut());
	CHECK(shunting.IsAnyClosed());
	// 1441 A it stands for good
	in.generatorCurrent = 1430.0;
	for (int i = 0; i < 6000; ++i) {
		shunting.Update(in);
	}
	CHECK(shunting.IsAnyClosed());
	// 1550 A take it out in 10 s
	shunting.Restore({.closed = {true, true}});
	in.generatorCurrent = 1550.0;
	auto tripped{0.0};
	for (int i = 1; i <= 2000 && tripped == 0.0; ++i) {
		shunting.Update(in);
		if (shunting.IsTripped()) {
			tripped = i * step_time;
		}
	}
	CHECK(tripped == doctest::Approx(10.0).epsilon(0.02));
	CHECK_FALSE(shunting.IsAnyClosed());
	// and it doesn't let the shunting in again while it is hot
	in.fieldCurrent = 17.0;
	in.generatorCurrent = 1300.0;
	shunting.Update(in);
	CHECK_FALSE(shunting.IsValveCut());
	// with a group of motors out, 900 A in 10 s
	shunting.Restore({.closed = {true, true}});
	in.oneGroup = true;
	in.fieldCurrent = 5.0;
	in.generatorCurrent = 900.0;
	tripped = 0.0;
	for (int i = 1; i <= 2000 && tripped == 0.0; ++i) {
		shunting.Update(in);
		if (shunting.IsTripped()) {
			tripped = i * step_time;
		}
	}
	CHECK(tripped == doctest::Approx(10.0).epsilon(0.02));
}

TEST_CASE("sm41 circuit: after the thermal relay lets the shunting in again, the time relay starts anew") {
	physics::sm41::FieldShuntSequence shunting;
	shunting.config.pickupCurrent = 16.0;
	shunting.config.tripCurrent = 1550.0;
	physics::sm41::FieldShuntSequence::Inputs in;
	in.excited = true;
	in.dt = step_time;
	// Sr picks up and stays up with the shunting in, the current trips the thermal relay
	in.fieldCurrent = 17.0;
	in.generatorCurrent = 1600.0;
	auto tripped{false};
	for (int i = 0; i < 4000 && false == tripped; ++i) {
		shunting.Update(in);
		tripped = shunting.IsTripped();
	}
	REQUIRE(tripped);
	CHECK_FALSE(shunting.IsAnyClosed());
	// it cools down with Sr still up: the first contactor 1.25 s after it lets the shunting in, not at once
	in.generatorCurrent = 700.0;
	auto reset{0.0};
	auto first{0.0};
	for (int i = 1; i <= 6000 && first == 0.0; ++i) {
		shunting.Update(in);
		if (reset == 0.0 && false == shunting.IsTripped()) {
			reset = i * step_time;
		}
		if (shunting.IsClosed(0)) {
			first = i * step_time;
		}
	}
	REQUIRE(reset > 0.0);
	CHECK(first - reset == doctest::Approx(1.25).epsilon(0.02));
}

TEST_CASE("sm41: started, the engine idles at about 470 rpm; on S it runs up without the contactors, on X they close without excitation") {
	vehicle loco{definition::source(sm41_fiz), 0.0, "sm41", 1};
	auto const driven{test::driving(loco)};
	make_ready(driven);
	hold_speed(driven, 0.0, 20.0);
	MESSAGE("idling at ", 60.0 * loco->enrot, " rpm, rack ", loco->Governor().Rack(), ", fuel ", loco->diesel.fuelConsumptionActual * 0.85, " kg/h");
	// the governor's first range is 450-520 rpm, the book's idling 470 (A p. 114; 440-510 in B)
	CHECK(60.0 * loco->enrot > 450.0);
	CHECK(60.0 * loco->enrot < 475.0);
	CHECK(circuit_of(loco).Current() == doctest::Approx(0.0));
	CHECK(loco->Ft() == doctest::Approx(0.0));
	CHECK(loco->diesel.fuelConsumptionActual > 5.0);
	CHECK(loco->diesel.fuelConsumptionActual < 30.0);
	// S: the first step of the fill, about 900 rpm with no load (A p. 114), the line contactors open
	notch_up_held(driven, position_s, 0.0);
	hold_speed(driven, 0.0, 10.0);
	MESSAGE("S: ", 60.0 * loco->enrot, " rpm");
	// within the dead band of the governor, 3 % of them
	CHECK(60.0 * loco->enrot > 868.0);
	CHECK(60.0 * loco->enrot < 905.0);
	CHECK_FALSE(loco->lineContactors.IsClosed());
	// the AI goes on from S though the contactors are open: they close on X
	CHECK(loco->LineContactorsPosition() == position_x);
	CHECK(loco->IsUnderLineContactorsPosition());
	CHECK(circuit_of(loco).Current() == doctest::Approx(0.0));
	// X: the line contactors closed, no excitation: the residual field alone
	notch_up_held(driven, position_x, 0.0);
	hold_speed(driven, 0.0, 5.0);
	CHECK(loco->lineContactors.IsClosed());
	CHECK_FALSE(loco->IsUnderLineContactorsPosition());
	CHECK_FALSE(circuit_of(loco).IsExcited());
	CHECK(circuit_of(loco).Current() < 400.0);
	// 1a: the excitation on its first tap
	notch_up_held(driven, position_1a, 0.0);
	hold_speed(driven, 0.0, 10.0);
	MESSAGE("1a standing: ", circuit_of(loco).Current(), " A, ", loco->Ft() / kilogram_force, " kG");
	CHECK(circuit_of(loco).IsExcited());
	// the physics model: 529 A with the motors at 90 degrees, a quarter more with them cold as here
	CHECK(circuit_of(loco).Current() > 520.0);
	CHECK(circuit_of(loco).Current() < 700.0);
	// back at 0 the contactors open and the engine idles
	while (loco->MainCtrlPowerPos() > 0) {
		loco->DecMainCtrl(1);
	}
	hold_speed(driven, 0.0, 10.0);
	CHECK_FALSE(loco->lineContactors.IsClosed());
	CHECK(60.0 * loco->enrot < 480.0);
}

TEST_CASE("sm41: on 7i the tractive effort is that of the books' curves, A fig. 7 and B p. 21") {
	// the speed [km/h], the force at the rims by the physics model [kN], by Ganz at the rims (A fig. 7) and as COBiRTK
	// measured it on the hook (B p. 21) [kN]; 0, the curve has no point there
	struct effort {
		double speed;
		double model;
		double rims;
		double hook;
	};
	constexpr std::array book{effort{4.0, 174.1, 182.4, 152.5}, effort{8.0, 127.9, 120.8, 113.2}, effort{12.0, 95.3, 94.9, 87.3}, effort{20.0, 62.0, 57.7, 59.4},
	                          effort{40.0, 31.0, 28.8, 27.3},   effort{60.0, 21.2, 18.2, 15.6},   effort{80.0, 15.9, 12.8, 8.6}};
	for (auto const &at : book) {
		CAPTURE(at.speed);
		vehicle loco{definition::source(sm41_fiz), 0.0, "sm41", 1};
		auto const driven{test::driving(loco)};
		make_ready(driven);
		warm(loco, 90.0, 90.0);
		notch_up_held(driven, position_7i, at.speed);
		REQUIRE(loco->IsMainCtrlMaxPowerPos());
		hold_speed(driven, at.speed, 40.0);
		auto const force{0.001 * mean_held(driven, at.speed, 5.0, [&loco] { return loco->Ft(); })};
		auto const &circuit{circuit_of(loco)};
		auto const power{0.001 * circuit.Voltage() * circuit.Current()};
		MESSAGE(at.speed, " km/h: ", force, " kN (model ", at.model, ", A ", at.rims, ", B on the hook ", at.hook, "), ", circuit.Voltage(), " V, ", circuit.Current(), " A, ", power, " kW, shunting ",
		        circuit.Stage(), ", ", 60.0 * loco->enrot, " rpm, rack ", loco->Governor().Rack());
		CHECK_FALSE(circuit.IsIdleForced());
		CHECK(force == doctest::Approx(at.model).epsilon(0.05));
		// the hook has the resistance of the locomotive less than the rims, and Ganz drew its curve on the safe side
		CHECK(force > at.hook);
		CHECK(force < 1.3 * at.rims);
		// the field is shunted over 31-34 km/h
		CHECK(circuit.Stage() == (at.speed > 35.0 ? 1 : 0));
		CHECK(loco->ScndCtrlPos() == circuit.Stage());
		// the voltmeter and the ammeters show the generator and each group of motors
		CHECK(loco->EngineVoltage == doctest::Approx(circuit.Voltage()));
		CHECK(loco->ShowCurrent(0) == doctest::Approx(circuit.Current()));
		CHECK(loco->ShowCurrent(1) + loco->ShowCurrent(2) == doctest::Approx(circuit.Current()).epsilon(0.01));
		if (at.speed >= 8.0 && at.speed <= 60.0) {
			// the regulator of the exciter holds the 1100 rpm of the position, the generator gives 345-375 kW
			CHECK(60.0 * loco->enrot == doctest::Approx(1100.0).epsilon(0.01));
			CHECK(power > 340.0);
			CHECK(power < 395.0);
		}
	}
}

TEST_CASE("sm41: each step of the fill holds its revolutions and the power of table 9 (A)") {
	// the position, the revolutions under load and the power of the generator [kW] the dynamometer tests give for its step
	struct notch {
		int position;
		double rpm;
		double least;
		double most;
	};
	constexpr std::array notches{notch{position_2, 845.0, 175.0, 192.0}, notch{8, 890.0, 223.0, 238.0}, notch{9, 930.0, 264.0, 283.0}, notch{10, 970.0, 306.0, 326.0},
	                             notch{11, 1005.0, 342.0, 365.0},       notch{position_7a, 1100.0, 402.0, 412.0}};
	// on the locomotive the engine drives its fans, the lighting generator and the compressor too, which the dynamometer
	// tests had off: 30 to 45 kW less for the generator than there
	for (auto const &book : notches) {
		CAPTURE(book.position);
		vehicle loco{definition::source(sm41_fiz), 0.0, "sm41", 1};
		auto const driven{test::driving(loco)};
		make_ready(driven);
		warm(loco, 90.0, 90.0);
		notch_up_held(driven, book.position, 10.0);
		hold_speed(driven, 10.0, 40.0);
		auto const rpm{mean_held(driven, 10.0, 5.0, [&loco] { return 60.0 * loco->enrot; })};
		auto const power{0.001 * circuit_of(loco).Voltage() * circuit_of(loco).Current()};
		MESSAGE("position ", book.position, ": ", rpm, " rpm (book ", book.rpm, "), ", power, " kW (the dynamometer ", book.least, "-", book.most, "), rack ", loco->Governor().Rack(), ", stroke ",
		        circuit_of(loco).excitation.EffectiveStroke());
		CHECK(rpm == doctest::Approx(book.rpm).epsilon(0.012));
		// the rack rests on the stop of its step
		CHECK(loco->Governor().Rack() == doctest::Approx(loco->Governor().StepOf(book.position).rackStop).epsilon(0.005));
		CHECK(power > book.least - 48.0);
		CHECK(power < book.most - 20.0);
	}
}

TEST_CASE("sm41: with the motors standing the generator gives its starting current, 2000-2200 A on 7i (A p. 183)") {
	vehicle loco{definition::source(sm41_fiz), 0.0, "sm41", 1};
	auto const driven{test::driving(loco)};
	make_ready(driven);
	// the book's test is that of a locomotive warmed up
	warm(loco, 60.0, 60.0);
	notch_up_held(driven, position_7i, 0.0);
	hold_speed(driven, 0.0, 20.0);
	auto const &circuit{circuit_of(loco)};
	MESSAGE("7i standing: ", circuit.Current(), " A, ", circuit.Voltage(), " V, ", loco->Ft() / kilogram_force, " kG, groups ", circuit.groups.Current(0), " and ", circuit.groups.Current(1), " A, ",
	        60.0 * loco->enrot, " rpm");
	CHECK(circuit.Current() > 2000.0);
	CHECK(circuit.Current() < 2200.0);
	// the overcurrent relays of the groups hold
	CHECK_FALSE(circuit.groups.IsAnyTripped());
	CHECK_FALSE(circuit.IsIdleForced());
	// the force at the rims near the 18 600 kG the books take for the limit of adhesion
	CHECK(loco->Ft() / kilogram_force > 17500.0);
	CHECK(loco->Ft() / kilogram_force < 20500.0);
	// no shunting standing
	CHECK(circuit.Stage() == 0);
}

TEST_CASE("sm41: running up on 7i the field is shunted once, the engine falling back to its first step meanwhile") {
	vehicle loco{definition::source(sm41_fiz), 0.0, "sm41", 1};
	auto const driven{test::driving(loco)};
	make_ready(driven);
	warm(loco, 90.0, 90.0);
	notch_up_held(driven, position_7i, 15.0);
	hold_speed(driven, 15.0, 20.0);
	auto shuntedAt{0.0};
	auto leastRpm{2000.0};
	auto changes{0};
	auto stage{0};
	for (auto step = 0; step < 6500; ++step) {
		auto const speed{15.0 + 0.01 * step};
		hold_speed(driven, speed, 0.05);
		auto const &circuit{circuit_of(loco)};
		if (circuit.Stage() != stage) {
			stage = circuit.Stage();
			++changes;
			shuntedAt = shuntedAt == 0.0 ? speed : shuntedAt;
		}
		if (circuit.shunting.IsValveCut()) {
			leastRpm = std::min(leastRpm, 60.0 * loco->enrot);
		}
	}
	MESSAGE("shunted at ", shuntedAt, " km/h, the engine down to ", leastRpm, " rpm meanwhile");
	// the physics model: 31-34 km/h; the books' curves show the step at 24-25 km/h (docs/sm41-physics.md)
	CHECK(shuntedAt > 28.0);
	CHECK(shuntedAt < 36.0);
	CHECK(changes == 1);
	CHECK(stage == 1);
	// the valve M cut: the engine slows towards the 800-900 rpm of its first step (A p. 116)
	CHECK(leastRpm < 1000.0);
	CHECK(leastRpm > 780.0);
	CHECK(60.0 * loco->enrot > 1090.0);
}

TEST_CASE("sm41: the overcurrent relay of a group takes the excitation off until the controller is back at 0") {
	test::scratch_folder folder{"sm41_overcurrent"};
	// relays set lower than the locomotive's, to trip them standing
	vehicle loco{definition::source(sm41_changed(folder, {{"Overcurrent=1350", "Overcurrent=800"}})), 0.0, "sm41", 1};
	auto const driven{test::driving(loco)};
	make_ready(driven);
	notch_up_held(driven, position_7i, 0.0);
	hold_speed(driven, 0.0, 5.0);
	auto const &circuit{circuit_of(loco)};
	CHECK(circuit.groups.IsAnyTripped());
	CHECK(circuit.IsIdleForced());
	CHECK(circuit.IdleCauses().overcurrent);
	CHECK(loco->FuseFlag);
	hold_speed(driven, 0.0, 10.0);
	CHECK(circuit.Current() < 50.0);
	CHECK(60.0 * loco->enrot < 480.0);
	while (loco->MainCtrlPowerPos() > 0) {
		loco->DecMainCtrl(1);
	}
	hold_speed(driven, 0.0, 1.0);
	CHECK_FALSE(circuit.IsIdleForced());
	CHECK_FALSE(loco->FuseFlag);
}

TEST_CASE("sm41: on one group of motors the engine is held to its limit and the current to half") {
	vehicle loco{definition::source(sm41_fiz), 0.0, "sm41", 1};
	auto const driven{test::driving(loco)};
	make_ready(driven);
	REQUIRE(loco->EmergencyMotorsSwitch(true));
	CHECK(loco->NPoweredAxles() == 2);
	warm(loco, 60.0, 60.0);
	notch_up_held(driven, position_7a, 0.0);
	hold_speed(driven, 0.0, 20.0);
	auto const &circuit{circuit_of(loco)};
	MESSAGE("7a standing on one group: ", circuit.Current(), " A; groups ", circuit.groups.Current(0), " and ", circuit.groups.Current(1), " A");
	// A: 1000-1300 A with the motors standing on 7a
	CHECK(circuit.Current() > 1000.0);
	CHECK(circuit.Current() < 1350.0);
	CHECK(circuit.groups.Current(1) == doctest::Approx(0.0));
	CHECK(std::abs(circuit.groups.BridgeCurrent()) == doctest::Approx(0.0));
	// running, the engine stays under the stop of the valve Tk
	CHECK_FALSE(circuit.IsIdleForced());
	hold_speed(driven, 12.0, 30.0);
	MESSAGE("at 12 km/h: ", circuit.Current(), " A, ", circuit.Voltage(), " V, rack ", loco->Governor().Rack(), ", ", 60.0 * loco->enrot, " rpm, ", loco->Governor().ShaftPower() / 0.73549875, " KM");
	CHECK(loco->Governor().Rack() < circuit.config.oneGroupRack + 0.005);
	CHECK(loco->Governor().ShaftPower() / 0.73549875 < 400.0);
	CHECK(circuit.Current() > 400.0);
}

TEST_CASE("sm41: a snapshot keeps the exciter, its regulator, the shunting and the bridge") {
	vehicle loco{definition::source(sm41_fiz), 0.0, "sm41", 1};
	auto const driven{test::driving(loco)};
	make_ready(driven);
	notch_up_held(driven, position_7i, 45.0);
	hold_speed(driven, 45.0, 30.0);
	REQUIRE(circuit_of(loco).Stage() == 1);
	auto const entry{snapshot_of(loco.physics())};
	vehicle other{definition::source(sm41_fiz), 0.0, "sm41", 1};
	simulation::snapshot::apply_mover(other.physics(), entry);
	auto const saved{circuit_of(loco).Save()};
	auto const restored{circuit_of(other).Save()};
	CHECK(restored.excitation.stroke == doctest::Approx(saved.excitation.stroke));
	CHECK(restored.excitation.voltage == doctest::Approx(saved.excitation.voltage));
	CHECK(restored.excitation.excitation == doctest::Approx(saved.excitation.excitation));
	CHECK(restored.shunting.closed == saved.shunting.closed);
	CHECK(restored.shunting.heat == doctest::Approx(saved.shunting.heat));
	CHECK(restored.groups.fieldTemperatures[0] == doctest::Approx(saved.groups.fieldTemperatures[0]));
	CHECK(restored.groups.temperatures[0] == doctest::Approx(saved.groups.temperatures[0]));
	CHECK(restored.generator.fieldCurrent == doctest::Approx(saved.generator.fieldCurrent));
	CHECK(circuit_of(other).Stage() == 1);
	CHECK(other->Governor().Rack() == doctest::Approx(loco->Governor().Rack()));
}

TEST_CASE("sm41: the circuit is the SM41's by its Exciter: after MainGenerator:, a section of the ST43's own left out") {
	test::scratch_folder folder{"sm41_model"};
	test::log_capture log;
	vehicle loco{definition::source(sm41_changed(folder, {{"EmergencyContactor: Blowers=No", "FieldRegulator: TravelTime=5\nEmergencyContactor: Blowers=No"}})), 0.0, "sm41", 1};
	REQUIRE(dynamic_cast<physics::sm41::MainCircuit const *>(loco->DieselCircuit()) != nullptr);
	CHECK(loco->DieselCircuitInCharge());
	CHECK(logged(log, "FieldRegulator: a section of the main circuit of another model"));
	CHECK(circuit_of(loco).excitation.config.steps.size() == 21);
	CHECK(circuit_of(loco).generator.config.magnetisation.size() == 23);
}

TEST_CASE("sm41: the file without the steps of the governor's fill runs without the main circuit, and says so") {
	test::scratch_folder folder{"sm41_missing"};
	test::log_capture log;
	vehicle loco{definition::source(sm41_changed(folder, {{"GovernorDroop=0.06", "GovernorDroop=0"}})), 0.0, "sm41", 1};
	CHECK_FALSE(loco->DieselCircuitInCharge());
	CHECK(logged(log, "the main circuit needs GovernorDroop and DieselFillSteps:"));
}

TEST_CASE("sm41: the file without the resistance of the tachogenerator or with a step missing runs without the main circuit, and says so") {
	test::scratch_folder folder{"sm41_partial"};
	SUBCASE("TachoRes") {
		test::log_capture log;
		vehicle loco{definition::source(sm41_changed(folder, {{" TachoRes=11.5466", ""}})), 0.0, "sm41", 1};
		CHECK_FALSE(loco->DieselCircuitInCharge());
		CHECK(logged(log, "the main circuit needs TachoRes in PileRegulator:"));
	}
	SUBCASE("FieldRes") {
		test::log_capture log;
		vehicle loco{definition::source(sm41_changed(folder, {{" FieldRes=5.4", ""}})), 0.0, "sm41", 1};
		CHECK_FALSE(loco->DieselCircuitInCharge());
		CHECK(logged(log, "the main circuit needs FieldRes in MainGenerator:"));
	}
	SUBCASE("EnginePosition") {
		test::log_capture log;
		vehicle loco{definition::source(sm41_changed(folder, {{" EnginePosition=6", ""}})), 0.0, "sm41", 1};
		CHECK_FALSE(loco->DieselCircuitInCharge());
		CHECK(logged(log, "the main circuit needs EnginePosition in FieldShunting:"));
	}
	SUBCASE("a row of ExcitationSteps:") {
		test::log_capture log;
		vehicle loco{definition::source(sm41_changed(folder, {{"1 1 8.36 0\n", ""}})), 0.0, "sm41", 1};
		CHECK_FALSE(loco->DieselCircuitInCharge());
		CHECK(logged(log, "the main circuit needs a row of ExcitationSteps: and of DieselFillSteps: for each position from 0 to 20"));
	}
}

TEST_CASE("sm41: the line contactors close on X only; opened over it, they wait for the controller back on X") {
	vehicle loco{definition::source(sm41_fiz), 0.0, "sm41", 1};
	auto const driven{test::driving(loco)};
	make_ready(driven);
	notch_up_held(driven, position_1a, 0.0);
	hold_speed(driven, 0.0, 2.0);
	REQUIRE(loco->lineContactors.IsClosed());
	loco->lineContactors.Open();
	hold_speed(driven, 0.0, 2.0);
	CHECK_FALSE(loco->lineContactors.IsClosed());
	CHECK(circuit_of(loco).Current() < 50.0);
	loco->DecMainCtrl(1);
	REQUIRE(loco->MainCtrlPowerPos() == position_x);
	hold_speed(driven, 0.0, 1.0);
	CHECK(loco->lineContactors.IsClosed());
}
