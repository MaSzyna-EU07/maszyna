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
#include "physics/brakes.h"
#include "physics/components/st43/maincircuit.h"
#include "scratch.h"
#include "simulation/simulationsnapshot.h"
#include "simulation/simulationsnapshotmover.h"

// the ST43 of dynamic/pkp/st43_v1 as this branch proposes it for the SVN: docs/st43_v1/st43.fiz itself, read by the parser
// of the game, with the main circuit of its own parts (physics/components/st43/), against the book (J. Gronowicz,
// H. Obremski, "Lokomotywy spalinowe serii ST43") and the physics model built from it, as docs/st43-physics.md describes

using test::definition;
using test::vehicle;

namespace {

constexpr char const *st43_fiz{"docs/st43_v1/st43.fiz"};
constexpr double step_time{0.01};
test::track const level{0.15, 0.0};
constexpr double kilogram_force{9.80665};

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

// a point of the book's tractive effort on the last position, fig. 1-10 (tyres half worn, the full fuel)
struct effort {
	double speed; // [km/h]
	double force; // [kG]
};
constexpr std::array book_effort{effort{15.0, 25200.0}, effort{20.0, 21058.0}, effort{30.0, 15104.0}, effort{40.0, 11143.0}, effort{60.0, 7520.0}, effort{80.0, 5692.0}, effort{100.0, 4615.0}};

// docs/st43_v1/st43.fiz with each text of Changes found in it put the other way, written to the folder; the path of the copy.
// the copy's lines end in \n whatever the checkout gave the file (CRLF on Windows with core.autocrlf), so that a text of
// Changes that spans lines is found on every system
std::string st43_changed(test::scratch_folder const &Folder, std::vector<std::pair<std::string, std::string>> const &Changes) {
	auto text{definition::source(st43_fiz).text()};
	std::erase(text, '\r');
	for (auto const &[from, to] : Changes) {
		auto const at{text.find(from)};
		REQUIRE(at != std::string::npos);
		text.replace(at, from.size(), to);
	}
	return Folder.write("st43.fiz", text);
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

// the ST43's main circuit of the vehicle (physics/components/st43/maincircuit.h); a vehicle without one, one undefined, as
// a vehicle without its sections had before the circuits of the models were apart
physics::st43::DieselElectricCircuit const &circuit_of(vehicle &Loco) {
	static physics::st43::DieselElectricCircuit const none;
	auto const *main{dynamic_cast<physics::st43::MainCircuit const *>(Loco->DieselCircuit())};
	return main != nullptr ? main->Circuit() : none;
}

// the ST43 of the definition of the game's parts alone, for the circuit by itself
void define(physics::st43::DieselElectricCircuit &Circuit, vehicle &Loco) {
	Circuit.motor.config = circuit_of(Loco).motor.config;
	Circuit.generator.config = circuit_of(Loco).generator.config;
	Circuit.regulator.config = circuit_of(Loco).regulator.config;
	Circuit.groups.config = circuit_of(Loco).groups.config;
	Circuit.weakening.config = circuit_of(Loco).weakening.config;
	Circuit.config = circuit_of(Loco).config;
}

} // namespace

TEST_CASE("st43: the file reads, with every part of its main circuit") {
	vehicle loco{definition::source(st43_fiz), 0.0, "st43", 1};
	CHECK(loco->EngineType == TEngineType::DieselElectric);
	CHECK(loco->MainCtrlPosNo == 24);
	CHECK(loco->DElist[24].RPM == doctest::Approx(750.0));
	CHECK(loco->NPoweredAxles() == 6);
	auto const &circuit{circuit_of(loco)};
	REQUIRE(circuit.IsDefined());
	CHECK(circuit.groups.config.groups == 3);
	CHECK(circuit.groups.config.inSeries == 2);
	CHECK(circuit.groups.Stages() == 3);
	CHECK(circuit.groups.FieldShare(3) == doctest::Approx(0.40));
	CHECK(circuit.regulator.config.steps.size() == 40);
	CHECK(circuit.regulator.config.steps.back() == doctest::Approx(8.44));
	CHECK(circuit.config.schedule.size() == 25);
	CHECK(circuit.Schedule(24) == doctest::Approx(1544.5));
	CHECK(circuit.generator.config.seriesTurns == doctest::Approx(0.006082));
	CHECK(circuit.weakening.config.stagePlates[0] == 5);
	CHECK(circuit.config.idlePipePressure == doctest::Approx(1.0));
	CHECK(loco->Governor().config.enabled);
	CHECK(loco->Wheelsets().config.enabled);
}

TEST_CASE("st43 circuit: the groups of motors on the generator, against the physics model") {
	vehicle loco{definition::source(st43_fiz), 0.0, "st43", 1};
	physics::st43::DieselElectricCircuit circuit;
	define(circuit, loco);
	// the currents of the separate and the shunt winding, the speed, the stage, the temperature of the motors; then what the
	// model (its main circuit, steady) gives: the current of the first group, the voltage and the
	// moment of the first motor. the motors of the wheelsets turn 1 % faster each than the one before
	struct point {
		double field;
		double shunt;
		double speed;
		int stage;
		double temperature;
		double current;
		double voltage;
		double moment;
	};
	// NOTE: the file rounds the constants of the curves, so the tolerance is that of the rounding
	constexpr std::array points{
	    point{18.4, 1.95, 20.0, 0, 90.0, 890.58, 527.484, 4231.8},
	    point{23.0, 3.3, 45.0, 0, 90.0, 502.47, 875.008, 1874.1},
	    point{20.0, 3.1, 60.0, 3, 90.0, 724.11, 760.392, 1732.1},
	    point{26.0, 3.4, 100.0, 3, 90.0, 501.38, 910.253, 870.7},
	    point{15.0, 2.5, 30.0, 1, 90.0, 689.25, 600.195, 2579.7},
	    point{15.0, 2.5, 30.0, 2, 90.0, 765.04, 540.881, 2553.6},
	};
	for (auto const &at : points) {
		CAPTURE(at.speed);
		CAPTURE(at.stage);
		circuit.generator.Restore({at.field, at.shunt, 75.0});
		physics::st43::MotorGroups::State state;
		state.temperatures.fill(at.temperature);
		circuit.groups.Restore(state);
		physics::st43::MotorGroups::Inputs in;
		in.stage = at.stage;
		in.generatorRpm = 1080.0;
		in.dt = 1e9; // steady: no inductance
		in.closed = {true, true, true, false};
		for (std::size_t k = 0; k < 6; ++k) {
			in.omega[k] = at.speed / 3.6 / (1.055 / 2.0) * 4.6 * (1.0 + 0.01 * static_cast<double>(k));
		}
		auto const result{circuit.groups.Update(in, circuit.generator, circuit.motor)};
		CHECK(circuit.groups.Current(0) == doctest::Approx(at.current).epsilon(0.001));
		CHECK(result.voltage == doctest::Approx(at.voltage).epsilon(0.001));
		CHECK(result.moments[0] == doctest::Approx(at.moment).epsilon(0.002));
		// the second motor of the group turns faster, so it takes more of the voltage
		CHECK(circuit.groups.SlipVoltage(0) > 0.0);
		CHECK_FALSE(circuit.groups.IsSlipping());
	}
}

TEST_CASE("st43 circuit: a wheelset spinning picks its wheel-slip relay up") {
	vehicle loco{definition::source(st43_fiz), 0.0, "st43", 1};
	physics::st43::DieselElectricCircuit circuit;
	define(circuit, loco);
	circuit.generator.Restore({20.0, 2.0, 75.0});
	physics::st43::MotorGroups::Inputs in;
	in.generatorRpm = 1080.0;
	in.dt = 0.01;
	in.closed = {true, true, true, false};
	in.omega.fill(20.0 / 3.6 / (1.055 / 2.0) * 4.6);
	for (int i = 0; i < 300; ++i) {
		circuit.groups.Update(in, circuit.generator, circuit.motor);
	}
	REQUIRE_FALSE(circuit.groups.IsSlipping());
	// the first wheelset runs away: its motor, in series with the fourth one, takes the voltage of the group
	in.omega[0] *= 1.6;
	for (int i = 0; i < 100; ++i) {
		circuit.groups.Update(in, circuit.generator, circuit.motor);
	}
	CHECK(circuit.groups.SlipVoltage(0) > 45.0);
	CHECK(circuit.groups.IsSlipping());
	CHECK(circuit.groups.SlipVoltage(1) < 5.0);
}

TEST_CASE("st43 circuit: the generator bends its voltage down to the short circuit") {
	vehicle loco{definition::source(st43_fiz), 0.0, "st43", 1};
	physics::st43::DieselElectricCircuit circuit;
	define(circuit, loco);
	// the separate winding at its most when warm, 23.6 A, the shunt one at what the voltage gives it (book, fig. 3-7)
	circuit.generator.Restore({23.6, 3.7, 75.0});
	CHECK(circuit.generator.TerminalVoltage(1080.0, 0.0) == doctest::Approx(987.0).epsilon(0.03));
	auto shorted{0.0};
	for (int step = 0; step < 150 && shorted == 0.0; ++step) {
		auto const current{3000.0 + 10.0 * step};
		circuit.generator.Restore({23.6, std::max(circuit.generator.TerminalVoltage(1080.0, current), 0.0) / 266.76, 75.0});
		if (circuit.generator.TerminalVoltage(1080.0, current) <= 0.0) {
			shorted = current;
		}
	}
	MESSAGE("short circuit at ", shorted, " A");
	CHECK(shorted == doctest::Approx(3880.0).epsilon(0.02));
}

TEST_CASE("st43: started, the engine idles at 350 rpm and the generator gives nothing") {
	vehicle loco{definition::source(st43_fiz), 0.0, "st43", 1};
	auto const driven{test::driving(loco)};
	REQUIRE(test::start_up(driven, level));
	test::drive(driven, level, 20.0);
	MESSAGE("idling at ", 60.0 * loco->enrot, " rpm, rack ", loco->Governor().Rack(), ", fuel ", loco->diesel.fuelConsumptionActual, " l/h");
	CHECK(60.0 * loco->enrot == doctest::Approx(350.0).epsilon(0.01));
	CHECK(circuit_of(loco).Current() == doctest::Approx(0.0));
	CHECK(loco->Ft() == doctest::Approx(0.0));
	CHECK(circuit_of(loco).regulator.Contact() == doctest::Approx(40.0));
}

TEST_CASE("st43: on the last position the tractive effort is the book's, fig. 1-10") {
	for (auto const &book : book_effort) {
		CAPTURE(book.speed);
		vehicle loco{definition::source(st43_fiz), 0.0, "st43", 1};
		auto const driven{test::driving(loco)};
		make_ready(driven);
		notch_up_held(driven, 24, book.speed);
		REQUIRE(loco->IsMainCtrlMaxPowerPos());
		hold_speed(driven, book.speed, 25.0);
		auto const force{mean_held(driven, book.speed, 5.0, [&loco] { return loco->Ft(); }) / kilogram_force};
		auto const &circuit{circuit_of(loco)};
		auto const power{0.001 * circuit.Voltage() * circuit.Current()};
		MESSAGE(book.speed, " km/h: ", force, " kG (book ", book.force, "), ", circuit.Voltage(), " V, ", circuit.Current(), " A, ", power, " kW, stage ", circuit.Stage(), ", contact ",
		        circuit.regulator.Contact(), ", ", 60.0 * loco->enrot, " rpm, rack ", loco->Governor().Rack());
		CHECK_FALSE(circuit.IsIdleForced());
		CHECK(force == doctest::Approx(book.force).epsilon(0.09));
		// the generator gives about 1350 kW at its terminals (book, p. 109), the engine holds its 750 rpm
		CHECK(power == doctest::Approx(1350.0).epsilon(0.05));
		CHECK(60.0 * loco->enrot == doctest::Approx(750.0).epsilon(0.02));
		// the voltmeter and the ammeters show the generator and each group of motors, as on the desk
		CHECK(loco->EngineVoltage == doctest::Approx(circuit.Voltage()));
		CHECK(loco->ShowCurrent(1) + loco->ShowCurrent(2) + loco->ShowCurrent(3) == doctest::Approx(circuit.Current()).epsilon(0.01));
		CHECK(loco->ShowCurrent(1) == doctest::Approx(circuit.Current() / 3.0).epsilon(0.02));
	}
}

TEST_CASE("st43: each position holds the power of the engine the book gives it, fig. 2-34") {
	// the position, the revolutions and the power of the engine [KM]
	struct notch {
		int position;
		double rpm;
		double power;
	};
	constexpr std::array notches{notch{6, 385.0, 465.0}, notch{10, 452.0, 833.0}, notch{14, 527.0, 1122.0}, notch{18, 612.0, 1487.0}, notch{22, 698.0, 1914.0}, notch{24, 750.0, 2100.0}};
	for (auto const &book : notches) {
		CAPTURE(book.position);
		vehicle loco{definition::source(st43_fiz), 0.0, "st43", 1};
		auto const driven{test::driving(loco)};
		make_ready(driven);
		notch_up_held(driven, book.position, 40.0);
		hold_speed(driven, 40.0, 60.0);
		auto const power{mean_held(driven, 40.0, 5.0, [&loco] { return loco->Governor().ShaftPower(); }) / 0.73549875};
		MESSAGE("position ", book.position, ": ", 60.0 * loco->enrot, " rpm, ", power, " KM (book ", book.power, "), contact ", circuit_of(loco).regulator.Contact(), ", stage ", circuit_of(loco).Stage());
		CHECK(60.0 * loco->enrot == doctest::Approx(book.rpm).epsilon(0.02));
		CHECK(power == doctest::Approx(book.power).epsilon(0.04));
	}
}

TEST_CASE("st43: the starting positions keep the engine idling and the regulator at the least excitation") {
	// the force standing, read off fig. 1-10 [kG]
	constexpr std::array book{2000.0, 7000.0, 11200.0};
	vehicle loco{definition::source(st43_fiz), 0.0, "st43", 1};
	auto const driven{test::driving(loco)};
	make_ready(driven);
	for (int position = 1; position <= 3; ++position) {
		notch_up_held(driven, position, 0.5);
		hold_speed(driven, 0.5, 12.0);
		auto const force{loco->Ft() / kilogram_force};
		MESSAGE("position ", position, ": ", force, " kG (book about ", book[static_cast<std::size_t>(position) - 1], "), ", circuit_of(loco).Current(), " A");
		CHECK(force == doctest::Approx(book[static_cast<std::size_t>(position) - 1]).epsilon(0.08));
		CHECK(60.0 * loco->enrot == doctest::Approx(350.0).epsilon(0.03));
		CHECK(circuit_of(loco).regulator.Contact() == doctest::Approx(40.0));
	}
}

TEST_CASE("st43: the stages of field shunting come in as the regulator runs out of excitation, and go out by the current") {
	vehicle loco{definition::source(st43_fiz), 0.0, "st43", 1};
	auto const driven{test::driving(loco)};
	make_ready(driven);
	notch_up_held(driven, 24, 30.0);
	hold_speed(driven, 30.0, 20.0);
	CHECK(circuit_of(loco).Stage() == 0);
	// the speed rising half a km/h a second
	std::array<double, 4> in{};
	auto stage{0};
	for (int step = 0; step < 140; ++step) {
		auto const speed{30.0 + 0.5 * step};
		hold_speed(driven, speed, 1.0);
		if (circuit_of(loco).Stage() > stage) {
			stage = circuit_of(loco).Stage();
			in[static_cast<std::size_t>(stage)] = speed;
		}
	}
	MESSAGE("the stages came in at ", in[1], ", ", in[2], " and ", in[3], " km/h");
	CHECK(stage == 3);
	CHECK(loco->ScndCtrlPos() == 3);
	// the model: 46, 56 and 70 km/h with the separate winding warm
	CHECK(in[1] == doctest::Approx(46.0).epsilon(0.05));
	CHECK(in[2] == doctest::Approx(56.0).epsilon(0.05));
	CHECK(in[3] == doctest::Approx(70.0).epsilon(0.05));
	// slowed down under load, the current of the generator reaches 2500 A and the relays take the stages out, each once:
	// a stage taken out isn't let in again while the current stays over the relays' return current, so the contactors
	// don't chatter in the band where the current with the stage in is over 2500 A and without it under
	auto changes{0};
	auto last{circuit_of(loco).Stage()};
	auto const count_changes = [&loco, &changes, &last](double) {
		if (circuit_of(loco).Stage() != last) {
			++changes;
			last = circuit_of(loco).Stage();
		}
	};
	for (int step = 0; step < 164; ++step) {
		hold_speed(driven, 100.0 - 0.5 * step, 1.0, count_changes);
	}
	MESSAGE("slowing from 100 to 18 km/h the stage changed ", changes, " times");
	CHECK(circuit_of(loco).Stage() == 0);
	CHECK(changes == 3);
	CHECK_FALSE(circuit_of(loco).IsIdleForced());
	// and speeding up again through the same band, each stage comes in once and stays
	changes = 0;
	for (int step = 0; step < 164; ++step) {
		hold_speed(driven, 18.0 + 0.5 * step, 1.0, count_changes);
	}
	MESSAGE("speeding up from 18 to 100 km/h the stage changed ", changes, " times");
	CHECK(circuit_of(loco).Stage() == 3);
	CHECK(changes == 3);
}

TEST_CASE("st43: the overcurrent relay of a group takes the engine to idling until the controller is back at 0") {
	vehicle loco{definition::source(st43_fiz), 0.0, "st43", 1};
	auto const driven{test::driving(loco)};
	make_ready(driven);
	// the controller thrown to the last position at walking pace
	auto most{0.0};
	for (int i = 0; i < 60 && false == circuit_of(loco).IsIdleForced(); ++i) {
		loco->IncMainCtrl(1);
		hold_speed(driven, 3.0, 0.5, [&loco, &most](double) { most = std::max(most, circuit_of(loco).groups.GreatestCurrent()); });
	}
	MESSAGE("tripped on position ", loco->MainCtrlPowerPos(), " at ", most, " A in a group");
	REQUIRE(circuit_of(loco).IsIdleForced());
	CHECK(most > 1250.0);
	CHECK(loco->FuseFlag);
	// the engine coasts down from its 750 rpm on its own friction, then the governor holds it idling
	hold_speed(driven, 3.0, 40.0);
	MESSAGE("after the trip: ", 60.0 * loco->enrot, " rpm, ", circuit_of(loco).Current(), " A");
	CHECK(60.0 * loco->enrot == doctest::Approx(350.0).epsilon(0.03));
	CHECK(std::abs(circuit_of(loco).Current()) < 50.0);
	CHECK_FALSE(circuit_of(loco).IsExcited());
	// back at 0 the relays drop out, and the positions give their force again
	while (loco->MainCtrlPowerPos() > 0) {
		loco->DecMainCtrl(1);
	}
	hold_speed(driven, 3.0, 2.0);
	CHECK_FALSE(circuit_of(loco).IsIdleForced());
	CHECK_FALSE(loco->FuseFlag);
	notch_up_held(driven, 6, 3.0);
	hold_speed(driven, 3.0, 10.0);
	CHECK(loco->Ft() > 50000.0);
}

TEST_CASE("st43: with the brake pipe emptied the emergency contactor takes the power away") {
	vehicle loco{definition::source(st43_fiz), 0.0, "st43", 1};
	auto const driven{test::driving(loco)};
	make_ready(driven);
	notch_up_held(driven, 12, 40.0);
	hold_speed(driven, 40.0, 20.0);
	REQUIRE(loco->Ft() > 20000.0);
	// the emergency braking empties the brake pipe under 1 bar
	for (int i = 0; i < 12; ++i) {
		driven.cab.IncBrakeLevel();
	}
	hold_speed(driven, 40.0, 20.0);
	MESSAGE("brake pipe at ", loco->brakePipe.Pressure(), " bar, ", 60.0 * loco->enrot, " rpm, ", loco->Ft(), " N");
	REQUIRE(loco->brakePipe.Pressure() < 1.0);
	CHECK(circuit_of(loco).IsIdleForced());
	CHECK(circuit_of(loco).IdleCauses().pipePressure);
	CHECK(60.0 * loco->enrot == doctest::Approx(350.0).epsilon(0.03));
	CHECK(loco->Ft() < 2000.0);
}

TEST_CASE("st43: without the blowers of the motors the engine only idles") {
	vehicle loco{definition::source(st43_fiz), 0.0, "st43", 1};
	auto const driven{test::driving(loco)};
	make_ready(driven);
	for (auto const side : {VehicleEnd::front, VehicleEnd::rear}) {
		driven.cab.MotorBlowersSwitch(false, side);
		driven.cab.MotorBlowersSwitchOff(true, side);
	}
	hold_speed(driven, 20.0, 5.0);
	REQUIRE_FALSE(loco->MotorBlowers[VehicleEnd::front].is_active);
	notch_up_held(driven, 16, 20.0);
	hold_speed(driven, 20.0, 15.0);
	MESSAGE("blowers off on position 16: ", 60.0 * loco->enrot, " rpm, ", loco->Ft(), " N");
	CHECK(circuit_of(loco).IsEngineHeldIdling());
	CHECK(60.0 * loco->enrot == doctest::Approx(350.0).epsilon(0.03));
	CHECK(loco->Ft() < 5000.0);
}

TEST_CASE("st43: started from rest alone, it gets away and reaches its top speed") {
	vehicle loco{definition::source(st43_fiz), 0.0, "st43", 1};
	auto const driven{test::driving(loco)};
	make_ready(driven);
	// a position a second while the current of the groups stays under their relays
	auto time{0.0};
	auto at60{0.0};
	while (time < 240.0 && loco->V() * 3.6 < 98.0) {
		if (loco->MainCtrlPowerPos() < 24 && circuit_of(loco).groups.GreatestCurrent() < 1100.0) {
			loco->IncMainCtrl(1);
		}
		test::drive(driven, level, 1.0);
		time += 1.0;
		if (at60 == 0.0 && loco->V() * 3.6 >= 60.0) {
			at60 = time;
		}
	}
	MESSAGE("60 km/h after ", at60, " s, ", loco->V() * 3.6, " km/h after ", time, " s, stage ", circuit_of(loco).Stage());
	CHECK_FALSE(circuit_of(loco).IsIdleForced());
	CHECK(at60 > 0.0);
	CHECK(at60 < 90.0);
	CHECK(loco->V() * 3.6 >= 98.0);
	CHECK(circuit_of(loco).Stage() == 3);
}

TEST_CASE("st43: on R the second stage of the brake comes in over 60 km/h and stays until 50 km/h") {
	vehicle loco{definition::source(st43_fiz), 0.0, "st43", 1};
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
	// still the second stage between the two speeds, coming down
	hold_speed(driven, 55.0, 20.0);
	auto const between{loco->brakes.cylinderPressure};
	hold_speed(driven, 45.0, 30.0);
	auto const slow{loco->brakes.cylinderPressure};
	// and going up again, the first stage until 60 km/h
	hold_speed(driven, 55.0, 20.0);
	auto const rising{loco->brakes.cylinderPressure};
	MESSAGE("cylinders at 80 km/h ", fast, " bar, at 55 km/h coming down ", between, ", at 45 km/h ", slow, ", at 55 km/h going up ", rising);
	CHECK(fast == doctest::Approx(6.0).epsilon(0.06));
	CHECK(between == doctest::Approx(6.0).epsilon(0.06));
	CHECK(slow == doctest::Approx(4.0).epsilon(0.06));
	CHECK(rising == doctest::Approx(4.0).epsilon(0.06));
}

TEST_CASE("st43: notched to 1 coasting fast, the groups take their current from the generator, not back") {
	vehicle loco{definition::source(st43_fiz), 0.0, "st43", 1};
	auto const driven{test::driving(loco)};
	make_ready(driven);
	hold_speed(driven, 95.0, 5.0);
	loco->IncMainCtrl(1);
	REQUIRE(loco->MainCtrlPowerPos() == 1);
	auto least{0.0};
	auto most{0.0};
	hold_speed(driven, 95.0, 10.0, [&loco, &least, &most](double) {
		for (std::size_t group = 0; group < 3; ++group) {
			least = std::min(least, circuit_of(loco).groups.Current(group));
			most = std::max(most, circuit_of(loco).groups.Current(group));
		}
	});
	MESSAGE("position 1 at 95 km/h: the groups between ", least, " and ", most, " A, ", circuit_of(loco).Voltage(), " V");
	CHECK(least > -1.0);
	// the series motors take what the generator's low voltage of the first position drives through them at that speed
	CHECK(most > 5.0);
	CHECK(most < 300.0);
}

TEST_CASE("st43: the reverser put to 0 takes the load off the engine and the current off the ammeters") {
	vehicle loco{definition::source(st43_fiz), 0.0, "st43", 1};
	auto const driven{test::driving(loco)};
	make_ready(driven);
	notch_up_held(driven, 24, 40.0);
	hold_speed(driven, 40.0, 20.0);
	REQUIRE(circuit_of(loco).ShaftPower() > 1.0e6);
	// the controller and the reverser thrown to 0 at once
	while (loco->DecMainCtrl(1)) {
		// to 0
	}
	while (loco->DirActive > 0 && loco->DirectionBackward()) {
		// to neutral
	}
	REQUIRE(loco->DirActive == 0);
	hold_speed(driven, 40.0, 20.0);
	MESSAGE("reverser at 0: ", circuit_of(loco).Current(), " A, ", 0.001 * circuit_of(loco).ShaftPower(), " kW off the shaft, ", 60.0 * loco->enrot, " rpm");
	CHECK(circuit_of(loco).Current() == doctest::Approx(0.0));
	CHECK(loco->ShowCurrent(1) == doctest::Approx(0.0));
	CHECK(loco->Im == doctest::Approx(0.0));
	CHECK(circuit_of(loco).ShaftPower() < 50.0e3);
	CHECK(60.0 * loco->enrot == doctest::Approx(350.0).epsilon(0.03));
	CHECK(loco->Ft() == doctest::Approx(0.0));
}

TEST_CASE("st43: a fuse blown by something else than the overcurrent relays stays blown") {
	vehicle loco{definition::source(st43_fiz), 0.0, "st43", 1};
	auto const driven{test::driving(loco)};
	make_ready(driven);
	hold_speed(driven, 0.0, 1.0);
	REQUIRE_FALSE(loco->FuseFlag);
	loco->FuseOff();
	hold_speed(driven, 0.0, 1.0);
	CHECK(loco->FuseFlag);
	CHECK_FALSE(circuit_of(loco).groups.IsAnyTripped());
}

TEST_CASE("st43 circuit: the vehicle's own protection cutting the excitation takes it off") {
	vehicle loco{definition::source(st43_fiz), 0.0, "st43", 1};
	physics::st43::DieselElectricCircuit circuit;
	define(circuit, loco);
	physics::st43::DieselElectricCircuit::Inputs in{.position = 10, .contactors = true, .engineRevolutions = 452.0 / 60.0, .dt = step_time};
	circuit.Update(in);
	CHECK(circuit.IsExcited());
	in.excitationCut = true;
	circuit.Update(in);
	CHECK_FALSE(circuit.IsExcited());
	// the protection holds the cut itself: the emergency contactor doesn't pick up for it
	CHECK_FALSE(circuit.IsIdleForced());
	in.excitationCut = false;
	circuit.Update(in);
	CHECK(circuit.IsExcited());
}

TEST_CASE("st43 circuit: the windings of a motor take as long to warm with the blowers off, but cool slower") {
	vehicle loco{definition::source(st43_fiz), 0.0, "st43", 1};
	auto const &motor{circuit_of(loco).motor};
	// from the air's temperature the heat alone warms them, the same with the blowers or without
	auto const blown{motor.Heat(20.0, 820.0, 1.0, 20.0, true, 1.0) - 20.0};
	auto const still{motor.Heat(20.0, 820.0, 1.0, 20.0, false, 1.0) - 20.0};
	CHECK(blown > 0.0);
	CHECK(still == doctest::Approx(blown));
	// warm and carrying nothing, they give their heat away at a quarter of the rate
	auto const cooled{120.0 - motor.Heat(120.0, 0.0, 1.0, 20.0, true, 1.0)};
	auto const kept{120.0 - motor.Heat(120.0, 0.0, 1.0, 20.0, false, 1.0)};
	CHECK(kept == doctest::Approx(physics::SeriesMotor::stillAirCooling * cooled));
}

TEST_CASE("st43 circuit: the relays take the stages of the field shunting out the first at once, the next ones after DropDelay") {
	vehicle loco{definition::source(st43_fiz), 0.0, "st43", 1};
	physics::st43::FieldWeakeningRelays relays;
	relays.config = circuit_of(loco).weakening.config;
	physics::st43::FieldWeakeningRelays::Inputs in{.generatorCurrent = 1000.0, .stageContacts = {true, true, true, false}, .allowed = true, .stages = 3, .dt = step_time};
	for (int i = 0; i < 3; ++i) {
		relays.Update(in);
	}
	REQUIRE(relays.Stage() == 3);
	// the current of the generator over DropCurrent, 2500 A
	in.generatorCurrent = 2600.0;
	std::array<double, 4> out{};
	auto time{0.0};
	while (relays.Stage() > 0 && time < 10.0) {
		auto const before{relays.Stage()};
		relays.Update(in);
		time += step_time;
		if (relays.Stage() < before) {
			out[static_cast<std::size_t>(relays.Stage())] = time;
		}
	}
	MESSAGE("the stages went out after ", out[2], ", ", out[1], " and ", out[0], " s");
	CHECK(out[2] == doctest::Approx(physics::st43::FieldWeakeningRelays::firstDropDelay).epsilon(0.25));
	CHECK(out[1] - out[2] == doctest::Approx(2.5).epsilon(0.01));
	CHECK(out[0] - out[1] == doctest::Approx(2.5).epsilon(0.01));
	// the current under DropCurrent but over the return current: the microswitch closed, a stage taken out stays out
	in.generatorCurrent = 0.5 * (relays.config.dropCurrent + relays.ReturnCurrent());
	for (int i = 0; i < 100; ++i) {
		relays.Update(in);
	}
	CHECK(relays.Stage() == 0);
	CHECK(relays.IsHeld());
	// the current back under the return current: they stay out until the regulator's microswitches let them in again
	in.generatorCurrent = 2000.0;
	in.stageContacts = {};
	relays.Update(in);
	CHECK(relays.Stage() == 0);
	CHECK_FALSE(relays.IsHeld());
	in.stageContacts = {true, false, false, false};
	relays.Update(in);
	relays.Update(in);
	CHECK(relays.Stage() == 1);
}

TEST_CASE("st43: the main circuit without what it needs of the rest of the definition is told in the log and left out") {
	test::scratch_folder const folder{"st43_missing"};
	struct missing {
		std::string from;
		std::string to;
		std::string told;
	};
	std::array const cases{
	    missing{"DieselTorqueModel=Yes", "DieselTorqueModel=No", "MainGenerator: the main circuit needs DieselTorqueModel=Yes, the vehicle runs without it"},
	    missing{"\nLoadSchedule:\n", "\n// LoadSchedule:\n", "MainGenerator: the main circuit needs LoadSchedule:, the vehicle runs without it"},
	    missing{"Groups=3 InSeries=2", "Groups=2 InSeries=2", "MainGenerator: the main circuit needs as many motors in MotorGroups: as powered axles, 6, the vehicle runs without it"},
	};
	for (auto const &change : cases) {
		CAPTURE(change.from);
		test::log_capture const log;
		vehicle loco{definition::source(st43_changed(folder, {{change.from, change.to}})), 0.0, "st43", 1};
		CHECK_FALSE(circuit_of(loco).IsDefined());
		CHECK(logged(log, change.told));
	}
	// the file as it is reads without a word of it
	test::log_capture const log;
	vehicle loco{definition::source(st43_fiz), 0.0, "st43", 1};
	CHECK(circuit_of(loco).IsDefined());
	CHECK_FALSE(logged(log, "MainGenerator:"));
	CHECK_FALSE(logged(log, "ignored"));
}

TEST_CASE("st43: the circuit is the ST43's by its MainGenerator:, the sections before it read by it as well") {
	test::scratch_folder const folder{"st43_order"};
	auto text{definition::source(st43_fiz).text()};
	std::erase(text, '\r');
	auto const from{text.find("\nMainGenerator:") + 1};
	REQUIRE(from != 0);
	auto const to{text.find('\n', from) + 1};
	auto const generator{text.substr(from, to - from)};
	text.erase(from, to - from);
	text += "\n" + generator;
	test::log_capture const log;
	vehicle moved{definition::source(folder.write("generator_last.fiz", text)), 0.0, "st43", 1};
	vehicle loco{definition::source(st43_fiz), 0.0, "st43", 1};
	auto const &circuit{circuit_of(moved)};
	REQUIRE(circuit.IsDefined());
	CHECK(circuit.config.schedule == circuit_of(loco).config.schedule);
	CHECK(circuit.regulator.config.steps == circuit_of(loco).regulator.config.steps);
	CHECK(circuit.generator.config.ratedSpeed == circuit_of(loco).generator.config.ratedSpeed);
	CHECK(circuit.motor.config.fluxSaturation == circuit_of(loco).motor.config.fluxSaturation);
	CHECK(circuit.groups.config.groups == circuit_of(loco).groups.config.groups);
	CHECK(circuit.weakening.config.stagePlates == circuit_of(loco).weakening.config.stagePlates);
	CHECK_FALSE(logged(log, "another model"));
}

TEST_CASE("st43: the shares of a motor out of their range are told in the log and left, a list given again replaces the one before") {
	test::scratch_folder const folder{"st43_bounds"};
	test::log_capture const log;
	vehicle loco{definition::source(st43_changed(folder, {{"ArmatureReaction=0.053692", "ArmatureReaction=1.2"},
	                                                      {"FieldResShare=0.45", "FieldResShare=1.5"},
	                                                      {"IronLossShare=0.5", "IronLossShare=-0.5"},
	                                                      {"END-FRH\n", "END-FRH\nFieldRheostat:\n0.0\n4.0\nEND-FRH\n"},
	                                                      {"END-LSCH\n", "END-LSCH\nLoadSchedule:\n0\n100\n200\nEND-LSCH\n"}})),
	             0.0, "st43", 1};
	auto const &motor{circuit_of(loco).motor.config};
	CHECK(motor.armatureReaction == 0.0);
	CHECK(motor.fieldShare == doctest::Approx(0.45));
	CHECK(motor.ironLossShare == doctest::Approx(0.5));
	CHECK(logged(log, "ArmatureReaction=1.2 ignored: it has to be from 0 to under 1, 0 kept"));
	CHECK(logged(log, "FieldResShare=1.5 ignored: it has to be from 0 to at most 1, 0.45 kept"));
	CHECK(logged(log, "IronLossShare=-0.5 ignored: it has to be from 0 to at most 1, 0.5 kept"));
	CHECK(circuit_of(loco).regulator.config.steps.size() == 2);
	CHECK(circuit_of(loco).config.schedule.size() == 3);
	CHECK(circuit_of(loco).IsDefined());
}

TEST_CASE("st43: running on part of the motors, the disconnector takes a group out") {
	test::scratch_folder const folder{"st43_disconnector"};
	vehicle loco{definition::source(st43_changed(folder, {{"EngineType=DieselElectric", "EngineType=DieselElectric PoweredAxlesEmergency=4"}})), 0.0, "st43", 1};
	auto const driven{test::driving(loco)};
	make_ready(driven);
	REQUIRE(loco->EmergencyMotorsSwitch(true));
	REQUIRE(loco->NPoweredAxles() == 4);
	notch_up_held(driven, 8, 20.0);
	hold_speed(driven, 20.0, 20.0);
	auto const &groups{circuit_of(loco).groups};
	MESSAGE("on two groups: ", groups.Current(0), ", ", groups.Current(1), " and ", groups.Current(2), " A, ", loco->Ft(), " N");
	CHECK(groups.Current(0) > 300.0);
	CHECK(groups.Current(1) == doctest::Approx(groups.Current(0)).epsilon(0.05));
	CHECK(groups.Current(2) == doctest::Approx(0.0));
	CHECK_FALSE(groups.IsAnyTripped());
	CHECK(loco->Ft() > 50000.0);
}

TEST_CASE("st43: restored from a snapshot under full power, it runs on as the one it was saved from") {
	test::reseed_random();
	vehicle first{definition::source(st43_fiz), 0.0, "st43", 1};
	auto const driving_first{test::driving(first)};
	make_ready(driving_first);
	notch_up_held(driving_first, 24, 40.0);
	hold_speed(driving_first, 40.0, 30.0);
	auto const saved{snapshot_of(first.physics())};

	test::reseed_random();
	vehicle second{definition::source(st43_fiz), 0.0, "st43", 1};
	simulation::snapshot::apply_mover(second.physics(), saved);
	CHECK(circuit_of(second).ShaftPower() == circuit_of(first).ShaftPower());
	CHECK(circuit_of(second).Voltage() == circuit_of(first).Voltage());
	CHECK(circuit_of(second).Current() == circuit_of(first).Current());
	CHECK(circuit_of(second).Stage() == circuit_of(first).Stage());
	auto const driving_second{test::driving(second)};
	for (int i = 0; i < 10; ++i) {
		hold_speed(driving_first, 40.0, step_time);
		hold_speed(driving_second, 40.0, step_time);
		CAPTURE(i);
		CHECK(second->Ft() == doctest::Approx(first->Ft()).epsilon(1e-6));
		CHECK(second->enrot == doctest::Approx(first->enrot).epsilon(1e-6));
	}
}

TEST_CASE("st43: restored from a snapshot between 50 and 60 km/h on R, the second stage of the brake is still in") {
	test::reseed_random();
	vehicle first{definition::source(st43_fiz), 0.0, "st43", 1};
	auto const driven{test::driving(first)};
	make_ready(driven);
	REQUIRE(first->BrakeDelaySwitch(bdelay_R));
	hold_speed(driven, 80.0, 10.0);
	for (int i = 0; i < 4; ++i) {
		driven.cab.IncBrakeLevel();
	}
	hold_speed(driven, 80.0, 30.0);
	hold_speed(driven, 55.0, 5.0);
	auto const saved{snapshot_of(first.physics())};

	test::reseed_random();
	vehicle second{definition::source(st43_fiz), 0.0, "st43", 1};
	simulation::snapshot::apply_mover(second.physics(), saved);
	REQUIRE(second->brakes.distributor->latches() == first->brakes.distributor->latches());
	hold_speed(driven, 55.0, 20.0);
	hold_speed(test::driving(second), 55.0, 20.0);
	MESSAGE("the cylinders at 55 km/h: ", first->brakes.cylinderPressure, " bar, restored ", second->brakes.cylinderPressure, " bar");
	CHECK(first->brakes.cylinderPressure == doctest::Approx(6.0).epsilon(0.06));
	CHECK(second->brakes.cylinderPressure == doctest::Approx(first->brakes.cylinderPressure).epsilon(0.01));
}

TEST_CASE("st43: an LSt without RapidOnSpeed switches its second stage at 55 km/h either way, as before") {
	// the EU07's LSt, on R with the full service braking: no hysteresis of the speed, and no latch for it
	auto const at = [](double const Speed, double const Seconds, test::vehicle &Vehicle) {
		for (auto steps{std::lround(Seconds / step_time)}; steps > 0; --steps) {
			Vehicle->SetSpeedForTest(Speed);
			Vehicle.step({}, step_time);
		}
		return Vehicle->brakes.cylinderPressure;
	};
	test::reseed_random();
	test::vehicle eu07{definition::fiz("4e_v1/4e"), 80.0};
	eu07->DecManualBrakeLevel(ManualBrakePosNo);
	eu07->BrakeDelaySwitch(bdelay_R);
	REQUIRE(eu07->brakes.delaySetting == bdelay_R);
	eu07.hold_brake_pipe(5.0);
	at(80.0, 60.0, eu07);
	eu07.hold_brake_pipe(3.5);
	auto const fast{at(80.0, 20.0, eu07)};
	auto const above{at(57.0, 20.0, eu07)};
	auto const below{at(53.0, 20.0, eu07)};
	auto const again{at(57.0, 20.0, eu07)};
	MESSAGE("the cylinders at 80 / 57 / 53 / 57 km/h: ", fast, " / ", above, " / ", below, " / ", again, " bar");
	CHECK(above == doctest::Approx(fast).epsilon(0.01));
	CHECK(below < above - 1.0);
	CHECK(again == doctest::Approx(above).epsilon(0.01));
	// the latches of its valve are those of an LSt as they were: one more only with RapidOnSpeed and RapidOffSpeed
	test::vehicle two_stage{definition::fiz("4e_v1/4e").set("Brake", "RapidOnSpeed", 60).set("Brake", "RapidOffSpeed", 50)};
	CHECK(two_stage->brakes.distributor->latches().size() == eu07->brakes.distributor->latches().size() + 1);
}
