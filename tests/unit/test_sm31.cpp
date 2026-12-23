#include "stdafx.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <fstream>
#include <functional>
#include <numbers>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

#include "consist.h"
#include "doctest.h"
#include "drive.h"

#include "physics/brakes.h"
#include "physics/components/dieselgenerator.h"
#include "physics/components/dieselgovernor.h"
#include "physics/components/excitationprotection.h"
#include "physics/components/shuntcurrentrelay.h"
#include "physics/components/wheelsetadhesion.h"
#include "simulation/simulationsnapshot.h"
#include "simulation/simulationsnapshotmover.h"

// the SM31 (Fablok 411D) as its book gives it (S. Węclewski, "Lokomotywy spalinowe serii SM31"): data/sm31_book.json,
// a definition made from the documentation of the locomotive, not a file of the game. the game's own SM31 crawls at
// 0.3 km/h at full power (COVERAGE.md); this one is the base the work on the physics of the diesel-electrics measures
// itself against. the reference values are those of the physics model the definition comes from

using test::definition;
using test::vehicle;

namespace {

test::track const level{0.15, 0.0};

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

// --------------------------------------------------------------------------------------------- K1, RelayType 3

namespace {

// the relays of the book: the speed contacts SZ1 and SZ2 at 30 and 43 km/h (sm31_book.json, MotorParamTable), the current
// relay PB of a motor up at 272.5 A and down at 180 A, 3 s to go up a stage
definition sm31_relays() {
	return definition::load("sm31_book")
	    .set("Engine", "RelayType", 3)
	    .set("Engine", "ShuntCurrentBlock", 272.5)
	    .set("Engine", "ShuntCurrentRelease", 180)
	    .set("Engine", "ShuntDelay", 3)
	    .set("Engine", "ShuntSpeedHysteresis", 2);
}

// the locomotive with a train of 1000 t behind it: twenty wagons of 50 t
void with_train(test::consist &Train) {
	Train.add(sm31_relays(), 1);
	for (int i = 0; i < 20; ++i) {
		Train.add(definition::load("wagon").set("Param", "M", 50000));
	}
}
constexpr double block_current{272.5};
constexpr double step_time{0.01};

// what the relays did through a run at full power
struct shunting_run {
	double up1{-1.0}; // the speed stage 1 came at [km/h]
	double up2{-1.0};
	double longest_blocked_shunting{0.0}; // the longest a motor took over the block current with the field shunted [s]
	double blocked_shunting{0.0};
	int highest{0};
	int last{0};
	bool blocked{false}; // the current relay picked up at some point
	double down_speed{-1.0}; // the speed the field went back to full at [km/h]

	void record(physics::Vehicle const &Loco) {
		auto const motor{std::abs(Loco.Im) / Loco.NPoweredAxles()};
		auto const stage{Loco.ScndCtrlPos()};
		if (stage > 0 && motor >= block_current) {
			blocked_shunting += step_time;
			longest_blocked_shunting = std::max(longest_blocked_shunting, blocked_shunting);
		}
		else {
			blocked_shunting = 0.0;
		}
		if (up1 < 0.0 && stage >= 1) {
			up1 = Loco.Vel;
		}
		if (up2 < 0.0 && stage >= 2) {
			up2 = Loco.Vel;
		}
		blocked = blocked || Loco.ShuntRelay().IsBlocked();
		if (down_speed < 0.0 && last > 0 && stage == 0) {
			down_speed = Loco.Vel;
		}
		highest = std::max(highest, stage);
		last = stage;
	}
};

// the run stepped by step_time to see each step of the relays, the vigilance acknowledged once a second as test::drive() does
shunting_run run_at_full_power(test::driven const &Driven, test::track const &Track, double const Seconds) {
	shunting_run run;
	auto const steps{static_cast<int>(std::lround(Seconds / step_time))};
	auto const steps_a_second{static_cast<int>(std::lround(1.0 / step_time))};
	for (int i = 0; i < steps; ++i) {
		if (i % steps_a_second == 0 && Driven.cab.SecuritySystem.is_blinking()) {
			Driven.cab.SecuritySystemReset();
		}
		Driven.run(step_time, Track);
		run.record(Driven.controlling);
		REQUIRE_FALSE(Driven.controlling.FuseFlag);
	}
	return run;
}

} // namespace

TEST_CASE("sm31 relays: the current relay picks up and drops out with its hysteresis") {
	physics::ShuntCurrentRelay relay;
	relay.config = {.currentBlock = 272.5, .currentRelease = 180.0, .delay = 3.0, .speedHysteresis = 2.0};
	physics::ShuntCurrentRelay::Inputs in{.motorCurrent = 300.0, .speed = 35.0, .stage = 1, .stages = 2, .upSpeed = 43.0, .downSpeed = 28.0, .dt = 0.05};
	// picked up: back to the full field, after the moment going down takes
	CHECK(relay.Update(in) == 1);
	CHECK(relay.IsBlocked());
	in.motorCurrent = 200.0; // between the two currents: still picked up
	CHECK(relay.Update(in) == 0);
	in.stage = 0;
	in.upSpeed = 30.0;
	CHECK(relay.Update(in) == 0);
	CHECK(relay.IsBlocked());
	CHECK_FALSE(relay.IsExcitationMin());
	in.motorCurrent = 180.0; // dropped out: the stage waits its 3 s, the excitation at its minimum meanwhile
	CHECK(relay.Update(in) == 0);
	CHECK_FALSE(relay.IsBlocked());
	CHECK(relay.IsExcitationMin());
	int stage{0};
	int steps{1};
	while (stage == 0 && steps < 100) {
		stage = relay.Update(in);
		++steps;
	}
	CHECK(stage == 1);
	CHECK(steps * in.dt == doctest::Approx(3.0).epsilon(0.02));
	CHECK_FALSE(relay.IsExcitationMin());
}

TEST_CASE("sm31 relays: down by the speed at the threshold of going down, its hysteresis in it already") {
	physics::ShuntCurrentRelay relay;
	relay.config = {.currentBlock = 272.5, .currentRelease = 180.0, .delay = 3.0, .speedHysteresis = 2.0};
	// the contact SZ1 closes at 30 km/h and opens at 28 (MotorParamTable: Iup 30, Idown 28)
	physics::ShuntCurrentRelay::Inputs in{.motorCurrent = 100.0, .speed = 28.5, .stage = 1, .stages = 2, .upSpeed = 43.0, .downSpeed = 28.0, .dt = 0.05};
	for (int i = 0; i < 10; ++i) {
		CHECK(relay.Update(in) == 1);
	}
	in.speed = 28.0;
	CHECK(relay.Update(in) == 1);
	CHECK_FALSE(relay.IsExcitationMin()); // going down leaves the excitation as it is
	CHECK(relay.Update(in) == 0); // 0.1 s
}

TEST_CASE("sm31 relays: without ShuntCurrentBlock there is no current relay and no delay") {
	physics::ShuntCurrentRelay relay;
	physics::ShuntCurrentRelay::Inputs const in{.motorCurrent = 5000.0, .speed = 31.0, .stage = 0, .stages = 2, .upSpeed = 30.0, .downSpeed = 0.0, .dt = 0.01};
	CHECK(relay.Update(in) == 1);
	CHECK_FALSE(relay.IsBlocked());
	CHECK_FALSE(relay.IsExcitationMin());
}

TEST_CASE("sm31 relays: a definition without the new keys reads none of them") {
	vehicle loco{definition::load("sm31_book"), 0.0, "sm31", 1};
	CHECK(loco->RelayType == 1);
	CHECK(loco->ShuntRelay().config.currentBlock == 0.0);
	CHECK(loco->ShuntRelay().config.currentRelease == 0.0);
	CHECK(loco->ShuntRelay().config.delay == 0.0);
	CHECK(loco->ShuntRelay().config.speedHysteresis == 0.0);
}

TEST_CASE("sm31 relays: with a train of 1000 t the field is shunted at the speed contacts, never over the block current") {
	test::consist train;
	with_train(train);
	auto &loco{train[0]};
	REQUIRE(loco->ShuntRelay().config.currentBlock == doctest::Approx(272.5));
	auto const driven{test::driving(train)};
	get_going(driven);
	notch_up(driven);
	REQUIRE(loco->IsMainCtrlMaxPowerPos());
	auto const run{run_at_full_power(driven, level, 600.0)};
	MESSAGE("stage 1 at ", run.up1, " km/h, stage 2 at ", run.up2, " km/h, ", loco.speed(), " km/h after 600 s, the current relay ", run.blocked ? "picked up" : "released");
	// the model: 30.4 and 43.1 km/h (w6_rozped_1000t.csv)
	CHECK(run.up1 == doctest::Approx(30.0).epsilon(0.1));
	CHECK(run.up2 == doctest::Approx(43.0).epsilon(0.07));
	CHECK(run.last == 2);
	// over the block current the relay takes the field back within its 0.1 s
	CHECK(run.longest_blocked_shunting <= physics::ShuntCurrentRelay::downDelay + 2 * step_time);
}

TEST_CASE("sm31 relays: on a 10 per mille grade with a train of 1000 t the field goes back to full") {
	test::consist train;
	with_train(train);
	auto &loco{train[0]};
	auto const driven{test::driving(train)};
	get_going(driven);
	notch_up(driven);
	// up to speed on the level, shunted
	auto const level_run{run_at_full_power(driven, level, 600.0)};
	REQUIRE(level_run.last == 2);
	test::track const grade{0.15, -0.01}; // up: the gradient of the tests is the fall of the track
	auto const grade_run{run_at_full_power(driven, grade, 300.0)};
	MESSAGE("full field at ", grade_run.down_speed, " km/h, the current relay ", grade_run.blocked ? "picked up" : "released", "; ", loco.speed(), " km/h after 300 s on the grade, ", std::abs(loco->Im) / loco->NPoweredAxles(), " A a motor");
	CHECK(grade_run.last == 0);
	// at full power the current of a motor stays under the block current here, so the speed contact takes the last stage
	// off at its 28 km/h
	CHECK(grade_run.down_speed == doctest::Approx(28.0).epsilon(0.03));
	CHECK(grade_run.longest_blocked_shunting <= physics::ShuntCurrentRelay::downDelay + 2 * step_time);
}


// ------------------------------------------------------------------------------- K2, the generator by its U(I), DEGenUI:

namespace {

std::string const sm31_data{std::string{EU07_UNIT_TESTS_DATA} + "/sm31/"};

// the characteristic of the generator of the model, made non-increasing (data/sm31/degenui_table.txt), as its rows
std::vector<std::array<double, 3>> generator_points() {
	std::vector<std::array<double, 3>> points;
	std::ifstream file{sm31_data + "degenui_table.txt"};
	REQUIRE(file.is_open());
	std::string line;
	while (std::getline(file, line)) {
		std::istringstream row{line};
		std::array<double, 3> point{};
		if (row >> point[0] >> point[1] >> point[2]) {
			points.push_back(point);
		}
	}
	return points;
}

nlohmann::ordered_json generator_rows() {
	auto rows{nlohmann::ordered_json::array()};
	for (auto const &point : generator_points()) {
		rows.push_back(nlohmann::ordered_json::array({static_cast<int>(point[0]), point[1], point[2]}));
	}
	return rows;
}

std::vector<physics::dieselelectric::GeneratorPoint> generator_table(int const Position) {
	std::vector<physics::dieselelectric::GeneratorPoint> table;
	for (auto const &point : generator_points()) {
		if (static_cast<int>(point[0]) == Position) {
			table.push_back({point[1], point[2]});
		}
	}
	return table;
}

// the book's definition with the characteristic of the generator: the excitation at once, no load regulator
definition sm31_generator() {
	return definition::load("sm31_book").set("DEGenUI", "rows", generator_rows());
}

// and with the exciter and the load regulator of the book
definition sm31_regulated() {
	return sm31_generator().set("Engine", "GenExcitationTime", 0.35).set("Engine", "LoadRegulatorTime", 9);
}

// the rows of MotorParamTable of sm31_book.json, by the stage of shunting
constexpr std::array sm31_motor{
    physics::dieselelectric::MotorCurve{16.568, 56.7, 939, 13.678},
    physics::dieselelectric::MotorCurve{15.887, 108.6, 1726, 27.348},
    physics::dieselelectric::MotorCurve{14.592, 147.2, 2149, 40.360},
};
constexpr double sm31_wheel{1.1};
constexpr double sm31_ratio{75.0 / 16.0};

// the vehicle's speed held, as on a roller rig, stepped by step_time with the vigilance acknowledged once a second;
// Each sees the vehicle after every step, with the time since the start of the run
void hold_speed(test::driven const &Driven, double const Speed, double const Seconds, std::function<void(double)> const &Each = {}, test::track const &Track = level) {
	auto const steps{static_cast<int>(std::lround(Seconds / step_time))};
	auto const steps_a_second{static_cast<int>(std::lround(1.0 / step_time))};
	for (int i = 0; i < steps; ++i) {
		if (i % steps_a_second == 0 && Driven.cab.SecuritySystem.is_blinking()) {
			Driven.cab.SecuritySystemReset();
		}
		Driven.controlling.SetSpeedForTest(Speed);
		Driven.run(step_time, Track);
		if (Each) {
			Each((i + 1) * step_time);
		}
	}
}

// standing on a rig: the wheels kept from slipping, as the book measures the current of the short circuit with the
// locomotive braked
test::track const rig{0.6, 0.0};

// the controller up to full power with the speed held
void notch_up_held(test::driven const &Driven, double const Speed, test::track const &Track = level) {
	auto &loco{Driven.controlling};
	loco.IncMainCtrl(1);
	for (int i = 0; i < 90 && false == loco.lineContactors.IsClosed(); ++i) {
		hold_speed(Driven, Speed, 1.0, {}, Track);
	}
	for (int i = 0; i < 60 && false == loco.IsMainCtrlMaxPowerPos(); ++i) {
		loco.IncMainCtrl(1);
		hold_speed(Driven, Speed, 1.0, {}, Track);
	}
}

} // namespace

// RelayType=3 did nothing before the relays of the current: a definition with it and without ShuntCurrentBlock still
// shunts no field
TEST_CASE("sm31 relays: RelayType 3 without ShuntCurrentBlock shunts no field, as before") {
	vehicle loco{definition::load("sm31_book").set("Engine", "RelayType", 3), 50.0, "sm31", 1};
	auto const driven{test::driving(loco)};
	REQUIRE(test::start_up(driven, level));
	test::release_brakes(driven.cab);
	for (int i = 0; i < 3 && loco->DirActive <= 0; ++i) {
		loco->DirectionForward();
	}
	notch_up_held(driven, 50.0);
	REQUIRE(loco->IsMainCtrlMaxPowerPos());
	auto stage{0};
	hold_speed(driven, 50.0, 10.0, [&loco, &stage](double) { stage = std::max(stage, loco->ScndCtrlPos()); });
	CHECK(stage == 0);
}

TEST_CASE("sm31 generator: the moment of a motor is the inverse of its current") {
	vehicle loco{definition::load("sm31_book"), 0.0, "sm31", 1};
	for (auto const moment : {50.0, 500.0, 900.0, 3000.0, 6000.0}) {
		// dieselelectric_motor_current() gives all the motors at the stage of shunting 0
		auto const current{loco->dieselelectric_motor_current(moment) / loco->NPoweredAxles()};
		CHECK(physics::dieselelectric::MotorMoment(sm31_motor[0], current) == doctest::Approx(moment).epsilon(1e-9));
	}
}

TEST_CASE("sm31 generator: the voltage of the table is linear between its points and held past its ends") {
	std::vector<physics::dieselelectric::GeneratorPoint> const table{{0.0, 100.0}, {100.0, 80.0}, {200.0, 40.0}};
	CHECK(physics::dieselelectric::TableVoltage(table, 0.0) == doctest::Approx(100.0));
	CHECK(physics::dieselelectric::TableVoltage(table, 50.0) == doctest::Approx(90.0));
	CHECK(physics::dieselelectric::TableVoltage(table, 150.0) == doctest::Approx(60.0));
	CHECK(physics::dieselelectric::TableVoltage(table, 300.0) == doctest::Approx(40.0));
	CHECK(physics::dieselelectric::TableVoltage({}, 50.0) == 0.0);
}

TEST_CASE("sm31 generator: the balance of the circuit gives the force of the model's own solver") {
	std::ifstream file{sm31_data + "k2_solver_check.csv"};
	REQUIRE(file.is_open());
	std::string line;
	std::getline(file, line); // the header
	int rows{0};
	while (std::getline(file, line)) {
		std::ranges::replace(line, ',', ' ');
		std::istringstream row{line};
		int position{0};
		double speed{0.0};
		int stage{0};
		double model_current{0.0};
		double solver_current{0.0};
		double model_force{0.0};
		double solver_force{0.0};
		auto const read{static_cast<bool>(row >> position >> speed >> stage >> model_current >> solver_current >> model_force >> solver_force)};
		REQUIRE(read);
		auto const table{generator_table(position)};
		physics::dieselelectric::BalanceInput const input{
		    .table = table,
		    .motor = sm31_motor[static_cast<std::size_t>(stage)],
		    .motors = 6,
		    .motorResistance = 0.0275 * 6,
		    .efficiency = 0.975,
		    .motorOmega = speed / 3.6 / (sm31_wheel / 2.0) * sm31_ratio,
		};
		auto const result{physics::dieselelectric::BalanceCurrent(input)};
		auto const force{6.0 * result.motorMoment * sm31_ratio / (sm31_wheel / 2.0)};
		INFO("position ", position, " at ", speed, " km/h");
		CHECK(force == doctest::Approx(solver_force).epsilon(0.01));
		CHECK(result.current == doctest::Approx(solver_current).epsilon(0.01));
		++rows;
	}
	CHECK(rows == 220);
}

TEST_CASE("sm31 generator: rolling back against the reverser the motors take more current than standing, not less") {
	// starting a heavy train on a grade it can roll back: the electromotive force of the motors then adds to the voltage of the
	// generator (the review of #711)
	auto const table{generator_table(6)};
	auto const balance{[&table](double const omega) {
		physics::dieselelectric::BalanceInput const input{
		    .table = table,
		    .motor = sm31_motor[0],
		    .motors = 6,
		    .motorResistance = 0.0275 * 6,
		    .efficiency = 0.975,
		    .motorOmega = omega,
		};
		return physics::dieselelectric::BalanceCurrent(input).current;
	}};
	auto const omega{5.0 / 3.6 / (sm31_wheel / 2.0) * sm31_ratio};
	auto const forward{balance(omega)};
	auto const standing{balance(0.0)};
	auto const back{balance(-omega)};
	CHECK(forward < standing);
	CHECK(standing <= back);
}

TEST_CASE("sm31 generator: the table reads as written, each position's voltage at no current that of WWList") {
	vehicle loco{sm31_generator(), 0.0, "sm31", 1};
	auto const &tables{loco->Generator().config.tables};
	CHECK(tables[0].empty());
	CHECK(tables[1].empty());
	for (int position = 2; position <= 11; ++position) {
		auto const &table{tables[static_cast<std::size_t>(position)]};
		REQUIRE_FALSE(table.empty());
		INFO("position ", position);
		CHECK(table.front().current == 0.0);
		CHECK(table.front().voltage == doctest::Approx(loco->DElist[position].Umax).epsilon(0.01));
		CHECK(std::ranges::is_sorted(table, {}, &physics::dieselelectric::GeneratorPoint::current));
	}
	// none of the keys: the motors' winding resistance, no lag, no regulator
	CHECK(loco->Generator().config.motorCircuitRes == 0.0);
	CHECK(loco->Generator().config.excitationTime == 0.0);
	CHECK(loco->Generator().config.loadRegulatorTime == 0.0);
	CHECK_FALSE(vehicle(definition::load("sm31_book"), 0.0, "sm31", 1)->Generator().HasTables());
}

TEST_CASE("sm31 generator: at full power the force at speed is the model's") {
	// the model's force at full power (k2_solver_check.csv, F_model_N), at the stage of shunting of the model
	struct point {
		double speed;
		double force;
	};
	for (auto const &[speed, force] : {point{10.0, 238314}, point{20.0, 127414}, point{40.0, 63783}, point{60.0, 41932}}) {
		vehicle loco{sm31_generator(), speed, "sm31", 1};
		auto const driven{test::driving(loco)};
		REQUIRE(test::start_up(driven, level));
		test::release_brakes(driven.cab);
		for (int i = 0; i < 3 && loco->DirActive <= 0; ++i) {
			loco->DirectionForward();
		}
		notch_up_held(driven, speed);
		REQUIRE(loco->IsMainCtrlMaxPowerPos());
		hold_speed(driven, speed, 20.0);
		INFO(speed, " km/h: ", loco->Ft(), " N, ", loco->Im, " A, ", loco->EngineVoltage, " V, stage ", loco->ScndCtrlPos());
		CHECK(loco->Ft() == doctest::Approx(force).epsilon(0.08));
	}
}

TEST_CASE("sm31 generator: standing at full power the motors take the current of the book's short circuit") {
	vehicle loco{sm31_generator(), 0.0, "sm31", 1};
	auto const driven{test::driving(loco)};
	REQUIRE(test::start_up(driven, level));
	test::release_brakes(driven.cab);
	for (int i = 0; i < 3 && loco->DirActive <= 0; ++i) {
		loco->DirectionForward();
	}
	notch_up_held(driven, 0.0, rig);
	hold_speed(driven, 0.0, 20.0, {}, rig);
	MESSAGE("standing: ", loco->Im, " A, ", loco->EngineVoltage, " V");
	CHECK(loco->Im == doctest::Approx(3133.0).epsilon(60.0 / 3133.0));
	CHECK(loco->EngineVoltage < 130.0);
	CHECK_FALSE(loco->FuseFlag);
}

// --------------------------------------------------------------------- K3, the exciter and the load regulator

TEST_CASE("sm31 generator: standing, notched up a notch a second, the current follows to the short circuit") {
	vehicle loco{sm31_regulated(), 0.5, "sm31", 1};
	auto const driven{test::driving(loco)};
	REQUIRE(test::start_up(driven, level));
	test::release_brakes(driven.cab);
	for (int i = 0; i < 3 && loco->DirActive <= 0; ++i) {
		loco->DirectionForward();
	}
	hold_speed(driven, 0.5, 5.0, {}, rig);
	struct trace {
		double highest{0.0};
		std::array<double, 16> at{}; // the whole seconds
		void take(double const Time, double const Current) {
			highest = std::max(highest, Current);
			if (auto const second{static_cast<std::size_t>(std::lround(Time * 100.0))}; second % 100 == 0 && second / 100 < at.size()) {
				at[second / 100] = Current;
			}
		}
	};
	trace current;
	// the model: position 11 at 11 s, 3124 A at 12 s, 3150 A at 14 s (k3_transients.csv)
	for (int second = 0; second < 16; ++second) {
		if (second < 11) {
			loco->IncMainCtrl(1);
		}
		hold_speed(driven, 0.5, 1.0, [&loco, &current, second](double const Time) { current.take(second + Time, loco->Im); }, rig);
	}
	MESSAGE("standing: ", current.at[11], " A at 11 s, ", current.at[12], " A at 12 s, ", current.at[14], " A at 14 s, highest ", current.highest, " A");
	REQUIRE(loco->IsMainCtrlMaxPowerPos());
	CHECK(current.at[14] >= 0.95 * loco->Im);
	CHECK(current.highest <= loco->ImaxLo());
}

TEST_CASE("sm31 generator: at 40 km/h from full power to position 6 the load regulator lags, then settles") {
	vehicle loco{sm31_regulated(), 40.0, "sm31", 1};
	auto const driven{test::driving(loco)};
	REQUIRE(test::start_up(driven, level));
	test::release_brakes(driven.cab);
	for (int i = 0; i < 3 && loco->DirActive <= 0; ++i) {
		loco->DirectionForward();
	}
	notch_up_held(driven, 40.0);
	hold_speed(driven, 40.0, 30.0);
	REQUIRE(loco->IsMainCtrlMaxPowerPos());
	while (loco->MainCtrlPos() > 6) {
		loco->DecMainCtrl(1);
	}
	// the model: 799 kW at once, 136 kW at 5.75 s, then up to 261 kW, within 2 % of it from about 16 s (k3_transients.csv)
	constexpr double settled{261.0};
	std::vector<std::pair<double, double>> power; // [s], [kW]
	hold_speed(driven, 40.0, 30.0, [&loco, &power](double const Time) { power.emplace_back(Time, loco->EngineVoltage * loco->Im / 1000.0); });
	auto const final_power{power.back().second};
	double lowest_early{final_power};
	double settling{0.0}; // the last time the power was more than 2 % off its final
	for (auto const &[time, value] : power) {
		if (time <= 6.0) {
			lowest_early = std::min(lowest_early, value);
		}
		if (std::abs(value - final_power) > 0.02 * final_power) {
			settling = time;
		}
	}
	MESSAGE("to position 6: lowest ", lowest_early, " kW in 6 s, ", power[999].second, " kW at 10 s, ", final_power, " kW at 30 s, within 2 % of it from ", settling, " s");
	CHECK(lowest_early < 0.6 * settled);
	CHECK(final_power == doctest::Approx(settled).epsilon(0.1));
	CHECK(settling == doctest::Approx(16.0).epsilon(3.0 / 16.0));
}

// ------------------------------------------------------------------------------------------- K1 to K3 together

namespace {

// the relays of RelayType 3 with the generator, its exciter and its load regulator
definition sm31_driven() {
	return sm31_regulated()
	    .set("Engine", "RelayType", 3)
	    .set("Engine", "ShuntCurrentBlock", 272.5)
	    .set("Engine", "ShuntCurrentRelease", 180)
	    .set("Engine", "ShuntDelay", 3)
	    .set("Engine", "ShuntSpeedHysteresis", 2);
}

} // namespace

TEST_CASE("sm31 driven: alone at full power from rest") {
	vehicle loco{sm31_driven(), 0.0, "sm31", 1};
	auto const driven{test::driving(loco)};
	get_going(driven);
	notch_up(driven);
	auto const run{run_at_full_power(driven, level, 60.0)};
	MESSAGE("alone: stage 1 at ", run.up1, " km/h, stage 2 at ", run.up2, " km/h, ", loco.speed(), " km/h after 60 s");
	// the model: 69.8 km/h after 60 s (w6_rozped_0t.csv); the running resistance of the simulator is its own
	CHECK(loco.speed() == doctest::Approx(69.8).epsilon(0.1));
	CHECK(run.up1 == doctest::Approx(30.0).epsilon(0.1));
	CHECK(run.up2 == doctest::Approx(43.0).epsilon(0.07));
	CHECK(run.last == 2);
}

TEST_CASE("sm31 driven: with a train of 1000 t at full power from rest") {
	test::consist train;
	train.add(sm31_driven(), 1);
	for (int i = 0; i < 20; ++i) {
		train.add(definition::load("wagon").set("Param", "M", 50000));
	}
	auto const &loco{train[0]};
	auto const driven{test::driving(train)};
	get_going(driven);
	notch_up(driven);
	auto const first{run_at_full_power(driven, level, 120.0)};
	auto const at120{loco.speed()};
	auto const rest{run_at_full_power(driven, level, 480.0)};
	MESSAGE("with 1000 t: stage 1 at ", first.up1, " km/h, stage 2 at ", rest.up2 > 0.0 ? rest.up2 : first.up2, " km/h, ", at120, " km/h after 120 s, ", loco.speed(), " km/h after 600 s, longest over the block ", std::max(first.longest_blocked_shunting, rest.longest_blocked_shunting), " s");
	// the model: 32.2 km/h after 120 s, 49.6 km/h after 600 s (w6_rozped_1000t.csv); the wagons of the simulator roll
	// more easily than those of the model, more so the faster they go, so only the start is compared
	CHECK(at120 == doctest::Approx(32.2).epsilon(0.15));
	CHECK(first.up1 == doctest::Approx(30.0).epsilon(0.1));
	CHECK(rest.last == 2);
	CHECK(std::max(first.longest_blocked_shunting, rest.longest_blocked_shunting) <= physics::ShuntCurrentRelay::downDelay + 2 * step_time);
}

// ------------------------------------------------------------------------------------------- K4, the fuel

namespace {

// the fuel of the book: 225 g/kWh, 14.5 kg/h idling
definition sm31_fuelled() {
	return sm31_regulated().set("Engine", "FuelSFC", 225).set("Engine", "FuelIdle", 14.5);
}

} // namespace

TEST_CASE("sm31 fuel: without the keys, the fuel of the heat model as it always was") {
	vehicle loco{definition::load("sm31_book"), 0.0, "sm31", 1};
	CHECK(loco->diesel.specificFuelConsumption == 210.0);
	CHECK(loco->diesel.idleFuelConsumption == 12.0);
	vehicle fuelled{sm31_fuelled(), 0.0, "sm31", 1};
	CHECK(fuelled->diesel.specificFuelConsumption == 225.0);
	CHECK(fuelled->diesel.idleFuelConsumption == 14.5);
}

TEST_CASE("sm31 fuel: an hour idling burns the book's 14.5 kg") {
	vehicle loco{sm31_fuelled(), 0.0, "sm31", 1};
	auto const driven{test::driving(loco)};
	REQUIRE(test::start_up(driven, level));
	auto const before{loco->diesel.fuelConsumedTotal};
	test::drive(driven, level, 3600.0);
	REQUIRE(loco->lineBreaker.IsClosed());
	auto const burnt{(loco->diesel.fuelConsumedTotal - before) * DieselEngine::fuelDensity};
	MESSAGE("idling: ", burnt, " kg in an hour, ", loco->diesel.fuelConsumptionActual, " l/h");
	CHECK(burnt == doctest::Approx(14.5).epsilon(0.5 / 14.5));
}

TEST_CASE("sm31 fuel: at full power the fuel follows the power of the generator") {
	vehicle loco{sm31_fuelled(), 40.0, "sm31", 1};
	auto const driven{test::driving(loco)};
	REQUIRE(test::start_up(driven, level));
	test::release_brakes(driven.cab);
	for (int i = 0; i < 3 && loco->DirActive <= 0; ++i) {
		loco->DirectionForward();
	}
	notch_up_held(driven, 40.0);
	REQUIRE(loco->IsMainCtrlMaxPowerPos());
	hold_speed(driven, 40.0, 30.0);
	auto const before{loco->diesel.fuelConsumedTotal};
	double expected{0.0}; // [kg], by FuelSFC of the power of each step and FuelIdle
	double energy{0.0}; // [kWh]
	hold_speed(driven, 40.0, 600.0, [&loco, &expected, &energy](double) {
		expected += (0.225 * loco->EnginePower + 14.5) / 3600.0 * step_time;
		energy += loco->EnginePower / 3600.0 * step_time;
	});
	auto const burnt{(loco->diesel.fuelConsumedTotal - before) * DieselEngine::fuelDensity};
	MESSAGE("full power at 40 km/h: ", burnt, " kg in 600 s for ", energy, " kWh, ", loco->EnginePower, " kW");
	CHECK(burnt == doctest::Approx(expected).epsilon(0.02));
	// the generator at its power of the table, not the 15 % more of the old path
	CHECK(loco->EnginePower == doctest::Approx(loco->EngineVoltage * loco->Im / 1000.0));
}


// ------------------------------------------------------------------------------------------- K9, the excitation cut

TEST_CASE("sm31 excitation: the overspeed relay cuts above its speed and holds it until the controller is back at 0") {
	// the book, p. 112-113: PSM drops SPR, which at a power position holds only on its own contact
	physics::ExcitationProtection guard;
	guard.config.overspeed = 80.0;
	guard.Update(80.0, false, false);
	CHECK_FALSE(guard.IsCut());
	guard.Update(80.5, false, false);
	CHECK(guard.IsCut());
	CHECK(guard.IsOverspeedTripped());
	// slower, the controller still at a power position: held
	guard.Update(60.0, false, false);
	CHECK(guard.IsCut());
	// the controller at 0 while still over the speed of the relay: held
	guard.Update(81.0, false, true);
	CHECK(guard.IsCut());
	// the controller at 0 under it: given back
	guard.Update(79.0, false, true);
	CHECK_FALSE(guard.IsCut());
	CHECK_FALSE(guard.IsOverspeedTripped());
}

TEST_CASE("sm31 excitation: the security system braking cuts it only with SecurityExcitationOff") {
	physics::ExcitationProtection guard;
	guard.Update(120.0, true, false);
	CHECK_FALSE(guard.IsCut());
	guard.config.securityBraking = true;
	guard.Update(10.0, true, false);
	CHECK(guard.IsCut());
	CHECK_FALSE(guard.IsOverspeedTripped());
	guard.Update(10.0, false, false);
	CHECK_FALSE(guard.IsCut());
}

TEST_CASE("sm31 excitation: a definition without the new keys reads none of them") {
	vehicle loco{definition::load("sm31_book"), 0.0, "sm31", 1};
	CHECK(loco->ExcitationGuard().config.overspeed == 0.0);
	CHECK_FALSE(loco->ExcitationGuard().config.securityBraking);
	vehicle guarded{definition::load("sm31_book").set("Engine", "OverspeedExcitationOff", 80).set("Engine", "SecurityExcitationOff", "Yes"), 0.0, "sm31", 1};
	CHECK(guarded->ExcitationGuard().config.overspeed == 80.0);
	CHECK(guarded->ExcitationGuard().config.securityBraking);
}

namespace {

// at full power with the speed held at Speed, then the speed held at Over for Seconds
vehicle tripped_at_full_power(definition const &Definition, double const Speed, double const Over, double const Seconds) {
	vehicle loco{Definition, Speed, "sm31", 1};
	auto const driven{test::driving(loco)};
	REQUIRE(test::start_up(driven, level));
	test::release_brakes(driven.cab);
	for (int i = 0; i < 3 && loco->DirActive <= 0; ++i) {
		loco->DirectionForward();
	}
	notch_up_held(driven, Speed);
	REQUIRE(loco->IsMainCtrlMaxPowerPos());
	REQUIRE(loco->lineContactors.IsClosed());
	hold_speed(driven, Over, Seconds);
	return loco;
}

} // namespace

TEST_CASE("sm31 excitation: over 80 km/h the force goes with the line contactors, and comes back only after the controller at 0") {
	auto const definition{sm31_regulated().set("Engine", "OverspeedExcitationOff", 80)};
	auto loco{tripped_at_full_power(definition, 70.0, 81.0, 20.0)};
	auto const driven{test::driving(loco)};
	CHECK(loco->ExcitationGuard().IsOverspeedTripped());
	CHECK_FALSE(loco->lineContactors.IsClosed());
	CHECK(std::abs(loco->Ft()) < 100.0);
	// slower, the controller left at full power: still no force, the contactors open
	hold_speed(driven, 70.0, 20.0);
	MESSAGE("at 70 km/h, the controller at full power: ", loco->Ft(), " N");
	CHECK(loco->IsMainCtrlMaxPowerPos());
	CHECK(loco->ExcitationGuard().IsOverspeedTripped());
	CHECK_FALSE(loco->lineContactors.IsClosed());
	CHECK(std::abs(loco->Ft()) < 100.0);
	// the controller back to 0 and up again: the force as without the relay
	for (int i = 0; i < 60 && loco->MainCtrlPowerPos() > 0; ++i) {
		loco->DecMainCtrl(1);
	}
	hold_speed(driven, 70.0, 2.0);
	CHECK_FALSE(loco->ExcitationGuard().IsOverspeedTripped());
	notch_up_held(driven, 70.0);
	REQUIRE(loco->IsMainCtrlMaxPowerPos());
	hold_speed(driven, 70.0, 20.0);
	CHECK(loco->lineContactors.IsClosed());
	vehicle plain{tripped_at_full_power(sm31_regulated(), 70.0, 70.0, 20.0)};
	MESSAGE("at 70 km/h again: ", loco->Ft(), " N, without the relay ", plain->Ft(), " N");
	CHECK(loco->Ft() == doctest::Approx(plain->Ft()).epsilon(0.02));
}

// the traction, the relay with it, isn't worked out with the reverser in neutral: coasting in neutral doesn't make the
// relay drop out, it does once the reverser is put back, the controller at 0 and the speed at 80 km/h or less
TEST_CASE("sm31 excitation: coasting over 80 km/h in neutral, the relay stays picked up") {
	auto loco{tripped_at_full_power(sm31_regulated().set("Engine", "OverspeedExcitationOff", 80), 70.0, 81.0, 5.0)};
	auto const driven{test::driving(loco)};
	REQUIRE(loco->ExcitationGuard().IsOverspeedTripped());
	for (int i = 0; i < 60 && loco->MainCtrlPowerPos() > 0; ++i) {
		loco->DecMainCtrl(1);
	}
	for (int i = 0; i < 3 && loco->DirActive > 0; ++i) {
		loco->DirectionBackward();
	}
	REQUIRE(loco->DirActive == 0);
	hold_speed(driven, 90.0, 5.0);
	CHECK(loco->ExcitationGuard().IsOverspeedTripped());
	hold_speed(driven, 75.0, 2.0);
	CHECK(loco->ExcitationGuard().IsOverspeedTripped());
	loco->DirectionForward();
	REQUIRE(loco->DirActive == 1);
	hold_speed(driven, 75.0, 2.0);
	CHECK_FALSE(loco->ExcitationGuard().IsOverspeedTripped());
}

TEST_CASE("sm31 excitation: the relay works without DEGenUI too") {
	auto loco{tripped_at_full_power(definition::load("sm31_book").set("Engine", "OverspeedExcitationOff", 80), 70.0, 81.0, 5.0)};
	CHECK(loco->ExcitationGuard().IsOverspeedTripped());
	CHECK_FALSE(loco->lineContactors.IsClosed());
	CHECK(loco->Ft() == 0.0);
}

TEST_CASE("sm31 excitation: the vigilance braking takes the force with SecurityExcitationOff") {
	vehicle loco{sm31_regulated().set("Engine", "SecurityExcitationOff", "Yes"), 40.0, "sm31", 1};
	auto const driven{test::driving(loco)};
	REQUIRE(test::start_up(driven, level));
	test::release_brakes(driven.cab);
	for (int i = 0; i < 3 && loco->DirActive <= 0; ++i) {
		loco->DirectionForward();
	}
	notch_up_held(driven, 40.0);
	REQUIRE(loco->IsMainCtrlMaxPowerPos());
	hold_speed(driven, 40.0, 5.0);
	auto const pulling{loco->Ft()};
	// the vigilance left unacknowledged until it brakes, then a few seconds more for the exciter to die out
	int braking_steps{0};
	int step{0};
	while (step < static_cast<int>(120.0 / step_time) && braking_steps < static_cast<int>(3.0 / step_time)) {
		loco->SetSpeedForTest(40.0);
		driven.run(step_time, level);
		if (driven.cab.SecuritySystem.is_braking()) {
			++braking_steps;
		}
		++step;
	}
	MESSAGE("pulling ", pulling, " N, braking ", loco->Ft(), " N");
	REQUIRE(driven.cab.SecuritySystem.is_braking());
	CHECK(pulling > 10000.0);
	CHECK(std::abs(loco->Ft()) < 100.0);
}

// ------------------------------------------------------------------------------------------- K5, the engine's governor

namespace {

// the governor of the book with the top of sm31_book.json's WWList
physics::DieselGovernor sm31_governor() {
	physics::DieselGovernor governor;
	governor.SetRating(1000.0, 811.0);
	return governor;
}

// the governed engine at the revolutions set, its load changed to Load at the time of Step; the revolutions after each
// step of 0.01 s [rpm]
std::vector<double> governed_rpm(double const Rpm, double const Load, double const Step, double const Seconds) {
	auto governor{sm31_governor()};
	auto revolutions{Rpm / 60.0};
	governor.Engage(revolutions, 0.0);
	std::vector<double> rpm;
	for (int i = 0; i < static_cast<int>(std::lround(Seconds / step_time)); ++i) {
		auto const load{i * step_time >= Step ? Load : 0.0};
		revolutions = governor.Update({.setRevolutions = Rpm / 60.0, .revolutions = revolutions, .load = load, .dt = step_time});
		rpm.push_back(60.0 * revolutions);
	}
	return rpm;
}

} // namespace

TEST_CASE("sm31 governor: the moment at full load is that of the top of WWList taken back through the generator, and the engine's own needs, with a reserve") {
	auto const governor{sm31_governor()};
	auto const top{1.1 * (811e3 / 0.94 + 0.15 * 811e3)};
	CHECK(governor.FullLoadPower(1000.0) == doctest::Approx(top));
	CHECK(governor.FullLoadPower(496.0) == doctest::Approx(top * 0.496));
	CHECK(governor.AuxiliaryPower(496.0) == doctest::Approx(0.15 * 811e3 * 0.496));
	CHECK(governor.SteadyRack(1000.0 / 60.0, 811.0) == doctest::Approx(1.0 / 1.1));
	CHECK(governor.SteadyRack(1000.0 / 60.0, 0.0) == doctest::Approx(0.15 * 811e3 / top));
}

// the gain of the governor of the model is for the error relative to the rated revolutions: 3 a whole 1000 rpm. a load
// of 600 kW at once, which the generator never puts on so (its field takes 1.2 s), then dips the engine by 157 rpm, as
// the governor of the model (silnik_spalinowy.py) does with this moment of the engine; it overshoots by about 30 rpm and
// settles within the book's 20 rpm (p. 141) in some 8 s
TEST_CASE("sm31 governor: at 1000 rpm a load of 600 kW at once, the dip and the recovery") {
	auto const rpm{governed_rpm(1000.0, 600.0, 1.0, 20.0)};
	auto const lowest{*std::ranges::min_element(rpm)};
	double last_away{0.0}; // the last time the revolutions are more than 5 rpm off [s]
	for (std::size_t i = 0; i < rpm.size(); ++i) {
		if (std::abs(rpm[i] - 1000.0) > 5.0) {
			last_away = static_cast<double>(i + 1) * step_time;
		}
	}
	MESSAGE("the dip ", 1000.0 - lowest, " rpm, back within 5 rpm ", last_away - 1.0, " s after the step");
	CHECK(1000.0 - lowest == doctest::Approx(157.0).epsilon(0.05));
	CHECK(last_away - 1.0 < 12.0);
	// settled, within the book's 20 rpm (p. 141)
	CHECK(std::abs(rpm.back() - 1000.0) < 2.0);
	for (auto i = static_cast<std::size_t>(10.0 / step_time); i < rpm.size(); ++i) {
		REQUIRE(std::abs(rpm[i] - 1000.0) < 20.0);
	}
}

// a step of 0.033 s, which the governor splits into seven of 0.0047 s, against steps of 0.001 s: the load of 600 kW at
// once dips the engine by 157 rpm, and the two stay within 1 rpm of each other all the way
TEST_CASE("sm31 governor: the steps of the integration don't change the answer") {
	auto coarse{sm31_governor()};
	auto fine{sm31_governor()};
	coarse.Engage(1000.0 / 60.0, 0.0);
	fine.Engage(1000.0 / 60.0, 0.0);
	auto coarse_revolutions{1000.0 / 60.0};
	auto fine_revolutions{1000.0 / 60.0};
	auto lowest{1000.0};
	auto farthest{0.0};
	for (int i = 0; i < 300; ++i) {
		coarse_revolutions = coarse.Update({.setRevolutions = 1000.0 / 60.0, .revolutions = coarse_revolutions, .load = 600.0, .dt = 0.033});
		for (int j = 0; j < 33; ++j) {
			fine_revolutions = fine.Update({.setRevolutions = 1000.0 / 60.0, .revolutions = fine_revolutions, .load = 600.0, .dt = 0.001});
		}
		lowest = std::min(lowest, 60.0 * fine_revolutions);
		farthest = std::max(farthest, 60.0 * std::abs(coarse_revolutions - fine_revolutions));
	}
	MESSAGE("the dip to ", lowest, " rpm; the steps of 0.033 s at most ", farthest, " rpm from those of 0.001 s");
	CHECK(1000.0 - lowest > 100.0);
	CHECK(farthest < 1.0);
	CHECK(60.0 * coarse_revolutions == doctest::Approx(60.0 * fine_revolutions).epsilon(1e-4));
}

TEST_CASE("sm31 governor: primed without time passing, with RackTime=0, the rack stays where it is") {
	auto governor{sm31_governor()};
	governor.config.rackTime = 0.0;
	governor.Prime(300.0 / 60.0, 100.0 / 60.0, 0.0);
	CHECK(governor.Rack() == 0.0);
	governor.Prime(300.0 / 60.0, 100.0 / 60.0, 0.01);
	CHECK(std::isfinite(governor.Rack()));
	CHECK(governor.Rack() > 0.0);
}

TEST_CASE("sm31 governor: a definition without DieselTorqueModel keeps the ramp") {
	vehicle loco{definition::load("sm31_book"), 0.0, "sm31", 1};
	CHECK_FALSE(loco->Governor().config.enabled);
	vehicle governed{definition::load("sm31_book").set("Engine", "DieselTorqueModel", "Yes").set("Engine", "EngineInertia", 250).set("Engine", "GovernorGain", 2.5).set("Engine", "GovernorTi", 1.5).set("Engine", "RackTime", 0.2).set("Engine", "GeneratorEff", 0.95), 0.0, "sm31", 1};
	CHECK(governed->Governor().config.enabled);
	CHECK(governed->Governor().config.inertia == 250.0);
	CHECK(governed->Governor().config.gain == 2.5);
	CHECK(governed->Governor().config.integralTime == 1.5);
	CHECK(governed->Governor().config.rackTime == 0.2);
	CHECK(governed->Governor().config.generatorEfficiency == 0.95);
}

namespace {

definition sm31_governed() {
	return sm31_regulated().set("Engine", "DieselTorqueModel", "Yes");
}

} // namespace

TEST_CASE("sm31 governor: started up, the engine idles at the revolutions of position 0, governed") {
	vehicle loco{sm31_governed(), 0.0, "sm31", 1};
	auto const driven{test::driving(loco)};
	REQUIRE(test::start_up(driven, level));
	test::drive(driven, level, 30.0);
	CHECK(loco->Governor().IsEngaged());
	CHECK(60.0 * loco->enrot == doctest::Approx(496.0).epsilon(0.005));
	CHECK(loco->Governor().Rack() > 0.0);
	CHECK(loco->Governor().Rack() < 0.5);
}

TEST_CASE("sm31 governor: notched up to full power at 40 km/h, the engine runs up and holds its revolutions") {
	vehicle loco{sm31_governed(), 40.0, "sm31", 1};
	auto const driven{test::driving(loco)};
	REQUIRE(test::start_up(driven, level));
	test::release_brakes(driven.cab);
	for (int i = 0; i < 3 && loco->DirActive <= 0; ++i) {
		loco->DirectionForward();
	}
	notch_up_held(driven, 40.0);
	REQUIRE(loco->IsMainCtrlMaxPowerPos());
	hold_speed(driven, 40.0, 30.0);
	double lowest{1e9};
	double highest{0.0};
	hold_speed(driven, 40.0, 30.0, [&loco, &lowest, &highest](double) {
		lowest = std::min(lowest, 60.0 * loco->enrot);
		highest = std::max(highest, 60.0 * loco->enrot);
	});
	MESSAGE("full power at 40 km/h: ", lowest, " to ", highest, " rpm, rack ", loco->Governor().Rack(), ", ", loco->EnginePower, " kW");
	CHECK(lowest > 980.0);
	CHECK(highest < 1020.0);
	CHECK(loco->EnginePower > 700.0);
}

TEST_CASE("sm31 governor: from full power to 0 the revolutions go down to idling") {
	vehicle loco{sm31_governed(), 40.0, "sm31", 1};
	auto const driven{test::driving(loco)};
	REQUIRE(test::start_up(driven, level));
	test::release_brakes(driven.cab);
	for (int i = 0; i < 3 && loco->DirActive <= 0; ++i) {
		loco->DirectionForward();
	}
	notch_up_held(driven, 40.0);
	hold_speed(driven, 40.0, 20.0);
	while (loco->MainCtrlPos() > 0) {
		loco->DecMainCtrl(1);
	}
	hold_speed(driven, 40.0, 30.0);
	CHECK(60.0 * loco->enrot == doctest::Approx(496.0).epsilon(0.005));
}

TEST_CASE("sm31 governor: with a train of 1000 t from rest, notched up a notch a second, the engine never stalls") {
	auto const speed_after{[](definition const &Definition, double &Lowest) {
		test::consist train;
		train.add(Definition, 1);
		for (int i = 0; i < 20; ++i) {
			train.add(definition::load("wagon").set("Param", "M", 50000));
		}
		auto &loco{train[0]};
		auto const driven{test::driving(train)};
		get_going(driven);
		notch_up(driven);
		Lowest = 1e9;
		for (int second = 0; second < 120; ++second) {
			test::drive(driven, level, 1.0);
			Lowest = std::min(Lowest, 60.0 * loco->enrot);
		}
		return loco.speed();
	}};
	double lowest_ramped{0.0};
	double lowest_governed{0.0};
	auto const ramped{speed_after(sm31_driven(), lowest_ramped)};
	auto const governed{speed_after(sm31_driven().set("Engine", "DieselTorqueModel", "Yes"), lowest_governed)};
	MESSAGE("after 120 s: ", ramped, " km/h by the ramp, ", governed, " km/h governed; the lowest revolutions at full power ", lowest_ramped, " and ", lowest_governed, " rpm");
	CHECK(governed == doctest::Approx(ramped).epsilon(0.05));
	CHECK(lowest_governed > 950.0);
}

TEST_CASE("sm31 governor: without DEGenUI, at full power at 40 km/h the engine holds its revolutions") {
	vehicle loco{definition::load("sm31_book").set("Engine", "DieselTorqueModel", "Yes"), 40.0, "sm31", 1};
	auto const driven{test::driving(loco)};
	REQUIRE(test::start_up(driven, level));
	test::release_brakes(driven.cab);
	for (int i = 0; i < 3 && loco->DirActive <= 0; ++i) {
		loco->DirectionForward();
	}
	notch_up_held(driven, 40.0);
	REQUIRE(loco->IsMainCtrlMaxPowerPos());
	hold_speed(driven, 40.0, 30.0);
	MESSAGE("without DEGenUI: ", 60.0 * loco->enrot, " rpm, rack ", loco->Governor().Rack(), ", ", loco->EnginePower, " kW");
	CHECK(60.0 * loco->enrot == doctest::Approx(1000.0).epsilon(0.02));
	CHECK(loco->Governor().Rack() > 0.5);
}

// ------------------------------------------------------------------------------------------- K8, three motors

namespace {

// WWList of sm31_book.json with positions 10 and 11 at the rows of 8 and 9: the engine at 784 and 856 rpm, solenoid D on
nlohmann::ordered_json emergency_rows() {
	return nlohmann::ordered_json::array({
	    {"496", "0", "0", "0"},
	    {"496", "0", "0", "0"},
	    {"496", "19", "122", "489"},
	    {"496", "78", "202", "1066"},
	    {"496", "104", "245", "1455"},
	    {"568", "188", "348", "1912"},
	    {"640", "288", "442", "2540"},
	    {"712", "384", "514", "2932"},
	    {"784", "473", "589", "3081"},
	    {"856", "582", "667", "3110"},
	    {"784", "473", "589", "3081"},
	    {"856", "582", "667", "3110"},
	});
}

definition sm31_three_motors() {
	return sm31_driven().set("Engine", "PoweredAxlesEmergency", 3).set("WWListEmergency", "rows", emergency_rows());
}

} // namespace

TEST_CASE("sm31 three motors: a definition without the new keys can't run on part of its motors") {
	vehicle loco{definition::load("sm31_book"), 0.0, "sm31", 1};
	CHECK_FALSE(loco->HasEmergencyMotors());
	CHECK_FALSE(loco->EmergencyMotorsSwitch(true));
	CHECK(loco->NPoweredAxles() == 6);
	CHECK(loco->DElist[11].RPM == doctest::Approx(1000.0));
}

TEST_CASE("sm31 three motors: the switch, with the master controller at 0 only") {
	vehicle loco{sm31_three_motors(), 0.0, "sm31", 1};
	REQUIRE(loco->HasEmergencyMotors());
	CHECK(loco->Disconnector().config.rows[11].rpm == doctest::Approx(856.0));
	auto const driven{test::driving(loco)};
	get_going(driven);
	loco->IncMainCtrl(1);
	REQUIRE(loco->MainCtrlPos() > 0);
	CHECK_FALSE(loco->EmergencyMotorsSwitch(true));
	CHECK_FALSE(loco->EmergencyMotors());
	while (loco->MainCtrlPos() > 0) {
		loco->DecMainCtrl(1);
	}
	CHECK(loco->EmergencyMotorsSwitch(true));
	CHECK(loco->EmergencyMotors());
	CHECK(loco->NPoweredAxles() == 3);
	// the positions take the rows of WWListEmergency, the generator of position 11 that of 9
	CHECK(loco->DElist[11].RPM == doctest::Approx(856.0));
	CHECK(loco->Disconnector().NormalRow(11).rpm == doctest::Approx(1000.0));
	CHECK_FALSE(loco->EmergencyMotorsSwitch(true));
	CHECK(loco->EmergencyMotorsSwitch(false));
	CHECK(loco->NPoweredAxles() == 6);
	CHECK(loco->DElist[11].RPM == doctest::Approx(1000.0));
	CHECK(loco->DElist[10].RPM == doctest::Approx(928.0));
}

TEST_CASE("sm31 three motors: at full power from rest, the engine at 856 rpm and no field shunting") {
	vehicle loco{sm31_three_motors(), 0.0, "sm31", 1};
	auto const driven{test::driving(loco)};
	get_going(driven);
	REQUIRE(loco->EmergencyMotorsSwitch(true));
	notch_up(driven);
	REQUIRE(loco->IsMainCtrlMaxPowerPos());
	REQUIRE(loco->lineContactors.IsClosed());
	CHECK(loco->GeneratorPosition() == 9);
	int stage{0};
	for (int second = 0; second < 60; ++second) {
		test::drive(driven, level, 1.0);
		stage = std::max(stage, loco->ScndCtrlPos());
	}
	MESSAGE("three motors: ", loco.speed(), " km/h after 60 s, ", 60.0 * loco->enrot, " rpm, ", loco->Im, " A, ", loco->EnginePower, " kW");
	CHECK(stage == 0);
	CHECK(60.0 * loco->enrot == doctest::Approx(856.0).epsilon(0.005));
	CHECK(loco.speed() > 20.0);
	CHECK(loco->EnginePower < 600.0);
}

// ------------------------------------------------------------------------------------------- K10, the cooling fan

namespace {

// the temperatures of the primary and the auxiliary circuits set, then a step: the share of its full revolutions the fan
// of each circuit aims at
std::pair<double, double> fan_shares(test::driven const &Driven, double const Primary, double const Auxiliary) {
	auto &heat{Driven.controlling.diesel.heat};
	heat.Twy = static_cast<float>(Primary);
	heat.Tsr = static_cast<float>(Primary);
	heat.temperatura1 = static_cast<float>(Primary);
	heat.Twy2 = static_cast<float>(Auxiliary);
	heat.Tsr2 = static_cast<float>(Auxiliary);
	heat.temperatura2 = static_cast<float>(Auxiliary);
	Driven.run(step_time, level);
	auto const full{60.0 * Driven.controlling.enrot * heat.fan_speed};
	return {heat.rpmwz / full, heat.rpmwz2 / full};
}

} // namespace

TEST_CASE("sm31 cooling: a definition without the new keys keeps a fan for each circuit and the 8 degrees") {
	vehicle loco{definition::load("sm31_book"), 0.0, "sm31", 1};
	CHECK(loco->diesel.heat.fan_stages == 0);
	CHECK(loco->diesel.heat.water.cooling_hysteresis() == 8.f);
	CHECK(loco->diesel.heat.water_aux.cooling_hysteresis() == 8.f);
	auto const driven{test::driving(loco)};
	REQUIRE(test::start_up(driven, level));
	auto const [primary, auxiliary]{fan_shares(driven, 90.0, 50.0)};
	CHECK(primary == doctest::Approx(1.0));
	CHECK(auxiliary == doctest::Approx(0.0));
}

TEST_CASE("sm31 cooling: one fan of four blade angles by the two thermostats, with the book's hysteresis") {
	vehicle loco{definition::load("sm31_book").set("Engine", "CoolingFanStages", 4).set("Engine", "WaterCoolingOffTemperature", 75).set("Engine", "WaterAuxCoolingOffTemperature", 54), 0.0, "sm31", 1};
	CHECK(loco->diesel.heat.water.cooling_hysteresis() == 10.f);
	CHECK(loco->diesel.heat.water_aux.cooling_hysteresis() == 11.f);
	auto const driven{test::driving(loco)};
	REQUIRE(test::start_up(driven, level));
	auto const check{[&driven](double const Primary, double const Auxiliary, double const Share) {
		auto const [primary, auxiliary]{fan_shares(driven, Primary, Auxiliary)};
		INFO(Primary, " and ", Auxiliary, " deg C");
		CHECK(primary == doctest::Approx(Share));
		CHECK(auxiliary == doctest::Approx(Share));
	}};
	// the angles of the book (p. 38): I, the primary circuit warm, 44 700 m3/h; II, the auxiliary one, 55 000; III, both,
	// 99 700
	check(70.0, 50.0, 0.0);
	check(70.0, 66.0, 55000.0 / 99700.0);
	check(86.0, 66.0, 1.0);
	// both thermostats hold on above their points of switching off
	check(76.0, 55.0, 1.0);
	check(76.0, 53.0, 44700.0 / 99700.0);
	check(74.0, 53.0, 0.0);
}

// ------------------------------------------------------------------------------------------- K6, the adhesion of Polach

TEST_CASE("sm31 polach: the law, nothing at no creep, odd, rising to its peak and falling with the slip velocity") {
	physics::polach::Parameters const dry{};
	CHECK(physics::polach::Coefficient(dry, 0.0, 0.0, 0.004) == 0.0);
	CHECK(physics::polach::Coefficient(dry, -0.01, -0.1, 0.004) == doctest::Approx(-physics::polach::Coefficient(dry, 0.01, 0.1, 0.004)));
	// Polach's formula at a creep of 0.04 (epsilon 10) and a slip velocity of 0.4 m/s
	auto const mu{0.55 * (0.6 * std::exp(-0.6 * 0.4) + 0.4)};
	auto const f{2.0 / std::numbers::pi * (10.0 / (1.0 + 100.0) + std::atan(4.0))};
	CHECK(physics::polach::Coefficient(dry, 0.04, 0.4, 0.004) == doctest::Approx(mu * f));
	CHECK(physics::polach::Coefficient(dry, 0.04, 4.0, 0.004) < physics::polach::Coefficient(dry, 0.04, 0.4, 0.004));
}

TEST_CASE("sm31 polach: the rail by the friction of the track, and the sand") {
	physics::WheelsetAdhesion adhesion;
	auto const dry{adhesion.Rail(0.15, false)};
	CHECK(dry.mu0 == doctest::Approx(0.55));
	CHECK(dry.kA == doctest::Approx(1.0));
	auto const wet{adhesion.Rail(0.15 * 0.30 / 0.55, false)};
	CHECK(wet.mu0 == doctest::Approx(0.30));
	CHECK(wet.kA == doctest::Approx(0.30));
	CHECK(wet.B == doctest::Approx(0.20));
	CHECK(adhesion.Rail(0.15 * 0.30 / 0.55, true).mu0 == doctest::Approx(0.40));
	// the sand doesn't take a dry rail further
	CHECK(adhesion.Rail(0.15, true).mu0 == doctest::Approx(0.55));
}

namespace {

definition sm31_polach() {
	// the bases of the bogies from Ad and Bd of Wheels:
	return sm31_driven().set("Wheels", "AdhesionModel", "Polach").set("Polach", "CouplerHeight", 1.06).set("Polach", "PivotHeight", 0.85);
}

} // namespace

TEST_CASE("sm31 polach: a definition without AdhesionModel keeps the adhesion of the vehicle as a whole") {
	vehicle loco{definition::load("sm31_book"), 0.0, "sm31", 1};
	CHECK_FALSE(loco->Wheelsets().config.enabled);
	vehicle polach{sm31_polach().set("Polach", "DryMu0", 0.5).set("Polach", "WetKS", 0.2), 0.0, "sm31", 1};
	CHECK(polach->Wheelsets().config.enabled);
	CHECK(polach->Wheelsets().config.dry.mu0 == 0.5);
	CHECK(polach->Wheelsets().config.wet.kS == 0.2);
	CHECK(polach->Wheelsets().config.pivotBase == 0.0);
	vehicle based{sm31_polach().set("Polach", "PivotBase", 9.0).set("Polach", "BogieBase", 4.0), 0.0, "sm31", 1};
	CHECK(based->Wheelsets().config.pivotBase == 9.0);
	CHECK(based->Wheelsets().config.bogieBase == 4.0);
}

TEST_CASE("sm31 polach: the tractive force unloads the leading bogie and the leading wheelset of each bogie") {
	physics::WheelsetAdhesion adhesion;
	adhesion.config.pivotHeight = 0.85;
	// the bases of the vehicle, Bd and Ad
	physics::WheelsetAdhesion::Inputs const inputs{
	    .speed = 5.0, .radius = 0.55, .inertia = 300.0, .weight = 1.0e6, .wheelsets = 6, .powered = 6, .tractiveForce = 300e3, .rail = adhesion.Rail(0.15, false), .dt = 0.01, .pivotBase = 8.75, .bogieBase = 3.9};
	adhesion.Update(inputs);
	auto const loads{adhesion.NormalLoads()};
	REQUIRE(loads.size() == 6);
	double total{0.0};
	for (auto const load : loads) {
		total += load;
	}
	CHECK(total == doctest::Approx(1.0e6));
	CHECK(loads[0] < loads[1]);
	CHECK(loads[1] < loads[2]);
	CHECK(loads[0] + loads[1] + loads[2] < loads[3] + loads[4] + loads[5]);
	// within a bogie: its 150 kN at 0.85 m over the rails against its 3.9 m
	CHECK(loads[2] - loads[0] == doctest::Approx(2.0 * 150e3 * 0.85 / 3.9));
	// between the bogies: 300 kN at 0.21 m between the couplers and the pivots against 8.75 m
	CHECK((loads[3] + loads[4] + loads[5]) - (loads[0] + loads[1] + loads[2]) == doctest::Approx(2.0 * 300e3 * 0.21 / 8.75));
}

TEST_CASE("sm31 polach: on a dry rail at full power from rest the wheels hold, as fast as without the law") {
	auto const speed_after{[](definition const &Definition, bool &Slipped) {
		vehicle loco{Definition, 0.0, "sm31", 1};
		auto const driven{test::driving(loco)};
		get_going(driven);
		notch_up(driven);
		Slipped = false;
		for (int second = 0; second < 60; ++second) {
			test::drive(driven, level, 1.0);
			Slipped = Slipped || loco->SlippingWheels();
		}
		return loco.speed();
	}};
	bool slipped_plain{false};
	bool slipped_polach{false};
	auto const plain{speed_after(sm31_driven(), slipped_plain)};
	auto const polach{speed_after(sm31_polach(), slipped_polach)};
	MESSAGE("after 60 s: ", plain, " km/h as a whole, ", polach, " km/h by the wheelsets");
	CHECK_FALSE(slipped_polach);
	CHECK(polach == doctest::Approx(plain).epsilon(0.02));
}

namespace {

// notched up from rest on the track, a notch a second, for 30 s: the speed after 10 s and after 30 s, whether a wheelset
// slipped, the most slip of one, and the most force of the wheelsets on the rail to their load
struct notched_up_run {
	double early_speed{0.0};
	double speed{0.0};
	bool slipped{false};
	double most_slip{0.0};
	double most_adhesion{0.0};
};

void note_wheelsets(physics::Vehicle const &Loco, notched_up_run &Run) {
	Run.slipped = Run.slipped || Loco.SlippingWheels();
	for (auto const slip : Loco.Wheelsets().SlipVelocities()) {
		Run.most_slip = std::max(Run.most_slip, std::abs(slip));
	}
	auto const forces{Loco.Wheelsets().CreepForces()};
	auto const loads{Loco.Wheelsets().NormalLoads()};
	REQUIRE(forces.size() == 6);
	auto force{0.0};
	auto load{0.0};
	for (std::size_t k = 0; k < forces.size(); ++k) {
		force += forces[k];
		load += loads[k];
	}
	Run.most_adhesion = std::max(Run.most_adhesion, force / load);
}

notched_up_run notch_up_from_rest(test::track const &Track) {
	vehicle loco{sm31_polach(), 0.0, "sm31", 1};
	auto const driven{test::driving(loco)};
	get_going(driven);
	// the controller to 1, the line contactors waited for, then up a notch a second
	loco->IncMainCtrl(1);
	for (int i = 0; i < 90 && false == loco->lineContactors.IsClosed(); ++i) {
		test::drive(driven, Track, 1.0);
	}
	REQUIRE(loco->lineContactors.IsClosed());
	notched_up_run run;
	for (int second = 0; second < 30; ++second) {
		if (false == loco->IsMainCtrlMaxPowerPos()) {
			loco->IncMainCtrl(1);
		}
		test::drive(driven, Track, 1.0);
		note_wheelsets(loco.physics(), run);
		if (second == 9) {
			run.early_speed = loco.speed();
		}
	}
	run.speed = loco.speed();
	return run;
}

} // namespace

// on leaves the wheelsets slip, and the force they give is held near the peak of the law rather than lost: the
// locomotive gathers speed slower than on a dry rail, but goes on gathering it
TEST_CASE("sm31 polach: on a slippery rail notched up from rest the wheelsets slip and the force is held") {
	test::track const slippery{0.02, 0.0}; // leaves: mu0 0.073
	auto const mu0{0.55 * 0.02 / 0.15};
	auto const dry{notch_up_from_rest(level)};
	auto const wet{notch_up_from_rest(slippery)};
	MESSAGE("after 10 s: ", dry.early_speed, " km/h on a dry rail, ", wet.early_speed, " km/h on leaves; after 30 s: ", dry.speed, " and ", wet.speed, " km/h; the most slip ", wet.most_slip, " m/s, the most force of the wheelsets ", wet.most_adhesion, " of their load, ", dry.most_adhesion, " on a dry rail");
	CHECK_FALSE(dry.slipped);
	CHECK(wet.slipped);
	CHECK(wet.early_speed < 0.97 * dry.early_speed);
	CHECK(wet.speed > wet.early_speed);
	// the force less than on a dry rail, held near the peak of the law, which is under mu0 at the slip
	CHECK(wet.most_adhesion < dry.most_adhesion);
	CHECK(wet.most_adhesion > 0.7 * mu0);
	CHECK(wet.most_adhesion <= mu0);
}

TEST_CASE("sm31 polach: braked standing on a grade, the locomotive holds") {
	test::track const grade{0.15, 0.01}; // 10 per mille down
	for (auto const polach : {false, true}) {
		vehicle loco{polach ? sm31_polach() : sm31_driven(), 0.0, "sm31", 1};
		auto const driven{test::driving(loco)};
		REQUIRE(test::start_up(driven, grade));
		for (int second = 0; second < 60; ++second) {
			test::drive(driven, grade, 1.0);
		}
		CHECK(std::abs(loco.speed()) < 0.5);
		CHECK_FALSE(loco->SlippingWheels());
	}
}

// ---------------------------------------------------- the SM31 as a whole against its physics model, docs/sm31_v1/411d.fiz

namespace {

// the file proposed for the game's data, with every part of the physics
definition sm31_v1() {
	return definition::source("docs/sm31_v1/411d.fiz");
}

// started, the brakes off, forward, standing on the rig
void ready_on_rig(test::driven const &Driven, double const Speed) {
	REQUIRE(test::start_up(Driven, level));
	test::release_brakes(Driven.cab);
	for (int i = 0; i < 3 && Driven.controlling.DirActive <= 0; ++i) {
		Driven.controlling.DirectionForward();
	}
	hold_speed(Driven, Speed, 40.0, {}, rig);
}

} // namespace

// the model (data/reference/engine_start.csv of the kit): the main generator as a starter turns the engine to 85, 192 and
// 292 rpm at 0.5, 1.5 and 4.5 s; it fires at about 5 s, runs up at the ramp of its set speed, overshoots to 520 rpm at
// 8.5 s and idles at 496 rpm from about 11 s. here the engine fires at once at the end of SmokeDelay, where the model's
// fuel comes on gradually, so it runs up a little faster and overshoots to about 535 rpm
TEST_CASE("sm31 model: the starter turns the engine, it fires, overshoots and idles as the model's") {
	vehicle loco{sm31_v1(), 0.0, "sm31", 1};
	auto const driven{test::driving(loco)};
	auto &cab{driven.cab};
	cab.BatterySwitch(true);
	cab.CabActivisation();
	cab.FuelPumpSwitch(true);
	cab.OilPumpSwitch(true);
	driven.controlling.WaterPumpBreakerSwitch(true);
	driven.controlling.WaterPumpSwitch(true);
	for (int i = 0; i < 60 && loco->OilPump.pressure < loco->OilPump.pressure_minimum; ++i) {
		test::drive(driven, level, 1.0);
	}
	cab.MainSwitch(true);
	// from the first step the starter turns it
	for (int i = 0; i < 1000 && loco->enrot <= 0.0; ++i) {
		driven.run(step_time, level);
	}
	REQUIRE(loco->enrot > 0.0);
	std::vector<double> rpm; // a step of step_time each
	for (int i = 0; i < static_cast<int>(20.0 / step_time); ++i) {
		driven.run(step_time, level);
		rpm.push_back(60.0 * loco->enrot);
	}
	auto const at{[&rpm](double const Time) { return rpm[static_cast<std::size_t>(std::lround(Time / step_time)) - 1]; }};
	auto const highest{*std::ranges::max_element(rpm)};
	MESSAGE("starting: ", at(0.5), ", ", at(1.5), ", ", at(4.5), " rpm cranking, ", at(7.5), " rpm at 7.5 s, highest ", highest, " rpm, ", at(15.0), " rpm at 15 s");
	CHECK(at(0.5) == doctest::Approx(85.0).epsilon(0.25));
	CHECK(at(1.5) == doctest::Approx(192.0).epsilon(0.15));
	CHECK(at(4.5) == doctest::Approx(292.0).epsilon(0.05));
	CHECK(highest == doctest::Approx(520.0).epsilon(0.03));
	CHECK(at(15.0) == doctest::Approx(496.0).epsilon(0.01));
	CHECK(loco->Governor().IsEngaged());
}

// the model (k3_transients.csv): standing, notched up a notch a second, the engine sags to 466 rpm on position 4 (its set
// 496) as the load comes faster than the turbocharger; the current follows the positions about a second behind, 3124 A at
// 12 s and 3150 A at 14 s; on position 11 the engine overshoots to 1018 rpm
TEST_CASE("sm31 model: standing, notched up a notch a second, the engine sags and the current follows as the model's") {
	vehicle loco{sm31_v1(), 0.5, "sm31", 1};
	auto const driven{test::driving(loco)};
	ready_on_rig(driven, 0.5);
	std::array<double, 17> current_at{};
	double lowest_idle{1000.0}; // positions 2 to 4, at the idling set speed
	double highest_full{0.0}; // position 11
	for (int second = 0; second < 17; ++second) {
		if (second < 11) {
			loco->IncMainCtrl(1);
		}
		hold_speed(driven, 0.5, 1.0, [&loco, &lowest_idle, &highest_full, second](double) {
			auto const rpm{60.0 * loco->enrot};
			if (second >= 1 && second <= 3) {
				lowest_idle = std::min(lowest_idle, rpm);
			}
			if (second >= 10) {
				highest_full = std::max(highest_full, rpm);
			}
		}, rig);
		current_at[static_cast<std::size_t>(second)] = loco->Im;
	}
	MESSAGE("notched up: lowest ", lowest_idle, " rpm on positions 2-4, highest ", highest_full, " rpm on 11; ", current_at[11], " A at 12 s, ", current_at[13], " A at 14 s");
	REQUIRE(loco->IsMainCtrlMaxPowerPos());
	CHECK(lowest_idle == doctest::Approx(466.0).epsilon(0.03));
	// the overshoot is some 20 rpm more than the model's: the load regulator here takes the excitation back up after the
	// engine reaches its speed somewhat faster
	CHECK(highest_full == doctest::Approx(1018.0).epsilon(0.025));
	CHECK(current_at[11] == doctest::Approx(3124.0).epsilon(0.05));
	CHECK(current_at[13] == doctest::Approx(3150.0).epsilon(0.02));
	CHECK_FALSE(loco->FuseFlag);
}

// the model (k3_transients.csv): at 40 km/h from position 11 to 6 the power drops to 135 kW at about 6 s, the engine
// slowing down and the field lagging, then rises to 261 kW, within 2 % of it from about 16 s
TEST_CASE("sm31 model: at 40 km/h from full power to position 6, the power drops and settles as the model's") {
	vehicle loco{sm31_v1(), 40.0, "sm31", 1};
	auto const driven{test::driving(loco)};
	ready_on_rig(driven, 40.0);
	notch_up_held(driven, 40.0);
	hold_speed(driven, 40.0, 45.0);
	REQUIRE(loco->IsMainCtrlMaxPowerPos());
	while (loco->MainCtrlPos() > 6) {
		loco->DecMainCtrl(1);
	}
	std::vector<std::pair<double, double>> power;
	hold_speed(driven, 40.0, 30.0, [&loco, &power](double const Time) { power.emplace_back(Time, loco->EngineVoltage * loco->Im / 1000.0); });
	auto const final_power{power.back().second};
	double lowest_early{final_power};
	double settling{0.0};
	for (auto const &[time, value] : power) {
		if (time <= 6.0) {
			lowest_early = std::min(lowest_early, value);
		}
		if (std::abs(value - final_power) > 0.02 * final_power) {
			settling = time;
		}
	}
	MESSAGE("to position 6: lowest ", lowest_early, " kW in 6 s, ", final_power, " kW at 30 s, within 2 % of it from ", settling, " s");
	CHECK(lowest_early < 0.6 * 261.0);
	CHECK(final_power == doctest::Approx(261.0).epsilon(0.1));
	CHECK(settling == doctest::Approx(16.0).epsilon(0.25));
}

// the model (sm31_steady_state_emergency_3_motors.csv): on three motors, the resistor RWA in the exciter's circuit, the
// generator gives 1450 A standing on position 5, held by the overcurrent relays of the three motors (3 x 550 A); from
// position 6 on, 1725 A and more, they trip standing, as they do in the model with its relays of 550 A
TEST_CASE("sm31 model: on three motors standing, the current of the model and the overcurrent relays of the three") {
	vehicle loco{sm31_v1(), 0.0, "sm31", 1};
	auto const driven{test::driving(loco)};
	ready_on_rig(driven, 0.0);
	REQUIRE(loco->EmergencyMotorsSwitch(true));
	REQUIRE(loco->NPoweredAxles() == 3);
	loco->IncMainCtrl(1);
	for (int i = 0; i < 90 && false == loco->lineContactors.IsClosed(); ++i) {
		hold_speed(driven, 0.0, 1.0, {}, rig);
	}
	while (loco->MainCtrlPos() < 5) {
		loco->IncMainCtrl(1);
		hold_speed(driven, 0.0, 1.0, {}, rig);
	}
	hold_speed(driven, 0.0, 20.0, {}, rig);
	MESSAGE("three motors standing on position 5: ", loco->Im, " A, ", loco->EngineVoltage, " V, ", 60.0 * loco->enrot, " rpm");
	CHECK(loco->Im == doctest::Approx(1450.0).epsilon(0.05));
	CHECK_FALSE(loco->FuseFlag);
	loco->IncMainCtrl(1);
	hold_speed(driven, 0.0, 10.0, {}, rig);
	CHECK(loco->FuseFlag);
}

// WindingRes is the resistance of the circuits of the six motors in parallel: on three each motor's circuit keeps its
// own, six times it, in the balance of the generator in motion
TEST_CASE("sm31 model: on three motors in motion, each motor's circuit keeps its resistance") {
	constexpr double speed{5.0};
	vehicle loco{sm31_v1(), speed, "sm31", 1};
	auto const driven{test::driving(loco)};
	ready_on_rig(driven, speed);
	REQUIRE(loco->EmergencyMotorsSwitch(true));
	REQUIRE(loco->NPoweredAxles() == 3);
	while (loco->MainCtrlPos() < 5) {
		loco->IncMainCtrl(1);
		hold_speed(driven, speed, 1.0, {}, rig);
	}
	hold_speed(driven, speed, 20.0, {}, rig);
	REQUIRE(loco->lineContactors.IsClosed());
	REQUIRE_FALSE(loco->FuseFlag);
	auto const motorCurrent{loco->Im / 3.0};
	REQUIRE(motorCurrent > 100.0);
	auto const omega{loco->nrot() * 2.0 * std::numbers::pi * sm31_ratio};
	auto const flux{physics::dieselelectric::MotorMoment(sm31_motor[0], motorCurrent) / (motorCurrent * 0.975)};
	// what is left of the voltage of the generator past the motors' electromotive force and the brushes (2 V)
	auto const resistance{(loco->EngineVoltage - flux * omega - 2.0) / motorCurrent};
	MESSAGE("three motors at ", speed, " km/h on position 5: ", loco->Im, " A, ", loco->EngineVoltage, " V, a motor's circuit ", resistance, " ohm");
	CHECK(resistance == doctest::Approx(6.0 * 0.0275).epsilon(0.05));
}

// with RelayType 1 the file shunts by the speed in a build without the current relay; with ShuntCurrentBlock this build
// takes the relays of type 3
TEST_CASE("sm31 model: RelayType 1 with ShuntCurrentBlock shunts with the current relay and its delay") {
	vehicle loco{sm31_v1(), 0.0, "sm31", 1};
	REQUIRE(loco->RelayType == 1);
	REQUIRE(loco->ShuntRelay().config.currentBlock == doctest::Approx(272.5));
	auto const driven{test::driving(loco)};
	get_going(driven);
	notch_up(driven);
	auto const run{run_at_full_power(driven, level, 60.0)};
	MESSAGE("RelayType 1 with the current relay: stage 1 at ", run.up1, " km/h, stage 2 at ", run.up2, " km/h");
	// alone the locomotive gathers speed fast: the contacts' 30 and 43 km/h and up to 3 s of the delay
	CHECK(run.up1 > 30.0);
	CHECK(run.up1 < 36.0);
	CHECK(run.up2 > 43.0);
	CHECK(run.up2 < 49.0);
}

// ------------------------------------------------------------------------------------------------- bad definitions

TEST_CASE("sm31 bad input: governor keys the physics divides by are taken only over 0, the engine stays finite") {
	auto const bad{sm31_driven()
	                   .set("Engine", "DieselTorqueModel", "Yes")
	                   .set("Engine", "EngineInertia", 0)
	                   .set("Engine", "GovernorTi", 0)
	                   .set("Engine", "GeneratorEff", -1)
	                   .set("Engine", "CrankingTime", 0)
	                   .set("Engine", "GovernorGain", 0)};
	vehicle loco{bad, 0.0, "sm31", 1};
	auto const &config{loco->Governor().config};
	CHECK(config.inertia == doctest::Approx(210.0));
	CHECK(config.integralTime == doctest::Approx(1.2));
	CHECK(config.generatorEfficiency == doctest::Approx(0.94));
	CHECK(config.crankingTime == doctest::Approx(1.5));
	CHECK(config.gain == doctest::Approx(3.0));
	auto const driven{test::driving(loco)};
	get_going(driven);
	notch_up(driven);
	test::drive(driven, level, 30.0);
	CHECK(std::isfinite(loco->enrot));
	CHECK(std::isfinite(loco->Ft()));
	CHECK(60.0 * loco->enrot == doctest::Approx(1000.0).epsilon(0.05));
}

TEST_CASE("sm31 bad input: a short WWListEmergency takes the rows it lacks from WWList") {
	// not brace-initialised: json{other} makes an array of other with GCC
	auto const rows = nlohmann::ordered_json::array({{"496", "0", "0", "0"}, {"496", "0", "0", "0"}, {"496", "16", "113", "400"}});
	vehicle loco{sm31_driven().set("Engine", "PoweredAxlesEmergency", 3).set("WWListEmergency", "rows", rows), 0.0, "sm31", 1};
	REQUIRE(loco->HasEmergencyMotors());
	auto const &disconnector{loco->Disconnector()};
	CHECK(disconnector.config.rowCount == 12);
	CHECK(disconnector.config.rows[2].genPower == doctest::Approx(16.0));
	CHECK(disconnector.config.rows[11].rpm == doctest::Approx(1000.0));
	CHECK(disconnector.config.rows[11].genPower == doctest::Approx(loco->DElist[11].GenPower));
	auto const driven{test::driving(loco)};
	get_going(driven);
	REQUIRE(loco->EmergencyMotorsSwitch(true));
	notch_up(driven);
	test::drive(driven, level, 30.0);
	CHECK(std::isfinite(loco->Ft()));
	CHECK(loco->Ft() > 0.0);
}

TEST_CASE("sm31 bad input: rows of DEGenUI, DEGenUIEmergency and DieselFullLoad out of range are left out") {
	auto generator = generator_rows();
	generator.push_back(nlohmann::ordered_json::array({40, 100.0, 500.0}));
	generator.push_back(nlohmann::ordered_json::array({-1, 100.0, 500.0}));
	auto const emergency = nlohmann::ordered_json::array({{2, 0.0, 113.0}, {2, 400.0, 33.0}, {99, 10.0, 10.0}});
	auto const full_load = nlohmann::ordered_json::array({{496, 9405, 6970, 666}, {1000, 8934, 6490, 1146}, {0, 9000, 6000, 0}, {700, -1, 6000, 0}});
	vehicle loco{sm31_driven().set("DEGenUI", "rows", generator).set("DEGenUIEmergency", "rows", emergency).set("DieselFullLoad", "rows", full_load), 0.0, "sm31", 1};
	CHECK(loco->Generator().config.tables[11].size() == generator_table(11).size());
	CHECK(loco->Generator().HasEmergencyTables());
	CHECK(loco->Generator().config.emergencyTables[2].size() == 2);
	CHECK(loco->Governor().config.fullLoad.size() == 2);
}

// ------------------------------------------------------------------------------------------------------ snapshots

namespace {

// the vehicle written into a snapshot and read back
simulation::snapshot::record save(physics::Vehicle const &Mover) {
	namespace snapshot = simulation::snapshot;
	snapshot::record entry{"vehicle", Mover.Name};
	snapshot::capture_mover(entry, Mover);
	snapshot::document document;
	document.add("snapshot", "1");
	document.records.emplace_back(entry);
	auto const read{snapshot::parse(snapshot::to_text(document))};
	REQUIRE(read.problems.empty());
	return read.records[1];
}

} // namespace

TEST_CASE("sm31 snapshot: restored running on three motors, governed, the SM31 runs on like the one it was saved from") {
	namespace snapshot = simulation::snapshot;
	test::reseed_random();
	vehicle first{sm31_v1(), 0.0, "sm31", 1};
	auto const firstdriven{test::driving(first)};
	get_going(firstdriven);
	REQUIRE(first->EmergencyMotorsSwitch(true));
	notch_up(firstdriven);
	test::drive(firstdriven, level, 20.0);
	auto const saved{save(first.physics())};
	CHECK(saved.has("governor"));
	CHECK(saved.has("generator"));
	CHECK(saved.has("motordisconnector"));
	CHECK(saved.has("wheelsetslip"));

	test::reseed_random();
	vehicle second{sm31_v1(), 0.0, "sm31", 1};
	snapshot::apply_mover(second.physics(), saved);
	CHECK(second->EmergencyMotors());
	CHECK(second->NPoweredAxles() == 3);
	CHECK(second->DElist[11].RPM == doctest::Approx(856.0));
	CHECK(second->Governor().IsEngaged());
	CHECK(second->Governor().Rack() == doctest::Approx(first->Governor().Rack()));
	CHECK(second->Generator().LoadRegulator() == doctest::Approx(first->Generator().LoadRegulator()));
	test::drive(firstdriven, level, 20.0);
	test::drive(test::driving(second), level, 20.0);
	CHECK(second.speed() == doctest::Approx(first.speed()).epsilon(0.02));
	CHECK(60.0 * second->enrot == doctest::Approx(60.0 * first->enrot).epsilon(0.01));
	CHECK(second->Im == doctest::Approx(first->Im).epsilon(0.03));
}

TEST_CASE("sm31 snapshot: saved on all its motors, restored into one running on three, the SM31 runs on all six again") {
	vehicle first{sm31_v1(), 0.0, "sm31", 1};
	auto const saved{save(first.physics())};
	REQUIRE(saved.has("motordisconnector"));
	vehicle second{sm31_v1(), 0.0, "sm31", 1};
	REQUIRE(second->EmergencyMotorsSwitch(true));
	REQUIRE(second->NPoweredAxles() == 3);
	simulation::snapshot::apply_mover(second.physics(), saved);
	CHECK_FALSE(second->EmergencyMotors());
	CHECK(second->NPoweredAxles() == 6);
	CHECK(second->DElist[11].RPM == doctest::Approx(1000.0));
	// and switched on again, three
	REQUIRE(second->EmergencyMotorsSwitch(true));
	CHECK(second->NPoweredAxles() == 3);
}

TEST_CASE("sm31 snapshot: a position of the generator, or a change of the relays waiting, out of range is refused") {
	vehicle first{sm31_v1(), 0.0, "sm31", 1};
	auto saved{save(first.physics())};
	REQUIRE(saved.has("generator"));
	REQUIRE(saved.has("shuntrelay"));
	auto generator{simulation::snapshot::text_numbers(saved.text("generator"))};
	REQUIRE(generator.size() == 7);
	generator[4] = 40.0;
	saved.set("generator", simulation::snapshot::numbers_text(generator));
	saved.set("shuntrelay", std::string{"0,0.5,0"});
	vehicle second{sm31_v1(), 0.0, "sm31", 1};
	auto const before{second->Generator().Save()};
	(void)simulation::snapshot::take_refusals();
	simulation::snapshot::apply_mover(second.physics(), saved);
	auto const refusals{simulation::snapshot::take_refusals()};
	CHECK(second->Generator().Save().position == before.position);
	CHECK(second->ShuntRelay().Save().pending == 0);
	CHECK(refusals.size() == 2);
}
