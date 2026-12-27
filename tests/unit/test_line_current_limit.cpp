#include "stdafx.h"
#include "doctest.h"
#include "consist.h"
#include "drive.h"

#include "physics/brakes.h"
#include "simulation/simulationsnapshot.h"
#include "simulation/simulationsnapshotmover.h"

#include <cmath>

// the limit of the current from the line the driver sets (LineCurrentLimit of the Engine section), on the game's E6ACT with
// the keys made up here

using test::consist;
using test::definition;
using test::track;
using test::vehicle;

namespace {

track const wire{0.3, 0.0, test::catenary_3kv};

definition dragon() {
	return definition::fiz("e6act_v2/e6acta"); // Imax=1870, I0=20
}

definition limited() {
	return dragon().set("Engine", "LineCurrentLimit", 1500).set("Engine", "LineCurrentLimitMin", 400).set("Engine", "LineCurrentReserve", 60);
}

struct settled {
	double power{0.0}; // at the wheels [kW]
	double current{0.0}; // of the drive from the line [A]
};

// at full power at 80 km/h, the speed held
settled pull(vehicle &Locomotive) {
	auto &cab{Locomotive.physics()};
	for (auto notch = 0; notch < 60 && false == cab.IsMainCtrlMaxPowerPos(); ++notch) {
		cab.IncMainCtrl(1);
	}
	for (auto step = 0; step < 2000; ++step) {
		cab.SetSpeedForTest(80.0);
		Locomotive.step(wire);
		if (step % 100 == 0 && cab.SecuritySystem.is_blinking()) {
			cab.SecuritySystemReset();
		}
	}
	REQUIRE(cab.lineBreaker.IsClosed());
	return {cab.Ft() * cab.V() / 1000.0, cab.inductionMotor.state.lineCurrent};
}

void prepare(vehicle &Locomotive) {
	auto driver{test::driving(Locomotive)};
	REQUIRE(test::start_up(driver, wire));
	test::release_brakes(Locomotive.physics());
	test::await_release(driver, wire);
}

} // namespace

TEST_CASE("line current limit: the drive takes the setting less what the auxiliaries need") {
	vehicle locomotive{limited(), 0.0, "test", 1};
	prepare(locomotive);
	auto const free{pull(locomotive)};
	CHECK(free.current > 1500.0);
	REQUIRE(locomotive->SetLineCurrentLimit(600.0));
	auto const held{pull(locomotive)};
	CHECK(held.current == doctest::Approx(540.0).epsilon(0.02));
	CHECK(held.power < 0.4 * free.power);
	locomotive->SetLineCurrentLimit(0.0);
	CHECK(pull(locomotive).power == doctest::Approx(free.power).epsilon(0.001));
}

TEST_CASE("line current limit: a setting changes nothing in a vehicle without the key") {
	vehicle locomotive{dragon(), 0.0, "test", 1};
	prepare(locomotive);
	auto const before{pull(locomotive)};
	CHECK_FALSE(locomotive->SetLineCurrentLimit(600.0));
	CHECK(locomotive->inductionMotor.lineCurrentLimiter.Setting() == 0.0);
	CHECK(pull(locomotive).power == doctest::Approx(before.power).epsilon(0.001));
}

TEST_CASE("line current limit: a setting stays between the lowest and the highest") {
	vehicle locomotive{limited(), 0.0, "test", 1};
	auto const setting{[&locomotive]() { return locomotive->inductionMotor.lineCurrentLimiter.Setting(); }};
	CHECK(setting() == 0.0);
	CHECK(locomotive->SetLineCurrentLimit(9000.0));
	CHECK(setting() == 1500.0);
	CHECK(locomotive->SetLineCurrentLimit(10.0));
	CHECK(setting() == 400.0);
	CHECK(locomotive->SetLineCurrentLimit(0.0));
	CHECK(setting() == 0.0);
}

TEST_CASE("line current limit: one setting for the locomotives in multiple") {
	consist train;
	auto &first{train.add(limited().set("BuffCoupl", "AllowedFlag", 47), 1).physics()};
	auto &second{train.add(limited().set("BuffCoupl", "AllowedFlag", 47)).physics()};
	first.BatterySwitch(true);
	first.CabActivisation();
	train.run(1.0, wire);
	REQUIRE(first.CabActive != 0);
	first.SetLineCurrentLimit(800.0);
	train.run(1.0, wire);
	CHECK(first.inductionMotor.lineCurrentLimiter.Setting() == 800.0);
	CHECK(second.inductionMotor.lineCurrentLimiter.Setting() == 800.0);
}

TEST_CASE("line current limit: the command of a scenery reaches the locomotives on both sides") {
	consist train;
	auto const definition{limited().set("BuffCoupl", "AllowedFlag", 47)};
	auto &first{train.add(definition).physics()};
	auto &middle{train.add(definition, 1).physics()};
	auto &last{train.add(definition).physics()};
	train.run(1.0, wire);
	middle.PutCommand("LineCurrentLimit", 800.0, 0.0, middle.Loc());
	train.run(1.0, wire);
	CHECK(first.inductionMotor.lineCurrentLimiter.Setting() == 800.0);
	CHECK(middle.inductionMotor.lineCurrentLimiter.Setting() == 800.0);
	CHECK(last.inductionMotor.lineCurrentLimiter.Setting() == 800.0);
}

TEST_CASE("line current limit: the command of a scenery stays within the locomotives in multiple") {
	consist train;
	auto &leading{train.add(limited(), 1).physics()};
	auto &pushing{train.add(limited(), 0, Coupling::coupler | Coupling::brakeHose).physics()}; // no control cables
	train.run(1.0, wire);
	for (auto const current : {600.0, 800.0}) {
		leading.PutCommand("LineCurrentLimit", current, 0.0, leading.Loc());
		train.run(1.0, wire);
		CHECK(leading.inductionMotor.lineCurrentLimiter.Setting() == current);
		CHECK(pushing.inductionMotor.lineCurrentLimiter.Setting() == 0.0);
	}
}

TEST_CASE("line current limit: a setting doesn't touch the electrodynamic brake") {
	auto const braked{[](double const Current) {
		vehicle locomotive{limited(), 0.0, "test", 1};
		prepare(locomotive);
		auto &cab{locomotive.physics()};
		cab.SetLineCurrentLimit(Current);
		cab.BrakeLevelSet(cab.brakes.driverValve->GetPos(bh_FB));
		for (auto step = 0; step < 1500; ++step) {
			cab.SetSpeedForTest(80.0);
			locomotive.step(wire);
		}
		return -cab.Ft();
	}};
	auto const free{braked(0.0)};
	REQUIRE(free > 100000.0);
	CHECK(braked(400.0) == doctest::Approx(free).epsilon(0.001));
}

TEST_CASE("line current limit: a snapshot keeps the setting") {
	vehicle first{limited(), 0.0, "test", 1};
	first->SetLineCurrentLimit(700.0);
	simulation::snapshot::record entry{"vehicle", "test"};
	simulation::snapshot::capture_mover(entry, first.physics());
	vehicle second{limited(), 0.0, "test", 1};
	simulation::snapshot::apply_mover(second.physics(), entry);
	CHECK(second->inductionMotor.lineCurrentLimiter.Setting() == 700.0);
}
