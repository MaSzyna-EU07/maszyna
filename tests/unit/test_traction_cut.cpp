#include "stdafx.h"
#include "doctest.h"
#include "consist.h"
#include "drive.h"

#include "physics/components/tractioncut.h"
#include "simulation/simulationsnapshot.h"
#include "simulation/simulationsnapshotmover.h"
#include "vehicle/multipletraction.h"

// the traction of an induction motor drive cut off over a speed (physics/components/tractioncut.h): the thresholds on
// their own, then on the game's E6ACT with low ones, so a run reaches them in a few seconds

#include <cmath>

using physics::TractionCut;
using test::consist;
using test::definition;
using test::track;
using test::vehicle;
using traction_mode = physics::Vehicle::traction_mode;

namespace {

track const wire{0.15, 0.0, test::catenary_3kv};
// the gradient of the tests is the fall of the track
track const downhill{0.15, 0.03, test::catenary_3kv};
track const uphill{0.15, -0.03, test::catenary_3kv};

definition locomotive() {
	return definition::fiz("e6act_v2/e6acta");
}

// a step of the drive: the demand left to it
double step(TractionCut &Cut, TractionCut::Step const &Now) {
	Cut.Follow(Now.speed, Now.demand <= 0.0);
	return Cut.Allow(Now);
}

void full_power(physics::Vehicle &Cab) {
	for (int i = 0; i < 60 && false == Cab.IsMainCtrlMaxPowerPos(); ++i) {
		Cab.IncMainCtrl(1);
	}
}

void no_power(physics::Vehicle &Cab) {
	while (Cab.DecMainCtrl(2)) {
		// down to zero
	}
}

void ready(vehicle &Vehicle) {
	REQUIRE(test::start_up(test::driving(Vehicle), wire));
	test::release_brakes(Vehicle.physics());
	test::drive(test::driving(Vehicle), wire, 30.0);
}

// runs until the speed is over (Over) or under the given one; returns whether it got there
bool run_to(vehicle &Vehicle, double const Speed, bool const Over, track const &Track = wire) {
	for (int step = 0; step < 1200; ++step) {
		if ((Vehicle.speed() > Speed) == Over) {
			return true;
		}
		if (step % 10 == 0) {
			Vehicle->SecuritySystemReset();
		}
		Vehicle.run(0.1, Track);
	}
	return false;
}

// the most force of the next ten seconds: the drive takes a moment to follow the controller
double most_force(vehicle &Vehicle, track const &Track) {
	auto force{0.0};
	for (int step = 0; step < 1000; ++step) {
		if (step % 100 == 0) {
			Vehicle->SecuritySystemReset();
		}
		Vehicle.step(Track);
		force = std::max(force, Vehicle->Ft());
	}
	return force;
}

} // namespace

TEST_CASE("traction cut: without its keys it takes nothing away") {
	TractionCut cut;
	cut.Limit();
	for (auto const speed : {0.0, 40.0, 143.0, 400.0}) {
		CHECK(step(cut, {.speed = speed, .demand = 0.7, .shunting = true, .genset = true}) == 0.7);
	}
	CHECK_FALSE(cut.HasShuntMode());
	CHECK_FALSE(cut.IsTripped());
}

TEST_CASE("traction cut: the three thresholds don't depend on each other") {
	TractionCut cut;
	cut.config.speed = 125.0;
	cut.config.shuntSpeed = 10.0;
	cut.config.shuntForceRatio = 0.2;
	cut.config.gensetSpeed = 40.0;
	cut.Limit();
	// neither mode on: only the one which always holds
	CHECK(step(cut, {.speed = 124.0, .demand = 1.0}) == 1.0);
	CHECK(step(cut, {.speed = 126.0, .demand = 1.0}) == 0.0);
	CHECK(step(cut, {.speed = 124.0, .demand = 1.0}) == 1.0);
	// the genset
	CHECK(step(cut, {.speed = 39.0, .demand = 1.0, .genset = true}) == 1.0);
	CHECK(step(cut, {.speed = 41.0, .demand = 1.0, .genset = true}) == 0.0);
	// shunting, with its share of the force
	CHECK(step(cut, {.speed = 9.0, .demand = 0.5, .shunting = true}) == doctest::Approx(0.1));
	CHECK(step(cut, {.speed = 11.0, .demand = 0.5, .shunting = true}) == 0.0);
	// both: the lower one
	CHECK(step(cut, {.speed = 11.0, .demand = 0.5, .shunting = true, .genset = true}) == 0.0);
}

TEST_CASE("traction cut: how the traction comes back is the vehicle's own") {
	TractionCut cut;
	cut.config.speed = 143.0;
	SUBCASE("at the same speed, without the other keys") {
		cut.Limit();
		CHECK(step(cut, {.speed = 143.1, .demand = 1.0}) == 0.0);
		CHECK(step(cut, {.speed = 143.0, .demand = 1.0}) == 1.0);
	}
	SUBCASE("under a lower speed") {
		cut.config.resetSpeed = 140.0;
		cut.Limit();
		CHECK(step(cut, {.speed = 143.1, .demand = 1.0}) == 0.0);
		CHECK(step(cut, {.speed = 141.0, .demand = 1.0}) == 0.0);
		// a controller at zero isn't asked for
		CHECK_FALSE(cut.WaitsForZero(139.0));
		CHECK(step(cut, {.speed = 139.9, .demand = 1.0}) == 1.0);
		// and on the way up it holds up to the threshold
		CHECK(step(cut, {.speed = 142.0, .demand = 1.0}) == 1.0);
	}
	SUBCASE("under it, and with no power asked for") {
		cut.config.resetSpeed = 140.0;
		cut.config.resetAtZero = true;
		cut.Limit();
		CHECK(step(cut, {.speed = 143.1, .demand = 1.0}) == 0.0);
		CHECK(step(cut, {.speed = 120.0, .demand = 1.0}) == 0.0);
		// the zero counts only under the speed of the return
		CHECK(step(cut, {.speed = 142.0, .demand = 0.0}) == 0.0);
		CHECK_FALSE(cut.WaitsForZero(142.0));
		CHECK(step(cut, {.speed = 139.0, .demand = 1.0}) == 0.0);
		CHECK(cut.WaitsForZero(139.0));
		CHECK(step(cut, {.speed = 139.0, .demand = 0.0}) == 0.0);
		CHECK_FALSE(cut.IsTripped());
		CHECK_FALSE(cut.WaitsForZero(139.0));
		CHECK(step(cut, {.speed = 139.0, .demand = 1.0}) == 1.0);
	}
	SUBCASE("a speed of the return over the threshold is the threshold") {
		cut.config.resetSpeed = 150.0;
		cut.Limit();
		CHECK(cut.config.resetSpeed == 143.0);
	}
}

TEST_CASE("traction cut: the keys reach the vehicle, and only an induction motor drive") {
	vehicle plain{locomotive()};
	CHECK(plain->tractionCut.config.speed == 0.0);
	CHECK(plain->tractionCut.config.gensetSpeed == 0.0);
	CHECK_FALSE(plain->tractionCut.HasShuntMode());
	auto const with_keys = [](definition Definition) {
		return Definition.set("Engine", "TractionCutSpeed", 143).set("Engine", "TractionCutReset", 140).set("Engine", "TractionCutZero", "Yes").set("Engine", "ShuntVmax", 10).set("Engine", "ShuntForceRatio", 0.2).set("Power", "GensetPower", 370).set("Power", "GensetVmax", 40);
	};
	vehicle fitted{with_keys(locomotive())};
	auto const &config{fitted->tractionCut.config};
	CHECK(config.speed == 143.0);
	CHECK(config.resetSpeed == 140.0);
	CHECK(config.resetAtZero);
	CHECK(config.shuntSpeed == 10.0);
	CHECK(config.shuntForceRatio == 0.2);
	CHECK(config.gensetSpeed == 40.0);
	vehicle other{with_keys(definition::fiz("4e_v1/4e"))};
	CHECK(other->tractionCut.config.speed == 0.0);
	CHECK(other->tractionCut.config.gensetSpeed == 0.0);
	CHECK_FALSE(other->tractionCut.HasShuntMode());
}

TEST_CASE("traction cut: the drive gives no force over the speed and gives it again as its keys say") {
	bool atzero{false};
	SUBCASE("on its own") { /* the controller needn't go to zero */ }
	SUBCASE("after the controller at zero") { atzero = true; }
	vehicle loco{locomotive().set("Engine", "TractionCutSpeed", 30).set("Engine", "TractionCutReset", 25).set("Engine", "TractionCutZero", atzero ? "Yes" : "No"), 0.0, "test", 1};
	ready(loco);
	full_power(loco.physics());
	REQUIRE(run_to(loco, 28.0, true));
	CHECK(loco->Ft() > 100000.0);
	REQUIRE(run_to(loco, 30.5, true));
	test::drive(test::driving(loco), downhill, 3.0);
	CHECK(loco->tractionCut.IsTripped());
	CHECK(std::abs(loco->Ft()) < 1000.0);
	// slowing down with the controller still at full
	REQUIRE(run_to(loco, 26.0, false, uphill));
	CHECK(std::abs(loco->Ft()) < 1000.0);
	if (atzero) {
		// under the speed of the return, but with power asked for all the time
		REQUIRE(run_to(loco, 24.0, false, uphill));
		test::drive(test::driving(loco), uphill, 2.0);
		CHECK(std::abs(loco->Ft()) < 1000.0);
		no_power(loco.physics());
		test::drive(test::driving(loco), uphill, 1.0);
		CHECK_FALSE(loco->tractionCut.IsTripped());
		full_power(loco.physics());
		CHECK(most_force(loco, uphill) > 100000.0);
		return;
	}
	// it comes back by itself at 25 km/h, so the train doesn't slow down further
	CHECK(most_force(loco, uphill) > 100000.0);
	CHECK(loco.speed() > 24.0);
}

TEST_CASE("traction cut: thresholds the train never reaches change nothing") {
	auto const travelled = [](definition const &Definition) {
		test::reseed_random();
		vehicle loco{Definition, 0.0, "test", 1};
		ready(loco);
		full_power(loco.physics());
		test::drive(test::driving(loco), wire, 20.0);
		return std::pair{loco.speed(), loco->Ft()};
	};
	auto const plain{travelled(locomotive())};
	auto const fitted{travelled(locomotive().set("Engine", "TractionCutSpeed", 300).set("Engine", "ShuntVmax", 5).set("Power", "GensetPower", 370).set("Power", "GensetVmax", 5))};
	CHECK(plain.first > 20.0);
	CHECK(fitted == plain);
}

TEST_CASE("traction cut: the shunting mode is set by the switch along the train and kept in a snapshot") {
	auto const shunting{locomotive().set("Engine", "ShuntVmax", 10).set("Engine", "ShuntForceRatio", 0.2)};
	SUBCASE("the switch") {
		consist train;
		// with the coupler for the multiple unit control, which the E6ACT itself has not
		auto const multiple{definition{shunting}.set("BuffCoupl", "AllowedFlag", 47)};
		auto &first{train.add(multiple, 1).physics()};
		auto const &second{train.add(multiple).physics()};
		vehicle plain{locomotive(), 0.0, "plain", 1};
		CHECK_FALSE(first.ShuntDriveOn());
		CHECK_FALSE(first.CurrentSwitchOn());
		CHECK(first.CurrentSwitch(true));
		plain->CurrentSwitch(true);
		train.run(0.5, wire);
		CHECK(first.ShuntDriveOn());
		CHECK(first.CurrentSwitchOn());
		REQUIRE(first.Couplers[VehicleEnd::rear].CouplingFlag.HasAny(Coupling::control));
		CHECK(second.ShuntDriveOn());
		CHECK_FALSE(plain->ShuntDriveOn());
		CHECK(first.CurrentSwitch(false));
		CHECK_FALSE(first.ShuntDriveOn());
	}
	SUBCASE("the force and the speed") {
		vehicle loco{shunting, 0.0, "test", 1};
		ready(loco);
		loco->CurrentSwitch(true);
		full_power(loco.physics());
		CHECK(most_force(loco, wire) == doctest::Approx(200.0 * loco->inductionMotor.traction.startingForce).epsilon(0.1));
		test::drive(test::driving(loco), wire, 60.0);
		CHECK(loco.speed() == doctest::Approx(10.0).epsilon(0.03));
		loco->CurrentSwitch(false);
		REQUIRE(run_to(loco, 20.0, true));
	}
	SUBCASE("the snapshot") {
		namespace snapshot = simulation::snapshot;
		vehicle loco{definition{shunting}.set("Engine", "TractionCutSpeed", 30), 0.0, "test", 1};
		loco->CurrentSwitch(true);
		loco->tractionCut.Restore(true);
		snapshot::record saved{"vehicle", "test"};
		snapshot::capture_mover(saved, loco.physics());
		vehicle again{definition{shunting}.set("Engine", "TractionCutSpeed", 30), 0.0, "test", 1};
		snapshot::apply_mover(again.physics(), saved);
		CHECK(again->ShuntDriveOn());
		CHECK(again->CurrentSwitchOn());
		CHECK(again->tractionCut.IsTripped());
		// a vehicle without the keys keeps nothing of it
		vehicle plain{locomotive()};
		snapshot::record empty{"vehicle", "test"};
		snapshot::capture_mover(empty, plain.physics());
		CHECK_FALSE(empty.has("tractioncut"));
		CHECK_FALSE(empty.has("shuntdrive"));
	}
}

TEST_CASE("traction cut: the share of the shunting mode is one of the force, by the logarithmic characteristic too") {
	TractionCut cut;
	cut.config.shuntSpeed = 10.0;
	cut.config.shuntForceRatio = 0.2;
	auto const force = [](double const Demand) { return std::log(1.0 + 4.0 * Demand) / std::log(5.0); };
	for (auto const demand : {0.0, 0.1, 0.5, 1.0}) {
		CAPTURE(demand);
		CHECK(force(step(cut, {.speed = 5.0, .demand = demand, .shunting = true, .logarithmic = true})) == doctest::Approx(0.2 * force(demand)));
	}
	vehicle loco{locomotive().set("Engine", "ShuntVmax", 10).set("Engine", "ShuntForceRatio", 0.2).set("Engine", "eimclf", "Yes"), 0.0, "test", 1};
	ready(loco);
	loco->CurrentSwitch(true);
	full_power(loco.physics());
	REQUIRE(loco->inductionMotor.logForce);
	CHECK(most_force(loco, wire) == doctest::Approx(200.0 * loco->inductionMotor.traction.startingForce).epsilon(0.1));
}

TEST_CASE("traction cut: the electrodynamic brake and the open line breaker don't hide the speed nor the controller") {
	vehicle loco{locomotive().set("Engine", "TractionCutSpeed", 30).set("Engine", "TractionCutReset", 25).set("Engine", "TractionCutZero", "Yes"), 0.0, "test", 1};
	ready(loco);
	full_power(loco.physics());
	SUBCASE("no power asked for only while braking") {
		REQUIRE(run_to(loco, 31.0, true, downhill));
		REQUIRE(loco->tractionCut.IsTripped());
		loco->IncLocalBrakeLevel(LocalBrakePosNo);
		loco.run(1.0, wire);
		no_power(loco.physics());
		REQUIRE(loco->brakes.electrodynamic.on);
		REQUIRE(run_to(loco, 15.0, false));
		loco.run(1.0, wire);
		REQUIRE(loco->brakes.electrodynamic.on);
		CHECK_FALSE(loco->tractionCut.IsTripped());
		// power again at once, before the electrodynamic brake has let go
		test::release_brakes(loco.physics());
		full_power(loco.physics());
		// on the level only the traction takes it from there
		CHECK(run_to(loco, 29.0, true));
	}
	SUBCASE("the speed passed with the line breaker open") {
		REQUIRE(run_to(loco, 20.0, true));
		loco->MainSwitch(false);
		REQUIRE(run_to(loco, 31.0, true, downhill));
		REQUIRE_FALSE(loco->lineBreaker.IsClosed());
		CHECK(loco->tractionCut.IsTripped());
		// and under the return speed the open line breaker doesn't stand for a controller at zero
		REQUIRE(run_to(loco, 24.0, false, uphill));
		CHECK(loco->tractionCut.IsTripped());
	}
}

TEST_CASE("traction cut: the driver looks after the drives of every engine in multiple") {
	using enum Coupling;
	auto const plain{locomotive().set("BuffCoupl", "AllowedFlag", 255)};
	consist train;
	auto &leader{train.add(plain, 1).physics()};
	auto &second{train.add(definition{plain}.set("Engine", "TractionCutSpeed", 20).set("Engine", "TractionCutReset", 15).set("Engine", "TractionCutZero", "Yes").set("Engine", "ShuntVmax", 10), 0, coupler | brakeHose | control).physics()};
	REQUIRE_FALSE(leader.ShuntDriveOn());

	// the shunting mode a player left on, on the one which has it alone
	leader.MaxCurrentSwitch(true, range_t::local);
	second.MaxCurrentSwitch(true, range_t::local);
	REQUIRE(second.ShuntDriveOn());
	CHECK_FALSE(multiple_traction::drives_wait_for_zero(leader));
	CHECK_FALSE(second.ShuntDriveOn());
	CHECK(leader.CurrentSwitchOn());

	// the traction cut off, and slow enough for it to come back
	second.tractionCut.Restore(true);
	second.Vel = 18.0;
	second.lineBreaker.RestoreSnapshot({true, 0.0});
	REQUIRE(second.MainCircuitPowered());
	CHECK_FALSE(multiple_traction::drives_wait_for_zero(leader));
	second.Vel = 14.0;
	CHECK(multiple_traction::drives_wait_for_zero(leader));
	// one with its line breaker open doesn't take the zero, and doesn't hold the train
	second.lineBreaker.RestoreSnapshot({false, 0.0});
	CHECK_FALSE(multiple_traction::drives_wait_for_zero(leader));
}
