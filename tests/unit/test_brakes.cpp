#include "stdafx.h"
#include "doctest.h"
#include "vehicle.h"
#include "consist.h"
#include "utilities/Globals.h"

#include <cmath>

using test::definition;
using test::vehicle;

// the brake pipe of a lone wagon is held at a pressure the way a coupled locomotive would hold it.
// pressures are in bar, the brake pipe runs at 5.0, a 1.5 bar reduction is a full service application.

TEST_CASE("brakes: KE wagon applies up to its tare limit on a service application and releases again") {
	vehicle wagon{definition::load("wagon")}; // empty wagon, TareMaxBP=2.3

	wagon.hold_brake_pipe(5.0);
	wagon.run(60.0);
	CHECK(wagon->brakes.cylinderPressure < 0.1);
	CHECK(wagon->brakes.distributor->GetBRP() > 4.5); // auxiliary reservoir charged

	wagon.hold_brake_pipe(3.5);
	wagon.run(10.0);
	CHECK(wagon->brakes.cylinderPressure == doctest::Approx(2.3).epsilon(0.05));

	wagon.hold_brake_pipe(5.0);
	wagon.run(60.0);
	CHECK(wagon->brakes.cylinderPressure < 0.1);
}

TEST_CASE("brakes: a deeper brake pipe reduction brakes harder") {
	auto applied = [](double Pipe) {
		vehicle wagon{definition::load("wagon").set("Brake", "TareMaxBP", 3.8)}; // no tare limit in the way
		wagon.hold_brake_pipe(5.0);
		wagon.run(60.0);
		wagon.hold_brake_pipe(Pipe);
		wagon.run(20.0);
		return wagon->brakes.cylinderPressure;
	};
	auto const light{applied(4.6)};
	auto const medium{applied(4.2)};
	auto const full{applied(3.5)};
	CHECK(light > 0.1);
	CHECK(light < medium);
	CHECK(medium < full);
	CHECK(full <= 3.8 + 0.1); // MaxBP
}

// every distributor valve the engine implements goes through the same cycle; the ESt family needs the size
// of its reservoirs, as in the real .fiz files using it
TEST_CASE("brakes: every implemented distributor valve charges, applies and releases") {
	for (auto const *valve : {"W", "K", "KE", "ESt", "ESt3", "NESt3", "ESt4", "ESt3AL2", "LSt", "EStED", "EP1", "EP2", "CV1"}) {
		CAPTURE(valve);
		vehicle wagon{definition::load("wagon").set("Brake", "BrakeValve", valve).set("Brake", "Size", 16)};
		wagon.hold_brake_pipe(5.0);
		wagon.run(90.0);
		CHECK(wagon->brakes.cylinderPressure < 0.1);
		wagon.hold_brake_pipe(3.5);
		wagon.run(20.0);
		CHECK(wagon->brakes.cylinderPressure > 1.0);
		CHECK(wagon->brakes.cylinderPressure <= 3.8 + 0.1); // MaxBP
		wagon.hold_brake_pipe(5.0);
		wagon.run(90.0);
		CHECK(wagon->brakes.cylinderPressure < 0.1);
	}
}

TEST_CASE("brakes: service braking stops a wagon running at 60 km/h and keeps it stopped") {
	vehicle wagon{definition::load("wagon"), 60.0};
	wagon.hold_brake_pipe(5.0);
	wagon.run(10.0);
	REQUIRE(wagon.speed() > 50.0); // still running before the braking

	wagon.hold_brake_pipe(3.5);
	wagon.run(30.0);
	CHECK(std::abs(wagon.speed()) < 0.1);
	wagon.run(30.0);
	CHECK(std::abs(wagon.speed()) < 0.1);
}

TEST_CASE("brakes: a released wagon rolls on") {
	vehicle wagon{definition::load("wagon"), 60.0};
	wagon.hold_brake_pipe(5.0);
	wagon.run(30.0);
	CHECK(wagon.speed() > 50.0);
	CHECK(wagon.speed() < 60.0); // running resistance slows it down a little
}

// the example in README.md
TEST_CASE("brakes: service braking stops a heavier wagon too") {
	// the default wagon, with the keys the test is about changed
	test::vehicle wagon{test::definition::load("wagon").set("Param", "M", 60000), 40.0 /* km/h */};
	wagon.hold_brake_pipe(3.5); // bar, as a coupled locomotive would hold it
	wagon.run(40.0 /* s */, test::track{0.15 /* friction */, 0.0 /* gradient */});
	CHECK(std::abs(wagon.speed()) < 0.1);
}

// eu07/maszyna#87: the ESt4d of the EN57's EP2 valve charged its auxiliary reservoir from the main reservoir pipe
// alone, so a dead unit hauled by a locomotive coupled with the hook and the brake hose ("3") never charged it,
// its control reservoir stopped half way, and it didn't brake. Like every ESt, it charges from the brake pipe too
TEST_CASE("brakes: a dead EN57 hauled with the brake hose alone charges from the brake pipe and brakes") {
	test::consist train;
	auto &locomotive{train.add(definition::fiz("sm42_v1/6d1"))};
	train.add(definition::fiz("en57_v1/5bgb"), 0, Coupling::coupler | Coupling::brakeHose);
	train.add(definition::fiz("en57_v1/6ba_840"));
	train.add(definition::fiz("en57_v1/5bgaiii_led_spot"));
	// a unit standing dead: no air anywhere, nothing in its main reservoir pipe
	for (std::size_t i = 1; i < train.size(); ++i) {
		auto &car{train[i].physics()};
		REQUIRE(car.brakes.config.distributorType == TBrakeValve::EP2);
		car.brakes.distributor->ForceEmptiness();
		car.brakePipe.reservoir->CreatePress(0.0);
		car.brakePipe.reservoir->Act();
		car.mainPipe.reservoir->CreatePress(0.0);
		car.mainPipe.reservoir->Act();
		car.air.Fill(0.0);
	}
	locomotive.hold_brake_pipe(5.0);
	train.run(900.0);
	for (std::size_t i = 1; i < train.size(); ++i) {
		CAPTURE(i);
		auto &car{train[i].physics()};
		REQUIRE(car.mainPipe.Pressure() < 0.1); // no main reservoir pipe
		CHECK(car.brakes.distributor->GetBRP() > 4.8);
		CHECK(car.brakes.distributor->GetCRP() > 4.8);
		CHECK(car.brakes.cylinderPressure < 0.1);
	}
	// a full service application brakes the unit, and it releases again
	locomotive.hold_brake_pipe(3.5);
	train.run(20.0);
	for (std::size_t i = 1; i < train.size(); ++i) {
		CAPTURE(i);
		CHECK(train[i]->brakes.cylinderPressure > 2.0);
	}
	locomotive.hold_brake_pipe(5.0);
	train.run(60.0);
	for (std::size_t i = 1; i < train.size(); ++i) {
		CAPTURE(i);
		CHECK(train[i]->brakes.cylinderPressure < 0.1);
	}
}

namespace {

// Global.physics_sleepheld, off by default, on for the test it's made in
struct sleepheld_on {
	bool const was{Global.physics_sleepheld};
	sleepheld_on() { Global.physics_sleepheld = true; }
	~sleepheld_on() { Global.physics_sleepheld = was; }
	sleepheld_on(sleepheld_on const &) = delete;
	sleepheld_on &operator=(sleepheld_on const &) = delete;
};

} // namespace

TEST_CASE("brakes: a wagon standing braked on a gradient sleeps while the brakes hold, and wakes and rolls away once they release") {
	// Global.physics_sleepheld: a vehicle standing still held by its brakes lets its physics sleep, keeping the brake force of
	// the step it fell asleep in. the brake system of the test vehicle steps on while asleep, as in the vehicle the user is in
	sleepheld_on const sleepheld;
	test::track slope;
	slope.gradient = 0.01; // the brakes hold it, the running resistance alone (about 2.5 per mille) doesn't
	vehicle wagon{definition::load("wagon")};
	// made standing, it has the hand brake on too (SetBraked()), which is the other test's
	wagon->DecManualBrakeLevel(ManualBrakePosNo);
	wagon.hold_brake_pipe(3.5);
	wagon.run(30.0, slope);
	REQUIRE(wagon->brakes.cylinderPressure > 1.0);
	CHECK(std::abs(wagon.speed()) < 0.01);
	CHECK_FALSE(wagon->PhysicActivation());

	// the brakes holding as they are, it sleeps on
	auto wakes{0};
	for (int step = 0; step < 12000; ++step) {
		auto const asleep{false == wagon->PhysicActivation()};
		wagon.step(slope);
		if (asleep && wagon->PhysicActivation()) {
			++wakes;
		}
	}
	CHECK(wakes == 0);
	CHECK(std::abs(wagon.speed()) < 0.01);

	// released, it wakes, the force of the brakes is gone and it rolls down the gradient
	wagon.hold_brake_pipe(5.0);
	wagon.run(60.0, slope);
	CHECK(wagon->brakes.cylinderPressure < 0.1);
	CHECK(wagon->Fb() < 1.0);
	CHECK(std::abs(wagon.speed()) > 1.0);
	CHECK(wagon->PhysicActivation());
}

TEST_CASE("brakes: a wagon held by its hand brake on a gradient wakes and rolls away once the hand brake is released") {
	// the setting changes by hand on a sleeping vehicle, whose brake system doesn't step in the game while asleep
	sleepheld_on const sleepheld;
	test::track slope;
	slope.gradient = 0.01;
	vehicle wagon{definition::load("wagon")};
	// made standing, it has the hand brake on (SetBraked())
	REQUIRE(wagon->brakes.HandBrakePosition() == ManualBrakePosNo);
	wagon.hold_brake_pipe(5.0);
	wagon.run(90.0, slope);
	REQUIRE(wagon->brakes.cylinderPressure < 0.1);
	CHECK(std::abs(wagon.speed()) < 0.01);
	CHECK_FALSE(wagon->PhysicActivation());

	wagon->DecManualBrakeLevel(ManualBrakePosNo);
	wagon.run(30.0, slope);
	CHECK(wagon->Fb() < 1.0);
	CHECK(std::abs(wagon.speed()) > 1.0);
}
