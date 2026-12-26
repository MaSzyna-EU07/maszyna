#include "stdafx.h"
#include "doctest.h"
#include "vehicle.h"

#include "vehicle/lightenginebrake.h"

// which consists the AI brakes as a light engine, with the independent brake of the occupied vehicle (TController::IncBrake())

using light_engine_brake::Distributor;
using light_engine_brake::IndependentBrake;
using light_engine_brake::IndependentBrakeActs;
using light_engine_brake::LightEngineSide;
using light_engine_brake::Neighbour;
using light_engine_brake::TakesIndependentBrake;
using light_engine_brake::TrainBrakeActs;

namespace {
auto const nothing{Neighbour{}};
auto const poweredByControl{Neighbour{true, true, true}};
auto const wagonByControl{Neighbour{true, true, false}};
auto const poweredByScrew{Neighbour{true, false, true}};

constexpr auto working{5.0}; // [bar] the pipe is charged to

// whether the train brake of the vehicle acts, its distributor read as TController::brakesAsLightEngine() reads it
bool acts(physics::Vehicle const &Vehicle) {
	auto &distributor{*Vehicle.brakes.distributor};
	return TrainBrakeActs({distributor.GetCRP(), distributor.HasControlReservoir(), (distributor.GetBrakeStatus() & b_hld) != 0}, working);
}
} // namespace

// constexpr in earnest: Clang takes a constexpr function which no constant expression can call for an error
static_assert(TrainBrakeActs({5.0}, 5.0));
static_assert(false == IndependentBrake(false, TrainBrakeActs({5.0}, 5.0)));

TEST_CASE("light engine brake: nothing coupled, or a powered vehicle coupled by control, keeps a light engine") {
	CHECK(LightEngineSide(nothing));
	CHECK(LightEngineSide(poweredByControl));
}

TEST_CASE("light engine brake: an unpowered vehicle or a coupling without control makes a train") {
	CHECK_FALSE(LightEngineSide(wagonByControl));
	CHECK_FALSE(LightEngineSide(poweredByScrew));
}

TEST_CASE("light engine brake: locomotives coupled by control take the train brake unless the brake is blended over them") {
	// eu07/maszyna#733: two EU07 in multiple, braked by the independent brake of the occupied one only, ran past a
	// signal at stop slowing at half the rate of one EU07
	CHECK_FALSE(IndependentBrake(false, true));
	// induction motor vehicles spread their braking over the vehicles coupled to them by control
	CHECK(IndependentBrake(true, true));
	CHECK(IndependentBrake(true, false));
}

TEST_CASE("light engine brake: locomotives coupled by control started cold keep the independent brake until the train brake acts") {
	// eu07/maszyna#733: two EU07 moving off from cold, the control reservoirs at 3.0-3.5 bar and the pipe at 5: a
	// service application of the train brake didn't brake them, and they passed a signal at stop at 34 km/h
	CHECK_FALSE(TrainBrakeActs({3.3}, 5.0));
	CHECK(IndependentBrake(false, TrainBrakeActs({3.3}, 5.0)));
	// charged to within the margin the charge check of a start goes by, the train brake takes over
	CHECK(TrainBrakeActs({5.0 - brake_charge::margin}, 5.0));
	CHECK(TrainBrakeActs({5.0}, 5.0));
	CHECK_FALSE(IndependentBrake(false, TrainBrakeActs({4.9}, 5.0)));
}

TEST_CASE("light engine brake: an applied distributor counts as acting only without a control reservoir") {
	// a Westinghouse valve goes by its auxiliary reservoir, which feeds the cylinders: low, it's the application itself
	CHECK(TrainBrakeActs(Distributor{4.0, false, true}, working));
	// released it isn't charged, as after a cold start
	CHECK_FALSE(TrainBrakeActs(Distributor{4.0, false, false}, working));
	// a control reservoir doesn't feed the cylinders: low, it's short of air, and the brake applied from it is weak
	CHECK_FALSE(TrainBrakeActs(Distributor{4.0, true, true}, working));
	CHECK_FALSE(TrainBrakeActs(Distributor{4.0, true, false}, working));
}

TEST_CASE("light engine brake: a vehicle with no independent brake takes the train brake") {
	// eu07/maszyna#645: the AI moved the handle of a brake the vehicle doesn't have
	CHECK_FALSE(IndependentBrakeActs(TLocalBrake::ManualBrake, TBrakeHandle::NoHandle));
	CHECK_FALSE(IndependentBrakeActs(TLocalBrake::NoBrake, TBrakeHandle::NoHandle));
	CHECK(IndependentBrakeActs(TLocalBrake::PneumaticBrake, TBrakeHandle::FD1));
	CHECK(IndependentBrakeActs(TLocalBrake::PneumaticBrake, TBrakeHandle::Knorr));
	CHECK(IndependentBrakeActs(TLocalBrake::HydraulicBrake, TBrakeHandle::NoHandle));
	// a definition with the valve and without the LocalBrake key
	CHECK(IndependentBrakeActs(TLocalBrake::NoBrake, TBrakeHandle::FD1));

	CHECK_FALSE(TakesIndependentBrake(true, false, false, false));
	CHECK(TakesIndependentBrake(true, false, false, true));
	// the controller of induction motors brakes by itself
	CHECK(TakesIndependentBrake(true, false, true, false));
}

TEST_CASE("light engine brake: a train and the pneumatic brake asked for take the train brake") {
	for (auto const inductioncontroller : {false, true}) {
		CAPTURE(inductioncontroller);
		CHECK_FALSE(TakesIndependentBrake(false, false, inductioncontroller, true));
		CHECK_FALSE(TakesIndependentBrake(true, true, inductioncontroller, true));
	}
}

TEST_CASE("light engine brake: the locomotives of the game data have an independent brake which acts") {
	for (auto const *name : {"eu04_v1/eu04-01", "4e_v1/4e"}) {
		CAPTURE(name);
		test::vehicle locomotive{test::definition::fiz(name)};
		CHECK(IndependentBrakeActs(locomotive->brakes.config.localKind, locomotive->brakes.config.independentValveType));
	}
}

TEST_CASE("light engine brake: the train brake acts all through an application with every distributor valve") {
	for (auto const *valve : {"W", "K", "KE", "ESt", "ESt3", "NESt3", "ESt4", "ESt3AL2", "LSt", "EStED", "EP1", "EP2", "CV1"}) {
		CAPTURE(valve);
		test::reseed_random();
		test::vehicle wagon{test::definition::load("wagon").set("Brake", "BrakeValve", valve).set("Brake", "Size", 16)};
		wagon.hold_brake_pipe(working);
		wagon.run(90.0);
		CHECK(acts(wagon.physics()));
		// braking in steps down to a full service application
		for (auto const pipe : {4.5, 4.2, 3.9, 3.5}) {
			CAPTURE(pipe);
			wagon.hold_brake_pipe(pipe);
			auto lost{0};
			for (auto step{0}; step < 1000; ++step) {
				wagon.step();
				lost += acts(wagon.physics()) ? 0 : 1;
			}
			CHECK(lost == 0);
			CHECK(wagon->brakes.cylinderPressure > 0.1);
		}
	}
}

TEST_CASE("light engine brake: the EU04's Westinghouse valve acts while applied, its auxiliary reservoir down with the pipe, and not while it charges") {
	test::vehicle eu04{test::definition::fiz("eu04_v1/eu04-01")};
	REQUIRE_FALSE(eu04->brakes.distributor->HasControlReservoir());
	// cold: the pipe is charged first, the auxiliary reservoir after it
	eu04->brakes.distributor->ForceEmptiness();
	eu04.hold_brake_pipe(working);
	eu04.run(5.0);
	REQUIRE(eu04->brakes.distributor->GetCRP() < working - brake_charge::margin);
	CHECK_FALSE(acts(eu04.physics()));
	eu04.run(300.0);
	CHECK(acts(eu04.physics()));
	// a service application: the AI went back to the independent brake of the occupied locomotive here
	eu04.hold_brake_pipe(4.0);
	eu04.run(20.0);
	CHECK(eu04->brakes.cylinderPressure > 0.4); // braking, as the AI tells it
	CHECK(eu04->brakes.distributor->GetCRP() < working - brake_charge::margin);
	CHECK(acts(eu04.physics()));
	// released, it doesn't act again until the auxiliary reservoir is charged
	eu04.hold_brake_pipe(working);
	eu04.run(3.0);
	CHECK(eu04->brakes.distributor->GetCRP() < working - brake_charge::margin);
	CHECK_FALSE(acts(eu04.physics()));
	eu04.run(300.0);
	CHECK(acts(eu04.physics()));
}
