#include "stdafx.h"
#include "doctest.h"
#include "vehicle.h"
#include "consist.h"
#include "vehicle/DynObj.h"
#include "physics/brakes.h"

#include <cmath>
#include <numbers>

using test::definition;
using test::vehicle;

namespace {

// three locomotives, the middle one facing backwards: the speed of the consist is along the axis of each vehicle in its own frame
struct reversed_train {
	vehicle head{definition::fiz("4e_v1/4e"), 0.0, "front", 1};
	vehicle middle{definition::fiz("4e_v1/4e"), 0.0, "middle"};
	vehicle last{definition::fiz("4e_v1/4e"), 0.0, "last"};

	reversed_train() {
		using enum VehicleEnd;
		head->Attach(rear, rear, &middle.physics(), test::consist::full_coupling, true, false);
		middle->Attach(front, front, &last.physics(), test::consist::full_coupling, true, false);
	}
};

// a freight train standing charged, its driver's valve in the running position: a locomotive driven from its front cab and five
// empty freight wagons with ESt3 set to G, the slowest brakes to apply
void charged_freight_train(test::consist &Train) {
	Train.add(definition::fiz("st44_v2/m62-1151"), 1);
	for (int i = 0; i < 5; ++i) {
		Train.add(definition::fiz("3wl_v2/3wl"))->BrakeDelaySwitch(bdelay_G);
	}
	auto &locomotive{Train[0]};
	locomotive.hold_main_reservoir(8.0);
	locomotive.hold_brake_pipe(5.0);
	Train.run(120.0);
	locomotive.hold_brake_pipe(-1.0);
	locomotive->BrakeLevelSet(locomotive->brakes.driverValve->GetPos(bh_RP));
	Train.run(30.0);
}

} // namespace

TEST_CASE("physics.lod: a consist going kinematically, its speed given to each vehicle along its own axis") {
	reversed_train train;
	train.head->SetConsistMotionKinematic(10.0, 0.5);

	CHECK(train.head->V() == doctest::Approx(10.0));
	CHECK(train.middle->V() == doctest::Approx(-10.0));
	CHECK(train.last->V() == doctest::Approx(10.0));
	CHECK(train.head->AccS() == doctest::Approx(0.5));
	CHECK(train.middle->AccS() == doctest::Approx(-0.5));
	CHECK(train.last->AccS() == doctest::Approx(0.5));
	for (auto const *physics : {&train.head.physics(), &train.middle.physics(), &train.last.physics()}) {
		CHECK(physics->Vel == doctest::Approx(36.0));
		CHECK(physics->nrot() * physics->V() > 0.0);
	}

	SUBCASE("set from a vehicle facing backwards, the same motion") {
		train.middle->SetConsistMotionKinematic(-10.0, -0.5);
		CHECK(train.head->V() == doctest::Approx(10.0));
		CHECK(train.last->V() == doctest::Approx(10.0));
		CHECK(train.head->AccS() == doctest::Approx(0.5));
	}

	SUBCASE("the step goes the distance of the speed, counted by the odometer") {
		auto const counter{train.middle->DistCounter()};
		CHECK(train.middle->KinematicMovement(2.0, 100.0) == doctest::Approx(-20.0));
		CHECK(train.middle->DistCounter() - counter == doctest::Approx(0.02));
		CHECK(train.head->KinematicMovement(2.0, 100.0) == doctest::Approx(20.0));
	}

	SUBCASE("the step passes the speed limit of the track under it to the driver, as the full step does") {
		train.head->KinematicMovement(1.0, 50.0);
		CHECK(train.head->RunningTrack.Velmax == 50.0);
		train.head->KinematicMovement(1.0, 90.0);
		CHECK(train.head->RunningTrack.Velmax == 90.0);
	}

	SUBCASE("stopped") {
		train.head->SetConsistMotionKinematic(0.0, 0.0);
		CHECK(train.middle->V() == 0.0);
		CHECK(train.last->Vel == 0.0);
		CHECK(train.last->KinematicMovement(1.0, 100.0) == 0.0);
	}
}

TEST_CASE("physics.lod: back to its forces, a pantograph touches the wire over it from the first step") {
	TAnimPant pantograph;
	// the arms of an AKP-4E (TAnimPant::AKP_4E()), folded down
	pantograph.fLenL1 = 1.22;
	pantograph.fLenU1 = 1.755;
	pantograph.fHoriz = 0.535;
	pantograph.fHeight = 0.07;
	pantograph.fAngleU = 0.0;
	pantograph.SetLowerArm(0.05);
	// touching a wire 1.31 m over it when its consist went kinematically (the AI's EP07 on baltyk_skm1)
	pantograph.PantTraction = 1.31;
	pantograph.ReachWire();
	CHECK(std::abs(pantograph.PantWys - 1.31) <= 0.001);

	SUBCASE("a wire higher where it goes by its forces again: in contact, within what updateCurrentCollectors() takes for it") {
		pantograph.PantTraction = 1.375;
		CHECK(pantograph.PantTraction - pantograph.PantWys >= 0.01);
		pantograph.ReachWire();
		CHECK(std::abs(pantograph.PantWys - 1.375) <= 0.001);
		CHECK(pantograph.PantTraction - pantograph.PantWys < 0.01);
	}

	SUBCASE("a wire lower") {
		pantograph.PantTraction = 1.2;
		pantograph.ReachWire();
		CHECK(std::abs(pantograph.PantWys - 1.2) <= 0.001);
	}

	SUBCASE("a wire out of reach: the arms open no further than they can") {
		pantograph.PantTraction = 10.0;
		pantograph.ReachWire();
		CHECK(pantograph.PantWys < 10.0);
		CHECK(pantograph.fAngleL + pantograph.fAngleU < std::numbers::pi);
	}

	SUBCASE("the arms set as the steps of their motion set them") {
		auto const angle{pantograph.fAngleL + 0.01};
		pantograph.SetLowerArm(angle);
		CHECK(pantograph.fAngleL == angle);
		CHECK(pantograph.fAngleU == doctest::Approx(std::acos((pantograph.fLenL1 * std::cos(angle) + pantograph.fHoriz) / pantograph.fLenU1)));
		CHECK(pantograph.PantWys == doctest::Approx(pantograph.fLenL1 * std::sin(angle) + pantograph.fLenU1 * std::sin(pantograph.fAngleU) + pantograph.fHeight));
	}
}

TEST_CASE("physics.lod: a running consist goes kinematically only with its brakes released and settled") {
	// released, as the driver counts a brake once the train is moving
	CHECK(KinematicBrakesReleased(0.0, true));
	CHECK(KinematicBrakesReleased(0.4, true));
	// releasing after a running brake test (calkowo_osobowy.scn, su45-054: 2.2 bar): the kinematic step would keep it applied
	CHECK_FALSE(KinematicBrakesReleased(2.2, true));
	CHECK_FALSE(KinematicBrakesReleased(0.41, true));
	// released, but a cylinder still filling or emptying
	CHECK_FALSE(KinematicBrakesReleased(0.1, false));
}

TEST_CASE("physics.lod: a running consist goes kinematically only with power") {
	// the engine working, the wire live or the vehicles not needing one
	CHECK(KinematicPowered(true, 0.0));
	// without the engine the compressors stand, and the driver has to see the air run out (an ET22 with coal down 5 per mille)
	CHECK_FALSE(KinematicPowered(false, 0.0));
	// a section without voltage is coasted through: 100 m in 6 s at 60 km/h
	CHECK(KinematicPowered(true, 6.0));
	// the voltage gone for good, which the line breaker, not stepped, doesn't tell the driver
	CHECK_FALSE(KinematicPowered(true, 10.0));
	CHECK_FALSE(KinematicPowered(true, 600.0));
}

TEST_CASE("physics.lod: a late stop is braked for kinematically while it's near, not latched for whatever stop comes next") {
	// at 140 km/h: braking late (0.6 m/s2, 50 m) takes 1310 m, by the forces again (0.3 m/s2, 300 m) 2821 m
	double constexpr late{1310.0};
	double constexpr stop{2821.0};
	// a stop coming up nearer than it would brake late for
	CHECK(KinematicLateStop(false, 1200.0, late, stop));
	CHECK_FALSE(KinematicLateStop(false, 1400.0, late, stop));
	// braking for it since the last tick: on while the stop is nearer than the consist would go by its forces for, as it slows
	CHECK(KinematicLateStop(true, 1400.0, late, stop));
	CHECK(KinematicLateStop(true, 2800.0, late, stop));
	// the signal ahead cleared, the next stop is a signal 4 km on: the consist goes as any other again
	CHECK_FALSE(KinematicLateStop(true, 4000.0, late, stop));
}

TEST_CASE("physics.lod: a consist which stood kinematically with its driver's valve braking goes by its forces with its brakes applied") {
	// the train as it went kinematically: charged, its brakes released
	test::consist train;
	charged_freight_train(train);
	for (std::size_t i = 0; i < train.size(); ++i) {
		REQUIRE(train[i]->brakes.cylinderPressure < 0.1);
	}
	// the same train standing by its forces a minute and a half with its driver's valve at the full service application
	test::consist forces;
	charged_freight_train(forces);
	forces[0]->BrakeLevelSet(forces[0]->brakes.driverValve->GetPos(bh_FB));
	forces.run(90.0);

	// the driver braked at a late stop the kinematic steps took the train to, and they stepped no air: the valve at the full service
	// application, the pipe and the cylinders as they were
	train[0]->BrakeLevelSet(train[0]->brakes.driverValve->GetPos(bh_FB));
	train[0]->SettleConsistBrakes();
	for (std::size_t i = 0; i < train.size(); ++i) {
		CAPTURE(i);
		CHECK(forces[i]->brakes.cylinderPressure > 1.0);
		CHECK(train[i]->brakes.cylinderPressure == doctest::Approx(forces[i]->brakes.cylinderPressure).epsilon(0.05));
		CHECK(train[i]->brakePipe.Pressure() == doctest::Approx(forces[i]->brakePipe.Pressure()).epsilon(0.03));
	}
}
