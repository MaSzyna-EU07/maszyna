#include "stdafx.h"
#include "doctest.h"
#include "vehicle.h"
#include "physics/derailment.h"
#include "physics/vehicle.h"
#include "utilities/Globals.h"

#include <cmath>

// a vehicle too fast in a curve with physics.derailment of eu07.ini: the criteria of physics/derailment.h checked by
// physics::Vehicle::check_derailment(), and what the vehicle comes to off the rails

using test::definition;
using test::vehicle;
namespace dr = derailment;

namespace {

constexpr double kmh{1.0 / 3.6};

// the given model of derailment for the test, restored after it
class model_setting {
public:
	explicit model_setting(global_settings::derailment_model Model) : m_previous{Global.derailment} { Global.derailment = Model; }
	~model_setting() { Global.derailment = m_previous; }
	model_setting(model_setting const &) = delete;
	model_setting &operator=(model_setting const &) = delete;

private:
	global_settings::derailment_model m_previous;
};

// the centres of gravity of EU07 (4E) and of the 430W coal wagon of data/fiz, without a CoGH of their own
double const eu07{dr::default_centre_of_gravity(4.348, dr::vehicle_class::powered)};
double const coal_wagon{dr::default_centre_of_gravity(3.235, dr::vehicle_class::unpowered)};

} // namespace

TEST_CASE("derailment: a vehicle too fast in a curve") {
	model_setting const physical{global_settings::derailment_model::physical};
	test::track curve;
	curve.radius = 300.0;
	auto const critical{dr::overturning_speed(300.0, 0.0, eu07, 1.435) / kmh};

	SUBCASE("below the overturning speed it runs on") {
		vehicle eu07vehicle{definition::fiz("4e_v1/4e"), critical - 5.0};
		for (int step = 0; step < 300; ++step) {
			eu07vehicle.step(curve);
		}
		CHECK_FALSE(eu07vehicle->DamageFlag.HasAll(VehicleDamage::derailed));
		CHECK(eu07vehicle->Derailed() == dr::outcome::none);
	}
	SUBCASE("over it, it falls over and slides to a stop on its side") {
		vehicle eu07vehicle{definition::fiz("4e_v1/4e"), critical + 5.0};
		CHECK(eu07vehicle->centre_of_gravity() == doctest::Approx(eu07));
		// 2 m at 113 km/h is 0.07 s
		for (int step = 0; step < 10; ++step) {
			eu07vehicle.step(curve);
		}
		REQUIRE(eu07vehicle->DamageFlag.HasAll(VehicleDamage::derailed));
		CHECK(eu07vehicle->Derailed() == dr::outcome::overturned);
		CHECK_FALSE(eu07vehicle->lineBreaker.IsClosed());
		// not stopped dead as the legacy model has it: it slows down at the friction of a vehicle on its side, of g on the 80 of
		// its 96 t
		auto const start{eu07vehicle->V()};
		CHECK(start > 0.95 * (critical + 5.0) * kmh);
		for (int step = 0; step < 100; ++step) {
			eu07vehicle.step(curve);
		}
		auto const deceleration{(start - eu07vehicle->V()) / 1.0};
		CHECK(deceleration == doctest::Approx(dr::overturned_friction * dr::gravity * 80.0 / 96.0).epsilon(0.05));
		for (int step = 0; step < 2000; ++step) {
			eu07vehicle.step(curve);
		}
		CHECK(eu07vehicle->V() == doctest::Approx(0.0));
	}
	SUBCASE("a higher centre of gravity of its definition overturns it slower") {
		vehicle high{definition::fiz("4e_v1/4e").set("Dimensions", "CoGH", 2.2), critical - 5.0};
		CHECK(high->centre_of_gravity() == doctest::Approx(2.2));
		for (int step = 0; step < 50; ++step) {
			high.step(curve);
		}
		CHECK(high->Derailed() == dr::outcome::overturned);
	}
	SUBCASE("the same with steps of 0.01 and 0.05 s") {
		for (auto const dt : {0.01, 0.05}) {
			CAPTURE(dt);
			auto const steps{static_cast<int>(std::lround(1.0 / dt))};
			vehicle eu07vehicle{definition::fiz("4e_v1/4e"), critical + 2.0};
			for (auto step = 0; step < steps; ++step) {
				eu07vehicle.step(curve, dt);
			}
			CHECK(eu07vehicle->Derailed() == dr::outcome::overturned);
			vehicle slower{definition::fiz("4e_v1/4e"), critical - 2.0};
			for (auto step = 0; step < steps; ++step) {
				slower.step(curve, dt);
			}
			CHECK(slower->Derailed() == dr::outcome::none);
		}
	}
	SUBCASE("a load raises the centre of gravity") {
		vehicle wagon{definition::fiz("430w_v2/430w")};
		auto const empty{wagon->centre_of_gravity()};
		CHECK(empty == doctest::Approx(coal_wagon));
		wagon->AssignLoad("coal", 59.5f);
		wagon->ComputeMass();
		CHECK(wagon->centre_of_gravity() > empty + 0.5);
	}
}

TEST_CASE("derailment: the model of eu07.ini") {
	test::track curve;
	curve.radius = 300.0;
	SUBCASE("off: no derailment at any speed") {
		model_setting const off{global_settings::derailment_model::off};
		vehicle eu07vehicle{definition::fiz("4e_v1/4e"), 160.0};
		for (int step = 0; step < 300; ++step) {
			eu07vehicle.step(curve);
		}
		CHECK_FALSE(eu07vehicle->DamageFlag.HasAll(VehicleDamage::derailed));
	}
	SUBCASE("old: the legacy draw stops the vehicle dead") {
		model_setting const old{global_settings::derailment_model::old};
		vehicle eu07vehicle{definition::fiz("4e_v1/4e"), 160.0};
		for (int step = 0; step < 600; ++step) {
			eu07vehicle.step(curve);
		}
		// far over its threshold the draw comes out at once
		CHECK(eu07vehicle->DamageFlag.HasAll(VehicleDamage::derailed));
		CHECK(eu07vehicle->Derailed() == dr::outcome::none);
		CHECK(eu07vehicle->V() == doctest::Approx(0.0).epsilon(0.01));
	}
}

TEST_CASE("derailment: the brake hoses tear") {
	model_setting const physical{global_settings::derailment_model::physical};
	vehicle eu07vehicle{definition::fiz("4e_v1/4e"), 150.0};
	eu07vehicle->Couplers[VehicleEnd::rear].CouplingFlag = Coupling::coupler | Coupling::brakeHose;
	test::track curve;
	curve.radius = 300.0;
	for (int step = 0; step < 20; ++step) {
		eu07vehicle.step(curve);
	}
	REQUIRE(eu07vehicle->Derailed() == dr::outcome::overturned);
	CHECK(eu07vehicle->brakes.alarmChain);
}

TEST_CASE("derailment: a stopped derailed vehicle stays put on a gradient") {
	// the friction of the ballast holds it, rather than the vehicle creeping and stopping in turn in every step, which
	// kept the physics of its whole train awake (the run of line 107 went at half the speed after a derailment)
	model_setting const physical{global_settings::derailment_model::physical};
	test::track curve;
	curve.radius = 300.0;
	curve.gradient = 0.01;
	vehicle eu07vehicle{definition::fiz("4e_v1/4e"), 150.0};
	for (int step = 0; step < 2000; ++step) {
		eu07vehicle.step(curve);
	}
	REQUIRE(eu07vehicle->Derailed() == dr::outcome::overturned);
	REQUIRE(eu07vehicle->V() == 0.0);
	auto still{true};
	for (int step = 0; step < 500; ++step) {
		eu07vehicle.step(curve);
		still = still && eu07vehicle->V() == 0.0 && eu07vehicle->AccS() == 0.0;
	}
	CHECK(still);
}

TEST_CASE("derailment: a repaired vehicle is back on the rails") {
	// resetconsist (the debug panel's "Stop and repair consist") clears the damage flags; the state of the criteria
	// has to go with them, or a vehicle once derailed by the criteria slides on with their friction after a later
	// derailment of any other kind, and the friction of the ballast keeps holding it once it stops
	model_setting const physical{global_settings::derailment_model::physical};
	test::track curve;
	curve.radius = 300.0;
	curve.gradient = 0.02;
	vehicle repaired{definition::fiz("4e_v1/4e"), 150.0};
	for (int step = 0; step < 2000; ++step) {
		repaired.step(curve);
	}
	REQUIRE(repaired->Derailed() == dr::outcome::overturned);
	REQUIRE(repaired->V() == 0.0);
	repaired->repair_damage();
	CHECK(repaired->DamageFlag.Empty());
	CHECK(repaired->Derailed() == dr::outcome::none);
	CHECK(repaired->DerailmentDistance() == 0.0);
	CHECK(repaired->OffsetTrackH() == 0.0);
	CHECK(repaired->OffsetTrackV() == 0.0);

	SUBCASE("a derailment of the legacy kind stops it dead, as one never derailed") {
		test::track straight;
		vehicle fresh{definition::fiz("4e_v1/4e"), 60.0};
		repaired->SetV(fresh->V());
		repaired->SetAccS(0.0);
		repaired->Derail(TOO_HIGH_SPEED);
		fresh->Derail(TOO_HIGH_SPEED);
		REQUIRE(repaired->Derailed() == dr::outcome::none);
		auto const start{fresh->V()};
		REQUIRE(start > 10.0);
		for (int step = 0; step < 150; ++step) {
			repaired.step(straight);
			fresh.step(straight);
		}
		// the legacy model takes g off a derailed vehicle and holds it with a friction 1e20 times its own: 1.1 s from
		// 39 km/h. with the friction of the overturned one (half of g on 80 of 96 t) it would still go at 23 km/h
		CHECK(fresh->V() == doctest::Approx(0.0).epsilon(0.01));
		CHECK(repaired->V() == doctest::Approx(fresh->V()).epsilon(0.01));
	}
	SUBCASE("the friction of the ballast doesn't hold it any more") {
		// unbraked on the gradient of 20 per mille it rolls away, at g / 50 less the running resistance
		test::track straight;
		straight.gradient = 0.02;
		for (int step = 0; step < 300; ++step) {
			repaired.step(straight);
		}
		CHECK(std::abs(repaired->V()) > 0.4);
		CHECK(std::abs(repaired->V()) < 3.0 * 0.02 * dr::gravity);
	}
	SUBCASE("too fast in a curve again it derails again, by the criteria") {
		repaired->SetV(150.0 * kmh);
		curve.gradient = 0.0;
		for (int step = 0; step < 20; ++step) {
			repaired.step(curve);
		}
		CHECK(repaired->Derailed() == dr::outcome::overturned);
	}
}

TEST_CASE("derailment: SetDamage taking the derailment off puts the vehicle back on the rails") {
	model_setting const physical{global_settings::derailment_model::physical};
	test::track curve;
	curve.radius = 300.0;
	vehicle eu07vehicle{definition::fiz("4e_v1/4e"), 150.0};
	for (int step = 0; step < 20; ++step) {
		eu07vehicle.step(curve);
	}
	REQUIRE(eu07vehicle->Derailed() == dr::outcome::overturned);
	// another flag taken off leaves it derailed
	eu07vehicle->RunCommand(VehicleCommand::setDamage, DamageSet{VehicleDamage::engine}.Bits(), 1);
	eu07vehicle->RunCommand(VehicleCommand::setDamage, DamageSet{VehicleDamage::engine}.Bits(), -1);
	CHECK(eu07vehicle->Derailed() == dr::outcome::overturned);
	CHECK(eu07vehicle->RunCommand(VehicleCommand::setDamage, DamageSet{VehicleDamage::derailed}.Bits(), -1));
	CHECK_FALSE(eu07vehicle->DamageFlag.HasAll(VehicleDamage::derailed));
	CHECK(eu07vehicle->Derailed() == dr::outcome::none);
}

TEST_CASE("derailment: monitor tells again on the same track after a repair") {
	model_setting const monitor{global_settings::derailment_model::monitor};
	test::track curve;
	curve.radius = 300.0;
	curve.name = "curve_1";
	auto const critical{dr::overturning_speed(300.0, 0.0, eu07, 1.435) / kmh};
	vehicle eu07vehicle{definition::fiz("4e_v1/4e"), critical + 2.0};
	for (int step = 0; step < 100; ++step) {
		eu07vehicle.step(curve);
	}
	REQUIRE(eu07vehicle->derailment_reports() == 1);
	eu07vehicle->repair_damage();
	CHECK_FALSE(eu07vehicle->derailment_reported.has_value());
	for (int step = 0; step < 100; ++step) {
		eu07vehicle.step(curve);
	}
	CHECK(eu07vehicle->derailment_reports() == 2);
}

TEST_CASE("derailment: monitor, the legacy draw decides and the log tells what the criteria would do") {
	model_setting const monitor{global_settings::derailment_model::monitor};
	test::track curve;
	curve.radius = 300.0;
	curve.name = "curve_1";
	auto const critical{dr::overturning_speed(300.0, 0.0, eu07, 1.435) / kmh};
	// over the speed the criteria overturn the EU07 at, under the threshold of the legacy draw (112 km/h)
	vehicle eu07vehicle{definition::fiz("4e_v1/4e"), critical + 2.0};
	REQUIRE(critical + 2.0 < 112.0);
	for (int step = 0; step < 100; ++step) {
		eu07vehicle.step(curve);
	}
	CHECK_FALSE(eu07vehicle->DamageFlag.HasAll(VehicleDamage::derailed));
	CHECK(eu07vehicle->Derailed() == dr::outcome::none);
	// once on a track, however long it stays over the criteria
	CHECK(eu07vehicle->derailment_reports() == 1);
	REQUIRE(eu07vehicle->derailment_reported.has_value());
	CHECK(*eu07vehicle->derailment_reported == &curve.name);
	// and once more on the next one
	test::track next{curve};
	next.name = "curve_2";
	for (int step = 0; step < 100; ++step) {
		eu07vehicle.step(next);
	}
	CHECK(eu07vehicle->derailment_reports() == 2);
	CHECK_FALSE(eu07vehicle->DamageFlag.HasAll(VehicleDamage::derailed));

	SUBCASE("under the criteria nothing is told") {
		vehicle slower{definition::fiz("4e_v1/4e"), critical - 5.0};
		for (int step = 0; step < 100; ++step) {
			slower.step(curve);
		}
		CHECK(slower->derailment_reports() == 0);
	}
	SUBCASE("far over the legacy threshold the legacy draw derails it, the legacy way") {
		vehicle faster{definition::fiz("4e_v1/4e"), 160.0};
		for (int step = 0; step < 600; ++step) {
			faster.step(curve);
		}
		CHECK(faster->DamageFlag.HasAll(VehicleDamage::derailed));
		CHECK(faster->Derailed() == dr::outcome::none);
		CHECK(faster->V() == doctest::Approx(0.0).epsilon(0.01));
	}
}

TEST_CASE("derailment: the names of the models in eu07.ini") {
	using model = global_settings::derailment_model;
	CHECK(derailment_model_of("new") == model::physical);
	CHECK(derailment_model_of("old") == model::old);
	CHECK(derailment_model_of("off") == model::off);
	CHECK(derailment_model_of("no") == model::off);
	CHECK(derailment_model_of("monitor") == model::monitor);
	// a name it doesn't know is the default: monitor, the legacy draw decides and the criteria go to the log, until the
	// speed limits of the bundled sceneries are checked against them
	CHECK(derailment_model_of("physical") == model::monitor);
	CHECK(derailment_model_of("") == model::monitor);
	CHECK(global_settings{}.derailment == model::monitor);
	CHECK_FALSE(global_settings{}.track_check);
	// written back the way it's read
	for (auto const value : {model::off, model::old, model::physical, model::monitor}) {
		CHECK(derailment_model_of(name_of(value)) == value);
	}
	CHECK(name_of(model::physical) == "new");
}

namespace {

// physics.derailment.trustlimits for the test, restored after it
class trust_setting {
public:
	explicit trust_setting(bool Trust) : m_previous{Global.derailment_trust_limits} { Global.derailment_trust_limits = Trust; }
	~trust_setting() { Global.derailment_trust_limits = m_previous; }
	trust_setting(trust_setting const &) = delete;
	trust_setting &operator=(trust_setting const &) = delete;

private:
	bool m_previous;
};

} // namespace

TEST_CASE("derailment: the speed limit of the track trusted") {
	// a 300 m curve without cant with a limit of 140 km/h, trusted up to 159 km/h; EU07 overturns there at 108 km/h
	model_setting const physical{global_settings::derailment_model::physical};
	CHECK(global_settings{}.derailment_trust_limits);
	test::track curve;
	curve.radius = 300.0;
	curve.velocity = 140.0;
	curve.name = "curve_bad_limit";

	SUBCASE("under the trusted speed it stays on the rails, the log names the track once") {
		trust_setting const trust{true};
		vehicle eu07vehicle{definition::fiz("4e_v1/4e"), 130.0};
		for (int step = 0; step < 300; ++step) {
			eu07vehicle.step(curve);
		}
		CHECK_FALSE(eu07vehicle->DamageFlag.HasAll(VehicleDamage::derailed));
		CHECK(eu07vehicle->Derailed() == dr::outcome::none);
		CHECK(eu07vehicle->derailment_reports() == 1);
		REQUIRE(eu07vehicle->derailment_reported.has_value());
		CHECK(*eu07vehicle->derailment_reported == &curve.name);
	}
	SUBCASE("over it, it overturns") {
		trust_setting const trust{true};
		vehicle eu07vehicle{definition::fiz("4e_v1/4e"), 165.0};
		for (int step = 0; step < 20; ++step) {
			eu07vehicle.step(curve);
		}
		CHECK(eu07vehicle->Derailed() == dr::outcome::overturned);
		CHECK(eu07vehicle->derailment_reports() == 0);
	}
	SUBCASE("on a track without a limit it overturns") {
		trust_setting const trust{true};
		curve.velocity = -1.0;
		vehicle eu07vehicle{definition::fiz("4e_v1/4e"), 130.0};
		for (int step = 0; step < 20; ++step) {
			eu07vehicle.step(curve);
		}
		CHECK(eu07vehicle->Derailed() == dr::outcome::overturned);
	}
	SUBCASE("trustlimits no: the criteria decide at any speed, as before") {
		trust_setting const trust{false};
		vehicle eu07vehicle{definition::fiz("4e_v1/4e"), 130.0};
		for (int step = 0; step < 20; ++step) {
			eu07vehicle.step(curve);
		}
		CHECK(eu07vehicle->Derailed() == dr::outcome::overturned);
		CHECK(eu07vehicle->derailment_reports() == 0);
	}
	SUBCASE("the same with steps of 0.01 and 0.05 s") {
		trust_setting const trust{true};
		for (auto const dt : {0.01, 0.05}) {
			CAPTURE(dt);
			auto const steps{static_cast<int>(std::lround(1.0 / dt))};
			vehicle held{definition::fiz("4e_v1/4e"), 155.0};
			vehicle overturned{definition::fiz("4e_v1/4e"), 163.0};
			for (auto step = 0; step < steps; ++step) {
				held.step(curve, dt);
				overturned.step(curve, dt);
			}
			CHECK(held->Derailed() == dr::outcome::none);
			CHECK(overturned->Derailed() == dr::outcome::overturned);
		}
	}
	SUBCASE("monitor tells what the criteria find, as before") {
		model_setting const monitor{global_settings::derailment_model::monitor};
		trust_setting const trust{true};
		vehicle eu07vehicle{definition::fiz("4e_v1/4e"), 110.0};
		for (int step = 0; step < 100; ++step) {
			eu07vehicle.step(curve);
		}
		CHECK_FALSE(eu07vehicle->DamageFlag.HasAll(VehicleDamage::derailed));
		CHECK(eu07vehicle->derailment_reports() == 1);
	}
}
