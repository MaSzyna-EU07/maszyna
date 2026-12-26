#include "stdafx.h"
#include "doctest.h"
#include "dieselelectric.h"
#include "heldlocomotive.h"

// the optional keys of the electrodynamic brake of an induction motor drive: EDInverterLoss, EDFList, EDLimitPN and
// EDEmergencyOff of the .fiz (physics/components/inductionmotor.h), on the game's E6ACT given six inverters and a lever of
// the brake: 200 kN and 3000 kW

using test::definition;
using test::held_locomotive;

namespace {

definition locomotive() {
	return definition::fiz("e6act_v2/e6acta").set("Engine", "InvNo", 6).set("Cntrl", "SplitEDPneumaticBrake", "Yes").set("Cntrl", "DBPN", 10);
}

nlohmann::ordered_json rows(std::vector<std::pair<double, double>> const &Points) {
	auto result = nlohmann::ordered_json::array();
	for (auto const &[at, value] : Points) {
		result.push_back({at, value});
	}
	return result;
}

// the force at the full lever at the speed [kN]
double braking(held_locomotive &Rig, double const Speed) {
	Rig.lever(1.0);
	Rig.hold(Speed, 8.0);
	return -Rig.force();
}

// how the locomotive brakes by the train brake at 60 km/h with some of its inverters on: the motors [kN], the cylinders [bar]
struct train_braking {
	double motors;
	double cylinders;
};
train_braking service_braking(definition const &Definition, int const Inverters) {
	test::reseed_random();
	held_locomotive rig{Definition};
	rig.keep_inverters(Inverters);
	auto &cab{rig.cab()};
	cab.BrakeLevelSet(cab.brakes.driverValve->GetPos(bh_FB));
	rig.hold(60.0, 40.0);
	return {-rig.force(), cab.brakes.cylinderPressure};
}

} // namespace

TEST_CASE("electrodynamic brake: with inverters out") {
	for (auto const *loss : {"", "Off", "Proportional", "Half"}) {
		CAPTURE(loss);
		auto definition{locomotive()};
		if (*loss != 0) {
			definition.set("Engine", "EDInverterLoss", loss);
		}
		held_locomotive rig{definition};
		auto const proportional{std::string_view{loss} == "Proportional"};
		// under the limit of the power, 54 km/h, and over it
		for (auto const speed : {40.0, 90.0}) {
			CAPTURE(speed);
			rig.keep_inverters(6);
			auto const full{braking(rig, speed)};
			CHECK(full == doctest::Approx(std::min(200.0, 3000.0 * 3.6 / speed)).epsilon(0.01));
			for (auto const working : {5, 3, 1, 0}) {
				CAPTURE(working);
				rig.keep_inverters(working);
				CHECK(braking(rig, speed) == doctest::Approx(proportional ? full * working / 6.0 : 0.0).epsilon(0.001));
			}
		}
	}
}

TEST_CASE("electrodynamic brake: the air makes up for the inverters out") {
	auto const all{service_braking(locomotive(), 6)};
	auto const cut{service_braking(locomotive(), 3)};
	auto proportional{locomotive().set("Engine", "EDInverterLoss", "Proportional")};
	auto const whole{service_braking(proportional, 6)};
	auto const half{service_braking(proportional, 3)};
	MESSAGE("cylinders: all ", all.cylinders, " bar, half of the inverters ", cut.cylinders, ", with the key ", half.cylinders);
	// with every inverter the key changes nothing
	CHECK(whole.motors == all.motors);
	CHECK(whole.cylinders == all.cylinders);
	CHECK(cut.motors == doctest::Approx(0.0));
	CHECK(half.motors == doctest::Approx(0.5 * all.motors).epsilon(0.01));
	CHECK(half.cylinders > all.cylinders + 0.5);
	CHECK(half.cylinders < cut.cylinders - 0.5);
}

TEST_CASE("electrodynamic brake: the curve of the force by the speed") {
	auto curved{locomotive().set("EDFList", "Size", 3).set("EDFList", "rows", rows({{20, 150}, {60, 150}, {120, 60}}))};
	held_locomotive rig{curved};
	struct point {
		double speed;
		double force;
	};
	// level before the first point and between the two of 150 kN, straight between 150 and 60 kN, level past the last
	for (auto const &[speed, force] : {point{15.0, 150.0}, point{45.0, 150.0}, point{75.0, 127.5}, point{100.0, 90.0}, point{125.0, 60.0}}) {
		CAPTURE(speed);
		CHECK(braking(rig, speed) == doctest::Approx(force).epsilon(0.001));
	}
	// half the lever is half of the 200 kN the lever sets, under the curve until it falls to it
	rig.lever(0.5);
	rig.hold(60.0, 8.0);
	CHECK(-rig.force() == doctest::Approx(100.0).epsilon(0.001));
	rig.hold(110.0, 8.0);
	CHECK(-rig.force() == doctest::Approx(75.0).epsilon(0.001));
}

TEST_CASE("electrodynamic brake: the force and the power of the drive still limit it under the curve") {
	auto curved{locomotive().set("EDFList", "Size", 1).set("EDFList", "rows", rows({{0, 1000}}))};
	held_locomotive rig{curved};
	CHECK(braking(rig, 30.0) == doctest::Approx(200.0).epsilon(0.001));
	CHECK(braking(rig, 90.0) == doctest::Approx(120.0).epsilon(0.001));
}

TEST_CASE("electrodynamic brake: the limit switched by the driver") {
	auto limited{locomotive().set("Engine", "EDLimitPN", 102).set("Engine", "EDInverterLoss", "Proportional").set("Brake", "UBB3", 64)};
	held_locomotive rig{limited};
	auto &cab{rig.cab()};
	CHECK(braking(rig, 40.0) == doctest::Approx(200.0).epsilon(0.001));
	rig.press(2);
	CHECK(braking(rig, 40.0) == doctest::Approx(102.0).epsilon(0.001));
	// the limit is of the whole vehicle: half of the inverters give their 100 kN, five of them 102
	rig.keep_inverters(3);
	CHECK(braking(rig, 40.0) == doctest::Approx(100.0).epsilon(0.001));
	rig.keep_inverters(5);
	CHECK(braking(rig, 40.0) == doctest::Approx(102.0).epsilon(0.001));
	rig.keep_inverters(6);
	// it comes back from a snapshot
	auto const entry{test::SnapshotOf(cab)};
	test::vehicle restored{limited, 0.0, "test", 1};
	CHECK_FALSE(restored->inductionMotor.brakingLimited);
	simulation::snapshot::apply_mover(restored.physics(), entry);
	CHECK(restored->inductionMotor.brakingLimited);
	// held, the button switches once; the other buttons don't switch it
	cab.UniversalBrakeButton(2, 1);
	cab.UniversalBrakeButton(2, 1);
	cab.UniversalBrakeButton(0, 1);
	cab.UniversalBrakeButton(0, 0);
	CHECK_FALSE(cab.inductionMotor.brakingLimited);
	cab.UniversalBrakeButton(2, 0);
	CHECK_FALSE(cab.inductionMotor.brakingLimited);
	CHECK(braking(rig, 40.0) == doctest::Approx(200.0).epsilon(0.001));
}

TEST_CASE("electrodynamic brake: a button of the limit does nothing on a vehicle without one") {
	held_locomotive rig{locomotive().set("Brake", "UBB3", 64)};
	rig.press(2);
	CHECK_FALSE(rig.cab().inductionMotor.brakingLimited);
	CHECK(braking(rig, 40.0) == doctest::Approx(200.0).epsilon(0.001));
	CHECK_FALSE(test::SnapshotOf(rig.cab()).has("edlimit"));
}

TEST_CASE("electrodynamic brake: off in an emergency braking") {
	for (auto const off : {false, true}) {
		CAPTURE(off);
		auto definition{locomotive()};
		if (off) {
			definition.set("Engine", "EDEmergencyOff", 3.0);
		}
		held_locomotive rig{definition};
		auto &cab{rig.cab()};
		// a full service braking leaves over 3 bar in the pipe, so the motors brake
		cab.BrakeLevelSet(cab.brakes.driverValve->GetPos(bh_FB));
		rig.hold(60.0, 40.0);
		REQUIRE(cab.brakePipe.Pressure() > 3.0);
		CHECK(-rig.force() > 100.0);
		auto const service{cab.brakes.cylinderPressure};
		cab.BrakeLevelSet(cab.brakes.driverValve->GetPos(bh_EB));
		rig.hold(60.0, 20.0);
		REQUIRE(cab.brakePipe.Pressure() < 1.0);
		if (off) {
			CHECK(rig.force() == doctest::Approx(0.0));
			CHECK(cab.brakes.cylinderPressure > 0.95 * cab.brakes.config.maxCylinderPressure[0]);
			// nor by the lever
			CHECK(braking(rig, 60.0) == doctest::Approx(0.0));
		}
		else {
			CHECK(-rig.force() > 100.0);
			CHECK(cab.brakes.cylinderPressure < service + 1.0);
		}
	}
}
