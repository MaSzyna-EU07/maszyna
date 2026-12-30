#include "stdafx.h"
#include "doctest.h"
#include "dieselelectric.h"
#include "heldlocomotive.h"
#include "real_vehicles.h"

// the optional keys of the electrodynamic brake of an induction motor drive: EDInverterLoss, EDFList, EDLimitPN and
// EDEmergencyOff of the .fiz (physics/components/inductionmotor.h), on the game's E6ACT given six inverters and a lever of
// the brake: 200 kN and 3000 kW

using test::definition;
using test::HeldLocomotive;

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
double braking(HeldLocomotive &Rig, double const Speed) {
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
	HeldLocomotive rig{Definition};
	rig.keep_inverters(Inverters);
	auto &cab{rig.cab()};
	cab.BrakeLevelSet(cab.brakes.driverValve->GetPos(bh_FB));
	rig.hold(60.0, 40.0);
	return {-rig.force(), cab.brakes.cylinderPressure};
}

} // namespace

TEST_CASE("electrodynamic brake: the vehicles of the game have none of the options") {
	for (auto const &path : test::real_vehicles()) {
		CAPTURE(path);
		test::vehicle vehicle{definition::fiz(path)};
		auto const &motor{vehicle->inductionMotor};
		CHECK(motor.braking.inverterLoss == InverterLossBraking::cutOff);
		CHECK_FALSE(motor.braking.forceBySpeed.IsDefined());
		CHECK(motor.braking.driverLimit == 0.0);
		CHECK_FALSE(motor.BrakingOffInEmergency(0.0));
		CHECK_FALSE(motor.BrakingOffInEmergency(-0.1));
		CHECK_FALSE(motor.DriverLimitOn());
		CHECK_FALSE(motor.traction.powerByVoltage.IsDefined());
		CHECK(motor.TractionPower(1234.0) == motor.traction.maxPower);
	}
}

TEST_CASE("electrodynamic brake: with inverters out") {
	for (auto const *loss : {"", "Off", "Proportional", "Half"}) {
		CAPTURE(loss);
		auto definition{locomotive()};
		if (*loss != 0) {
			definition.set("Engine", "EDInverterLoss", loss);
		}
		HeldLocomotive rig{definition};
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
	HeldLocomotive rig{curved};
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
	HeldLocomotive rig{curved};
	CHECK(braking(rig, 30.0) == doctest::Approx(200.0).epsilon(0.001));
	CHECK(braking(rig, 90.0) == doctest::Approx(120.0).epsilon(0.001));
}

TEST_CASE("electrodynamic brake: rows of the curves which can't be ones are left out") {
	test::log_capture log;
	test::vehicle vehicle{locomotive()
	                          .set("EDFList", "Size", 4)
	                          .set("EDFList", "rows", nlohmann::ordered_json::array({{0, 150}, {-5, 100}, {50, -1}, {100, 50}}))
	                          .set("PvsU", "Size", 4)
	                          .set("PvsU", "rows", nlohmann::ordered_json::array({{2000, 0}, {2500, 1.5}, {3000, 1}, {3500}}))};
	auto const &motor{vehicle->inductionMotor};
	CHECK(motor.braking.forceBySpeed.At(50.0) == doctest::Approx(100.0));
	CHECK(motor.traction.powerByVoltage.At(2500.0) == doctest::Approx(0.5));
	CHECK(motor.traction.powerByVoltage.At(3500.0) == doctest::Approx(1.0));
	CHECK(test::Logged(log, "Read EDFList: line 2 left out"));
	CHECK(test::Logged(log, "Read EDFList: line 3 left out"));
	CHECK(test::Logged(log, "Read PvsU: line 2 left out"));
	CHECK(test::Logged(log, "Read PvsU: line 4 left out"));
}

TEST_CASE("electrodynamic brake: the limit switched by the driver") {
	auto limited{locomotive().set("Engine", "EDLimitPN", 102).set("Engine", "EDInverterLoss", "Proportional").set("Brake", "UBB3", 64)};
	HeldLocomotive rig{limited};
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
	HeldLocomotive rig{locomotive().set("Brake", "UBB3", 64)};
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
		HeldLocomotive rig{definition};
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

TEST_CASE("induction motor drive: the power by the voltage of the line") {
	// Imax out of the way, so that the table alone sets the power, but for the last vehicle
	auto const base{locomotive().set("Engine", "Imax", 5000).set("Power", "MinV", 1500)};
	auto tabled{definition{base}.set("PvsU", "Size", 5).set("PvsU", "rows", rows({{2000, 0}, {2700, 0.9}, {3000, 1}, {3600, 1}, {4000, 0.5}}))};
	HeldLocomotive plain{base};
	HeldLocomotive rig{tabled};
	plain.full_power();
	rig.full_power();
	struct point {
		double voltage;
		double share;
	};
	for (auto const &[voltage, share] : {point{3000.0, 1.0}, point{3300.0, 1.0}, point{3800.0, 0.75}, point{2700.0, 0.9}, point{2350.0, 0.45}}) {
		CAPTURE(voltage);
		plain.hold(90.0, 10.0, voltage);
		rig.hold(90.0, 10.0, voltage);
		REQUIRE(rig.cab().EngineVoltage == doctest::Approx(voltage).epsilon(0.02));
		CHECK(plain.cab().inductionMotor.state.powerLimit == doctest::Approx(5100.0));
		CHECK(rig.cab().inductionMotor.state.powerLimit == doctest::Approx(5100.0 * share).epsilon(0.03));
		CHECK(rig.force() == doctest::Approx(plain.force() * share).epsilon(0.03));
	}
	// it follows the voltage in a second or two, not at once, and a snapshot keeps where it is
	rig.hold(90.0, 10.0, 3000.0);
	rig.hold(90.0, 0.1, 2350.0);
	auto const power{rig.cab().inductionMotor.state.powerLimit};
	CHECK(power > 0.8 * 5100.0);
	auto const entry{test::SnapshotOf(rig.cab())};
	test::vehicle restored{tabled, 0.0, "test", 1};
	simulation::snapshot::apply_mover(restored.physics(), entry);
	CHECK(restored->inductionMotor.supplyVoltage == rig.cab().inductionMotor.supplyVoltage);
	CHECK_FALSE(test::SnapshotOf(plain.cab()).has("supplyvoltage"));
	rig.hold(90.0, 4.0, 2350.0);
	CHECK(rig.cab().inductionMotor.state.powerLimit == doctest::Approx(5100.0 * 0.45).epsilon(0.03));
	// the electrodynamic brake doesn't follow it
	plain.lever(1.0);
	rig.lever(1.0);
	plain.hold(90.0, 10.0, 2700.0);
	rig.hold(90.0, 10.0, 2700.0);
	CHECK(rig.force() == doctest::Approx(plain.force()));
	// the current of the motors still limits the power under the table
	HeldLocomotive weak{definition{tabled}.set("Engine", "Imax", 1000)};
	HeldLocomotive weakplain{definition{base}.set("Engine", "Imax", 1000)};
	weak.full_power();
	weakplain.full_power();
	weak.hold(90.0, 10.0);
	weakplain.hold(90.0, 10.0);
	CHECK(weak.cab().inductionMotor.state.powerLimit < 5100.0 * 0.7);
	CHECK(weak.force() == doctest::Approx(weakplain.force()));
}
