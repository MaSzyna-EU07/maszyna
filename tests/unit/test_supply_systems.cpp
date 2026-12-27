#include "stdafx.h"
#include "doctest.h"
#include "drive.h"

#include "physics/brakes.h"
#include "simulation/simulationsnapshot.h"
#include "simulation/simulationsnapshotmover.h"

#include <cmath>

// the supply systems of a multi-system vehicle (physics/components/supplysystem.h) and TripVoltage of the Power section, on
// the game's E6ACT with the keys made up here

using test::definition;
using test::track;
using test::vehicle;

namespace {

definition dragon() {
	return definition::fiz("e6act_v2/e6acta"); // MinV=2000, MaxVoltage=4600, Pmax=5100, Uzmax=2150
}

track wire(double const Voltage) {
	return {0.3, 0.0, Voltage};
}

// four systems, as a BR 189 has them
definition multisystem() {
	return dragon()
	    .set("SupplySystem1", "Volt", 15000).set("SupplySystem1", "MinV", 10500).set("SupplySystem1", "MaxVoltage", 18500)
	    .set("SupplySystem1", "Imax", 480).set("SupplySystem1", "I0", 12).set("SupplySystem1", "PhRes", 0)
	    .set("SupplySystem2", "Volt", 25000).set("SupplySystem2", "MinV", 17500).set("SupplySystem2", "MaxVoltage", 29500)
	    .set("SupplySystem2", "Imax", 290).set("SupplySystem2", "I0", 7).set("SupplySystem2", "PhRes", 0)
	    .set("SupplySystem3", "Volt", 3000).set("SupplySystem3", "MinV", 2000).set("SupplySystem3", "MaxVoltage", 4600)
	    .set("SupplySystem4", "Volt", 1500).set("SupplySystem4", "MinV", 1000).set("SupplySystem4", "MaxVoltage", 1950)
	    .set("SupplySystem4", "Pmax", 2000).set("SupplySystem4", "Imax", 3000).set("SupplySystem4", "Uzmax", 1241).set("SupplySystem4", "Uzh", 1241)
	    .set("SupplySystem4", "Delta", "Yes");
}

// the force at full power at the speed held [kN]
double pull(vehicle &Locomotive, double const Speed, double const Voltage) {
	auto &cab{Locomotive.physics()};
	auto driver{test::driving(Locomotive)};
	REQUIRE(test::start_up(driver, wire(Voltage)));
	test::release_brakes(cab);
	test::await_release(driver, wire(Voltage));
	for (auto notch = 0; notch < 60 && false == cab.IsMainCtrlMaxPowerPos(); ++notch) {
		cab.IncMainCtrl(1);
	}
	for (auto step = 0; step < 2000; ++step) {
		cab.SetSpeedForTest(Speed);
		Locomotive.step(wire(Voltage));
		if (step % 100 == 0 && cab.SecuritySystem.is_blinking()) {
			cab.SecuritySystemReset();
		}
	}
	REQUIRE(cab.lineBreaker.IsClosed());
	return cab.Ft() / 1000.0;
}

} // namespace

TEST_CASE("supply systems: picked by the voltage, by the nearer nominal one where two take it") {
	physics::SupplySystems systems;
	auto const add{[&systems](double const Nominal, double const Least, double const Most) {
		physics::SupplySystem system{.number = systems.Count() + 1};
		system.nominalVoltage = Nominal;
		system.minVoltage = Least;
		system.maxVoltage = Most;
		systems.Set(system);
	}};
	add(15000.0, 10500.0, 18500.0);
	add(25000.0, 17500.0, 29500.0);
	add(3000.0, 2000.0, 4200.0);
	add(1500.0, 1000.0, 2000.0);
	CHECK(systems.Pick(16500.0) == 0);
	CHECK(systems.Pick(18000.0) == 0);
	CHECK(systems.Pick(19000.0) == 1);
	CHECK(systems.Pick(3300.0) == 2);
	CHECK(systems.Pick(1700.0) == 3);
	CHECK(systems.Pick(2000.0) == 3);
	CHECK(systems.Pick(0.0) == physics::SupplySystems::none);
	CHECK(systems.Pick(8000.0) == physics::SupplySystems::none);
}

TEST_CASE("supply systems: the vehicle runs under each of its wires") {
	vehicle plain{dragon(), 0.0, "test", 1};
	auto const expected{pull(plain, 80.0, 3000.0)};
	REQUIRE(expected > 100.0);
	for (auto const voltage : {3000.0, 15000.0, 25000.0}) {
		CAPTURE(voltage);
		vehicle locomotive{multisystem(), 0.0, "test", 1};
		CHECK(pull(locomotive, 80.0, voltage) == doctest::Approx(expected).epsilon(0.01));
		CHECK(locomotive->SupplySystemsFitted().NominalVoltage() == voltage);
		CHECK(locomotive->inductionMotor.state.lineCurrent * voltage == doctest::Approx(plain->inductionMotor.state.lineCurrent * 3000.0).epsilon(0.02));
	}
}

TEST_CASE("supply systems: the motors in delta give the force of the star at 1/sqrt(3) of the voltage") {
	vehicle star{dragon(), 0.0, "test", 1};
	vehicle delta{multisystem(), 0.0, "test", 1};
	CHECK(pull(delta, 10.0, 1500.0) == doctest::Approx(pull(star, 10.0, 3000.0)).epsilon(0.01));
	CHECK(delta->inductionMotor.state.absoluteMaxForce == doctest::Approx(star->inductionMotor.state.absoluteMaxForce).epsilon(0.01));
	CHECK(delta->inductionMotor.state.torqueCurrent == doctest::Approx(std::sqrt(3.0) * star->inductionMotor.state.torqueCurrent).epsilon(0.02));
}

TEST_CASE("supply systems: Pmax of the system holds the power, over the table of it too") {
	SUBCASE("alone") {
		vehicle locomotive{multisystem(), 0.0, "test", 1};
		CHECK(pull(locomotive, 80.0, 1500.0) * 80.0 / 3.6 == doctest::Approx(2000.0).epsilon(0.02));
	}
	SUBCASE("with PmaxList") {
		vehicle locomotive{multisystem().set("PmaxList", "Size", 2).set("PmaxList", "rows", {{0, 5100}, {140, 5100}}), 0.0, "test", 1};
		CHECK(pull(locomotive, 80.0, 1500.0) * 80.0 / 3.6 == doctest::Approx(2000.0).epsilon(0.02));
	}
}

TEST_CASE("supply systems: a closed line breaker keeps the system, a voltage out of its range opens it first") {
	vehicle locomotive{multisystem(), 0.0, "test", 1};
	auto driver{test::driving(locomotive)};
	REQUIRE(test::start_up(driver, wire(3000.0)));
	CHECK(locomotive->SupplySystemsFitted().NominalVoltage() == 3000.0);
	locomotive.step(wire(15000.0));
	locomotive.step(wire(15000.0));
	CHECK_FALSE(locomotive->lineBreaker.IsClosed());
	locomotive.run(1.0, wire(15000.0));
	CHECK(locomotive->SupplySystemsFitted().NominalVoltage() == 15000.0);
	CHECK(locomotive->EnginePowerSource.CollectorParameters.MaxV == 18500.0);
	// and back, with the values of Power: and Engine: whole again
	locomotive.run(1.0, wire(3000.0));
	CHECK(locomotive->SupplySystemsFitted().NominalVoltage() == 3000.0);
	CHECK(locomotive->inductionMotor.converter.maxLinkVoltage == 2150.0);
	CHECK(locomotive->inductionMotor.traction.maxCurrent == 1870.0);
}

TEST_CASE("supply systems: a snapshot keeps the system") {
	vehicle first{multisystem(), 0.0, "test", 1};
	first.run(1.0, wire(3000.0));
	auto driver{test::driving(first)};
	REQUIRE(test::start_up(driver, wire(25000.0)));
	simulation::snapshot::record entry{"vehicle", "test"};
	simulation::snapshot::capture_mover(entry, first.physics());
	vehicle second{multisystem(), 0.0, "test", 1};
	simulation::snapshot::apply_mover(second.physics(), entry);
	CHECK(second->SupplySystemsFitted().NominalVoltage() == 25000.0);
	CHECK(second->EnginePowerSource.CollectorParameters.MaxV == 29500.0);
}

TEST_CASE("supply systems: one takes the voltage up to its overvoltage trip") {
	auto const definition{multisystem().set("SupplySystem4", "TripVoltage", 2000)};
	vehicle locomotive{definition, 0.0, "test", 1};
	REQUIRE(test::start_up(test::driving(locomotive), wire(1980.0)));
	CHECK(locomotive->SupplySystemsFitted().NominalVoltage() == 1500.0);
}

TEST_CASE("supply systems: a section given again takes the place of the one before") {
	physics::SupplySystems systems;
	systems.Set({.number = 1, .nominalVoltage = 3000.0, .minVoltage = 2000.0, .maxVoltage = 3900.0});
	systems.Set({.number = 1, .nominalVoltage = 1500.0, .minVoltage = 1000.0, .maxVoltage = 1950.0});
	CHECK(systems.Count() == 1);
	CHECK(systems.Pick(1500.0) == 0);
	CHECK(systems.Pick(3000.0) == physics::SupplySystems::none);
}

TEST_CASE("supply systems: the reserve of the current limit by the system") {
	auto const definition{multisystem().set("Engine", "LineCurrentLimit", 1500).set("Engine", "LineCurrentReserve", 60).set("SupplySystem4", "LineCurrentReserve", 120)};
	vehicle locomotive{definition, 0.0, "test", 1};
	REQUIRE(test::start_up(test::driving(locomotive), wire(1500.0)));
	CHECK(locomotive->inductionMotor.lineCurrentLimiter.reserve == 120.0);
	locomotive.run(1.0, wire(3000.0));
	CHECK(locomotive->SupplySystemsFitted().NominalVoltage() == 3000.0);
	CHECK(locomotive->inductionMotor.lineCurrentLimiter.reserve == 60.0);
}

TEST_CASE("supply systems: without TripVoltage picked up to the trip, 200 V over MaxVoltage") {
	physics::SupplySystem const system{.number = 1, .nominalVoltage = 25000.0, .minVoltage = 17500.0, .maxVoltage = 29500.0};
	CHECK(system.Takes(29690.0));
	CHECK_FALSE(system.Takes(29710.0));
}

TEST_CASE("supply systems: TripVoltage of Power: under MaxVoltage is left out") {
	vehicle locomotive{dragon().set("Power", "TripVoltage", 3500), 0.0, "test", 1};
	CHECK(locomotive->TractionSupplyTripVoltage() == 4800.0);
}

TEST_CASE("supply systems: a vehicle with other motors has none") {
	vehicle locomotive{definition::fiz("4e_v1/4e").set("SupplySystem1", "Volt", 1500).set("SupplySystem1", "MinV", 1000).set("SupplySystem1", "MaxVoltage", 1950), 0.0, "test", 1};
	CHECK_FALSE(locomotive->SupplySystemsFitted().Fitted());
}

TEST_CASE("supply systems: a snapshot keeps the system by the number of its section") {
	auto const system{[](char const *Section, int const Nominal) {
		return std::pair{std::string{Section}, Nominal};
	}};
	auto const with{[](std::initializer_list<std::pair<std::string, int>> const Systems) {
		auto result{dragon()};
		for (auto const &[section, nominal] : Systems) {
			result.set(section, "Volt", nominal).set(section, "MinV", nominal * 0.7).set(section, "MaxVoltage", nominal * 1.2);
		}
		return result;
	}};
	auto const low{system("SupplySystem4", 1500)};
	auto const high{system("SupplySystem2", 3000)};
	vehicle first{with({low, high}), 0.0, "test", 1};
	REQUIRE(test::start_up(test::driving(first), wire(3000.0)));
	REQUIRE(first->SupplySystemsFitted().NominalVoltage() == 3000.0);
	simulation::snapshot::record entry{"vehicle", "test"};
	simulation::snapshot::capture_mover(entry, first.physics());
	vehicle second{with({high, low}), 0.0, "test", 1};
	simulation::snapshot::apply_mover(second.physics(), entry);
	CHECK(second->SupplySystemsFitted().NominalVoltage() == 3000.0);
}

TEST_CASE("supply systems: the braking of a system in place of the one of Engine:") {
	physics::SupplySystem const system{.number = 1, .nominalVoltage = 1500.0, .minVoltage = 1000.0, .maxVoltage = 1950.0, .brakingPower = 2000.0, .resistorPower = 1200.0, .recuperationOff = true, .recuperationMaxVoltage = 1800.0};
	physics::SupplyValues whole;
	whole.braking.maxPower = 3000.0;
	auto const values{system.Apply(whole)};
	CHECK(values.braking.maxPower == 2000.0);
	CHECK(values.braking.resistorMaxPower == 1200.0);
	CHECK(values.braking.recuperationOff);
	CHECK(values.braking.recuperationMaxVoltage == 1800.0);
}

TEST_CASE("supply systems: the file read again under a system keeps nothing of it") {
	vehicle locomotive{multisystem(), 0.0, "test", 1};
	REQUIRE(test::start_up(test::driving(locomotive), wire(15000.0)));
	REQUIRE(locomotive->inductionMotor.braking.resistorMaxPower == 0.0);
	locomotive->LoadFIZ_Text("Engine: EngineType=ElectricInductionMotor"); // PhRes left out
	CHECK(locomotive->inductionMotor.braking.resistorMaxPower < 0.0);
}

TEST_CASE("supply systems: one with its trip under its most voltage is left out") {
	vehicle locomotive{dragon().set("SupplySystem1", "Volt", 3000).set("SupplySystem1", "MinV", 2000).set("SupplySystem1", "MaxVoltage", 3900).set("SupplySystem1", "TripVoltage", 3500), 0.0, "test", 1};
	CHECK_FALSE(locomotive->SupplySystemsFitted().Fitted());
}

TEST_CASE("supply systems: a value the drive can't run with is left out, and that of the Engine section stays") {
	for (auto const *key : {"Uzmax", "Uzh", "Imax"}) {
		CAPTURE(key);
		vehicle locomotive{dragon().set("SupplySystem1", "Volt", 3000).set("SupplySystem1", "MinV", 2000).set("SupplySystem1", "MaxVoltage", 4600).set("SupplySystem1", key, 0), 0.0, "test", 1};
		auto const force{pull(locomotive, 60.0, 3000.0)};
		CHECK(std::isfinite(force));
		CHECK(force > 100.0);
		CHECK(locomotive->inductionMotor.converter.maxLinkVoltage == 2150.0);
		CHECK(locomotive->inductionMotor.converter.brakingLinkVoltage > 0.0);
		CHECK(locomotive->inductionMotor.traction.maxCurrent == 1870.0);
	}
}

TEST_CASE("supply systems: one whose no-load current takes all of its Imax doesn't pull backwards") {
	vehicle locomotive{dragon().set("SupplySystem1", "Volt", 3000).set("SupplySystem1", "MinV", 2000).set("SupplySystem1", "MaxVoltage", 4600).set("SupplySystem1", "Imax", 50).set("SupplySystem1", "I0", 60), 0.0, "test", 1};
	CHECK(pull(locomotive, 60.0, 3000.0) == doctest::Approx(0.0));
}

TEST_CASE("supply systems: RecupVMax of the Engine section goes by MaxVoltage on a system without its own") {
	physics::SupplySystem system{.number = 1};
	system.maxVoltage = 1950.0;
	physics::SupplyValues values;
	CHECK_FALSE(system.Apply(values).braking.DefinesEnergyShare());
	values.braking.recuperationMaxVoltage = 3800.0;
	CHECK(system.Apply(values).braking.recuperationMaxVoltage == 1950.0);
	system.recuperationMaxVoltage = 1900.0;
	CHECK(system.Apply(values).braking.recuperationMaxVoltage == 1900.0);
}

TEST_CASE("supply systems: one without its voltages is left out") {
	vehicle locomotive{dragon().set("SupplySystem1", "Volt", 15000), 0.0, "test", 1};
	CHECK_FALSE(locomotive->SupplySystemsFitted().Fitted());
}

TEST_CASE("trip voltage: the overvoltage trip at TripVoltage, 200 V over MaxVoltage without it") {
	auto const holds{[](definition const &Definition, double const Voltage) {
		vehicle locomotive{Definition, 0.0, "test", 1};
		REQUIRE(test::start_up(test::driving(locomotive), wire(3000.0)));
		locomotive.run(1.0, wire(Voltage));
		return locomotive->lineBreaker.IsClosed();
	}};
	CHECK(holds(dragon(), 4750.0));
	CHECK_FALSE(holds(dragon(), 4850.0));
	auto const tripping{dragon().set("Power", "MaxVoltage", 4000).set("Power", "TripVoltage", 4250)};
	CHECK(holds(tripping, 4230.0));
	CHECK_FALSE(holds(tripping, 4300.0));
	auto const below{dragon().set("Power", "TripVoltage", 4200)}; // under MaxVoltage: left out
	CHECK(holds(below, 4750.0));
	CHECK_FALSE(holds(below, 4850.0));
}
