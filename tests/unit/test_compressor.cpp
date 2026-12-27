#include "stdafx.h"
#include "doctest.h"
#include "vehicle.h"

using test::definition;
using test::vehicle;

// the compressor waiting a while after getting its power before it starts (CompressorStartDelay,
// MaSzyna-EU07/maszyna#67): in a diesel it starts some time after the engine, rather than with it

namespace {

double const step{0.01};

// a compressor which starts on its own, fed from the main circuit unless given another Power, its pressure
// switch between MinCP and MaxCP, and an empty main reservoir for it to fill
vehicle compressor_vehicle(double const Delay, std::string const &Power = "Main", double const MinCP = 6.5) {
	auto definition{definition::load("wagon")};
	definition.set("Brake", "Vv", 1.0).set("Brake", "MinCP", MinCP).set("Brake", "MaxCP", 8.0);
	definition.set("Brake", "CompressorSpeed", 0.01);
	if (false == Power.empty()) {
		definition.set("Brake", "CompressorPower", Power);
	}
	definition.set("Cntrl", "CompressorStart", "Automatic");
	if (Delay > 0.0) {
		definition.set("Brake", "CompressorStartDelay", Delay);
	}
	vehicle vehicle{definition};
	vehicle->air.Fill(0.0);
	vehicle->LastSwitchingTime = 10.0; // nothing was switched lately
	return vehicle;
}

// runs the compressor for Seconds, the main circuit as it is, the time since the last switching going on as in
// ComputeTotalForce()
void run_compressor(vehicle &Vehicle, double const Seconds) {
	for (auto i{std::lround(Seconds / step)}; i > 0; --i) {
		Vehicle->LastSwitchingTime += step;
		Vehicle->CompressorCheck(step);
	}
}

} // namespace

TEST_CASE("compressor: without a start delay the compressor starts with its power") {
	auto vehicle{compressor_vehicle(0.0)};
	run_compressor(vehicle, 1.0);
	REQUIRE_FALSE(vehicle->air.compressor.IsRunning()); // no power, no compressor

	vehicle->lineBreaker.Close();
	run_compressor(vehicle, step);
	CHECK(vehicle->air.compressor.IsRunning());
}

TEST_CASE("compressor: the compressor starts the delay after getting its power") {
	auto vehicle{compressor_vehicle(5.0)};
	vehicle->lineBreaker.Close();

	run_compressor(vehicle, 4.9);
	CHECK_FALSE(vehicle->air.compressor.IsRunning());
	CHECK(vehicle->air.MainReservoirPressure() == doctest::Approx(0.0));

	run_compressor(vehicle, 0.2);
	CHECK(vehicle->air.compressor.IsRunning());
	run_compressor(vehicle, 10.0);
	CHECK(vehicle->air.MainReservoirPressure() > 0.0); // and fills the reservoir
}

TEST_CASE("compressor: the delay starts over once the power is gone") {
	auto vehicle{compressor_vehicle(5.0)};
	vehicle->lineBreaker.Close();
	run_compressor(vehicle, 10.0);
	REQUIRE(vehicle->air.compressor.IsRunning());

	vehicle->lineBreaker.Open(); // the engine stopped
	run_compressor(vehicle, 1.0);
	CHECK_FALSE(vehicle->air.compressor.IsRunning());

	vehicle->lineBreaker.Close(); // and started again
	run_compressor(vehicle, 4.9);
	CHECK_FALSE(vehicle->air.compressor.IsRunning());
	run_compressor(vehicle, 0.2);
	CHECK(vehicle->air.compressor.IsRunning());
}

TEST_CASE("compressor: a compressor fed from the low voltage waits from the low voltage coming on") {
	auto vehicle{compressor_vehicle(5.0, "")}; // the default supply: the converter, the 110 V
	vehicle->lineBreaker.Close(); // which alone doesn't feed it
	run_compressor(vehicle, 10.0);
	REQUIRE_FALSE(vehicle->air.compressor.IsRunning());

	vehicle->lowVoltage.Set110vAvailableForTest(true);
	run_compressor(vehicle, 4.9);
	CHECK_FALSE(vehicle->air.compressor.IsRunning());
	run_compressor(vehicle, 0.2);
	CHECK(vehicle->air.compressor.IsRunning());
}

TEST_CASE("compressor: the pressure switch stops the compressor above the cut-out pressure") {
	auto vehicle{compressor_vehicle(0.0)};
	vehicle->lineBreaker.Close();
	vehicle->air.Fill(8.5); // over MaxCP, in the reservoir of 1 m3
	run_compressor(vehicle, step);
	CHECK(vehicle->air.compressor.IsGovernorLocked());
	CHECK_FALSE(vehicle->air.compressor.IsRunning());
}

TEST_CASE("compressor: without a pressure switch the air over the cut-out pressure is vented") {
	auto vehicle{compressor_vehicle(0.0, "Main", 8.0)}; // MinCP the same as MaxCP: no pressure switch
	vehicle->lineBreaker.Close();
	vehicle->air.Fill(8.5);
	run_compressor(vehicle, step);
	REQUIRE(vehicle->air.compressor.IsRunning()); // nothing stops it
	CHECK(vehicle->air.CompressedVolume() < 8.5 * 0.81); // a fifth of the air let out
}

TEST_CASE("compressor: an engine stopped before the delay passed counts the whole delay again") {
	auto vehicle{compressor_vehicle(30.0)};
	vehicle->lineBreaker.Close(); // engine started
	run_compressor(vehicle, 20.0);
	REQUIRE_FALSE(vehicle->air.compressor.IsRunning());

	vehicle->lineBreaker.Open(); // engine stopped, 10 s short of the delay
	run_compressor(vehicle, 1.0);
	vehicle->lineBreaker.Close();
	run_compressor(vehicle, 15.0); // 36 s since the first start, but only 15 s since this one
	CHECK_FALSE(vehicle->air.compressor.IsRunning());

	run_compressor(vehicle, 15.1);
	CHECK(vehicle->air.compressor.IsRunning());
}

TEST_CASE("compressor: the start delay holds back a compressor switched on by hand too") {
	auto vehicle{compressor_vehicle(30.0)};
	vehicle->air.compressor.config.start = start_t::manual;
	vehicle->air.compressor.Allow(true); // switch in the cabinet on before the engine start
	vehicle->lineBreaker.Close();

	run_compressor(vehicle, 29.9);
	CHECK_FALSE(vehicle->air.compressor.IsRunning());
	run_compressor(vehicle, 0.2);
	CHECK(vehicle->air.compressor.IsRunning());
}

TEST_CASE("compressor: the start delay is read from the brake section") {
	auto const delay{[](std::string const &Section) {
		return vehicle{definition::load("wagon").set(Section, "CompressorStartDelay", 30)}->air.compressor.config.startDelay;
	}};
	CHECK(delay("Brake") == doctest::Approx(30.0));
	CHECK(delay("Cntrl") == doctest::Approx(0.0)); // the key isn't taken from the control section
}

namespace {

// 401Da: the compressor runs from the 110 V of the auxiliary generator driven by the engine, here the converter
// started with the main circuit, which gets up to voltage the converter start delay after the engine start
definition generator_vehicle(double const ConverterDelay, double const CompressorDelay) {
	return definition::load("cab_vehicle")
	    .set("Param", "PWR", 370)
	    .set("Light", "Light", "Generator")
	    .set("Light", "LMaxVoltage", 110)
	    .set("Brake", "Vv", 0.6)
	    .set("Brake", "MinCP", 6.5)
	    .set("Brake", "MaxCP", 8.0)
	    .set("Brake", "CompressorSpeed", 0.003)
	    .set("Brake", "CompressorPower", "Converter")
	    .set("Brake", "CompressorStartDelay", CompressorDelay)
	    .set("Cntrl", "CompressorStart", "Automatic")
	    .set("Cntrl", "ConverterStart", "Automatic")
	    .set("Cntrl", "ConverterStartDelay", ConverterDelay);
}

} // namespace

TEST_CASE("compressor: fed from the converter it waits for the converter start delay") {
	vehicle loco{generator_vehicle(30.0, 0.0)};
	REQUIRE(loco->air.compressor.config.supply == physics::CompressorSupply::converter);
	REQUIRE(loco->converter.config.startDelay == doctest::Approx(30.0));

	loco.run(1.0); // engine off
	CHECK_FALSE(loco->lowVoltage.Is110vAvailable());

	loco->lineBreaker.Close(); // engine started
	loco.run(25.0);
	CHECK_FALSE(loco->lowVoltage.Is110vAvailable());
	CHECK_FALSE(loco->air.compressor.IsRunning());

	loco.run(10.0);
	CHECK(loco->lowVoltage.Is110vAvailable());
	CHECK(loco->air.compressor.IsRunning());
}

TEST_CASE("compressor: fed from the converter the start delay counts from the converter voltage") {
	vehicle loco{generator_vehicle(20.0, 10.0)};
	REQUIRE(loco->air.compressor.config.startDelay == doctest::Approx(10.0));

	loco.run(1.0); // engine off
	loco->lineBreaker.Close(); // engine started
	loco.run(25.0);
	REQUIRE(loco->lowVoltage.Is110vAvailable()); // the converter is up
	CHECK_FALSE(loco->air.compressor.IsRunning()); // but the compressor waits for its own delay as well

	loco.run(10.0);
	CHECK(loco->air.compressor.IsRunning());
}

TEST_CASE("compressor: it needs a converter unless the main circuit or the engine drives it") {
	// eu07/maszyna#644: the AI switched every compressor off to reset the overload relay of the converter
	CHECK_FALSE(compressor_vehicle(0.0, "Main")->air.compressor.NeedsConverter());
	CHECK_FALSE(compressor_vehicle(0.0, "Engine")->air.compressor.NeedsConverter());
	for (auto const *power : {"", "Converter", "Coupler1", "Coupler2"}) {
		CAPTURE(power);
		CHECK(compressor_vehicle(0.0, power)->air.compressor.NeedsConverter());
	}
}

TEST_CASE("compressor: a fault holds also where the pressures follow the occupied cab") {
	auto definition{definition::load("wagon")};
	definition.set("Brake", "Vv", 1.0).set("Brake", "MinCP", 6.5).set("Brake", "MaxCP", 8.0).set("Brake", "MinCP_B", 7.0).set("Brake", "MaxCP_B", 9.0);
	definition.set("Brake", "CompressorSpeed", 0.01).set("Brake", "CompressorPower", "Main").set("Cntrl", "CompressorStart", "Automatic");
	vehicle vehicle{definition};
	auto &compressor{vehicle->air.compressor};
	REQUIRE(compressor.config.cabDependent);
	compressor.SelectCab(1);
	REQUIRE(compressor.config.maxPressure == doctest::Approx(8.0));

	compressor.SetFault(true);
	for (auto const cab : {1, 0, -1}) {
		CAPTURE(cab);
		compressor.SelectCab(cab);
		CHECK(compressor.IsFaulty());
		CHECK(compressor.config.minPressure < 0.0);
		CHECK(compressor.config.maxPressure < 0.0);
	}

	// repaired, it works at the pressures of the cab again
	compressor.SetFault(false);
	CHECK_FALSE(compressor.IsFaulty());
	compressor.SelectCab(-1);
	CHECK(compressor.config.minPressure == doctest::Approx(7.0));
	CHECK(compressor.config.maxPressure == doctest::Approx(9.0));
}
