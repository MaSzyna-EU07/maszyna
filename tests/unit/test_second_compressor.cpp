#include "stdafx.h"
#include "doctest.h"
#include "dieselelectric.h"
#include "real_vehicles.h"
#include "vehicle.h"

// the second compressor of MinCP2 of the .fiz, which helps the first one when the pressure is low

using test::definition;
using test::vehicle;

namespace {

definition compressors(double const Second) {
	auto definition{definition::load("wagon")};
	definition.set("Brake", "Vv", 1.0).set("Brake", "MinCP", 8.3).set("Brake", "MaxCP", 10.2).set("Brake", "CompressorSpeed", 0.03);
	definition.set("Brake", "CompressorPower", "Main").set("Cntrl", "CompressorStart", "Automatic");
	if (Second > 0.0) {
		definition.set("Brake", "MinCP2", Second);
	}
	return definition;
}

void prepare(vehicle &Vehicle, double const Pressure) {
	Vehicle->air.Fill(Pressure);
	Vehicle->LastSwitchingTime = 10.0; // nothing was switched lately
	Vehicle->lineBreaker.Close();
}

// the pressure gained over a second [bar]
double gain(vehicle &Vehicle) {
	Vehicle->CompressorCheck(0.01);
	auto const before{Vehicle->air.CompressedVolume()};
	for (int step = 0; step < 100; ++step) {
		Vehicle->CompressorCheck(0.01);
	}
	return Vehicle->air.CompressedVolume() - before;
}

} // namespace

TEST_CASE("second compressor: under its pressure the reservoir fills twice as fast") {
	for (auto const &[pressure, times] : {std::pair{7.4, 2.0}, std::pair{7.6, 1.0}}) {
		CAPTURE(pressure);
		vehicle one{compressors(0.0)};
		vehicle two{compressors(7.5)};
		prepare(one, pressure);
		prepare(two, pressure);
		auto const single{gain(one)};
		REQUIRE(single > 0.0);
		CHECK_FALSE(one->air.compressor.IsSecondRunning());
		CHECK(gain(two) == doctest::Approx(times * single).epsilon(0.05));
		CHECK(two->air.compressor.IsSecondRunning() == (times > 1.5));
	}
}

TEST_CASE("second compressor: both work until the governor stops them, then one starts again") {
	vehicle loco{compressors(7.5)};
	prepare(loco, 7.0);
	auto const &compressor{loco->air.compressor};
	loco->CompressorCheck(0.01);
	REQUIRE(compressor.IsSecondRunning());
	auto seconds{0.0};
	while (compressor.IsRunning() && seconds < 600.0) {
		CHECK(compressor.IsSecondRunning());
		loco->CompressorCheck(0.01);
		seconds += 0.01;
	}
	CHECK(loco->air.MainReservoirPressure() == doctest::Approx(10.2).epsilon(0.01));
	CHECK_FALSE(compressor.IsSecondRunning());
	prepare(loco, 8.0);
	loco->CompressorCheck(0.01);
	CHECK(compressor.IsRunning());
	CHECK_FALSE(compressor.IsSecondRunning());
}

TEST_CASE("second compressor: the governor stops it where the engine drives the first one on, and without a hysteresis") {
	for (auto const &[supply, least] : {std::pair{"Engine", 8.3}, std::pair{"Main", 10.2}}) {
		CAPTURE(supply);
		vehicle loco{compressors(7.5).set("Brake", "CompressorPower", supply).set("Brake", "MinCP", least)};
		prepare(loco, 7.0);
		loco->CompressorCheck(0.01);
		REQUIRE(loco->air.compressor.IsSecondRunning());
		loco->air.Fill(10.3);
		loco->CompressorCheck(0.01);
		CHECK_FALSE(loco->air.compressor.IsSecondRunning());
		loco->air.Fill(8.0);
		loco->CompressorCheck(0.01);
		CHECK(loco->air.compressor.IsRunning());
		CHECK_FALSE(loco->air.compressor.IsSecondRunning());
	}
}

TEST_CASE("second compressor: a snapshot keeps it, only for a vehicle which has one") {
	vehicle loco{compressors(7.5)};
	prepare(loco, 7.0);
	loco->CompressorCheck(0.01);
	loco->air.Fill(8.0);
	loco->CompressorCheck(0.01);
	REQUIRE(loco->air.compressor.IsSecondRunning());
	auto const entry{test::SnapshotOf(loco.physics())};
	vehicle restored{compressors(7.5)};
	simulation::snapshot::apply_mover(restored.physics(), entry);
	CHECK(restored->air.compressor.IsSecondRunning());

	vehicle one{compressors(0.0)};
	CHECK_FALSE(test::SnapshotOf(one.physics()).has("compressorsecond"));
	for (auto const &path : test::real_vehicles()) {
		CAPTURE(path);
		vehicle real{definition::fiz(path)};
		CHECK(real->air.compressor.config.secondPressure == 0.0);
		// not even with less than nothing in the reservoir
		real->air.Fill(-1.0);
		real->LastSwitchingTime = 10.0;
		real->lineBreaker.Close();
		real->CompressorCheck(0.01);
		CHECK_FALSE(real->air.compressor.IsSecondRunning());
	}
}
