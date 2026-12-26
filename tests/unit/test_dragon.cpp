#include "stdafx.h"
#include "doctest.h"
#include "dieselelectric.h"
#include "heldlocomotive.h"

#include <algorithm>
#include <filesystem>

// the E6ACT and the E6MST as docs/dragon/ proposes them for the SVN, read by the parser of the game and driven against the
// characteristics of their manuals: D1 of the E6ACT, D2 of the E6MST (docs/dragon-physics.md)

using test::definition;
using test::held_locomotive;

namespace {

constexpr char const *e6act{"docs/dragon/e6act.fiz"};
constexpr char const *e6mst{"docs/dragon/e6mst.fiz"};

struct point {
	double at;
	double value;
};

// the force at full power at the speed [kN]
double traction(held_locomotive &Rig, double const Speed, double const Voltage = test::catenary_3kv) {
	Rig.full_power();
	Rig.hold(Speed, 15.0, Voltage);
	return Rig.force();
}

double braking(held_locomotive &Rig, double const Speed) {
	Rig.lever(1.0);
	Rig.hold(Speed, 8.0);
	return -Rig.force();
}

} // namespace

TEST_CASE("Dragon: the tractive effort of the E6ACT") {
	held_locomotive rig{definition::source(e6act)};
	// D1 p. 10, read off
	for (auto const &[speed, force] : {point{5, 366.2}, point{20, 343.3}, point{40, 312.8}, point{60, 282.4}, point{80, 220.1}, point{100, 176.1}, point{120, 146.8}}) {
		CAPTURE(speed);
		CHECK(traction(rig, speed) == doctest::Approx(force).epsilon(0.01));
	}
}

TEST_CASE("Dragon: the tractive effort of the E6MST") {
	held_locomotive rig{definition::source(e6mst)};
	// D2 p. 33, the short-time curve, read off
	for (auto const &[speed, force] : {point{5, 405.8}, point{20, 393.4}, point{40, 376.8}, point{60, 287.6}, point{80, 215.7}, point{100, 170.5}, point{120, 138.4}}) {
		CAPTURE(speed);
		CHECK(traction(rig, speed) == doctest::Approx(force).epsilon(0.01));
	}
}

TEST_CASE("Dragon: the electrodynamic brake of the E6MST, with all its inverters and with half") {
	held_locomotive rig{definition::source(e6mst)};
	// D2 p. 34, read off: 154.6 kN up to 60 km/h, 150 kN in the text (p. 210); half the drive gives half of it
	for (auto const &[speed, force] : {point{20, 150.0}, point{60, 150.0}, point{70, 147.2}, point{80, 139.7}, point{90, 132.3}, point{100, 124.9}, point{110, 117.4}, point{120, 110.0}}) {
		CAPTURE(speed);
		rig.keep_inverters(6);
		CHECK(braking(rig, speed) == doctest::Approx(force).epsilon(0.01));
		rig.keep_inverters(3);
		CHECK(braking(rig, speed) == doctest::Approx(0.5 * force).epsilon(0.01));
	}
	// p. 190: the limit to the force of the air brake
	rig.keep_inverters(6);
	rig.press(2);
	CHECK(braking(rig, 60.0) == doctest::Approx(102.0).epsilon(0.01));
}

TEST_CASE("Dragon: the electrodynamic brake of the E6ACT") {
	held_locomotive rig{definition::source(e6act)};
	// D1 p. 9, 31: 150 kN and 5000 kW
	for (auto const speed : {20.0, 60.0, 120.0}) {
		CAPTURE(speed);
		CHECK(braking(rig, speed) == doctest::Approx(150.0).epsilon(0.01));
	}
	// it has no limit for the driver to switch
	rig.press(2);
	CHECK(braking(rig, 60.0) == doctest::Approx(150.0).epsilon(0.01));
}

TEST_CASE("Dragon: the power of the E6MST by the voltage of the line") {
	held_locomotive rig{definition::source(e6mst)};
	auto const full{traction(rig, 90.0)};
	// D2 p. 363
	for (auto const &[voltage, share] : {point{3600, 1.0}, point{2700, 0.9}, point{2350, 0.45}, point{3950, 0.5}}) {
		CAPTURE(voltage);
		CHECK(traction(rig, 90.0, voltage) == doctest::Approx(share * full).epsilon(0.03));
	}
	// at a low speed the whole force is there with less power (p. 363)
	auto const low{traction(rig, 5.0)};
	CHECK(traction(rig, 5.0, 2500.0) == doctest::Approx(low).epsilon(0.01));
}

TEST_CASE("Dragon: an emergency braking goes by the air alone") {
	for (auto const *path : {e6act, e6mst}) {
		CAPTURE(path);
		held_locomotive rig{definition::source(path)};
		auto &cab{rig.cab()};
		auto const position{[&cab](int const What) { cab.BrakeLevelSet(cab.brakes.driverValve->GetPos(What)); }};
		// the handle sets the pressure by the time it's held, 3.4 or 3.5 bar at the most: the brake goes on being blended
		position(bh_FB);
		rig.hold(60.0, 40.0);
		CHECK(cab.brakePipe.Pressure() > 3.2);
		CHECK(-rig.force() > 100.0);
		position(bh_EB);
		rig.hold(60.0, 25.0);
		CHECK(rig.force() == doctest::Approx(0.0));
		CHECK(cab.brakes.cylinderPressure == doctest::Approx(2.9).epsilon(0.03));
	}
}

TEST_CASE("Dragon: the E6MST releases by its manual") {
	// D2 p. 110: 3.5 to 4.9 bar in 5 s within 1 s, 0.2 bar of overcharge after a braking
	held_locomotive rig{definition::source(e6mst)};
	auto &cab{rig.cab()};
	// the overcharge of the release before falls to nothing first, a braking would start from over 5 bar with it
	rig.hold(0.0, 120.0);
	cab.BrakeLevelSet(cab.brakes.driverValve->GetPos(bh_FB));
	rig.hold(0.0, 40.0);
	REQUIRE(cab.brakePipe.Pressure() < 3.5);
	cab.BrakeLevelSet(cab.brakes.driverValve->GetPos(bh_RP));
	auto time{0.0};
	auto from{0.0};
	auto to{0.0};
	auto highest{0.0};
	rig.hold(0.0, 30.0, test::catenary_3kv, [&] {
		time += 0.01;
		auto const pressure{cab.brakePipe.Pressure()};
		from = pressure < 3.5 ? time : from;
		to = pressure < 4.9 ? time : to;
		highest = std::max(highest, pressure);
	});
	MESSAGE("the brake pipe from 3.5 to 4.9 bar in ", to - from, " s, at the most ", highest, " bar");
	CHECK(to - from == doctest::Approx(5.0).epsilon(0.2));
	CHECK(highest == doctest::Approx(5.2).epsilon(0.01));
}

TEST_CASE("Dragon: the compressors of the E6MST") {
	held_locomotive rig{definition::source(e6mst)};
	auto &cab{rig.cab()};
	auto const start{[&](double const Pressure) {
		cab.air.Fill(Pressure * cab.air.config.mainReservoirVolume);
		rig.hold(0.0, 5.0);
		REQUIRE(cab.air.compressor.IsRunning());
		return cab.air.compressor.IsSecondRunning();
	}};
	// D2 p. 113: one from 8.3 bar, both under 7.5 bar
	CHECK(start(7.0));
	rig.hold(0.0, 240.0);
	REQUIRE_FALSE(cab.air.compressor.IsRunning());
	CHECK_FALSE(start(7.9));
}
