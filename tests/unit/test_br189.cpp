#include "stdafx.h"
#include "doctest.h"
#include "drive.h"

#include "physics/brakes.h"

#include <array>
#include <cmath>
#include <span>

// the BR 189 (ES64F4) as docs/br189_v1/es64f4.fiz has it, read by the parser of the game, against the curves of its
// instructions: S1, 4)E44010-B0552-U990 2.0, and S2, A6Z00035888841 B; the points are read off their diagrams

using test::definition;
using test::track;
using test::vehicle;

namespace {

definition br189() {
	return definition::source("docs/br189_v1/es64f4.fiz");
}

struct point {
	double speed; // [km/h]
	double force; // [kN]
};

track wire(double const Voltage) {
	return {0.4, 0.0, Voltage};
}

void prepare(vehicle &Locomotive, double const Voltage) {
	auto driver{test::driving(Locomotive)};
	REQUIRE(test::start_up(driver, wire(Voltage)));
	test::release_brakes(Locomotive.physics());
	test::await_release(driver, wire(Voltage));
}

// the force [kN] the locomotive settles at with the speed held [km/h] under the wire [V], against its way in braking
double hold(vehicle &Locomotive, double const Speed, double const Voltage, double const Seconds = 12.0) {
	auto &cab{Locomotive.physics()};
	for (auto step = 0; step < Seconds * 100; ++step) {
		cab.SetSpeedForTest(Speed);
		Locomotive.step(wire(Voltage));
		if (step % 100 == 0 && cab.SecuritySystem.is_blinking()) {
			cab.SecuritySystemReset();
		}
	}
	CAPTURE(cab.brakes.distributor->GetCRP());
	CAPTURE(cab.brakes.distributor->GetEDBCP());
	REQUIRE(cab.lineBreaker.IsClosed());
	return cab.Ft() / 1000.0;
}

void full_power(physics::Vehicle &Cab) {
	for (auto notch = 0; notch < 60 && false == Cab.IsMainCtrlMaxPowerPos(); ++notch) {
		Cab.IncMainCtrl(1);
	}
}

void check_traction(double const Voltage, std::span<point const> const Curve, double const Tolerance, double const Limit = 0.0) {
	vehicle locomotive{br189(), 0.0, "test", 1};
	prepare(locomotive, Voltage);
	locomotive->SetLineCurrentLimit(Limit);
	full_power(locomotive.physics());
	for (auto const &[speed, force] : Curve) {
		CAPTURE(Voltage);
		CAPTURE(speed);
		CHECK(hold(locomotive, speed, Voltage) == doctest::Approx(force).epsilon(Tolerance));
	}
}

void check_braking(double const StartVoltage, double const Voltage, std::span<point const> const Curve, double const Tolerance) {
	vehicle locomotive{br189(), 0.0, "test", 1};
	prepare(locomotive, StartVoltage);
	auto &cab{locomotive.physics()};
	cab.BrakeDelaySwitch(bdelay_R);
	cab.BrakeLevelSet(cab.brakes.driverValve->GetPos(bh_FB));
	for (auto const &[speed, force] : Curve) {
		CAPTURE(Voltage);
		CAPTURE(speed);
		CHECK(-hold(locomotive, speed, Voltage) == doctest::Approx(force).epsilon(Tolerance));
	}
}

} // namespace

TEST_CASE("br189: the traction under each of its wires (S1 p. 38)") {
	std::array const ac{point{10, 297.0}, point{40, 285.9}, point{80, 271.7}, point{100, 230.5}, point{120, 192.2}, point{139, 165.6}};
	std::array const dc3{point{10, 297.0}, point{40, 285.9}, point{80, 270.1}, point{100, 216.2}, point{120, 179.9}, point{139, 155.2}};
	std::array const dc15{point{10, 297.0}, point{40, 285.9}, point{60, 251.5}, point{80, 189.0}, point{100, 151.1}, point{139, 108.5}};
	check_traction(15000.0, ac, 0.02);
	check_traction(25000.0, ac, 0.02);
	check_traction(3000.0, dc3, 0.02);
	check_traction(1500.0, dc15, 0.02);
}

TEST_CASE("br189: the traction with 600 A set (S1 p. 281)") {
	std::array const limited{point{20, 233.9}, point{30, 155.8}, point{40, 116.9}};
	check_traction(3000.0, limited, 0.03, 600.0);
}

TEST_CASE("br189: the electrodynamic brake back to the line and on the resistors (S1 p. 38-39)") {
	std::array const whole{point{10, 150.0}, point{60, 150.0}, point{100, 150.0}, point{139, 150.0}};
	std::array const dc3{point{10, 150.0}, point{60, 150.0}, point{80, 117.3}, point{100, 93.9}, point{120, 78.2}, point{139, 67.7}};
	std::array const dc15_line{point{40, 150.0}, point{100, 150.0}, point{120, 126.1}, point{139, 108.5}};
	std::array const dc15{point{40, 150.0}, point{60, 132.4}, point{80, 99.0}, point{100, 79.5}, point{139, 57.3}};
	check_braking(15000.0, 15000.0, whole, 0.02);
	check_braking(3000.0, 3000.0, whole, 0.02);
	check_braking(3000.0, 3950.0, dc3, 0.03);
	check_braking(1500.0, 1500.0, dc15_line, 0.02);
	check_braking(1500.0, 1995.0, dc15, 0.03);
}

TEST_CASE("br189: the electrodynamic brake by the setting of the delays (S2 p. 95 and 99)") {
	struct level {
		int delays;
		int handle;
		double force;
	};
	for (auto const &[delays, handle, force] : {level{bdelay_G, bh_FB, 125.0}, level{bdelay_P, bh_FB, 125.0}, level{bdelay_R, bh_FB, 150.0}, level{bdelay_G, bh_EB, 125.0}, level{bdelay_P, bh_EB, 125.0}, level{bdelay_R, bh_EB, 150.0}}) {
		CAPTURE(delays);
		CAPTURE(handle);
		vehicle locomotive{br189(), 0.0, "test", 1};
		prepare(locomotive, 3000.0);
		auto &cab{locomotive.physics()};
		cab.BrakeDelaySwitch(delays);
		cab.BrakeLevelSet(cab.brakes.driverValve->GetPos(handle));
		CHECK(-hold(locomotive, 60.0, 3000.0, 40.0) == doctest::Approx(force).epsilon(0.02));
		CHECK(cab.brakes.cylinderPressure < 0.2); // the electrodynamic brake alone
	}
}

TEST_CASE("br189: works up to 4.2 kV (S1 p. 26-30)") {
	vehicle locomotive{br189(), 0.0, "test", 1};
	prepare(locomotive, 3000.0);
	locomotive.run(1.0, wire(4150.0));
	CHECK(locomotive->lineBreaker.IsClosed());
	locomotive.run(1.0, wire(4250.0));
	CHECK_FALSE(locomotive->lineBreaker.IsClosed());
}
