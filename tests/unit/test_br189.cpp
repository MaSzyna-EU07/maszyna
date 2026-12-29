#include "stdafx.h"
#include "doctest.h"
#include "drive.h"

#include "physics/brakes.h"
#include "physics/consistbraking.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <initializer_list>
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

TEST_CASE("br189: the traction with 600 A set at 15.4 km/h, where the file is off the diagram as documented") {
	// 294.3 kN as the main diagram (S1 p. 38) has it, where the one with 600 A has 273.3 kN, 7.8 % less
	std::array const main_diagram{point{15.4, 294.3}};
	check_traction(3000.0, main_diagram, 0.005, 600.0);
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

TEST_CASE("br189: the lever of the independent brake keeps to the level of the delays, with the blending the game runs for one vehicle too") {
	struct level {
		int delays;
		int lever;
		double force; // the share of the lever of the 150 kN, up to the level
	};
	for (auto const &[delays, lever, force] : {level{bdelay_G, LocalBrakePosNo, 125.0}, level{bdelay_P, LocalBrakePosNo, 125.0}, level{bdelay_R, LocalBrakePosNo, 150.0}, level{bdelay_P, LocalBrakePosNo / 2, 75.0}}) {
		CAPTURE(delays);
		CAPTURE(lever);
		vehicle locomotive{br189(), 0.0, "test", 1};
		prepare(locomotive, 3000.0);
		auto &cab{locomotive.physics()};
		cab.BrakeDelaySwitch(delays);
		cab.IncLocalBrakeLevel(static_cast<float>(lever));
		physics::ConsistBrakeBlending blending;
		for (auto step = 0; step < 4000; ++step) {
			cab.SetSpeedForTest(60.0);
			locomotive.step(wire(3000.0));
			blending.Update(cab, {&cab}, {}, 0.01);
			if (step % 100 == 0 && cab.SecuritySystem.is_blinking()) {
				cab.SecuritySystemReset();
			}
		}
		CHECK(cab.lineBreaker.IsClosed());
		CHECK(-cab.Ft() / 1000.0 == doctest::Approx(force).epsilon(0.02));
	}
}

namespace {

// a wire whose voltage answers the current given back, as that of a substation: over its own by the resistance on the way
struct answering_line {
	double voltage; // of the substation [V]
	double resistance; // [ohm]
	double start; // the voltage to start up at [V]
	double speed; // [km/h]
	int delays;
};

} // namespace

TEST_CASE("br189: the electrodynamic brake holds its force into a line which answers its current") {
	for (auto const &line : {answering_line{3300, 0.3, 3000, 100, bdelay_R}, answering_line{3300, 0.3, 3000, 139, bdelay_R}, answering_line{3500, 0.1, 3000, 139, bdelay_R},
	                         answering_line{3300, 0.3, 3000, 139, bdelay_P}, answering_line{3300, 0.4, 3000, 100, bdelay_R}, answering_line{3400, 0.2, 3000, 139, bdelay_R},
	                         answering_line{1500, 0.2, 1500, 100, bdelay_R}, answering_line{1700, 0.05, 1500, 100, bdelay_R}, answering_line{17000, 0.5, 15000, 100, bdelay_R},
	                         answering_line{15500, 3.0, 15000, 139, bdelay_R}}) {
		CAPTURE(line.voltage);
		CAPTURE(line.resistance);
		CAPTURE(line.speed);
		vehicle locomotive{br189(), 0.0, "test", 1};
		prepare(locomotive, line.start);
		auto &cab{locomotive.physics()};
		cab.BrakeDelaySwitch(line.delays);
		cab.BrakeLevelSet(cab.brakes.driverValve->GetPos(bh_FB));
		auto least{1e9};
		auto most{-1e9};
		auto least_pressure{1e9};
		auto most_pressure{-1e9};
		for (auto step = 0; step < 6000; ++step) {
			cab.SetSpeedForTest(line.speed);
			locomotive.step(wire(line.voltage * (cab.Itot < 0.0 ? 1.083 : 1.0) - line.resistance * cab.Itot));
			if (step % 100 == 0 && cab.SecuritySystem.is_blinking()) {
				cab.SecuritySystemReset();
			}
			if (step >= 4000) {
				least = std::min(least, -cab.Ft() / 1000.0);
				most = std::max(most, -cab.Ft() / 1000.0);
				least_pressure = std::min(least_pressure, cab.brakes.cylinderPressure);
				most_pressure = std::max(most_pressure, cab.brakes.cylinderPressure);
			}
		}
		CAPTURE(least);
		CAPTURE(most);
		CHECK(cab.lineBreaker.IsClosed());
		CHECK(most > 20.0);
		CHECK(most - least < 0.1); // [kN]
		CHECK(most_pressure - least_pressure < 0.02); // [bar]
	}
}

namespace {

// whether what the drive works out, and the ammeters of the cab show, are numbers
bool finite(physics::Vehicle const &Cab) {
	auto const &state{Cab.inductionMotor.state};
	auto const all{[](std::initializer_list<double> const Values) { return std::ranges::all_of(Values, [](double const Value) { return std::isfinite(Value); }); }};
	return all({Cab.ShowCurrent(0), Cab.ShowCurrent(1), Cab.ShowCurrent(2), Cab.ShowCurrent(3), Cab.Ft(), Cab.Itot, Cab.Im, Cab.Vadd, Cab.V(), state.slipShare, state.force, state.maxForce, state.lineCurrent, state.voltage, state.fieldCurrent,
	            state.electricalPower, state.mechanicalPower});
}

// in how many of the steps something wasn't a number, the speed held [km/h] under the wire [V]
int steps_not_finite(vehicle &Locomotive, double const Speed, double const Voltage, int const Steps) {
	auto &cab{Locomotive.physics()};
	auto wrong{0};
	for (auto step = 0; step < Steps; ++step) {
		cab.SetSpeedForTest(Speed);
		Locomotive.step(wire(Voltage));
		wrong += finite(cab) ? 0 : 1;
	}
	return wrong;
}

} // namespace

TEST_CASE("br189: the drive and its ammeters stay numbers, with none of the energy to the resistors and with no voltage") {
	for (auto const voltage : {3000.0, 15000.0, 25000.0, 1500.0}) {
		CAPTURE(voltage);
		vehicle locomotive{br189(), 0.0, "test", 1};
		prepare(locomotive, voltage);
		auto &cab{locomotive.physics()};
		auto wrong{steps_not_finite(locomotive, 0.0, voltage, 1500)};
		CHECK(cab.Vadd == 0.0);
		CHECK(cab.ShowCurrent(1) == 0.0);
		full_power(cab);
		wrong += steps_not_finite(locomotive, 60.0, voltage, 1000);
		for (auto notch = 0; notch < 60; ++notch) {
			if (false == cab.DecMainCtrl(1)) {
				break;
			}
		}
		cab.BrakeLevelSet(cab.brakes.driverValve->GetPos(bh_FB));
		wrong += steps_not_finite(locomotive, 60.0, voltage, 1500);
		CHECK(cab.Ft() < -100000.0);
		wrong += steps_not_finite(locomotive, 60.0, 0.0, 500);
		wrong += steps_not_finite(locomotive, 60.0, voltage, 500);
		CHECK(wrong == 0);
	}
}

TEST_CASE("br189: the running resistance by the square of the speed is that of the BR 285 (Z-09 of the file)") {
	vehicle locomotive{br189(), 0.0, "test", 1};
	auto const resistance{[&locomotive](double const Speed) {
		locomotive->SetSpeedForTest(Speed);
		locomotive.step(wire(0.0));
		locomotive->SetSpeedForTest(Speed);
		return locomotive->FrictionForce() / 1000.0; // [kN]
	}};
	CHECK((resistance(140.0) - resistance(40.0)) / (140.0 * 140.0 - 40.0 * 40.0) == doctest::Approx(3.842e-4).epsilon(0.005));
}

TEST_CASE("electrodynamic brake levels: the most force with the logarithmic setting too") {
	for (auto const *curve : {"No", "Yes"}) {
		CAPTURE(curve);
		vehicle locomotive{definition::fiz("e6act_v2/e6acta").set("Engine", "eimclf", curve).set("EimEDLevel", "P", 120), 0.0, "test", 1};
		prepare(locomotive, 3000.0);
		auto &cab{locomotive.physics()};
		cab.BrakeDelaySwitch(bdelay_P);
		cab.BrakeLevelSet(cab.brakes.driverValve->GetPos(bh_FB));
		CHECK(-hold(locomotive, 60.0, 3000.0, 30.0) == doctest::Approx(120.0).epsilon(0.02));
	}
}

TEST_CASE("br189: its weight is that of its 87 t, the rotating masses being inertia alone") {
	vehicle locomotive{br189(), 0.0, "test", 1};
	locomotive.step(wire(3000.0));
	CHECK(locomotive->TotalMassxg == doctest::Approx(87000.0 * 9.81).epsilon(0.001));
	CHECK(locomotive->TotalMass() == doctest::Approx(95600.0));
}

TEST_CASE("br189: the fans of the resistors run while the resistors take the energy") {
	for (auto const &[voltage, run] : {std::pair{3300.0, false}, std::pair{3950.0, true}}) {
		CAPTURE(voltage);
		vehicle locomotive{br189(), 0.0, "test", 1};
		prepare(locomotive, 3000.0);
		locomotive->BrakeLevelSet(locomotive->brakes.driverValve->GetPos(bh_FB));
		CHECK(hold(locomotive, 80.0, voltage) < -50.0);
		CHECK(locomotive->brakes.electrodynamic.resistorFansRunning == run);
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
