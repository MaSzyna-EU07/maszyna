#include "stdafx.h"
#include "doctest.h"
#include "dieselelectric.h"
#include "heldlocomotive.h"
#include "scratch.h"

#include <algorithm>
#include <filesystem>

// the E6ACT and the E6MST as docs/dragon/ proposes them for the SVN, read by the parser of the game and driven against the
// characteristics of their manuals: D1 of the E6ACT, D2 of the E6MST (docs/dragon-physics.md)

using test::definition;
using test::FizChanged;
using test::HeldLocomotive;
using test::scratch_folder;

namespace {

constexpr char const *e6act{"docs/dragon/e6act.fiz"};
constexpr char const *e6mst{"docs/dragon/e6mst.fiz"};

struct point {
	double at;
	double value;
};

// the force at full power at the speed [kN]
double traction(HeldLocomotive &Rig, double const Speed, double const Voltage = test::catenary_3kv) {
	Rig.full_power();
	Rig.hold(Speed, 15.0, Voltage);
	return Rig.force();
}

double braking(HeldLocomotive &Rig, double const Speed) {
	Rig.lever(1.0);
	Rig.hold(Speed, 8.0);
	return -Rig.force();
}

} // namespace

TEST_CASE("Dragon: the tractive effort of the E6ACT") {
	HeldLocomotive rig{definition::source(e6act)};
	// D1 p. 10, read off
	for (auto const &[speed, force] : {point{5, 366.20}, point{20, 343.31}, point{40, 312.89}, point{60, 282.45}, point{80, 220.15}, point{100, 176.03}, point{120, 146.78}}) {
		CAPTURE(speed);
		CHECK(traction(rig, speed) == doctest::Approx(force).epsilon(0.01));
	}
}

TEST_CASE("Dragon: the tractive effort of the E6MST") {
	HeldLocomotive rig{definition::source(e6mst)};
	// D2 p. 33, read off: the short-time curve, which ends at 48 km/h, and the continuous one from 60 km/h up
	for (auto const &[speed, force] : {point{5, 406.01}, point{20, 393.09}, point{40, 376.99}, point{60, 288.04}, point{80, 215.75}, point{100, 170.46}, point{120, 138.45}}) {
		CAPTURE(speed);
		CHECK(traction(rig, speed) == doctest::Approx(force).epsilon(0.01));
	}
}

TEST_CASE("Dragon: the electrodynamic brake of the E6MST, with all its inverters and with half") {
	HeldLocomotive rig{definition::source(e6mst)};
	// D2 p. 34, read off from 70 km/h up; under it the 150 kN of the text (p. 210), the curve has 154.6 kN there. half the drive
	// gives half of it
	for (auto const &[speed, force] : {point{20, 150.0}, point{60, 150.0}, point{70, 147.48}, point{80, 139.66}, point{90, 132.34}, point{100, 124.76}, point{110, 117.54}, point{120, 110.32}}) {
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

TEST_CASE("Dragon: the limit brings the whole braking of the E6MST down to that of the air") {
	// D2 p. 190: 102 kN instead of 150 kN. the train brake, blended: the motors, the cylinders and the sum of the two
	HeldLocomotive rig{definition::source(e6mst)};
	auto &cab{rig.cab()};
	rig.press(2);
	cab.BrakeLevelSet(cab.brakes.driverValve->GetPos(bh_FB));
	for (auto const speed : {40.0, 60.0, 90.0}) {
		CAPTURE(speed);
		rig.hold(speed, 40.0);
		CHECK(-rig.force() == doctest::Approx(102.0).epsilon(0.01));
		CHECK(cab.brakes.cylinderPressure < 0.1);
	}
	// half of the inverters: their 75 kN, and the air makes it up to about as much
	rig.keep_inverters(3);
	rig.hold(60.0, 40.0);
	CHECK(-rig.force() == doctest::Approx(75.0).epsilon(0.01));
	// 102 kN at 2.9 bar
	auto const air{102.0 * cab.brakes.cylinderPressure / 2.9};
	MESSAGE("half of the inverters with the limit: ", -rig.force(), " kN of the motors, ", cab.brakes.cylinderPressure, " bar");
	CHECK(-rig.force() + air == doctest::Approx(102.0).epsilon(0.1));
	// switched off, the whole 150 kN again
	rig.keep_inverters(6);
	rig.press(2);
	rig.hold(60.0, 40.0);
	CHECK(-rig.force() == doctest::Approx(150.0).epsilon(0.01));
	CHECK(cab.brakes.cylinderPressure < 0.1);
}

TEST_CASE("Dragon: the limit of the E6MST leaves a braking under it as it is, with inverters out too") {
	// the pipe let down to about 4.2 bar and held: less than 102 kN asked for
	auto const partial{[](int const Inverters, bool const Limit) {
		test::reseed_random();
		HeldLocomotive rig{definition::source(e6mst)};
		auto &cab{rig.cab()};
		// the overcharge of the first release first
		rig.hold(40.0, 120.0);
		rig.keep_inverters(Inverters);
		if (Limit) {
			rig.press(2);
		}
		cab.BrakeLevelSet(cab.brakes.driverValve->GetPos(bh_FB));
		for (int step = 0; step < 1000 && cab.brakePipe.Pressure() > 4.3; ++step) {
			rig.hold(40.0, test::heldStep);
		}
		cab.BrakeLevelSet(cab.brakes.driverValve->GetPos(bh_MB));
		rig.hold(40.0, 40.0);
		return std::pair{-rig.force(), cab.brakes.cylinderPressure};
	}};
	for (auto const inverters : {6, 3}) {
		CAPTURE(inverters);
		auto const [plainforce, plaincylinders]{partial(inverters, false)};
		auto const [force, cylinders]{partial(inverters, true)};
		MESSAGE(inverters, " inverters: ", plainforce, " kN and ", plaincylinders, " bar");
		REQUIRE(plainforce > 20.0);
		REQUIRE(plainforce < 100.0);
		CHECK(force == doctest::Approx(plainforce).epsilon(0.001));
		CHECK(cylinders == doctest::Approx(plaincylinders).epsilon(0.001));
		CHECK((plaincylinders > 0.3) == (inverters == 3));
	}
}

namespace {

// the least and the most force of a pull [kN]
struct pull_range {
	double least{1.0e9};
	double most{0.0};
};

// a minute at full power at the speed: the force of its last quarter. the voltage at the pantograph falls with the current of the step
// before, as TTractionPowerSource::CurrentGet() has it
pull_range pull(HeldLocomotive &Rig, double const Speed, double const Resistance) {
	auto &cab{Rig.cab()};
	pull_range range;
	auto voltage{3300.0};
	for (int step = 0; step < 6000; ++step) {
		// the driver notches up in ten seconds or so
		if (step < 1500 && step % 25 == 0) {
			cab.IncMainCtrl(1);
		}
		Rig.hold(Speed, test::heldStep, voltage);
		voltage = 3300.0 / (1.0 + Resistance * cab.CatenaryCurrent() / voltage);
		if (step > 4500) {
			range.least = std::min(range.least, Rig.force());
			range.most = std::max(range.most, Rig.force());
		}
	}
	return range;
}

} // namespace

TEST_CASE("Dragon: the E6MST pulls steadily far from the substation") {
	for (auto const resistance : {0.4, 0.6, 0.8, 1.0}) {
		for (auto const speed : {60.0, 90.0}) {
			CAPTURE(resistance);
			CAPTURE(speed);
			HeldLocomotive rig{definition::source(e6mst)};
			rig.hold(speed, 5.0);
			auto const [least, most]{pull(rig, speed, resistance)};
			CHECK(rig.cab().lineBreaker.IsClosed());
			CHECK(least > 50.0);
			CHECK(most - least < 0.02 * most);
		}
	}
}

TEST_CASE("Dragon: the spring brake holds both on 45 per mille") {
	// D1 p. 47; for the E6MST assumed the same
	for (auto const *text : {e6act, e6mst}) {
		HeldLocomotive rig{definition::source(text)};
		auto &cab{rig.cab()};
		REQUIRE(cab.SpringBrakeActivate(true));
		rig.hold(0.0, 60.0);
		REQUIRE(cab.brakes.cylinderPressure < 0.1);
		rig.roll(0.045, 60.0);
		CHECK(cab.Vel < 0.01);
		// and the force isn't far over: it slides a third steeper
		rig.roll(0.06, 60.0);
		CHECK(cab.Vel > 1.0);
	}
}

TEST_CASE("Dragon: a short release doesn't weaken the next braking of the E6MST") {
	HeldLocomotive rig{definition::source(e6mst)};
	auto &cab{rig.cab()};
	rig.keep_inverters(0);
	rig.hold(40.0, 120.0);
	for (int again = 0; again < 3; ++again) {
		cab.BrakeLevelSet(cab.brakes.driverValve->GetPos(bh_FB));
		rig.hold(40.0, 40.0);
		CHECK(cab.brakePipe.Pressure() == doctest::Approx(3.4).epsilon(0.005));
		CHECK(cab.brakes.cylinderPressure == doctest::Approx(2.9).epsilon(0.02));
		cab.BrakeLevelSet(cab.brakes.driverValve->GetPos(bh_RP));
		rig.hold(40.0, 3.0);
	}
}

TEST_CASE("Dragon: the electrodynamic brake of the E6ACT") {
	HeldLocomotive rig{definition::source(e6act)};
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
	HeldLocomotive rig{definition::source(e6mst)};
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
		HeldLocomotive rig{definition::source(path)};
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
	HeldLocomotive rig{definition::source(e6mst)};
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
	rig.hold(0.0, 30.0, test::catenary_3kv, [&cab, &time, &from, &to, &highest] {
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
	HeldLocomotive rig{definition::source(e6mst)};
	auto &cab{rig.cab()};
	auto const start{[&cab, &rig](double const Pressure) {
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

TEST_CASE("Dragon: a braking by the vigilance device empties the brake pipe, and holds off the drive of the E6MST until it's filled") {
	for (auto const &[text, locks] : {std::pair{e6act, false}, std::pair{e6mst, true}}) {
		CAPTURE(text);
		HeldLocomotive rig{definition::source(text)};
		auto &cab{rig.cab()};
		// the handle stays in the running position: the pipe isn't fed while it empties (D1 p. 46, D2 p. 377)
		cab.SetRadioStopFlag(true);
		rig.hold(40.0, 20.0);
		CHECK(cab.brakePipe.Pressure() < 0.1);
		CHECK(rig.force() == doctest::Approx(0.0));
		// the cause gone, the handle at hold: nothing fills the pipe, and the E6MST is locked until the running position has it at
		// 4.5 bar (D2 p. 379, 382); D1 says nothing of that
		cab.SetRadioStopFlag(false);
		cab.BrakeLevelSet(cab.brakes.driverValve->GetPos(bh_MB));
		rig.hold(0.0, 20.0);
		CHECK(cab.brakePipe.Pressure() < 0.1);
		CHECK(cab.brakes.pipeLock.locked == locks);
		cab.BrakeLevelSet(cab.brakes.driverValve->GetPos(bh_RP));
		for (int step = 0; step < 6000 && cab.brakePipe.Pressure() < 4.4; ++step) {
			CHECK(cab.brakes.pipeLock.locked == locks);
			rig.hold(0.0, test::heldStep);
		}
		rig.hold(0.0, 30.0);
		CHECK_FALSE(cab.brakes.pipeLock.locked);
		CHECK(cab.brakePipe.Pressure() > 4.9);
	}
}

TEST_CASE("Dragon: the current the AI sands from is over that of the full force") {
	// Circuit ImaxHi: the AI sands over 3/4 of it, so with the wheels gripping it doesn't (vehicle/ai/situation.cpp)
	for (auto const *text : {e6act, e6mst}) {
		CAPTURE(text);
		HeldLocomotive rig{definition::source(text)};
		rig.full_power();
		auto most{0.0};
		for (auto const speed : {0.0, 5.0, 45.0, 60.0, 120.0}) {
			rig.hold(speed, 8.0);
			most = std::max(most, std::abs(rig.cab().Im));
		}
		rig.lever(1.0);
		for (auto const speed : {20.0, 60.0, 120.0}) {
			rig.hold(speed, 8.0);
			most = std::max(most, std::abs(rig.cab().Im));
		}
		MESSAGE("the most current: ", most, " A");
		CHECK(rig.cab().ImaxHi() > 0);
		CHECK(most < 0.75 * rig.cab().ImaxHi());
	}
}

TEST_CASE("Dragon: the lever of the electrodynamic brake as the game blends it") {
	// the game asks for the lever's share of the full service braking, about 102 kN, and the air gives what the motors don't
	for (auto const *path : {e6act, e6mst}) {
		CAPTURE(path);
		HeldLocomotive rig{definition::source(path)};
		rig.blended = true;
		auto const &cylinders{rig.cab().brakes.cylinderPressure};
		auto const brake{[&rig](int const Inverters) {
			rig.keep_inverters(Inverters);
			rig.lever(1.0);
			rig.hold(60.0, 40.0);
			return -rig.force();
		}};
		CHECK(brake(6) == doctest::Approx(150.0).epsilon(0.01));
		CHECK(cylinders < 0.1);
		CHECK(brake(3) == doctest::Approx(75.0).epsilon(0.01));
		MESSAGE("half of the inverters: ", cylinders, " bar");
		CHECK(75.0 + 102.0 * cylinders / 2.9 == doctest::Approx(102.0).epsilon(0.1));
		CHECK(brake(0) == doctest::Approx(0.0));
		CHECK(cylinders == doctest::Approx(2.9).epsilon(0.03));
		// the limit, which only the E6MST has: the air adds nothing to the 102 kN
		rig.press(2);
		CHECK(brake(6) == doctest::Approx(path == e6mst ? 102.0 : 150.0).epsilon(0.01));
		CHECK(cylinders < 0.1);
		// under Vh0 the lever asks for nothing, of the air neither
		rig.hold(3.0, 20.0);
		CHECK(rig.force() == doctest::Approx(0.0));
		CHECK(cylinders < 0.1);
		rig.lever(0.0);
		rig.hold(60.0, 20.0);
		CHECK(rig.force() == doctest::Approx(0.0));
		CHECK(cylinders < 0.1);
	}
}

TEST_CASE("Dragon: the train brake and an emergency braking are the same with the blending of the game") {
	auto const braked{[](char const *Path, int const Inverters, bool const Limit, int const Position, bool const Blended) {
		test::reseed_random();
		HeldLocomotive rig{definition::source(Path)};
		rig.blended = Blended;
		auto &cab{rig.cab()};
		rig.hold(60.0, 120.0);
		rig.keep_inverters(Inverters);
		if (Limit) {
			rig.press(2);
		}
		cab.BrakeLevelSet(cab.brakes.driverValve->GetPos(Position));
		rig.hold(60.0, 40.0);
		return std::pair{-rig.force(), cab.brakes.cylinderPressure};
	}};
	for (auto const *path : {e6act, e6mst}) {
		for (auto const inverters : {6, 3}) {
			for (auto const &[limit, position] : {std::pair{false, bh_FB}, std::pair{false, bh_EB}, std::pair{true, bh_FB}, std::pair{true, bh_EB}}) {
				CAPTURE(path);
				CAPTURE(inverters);
				CAPTURE(limit);
				CAPTURE(position);
				auto const [force, cylinders]{braked(path, inverters, limit, position, false)};
				auto const [blendedforce, blendedcylinders]{braked(path, inverters, limit, position, true)};
				CHECK(blendedforce == doctest::Approx(force).epsilon(0.001));
				CHECK(blendedcylinders == doctest::Approx(cylinders).epsilon(0.001));
				// an emergency braking by the air alone
				CHECK((blendedforce < 1.0) == (position == bh_EB));
			}
		}
	}
}

TEST_CASE("Dragon: the AI brakes a light engine with the independent brake, by the air") {
	// the braking after 20 s with the independent brake set to Share
	auto const braked{[](definition const &Definition, bool const Ai, double const Share) {
		HeldLocomotive rig{Definition};
		rig.blended = true;
		rig.aiDriving = Ai;
		auto &cab{rig.cab()};
		cab.brakes.SetIndependentPosition(Share);
		rig.hold(40.0, 20.0);
		auto const braking{std::pair{-rig.force(), cab.brakes.cylinderPressure}};
		cab.brakes.SetIndependentPosition(0.0);
		rig.hold(40.0, 30.0);
		CHECK(cab.brakes.cylinderPressure < 0.1);
		return braking;
	}};
	for (auto const *path : {e6act, e6mst}) {
		CAPTURE(path);
		auto const dragon{definition::source(path)};
		auto const [halfforce, half]{braked(dragon, true, 0.5)};
		auto const [fullforce, full]{braked(dragon, true, 1.0)};
		MESSAGE("the AI's half: ", half, " bar, full: ", full, " bar");
		CHECK(halfforce == doctest::Approx(0.0));
		CHECK(fullforce == doctest::Approx(0.0));
		CHECK(half > 0.5);
		CHECK(half < 0.7 * full);
		CHECK(full > 2.0);
		// the driver's handle has three positions: the middle one holds what there is, nothing here
		CHECK(braked(dragon, false, 0.5).second < 0.1);
		CHECK(braked(dragon, false, 1.0).second == doctest::Approx(full).epsilon(0.1));
		// without a lever for the motors the AI's handle asks them, as in every vehicle before
		scratch_folder const folder{"dragon_joint_brake"};
		auto const joint{definition::source(FizChanged(folder, path, "joint.fiz", {{"SplitEDPneumaticBrake=Yes", "SplitEDPneumaticBrake=No"}}))};
		auto const [jointforce, jointcylinders]{braked(joint, true, 0.5)};
		CHECK(jointforce > 20.0);
		CHECK(jointcylinders < 0.1);
	}
}
