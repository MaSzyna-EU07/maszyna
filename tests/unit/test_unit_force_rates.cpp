#include "stdafx.h"
#include "doctest.h"
#include "consist.h"
#include "drive.h"

#include "physics/brakes.h"
#include "physics/consistbraking.h"

#include <algorithm>
#include <cmath>
#include <string>
#include <utility>
#include <vector>

// how fast the force of the motors and the pressure of the electropneumatic brake follow what is asked of them in a unit
// driven by induction motors: ForceRiseTime, ForceFallTime, LocBrakeFillSpeed, LocBrakeReleaseSpeed and MED_EPVC_Time of the
// .fiz, and the holding brake against the brake handle and the controller

using test::definition;

namespace {

constexpr double step_time{0.01}; // [s]

using keys = std::vector<std::pair<char const *, double>>;

// a trailer with a cab of the EN57AKL and a motor car made of it, as the repository has no motor car of that family
struct emu {
	explicit emu(keys const &Engine = {}, keys const &Blending = {}, bool const DelayEachBraking = false) {
		auto trailer{definition::fiz("en57akl_v1/akl_ra")};
		trailer.set("Cntrl", "SBD", 0.11).remove("SpringBrake");
		for (auto const &[key, value] : Blending) {
			trailer.set("Blending", key, value);
		}
		if (DelayEachBraking) {
			trailer.set("Blending", "MED_DelayEachBraking", "Yes");
		}
		auto motor{trailer};
		motor.set("Param", "PWR", 1000).set("Wheels", "Axle", "Bo'Bo'").set("Engine", "F0", 118).set("Engine", "Pmax", 1400).set("Engine", "Fh", 68).set("Engine", "InvNo", 2);
		motor.set("Power", "EnginePower", "CurrentCollector").set("Power", "CollectorsNo", 2).set("Power", "MaxVoltage", 4500).set("Power", "MinV", 2000).set("Power", "MaxCurrent", 1200).set("Power", "MinH", 0.38).set("Power", "MaxH", 2.4).set("Power", "CSW", 1.4);
		motor.remove("Cntrl", "BrakeHandle").remove("Cntrl", "BatteryStart").set("Cntrl", "BCPN", 2).set("Cntrl", "ConverterStart", "Automatic").set("Cntrl", "ConverterStartDelay", 10).set("Cntrl", "AutoRelay", "Yes").set("Cntrl", "IniCDelay", 0.1).set("Cntrl", "DynamicBrake", "Passive").set("Brake", "CompressorSpeed", 0).remove("Brake", "CompressorPower");
		motor.set("Circuit", "ImaxHi", 500);
		motor.set("BuffCoupl1", "AllowedFlag", "-119").set("BuffCoupl1", "PowerFlag", "1792");
		for (auto const &[key, value] : Engine) {
			motor.set("Engine", key, value);
		}
		unit.add(trailer, 1);
		unit.add(motor);
		for (std::size_t index = 0; index < unit.size(); ++index) {
			unit[index].hold_main_reservoir(7.0);
			cars.emplace_back(&unit[index].physics());
		}
		ready = test::start_up({cab(), motorcar(), motorcar(), [this](double const Seconds, test::track const &Track) { unit.run(Seconds, Track); }}, line);
		test::release_brakes(cab());
		cab().SetBrakeOperatingMode(bom_MED);
		step(10.0);
	}
	physics::Vehicle &cab() { return unit[0].physics(); }
	physics::Vehicle &motorcar() { return unit[1].physics(); }
	void step(double const Seconds) {
		for (auto count{std::lround(Seconds / step_time)}; count > 0; --count) {
			if (cab().SecuritySystem.is_blinking()) {
				cab().SecuritySystemReset();
			}
			unit.step(line, step_time);
			blending.Update(cab(), cars, {}, step_time);
		}
	}
	// runs at the speed held, as on a test stand
	void hold(double const Velocity, double const Seconds) {
		for (auto count{std::lround(Seconds / step_time)}; count > 0; --count) {
			for (auto *car : cars) {
				car->SetSpeedForTest(Velocity);
			}
			step(step_time);
		}
	}
	void power(int const Position) { cab().SetMainCtrlPos(Position); }
	void brake(double const Position) { cab().BrakeLevelSet(Position); }
	double share() { return motorcar().inductionMotor.forceShare; }
	double pressure() { return cab().brakes.cylinderPressure; }
	// the time until the share of the force gets to the value, at the speed held
	double time_to(double const Share, double const Velocity) {
		auto const from{share()};
		auto time{0.0};
		while (time < 20.0 && (from < Share ? share() < Share : share() > Share)) {
			hold(Velocity, step_time);
			time += step_time;
		}
		return time;
	}

	test::consist unit;
	test::track line{0.3, 0.0, 3300.0};
	std::vector<physics::Vehicle *> cars;
	physics::ConsistBrakeBlending blending;
	bool ready{false};
};

// how long the force takes, from a stand on the test bench at 30 km/h
struct force_times {
	explicit force_times(keys const &Engine) {
		emu unit{Engine};
		REQUIRE(unit.ready);
		unit.hold(30.0, 1.0);
		unit.power(unit.cab().MainCtrlPosNo);
		rise = unit.time_to(0.95, 30.0);
		unit.hold(30.0, 3.0);
		unit.power(0);
		fall = unit.time_to(0.05, 30.0);
		unit.hold(30.0, 3.0);
		unit.brake(8.0);
		unit.hold(30.0, 5.0);
		REQUIRE(unit.share() < -0.5);
		unit.brake(0.0);
		release = unit.time_to(-0.05, 30.0);
	}
	double rise{0.0};
	double fall{0.0};
	double release{0.0}; // of the electrodynamic brake
};

// the pressure an FD1 valve takes the cylinders to
double valve_time(TFD1 &Valve, double const Position, double const Pressure) {
	auto time{0.0};
	auto const filling{Valve.GetCP() < Pressure};
	while (time < 60.0 && (filling ? Valve.GetCP() < Pressure : Valve.GetCP() > Pressure)) {
		Valve.GetPF(Position, 5.0, 8.0, step_time, 0.0);
		time += step_time;
	}
	return time;
}

TFD1 const &valve_of(test::vehicle &Vehicle) {
	auto const *valve{dynamic_cast<TFD1 const *>(Vehicle->brakes.independentValve.get())};
	REQUIRE(valve != nullptr);
	return *valve;
}

} // namespace

TEST_CASE("force times: without the keys the force follows the demand in a second, as before") {
	force_times const plain{{}};
	CHECK(plain.rise == doctest::Approx(0.95 / 0.96).epsilon(0.03));
	CHECK(plain.fall == doctest::Approx(0.95 / 0.96).epsilon(0.03));
}

TEST_CASE("force times: ForceRiseTime and ForceFallTime set the driving alone") {
	force_times const plain{{}};
	force_times const slow{{{"ForceRiseTime", 3.0}, {"ForceFallTime", 2.0}}};
	CHECK(slow.rise == doctest::Approx(0.95 * 3.0).epsilon(0.03));
	CHECK(slow.fall == doctest::Approx(0.95 * 2.0).epsilon(0.03));
	// the electrodynamic brake lets go as fast as without them
	CHECK(slow.release == doctest::Approx(plain.release));
}

TEST_CASE("force times: a share of the electrodynamic brake has the built-in rate whichever way it goes") {
	InductionMotorTraction traction;
	traction.riseTime = 3.0;
	traction.fallTime = 2.0;
	CHECK(traction.ChangeTime(0.0, 1.0) == 3.0);
	CHECK(traction.ChangeTime(1.0, 0.0) == 2.0);
	CHECK(traction.ChangeTime(-0.5, 0.0) == 0.0);
	CHECK(traction.ChangeTime(-0.5, 1.0) == 0.0);
}

TEST_CASE("force times: a short time takes the force to the demand and no further") {
	for (auto const time : {0.1, 0.25}) {
		CAPTURE(time);
		emu unit{{{"ForceRiseTime", time}, {"ForceFallTime", time}}};
		REQUIRE(unit.ready);
		unit.hold(30.0, 1.0);
		for (auto const demand : {1.0, 0.0}) {
			CAPTURE(demand);
			unit.power(demand > 0.0 ? unit.cab().MainCtrlPosNo : 0);
			unit.hold(30.0, 1.0);
			CHECK(unit.share() == doctest::Approx(demand));
			// and stays there
			auto const reached{unit.share()};
			auto swing{0.0};
			for (auto count{0}; count < 100; ++count) {
				unit.hold(30.0, step_time);
				swing = std::max(swing, std::abs(unit.share() - reached));
			}
			CHECK(swing == 0.0);
		}
	}
}

TEST_CASE("FD1 valve: an EMU has it 3.5 times as fast as the others, unless the .fiz says otherwise") {
	auto const car{definition::fiz("en57akl_v1/akl_ra")};
	test::vehicle plain{car};
	CHECK(valve_of(plain).Speed == 3.5);
	CHECK(valve_of(plain).ReleaseSpeed < 0.0);
	test::vehicle dmu{definition{car}.set("Param", "Type", "dmu")};
	CHECK(valve_of(dmu).Speed == 1.0);
	test::vehicle slow{definition{car}.set("Cntrl", "LocBrakeFillSpeed", 0.65).set("Cntrl", "LocBrakeReleaseSpeed", 0.55)};
	CHECK(valve_of(slow).Speed == doctest::Approx(0.65));
	CHECK(valve_of(slow).ReleaseSpeed == doctest::Approx(0.55));
}

TEST_CASE("FD1 valve: the release speed leaves the filling alone") {
	TFD1 plain;
	plain.Init(3.8);
	TFD1 slow;
	slow.Init(3.8);
	slow.SetReleaseSpeed(0.5);
	CHECK(valve_time(slow, 0.6, 2.0) == valve_time(plain, 0.6, 2.0));
	CHECK(valve_time(slow, 0.0, 0.5) == doctest::Approx(2.0 * valve_time(plain, 0.0, 0.5)).epsilon(0.02));
}

// the EP brake corrected by the speed has less pressure at a low speed, where its blocks grip better; with the correction over, the
// pressure is that of the reference speed
TEST_CASE("MED_EPVC_Time: 0 keeps the correction while the ED brake works and ends it with the ED brake") {
	emu corrected{{}, {{"MED_EPVC_Time", -1.0}}};
	emu ended{{}, {{"MED_EPVC_Time", 0.0}}};
	emu plain;
	REQUIRE(corrected.ready);
	REQUIRE(ended.ready);
	REQUIRE(plain.ready);
	for (auto *unit : {&corrected, &ended, &plain}) {
		unit->hold(30.0, 1.0);
		unit->brake(8.0);
		unit->hold(30.0, 6.0);
	}
	CHECK(ended.pressure() == doctest::Approx(corrected.pressure()));
	CHECK(plain.pressure() == doctest::Approx(corrected.pressure()));
	// the ED brake is out under its Vh0
	for (auto *unit : {&corrected, &ended, &plain}) {
		unit->hold(2.0, 4.0);
	}
	CHECK(ended.pressure() > corrected.pressure() + 0.5);
	CHECK(plain.pressure() == doctest::Approx(corrected.pressure())); // the 7 s of it aren't over
	for (auto *unit : {&corrected, &ended, &plain}) {
		unit->hold(2.0, 8.0);
	}
	CHECK(plain.pressure() == doctest::Approx(ended.pressure()).epsilon(0.02));
	CHECK(ended.pressure() > corrected.pressure() + 0.5);
}

TEST_CASE("holding brake of a unit: the brake handle goes before the controller") {
	emu unit{{{"ForceRiseTime", 3.0}}};
	REQUIRE(unit.ready);
	unit.brake(1.0);
	unit.step(10.0);
	unit.power(unit.cab().MainCtrlPosNo);
	unit.step(10.0);
	CHECK(unit.share() <= 0.0);
	CHECK(unit.cab().Vel == doctest::Approx(0.0));
	CHECK(unit.pressure() > 0.3);
	// the handle back, the power still asked for
	unit.brake(0.0);
	unit.step(1.5);
	CHECK(unit.share() > 0.2);
	unit.step(6.0);
	CHECK(unit.pressure() < 0.2);
	CHECK(unit.cab().Vel > 1.0);
}

TEST_CASE("holding brake of a unit: the least power lets it go at once, the force growing against it") {
	emu unit{{{"ForceRiseTime", 3.0}}};
	REQUIRE(unit.ready);
	unit.brake(4.0);
	unit.step(8.0);
	unit.brake(0.0);
	unit.step(15.0);
	auto const held{unit.pressure()};
	REQUIRE(held > 0.3); // it holds by itself
	REQUIRE(unit.share() == doctest::Approx(0.0));
	unit.power(1);
	unit.step(0.3);
	CHECK(unit.cab().EimicReal() > 0.0);
	CHECK(unit.pressure() < held);
	CHECK(unit.pressure() > 0.1);
	CHECK(unit.share() > 0.0);
	unit.step(8.0);
	CHECK(unit.pressure() < 0.15);
}

// how long after the brake handle the ED brake of a unit comes in: at the first braking after loading, and at one after the unit
// has coasted since the braking before
struct ed_delays {
	explicit ed_delays(keys const &Blending, bool const EachBraking = false) {
		emu unit{{}, Blending, EachBraking};
		REQUIRE(unit.ready);
		unit.hold(60.0, 2.0);
		first = braking(unit);
		unit.brake(0.0);
		unit.hold(60.0, 60.0);
		coasted = braking(unit);
	}
	static double braking(emu &Unit) {
		Unit.brake(8.0);
		return Unit.time_to(-0.3, 60.0);
	}
	double first{0.0};
	double coasted{0.0};
};

TEST_CASE("MED_DelayEachBraking: the delay of the ED brake before every braking, without the key only after a spell of traction") {
	ed_delays const none{{}};
	ed_delays const before{{{"MED_FirstDelayED", 2.0}}};
	ed_delays const each{{{"MED_FirstDelayED", 2.0}}, true};
	CHECK(before.first == doctest::Approx(none.first).epsilon(0.1));
	CHECK(before.coasted == doctest::Approx(none.coasted).epsilon(0.1));
	CHECK(each.first == doctest::Approx(none.first + 2.0).epsilon(0.1));
	CHECK(each.coasted == doctest::Approx(none.coasted + 2.0).epsilon(0.1));
}
