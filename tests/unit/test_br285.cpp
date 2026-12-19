#include "stdafx.h"

#include <algorithm>
#include <array>
#include <cstddef>
#include <cmath>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "doctest.h"
#include "dieselelectric.h"
#include "drive.h"
#include "logcapture.h"
#include "physics/components/br285/maincircuit.h"
#include "scratch.h"
#include "utilities/Globals.h"

// the BR 285 (Bombardier TRAXX F140 DE) as this branch proposes it: docs/br285_v1/br285.fiz itself, read by the parser
// of the game, with the main circuit of its own parts (physics/components/br285/maincircuit.h), against the maker's
// papers and the physics model built from them (Python), whose numbers the tests name

using test::definition;
using test::vehicle;

namespace {

constexpr char const *br285_fiz{"docs/br285_v1/br285.fiz"};

// the envelope of the tractive effort at the rims, identified from the maker's charts: the force from rest [kN], its
// slope [kN per km/h], the power [kW]
constexpr double startingForce{300.09};
constexpr double forceSlope{-1.0534};
constexpr double wheelPower{2042.8};

double envelope(double const Speed) {
	return std::min(startingForce + forceSlope * Speed, wheelPower * 3.6 / Speed);
}

// what the log has of every vehicle read
constexpr std::array<std::string_view, 6> usualLines{"-----", "init default physic values for", "CERROR: 0, SUCCES: 1", "check locomotive parameters...", "XBT WKE", "Braked"};

// the 2335 kW at the shaft and the 1773 rpm of the reference model at full power have 2.4 kW of the hydrostatic drive of
// the cooling fan, which the second circuit of the cooling (49.8 deg C, over the 48 deg C its fan begins at) asks for,
// and which is 1 rpm on the load line. the cooling here has no second circuit yet and its fan stands, so the two bounds
// are under those of the plan by this much: the test of the full load requires the fan to stand, and fails as soon as
// it turns. the step which gives the cooling its second circuit then takes these two away and asserts 2335 kW and 1773 rpm
constexpr double idleFanPower{2.4};
constexpr double idleFanRpm{1.0};

// the reference model with the speed held and the controller at full effort for 40 s in air of 20 degrees: the
// revolutions of the engine [rpm] and what the traction converters take from the DC link [A]
struct settled {
	double speed; // [km/h]
	double rpm;
	double tractionCurrent;
};
constexpr std::array<settled, 14> fullEffort{{
    {0.5, 693.30, 32.54},
    {5.0, 984.34, 320.26},
    {10.0, 1206.66, 629.08},
    {15.0, 1386.12, 926.45},
    {20.0, 1558.81, 1095.87},
    {25.0, 1725.00, 1214.50},
    {27.0, 1778.09, 1262.69},
    {30.0, 1778.11, 1266.07},
    {40.0, 1778.11, 1266.07},
    {60.0, 1778.11, 1266.07},
    {80.0, 1773.02, 1269.70},
    {100.0, 1773.02, 1269.70},
    {120.0, 1773.02, 1269.70},
    {140.0, 1773.02, 1269.70},
}};

// the air of the reference model's runs, put back afterwards
struct air_temperature {
	float const saved{Global.AirTemperature};
	explicit air_temperature(float const Value) { Global.AirTemperature = Value; }
	~air_temperature() { Global.AirTemperature = saved; }
	air_temperature(air_temperature const &) = delete;
	air_temperature &operator=(air_temperature const &) = delete;
};

// the BR 285's circuit of the vehicle
physics::br285::MainCircuit const &circuit_of(vehicle &Loco) {
	auto const *main{dynamic_cast<physics::br285::MainCircuit const *>(Loco->DieselCircuit())};
	REQUIRE(main != nullptr);
	return *main;
}

// the master controller to its last position, where the effort set goes up to the whole
void full_effort(test::driven const &Driven) {
	auto &loco{Driven.controlling};
	for (int i = 0; i < 10 && loco.MainCtrlPos() < loco.MainCtrlPosNo; ++i) {
		loco.IncMainCtrl(1);
	}
	REQUIRE(loco.MainCtrlPos() == loco.MainCtrlPosNo);
}

// the tractive effort isn't cut by the adhesion, and the compressor stays out with the main reservoir full
void rig(vehicle &Loco) {
	Loco->WheelsetsForTest().config.dry.mu0 = 5.0;
	Loco.hold_main_reservoir(10.0);
}

// the speed held [km/h] in steps of Step [s]
void hold_speed(vehicle &Loco, double const Speed, double const Seconds, double const Step) {
	auto const steps{static_cast<int>(std::lround(Seconds / Step))};
	auto const stepsASecond{static_cast<int>(std::lround(1.0 / Step))};
	for (int i = 0; i < steps; ++i) {
		if (i % stepsASecond == 0 && Loco->SecuritySystem.is_blinking()) {
			Loco->SecuritySystemReset();
		}
		Loco->SetSpeedForTest(Speed);
		Loco.run(Step, test::heldTrack, Step);
	}
}

// docs/br285_v1/br285.fiz with each text of Changes found in it put the other way, written to the folder; the path of
// the copy
std::string br285_changed(test::scratch_folder const &Folder, std::vector<std::pair<std::string, std::string>> const &Changes) {
	return test::FizChanged(Folder, br285_fiz, "br285.fiz", Changes);
}

} // namespace

TEST_CASE("br285: the file reads, with the main circuit of its own parts and nothing logged") {
	test::log_capture const log;
	vehicle loco{definition::source(br285_fiz), 0.0, "br285", 1};
	// only what every vehicle logs as it is read: nothing ignored, missing or left out
	for (auto const &line : log.lines()) {
		INFO(line);
		CHECK(std::ranges::any_of(usualLines, [&line](std::string_view const usual) { return line.starts_with(usual); }));
	}
	CHECK(loco->EngineType == TEngineType::DieselElectric);
	CHECK(loco->EIMCtrlType == 3);
	CHECK(loco->MainCtrlPosNo == 6);
	auto const &circuit{circuit_of(loco)};
	CHECK(circuit.IsDefined());
	CHECK(circuit.TakesEffort());
	CHECK(loco->DieselCircuitInCharge());
	CHECK(circuit.Motors() == 4);
	CHECK(circuit.IdleRevolutions() == doctest::Approx(600.0));
	CHECK(circuit.RatedRevolutions() == doctest::Approx(1800.0));
	CHECK(circuit.TargetRevolutions() == doctest::Approx(600.0));
	// the units of the file: kN, kN per km/h, kW
	auto const &control{circuit.Controller()};
	CHECK(control.config.startingForce == doctest::Approx(300091.2));
	CHECK(control.config.forceSlope == doctest::Approx(-1053.428 * 3.6));
	CHECK(control.config.wheelPower == doctest::Approx(2042836.0));
	CHECK(control.config.forceRate == doctest::Approx(150000.0));
	CHECK(control.Envelope(0.0, control.config.wheelPower) == doctest::Approx(300091.2));
	CHECK(control.Envelope(80.0 / 3.6, control.config.wheelPower) == doctest::Approx(2042836.0 * 3.6 / 80.0));
	// what the auxiliaries take from the DC link, the fans of the motors faster over 120 kN
	CHECK(circuit.AuxiliaryPower(0.0) == doctest::Approx(18200.0));
	CHECK(circuit.AuxiliaryPower(200000.0) == doctest::Approx(30000.0));
	// the engine: 2400 kW at 1800 rpm
	CHECK(loco->Governor().FullLoadPower(1800.0) == doctest::Approx(2400.0e3).epsilon(0.0001));
	CHECK(loco->EngineIdleRPM() == doctest::Approx(600.0));
	CHECK(loco->EngineMaxRPM() == doctest::Approx(1800.0));
}

TEST_CASE("br285: tractive effort envelope at full power") {
	// the reference model at these speeds gives the formula to 0.14 %
	air_temperature const air{20.f};
	for (auto const &reference : fullEffort) {
		auto const speed{reference.speed};
		vehicle loco{definition::source(br285_fiz), 0.0, "br285", 1};
		auto const driven{test::driving(loco)};
		rig(loco);
		test::MakeReady(driven);
		full_effort(driven);
		// the engine settled: 40 s and more
		test::HoldSpeed(driven, speed, 45.0);
		auto const &circuit{circuit_of(loco)};
		INFO(speed, " km/h: ", loco->Ft() / 1000.0, " kN, ", 60.0 * loco->enrot, " rpm, ", circuit.ShaftPower() / 1000.0, " kW at the shaft");
		CHECK(loco->Ft() / 1000.0 == doctest::Approx(envelope(speed)).epsilon(0.01));
		// the engine along its load line by the power of the force, and the DC link: the voltage with the revolutions,
		// held at 1409 V under those which give it
		CHECK(60.0 * loco->enrot == doctest::Approx(reference.rpm).epsilon(0.01));
		CHECK(circuit.Voltage() == doctest::Approx(std::max(1409.0, 60.0 * loco->enrot)).epsilon(0.0001));
		if (speed <= 15.0) {
			CHECK(circuit.Voltage() == doctest::Approx(1409.0));
		}
		CHECK(circuit.Link().TractionCurrent() == doctest::Approx(reference.tractionCurrent).epsilon(0.01));
	}
}

TEST_CASE("br285: power and DC link at full load") {
	// the reference model 40 s after the controller is put to full effort from idling, at 80 km/h in air of 20 degrees:
	// 2042.84 kW at the rims, 1773 rpm still rising to the rated 1800, the DC link 1773 V, 2335.3 kW at the shaft
	air_temperature const air{20.f};
	vehicle loco{definition::source(br285_fiz), 0.0, "br285", 1};
	auto const driven{test::driving(loco)};
	rig(loco);
	test::MakeReady(driven);
	test::HoldSpeed(driven, 80.0, 30.0);
	full_effort(driven);
	test::HoldSpeed(driven, 80.0, 40.0);
	auto const &circuit{circuit_of(loco)};
	auto const rpm{60.0 * loco->enrot};
	auto const power{loco->Ft() * 80.0 / 3.6 / 1000.0};
	auto const shaft{circuit.ShaftPower() / 1000.0};
	// see idleFanPower: with the fan of the cooling turning the bounds under are those of the plan, 1773 and 2335
	REQUIRE(loco->Cooling().FanPower() == 0.0);
	INFO(power, " kW at the rims, ", rpm, " rpm, ", circuit.Voltage(), " V, ", circuit.Current(), " A, ", shaft, " kW at the shaft, ", loco->Governor().ShaftPower(), " kW of the engine");
	CHECK(power == doctest::Approx(wheelPower).epsilon(0.01));
	CHECK(rpm >= 1773.0 - idleFanRpm);
	CHECK(rpm <= 1800.0);
	CHECK(circuit.Voltage() >= 1773.0 - idleFanRpm);
	CHECK(circuit.Voltage() <= 1800.0);
	// the DC link with a diode rectifier: the voltage goes with the revolutions
	CHECK(circuit.Voltage() == doctest::Approx(rpm).epsilon(0.001));
	CHECK(shaft >= 2335.0 - idleFanPower);
	CHECK(shaft <= 2400.0);
	// the engine gives what is taken from it
	CHECK(loco->Governor().ShaftPower() == doctest::Approx(shaft).epsilon(0.01));
	// the current of the DC link carries the traction and the auxiliaries
	CHECK(circuit.Current() * circuit.Voltage() == doctest::Approx((circuit.ShaftPower() - loco->Cooling().FanPower()) * 0.9728).epsilon(0.001));
	// what the traction converters take of it: 1269.7 A in the reference model
	CHECK(circuit.Link().TractionCurrent() == doctest::Approx(1269.7).epsilon(0.01));
	CHECK(circuit.AmmeterCurrent(1) + circuit.AmmeterCurrent(2) == doctest::Approx(circuit.Link().TractionCurrent()));
	CHECK(std::isfinite(loco->Im));
	// the four motors alike, their moments giving the force at the rims through the gear and its losses
	auto const moment{circuit.MotorMoment(0)};
	CHECK(circuit.MotorMoment(3) == doctest::Approx(moment));
	CHECK(circuit.MotorMoment(4) == 0.0);
	CHECK(4.0 * moment * (115.0 / 22.0) * 0.98 / 0.605 == doctest::Approx(loco->Ft()).epsilon(0.0001));
}

TEST_CASE("br285: the load line, the envelope and the chain of the power by themselves") {
	physics::br285::LoadLine line;
	CHECK_FALSE(line.IsValid());
	CHECK(line.Revolutions(0.5) == 0.0);
	line.points = {{0.0, 600.0}, {0.15, 900.0}, {0.40, 1200.0}, {0.70, 1500.0}, {1.0, 1800.0}};
	CHECK(line.IsValid());
	CHECK(line.Revolutions(-1.0) == doctest::Approx(600.0));
	CHECK(line.Revolutions(0.075) == doctest::Approx(750.0));
	CHECK(line.Revolutions(0.55) == doctest::Approx(1350.0));
	CHECK(line.Revolutions(2.0) == doctest::Approx(1800.0));
	CHECK(line.Share(500.0) == doctest::Approx(0.0));
	CHECK(line.Share(1350.0) == doctest::Approx(0.55));
	CHECK(line.Share(1900.0) == doctest::Approx(1.0));
	// a line which doesn't rise isn't one
	line.points[2].rpm = 900.0;
	CHECK_FALSE(line.IsValid());

	physics::br285::PowerChain const chain{.generatorEfficiency = 0.9728, .tractionEfficiency = 0.985 * 0.940057 * 0.98, .auxiliaryPower = 18.2e3, .fanPower = 2.38e3};
	// the reference model: 2042.84 kW at the rims is 2335.25 kW at the shaft
	CHECK(chain.ShaftFromWheel(2042.836e3) == doctest::Approx(2335.25e3).epsilon(0.0001));
	CHECK(chain.WheelFromShaft(chain.ShaftFromWheel(1.0e6)) == doctest::Approx(1.0e6));
	// under what the auxiliaries take, nothing for the wheels
	CHECK(chain.WheelFromShaft(10.0e3) == 0.0);

	physics::br285::TractionController control;
	// without the numbers of a file there is no force to give
	CHECK(control.Envelope(0.0, 2042.8e3) == 0.0);
	control.config.startingForce = 300.09e3;
	control.config.forceSlope = -1053.4 * 3.6;
	control.config.wheelPower = 2042.8e3;
	control.config.forceRate = 150.0e3;
	control.config.lineMargin = 15.0e3;
	control.config.anticipation = 30.0e3;
	control.config.loadLine.points = {{0.0, 600.0}, {1.0, 1800.0}};
	// backwards against the reverser the envelope is that of rest
	CHECK(control.Envelope(-5.0, control.config.wheelPower) == doctest::Approx(control.config.startingForce));
	// the engine standing: no force, whatever is asked for; the revolutions set are those of idling at least
	control.Update({.effort = 1.0, .speed = 10.0, .engineRpm = 0.0, .enginePower = 0.0, .ratedPower = 2.4e6, .chain = chain, .dt = 0.01});
	CHECK(control.Force() == 0.0);
	CHECK(control.TargetRevolutions() >= 600.0);
	// running: the force goes up no faster than ForceRate, 150 kN/s
	control.Update({.effort = 1.0, .speed = 10.0, .engineRpm = 1800.0, .enginePower = 2.4e6, .ratedPower = 2.4e6, .chain = chain, .dt = 0.01});
	CHECK(control.Force() == doctest::Approx(1500.0));
	// an effort under 0 asks for no tractive force, and what there is goes down at the same pace
	control.Update({.effort = -1.0, .speed = 10.0, .engineRpm = 1800.0, .enginePower = 2.4e6, .ratedPower = 2.4e6, .chain = chain, .dt = 0.01});
	CHECK(control.Demand() == 0.0);
	CHECK(control.Force() == doctest::Approx(0.0));

	// the DC link: the voltage with the revolutions, held at the least one; nothing without the generator turning or
	// without a rated voltage
	physics::br285::DcLink link;
	link.Update({.revolutionsShare = 1.0, .tractionPower = 1.0e6, .auxiliaryPower = 18.2e3});
	CHECK(link.Voltage() == 0.0);
	CHECK(link.Current() == 0.0);
	link.config.ratedVoltage = 1800.0;
	link.config.leastVoltage = 1409.0;
	link.Update({.revolutionsShare = 0.5, .tractionPower = 1.0e6, .auxiliaryPower = 18.2e3});
	CHECK(link.Voltage() == doctest::Approx(1409.0));
	CHECK(link.TractionCurrent() == doctest::Approx(1.0e6 / 1409.0));
	CHECK(link.Current() == doctest::Approx(1018.2e3 / 1409.0));
	link.Update({.revolutionsShare = 0.9, .tractionPower = 1.0e6, .auxiliaryPower = 18.2e3});
	CHECK(link.Voltage() == doctest::Approx(1620.0));
	link.config.leastVoltage = 0.0;
	link.Update({.revolutionsShare = 0.5, .tractionPower = 1.0e6, .auxiliaryPower = 18.2e3});
	CHECK(link.Voltage() == doctest::Approx(900.0));
	link.Update({.revolutionsShare = 0.0, .tractionPower = 1.0e6, .auxiliaryPower = 18.2e3});
	CHECK(link.Voltage() == 0.0);
	CHECK(link.Current() == 0.0);
}

TEST_CASE("br285: no other diesel-electric's circuit takes the effort of the integrated controller") {
	vehicle loco{definition::source("docs/sp32_v1/sp32.fiz"), 0.0, "sp32", 1};
	REQUIRE(loco->DieselCircuit() != nullptr);
	CHECK_FALSE(loco->DieselCircuit()->TakesEffort());
	CHECK(loco->DieselCircuit()->TargetRevolutions() == 0.0);
	CHECK(loco->DieselCircuit()->IdleRevolutions() == 0.0);
	CHECK(loco->DieselCircuit()->RatedRevolutions() == 0.0);
	CHECK(loco->DieselCircuitInCharge());
}

TEST_CASE("br285: the engine reaches full power from idling as the reference model does") {
	// the reference model (oracle.py, engine_transient) with the speed held, air of 20 degrees, the controller put from no
	// effort to full after 30 s of idling: when the power at the rims reaches 50 %, 90 % and 99 % of the 2042.8 kW [s], and
	// on the way the revolutions [rpm] and the force [kN] after 1 s, 3 s and 5 s
	struct point {
		double rpm;
		double force;
	};
	struct transient {
		double speed; // [km/h]
		std::array<double, 3> reached;
		point after1;
		point after3;
		point after5;
	};
	constexpr std::array<transient, 2> references{{
	    {60.0, {2.41, 5.47, 8.08}, {940.5, 22.78}, {1386.4, 74.15}, {1631.9, 105.44}},
	    {100.0, {2.41, 5.47, 7.76}, {940.5, 13.67}, {1386.4, 44.49}, {1631.9, 63.26}},
	}};
	air_temperature const air{20.f};
	for (auto const &reference : references) {
		vehicle loco{definition::source(br285_fiz), 0.0, "br285", 1};
		auto const driven{test::driving(loco)};
		rig(loco);
		test::MakeReady(driven);
		auto const speed{reference.speed};
		test::HoldSpeed(driven, speed, 30.0);
		// idling with the 18.2 kW of its auxiliaries the engine is already a little up its load line, as in the
		// reference model: 615.6 rpm, not the 600 rpm of the line's first row
		CHECK(60.0 * loco->enrot == doctest::Approx(615.6).epsilon(0.01));
		CHECK(loco->Ft() == doctest::Approx(0.0));
		full_effort(driven);
		std::array const shares{0.5, 0.9, 0.99};
		std::array<double, 3> reached{-1.0, -1.0, -1.0};
		std::array<point, 21> curve{};
		auto greatestRpm{0.0};
		test::HoldSpeed(driven, speed, 20.0, [&loco, &shares, &reached, &curve, &greatestRpm, speed](double const time) {
			auto const share{loco->Ft() * speed / 3.6 / 1000.0 / wheelPower};
			for (std::size_t i = 0; i < shares.size(); ++i) {
				if (reached[i] < 0.0 && share >= shares[i]) {
					reached[i] = time;
				}
			}
			greatestRpm = std::max(greatestRpm, 60.0 * loco->enrot);
			if (auto const second{static_cast<int>(std::lround(time))}; std::abs(time - second) < 1e-6) {
				curve[second] = {60.0 * loco->enrot, loco->Ft() / 1000.0};
			}
		});
		INFO(speed, " km/h: 50 % after ", reached[0], " s, 90 % after ", reached[1], " s, 99 % after ", reached[2], " s; the greatest ", greatestRpm, " rpm");
		INFO("after 1 s ", curve[1].rpm, " rpm ", curve[1].force, " kN; 2 s ", curve[2].rpm, " rpm ", curve[2].force, " kN; 3 s ", curve[3].rpm, " rpm ", curve[3].force, " kN; 4 s ", curve[4].rpm, " rpm ",
		     curve[4].force, " kN; 5 s ", curve[5].rpm, " rpm ", curve[5].force, " kN; 6 s ", curve[6].rpm, " rpm ", curve[6].force, " kN; 8 s ", curve[8].rpm, " rpm ", curve[8].force, " kN; 20 s ",
		     curve[20].rpm, " rpm ", curve[20].force, " kN");
		for (std::size_t i = 0; i < reached.size(); ++i) {
			CHECK(reached[i] == doctest::Approx(reference.reached[i]).epsilon(0.05));
		}
		CHECK(curve[1].force == doctest::Approx(reference.after1.force).epsilon(0.05));
		CHECK(curve[3].force == doctest::Approx(reference.after3.force).epsilon(0.05));
		CHECK(curve[5].force == doctest::Approx(reference.after5.force).epsilon(0.05));
		CHECK(curve[1].rpm == doctest::Approx(reference.after1.rpm).epsilon(0.03));
		CHECK(curve[3].rpm == doctest::Approx(reference.after3.rpm).epsilon(0.03));
		CHECK(curve[5].rpm == doctest::Approx(reference.after5.rpm).epsilon(0.03));
		// settled: the whole power, the engine not over its rated revolutions by more than the governor's swing
		CHECK(curve[20].force == doctest::Approx(wheelPower * 3.6 / speed).epsilon(0.01));
		CHECK(greatestRpm <= 1830.0);
	}
}

TEST_CASE("br285: the force at the rims is that of the envelope whichever way the wheels turn") {
	air_temperature const air{20.f};
	constexpr double fromRest{300.0912};
	SUBCASE("rolling against the reverser the gear's losses aren't added to the force") {
		for (auto const speed : {-0.5, -5.0, -30.0}) {
			vehicle loco{definition::source(br285_fiz), 0.0, "br285", 1};
			auto const driven{test::driving(loco)};
			rig(loco);
			test::MakeReady(driven);
			full_effort(driven);
			test::HoldSpeed(driven, speed, 20.0);
			auto const &circuit{circuit_of(loco)};
			INFO(speed, " km/h: ", loco->Ft() / 1000.0, " kN, ", circuit.Link().TractionCurrent(), " A, ", 60.0 * loco->enrot, " rpm");
			// forwards, the force from rest and no more
			CHECK(loco->Ft() / 1000.0 <= fromRest * 1.0001);
			CHECK(loco->Ft() / 1000.0 == doctest::Approx(fromRest).epsilon(0.001));
			// the moment of a motor is the smaller by the losses the wheelset adds on the way back
			CHECK(4.0 * circuit.MotorMoment(0) * (115.0 / 22.0) / 0.98 / 0.605 == doctest::Approx(loco->Ft()).epsilon(0.0001));
			// the motors take no power from the DC link
			CHECK(circuit.Link().TractionCurrent() == 0.0);
		}
	}
	SUBCASE("backwards with the reverser the force is that of going forwards, the other way") {
		for (auto const speed : {0.0, 10.0, 60.0}) {
			vehicle loco{definition::source(br285_fiz), 0.0, "br285", 1};
			auto const driven{test::driving(loco)};
			rig(loco);
			REQUIRE(test::start_up(driven, test::heldTrack));
			test::release_brakes(driven.cab);
			for (int i = 0; i < 6 && loco->DirActive >= 0; ++i) {
				loco->DirectionBackward();
			}
			REQUIRE(loco->DirActive < 0);
			full_effort(driven);
			test::HoldSpeed(driven, -speed, 45.0);
			auto const &circuit{circuit_of(loco)};
			INFO(speed, " km/h backwards: ", loco->Ft() / 1000.0, " kN, ", 60.0 * loco->enrot, " rpm");
			auto const expected{speed > 0.0 ? envelope(speed) : fromRest};
			CHECK(-loco->Ft() / 1000.0 == doctest::Approx(expected).epsilon(0.01));
			CHECK(circuit.MotorMoment(0) > 0.0);
			if (speed == 60.0) {
				CHECK(60.0 * loco->enrot == doctest::Approx(1778.11).epsilon(0.01));
			}
		}
	}
	SUBCASE("the same settled force and a finite state by steps of 0.05 s and of 0.002 s") {
		// the game steps by 0.01 s at most (drivermode.cpp): five times that and a fifth of it
		for (auto const step : {0.05, 0.002}) {
			vehicle loco{definition::source(br285_fiz), 0.0, "br285", 1};
			auto const driven{test::driving(loco)};
			rig(loco);
			test::MakeReady(driven);
			full_effort(driven);
			hold_speed(loco, 60.0, 30.0, step);
			auto const &circuit{circuit_of(loco)};
			INFO("steps of ", step, " s: ", loco->Ft() / 1000.0, " kN, ", 60.0 * loco->enrot, " rpm, ", circuit.Voltage(), " V");
			CHECK(std::isfinite(loco->Ft()));
			CHECK(std::isfinite(loco->enrot));
			CHECK(std::isfinite(circuit.Current()));
			CHECK(loco->Ft() / 1000.0 == doctest::Approx(envelope(60.0)).epsilon(0.01));
			CHECK(60.0 * loco->enrot == doctest::Approx(1778.11).epsilon(0.01));
		}
	}
}

TEST_CASE("br285: the circuit refuses an incomplete definition") {
	test::scratch_folder const folder{"br285_incomplete"};
	constexpr char const *loadLine{"\nTraxxLoadLine:\n0.00 600\n0.15 900\n0.40 1200\n0.70 1500\n1.00 1800\nEND-TLL\n"};
	struct incomplete {
		std::string from;
		std::string to;
		std::string missing; // as the one line of the log names it
		std::string ignored; // the line of the log about a value not taken; empty, none
		double idle; // the revolutions the engine idles at [rpm]; 0, it has none and isn't run
	};
	auto const cases{std::to_array<incomplete>({
	    {"\nTraxxDrive:", "\n//TraxxDrive:", "needs TraxxDrive:,", "", 600.0},
	    {"DieselTorqueModel=Yes", "DieselTorqueModel=No", "needs DieselTorqueModel=Yes,", "", 600.0},
	    // a key the drive has no number for without the file: left out, misspelt, or with a value which can't be
	    {" Pwheel=2042.836", "", "needs Pwheel of TraxxDrive:,", "", 600.0},
	    {" F0=300.0912", " FO=300.0912", "needs F0 of TraxxDrive:,", "", 600.0},
	    {" ForceRate=150 EtaConv=0.985", " ForceRate=0 EtaConv=-0.985", "needs ForceRate, EtaConv of TraxxDrive:,", "ForceRate=0 ignored", 600.0},
	    {" EtaMotor=0.940057", " EtaMotor=1.2", "needs EtaMotor of TraxxDrive:,", "EtaMotor=1.2 ignored: it has to be from 0 to at most 1", 600.0},
	    {" Udc=1800", "", "needs Udc of TraxxDrive:,", "", 600.0},
	    // a load line which doesn't rise is none, but its first row still gives the idling revolutions
	    {"0.40 1200\n", "0.40 900\n", "needs TraxxLoadLine: of two rows or more", "", 600.0},
	    // without a row of the load line the engine has no idling revolutions: it isn't run
	    {loadLine, "\n", "needs TraxxLoadLine: of two rows or more", "", 0.0},
	})};
	for (auto const &change : cases) {
		CAPTURE(change.missing);
		test::log_capture const log;
		vehicle loco{definition::source(br285_changed(folder, {{change.from, change.to}})), 0.0, "br285", 1};
		// one line of the log says what is missing
		auto const lines{log.lines()};
		auto const told{std::ranges::count_if(lines, [](std::string const &line) { return line.find("the main circuit of the BR 285 needs") != std::string::npos; })};
		CHECK(told == 1);
		CHECK(test::Logged(log, change.missing));
		if (false == change.ignored.empty()) {
			CHECK(test::Logged(log, change.ignored));
		}
		// the circuit is there, undefined, and nothing drives in its place
		auto const &circuit{circuit_of(loco)};
		CHECK_FALSE(circuit.IsDefined());
		CHECK_FALSE(loco->DieselCircuitInCharge());
		CHECK(circuit.TargetRevolutions() == doctest::Approx(change.idle));
		auto const driven{test::driving(loco)};
		rig(loco);
		// the vehicle is got ready as any other: the line breaker closed, the brakes released, a direction set and the
		// controller at full effort, so that the force would be there with a circuit to give it
		auto const started{test::start_up(driven, test::heldTrack, 60.0)};
		test::release_brakes(driven.cab);
		for (int i = 0; i < 3 && loco->DirActive <= 0; ++i) {
			driven.controlling.DirectionForward();
		}
		full_effort(driven);
		auto finite{true};
		auto greatestForce{0.0};
		auto greatestEffort{0.0};
		test::HoldSpeed(driven, 30.0, 20.0, [&loco, &finite, &greatestForce, &greatestEffort](double) {
			finite = finite && std::isfinite(loco->Ft()) && std::isfinite(loco->enrot) && std::isfinite(loco->Im) && std::isfinite(loco->EngineVoltage) && std::isfinite(loco->EngineRPMRatio());
			greatestForce = std::max(greatestForce, std::abs(loco->Ft()));
			greatestEffort = std::max(greatestEffort, loco->EimicReal());
		});
		INFO("started ", started, ", line breaker ", loco->lineBreaker.IsClosed(), ", direction ", loco->DirActive, ", effort ", greatestEffort, ", ", 60.0 * loco->enrot, " rpm");
		CHECK(started);
		CHECK(loco->lineBreaker.IsClosed());
		CHECK(loco->DirActive > 0);
		CHECK(greatestEffort > 0.99);
		// the engine idles where it has idling revolutions
		CHECK(60.0 * loco->enrot == doctest::Approx(change.idle).epsilon(0.03));
		CHECK(finite);
		CHECK(greatestForce == 0.0);
		CHECK(circuit.Current() == 0.0);
		CHECK(circuit.MotorMoment(0) == 0.0);
	}
}
