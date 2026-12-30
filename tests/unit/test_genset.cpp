#include "stdafx.h"
#include "doctest.h"
#include "consist.h"
#include "drive.h"
#include "golden.h"

#include "physics/brakes.h"
#include "simulation/simulationsnapshot.h"
#include "simulation/simulationsnapshotmover.h"
#include "vehicle/genset.h"

// the genset of a dual-mode vehicle (eu07/maszyna#536): a second source of the traction circuit of an induction
// motor vehicle next to its pantographs, which the traction selector picks. the vehicle is the game's E6ACT
// (Dragon 2) with the genset of the E6ACTad "last mile" set in the test: 520 kW, the rest assumed

using test::consist;
using test::definition;
using test::track;
using test::vehicle;
using traction_mode = physics::Vehicle::traction_mode;

namespace {

definition dragon() {
	return definition::fiz("e6act_v2/e6acta");
}

definition dragon_genset() {
	return dragon()
	    .set("Power", "GensetPower", 520)
	    .set("Power", "GensetVoltage", 3000)
	    .set("Power", "GensetIdleRPM", 700)
	    .set("Power", "GensetMaxRPM", 1800)
	    .set("Power", "GensetStartTime", 8)
	    .set("Power", "GensetSpinUpTime", 3)
	    .set("Power", "GensetPmaxRatio", 0.85);
}

// the power the traction of dragon_genset() may take at full revolutions [kW]
double const genset_traction_power{520.0 * 0.85};

track const no_wire{0.15, 0.0, 0.0};
track const wire{0.15, 0.0, test::catenary_3kv};

// two locomotives in multiple: the control line, no permanent coupling
auto const multiple_unit{Coupling::coupler | Coupling::brakeHose | Coupling::mainHose | Coupling::control};

// the battery, the cab and a direction, as the driver begins
void wake(physics::Vehicle &Cab) {
	Cab.BatterySwitch(true);
	Cab.CabActivisation();
	for (int i = 0; i < 3 && Cab.DirActive <= 0; ++i) {
		Cab.DirectionForward();
	}
}

// the vigilance and the cab signalling acknowledged, as test::drive() does once a second
void attend(physics::Vehicle &Cab) {
	if (Cab.SecuritySystem.is_cabsignal_blinking() && Cab.SecuritySystem.has_separate_acknowledge()) {
		Cab.SecuritySystem.cabsignal_reset();
	}
	if (Cab.SecuritySystem.is_blinking()) {
		Cab.SecuritySystemReset();
	}
}

void run(vehicle &Vehicle, double const Seconds, track const &Track = no_wire) {
	test::drive(test::driving(Vehicle), Track, Seconds);
}

// the line breaker closed, which it does only with the controller at zero, and after the relays are reset
void close_line_breaker(physics::Vehicle &Cab) {
	while (Cab.DecMainCtrl(2)) {
		// down to zero
	}
	Cab.RelayReset(relay_t::maincircuitground | relay_t::tractionnmotoroverload | relay_t::primaryconverteroverload);
	Cab.MainSwitch(true);
}

// gets the vehicle ready to run on its genset, as test::start_up() does on the pantographs: the selector on the
// genset, the genset started, the line breaker closed once it runs, the converter and the compressor, the air, the
// brakes released. one round of the driver's actions a second; returns whether the vehicle got ready
bool start_on_genset(vehicle &Vehicle, track const &Track = no_wire, double const Seconds = 300.0) {
	auto &cab{Vehicle.physics()};
	for (auto second = 0; second < Seconds; ++second) {
		wake(cab);
		cab.TractionModeSwitch(traction_mode::genset);
		cab.GensetSwitch(true);
		if (false == cab.lineBreaker.IsClosed()) {
			if (cab.MainSwitchCheck()) {
				close_line_breaker(cab);
			}
		}
		else {
			cab.ConverterSwitch(true);
			cab.CompressorSwitch(true);
		}
		run(Vehicle, 1.0, Track);
		if (cab.lineBreaker.IsClosed() && cab.converter.IsRunning() && cab.mainPipe.Pressure() >= 4.5) {
			// and the brakes let go
			test::release_brakes(cab);
			for (auto wait = 0; wait < 120 && cab.brakes.cylinderPressure > 0.05; ++wait) {
				run(Vehicle, 1.0, Track);
			}
			return cab.brakes.cylinderPressure <= 0.05;
		}
	}
	return false;
}

// the main controller to its full power position
void notch_up(physics::Vehicle &Cab) {
	for (int i = 0; i < 60 && false == Cab.IsMainCtrlMaxPowerPos(); ++i) {
		Cab.IncMainCtrl(1);
	}
}

// the power at the wheels [kW]
double wheel_power(physics::Vehicle const &Vehicle) {
	return std::abs(Vehicle.Ft() * Vehicle.V()) / 1000.0;
}

// one step of 0.01 s, acknowledging the vigilance once a second
void step(vehicle &Vehicle, long const Step, track const &Track = no_wire) {
	if (Step % 100 == 0) {
		attend(Vehicle.physics());
	}
	Vehicle.step(Track);
}

} // namespace

TEST_CASE("genset: a vehicle without the keys has none and stays on the catenary") {
	vehicle dragon6{dragon(), 0.0, "plain", 1};
	auto &cab{dragon6.physics()};
	CHECK(cab.Genset.power == 0.0);
	CHECK_FALSE(cab.Genset.fitted());
	CHECK_FALSE(cab.TractionModeSwitch(traction_mode::genset));
	CHECK(cab.TractionMode() == traction_mode::catenary);
	CHECK_FALSE(cab.GensetSelected());
	REQUIRE(test::start_up(test::driving(dragon6), wire));
	CHECK(cab.pantographCircuit.SupplyVoltage() > 2900.0);
	CHECK(cab.TractionSupplyVoltage() == std::max(cab.GetTrainsetHighVoltage(), cab.pantographCircuit.SupplyVoltage()));
	CHECK(cab.TractionSupplyMinVoltage() == cab.EnginePowerSource.CollectorParameters.MinV);
	CHECK(cab.GensetTractionPowerLimit() == std::numeric_limits<double>::max());
	// a start request does nothing without a genset
	cab.GensetSwitch(true);
	run(dragon6, 20.0, wire);
	CHECK_FALSE(cab.Genset.is_active);
	CHECK(cab.Genset.voltage == 0.0);
	CHECK(cab.TractionMode() == traction_mode::catenary);
}

TEST_CASE("genset: the keys reach the vehicle") {
	vehicle dragon6{dragon_genset()};
	auto const &genset{dragon6->Genset};
	CHECK(genset.fitted());
	CHECK(genset.power == 520.0);
	CHECK(genset.voltage_nominal == 3000.0);
	CHECK(genset.revolutions_idle == doctest::Approx(700.0 / 60.0));
	CHECK(genset.revolutions_max == doctest::Approx(30.0));
	CHECK(genset.start_time == 8.0);
	CHECK(genset.spinup_time == 3.0);
	CHECK(genset.traction_share == 0.85);
	CHECK(genset.start_type == start_t::manual);
	CHECK(dragon6->TractionMode() == traction_mode::catenary);
	// the pantographs stay what they were
	CHECK(dragon6->EnginePowerSource.SourceType == TPowerSource::CurrentCollector);
	CHECK(dragon6->EnginePowerSource.CollectorParameters.MinV == 2000.0);

	SUBCASE("started on its own") {
		vehicle automatic{dragon_genset().set("Cntrl", "GensetStart", "Automatic")};
		CHECK(automatic->Genset.start_type == start_t::automatic);
	}
	SUBCASE("the defaults") {
		vehicle defaults{dragon().set("Power", "GensetPower", 520)};
		auto const &plain{defaults->Genset};
		CHECK(plain.fitted());
		CHECK(plain.voltage_nominal == doctest::Approx(0.65 * 4600.0)); // of the pantographs' MaxVoltage
		CHECK(plain.revolutions_idle == doctest::Approx(10.0));
		CHECK(plain.revolutions_max == doctest::Approx(30.0));
		CHECK(plain.start_time == 8.0);
		CHECK(plain.spinup_time == 3.0);
		CHECK(plain.traction_share == 1.0);
	}
}

TEST_CASE("genset: the keys are ignored on other than induction motor vehicles") {
	for (auto const *path : {"4e_v1/4e", "br285_v1/br285"}) {
		CAPTURE(path);
		vehicle other{definition::fiz(path).set("Power", "GensetPower", 520)};
		CHECK_FALSE(other->Genset.fitted());
		CHECK_FALSE(other->TractionModeSwitch(traction_mode::genset));
		CHECK(other->TractionMode() == traction_mode::catenary);
	}
}

TEST_CASE("genset: the selector moves only with the line breaker open") {
	vehicle dragon6{dragon_genset(), 0.0, "test", 1};
	auto &cab{dragon6.physics()};
	REQUIRE(test::start_up(test::driving(dragon6), wire));
	REQUIRE(cab.lineBreaker.IsClosed());
	CHECK_FALSE(cab.TractionModeSwitch(traction_mode::genset));
	CHECK(cab.TractionMode() == traction_mode::catenary);
	run(dragon6, 2.0, wire);
	CHECK(cab.lineBreaker.IsClosed());
	cab.MainSwitch(false);
	REQUIRE_FALSE(cab.lineBreaker.IsClosed());
	CHECK(cab.TractionModeSwitch(traction_mode::genset));
	CHECK(cab.GensetSelected());
	CHECK(cab.TractionModeSwitch(traction_mode::catenary));
	CHECK(cab.TractionMode() == traction_mode::catenary);
}

TEST_CASE("genset: started, it closes the line breaker without a catenary") {
	vehicle dragon6{dragon_genset(), 0.0, "test", 1};
	auto &cab{dragon6.physics()};
	wake(cab);
	REQUIRE(cab.TractionModeSwitch(traction_mode::genset));
	cab.GensetSwitch(true);
	run(dragon6, 7.0);
	CHECK(cab.Genset.is_cranking);
	CHECK_FALSE(cab.Genset.is_active);
	CHECK(cab.Genset.voltage == 0.0);
	CHECK_FALSE(cab.MainSwitchCheck());
	run(dragon6, 2.0);
	CHECK(cab.Genset.is_active);
	CHECK_FALSE(cab.Genset.is_cranking);
	CHECK(cab.Genset.revolutions == cab.Genset.revolutions_idle);
	CHECK(cab.Genset.voltage == 3000.0);
	// the line breaker gets ready MainInitTime after the voltage came
	for (auto second = 0; second < 10 && false == cab.lineBreaker.IsClosed(); ++second) {
		if (cab.MainSwitchCheck()) {
			close_line_breaker(cab);
		}
		run(dragon6, 1.0);
	}
	REQUIRE(cab.lineBreaker.IsClosed());
	CHECK(cab.pantographCircuit.SupplyVoltage() == 0.0);
	dragon6.step(no_wire);
	CHECK(cab.EngineVoltage == 3000.0);
	CHECK(cab.MainCircuitPowered());
	run(dragon6, 5.0);
	CHECK(cab.lineBreaker.IsClosed());
}

TEST_CASE("genset: on the catenary position the genset feeds nothing") {
	vehicle dragon6{dragon_genset(), 0.0, "test", 1};
	auto &cab{dragon6.physics()};
	wake(cab);
	cab.GensetSwitch(true);
	run(dragon6, 20.0);
	REQUIRE(cab.Genset.is_active);
	CHECK(cab.TractionMode() == traction_mode::catenary);
	CHECK_FALSE(cab.MainSwitchCheck());
	close_line_breaker(cab);
	CHECK_FALSE(cab.lineBreaker.IsClosed());
	dragon6.step(no_wire);
	CHECK(cab.EngineVoltage == 0.0);
	CHECK(cab.TractionSupplyVoltage() == 0.0);
	// running isolated, at idle
	CHECK(cab.Genset.revolutions == cab.Genset.revolutions_idle);
}

TEST_CASE("genset: on the genset position the catenary feeds nothing") {
	vehicle dragon6{dragon_genset(), 0.0, "test", 1};
	auto &cab{dragon6.physics()};
	wake(cab);
	REQUIRE(cab.TractionModeSwitch(traction_mode::genset));
	// the pantographs up under the wire, the genset stopped: the line breaker never closes
	CHECK_FALSE(test::start_up(test::driving(dragon6), wire, 120.0));
	REQUIRE(cab.pantographCircuit.SupplyVoltage() > 2900.0);
	CHECK_FALSE(cab.lineBreaker.IsClosed());
	CHECK_FALSE(cab.MainSwitchCheck());
	dragon6.step(wire);
	CHECK(cab.EngineVoltage == 0.0);
	CHECK(cab.TractionSupplyVoltage() == 0.0);
}

TEST_CASE("genset: the power at the wheels stays within the genset's") {
	vehicle dragon6{dragon_genset(), 0.0, "test", 1};
	auto &cab{dragon6.physics()};
	REQUIRE(start_on_genset(dragon6));
	notch_up(cab);
	auto peak{0.0};
	auto revolutions{0.0};
	auto over{0L};
	auto step_count{0L};
	for (; step_count < 60000 && cab.Vel < 80.0 && cab.lineBreaker.IsClosed(); ++step_count) {
		step(dragon6, step_count);
		auto const power{wheel_power(cab)};
		peak = std::max(peak, power);
		revolutions = std::max(revolutions, cab.Genset.revolutions);
		if (power > genset_traction_power * 1.02) {
			++over;
		}
	}
	CAPTURE(step_count);
	CAPTURE(peak);
	CHECK(cab.lineBreaker.IsClosed());
	CHECK(cab.Vel >= 80.0);
	CHECK(over == 0);
	CHECK(peak <= genset_traction_power * 1.02);
	CHECK(peak >= genset_traction_power * 0.95); // the limit bites
	CHECK(revolutions >= 0.95 * cab.Genset.revolutions_max);
}

TEST_CASE("genset: the power by the voltage of the line (PvsU) is of the catenary, not of the genset") {
	auto tabled{dragon_genset()};
	tabled.set("PvsU", "Size", 1).set("PvsU", "rows", nlohmann::ordered_json::array({{3000, 0.01}}));
	auto const power{[](definition const &Definition) {
		vehicle dragon6{Definition, 0.0, "test", 1};
		auto &cab{dragon6.physics()};
		REQUIRE(start_on_genset(dragon6));
		notch_up(cab);
		run(dragon6, 40.0);
		REQUIRE(cab.GensetSelected());
		return cab.inductionMotor.state.powerLimit;
	}};
	auto const plain{power(dragon_genset())};
	CHECK(plain > 0.05 * 5100.0);
	CHECK(power(tabled) == plain);
}

TEST_CASE("genset: the revolutions follow the demand, so the power builds up") {
	vehicle dragon6{dragon_genset(), 0.0, "test", 1};
	auto &cab{dragon6.physics()};
	REQUIRE(start_on_genset(dragon6));
	// at idle with nothing asked of it
	CHECK(cab.Genset.revolutions == doctest::Approx(cab.Genset.revolutions_idle));
	CHECK(cab.GensetTractionPowerLimit() == doctest::Approx(genset_traction_power * 700.0 / 1800.0).epsilon(0.001));
	notch_up(cab);
	// the demand of the traction builds up at the pace of the inverters, the revolutions follow it
	auto step_count{0L};
	for (; step_count < 3000 && cab.inductionMotor.forceShare < 0.99; ++step_count) {
		step(dragon6, step_count);
	}
	CAPTURE(step_count);
	REQUIRE(cab.inductionMotor.forceShare >= 0.99);
	run(dragon6, 3.0);
	auto const after3{cab.Genset.available_power()};
	CAPTURE(after3);
	// first order: 1 - exp(-1) of the way from idle to full in the time constant at the least
	CHECK(after3 > 520.0 * 0.75);
	run(dragon6, 9.0);
	CHECK(cab.Genset.available_power() > 520.0 * 0.95);
	CHECK(cab.GensetTractionPowerLimit() == doctest::Approx(cab.Genset.available_power() * 0.85));
	// notched down it goes back to idle
	while (cab.DecMainCtrl(2)) {
		// down to zero
	}
	run(dragon6, 20.0);
	CHECK(cab.Genset.revolutions == doctest::Approx(cab.Genset.revolutions_idle).epsilon(0.01));
}

TEST_CASE("genset: running from the catenary is the same with the keys") {
	// the values of a run of each one, every step
	struct values {
		std::vector<double> force;
		std::vector<double> speed;
		std::vector<double> voltage;
		std::vector<double> current;
		std::vector<double> demand;
	};
	auto const record = [](values &Values) {
		return std::vector<test::channel>{
		    {"Ft", [&Values](physics::Vehicle const &Vehicle) { Values.force.push_back(Vehicle.Ft()); return Vehicle.Ft(); }},
		    {"V", [&Values](physics::Vehicle const &Vehicle) { Values.speed.push_back(Vehicle.V()); return Vehicle.V(); }},
		    {"EngineVoltage", [&Values](physics::Vehicle const &Vehicle) { Values.voltage.push_back(Vehicle.EngineVoltage); return Vehicle.EngineVoltage; }},
		    {"Itot", [&Values](physics::Vehicle const &Vehicle) { Values.current.push_back(Vehicle.Itot); return Vehicle.Itot; }},
		    {"eimv_pr", [&Values](physics::Vehicle const &Vehicle) { Values.demand.push_back(Vehicle.inductionMotor.forceShare); return Vehicle.inductionMotor.forceShare; }},
		};
	};
	auto const drive = [&record](definition const &Definition, values &Values) {
		test::reseed_random();
		vehicle dragon6{Definition, 0.0, "test", 1};
		// not checked against a recorded one: the runs are compared with each other
		test::trace trace{"genset/catenary", record(Values), 1, false};
		dragon6.record(trace);
		test::drive_cycle(test::driving(dragon6), wire, trace);
	};
	values plain;
	values genset;
	drive(dragon(), plain);
	drive(dragon_genset(), genset);
	REQUIRE(plain.speed.size() > 10000);
	REQUIRE(genset.speed.size() == plain.speed.size());
	CHECK(*std::ranges::max_element(plain.speed) > 10.0);
	// the first step they differ in, if any
	auto const first_difference = [](std::vector<double> const &Left, std::vector<double> const &Right) {
		return std::ranges::mismatch(Left, Right).in1 - Left.begin();
	};
	auto const size{static_cast<std::ptrdiff_t>(plain.speed.size())};
	CHECK(first_difference(plain.force, genset.force) == size);
	CHECK(first_difference(plain.speed, genset.speed) == size);
	CHECK(first_difference(plain.voltage, genset.voltage) == size);
	CHECK(first_difference(plain.current, genset.current) == size);
	CHECK(first_difference(plain.demand, genset.demand) == size);
}

TEST_CASE("genset: stopped, it opens the line breaker") {
	vehicle dragon6{dragon_genset(), 0.0, "test", 1};
	auto &cab{dragon6.physics()};
	REQUIRE(start_on_genset(dragon6));
	REQUIRE(cab.Genset.revolutions == doctest::Approx(cab.Genset.revolutions_idle));
	cab.GensetSwitch(false);
	auto step_count{0L};
	for (; step_count < 1000 && cab.lineBreaker.IsClosed(); ++step_count) {
		step(dragon6, step_count);
	}
	// coasting down from idle, the voltage falls to half, the undervoltage limit, in spinup_time * ln 2
	auto const seconds{step_count * 0.01};
	CAPTURE(seconds);
	CHECK_FALSE(cab.lineBreaker.IsClosed());
	CHECK(seconds == doctest::Approx(3.0 * std::log(2.0)).epsilon(0.05));
	CHECK_FALSE(cab.Genset.is_active);
	// and it doesn't close again
	for (auto second = 0; second < 20; ++second) {
		close_line_breaker(cab);
		run(dragon6, 1.0);
	}
	CHECK_FALSE(cab.lineBreaker.IsClosed());
	// coasting down to a stop, with the time constant spinup_time
	CHECK(cab.Genset.revolutions < 0.01 * cab.Genset.revolutions_idle);
	CHECK(cab.Genset.voltage < 0.01 * cab.Genset.voltage_nominal);
}

TEST_CASE("genset: automatic start follows the selector") {
	vehicle dragon6{dragon_genset().set("Cntrl", "GensetStart", "Automatic"), 0.0, "test", 1};
	auto &cab{dragon6.physics()};
	wake(cab);
	run(dragon6, 10.0);
	CHECK_FALSE(cab.Genset.is_cranking);
	CHECK_FALSE(cab.Genset.is_active);
	REQUIRE(cab.TractionModeSwitch(traction_mode::genset));
	run(dragon6, 1.0);
	CHECK(cab.Genset.is_cranking);
	run(dragon6, 8.0);
	CHECK(cab.Genset.is_active);
	// the start switch does nothing to it
	CHECK_FALSE(cab.GensetSwitch(false));
	run(dragon6, 1.0);
	CHECK(cab.Genset.is_active);
	REQUIRE(cab.TractionModeSwitch(traction_mode::catenary));
	dragon6.step(no_wire);
	CHECK_FALSE(cab.Genset.is_active);
}

TEST_CASE("genset: no battery, no start") {
	vehicle dragon6{dragon_genset(), 0.0, "test", 1};
	auto &cab{dragon6.physics()};
	cab.BatterySwitch(false);
	REQUIRE(cab.TractionModeSwitch(traction_mode::genset));
	cab.GensetSwitch(true);
	run(dragon6, 20.0);
	CHECK_FALSE(cab.lowVoltage.Is24vAvailable());
	CHECK_FALSE(cab.Genset.is_cranking);
	CHECK_FALSE(cab.Genset.is_active);
	CHECK(cab.Genset.revolutions == 0.0);
	// and with it, it starts
	wake(cab);
	run(dragon6, 10.0);
	CHECK(cab.Genset.is_active);
}

TEST_CASE("genset: the pantographs' pressure switch leaves the genset's line breaker alone") {
	SUBCASE("on the genset") {
		vehicle dragon6{dragon_genset(), 0.0, "test", 1};
		auto &cab{dragon6.physics()};
		REQUIRE(start_on_genset(dragon6));
		cab.pantographAir.SetForTest(0.0, true);
		cab.PantPressureSwitchCheck();
		CHECK(cab.lineBreaker.IsClosed());
	}
	SUBCASE("on the pantographs it opens the line breaker, the check the genset is spared") {
		vehicle dragon6{dragon_genset(), 0.0, "test", 1};
		auto &cab{dragon6.physics()};
		REQUIRE(test::start_up(test::driving(dragon6), wire));
		REQUIRE(cab.lineBreaker.IsClosed());
		// the pressure switch looks at the voltage through the couplers, not the pantographs'
		cab.pantographAir.SetForTest(0.0, true);
		cab.PantPressureSwitchCheck();
		CHECK_FALSE(cab.lineBreaker.IsClosed());
	}
}

namespace {

// what braking showed of the current of the traction circuit
struct braking {
	double lowest_current{0.0}; // [A], negative going back to the source
	bool electrodynamic{false}; // whether the electrodynamic brake took part
	double speed_lost{0.0}; // [km/h] in the 20 s of braking
};

// up to 60 km/h at full power, then braking with the train brake for 20 s, which the E6ACT blends with the
// electrodynamic one
braking brake_from_60(vehicle &Dragon, track const &Track) {
	auto &cab{Dragon.physics()};
	notch_up(cab);
	for (auto step_count = 0L; step_count < 60000 && cab.Vel < 60.0; ++step_count) {
		step(Dragon, step_count, Track);
	}
	REQUIRE(cab.Vel >= 60.0);
	while (cab.DecMainCtrl(2)) {
		// down to zero
	}
	run(Dragon, 2.0, Track);
	cab.DynamicBrakeSwitch(true);
	cab.BrakeLevelSet(cab.brakes.driverValve->GetPos(bh_FB));
	braking result;
	auto const speed{cab.Vel};
	for (auto step_count = 0L; step_count < 2000; ++step_count) {
		step(Dragon, step_count, Track);
		result.lowest_current = std::min(result.lowest_current, cab.Itot);
		result.electrodynamic |= cab.inductionMotor.forceShare < 0.0 && cab.inductionMotor.state.lineCurrent < 0.0;
	}
	result.speed_lost = speed - cab.Vel;
	return result;
}

} // namespace

TEST_CASE("genset: braking electrodynamically on the genset sends nothing back") {
	SUBCASE("on the genset") {
		vehicle dragon6{dragon_genset(), 0.0, "test", 1};
		REQUIRE(start_on_genset(dragon6));
		auto const braked{brake_from_60(dragon6, no_wire)};
		REQUIRE(braked.electrodynamic);
		CHECK(braked.lowest_current >= -1e-6);
		CHECK(braked.speed_lost > 5.0);
		CHECK(dragon6->lineBreaker.IsClosed());
	}
	SUBCASE("on the catenary the same braking feeds the line, the check the genset is spared") {
		vehicle dragon6{dragon_genset(), 0.0, "test", 1};
		REQUIRE(test::start_up(test::driving(dragon6), wire));
		test::release_brakes(dragon6.physics());
		run(dragon6, 5.0, wire);
		auto const braked{brake_from_60(dragon6, wire)};
		REQUIRE(braked.electrodynamic);
		CHECK(braked.lowest_current < -10.0);
		CHECK(braked.speed_lost > 5.0);
	}
}

TEST_CASE("genset: one genset feeds the next car through the high voltage coupling") {
	// both able to join the control and the high voltage lines: 35 of the E6ACT, + control 4 + high voltage 8
	consist train;
	auto &first{train.add(dragon_genset().set("BuffCoupl", "AllowedFlag", 47), 1).physics()};
	auto &second{train.add(dragon().set("BuffCoupl", "AllowedFlag", 47)).physics()};
	REQUIRE(first.Couplers[VehicleEnd::rear].CouplingFlag.HasAny(Coupling::highVoltage));
	wake(first);
	REQUIRE(first.TractionModeSwitch(traction_mode::genset));
	first.GensetSwitch(true);
	train.run(5.0, no_wire);
	CHECK(second.GetTrainsetHighVoltage() == 0.0);
	train.run(10.0, no_wire);
	REQUIRE(first.Genset.is_active);
	CHECK(second.GetTrainsetHighVoltage() > 2900.0);
	CHECK(second.pantographCircuit.SupplyVoltage() == 0.0);
	// the second one, on its catenary position with the pantographs down, takes it as the catenary's
	second.BatterySwitch(true);
	train.run(10.0, no_wire);
	second.RelayReset(relay_t::maincircuitground | relay_t::tractionnmotoroverload | relay_t::primaryconverteroverload, range_t::local);
	CHECK(second.MainSwitchCheck());
	second.MainSwitch(true, range_t::local);
	CHECK(second.lineBreaker.IsClosed());
	// stopped, the genset takes the voltage away
	first.GensetSwitch(false);
	train.run(30.0, no_wire);
	CHECK(second.GetTrainsetHighVoltage() < 1.0);
	CHECK_FALSE(second.lineBreaker.IsClosed());
}

TEST_CASE("genset: the selector command travels along the train") {
	consist train;
	auto &first{train.add(dragon_genset().set("BuffCoupl", "AllowedFlag", 47), 1).physics()};
	auto &second{train.add(dragon_genset().set("BuffCoupl", "AllowedFlag", 47), 0, multiple_unit).physics()};
	REQUIRE(first.Couplers[VehicleEnd::rear].CouplingFlag.HasAny(Coupling::control));
	wake(first);
	train.run(1.0, no_wire);
	CHECK(first.TractionModeSwitch(traction_mode::genset, range_t::consist));
	CHECK(first.GensetSelected());
	CHECK(second.GensetSelected());
	first.GensetSwitch(true, range_t::consist);
	CHECK(first.Genset.is_enabled);
	CHECK(second.Genset.is_enabled);
	first.TractionModeSwitch(traction_mode::catenary, range_t::consist);
	CHECK_FALSE(second.GensetSelected());
	// the unit range keeps to the permanent couplings, which locomotives in multiple don't have
	first.TractionModeSwitch(traction_mode::genset, range_t::unit);
	CHECK(first.GensetSelected());
	CHECK_FALSE(second.GensetSelected());
}

TEST_CASE("genset: a selector command refused with the line breaker closed isn't passed on") {
	consist train;
	auto &first{train.add(dragon_genset().set("BuffCoupl", "AllowedFlag", 47), 1).physics()};
	auto &second{train.add(dragon_genset().set("BuffCoupl", "AllowedFlag", 47), 0, multiple_unit).physics()};
	REQUIRE(test::start_up(test::driving(train), wire));
	REQUIRE(first.lineBreaker.IsClosed());
	// the second one's line breaker opened by itself, the lead's is closed
	second.MainSwitch(false, range_t::local);
	REQUIRE_FALSE(second.lineBreaker.IsClosed());
	CHECK_FALSE(first.TractionModeSwitch(traction_mode::genset, range_t::consist));
	CHECK_FALSE(first.GensetSelected());
	CHECK_FALSE(second.GensetSelected());
	// with the lead's open it goes along
	first.MainSwitch(false, range_t::local);
	CHECK(first.TractionModeSwitch(traction_mode::genset, range_t::consist));
	CHECK(first.GensetSelected());
	CHECK(second.GensetSelected());
}

TEST_CASE("genset: a lead which starts its genset on its own passes the start switch on") {
	consist train;
	auto &first{train.add(dragon_genset().set("BuffCoupl", "AllowedFlag", 47).set("Cntrl", "GensetStart", "Automatic"), 1).physics()};
	auto &second{train.add(dragon_genset().set("BuffCoupl", "AllowedFlag", 47), 0, multiple_unit).physics()};
	wake(first);
	train.run(1.0, no_wire);
	// ignored by the lead, so its cab switch doesn't move, but the car behind starts on it
	CHECK_FALSE(first.GensetSwitch(true, range_t::consist));
	CHECK_FALSE(first.Genset.is_enabled);
	CHECK(second.Genset.is_enabled);
	CHECK_FALSE(first.GensetSwitch(false, range_t::consist));
	CHECK_FALSE(second.Genset.is_enabled);
}

TEST_CASE("genset: on the genset the pantographs carry no traction current") {
	SUBCASE("on the genset") {
		vehicle dragon6{dragon_genset(), 0.0, "test", 1};
		auto &cab{dragon6.physics()};
		REQUIRE(start_on_genset(dragon6));
		notch_up(cab);
		run(dragon6, 10.0);
		REQUIRE(cab.Itot > 50.0);
		CHECK(cab.CatenaryCurrent() == 0.0);
		// only a heating fed straight from the pantographs takes from the wire
		cab.TotalCurrent = 40.0;
		cab.HeatingPowerSource.SourceType = TPowerSource::CurrentCollector;
		CHECK(cab.CatenaryCurrent() == 40.0);
		cab.HeatingPowerSource.SourceType = TPowerSource::Main;
		CHECK(cab.CatenaryCurrent() == 0.0);
	}
	SUBCASE("on the catenary the traction current goes through them, the check the genset is spared") {
		vehicle dragon6{dragon_genset(), 0.0, "test", 1};
		auto &cab{dragon6.physics()};
		REQUIRE(test::start_up(test::driving(dragon6), wire));
		test::release_brakes(cab);
		run(dragon6, 5.0, wire);
		notch_up(cab);
		for (auto step_count = 0L; step_count < 60000 && cab.Vel < 30.0; ++step_count) {
			step(dragon6, step_count, wire);
		}
		CAPTURE(cab.Vel);
		REQUIRE(cab.Itot > 50.0);
		CHECK(cab.CatenaryCurrent() == std::abs(cab.Itot) * cab.IsVehicleEIMBrakingFactor() + cab.TotalCurrent);
		CHECK(cab.CatenaryCurrent() > 50.0);
	}
}

TEST_CASE("genset: a scenery command reaches the selector") {
	vehicle dragon6{dragon_genset(), 0.0, "test", 1};
	auto &cab{dragon6.physics()};
	wake(cab);
	// as a scenery's PutValues event gives it, one at a time
	cab.PutCommand("TractionMode", 1, 0, cab.Loc());
	dragon6.step(no_wire);
	CHECK(cab.GensetSelected());
	CHECK(cab.CommandIn.Command == VehicleCommand::none);
	cab.PutCommand("GensetSwitch", 1, 0, cab.Loc());
	dragon6.step(no_wire);
	CHECK(cab.Genset.is_enabled);
	run(dragon6, 10.0);
	CHECK(cab.Genset.is_active);
	cab.PutCommand("TractionMode", 0, 0, cab.Loc());
	dragon6.step(no_wire);
	CHECK_FALSE(cab.GensetSelected());
}

TEST_CASE("genset: a scenery command fills the tank") {
	SUBCASE("to the level it gives, no more than the tank holds") {
		vehicle dragon6{dragon_genset().set("Power", "GensetFuelCapacity", 100), 0.0, "test", 1};
		auto &cab{dragon6.physics()};
		wake(cab);
		// as a scenery's PutValues event gives it
		cab.PutCommand("GensetFuel", 30, 0, cab.Loc());
		dragon6.step(no_wire);
		CHECK(cab.Genset.fuel_level == doctest::Approx(30.0));
		CHECK(cab.CommandIn.Command == VehicleCommand::none);
		cab.PutCommand("GensetFuel", 150, 0, cab.Loc());
		dragon6.step(no_wire);
		CHECK(cab.Genset.fuel_level == 100.0);
		CHECK(cab.CommandIn.Command == VehicleCommand::none);
	}
	SUBCASE("refused by a genset without a tank") {
		vehicle dragon6{dragon_genset(), 0.0, "test", 1};
		auto &cab{dragon6.physics()};
		wake(cab);
		cab.PutCommand("GensetFuel", 30, 0, cab.Loc());
		dragon6.step(no_wire);
		CHECK(cab.Genset.fuel_level == 0.0);
		CHECK_FALSE(cab.Genset.has_tank());
	}
}

// stage 2 (eu07/maszyna#536): the fuel of the genset, its fault, the lamps of the cab, its sound and its smoke

namespace {

// the fuel the genset of dragon_genset() burns idling [l/h]: 8% of its power at idle revolutions, 250 g/kWh, 850 g/l
double const idle_fuel_flow{250.0 * 0.08 * 520.0 * 700.0 / 1800.0 / 850.0};

// runs at full power until the genset has given out its fuel, or Seconds; returns the step it ran dry in, or -1
long run_dry(vehicle &Vehicle, double const Seconds) {
	auto &cab{Vehicle.physics()};
	notch_up(cab);
	for (auto step_count = 0L; step_count < static_cast<long>(Seconds * 100); ++step_count) {
		step(Vehicle, step_count);
		if (cab.Genset.fault != physics::genset_device::fault_t::none) {
			return step_count;
		}
	}
	return -1;
}

} // namespace

TEST_CASE("genset: the fuel keys reach the vehicle") {
	SUBCASE("the defaults: 250 g/kWh, no tank") {
		vehicle dragon6{dragon_genset(), 0.0, "test", 1};
		auto const &genset{dragon6->Genset};
		CHECK(genset.fuel_rate == 250.0);
		CHECK(genset.fuel_capacity == 0.0);
		CHECK(genset.fuel_level == 0.0);
		CHECK_FALSE(genset.has_tank());
		CHECK(genset.has_fuel());
		CHECK_FALSE(genset.fuel_reserve());
	}
	SUBCASE("a tank starts full") {
		vehicle dragon6{dragon_genset().set("Power", "GensetNomFuelConsRate", 220).set("Power", "GensetFuelCapacity", 800), 0.0, "test", 1};
		auto const &genset{dragon6->Genset};
		CHECK(genset.fuel_rate == 220.0);
		CHECK(genset.fuel_capacity == 800.0);
		CHECK(genset.fuel_level == 800.0);
		CHECK(genset.has_tank());
	}
	SUBCASE("negative values are none") {
		vehicle dragon6{dragon_genset().set("Power", "GensetNomFuelConsRate", -1).set("Power", "GensetFuelCapacity", -5), 0.0, "test", 1};
		CHECK(dragon6->Genset.fuel_rate == 0.0);
		CHECK(dragon6->Genset.fuel_capacity == 0.0);
	}
	SUBCASE("without GensetPower they mean nothing") {
		vehicle dragon6{dragon().set("Power", "GensetFuelCapacity", 800), 0.0, "test", 1};
		CHECK_FALSE(dragon6->Genset.fitted());
		CHECK(dragon6->Genset.fuel_level == 0.0);
	}
}

TEST_CASE("genset: it burns fuel by its output") {
	vehicle dragon6{dragon_genset(), 0.0, "test", 1};
	auto &cab{dragon6.physics()};
	// running at idle with the line breaker open: it gives nothing and burns the idle share
	wake(cab);
	REQUIRE(cab.TractionModeSwitch(traction_mode::genset));
	cab.GensetSwitch(true);
	run(dragon6, 12.0);
	REQUIRE(cab.Genset.is_active);
	REQUIRE_FALSE(cab.lineBreaker.IsClosed());
	CHECK(cab.Genset.output == 0.0);
	CHECK(cab.Genset.fuel_flow == doctest::Approx(idle_fuel_flow).epsilon(0.001));
	// standing with the line breaker closed: what the inverters draw at a stand
	REQUIRE(start_on_genset(dragon6));
	run(dragon6, 5.0);
	CHECK(cab.Genset.output == doctest::Approx(0.001 * cab.EngineVoltage * cab.Itot).epsilon(0.001));
	CHECK(cab.Genset.output < 0.15 * 520.0);
	CHECK(cab.Genset.fuel_flow == doctest::Approx(250.0 * std::max(cab.Genset.output, 0.08 * cab.Genset.available_power()) / 850.0));
	// at full power, by what it gives the traction, no more than its power
	notch_up(cab);
	auto const used{cab.Genset.fuel_used};
	auto integral{0.0};
	auto peak{0.0};
	auto step_count{0L};
	for (; step_count < 60000 && cab.Vel < 60.0; ++step_count) {
		step(dragon6, step_count);
		integral += cab.Genset.fuel_flow * 0.01 / 3600.0;
		peak = std::max(peak, cab.Genset.output);
		REQUIRE(cab.Genset.output <= cab.Genset.available_power());
		if (cab.Vel > 40.0 && cab.Genset.output > 0.08 * cab.Genset.available_power()) {
			REQUIRE(cab.Genset.fuel_flow == doctest::Approx(250.0 * cab.Genset.output / 850.0));
		}
	}
	CAPTURE(peak);
	REQUIRE(cab.Vel >= 60.0);
	// the traction takes 442 kW at the wheels, more at the genset
	CHECK(peak >= genset_traction_power);
	CHECK(peak <= 520.0);
	CHECK(cab.Genset.fuel_flow > 0.9 * 250.0 * genset_traction_power / 850.0);
	CHECK(cab.Genset.fuel_used - used == doctest::Approx(integral).epsilon(0.01));
	// no tank: nothing to run out of
	CHECK(cab.Genset.fuel_level == 0.0);
	CHECK(cab.Genset.is_active);
}

// one whose heating takes of the genset
definition heating_genset() {
	return dragon_genset().set("Power", "GensetHeating", "Yes");
}

TEST_CASE("genset: the heating takes its power before the traction") {
	double const heating{100.0};
	vehicle dragon6{heating_genset().set("Param", "HeatingP", heating), 0.0, "test", 1};
	auto &cab{dragon6.physics()};
	REQUIRE(start_on_genset(dragon6));
	run(dragon6, 10.0);
	CHECK(cab.Genset.auxiliary_load == 0.0);
	auto const idling{cab.Genset.output};
	cab.HeatingSwitch(true);
	run(dragon6, 20.0);
	REQUIRE(cab.trainHeating.IsOn());
	CHECK(cab.Genset.auxiliary_load == doctest::Approx(heating).epsilon(0.001));
	CHECK(cab.Genset.output == doctest::Approx(idling + heating).epsilon(0.01));
	// with the 60 kW of the drive itself it takes 160 kW of the 202 kW it gives at idle: it doesn't have to speed up
	CHECK(cab.Genset.revolutions == doctest::Approx(cab.Genset.revolutions_idle).epsilon(0.001));
	notch_up(cab);
	auto peak{0.0};
	for (auto step_count = 0L; step_count < 60000 && cab.Vel < 50.0; ++step_count) {
		step(dragon6, step_count);
		peak = std::max(peak, wheel_power(cab));
		REQUIRE(cab.Genset.output <= cab.Genset.available_power());
	}
	CAPTURE(peak);
	REQUIRE(cab.Vel >= 50.0);
	CHECK(peak <= (520.0 - heating) * 0.85 * 1.02);
	CHECK(peak >= (520.0 - heating) * 0.85 * 0.95);
	// switched off, the traction has it all again
	cab.HeatingSwitch(false);
	run(dragon6, 5.0);
	CHECK(cab.Genset.auxiliary_load == 0.0);
	CHECK(cab.GensetTractionPowerLimit() == doctest::Approx(cab.Genset.available_power() * 0.85));
}

TEST_CASE("genset: it speeds up for more than it gives idling") {
	double const heating{350.0};
	vehicle dragon6{heating_genset().set("Param", "HeatingP", heating), 0.0, "test", 1};
	auto &cab{dragon6.physics()};
	REQUIRE(start_on_genset(dragon6));
	cab.HeatingSwitch(true);
	run(dragon6, 30.0);
	CHECK(cab.Genset.available_power() == doctest::Approx(heating).epsilon(0.01));
	CHECK(cab.Genset.output == doctest::Approx(heating).epsilon(0.01));
	CHECK(cab.lineBreaker.IsClosed());
}

TEST_CASE("genset: the heating of the coaches on the high voltage line loads it, on the catenary it doesn't") {
	double const heating{50.0};
	consist train;
	auto &locomotive{train.add(heating_genset().set("BuffCoupl", "AllowedFlag", 47), 1).physics()};
	// two of them: the high voltage line leaves the current of its last car out, on the catenary as well
	auto const hotcoach{definition::fiz("bdhpumn_v3/bdhpumn").set("Param", "HeatingP", heating)};
	auto const couplings{Coupling::coupler | Coupling::brakeHose | Coupling::highVoltage};
	auto &coach{train.add(hotcoach, 0, couplings).physics()};
	auto &lastcoach{train.add(hotcoach, 0, couplings).physics()};
	wake(locomotive);
	REQUIRE(locomotive.TractionModeSwitch(traction_mode::genset));
	locomotive.GensetSwitch(true);
	coach.HeatingSwitch(true);
	lastcoach.HeatingSwitch(true);
	train.run(15.0, no_wire);
	REQUIRE(locomotive.Genset.is_active);
	REQUIRE(coach.trainHeating.IsOn());
	REQUIRE(lastcoach.trainHeating.IsOn());
	CHECK(locomotive.Genset.auxiliary_load >= heating * 0.99);
	CHECK(locomotive.Genset.auxiliary_load <= 2.0 * heating * 1.01);
	CHECK(locomotive.Genset.output == doctest::Approx(locomotive.Genset.auxiliary_load).epsilon(0.01));
	// with the line at a higher voltage, fed by another vehicle, neither
	REQUIRE(locomotive.GensetAuxiliaryPower() > 0.0);
	auto *line{coach.Couplers[VehicleEnd::front].power(Coupling::highVoltage)};
	line->is_live = true;
	line->voltage = locomotive.Genset.voltage + 100.0;
	CHECK(locomotive.GensetAuxiliaryPower() == 0.0);
	// back on the catenary position the genset feeds nothing
	REQUIRE(locomotive.TractionModeSwitch(traction_mode::catenary));
	train.run(1.0, no_wire);
	CHECK(locomotive.Genset.auxiliary_load == 0.0);
	CHECK(locomotive.Genset.output == 0.0);
}

TEST_CASE("genset: a heating with its own generator takes nothing of it") {
	double const heating{100.0};
	vehicle dragon6{heating_genset().set("Param", "HeatingP", heating), 0.0, "test", 1};
	auto &cab{dragon6.physics()};
	REQUIRE(start_on_genset(dragon6));
	cab.HeatingSwitch(true);
	run(dragon6, 5.0);
	REQUIRE(cab.GensetAuxiliaryPower() == doctest::Approx(heating).epsilon(0.001));
	cab.HeatingPowerSource.SourceType = TPowerSource::Generator;
	CHECK(cab.GensetAuxiliaryPower() == 0.0);
	// one fed straight from the pantographs takes from the wire; without the wire what is counted are the coaches
	cab.HeatingPowerSource.SourceType = TPowerSource::CurrentCollector;
	CHECK(cab.GensetAuxiliaryPower() == doctest::Approx(heating).epsilon(0.001));
	cab.pantographCircuit.SetSupplyVoltage(3000.0);
	CHECK(cab.GensetAuxiliaryPower() == 0.0);
}

TEST_CASE("genset: without GensetHeating a train is heated for free, as before") {
	double const heating{200.0};
	consist train;
	auto &locomotive{train.add(dragon_genset().set("BuffCoupl", "AllowedFlag", 47).set("Param", "HeatingP", heating), 1).physics()};
	auto const hotcoach{definition::fiz("bdhpumn_v3/bdhpumn").set("Param", "HeatingP", 50.0)};
	auto const couplings{Coupling::coupler | Coupling::brakeHose | Coupling::highVoltage};
	auto &coach{train.add(hotcoach, 0, couplings).physics()};
	train.add(hotcoach, 0, couplings);
	wake(locomotive);
	REQUIRE(locomotive.TractionModeSwitch(traction_mode::genset));
	locomotive.GensetSwitch(true);
	coach.HeatingSwitch(true);
	locomotive.HeatingSwitch(true);
	train.run(20.0, no_wire);
	REQUIRE(locomotive.Genset.is_active);
	REQUIRE(coach.trainHeating.IsOn());
	CHECK(locomotive.TotalCurrent > 0.0);
	CHECK(locomotive.Genset.auxiliary_load == 0.0);
	CHECK(locomotive.Genset.output == 0.0);
	CHECK(locomotive.Genset.revolutions == doctest::Approx(locomotive.Genset.revolutions_idle).epsilon(0.001));
	CHECK(locomotive.GensetTractionPowerLimit() == locomotive.Genset.available_power() * locomotive.Genset.traction_share);
}

TEST_CASE("genset: out of fuel it stops and the line breaker opens") {
	vehicle dragon6{dragon_genset().set("Power", "GensetFuelCapacity", 50), 0.0, "test", 1};
	auto &cab{dragon6.physics()};
	REQUIRE(start_on_genset(dragon6));
	REQUIRE(cab.GensetFuel(0.2));
	CHECK(cab.Genset.fuel_reserve());
	auto const dry{run_dry(dragon6, 60.0)};
	REQUIRE(dry >= 0);
	CHECK(cab.Genset.fault == physics::genset_device::fault_t::fuel);
	CHECK(cab.Genset.fuel_level == 0.0);
	CHECK_FALSE(cab.Genset.is_active);
	// coasting down from full revolutions, the voltage falls below the undervoltage limit, half of it, once the
	// revolutions are down to half the idle ones: in spinup_time * ln(1800 / 350) at the most
	auto step_count{0L};
	for (; step_count < 1000 && cab.lineBreaker.IsClosed(); ++step_count) {
		step(dragon6, step_count);
	}
	auto const seconds{step_count * 0.01};
	CAPTURE(seconds);
	CHECK_FALSE(cab.lineBreaker.IsClosed());
	CHECK(seconds < 3.0 * std::log(1800.0 / 350.0) + 0.2);
	// with its switch still on it stays stopped, and the line breaker open
	for (auto second = 0; second < 30; ++second) {
		close_line_breaker(cab);
		run(dragon6, 1.0);
		REQUIRE_FALSE(cab.Genset.is_cranking);
	}
	CHECK(cab.Genset.is_enabled);
	CHECK_FALSE(cab.Genset.is_active);
	CHECK_FALSE(cab.lineBreaker.IsClosed());
	CHECK(cab.Genset.fuel_flow == 0.0);
	CHECK(cab.diesel.fill == 0.0);
}

TEST_CASE("genset: refuelled and switched off and on, it starts again") {
	SUBCASE("started by its switch") {
		vehicle dragon6{dragon_genset().set("Power", "GensetFuelCapacity", 50), 0.0, "test", 1};
		auto &cab{dragon6.physics()};
		REQUIRE(start_on_genset(dragon6));
		REQUIRE(cab.GensetFuel(0.2));
		REQUIRE(run_dry(dragon6, 60.0) >= 0);
		while (cab.DecMainCtrl(2)) {
			// down to zero
		}
		run(dragon6, 5.0);
		// refuelled by the scenery, it waits for the switch
		cab.PutCommand("GensetFuel", 40, 0, cab.Loc());
		dragon6.step(no_wire);
		CHECK(cab.Genset.fuel_level == doctest::Approx(40.0).epsilon(0.001));
		CHECK(cab.CommandIn.Command == VehicleCommand::none);
		run(dragon6, 10.0);
		CHECK_FALSE(cab.Genset.is_cranking);
		CHECK(cab.Genset.fault == physics::genset_device::fault_t::fuel);
		cab.GensetSwitch(false);
		run(dragon6, 1.0);
		CHECK(cab.Genset.fault == physics::genset_device::fault_t::none);
		cab.GensetSwitch(true);
		run(dragon6, 1.0);
		CHECK(cab.Genset.is_cranking);
		run(dragon6, 8.0);
		CHECK(cab.Genset.is_active);
		CHECK_FALSE(cab.Genset.fuel_reserve());
	}
	SUBCASE("started by the selector") {
		vehicle dragon6{dragon_genset().set("Cntrl", "GensetStart", "Automatic").set("Power", "GensetFuelCapacity", 50), 0.0, "test", 1};
		auto &cab{dragon6.physics()};
		REQUIRE(start_on_genset(dragon6));
		REQUIRE(cab.GensetFuel(0.2));
		REQUIRE(run_dry(dragon6, 60.0) >= 0);
		while (cab.DecMainCtrl(2)) {
			// down to zero
		}
		run(dragon6, 5.0);
		REQUIRE_FALSE(cab.lineBreaker.IsClosed());
		REQUIRE(cab.GensetFuel(40.0));
		run(dragon6, 10.0);
		CHECK_FALSE(cab.Genset.is_cranking);
		REQUIRE(cab.TractionModeSwitch(traction_mode::catenary));
		run(dragon6, 1.0);
		CHECK(cab.Genset.fault == physics::genset_device::fault_t::none);
		REQUIRE(cab.TractionModeSwitch(traction_mode::genset));
		run(dragon6, 9.0);
		CHECK(cab.Genset.is_active);
	}
}

TEST_CASE("genset: its tank emptied by the scenery, it stops as one that ran dry") {
	SUBCASE("running") {
		vehicle dragon6{dragon_genset().set("Power", "GensetFuelCapacity", 50), 0.0, "test", 1};
		auto &cab{dragon6.physics()};
		REQUIRE(start_on_genset(dragon6));
		REQUIRE(cab.Genset.is_active);
		cab.PutCommand("GensetFuel", 0, 0, cab.Loc());
		run(dragon6, 1.0);
		CHECK(cab.Genset.fuel_level == 0.0);
		CHECK(cab.Genset.fault == physics::genset_device::fault_t::fuel);
		CHECK_FALSE(cab.Genset.is_active);
		run(dragon6, 10.0);
		CHECK_FALSE(cab.lineBreaker.IsClosed());
		// refuelled with its switch still on, it waits for the switch, as after running dry
		REQUIRE(cab.GensetFuel(40.0));
		run(dragon6, 10.0);
		CHECK_FALSE(cab.Genset.is_cranking);
		CHECK_FALSE(cab.Genset.is_active);
		CHECK(cab.Genset.fault == physics::genset_device::fault_t::fuel);
		cab.GensetSwitch(false);
		run(dragon6, 1.0);
		CHECK(cab.Genset.fault == physics::genset_device::fault_t::none);
		cab.GensetSwitch(true);
		run(dragon6, 9.0);
		CHECK(cab.Genset.is_active);
	}
	SUBCASE("cranking") {
		vehicle dragon6{dragon_genset().set("Power", "GensetFuelCapacity", 50), 0.0, "test", 1};
		auto &cab{dragon6.physics()};
		wake(cab);
		REQUIRE(cab.TractionModeSwitch(traction_mode::genset));
		cab.GensetSwitch(true);
		run(dragon6, 2.0);
		REQUIRE(cab.Genset.is_cranking);
		REQUIRE(cab.GensetFuel(0.0));
		dragon6.step(no_wire);
		CHECK(cab.Genset.fault == physics::genset_device::fault_t::fuel);
		CHECK_FALSE(cab.Genset.is_cranking);
		REQUIRE(cab.GensetFuel(40.0));
		run(dragon6, 10.0);
		CHECK_FALSE(cab.Genset.is_cranking);
		CHECK_FALSE(cab.Genset.is_active);
	}
	SUBCASE("standing still, it has nothing to stop and no fault") {
		vehicle dragon6{dragon_genset().set("Power", "GensetFuelCapacity", 50), 0.0, "test", 1};
		auto &cab{dragon6.physics()};
		wake(cab);
		REQUIRE(cab.GensetFuel(0.0));
		cab.GensetSwitch(true);
		run(dragon6, 2.0);
		CHECK_FALSE(cab.Genset.is_cranking);
		CHECK(cab.Genset.fault == physics::genset_device::fault_t::none);
	}
}

TEST_CASE("genset: without a tank it never runs dry") {
	vehicle dragon6{dragon_genset(), 0.0, "test", 1};
	auto &cab{dragon6.physics()};
	REQUIRE(start_on_genset(dragon6));
	notch_up(cab);
	run(dragon6, 120.0);
	CHECK(cab.Genset.is_active);
	CHECK(cab.Genset.fault == physics::genset_device::fault_t::none);
	CHECK(cab.Genset.fuel_level == 0.0);
	CHECK(cab.Genset.fuel_used > 0.0);
}

TEST_CASE("genset: the fuel command is ignored without a genset or a tank") {
	SUBCASE("no genset") {
		vehicle dragon6{dragon(), 0.0, "plain", 1};
		CHECK_FALSE(dragon6->GensetFuel(10.0));
		CHECK(dragon6->Genset.fuel_level == 0.0);
	}
	SUBCASE("no tank") {
		vehicle dragon6{dragon_genset(), 0.0, "test", 1};
		CHECK_FALSE(dragon6->GensetFuel(10.0));
		CHECK(dragon6->Genset.fuel_level == 0.0);
	}
	SUBCASE("more than the tank holds, or less than nothing") {
		vehicle dragon6{dragon_genset().set("Power", "GensetFuelCapacity", 100), 0.0, "test", 1};
		CHECK(dragon6->GensetFuel(150.0));
		CHECK(dragon6->Genset.fuel_level == 100.0);
		CHECK(dragon6->GensetFuel(-3.0));
		CHECK(dragon6->Genset.fuel_level == 0.0);
	}
}

// the genset in a simulation snapshot (physics/components/snapshot.cpp): what's left in the tank, the fault and the
// selector come back on a fresh vehicle, which would otherwise start with a full tank and no fault

namespace {

namespace snapshot = simulation::snapshot;

snapshot::record state_of(physics::Vehicle const &Mover) {
	snapshot::record entry{"vehicle", Mover.Name};
	snapshot::capture_mover(entry, Mover);
	return entry;
}

// the entry as a reader of the file gets it
snapshot::record through_text(snapshot::record const &Entry) {
	snapshot::document document;
	document.add("snapshot", "1");
	document.records.emplace_back(Entry);
	auto const read{snapshot::parse(snapshot::to_text(document))};
	REQUIRE(read.problems.empty());
	REQUIRE(read.records.size() == 2);
	return read.records[1];
}

} // namespace

TEST_CASE("genset: a snapshot keeps the fuel, the fault and the selector") {
	auto const tank{dragon_genset().set("Power", "GensetFuelCapacity", 50)};
	SUBCASE("run dry, it stays dry and stopped") {
		vehicle first{tank, 0.0, "test", 1};
		auto &cab{first.physics()};
		REQUIRE(start_on_genset(first));
		REQUIRE(cab.GensetFuel(0.2));
		REQUIRE(run_dry(first, 60.0) >= 0);
		while (cab.DecMainCtrl(2)) {
			// down to zero
		}
		run(first, 5.0);
		auto const saved{through_text(state_of(cab))};
		CHECK(saved.has("gensetfuel"));
		CHECK(saved.has("gensetfault"));
		CHECK(saved.has("tractionmode"));

		vehicle second{tank, 0.0, "test", 1};
		REQUIRE(second->Genset.fuel_level == 50.0);
		snapshot::apply_mover(second.physics(), saved);
		auto const &genset{second->Genset};
		CHECK(genset.fuel_level == 0.0);
		CHECK(genset.fault == physics::genset_device::fault_t::fuel);
		CHECK(genset.fuel_used == cab.Genset.fuel_used);
		CHECK(genset.is_enabled);
		CHECK_FALSE(genset.is_active);
		CHECK(second->GensetSelected());
		CHECK(state_of(second.physics()) == saved);
		// its switch still on, the fault holds it stopped
		run(second, 10.0);
		CHECK_FALSE(genset.is_cranking);
		CHECK_FALSE(genset.is_active);
	}
	SUBCASE("running with some fuel left, it runs on") {
		vehicle first{tank, 0.0, "test", 1};
		auto &cab{first.physics()};
		REQUIRE(start_on_genset(first));
		REQUIRE(cab.GensetFuel(20.0));
		run(first, 10.0);
		REQUIRE(cab.Genset.is_active);
		auto const saved{through_text(state_of(cab))};

		vehicle second{tank, 0.0, "test", 1};
		snapshot::apply_mover(second.physics(), saved);
		auto const &genset{second->Genset};
		CHECK(genset.fuel_level == cab.Genset.fuel_level);
		CHECK(genset.fuel_level < 20.0);
		CHECK(genset.fault == physics::genset_device::fault_t::none);
		CHECK(genset.is_active);
		CHECK(genset.revolutions == cab.Genset.revolutions);
		CHECK(genset.voltage == cab.Genset.voltage);
		CHECK(second->GensetSelected());
		CHECK(state_of(second.physics()) == saved);
		run(second, 10.0);
		CHECK(genset.is_active);
		CHECK(second->lineBreaker.IsClosed());
	}
	SUBCASE("values it can't have are refused") {
		vehicle first{tank, 0.0, "test", 1};
		REQUIRE(first->GensetFuel(20.0));
		auto entry{state_of(first.physics())};
		entry.set("gensetfuel", 80.0);
		entry.set("gensetfault", 7);
		entry.set("tractionmode", 2);
		snapshot::take_refusals();
		vehicle second{tank, 0.0, "test", 1};
		snapshot::apply_mover(second.physics(), through_text(entry));
		// more than the tank holds is a full tank, a fault or a selector position it hasn't is left as it was
		CHECK(second->Genset.fuel_level == 50.0);
		CHECK(second->Genset.fault == physics::genset_device::fault_t::none);
		CHECK_FALSE(second->GensetSelected());
		CHECK(snapshot::take_refusals().size() == 3);
	}
}

TEST_CASE("genset: a vehicle without one has none of its keys in a snapshot") {
	vehicle dragon6{dragon(), 0.0, "plain", 1};
	auto const saved{state_of(dragon6.physics())};
	for (auto const *key : {"genset", "gensetcranking", "gensettimer", "gensettarget", "gensetrevolutions", "gensetvoltage", "gensetfuel", "gensetfuelused", "gensetfault", "tractionmode"}) {
		CAPTURE(key);
		CHECK_FALSE(saved.has(key));
	}
}

TEST_CASE("genset: the smoke fill follows the genset") {
	vehicle dragon6{dragon_genset(), 0.0, "test", 1};
	auto &cab{dragon6.physics()};
	wake(cab);
	REQUIRE(cab.TractionModeSwitch(traction_mode::genset));
	run(dragon6, 2.0);
	CHECK(cab.diesel.fill == 0.0);
	cab.GensetSwitch(true);
	run(dragon6, 4.0);
	REQUIRE(cab.Genset.is_cranking);
	CHECK(cab.diesel.fill == 0.0);
	REQUIRE(start_on_genset(dragon6));
	run(dragon6, 5.0);
	auto const idle{cab.diesel.fill};
	CHECK(idle >= 0.2);
	notch_up(cab);
	auto loaded{0.0};
	for (auto step_count = 0L; step_count < 3000; ++step_count) {
		step(dragon6, step_count);
		loaded = std::max(loaded, cab.diesel.fill);
	}
	CHECK(loaded > idle + 0.2);
	CHECK(loaded <= 1.0);
	while (cab.DecMainCtrl(2)) {
		// down to zero
	}
	cab.GensetSwitch(false);
	run(dragon6, 1.0);
	CHECK(cab.diesel.fill == 0.0);
}

TEST_CASE("genset: on the catenary the fill and the fuel stay at zero") {
	vehicle dragon6{dragon_genset(), 0.0, "test", 1};
	auto &cab{dragon6.physics()};
	REQUIRE(test::start_up(test::driving(dragon6), wire));
	test::release_brakes(cab);
	notch_up(cab);
	for (auto step_count = 0L; step_count < 6000; ++step_count) {
		step(dragon6, step_count, wire);
		REQUIRE(cab.diesel.fill == 0.0);
		REQUIRE(cab.Genset.fuel_used == 0.0);
		REQUIRE(cab.Genset.output == 0.0);
	}
	CHECK(cab.Vel > 20.0);
}

TEST_CASE("genset: the cab shows nothing of it on a vehicle without one") {
	for (auto const *path : {"e6act_v2/e6acta", "br285_v1/br285", "4e_v1/4e"}) {
		CAPTURE(path);
		vehicle other{definition::fiz(path), 0.0, "plain", 1};
		auto const shown{genset::shown(other.physics())};
		CHECK_FALSE(shown.running);
		CHECK_FALSE(shown.starting);
		CHECK_FALSE(shown.fuel_reserve);
		CHECK_FALSE(shown.fault);
		CHECK_FALSE(shown.on_genset);
		CHECK_FALSE(shown.on_catenary);
	}
}

TEST_CASE("genset: the lamps of the cab follow the genset and the selector") {
	vehicle dragon6{dragon_genset().set("Power", "GensetFuelCapacity", 100), 0.0, "test", 1};
	auto &cab{dragon6.physics()};
	wake(cab);
	auto shown{genset::shown(cab)};
	CHECK(shown.on_catenary);
	CHECK_FALSE(shown.on_genset);
	CHECK_FALSE(shown.running);
	CHECK_FALSE(shown.starting);
	REQUIRE(cab.TractionModeSwitch(traction_mode::genset));
	cab.GensetSwitch(true);
	run(dragon6, 2.0);
	shown = genset::shown(cab);
	CHECK(shown.on_genset);
	CHECK_FALSE(shown.on_catenary);
	CHECK(shown.starting);
	CHECK_FALSE(shown.running);
	run(dragon6, 8.0);
	shown = genset::shown(cab);
	CHECK_FALSE(shown.starting);
	CHECK(shown.running);
	CHECK_FALSE(shown.fuel_reserve);
	CHECK_FALSE(shown.fault);
	// the reserve: a tenth of the tank
	REQUIRE(cab.GensetFuel(10.5));
	CHECK_FALSE(genset::shown(cab).fuel_reserve);
	REQUIRE(cab.GensetFuel(9.5));
	CHECK(genset::shown(cab).fuel_reserve);
	// out of fuel: the fault
	REQUIRE(cab.GensetFuel(0.001));
	run(dragon6, 2.0);
	shown = genset::shown(cab);
	CHECK(shown.fault);
	CHECK_FALSE(shown.running);
	CHECK(shown.fuel_reserve);
}

TEST_CASE("genset: the sound follows the revolutions and the load") {
	physics::genset_device genset;
	genset.power = 520.0;
	genset.revolutions_idle = 700.0 / 60.0;
	genset.revolutions_max = 1800.0 / 60.0;
	CHECK(genset.sound_rpm() == 0.0);
	CHECK(genset.sound_share() == 0.0);
	genset.revolutions = genset.revolutions_idle;
	CHECK(genset.sound_rpm() == doctest::Approx(700.0));
	CHECK(genset.sound_share() == doctest::Approx(0.75 * 700.0 / 1800.0));
	genset.revolutions = genset.revolutions_max;
	genset.output = 520.0;
	CHECK(genset.sound_rpm() == doctest::Approx(1800.0));
	CHECK(genset.sound_share() == doctest::Approx(1.0));
}

namespace {

// the electrodynamic brake by the train brake on the genset, at 40 km/h held [kN]
double genset_braking(vehicle &Vehicle) {
	auto &cab{Vehicle.physics()};
	cab.BrakeLevelSet(cab.brakes.driverValve->GetPos(bh_FB));
	for (auto index = 0; index < 3000; ++index) {
		cab.SetSpeedForTest(40.0);
		step(Vehicle, index);
	}
	return -cab.Ft() / 1000.0;
}

} // namespace

TEST_CASE("genset: a multi-system vehicle has the values of Power: and Engine: on it, not those of its last wire") {
	vehicle plain{dragon_genset(), 0.0, "plain", 1};
	REQUIRE(start_on_genset(plain));
	auto const expected{genset_braking(plain)};
	REQUIRE(expected > 100.0);
	auto const definition{dragon_genset()
	                          .set("SupplySystem1", "Volt", 15000).set("SupplySystem1", "MinV", 10500).set("SupplySystem1", "MaxVoltage", 18500).set("SupplySystem1", "PhRes", 0)
	                          .set("SupplySystem4", "Volt", 1500).set("SupplySystem4", "MinV", 1000).set("SupplySystem4", "MaxVoltage", 1950).set("SupplySystem4", "Delta", "Yes")};
	for (auto const voltage : {1500.0, 15000.0}) {
		CAPTURE(voltage);
		vehicle locomotive{definition, 0.0, "test", 1};
		auto &cab{locomotive.physics()};
		REQUIRE(test::start_up(test::driving(locomotive), {0.15, 0.0, voltage}));
		REQUIRE(cab.SupplySystemsFitted().NominalVoltage() == voltage);
		cab.MainSwitch(false);
		CHECK(start_on_genset(locomotive));
		run(locomotive, 5.0);
		CHECK(cab.lineBreaker.IsClosed());
		CHECK(cab.TractionSupplyTripVoltage() == plain->TractionSupplyTripVoltage());
		CHECK(cab.SupplySystemsFitted().Active() == physics::SupplySystems::none);
		CHECK(genset_braking(locomotive) == doctest::Approx(expected).epsilon(0.001));
		// and the system of the wire again, off the genset
		cab.MainSwitch(false);
		cab.TractionModeSwitch(traction_mode::catenary);
		run(locomotive, 1.0, {0.15, 0.0, voltage});
		CHECK(cab.SupplySystemsFitted().NominalVoltage() == voltage);
	}
}
