#include "stdafx.h"
#include "doctest.h"
#include "consist.h"
#include "drive.h"
#include "real_vehicles.h"

#include "physics/brakes.h"
#include "physics/consistbraking.h"

#include <algorithm>
#include <bit>
#include <cmath>
#include <cstdint>
#include <format>
#include <string>
#include <vector>

// the real vehicles with induction motors and none of the keys a vehicle can have of its own (PhRes, ResistorFansByCurrent,
// SupplySystem1:, EimEDLevel:, LineCurrentLimit, MredWeight): started up, run at full power and braked in full under a wire that
// takes the energy, one that doesn't, one whose voltage answers the current and ones out of the range of the vehicle. what they
// do is kept as a hash of the numbers of every second, rounded: the keys of one vehicle don't change the others. the last bits
// depend on the compiler, so the test doesn't check them; its message has a hash of every bit of every step, to compare two
// builds of one compiler by

using test::definition;
using test::vehicle;

namespace {

class fingerprint {
public:
	void add(std::uint64_t Value) {
		for (auto byte = 0; byte < 8; ++byte) {
			m_hash ^= Value & 0xff;
			m_hash *= 1099511628211ULL;
			Value >>= 8;
		}
	}
	void add(double const Value) { add(std::bit_cast<std::uint64_t>(Value)); }
	void rounded(double const Value) { add(static_cast<std::uint64_t>(std::llround(Value))); }
	std::uint64_t value() const { return m_hash; }

private:
	std::uint64_t m_hash{14695981039346656037ULL};
};

enum class wire {
	taking, // the voltage it's started up at
	full, // over the highest voltage of the vehicle, under its overvoltage trip
	low, // under the lowest voltage of the vehicle
	over, // over its overvoltage trip
	answering // up with the current given back, down with the one taken
};

enum class braking {
	valve, // of the driver, in full
	local,
	controller // at its lowest position
};

struct run_result {
	bool ready{false};
	double top_speed{0.0}; // [km/h]
	double most_braking{0.0}; // of the electrodynamic brake [kN]
	bool tripped{false}; // the line breaker opened
	double fans{0.0}; // how long the fans of the resistors ran [s]
	std::uint64_t rounded{0};
	std::uint64_t bits{0};
};

// a train under its wire, and what its run has given so far
struct train_state {
	test::consist train;
	std::vector<physics::Vehicle *> cars; // the first one with the driver
	physics::ConsistBrakeBlending blending; // of a unit, as the game runs it from the vehicle with the driver
	test::track line;
	wire kind{wire::taking};
	double voltage{0.0}; // the train is started up at [V]
	double resistance{0.0}; // of the wire which answers the current [Ohm]
	run_result result;
	fingerprint bits;
	fingerprint rounded;
};

void record_step(train_state &State, physics::Vehicle const &Car, bool const Driven) {
	auto const &motors{Car.inductionMotor.state};
	auto const &brake{Car.brakes.electrodynamic};
	for (auto const value : {Car.V(), Car.AccS(), Car.Ft(), Car.Fb(), Car.Itot, Car.Im, Car.Vadd, Car.EngineVoltage, Car.EnginePower, Car.TotalMassxg, Car.inductionMotor.forceShare, motors.lineCurrent,
	                         motors.torqueCurrent, motors.fieldCurrent, motors.linkVoltage, motors.voltage, motors.electricalPower, motors.mechanicalPower, motors.powerLimit, motors.maxForce,
	                         motors.fullForce, motors.force, motors.forceDemand, Car.brakes.cylinderPressure, brake.resistorFansTimer}) {
		State.bits.add(value);
	}
	State.bits.add(static_cast<std::uint64_t>((brake.resistorFansRunning ? 1 : 0) + (Car.lineBreaker.IsClosed() ? 2 : 0) + (brake.on ? 4 : 0)));
	auto &result{State.result};
	result.tripped = result.tripped || (Driven && false == Car.lineBreaker.IsClosed());
	result.top_speed = std::max(result.top_speed, Car.Vel);
	result.fans += brake.resistorFansRunning ? 0.01 : 0.0;
	if (Car.inductionMotor.forceShare < 0.0) {
		result.most_braking = std::max(result.most_braking, -Car.Ft() / 1000.0);
	}
}

void record_second(train_state &State, physics::Vehicle const &Car) {
	for (auto const value : {Car.Vel * 10.0, Car.Ft() / 100.0, Car.Itot, Car.brakes.cylinderPressure * 100.0, Car.brakes.electrodynamic.resistorFansRunning ? 1.0 : 0.0}) {
		State.rounded.rounded(value);
	}
}

void go(train_state &State, double const Seconds) {
	auto &cab{*State.cars.front()};
	for (auto step = 0; step < Seconds * 100; ++step) {
		if (State.kind == wire::answering) {
			State.line.voltage = State.voltage * (cab.Itot < 0.0 ? 1.083 : 1.0) - State.resistance * cab.Itot;
		}
		State.train.step(State.line);
		if (State.cars.size() > 1) {
			State.blending.Update(cab, State.cars, {}, 0.01);
		}
		if (step % 100 == 0 && cab.SecuritySystem.is_blinking()) {
			cab.SecuritySystemReset();
		}
		for (auto const *car : State.cars) {
			record_step(State, *car, car == &cab);
			if (step % 100 == 99) {
				record_second(State, *car);
			}
		}
	}
}

run_result run(std::vector<definition> const &Cars, braking const Brake, wire const Wire, double const Voltage, double const Resistance) {
	train_state state;
	state.line = {0.3, 0.0, Voltage};
	state.kind = Wire;
	state.voltage = Voltage;
	state.resistance = Resistance;
	for (auto const &car : Cars) {
		state.cars.emplace_back(&state.train.add(car, state.train.size() == 0 ? 1 : 0).physics());
	}
	auto &cab{*state.cars.front()};
	auto const driver{test::driving(state.train)};
	state.result.ready = test::start_up(driver, state.line);
	test::release_brakes(cab);
	go(state, 20.0); // the brakes let go
	for (auto turn = 0; turn < 3 && cab.DirActive <= 0; ++turn) {
		cab.DirectionForward();
	}
	for (auto notch = 0; notch < 60 && false == cab.IsMainCtrlMaxPowerPos(); ++notch) {
		cab.IncMainCtrl(1);
	}
	go(state, 45.0);
	if (Wire == wire::full) {
		state.line.voltage = cab.EnginePowerSource.CollectorParameters.MaxV + 50.0;
	}
	else if (Wire == wire::low) {
		state.line.voltage = cab.EnginePowerSource.CollectorParameters.MinV - 50.0;
	}
	else if (Wire == wire::over) {
		state.line.voltage = cab.EnginePowerSource.CollectorParameters.MaxV + 250.0;
	}
	for (auto notch = 0; notch < 60 && cab.DecMainCtrl(1); ++notch) {
	}
	go(state, 3.0);
	if (Brake == braking::valve) {
		cab.BrakeLevelSet(cab.brakes.driverValve->GetPos(bh_FB));
	}
	else if (Brake == braking::local) {
		cab.IncLocalBrakeLevel(LocalBrakePosNo);
	}
	go(state, 40.0);
	state.result.rounded = state.rounded.value();
	state.result.bits = state.bits.value();
	return state.result;
}

struct expected {
	std::uint64_t taking;
	std::uint64_t full;
	std::uint64_t answering;
	std::uint64_t low;
	std::uint64_t over;
};

struct train_run {
	std::vector<std::string> cars;
	braking brake;
	expected hashes;
};

std::vector<train_run> const &trains() {
	static std::vector<train_run> const result{
	    {{"e186_v2/eu47"}, braking::valve, {0x949e820cdcc2c3f8, 0x6b2b099bad9b2890, 0xd2a002d0e5162a44, 0x85743d6c1731c110, 0x5a2ca0d01a485209}},
	    {{"e6act_v2/e6acta"}, braking::valve, {0xfa0ec35ae47b9e04, 0x1b3b0875d8e31c6b, 0x1f52aa601f5f9dd9, 0x7e3940a8e2686eb0, 0x7e3940a8e2686eb0}},
	    {{"vectron_v1/wariant_7w"}, braking::valve, {0xfd460135b930aabc, 0xbc3e658a4a74bd8b, 0xd7a7af3d8d3e7911, 0x75284d2b2d5f2da8, 0x75284d2b2d5f2da8}},
	    {{"elf_v1/21we-a", "elf_v1/21we-b", "elf_v1/21we-c"}, braking::controller, {0x06adb112fb0e5b4d, 0xec2df5225fe63665, 0x6e40c8a244ac6635, 0x1cd4281de3fb851c, 0x1cd4281de3fb851c}},
	    {{"elf_v1/22wec-a", "elf_v1/21we-b", "elf_v1/21we-c"}, braking::controller, {0x9759334c5d4f8d14, 0x40bea9f9e8c9b5b0, 0x60af54ed4afc2432, 0x415839b9017a94af, 0x415839b9017a94af}},
	    {{"impuls_v1/31we-a_pr", "impuls_v1/31we-b_pr", "impuls_v1/31we-c_pr", "impuls_v1/31we-d_pr"}, braking::local, {0x18120320829a6b0f, 0xe0ad926e78305fc8, 0x42cc854519799da1, 0xa6edb5c0b1c8c216, 0xa6edb5c0b1c8c216}},
	};
	return result;
}

void check_run(std::string const &Name, run_result const &Result, wire const Wire, std::uint64_t const Hash) {
	MESSAGE(std::format("{}: ready {}, {:.1f} km/h, ED {:.1f} kN, fans {:.1f} s, tripped {}, rounded 0x{:016x}, bits 0x{:016x}", Name, Result.ready, Result.top_speed, Result.most_braking, Result.fans, Result.tripped, Result.rounded, Result.bits));
	CHECK(Result.ready);
	CHECK(Result.top_speed > 10.0);
	CHECK((Result.most_braking > 10.0 || Wire == wire::low || Wire == wire::over));
	CHECK(Result.rounded == Hash);
}

void check(std::string const &Name, std::vector<definition> const &Cars, braking const Brake, double const Voltage, double const Resistance, expected const &Expected) {
	check_run(Name + " taking", run(Cars, Brake, wire::taking, Voltage, Resistance), wire::taking, Expected.taking);
	check_run(Name + " full", run(Cars, Brake, wire::full, Voltage, Resistance), wire::full, Expected.full);
	check_run(Name + " answering", run(Cars, Brake, wire::answering, Voltage, Resistance), wire::answering, Expected.answering);
	check_run(Name + " low", run(Cars, Brake, wire::low, Voltage, Resistance), wire::low, Expected.low);
	check_run(Name + " over", run(Cars, Brake, wire::over, Voltage, Resistance), wire::over, Expected.over);
}

} // namespace

TEST_CASE("induction run: the real vehicles with induction motors, none of the keys, as they always ran") {
	for (auto const &train : trains()) {
		std::vector<definition> cars;
		for (auto const &car : train.cars) {
			cars.emplace_back(definition::fiz(car));
		}
		CAPTURE(train.cars.front());
		check(train.cars.front(), cars, train.brake, 3000.0, 0.3, train.hashes);
	}
}

TEST_CASE("induction run: every real vehicle with induction motors is in one of the runs") {
	for (auto const &name : test::real_vehicles()) {
		if (vehicle probe{definition::fiz(name)}; probe->EngineType != TEngineType::ElectricInductionMotor || probe->Power <= 0.0) {
			continue;
		}
		CAPTURE(name);
		CHECK(std::ranges::any_of(trains(), [&name](train_run const &Train) { return std::ranges::find(Train.cars, name) != Train.cars.end(); }));
	}
}

TEST_CASE("induction run: a vehicle of 750 V, none of the keys") {
	check("750 V", {definition::fiz("e6act_v2/e6acta").set("Power", "MinV", 400).set("Power", "MaxVoltage", 900).set("Engine", "Uzmax", 600).set("Engine", "Uzh", 600)}, braking::valve, 750.0, 0.01, {0xbce882fcad7e03b8, 0xf729d33c74a7fdd0, 0x1ede0842c4d65a5c, 0xbf86c0e0aa56b23a, 0x6278cabe07e9dda5});
}
