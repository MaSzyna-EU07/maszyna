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

run_result run(std::vector<definition> const &Cars, braking const Brake, wire const Wire, double const Voltage, double const Resistance) {
	test::consist train;
	std::vector<physics::Vehicle *> cars;
	for (auto const &car : Cars) {
		cars.emplace_back(&train.add(car, train.size() == 0 ? 1 : 0).physics());
	}
	auto &cab{*cars.front()};
	auto const driver{test::driving(train)};
	physics::ConsistBrakeBlending blending; // of a unit, as the game runs it from the vehicle with the driver
	test::track line{0.3, 0.0, Voltage};
	run_result result;
	fingerprint bits;
	fingerprint rounded;
	result.ready = test::start_up(driver, line);
	test::release_brakes(cab);
	auto const go{[&](double const Seconds) {
		for (auto step = 0; step < Seconds * 100; ++step) {
			if (Wire == wire::answering) {
				line.voltage = Voltage * (cab.Itot < 0.0 ? 1.083 : 1.0) - Resistance * cab.Itot;
			}
			train.step(line);
			if (cars.size() > 1) {
				blending.Update(cab, cars, {}, 0.01);
			}
			if (step % 100 == 0 && cab.SecuritySystem.is_blinking()) {
				cab.SecuritySystemReset();
			}
			for (auto const *car : cars) {
				auto const &motors{car->inductionMotor.state};
				auto const &brake{car->brakes.electrodynamic};
				for (auto const value : {car->V(), car->AccS(), car->Ft(), car->Fb(), car->Itot, car->Im, car->Vadd, car->EngineVoltage, car->EnginePower, car->TotalMassxg, car->inductionMotor.forceShare, motors.lineCurrent,
				                         motors.torqueCurrent, motors.fieldCurrent, motors.linkVoltage, motors.voltage, motors.electricalPower, motors.mechanicalPower, motors.powerLimit, motors.maxForce,
				                         motors.fullForce, motors.force, motors.forceDemand, car->brakes.cylinderPressure, brake.resistorFansTimer}) {
					bits.add(value);
				}
				bits.add(static_cast<std::uint64_t>((brake.resistorFansRunning ? 1 : 0) + (car->lineBreaker.IsClosed() ? 2 : 0) + (brake.on ? 4 : 0)));
				result.tripped = result.tripped || (car == &cab && false == car->lineBreaker.IsClosed());
				result.top_speed = std::max(result.top_speed, car->Vel);
				result.fans += brake.resistorFansRunning ? 0.01 : 0.0;
				if (car->inductionMotor.forceShare < 0.0) {
					result.most_braking = std::max(result.most_braking, -car->Ft() / 1000.0);
				}
			}
			if (step % 100 == 99) {
				for (auto const *car : cars) {
					for (auto const value : {car->Vel * 10.0, car->Ft() / 100.0, car->Itot, car->brakes.cylinderPressure * 100.0, car->brakes.electrodynamic.resistorFansRunning ? 1.0 : 0.0}) {
						rounded.rounded(value);
					}
				}
			}
		}
	}};
	go(20.0); // the brakes let go
	for (auto turn = 0; turn < 3 && cab.DirActive <= 0; ++turn) {
		cab.DirectionForward();
	}
	for (auto notch = 0; notch < 60 && false == cab.IsMainCtrlMaxPowerPos(); ++notch) {
		cab.IncMainCtrl(1);
	}
	go(45.0);
	if (Wire == wire::full) {
		line.voltage = cab.EnginePowerSource.CollectorParameters.MaxV + 50.0;
	}
	else if (Wire == wire::low) {
		line.voltage = cab.EnginePowerSource.CollectorParameters.MinV - 50.0;
	}
	else if (Wire == wire::over) {
		line.voltage = cab.EnginePowerSource.CollectorParameters.MaxV + 250.0;
	}
	for (auto notch = 0; notch < 60 && cab.DecMainCtrl(1); ++notch) {
	}
	go(3.0);
	if (Brake == braking::valve) {
		cab.BrakeLevelSet(cab.brakes.driverValve->GetPos(bh_FB));
	}
	else if (Brake == braking::local) {
		cab.IncLocalBrakeLevel(LocalBrakePosNo);
	}
	go(40.0);
	result.rounded = rounded.value();
	result.bits = bits.value();
	return result;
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

void check(std::string const &Name, std::vector<definition> const &Cars, braking const Brake, double const Voltage, double const Resistance, expected const &Expected) {
	auto const one{[&](std::string const &Label, wire const Wire, std::uint64_t const Hash) {
		auto const result{run(Cars, Brake, Wire, Voltage, Resistance)};
		MESSAGE(std::format("{} {}: ready {}, {:.1f} km/h, ED {:.1f} kN, fans {:.1f} s, tripped {}, rounded 0x{:016x}, bits 0x{:016x}", Name, Label, result.ready, result.top_speed, result.most_braking, result.fans, result.tripped, result.rounded, result.bits));
		CHECK(result.ready);
		CHECK(result.top_speed > 10.0);
		CHECK((result.most_braking > 10.0 || Wire == wire::low || Wire == wire::over));
		CHECK(result.rounded == Hash);
	}};
	one("taking", wire::taking, Expected.taking);
	one("full", wire::full, Expected.full);
	one("answering", wire::answering, Expected.answering);
	one("low", wire::low, Expected.low);
	one("over", wire::over, Expected.over);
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
