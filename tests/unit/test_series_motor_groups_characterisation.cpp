#include "stdafx.h"

#include "doctest.h"

#include "physics/components/groupedmotors/seriesmotorgroups.h"

#include <bit>
#include <cmath>
#include <cstdint>
#include <format>

// pins SeriesMotorGroups::Update for groups without the fields ahead of the armatures: over a grid of groupings, field
// shunting stages, closed contactors, motor speeds, relays and blowers, stepped a few times. the currents, voltages, moments,
// temperatures, relays and the generator's last voltage are folded into one hash of their bits

namespace {

class LinearSource : public physics::VoltageSource {
  public:
	double Voltage(double const Current) const override { return 620.0 - 0.05 * Current; }
	double Slope(double const) const override { return -0.05; }
	double OpenVoltage() const override { return 620.0; }
};

struct fingerprint {
	std::uint64_t hash{14695981039346656037ULL};
	void add(double const Value) {
		// rounded, so that the libm of another compiler does not change the last bits
		hash ^= std::bit_cast<std::uint64_t>(static_cast<std::int64_t>(std::llround(Value * 1e4)));
		hash *= 1099511628211ULL;
	}
	void add(bool const Value) { add(Value ? 1.0 : 2.0); }
};

physics::SeriesMotor make_motor() {
	physics::SeriesMotor motor;
	motor.config.fluxSaturation = 0.9;
	motor.config.fluxKnee = 300.0;
	motor.config.fluxSlope = 0.0004;
	motor.config.armatureReaction = 0.05;
	motor.config.resistance = 0.12;
	motor.config.idleLoss = 6000.0;
	motor.config.loadLoss = 4000.0;
	motor.config.ratedSpeed = 600.0;
	motor.config.ratedCurrent = 800.0;
	return motor;
}

// one case of the grid: the set of groups, which of them are closed, the stage, the speed of the motors and the blowers
struct grid_case {
	int groups;
	bool byBogie;
	double overcurrent;
	double slipVoltage;
	unsigned closed;
	int stage;
	double speed;
	bool blowers;
};

void run_case(grid_case const &Case, fingerprint &Print) {
	LinearSource const source;
	auto const motor{make_motor()};
	physics::SeriesMotorGroups groups;
	groups.config.groups = Case.groups;
	groups.config.inSeries = 2;
	groups.config.byBogie = Case.byBogie;
	groups.config.fieldShares = {1.0, 0.6, 0.4};
	groups.config.overcurrent = Case.overcurrent;
	groups.config.slipVoltage = Case.slipVoltage;
	REQUIRE(groups.IsDefined());
	physics::SeriesMotorGroups::Inputs in;
	for (std::size_t motorIndex = 0; motorIndex < groups.Motors(); ++motorIndex)
		in.omega[motorIndex] = Case.speed * (1.0 + 0.04 * static_cast<double>(motorIndex % 3));
	for (std::size_t group = 0; group < physics::SeriesMotorGroups::maxGroups; ++group)
		in.closed[group] = ((Case.closed >> group) & 1U) != 0;
	in.stage = Case.stage;
	in.blowers = Case.blowers;
	in.dt = 0.1;
	for (int step = 0; step < 8; ++step) {
		in.ambient = 15.0 + step;
		auto const result{groups.Update(in, source, motor)};
		Print.add(result.current);
		Print.add(result.voltage);
		for (auto const moment : result.moments)
			Print.add(moment);
		Print.add(groups.IsSlipping());
		Print.add(groups.IsAnyTripped());
		for (std::size_t group = 0; group < physics::SeriesMotorGroups::maxGroups; ++group) {
			Print.add(groups.Current(group));
			Print.add(groups.SlipVoltage(group));
			Print.add(groups.IsTripped(group));
		}
		auto const state{groups.Save()};
		for (auto const temperature : state.temperatures)
			Print.add(temperature);
		Print.add(state.voltage);
	}
}

// the speeds and the blowers of one stage of one set of closed groups; the number of the cases run
int run_speeds(grid_case Case, fingerprint &Print) {
	int cases{0};
	for (auto const speed : {0.0, 60.0, 180.0}) {
		for (auto const blowers : {false, true}) {
			Case.speed = speed;
			Case.blowers = blowers;
			run_case(Case, Print);
			++cases;
		}
	}
	return cases;
}

// the closed groups and the stages of one set of groups
int run_closed(grid_case Case, fingerprint &Print) {
	int cases{0};
	for (unsigned closed = 0; closed < (1U << Case.groups); ++closed) {
		for (auto const stage : {0, 1, 2}) {
			Case.closed = closed;
			Case.stage = stage;
			cases += run_speeds(Case, Print);
		}
	}
	return cases;
}

// the overcurrent settings and the slip voltages of one set of groups
int run_settings(int const Groups, bool const ByBogie, fingerprint &Print) {
	int cases{0};
	for (auto const overcurrent : {0.0, 1500.0}) {
		for (auto const slip : {0.0, 20.0}) {
			cases += run_closed(grid_case{Groups, ByBogie, overcurrent, slip, 0U, 0, 0.0, false}, Print);
		}
	}
	return cases;
}

} // namespace

TEST_CASE("series motor groups: the step of groups with the fields behind the armatures over a grid") {
	fingerprint print;
	int cases{0};
	for (auto const groups : {2, 3}) {
		for (auto const byBogie : {false, true}) {
			cases += run_settings(groups, byBogie, print);
		}
	}
	CHECK(cases == 1728);
	CHECK(std::format("{:016x}", print.hash) == "bec382af7bfeca6d");
}

TEST_CASE("series motor groups: an undefined group set or no time does nothing") {
	LinearSource const source;
	auto const motor{make_motor()};
	physics::SeriesMotorGroups groups;
	physics::SeriesMotorGroups::Inputs in;
	in.dt = 0.1;
	auto result{groups.Update(in, source, motor)};
	CHECK(result.current == 0.0);
	CHECK(result.voltage == 0.0);
	groups.config.groups = 2;
	groups.config.inSeries = 2;
	in.dt = 0.0;
	result = groups.Update(in, source, motor);
	CHECK(result.current == 0.0);
	CHECK(result.voltage == 0.0);
}
