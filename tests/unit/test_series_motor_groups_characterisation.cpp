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

void run_case(int const Groups, bool const ByBogie, double const Overcurrent, double const SlipVoltage, unsigned const Closed, int const Stage, double const Speed, bool const Blowers, fingerprint &Print) {
	LinearSource const source;
	auto const motor{make_motor()};
	physics::SeriesMotorGroups groups;
	groups.config.groups = Groups;
	groups.config.inSeries = 2;
	groups.config.byBogie = ByBogie;
	groups.config.fieldShares = {1.0, 0.6, 0.4};
	groups.config.overcurrent = Overcurrent;
	groups.config.slipVoltage = SlipVoltage;
	REQUIRE(groups.IsDefined());
	physics::SeriesMotorGroups::Inputs in;
	for (std::size_t motorIndex = 0; motorIndex < groups.Motors(); ++motorIndex)
		in.omega[motorIndex] = Speed * (1.0 + 0.04 * static_cast<double>(motorIndex % 3));
	for (std::size_t group = 0; group < physics::SeriesMotorGroups::maxGroups; ++group)
		in.closed[group] = ((Closed >> group) & 1U) != 0;
	in.stage = Stage;
	in.blowers = Blowers;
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

} // namespace

TEST_CASE("series motor groups: the step of groups with the fields behind the armatures over a grid") {
	fingerprint print;
	int cases{0};
	for (auto const groups : {2, 3}) {
		for (auto const byBogie : {false, true}) {
			for (auto const overcurrent : {0.0, 1500.0}) {
				for (auto const slip : {0.0, 20.0}) {
					for (unsigned closed = 0; closed < (1U << groups); ++closed) {
						for (auto const stage : {0, 1, 2}) {
							for (auto const speed : {0.0, 60.0, 180.0}) {
								for (auto const blowers : {false, true}) {
									run_case(groups, byBogie, overcurrent, slip, closed, stage, speed, blowers, print);
									++cases;
								}
							}
						}
					}
				}
			}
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
