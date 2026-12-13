/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "physics/components/sp32/motorgroups.h"

#include <algorithm>
#include <cmath>

namespace
{

constexpr int iterations{40};
constexpr double currentTolerance{1e-6}; // of the balance of a group [V]
constexpr double voltageTolerance{1e-6}; // of the balance of the alternator [V]

// the balance of the voltages of a group of motors in series at a step: the same current through them all
struct GroupBalance
{
	physics::SeriesMotor const *motor{nullptr};
	double fieldShare{1.0};
	double inductanceRate{0.0}; // the inductance of the group over the step [ohm]
	double previous{0.0}; // the current before the step [A]
	double resistance{0.0}; // of the circuits of its motors together [ohm]
	double omega{0.0}; // the angular speeds of its motors together [rad/s]
	int motors{1};

	// the voltage the group takes at the current [V]
	double voltage(double const current) const
	{
		return inductanceRate * (current - previous) + motor->Flux(current, fieldShare) * omega + resistance * current + motors * motor->BrushDrop(current);
	}
	// its slope by the current [ohm]
	double slope(double const current) const
	{
		auto const cosh{std::cosh(current / physics::SeriesMotor::brushCurrent)};
		return inductanceRate + motor->FluxSlope(current, fieldShare) * omega + resistance +
		       motors * motor->config.brushDrop / physics::SeriesMotor::brushCurrent / (cosh * cosh);
	}
	// the current the group takes at the voltage [A], looked for from Start
	double current(double const target, double const start) const
	{
		if (voltage(physics::sp32::MotorGroups::leastCurrent) >= target)
		{
			return physics::sp32::MotorGroups::leastCurrent;
		}
		auto low{physics::sp32::MotorGroups::leastCurrent};
		auto high{physics::sp32::MotorGroups::mostCurrent};
		auto x{std::clamp(start, low, high)};
		for (int i = 0; i < iterations; ++i)
		{
			auto const error{voltage(x) - target};
			if (std::abs(error) < currentTolerance)
			{
				return x;
			}
			(error > 0.0 ? high : low) = x;
			auto const gradient{slope(x)};
			auto next{gradient > 0.0 ? x - error / gradient : low};
			if (next <= low || next >= high)
			{
				next = 0.5 * (low + high);
			}
			x = next;
		}
		return x;
	}
};

// the groups on the alternator at a step
struct CircuitBalance
{
	std::array<GroupBalance, physics::sp32::MotorGroups::maxGroups> groups{};
	std::array<bool, physics::sp32::MotorGroups::maxGroups> closed{};
	std::array<double, physics::sp32::MotorGroups::maxGroups> currents{};
	std::size_t count{0};
	physics::sp32::RectifiedAlternator const *alternator{nullptr};
	double alternatorRpm{0.0};
	double excitation{0.0};

	int closedCount() const { return static_cast<int>(std::ranges::count(closed.begin(), closed.begin() + count, true)); }
	// the currents of the groups at the voltage; their sum [A] and the slope of the sum by the voltage [1/ohm]
	double take(double const voltage, double &conductance)
	{
		auto sum{0.0};
		conductance = 0.0;
		for (std::size_t g = 0; g < count; ++g)
		{
			if (false == closed[g])
			{
				currents[g] = 0.0;
				continue;
			}
			currents[g] = groups[g].current(voltage, currents[g]);
			sum += currents[g];
			if (currents[g] > physics::sp32::MotorGroups::leastCurrent)
			{
				conductance += 1.0 / std::max(groups[g].slope(currents[g]), 1e-9);
			}
		}
		return sum;
	}
	// the voltage at which the alternator gives what the groups take [V], looked for from Start
	double solve(double const start)
	{
		auto const carried{closedCount()};
		auto low{alternator->Voltage(alternatorRpm, excitation, physics::sp32::MotorGroups::mostCurrent * carried)};
		auto high{alternator->Voltage(alternatorRpm, excitation, physics::sp32::MotorGroups::leastCurrent * carried)};
		auto x{std::clamp(start, low, high)};
		for (int i = 0; i < iterations; ++i)
		{
			auto conductance{0.0};
			auto const sum{take(x, conductance)};
			auto const error{x - alternator->Voltage(alternatorRpm, excitation, sum)};
			if (std::abs(error) < voltageTolerance)
			{
				return x;
			}
			(error > 0.0 ? high : low) = x;
			// the alternator's voltage falls with the current, the groups' currents rise with the voltage
			auto const gradient{1.0 - alternator->Slope(alternatorRpm, excitation, sum) * conductance};
			auto next{x - error / gradient};
			if (next <= low || next >= high)
			{
				next = 0.5 * (low + high);
			}
			x = next;
		}
		auto conductance{0.0};
		take(x, conductance);
		return x;
	}
};

} // namespace

double physics::sp32::MotorGroups::FieldShare(int const stage) const
{
	if (config.fieldShares.empty())
	{
		return 1.0;
	}
	return config.fieldShares[static_cast<std::size_t>(std::clamp(stage, 0, Stages()))];
}

double physics::sp32::MotorGroups::GreatestCurrent() const
{
	return *std::ranges::max_element(currents);
}

bool physics::sp32::MotorGroups::IsAnyTripped() const
{
	return std::ranges::any_of(tripped, [](bool const Tripped) { return Tripped; });
}

void physics::sp32::MotorGroups::Restore(State const &saved)
{
	currents = saved.currents;
	temperatures = saved.temperatures;
	tripped = saved.tripped;
	lastVoltage = saved.voltage;
}

physics::sp32::MotorGroups::Result physics::sp32::MotorGroups::Update(Inputs const &in, RectifiedAlternator const &alternator, SeriesMotor const &tractionMotor)
{
	Result result;
	if (false == IsDefined() || in.dt <= 0.0)
	{
		return result;
	}
	auto const groupCount{static_cast<std::size_t>(config.groups)};
	auto const places{static_cast<std::size_t>(config.inSeries)};
	auto const fieldShare{FieldShare(in.stage)};
	CircuitBalance balance;
	balance.count = groupCount;
	balance.alternator = &alternator;
	balance.alternatorRpm = in.alternatorRpm;
	balance.excitation = in.excitation;
	for (std::size_t g = 0; g < groupCount; ++g)
	{
		auto &group{balance.groups[g]};
		group.motor = &tractionMotor;
		group.fieldShare = fieldShare;
		group.inductanceRate = config.inSeries * tractionMotor.config.inductance / in.dt;
		group.previous = in.closed[g] ? currents[g] : 0.0;
		group.motors = config.inSeries;
		for (std::size_t place = 0; place < places; ++place)
		{
			auto const motor{MotorOf(g, place)};
			group.resistance += tractionMotor.Resistance(fieldShare, temperatures[motor]);
			group.omega += in.omega[motor];
		}
		balance.closed[g] = in.closed[g];
		balance.currents[g] = group.previous;
	}
	if (balance.closedCount() > 0)
	{
		result.voltage = balance.solve(lastVoltage);
	}
	else
	{
		// nothing on the alternator: the voltage it gives with no current
		balance.currents.fill(0.0);
		result.voltage = alternator.Voltage(in.alternatorRpm, in.excitation, 0.0);
	}
	lastVoltage = result.voltage;
	slipping = false;
	for (std::size_t g = 0; g < groupCount; ++g)
	{
		auto const current{balance.currents[g]};
		currents[g] = current;
		result.current += current;
		auto least{0.0};
		auto most{0.0};
		for (std::size_t place = 0; place < places; ++place)
		{
			auto const motor{MotorOf(g, place)};
			auto const voltage{tractionMotor.Flux(current, fieldShare) * in.omega[motor] + tractionMotor.Resistance(fieldShare, temperatures[motor]) * current + tractionMotor.BrushDrop(current)};
			least = place == 0 ? voltage : std::min(least, voltage);
			most = place == 0 ? voltage : std::max(most, voltage);
			result.moments[motor] = tractionMotor.Moment(current, in.omega[motor], fieldShare);
			temperatures[motor] = tractionMotor.Heat(temperatures[motor], current, fieldShare, in.ambient, in.blowers, in.dt);
		}
		slipVoltages[g] = in.closed[g] ? 0.5 * (most - least) : 0.0;
		slipping = slipping || (config.slipVoltage > 0.0 && slipVoltages[g] > config.slipVoltage);
		if (in.closed[g] && config.overcurrent > 0.0 && std::abs(current) > config.overcurrent)
		{
			tripped[g] = true;
		}
	}
	return result;
}
