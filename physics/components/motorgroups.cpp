/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "physics/components/motorgroups.h"

#include <algorithm>
#include <cmath>

namespace
{

constexpr int iterations{40};
constexpr double currentTolerance{1e-6}; // of the balance of a group [V]
constexpr double voltageTolerance{1e-6}; // of the balance of the generator [V]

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
	double voltage(double const Current) const
	{
		return inductanceRate * (Current - previous) + motor->Flux(Current, fieldShare) * omega + resistance * Current + motors * motor->BrushDrop(Current);
	}
	// its slope by the current [ohm]
	double slope(double const Current) const
	{
		auto const cosh{std::cosh(Current / physics::SeriesMotor::brushCurrent)};
		return inductanceRate + std::copysign(motor->FluxSlope(Current, fieldShare), Current) * omega + resistance +
		       motors * motor->config.brushDrop / physics::SeriesMotor::brushCurrent / (cosh * cosh);
	}
	// the current the group takes at the voltage [A], looked for from Start
	double current(double const Voltage, double const Start) const
	{
		if (voltage(physics::MotorGroups::leastCurrent) >= Voltage)
		{
			return physics::MotorGroups::leastCurrent;
		}
		auto low{physics::MotorGroups::leastCurrent};
		auto high{physics::MotorGroups::mostCurrent};
		auto x{std::clamp(Start, low, high)};
		for (int i = 0; i < iterations; ++i)
		{
			auto const error{voltage(x) - Voltage};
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

// the groups on the generator at a step
struct CircuitBalance
{
	std::array<GroupBalance, physics::MotorGroups::maxGroups> groups{};
	std::array<bool, physics::MotorGroups::maxGroups> closed{};
	std::array<double, physics::MotorGroups::maxGroups> currents{};
	std::size_t count{0};
	physics::CompoundGenerator const *generator{nullptr};
	double generatorRpm{0.0};

	int closedCount() const { return static_cast<int>(std::ranges::count(closed.begin(), closed.begin() + count, true)); }
	// the currents of the groups at the voltage; their sum [A] and the slope of the sum by the voltage [1/ohm]
	double take(double const Voltage, double &Conductance)
	{
		auto sum{0.0};
		Conductance = 0.0;
		for (std::size_t g = 0; g < count; ++g)
		{
			if (false == closed[g])
			{
				currents[g] = 0.0;
				continue;
			}
			currents[g] = groups[g].current(Voltage, currents[g]);
			sum += currents[g];
			if (currents[g] > physics::MotorGroups::leastCurrent)
			{
				Conductance += 1.0 / std::max(groups[g].slope(currents[g]), 1e-9);
			}
		}
		return sum;
	}
	// the voltage at which the generator gives what the groups take [V], looked for from Start
	double solve(double const Start)
	{
		auto const carried{closedCount()};
		auto low{generator->TerminalVoltage(generatorRpm, physics::MotorGroups::mostCurrent * carried)};
		auto high{generator->TerminalVoltage(generatorRpm, physics::MotorGroups::leastCurrent * carried)};
		auto x{std::clamp(Start, low, high)};
		for (int i = 0; i < iterations; ++i)
		{
			auto conductance{0.0};
			auto const sum{take(x, conductance)};
			auto const error{x - generator->TerminalVoltage(generatorRpm, sum)};
			if (std::abs(error) < voltageTolerance)
			{
				return x;
			}
			(error > 0.0 ? high : low) = x;
			// the generator's voltage falls with the current, the groups' currents rise with the voltage
			auto const gradient{1.0 - (generator->EmfSlope(generatorRpm, sum) - generator->ArmatureResistance()) * conductance};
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

double physics::MotorGroups::FieldShare(int const Stage) const
{
	if (config.fieldShares.empty())
	{
		return 1.0;
	}
	return config.fieldShares[static_cast<std::size_t>(std::clamp(Stage, 0, Stages()))];
}

double physics::MotorGroups::GreatestCurrent() const
{
	return *std::ranges::max_element(currents);
}

bool physics::MotorGroups::IsAnyTripped() const
{
	return std::ranges::any_of(tripped, [](bool const Tripped) { return Tripped; });
}

void physics::MotorGroups::Restore(State const &Saved)
{
	currents = Saved.currents;
	temperatures = Saved.temperatures;
	tripped = Saved.tripped;
	lastVoltage = Saved.voltage;
}

physics::MotorGroups::Result physics::MotorGroups::Update(Inputs const &In, CompoundGenerator const &Generator, SeriesMotor const &Motor)
{
	Result result;
	if (false == IsDefined() || In.dt <= 0.0)
	{
		return result;
	}
	auto const groupCount{static_cast<std::size_t>(config.groups)};
	auto const places{static_cast<std::size_t>(config.inSeries)};
	auto const fieldShare{FieldShare(In.stage)};
	CircuitBalance balance;
	balance.count = groupCount;
	balance.generator = &Generator;
	balance.generatorRpm = In.generatorRpm;
	for (std::size_t g = 0; g < groupCount; ++g)
	{
		auto &group{balance.groups[g]};
		group.motor = &Motor;
		group.fieldShare = fieldShare;
		group.inductanceRate = config.inSeries * Motor.config.inductance / In.dt;
		group.previous = In.closed[g] ? currents[g] : 0.0;
		group.motors = config.inSeries;
		for (std::size_t place = 0; place < places; ++place)
		{
			auto const motor{MotorOf(g, place)};
			group.resistance += Motor.Resistance(fieldShare, temperatures[motor]);
			group.omega += In.omega[motor];
		}
		balance.closed[g] = In.closed[g];
		balance.currents[g] = group.previous;
	}
	if (balance.closedCount() > 0)
	{
		result.voltage = balance.solve(lastVoltage);
	}
	else
	{
		// nothing on the generator: its voltage is its electromotive force
		balance.currents.fill(0.0);
		result.voltage = Generator.Emf(In.generatorRpm, 0.0);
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
			auto const voltage{Motor.Flux(current, fieldShare) * In.omega[motor] + Motor.Resistance(fieldShare, temperatures[motor]) * current + Motor.BrushDrop(current)};
			least = place == 0 ? voltage : std::min(least, voltage);
			most = place == 0 ? voltage : std::max(most, voltage);
			result.moments[motor] = Motor.Moment(current, In.omega[motor], fieldShare);
			temperatures[motor] = Motor.Heat(temperatures[motor], current, fieldShare, In.ambient, In.blowers, In.dt);
		}
		slipVoltages[g] = In.closed[g] ? 0.5 * (most - least) : 0.0;
		slipping = slipping || (config.slipVoltage > 0.0 && slipVoltages[g] > config.slipVoltage);
		if (In.closed[g] && config.overcurrent > 0.0 && std::abs(current) > config.overcurrent)
		{
			tripped[g] = true;
		}
	}
	result.emf = Generator.Emf(In.generatorRpm, result.current);
	return result;
}
