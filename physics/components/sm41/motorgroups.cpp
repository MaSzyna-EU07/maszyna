/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "physics/components/sm41/motorgroups.h"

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
	physics::sm41::SeriesMotor const *motor{nullptr};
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
		auto const cosh{std::cosh(current / physics::sm41::SeriesMotor::brushCurrent)};
		return inductanceRate + motor->FluxSlope(current, fieldShare) * omega + resistance +
		       motors * motor->config.brushDrop / physics::sm41::SeriesMotor::brushCurrent / (cosh * cosh);
	}
	// the current the group takes at the voltage [A], looked for from Start
	double current(double const target, double const start) const
	{
		if (voltage(physics::sm41::MotorGroups::leastCurrent) >= target)
		{
			return physics::sm41::MotorGroups::leastCurrent;
		}
		auto low{physics::sm41::MotorGroups::leastCurrent};
		auto high{physics::sm41::MotorGroups::mostCurrent};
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

// the groups on the generator at a step
struct CircuitBalance
{
	std::array<GroupBalance, physics::sm41::MotorGroups::maxGroups> groups{};
	std::array<bool, physics::sm41::MotorGroups::maxGroups> closed{};
	std::array<double, physics::sm41::MotorGroups::maxGroups> currents{};
	std::size_t count{0};
	physics::sm41::CompoundGenerator const *generator{nullptr};
	double generatorRpm{0.0};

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
			if (currents[g] > physics::sm41::MotorGroups::leastCurrent)
			{
				conductance += 1.0 / std::max(groups[g].slope(currents[g]), 1e-9);
			}
		}
		return sum;
	}
	// the voltage at which the generator gives what the groups take [V], looked for from Start
	double solve(double const start)
	{
		auto const carried{closedCount()};
		auto low{generator->TerminalVoltage(generatorRpm, physics::sm41::MotorGroups::mostCurrent * carried)};
		auto high{generator->TerminalVoltage(generatorRpm, physics::sm41::MotorGroups::leastCurrent * carried)};
		auto x{std::clamp(start, low, high)};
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

// the two groups with their fields ahead of their armatures and a bridge between them, at a step: the voltage of the
// generator falls on the fields of a group (shunted or not) and its cables, then on its armatures; the bridge takes a
// current from between the fields and the armatures of the first group to those of the second. the circuit is taken at
// its balance, its time (some 40 ms) being short of a step of the simulation, and no group takes a current back
struct FieldsAheadBalance
{
	static constexpr std::size_t count{2};
	static constexpr int sweeps{40};
	static constexpr int bisections{45};
	static constexpr double mostBridgeCurrent{4000.0}; // [A]
	static constexpr double settled{0.02}; // the change of the currents in a sweep under which they are settled [A]

	struct Group
	{
		bool closed{false};
		double fieldShare{1.0}; // of the current of the group its fields keep
		double fieldResistance{0.0}; // of its fields with their shunt, and its cables [ohm]
		double armatureResistance{0.0}; // of its armatures [ohm]
		double omega{0.0}; // the angular speeds of its motors together [rad/s]
		double current{0.0}; // [A]
	};
	physics::sm41::SeriesMotor const *motor{nullptr};
	physics::sm41::CompoundGenerator const *generator{nullptr};
	double generatorRpm{0.0};
	int inSeries{1};
	double bridgeResistance{0.0}; // 0, no bridge
	std::array<Group, count> groups{};
	double bridge{0.0}; // the current of the bridge, from the first group to the second [A]

	// the current of the armatures of a group with that of its fields and of the bridge given
	double armatureCurrent(std::size_t const g, double const current, double const bridgeCurrent) const { return g == 0 ? current - bridgeCurrent : current + bridgeCurrent; }
	// the voltage on the armatures of a group [V]
	double armatureVoltage(std::size_t const g, double const current, double const bridgeCurrent) const
	{
		auto const armature{armatureCurrent(g, current, bridgeCurrent)};
		return motor->FieldFlux(groups[g].fieldShare * current) * groups[g].omega + armature * groups[g].armatureResistance + inSeries * motor->BrushDrop(armature);
	}
	// what the generator gives over what a group takes at its current [V], the other group and the bridge as they are
	double surplus(std::size_t const g, double const current) const
	{
		auto const voltage{generator->TerminalVoltage(generatorRpm, current + groups[1 - g].current)};
		return voltage - current * groups[g].fieldResistance - armatureVoltage(g, current, bridge);
	}
	void solveGroup(std::size_t const g)
	{
		auto &group{groups[g]};
		if (false == group.closed || surplus(g, 0.0) <= 0.0)
		{
			group.current = 0.0;
			return;
		}
		auto low{0.0};
		auto high{physics::sm41::MotorGroups::mostCurrent};
		for (int i = 0; i < bisections; ++i)
		{
			auto const middle{0.5 * (low + high)};
			(surplus(g, middle) > 0.0 ? low : high) = middle;
		}
		group.current = 0.5 * (low + high);
	}
	void solveBridge()
	{
		auto low{-mostBridgeCurrent};
		auto high{mostBridgeCurrent};
		for (int i = 0; i < bisections; ++i)
		{
			auto const middle{0.5 * (low + high)};
			auto const drive{armatureVoltage(0, groups[0].current, middle) - armatureVoltage(1, groups[1].current, middle) - bridgeResistance * middle};
			(drive > 0.0 ? low : high) = middle;
		}
		bridge = 0.5 * (low + high);
	}
	void solve()
	{
		for (int sweep = 0; sweep < sweeps; ++sweep)
		{
			auto const bridgeBefore{bridge};
			auto change{0.0};
			for (std::size_t g = 0; g < count; ++g)
			{
				auto const was{groups[g].current};
				solveGroup(g);
				change += std::abs(groups[g].current - was);
			}
			if (bridgeResistance > 0.0)
			{
				solveBridge();
				change += std::abs(bridge - bridgeBefore);
			}
			if (change < settled)
			{
				return;
			}
		}
	}
};

} // namespace

double physics::sm41::MotorGroups::FieldShare(int const stage) const
{
	if (config.fieldShares.empty())
	{
		return 1.0;
	}
	return config.fieldShares[static_cast<std::size_t>(std::clamp(stage, 0, Stages()))];
}

double physics::sm41::MotorGroups::GreatestCurrent() const
{
	return *std::ranges::max_element(currents);
}

bool physics::sm41::MotorGroups::IsAnyTripped() const
{
	return std::ranges::any_of(tripped, [](bool const Tripped) { return Tripped; });
}

void physics::sm41::MotorGroups::Restore(State const &saved)
{
	currents = saved.currents;
	temperatures = saved.temperatures;
	tripped = saved.tripped;
	lastVoltage = saved.voltage;
	fieldTemperatures = saved.fieldTemperatures;
	bridgeCurrent = saved.bridgeCurrent;
	bridgeTimer = saved.bridgeTimer;
}

physics::sm41::MotorGroups::Result physics::sm41::MotorGroups::updateFieldsAhead(Inputs const &in, CompoundGenerator const &mainGenerator, SeriesMotor const &tractionMotor)
{
	Result result;
	auto const places{static_cast<std::size_t>(config.inSeries)};
	FieldsAheadBalance balance;
	balance.motor = &tractionMotor;
	balance.generator = &mainGenerator;
	balance.generatorRpm = in.generatorRpm;
	balance.inSeries = config.inSeries;
	balance.bridgeResistance = in.bridgeIn ? config.bridgeResistance : 0.0;
	balance.bridge = in.bridgeIn ? bridgeCurrent : 0.0;
	for (std::size_t g = 0; g < FieldsAheadBalance::count; ++g)
	{
		auto &group{balance.groups[g]};
		auto fields{0.0};
		for (std::size_t place = 0; place < places; ++place)
		{
			auto const motor{MotorOf(g, place)};
			fields += tractionMotor.FieldResistance(fieldTemperatures[motor]);
			group.armatureResistance += tractionMotor.ArmatureResistance(temperatures[motor]);
			group.omega += in.omega[motor];
		}
		// the resistor across the fields takes its share of the current, the more the warmer the fields
		group.fieldShare = in.shunted[g] && config.fieldShuntResistance > 0.0 ? config.fieldShuntResistance / (config.fieldShuntResistance + fields) : 1.0;
		group.fieldResistance = fields * group.fieldShare + config.leadResistance;
		group.closed = in.closed[g];
		group.current = in.closed[g] ? currents[g] : 0.0;
	}
	balance.solve();

	auto const ambientRating{SeriesMotor::ratingAmbient};
	auto const ratedCurrent{tractionMotor.config.ratedCurrent};
	auto const fieldRise{tractionMotor.config.fieldTemperatureRise > 0.0 ? tractionMotor.config.fieldTemperatureRise : tractionMotor.config.temperatureRise};
	for (std::size_t g = 0; g < FieldsAheadBalance::count; ++g)
	{
		auto const &group{balance.groups[g]};
		auto const armature{balance.armatureCurrent(g, group.current, balance.bridge)};
		auto const field{group.fieldShare * group.current};
		currents[g] = group.current;
		armatureCurrents[g] = armature;
		groupFieldShares[g] = group.fieldShare;
		result.current += group.current;
		for (std::size_t place = 0; place < places; ++place)
		{
			auto const motor{MotorOf(g, place)};
			result.moments[motor] = tractionMotor.FieldFlux(field) * armature - tractionMotor.LossMoment(in.omega[motor], armature, 1.0);
			temperatures[motor] = tractionMotor.HeatWinding({
			    .temperature = temperatures[motor],
			    .heat = armature * armature * tractionMotor.ArmatureResistance(temperatures[motor]),
			    .ratedHeat = ratedCurrent * ratedCurrent * tractionMotor.ArmatureResistance(ambientRating + tractionMotor.config.temperatureRise),
			    .rise = tractionMotor.config.temperatureRise,
			    .ambient = in.ambient,
			    .cooling = in.cooling,
			    .dt = in.dt,
			});
			fieldTemperatures[motor] = tractionMotor.HeatWinding({
			    .temperature = fieldTemperatures[motor],
			    .heat = field * field * tractionMotor.FieldResistance(fieldTemperatures[motor]),
			    .ratedHeat = ratedCurrent * ratedCurrent * tractionMotor.FieldResistance(ambientRating + fieldRise),
			    .rise = fieldRise,
			    .ambient = in.ambient,
			    .cooling = in.cooling,
			    .dt = in.dt,
			});
		}
		if (in.closed[g] && config.overcurrent > 0.0 && group.current > config.overcurrent)
		{
			tripped[g] = true;
		}
	}
	result.voltage = mainGenerator.TerminalVoltage(in.generatorRpm, result.current);
	lastVoltage = result.voltage;
	bridgeCurrent = balance.bridge;
	// the wheel-slip relay in the bridge, with its own delay: it needs the current, with BridgeDelay=0 as well
	auto const over{config.bridgeCurrent > 0.0 && in.bridgeIn && std::abs(bridgeCurrent) >= config.bridgeCurrent};
	bridgeTimer = over ? bridgeTimer + in.dt : 0.0;
	slipping = over && bridgeTimer >= config.bridgeDelay;
	return result;
}

physics::sm41::MotorGroups::Result physics::sm41::MotorGroups::Update(Inputs const &in, CompoundGenerator const &mainGenerator, SeriesMotor const &tractionMotor)
{
	Result result;
	if (false == IsDefined() || in.dt <= 0.0)
	{
		return result;
	}
	if (HasFieldsAhead())
	{
		return updateFieldsAhead(in, mainGenerator, tractionMotor);
	}
	auto const groupCount{static_cast<std::size_t>(config.groups)};
	auto const places{static_cast<std::size_t>(config.inSeries)};
	auto const fieldShare{FieldShare(in.stage)};
	CircuitBalance balance;
	balance.count = groupCount;
	balance.generator = &mainGenerator;
	balance.generatorRpm = in.generatorRpm;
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
		// nothing on the generator: its voltage is its electromotive force
		balance.currents.fill(0.0);
		result.voltage = mainGenerator.Emf(in.generatorRpm, 0.0);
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
