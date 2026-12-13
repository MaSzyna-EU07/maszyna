/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "physics/components/sm41/dieselcircuit.h"

#include <algorithm>
#include <cmath>

void physics::sm41::DieselElectricCircuit::Restore(State const &saved)
{
	generator.Restore(saved.generator);
	groups.Restore(saved.groups);
	idleCauses = saved.idleCauses;
	last = saved.last;
	shaftPower = saved.shaftPower;
	excitation.Restore(saved.excitation);
	shunting.Restore(saved.shunting);
	slipLatched = saved.slipLatched;
}

namespace
{

// how the machines the engine blows cool at its revolutions, of their continuous rating: the heat taken goes with the
// flow of the air to the power 0.8, the least what still air takes
constexpr double coolingExponent{0.8};
constexpr double leastCooling{0.15};

double engineBlown(double const engineRpm, double const ratedRpm)
{
	return ratedRpm > 0.0 ? std::max(std::pow(std::max(engineRpm, 0.0) / ratedRpm, coolingExponent), leastCooling) : 1.0;
}

} // namespace

void physics::sm41::DieselElectricCircuit::updateIdleContactor(Inputs const &in)
{
	if (in.position <= 0)
	{
		// the controller back at 0 drops the contactor and the overcurrent relays
		idleCauses = {};
		groups.ResetOvercurrent();
		return;
	}
	idleCauses.Add(in.idleCauses);
	idleCauses.overcurrent = idleCauses.overcurrent || groups.IsAnyTripped();
}

void physics::sm41::DieselElectricCircuit::Update(Inputs const &in)
{
	if (false == IsDefined() || in.dt <= 0.0)
	{
		return;
	}
	updateIdleContactor(in);
	auto const &step{excitation.StepOf(in.position)};
	auto const allGroups{std::ranges::none_of(in.groupsOut, [](bool const Out) { return Out; })};
	oneGroup = false == allGroups;
	auto const powered{in.contactors && step.contactors && false == IsIdleForced()};
	excited = powered && step.excited && false == in.excitationCut;
	// the wheel-slip relay holds itself until the controller is back under SlipResetPosition
	if (in.position < config.slipResetPosition)
	{
		slipLatched = false;
	}
	else if (groups.IsSlipping() && excited)
	{
		slipLatched = true;
	}
	auto const engineRpm{60.0 * in.engineRevolutions};
	auto const generatorRpm{engineRpm * generator.config.gearRatio};

	// the relays go by what the step before left
	shunting.Update(FieldShuntSequence::Inputs{
	    .fieldCurrent = generator.FieldCurrent(),
	    .generatorCurrent = last.current,
	    .excited = excited,
	    .oneGroup = oneGroup,
	    .manual = in.manualShunting,
	    .dt = in.dt,
	});
	excitation.Update(ExciterRegulation::Inputs{
	    .position = in.position,
	    .excited = excited,
	    .engineRpm = engineRpm,
	    .batteryVoltage = in.batteryVoltage,
	    .generatorFieldCurrent = generator.FieldCurrent(),
	    .generatorCurrent = last.current,
	    .seriesWindingResistance = generator.SeriesWindingResistance(),
	    .slipResistor = slipLatched || oneGroup,
	    .regulatorOut = in.regulatorOut,
	    .dt = in.dt,
	});
	generator.UpdateFieldFromExciter(excited ? excitation.Voltage() : 0.0, excited, last.voltage, in.dt);

	auto const cooling{engineBlown(engineRpm, groups.config.blowersSpeed)};
	MotorGroups::Inputs circuit{
	    .omega = in.motorOmega,
	    .generatorRpm = generatorRpm,
	    .ambient = in.ambient,
	    .blowers = in.blowers,
	    .dt = in.dt,
	    .bridgeIn = allGroups,
	    .cooling = cooling,
	};
	for (std::size_t g = 0; g < MotorGroups::maxGroups; ++g)
	{
		circuit.closed[g] = powered && false == groups.IsTripped(g) && false == in.groupsOut[g];
		circuit.shunted[g] = shunting.IsClosed(g);
	}
	last = groups.Update(circuit, generator, motor);
	generator.Heat(last.current, in.ambient, in.dt, cooling);
	shaftPower = generator.ShaftPower(generatorRpm, last.current) + excitation.ShaftPower(generator.FieldCurrent());
}
