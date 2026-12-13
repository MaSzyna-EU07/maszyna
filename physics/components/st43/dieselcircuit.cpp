/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "physics/components/st43/dieselcircuit.h"

#include <algorithm>

double physics::st43::DieselElectricCircuit::Schedule(int const position) const
{
	if (config.schedule.empty())
	{
		return 0.0;
	}
	return config.schedule[static_cast<std::size_t>(std::clamp(position, 0, static_cast<int>(config.schedule.size()) - 1))];
}

void physics::st43::DieselElectricCircuit::Restore(State const &saved)
{
	generator.Restore(saved.generator);
	regulator.Restore(saved.regulator);
	groups.Restore(saved.groups);
	weakening.Restore(saved.weakening);
	idleCauses = saved.idleCauses;
	last = saved.last;
	shaftPower = saved.shaftPower;
}

void physics::st43::DieselElectricCircuit::updateIdleContactor(Inputs const &in)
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

void physics::st43::DieselElectricCircuit::Update(Inputs const &in)
{
	if (false == IsDefined() || in.dt <= 0.0)
	{
		return;
	}
	updateIdleContactor(in);
	blowersMissing = config.idleWithoutBlowers && false == in.blowers;
	auto const powered{in.contactors && in.position >= 1};
	auto const allGroups{std::ranges::none_of(in.groupsOut, [](bool const Out) { return Out; })};
	auto const holdsLoad{in.position >= regulator.config.firstPosition};
	// the excitation contactor: not with the emergency contactor picked up, nor with the vehicle's protection cutting the
	// excitation; with the engine held at idling only on the positions the regulator doesn't hold the load at
	excited = powered && false == IsIdleForced() && false == in.excitationCut && (false == blowersMissing || false == holdsLoad);
	auto const generatorRpm{60.0 * in.engineRevolutions * generator.config.gearRatio};

	regulator.Update(FieldRegulator::Inputs{
	    .rack = in.rack,
	    .schedule = in.rackSchedule,
	    .regulating = holdsLoad && excited && false == IsEngineHeldIdling(),
	    .towardsMinimum = in.boostLimited,
	    .slipping = groups.IsSlipping(),
	    .dt = in.dt,
	});
	generator.UpdateField(CompoundGenerator::FieldInputs{
	    .supplyVoltage = generator.SupplyVoltage(generatorRpm),
	    .excited = excited,
	    .rheostat = regulator.Resistance(),
	    .position = in.position,
	    .allGroups = allGroups,
	    .terminalVoltage = last.voltage,
	    .dt = in.dt,
	});

	MotorGroups::Inputs circuit{
	    .omega = in.motorOmega,
	    .stage = weakening.Stage(),
	    .generatorRpm = generatorRpm,
	    .ambient = in.ambient,
	    .blowers = in.blowers,
	    .dt = in.dt,
	};
	for (std::size_t g = 0; g < MotorGroups::maxGroups; ++g)
	{
		circuit.closed[g] = powered && false == groups.IsTripped(g) && false == in.groupsOut[g];
	}
	last = groups.Update(circuit, generator, motor);
	generator.Heat(last.current, in.ambient, in.dt);
	shaftPower = generator.ShaftPower(generatorRpm, last.current);

	FieldWeakeningRelays::Inputs relays{
	    .generatorCurrent = last.current,
	    .blockContact = weakening.config.blockPlate <= 0 || regulator.ContactClosed(weakening.config.blockPlate),
	    // not with a group of motors out: the current of the others would trip their relays
	    .allowed = excited && allGroups,
	    .stages = std::min(in.stages, groups.Stages()),
	    .dt = in.dt,
	};
	for (std::size_t stage = 0; stage < FieldWeakeningRelays::maxStages; ++stage)
	{
		relays.stageContacts[stage] = weakening.config.stagePlates[stage] > 0 && regulator.ContactClosed(weakening.config.stagePlates[stage]);
	}
	weakening.Update(relays);
}
