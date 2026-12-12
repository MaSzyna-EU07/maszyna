/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "physics/components/dieselcircuit.h"

#include <algorithm>

double physics::DieselElectricCircuit::Schedule(int const Position) const
{
	if (config.schedule.empty())
	{
		return 0.0;
	}
	return config.schedule[static_cast<std::size_t>(std::clamp(Position, 0, static_cast<int>(config.schedule.size()) - 1))];
}

void physics::DieselElectricCircuit::Restore(State const &Saved)
{
	generator.Restore(Saved.generator);
	regulator.Restore(Saved.regulator);
	groups.Restore(Saved.groups);
	weakening.Restore(Saved.weakening);
	idleCauses = Saved.idleCauses;
	last = Saved.last;
	shaftPower = Saved.shaftPower;
}

void physics::DieselElectricCircuit::updateIdleContactor(Inputs const &In)
{
	if (In.position <= 0)
	{
		// the controller back at 0 drops the contactor and the overcurrent relays
		idleCauses = {};
		groups.ResetOvercurrent();
		return;
	}
	idleCauses.Add(In.idleCauses);
	idleCauses.overcurrent = idleCauses.overcurrent || groups.IsAnyTripped();
}

void physics::DieselElectricCircuit::Update(Inputs const &In)
{
	if (false == IsDefined() || In.dt <= 0.0)
	{
		return;
	}
	updateIdleContactor(In);
	blowersMissing = config.idleWithoutBlowers && false == In.blowers;
	auto const powered{In.contactors && In.position >= 1};
	auto const allGroups{std::ranges::none_of(In.groupsOut, [](bool const Out) { return Out; })};
	auto const holdsLoad{In.position >= regulator.config.firstPosition};
	// the excitation contactor: not with the emergency contactor picked up, nor with the vehicle's protection cutting the
	// excitation; with the engine held at idling only on the positions the regulator doesn't hold the load at
	excited = powered && false == IsIdleForced() && false == In.excitationCut && (false == blowersMissing || false == holdsLoad);
	auto const generatorRpm{60.0 * In.engineRevolutions * generator.config.gearRatio};

	regulator.Update(FieldRegulator::Inputs{
	    .rack = In.rack,
	    .schedule = In.rackSchedule,
	    .regulating = holdsLoad && excited && false == IsEngineHeldIdling(),
	    .towardsMinimum = In.boostLimited,
	    .slipping = groups.IsSlipping(),
	    .dt = In.dt,
	});
	generator.UpdateField(CompoundGenerator::FieldInputs{
	    .supplyVoltage = generator.SupplyVoltage(generatorRpm),
	    .excited = excited,
	    .rheostat = regulator.Resistance(),
	    .position = In.position,
	    .allGroups = allGroups,
	    .terminalVoltage = last.voltage,
	    .dt = In.dt,
	});

	MotorGroups::Inputs circuit{
	    .omega = In.motorOmega,
	    .stage = weakening.Stage(),
	    .generatorRpm = generatorRpm,
	    .ambient = In.ambient,
	    .blowers = In.blowers,
	    .dt = In.dt,
	};
	for (std::size_t g = 0; g < MotorGroups::maxGroups; ++g)
	{
		circuit.closed[g] = powered && false == groups.IsTripped(g) && false == In.groupsOut[g];
	}
	last = groups.Update(circuit, generator, motor);
	generator.Heat(last.current, In.ambient, In.dt);
	shaftPower = generator.ShaftPower(generatorRpm, last.current);

	FieldWeakeningRelays::Inputs relays{
	    .generatorCurrent = last.current,
	    .blockContact = weakening.config.blockPlate <= 0 || regulator.ContactClosed(weakening.config.blockPlate),
	    // not with a group of motors out: the current of the others would trip their relays
	    .allowed = excited && allGroups,
	    .stages = std::min(In.stages, groups.Stages()),
	    .dt = In.dt,
	};
	for (std::size_t stage = 0; stage < FieldWeakeningRelays::maxStages; ++stage)
	{
		relays.stageContacts[stage] = weakening.config.stagePlates[stage] > 0 && regulator.ContactClosed(weakening.config.stagePlates[stage]);
	}
	weakening.Update(relays);
}
