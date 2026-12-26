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

void physics::st43::DieselElectricCircuit::Restore(State const &saved)
{
	generator.Restore(saved.generator);
	regulator.Restore(saved.regulator);
	weakening.Restore(saved.weakening);
	RestoreShared(saved.shared);
}

void physics::st43::DieselElectricCircuit::Update(Inputs const &in)
{
	if (false == IsDefined() || in.dt <= 0.0)
	{
		return;
	}
	beginStep(in, regulator.config.firstPosition);
	auto const allGroups{std::ranges::none_of(in.groupsOut, [](bool const Out) { return Out; })};
	auto const holdsLoad{in.position >= regulator.config.firstPosition};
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

	stepGroups(in, weakening.Stage(), GeneratorSource{generator, generatorRpm});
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
