/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "physics/components/sp32/dieselcircuit.h"

#include <algorithm>

double physics::sp32::DieselElectricCircuit::Schedule(int const position) const
{
	if (config.schedule.empty())
	{
		return 0.0;
	}
	return config.schedule[static_cast<std::size_t>(std::clamp(position, 0, static_cast<int>(config.schedule.size()) - 1))];
}

void physics::sp32::DieselElectricCircuit::Restore(State const &saved)
{
	regulator.Restore(saved.regulator);
	groups.Restore(saved.groups);
	voltageRelays.Restore(saved.voltageRelays);
	idleCauses = saved.idleCauses;
	last = saved.last;
	shaftPower = saved.shaftPower;
}

void physics::sp32::DieselElectricCircuit::updateIdleContactor(Inputs const &in)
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

void physics::sp32::DieselElectricCircuit::Update(Inputs const &in)
{
	if (false == IsDefined() || in.dt <= 0.0)
	{
		return;
	}
	updateIdleContactor(in);
	blowersMissing = config.idleWithoutBlowers && false == in.blowers;
	auto const powered{in.contactors && in.position >= 1};
	auto const holdsLoad{in.position >= regulator.config.firstPosition};
	// the excitation contactor: not with the emergency contactor picked up, nor with the vehicle's protection cutting the
	// excitation; with the engine held at idling only on the positions the regulator doesn't hold the load at
	excited = powered && false == IsIdleForced() && false == in.excitationCut && (false == blowersMissing || false == holdsLoad);
	regulator.Update(FieldRegulator::Inputs{
	    .rack = in.rack,
	    .schedule = in.rackSchedule,
	    .regulating = holdsLoad && excited && false == IsEngineHeldIdling(),
	    .towardsMinimum = in.boostLimited && regulator.config.boostProtection,
	    .slipping = groups.IsSlipping(),
	    .current = last.current,
	    .revolutionsShortfall = in.revolutionsShortfall,
	    .dt = in.dt,
	});

	MotorGroups::Inputs circuit{
	    .omega = in.motorOmega,
	    .stage = Stage(),
	    .alternatorRpm = 60.0 * in.engineRevolutions * alternator.config.gearRatio,
	    .excitation = excited ? regulator.Excitation() : 0.0,
	    .ambient = in.ambient,
	    .blowers = in.blowers,
	    .dt = in.dt,
	};
	for (std::size_t g = 0; g < MotorGroups::maxGroups; ++g)
	{
		circuit.closed[g] = powered && false == groups.IsTripped(g) && false == in.groupsOut[g];
	}
	last = groups.Update(circuit, alternator, motor);
	shaftPower = alternator.ShaftPower(last.voltage, last.current);
	if (voltageRelays.IsDefined())
	{
		voltageRelays.Update(FieldVoltageRelays::Inputs{
		    .voltage = last.voltage,
		    .allowed = excited,
		    .stages = std::min(in.stages, groups.Stages()),
		    .dt = in.dt,
		});
	}
}
