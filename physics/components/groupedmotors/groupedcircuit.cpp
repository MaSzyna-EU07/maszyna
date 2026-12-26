/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "physics/components/groupedmotors/groupedcircuit.h"

#include <algorithm>

double physics::GroupedCircuit::Schedule(int const position) const
{
	if (config.schedule.empty())
	{
		return 0.0;
	}
	return config.schedule[static_cast<std::size_t>(std::clamp(position, 0, static_cast<int>(config.schedule.size()) - 1))];
}

void physics::GroupedCircuit::RestoreShared(SharedState const &saved)
{
	groups.Restore(saved.groups);
	idleCauses = saved.idleCauses;
	last = saved.last;
	shaftPower = saved.shaftPower;
}

void physics::GroupedCircuit::beginStep(Inputs const &in, int const firstPosition)
{
	if (in.position <= 0)
	{
		// the controller back at 0 drops the contactor and the overcurrent relays
		idleCauses = {};
		groups.ResetOvercurrent();
	}
	else
	{
		idleCauses.Add(in.idleCauses);
		idleCauses.overcurrent = idleCauses.overcurrent || groups.IsAnyTripped();
	}
	blowersMissing = config.idleWithoutBlowers && false == in.blowers;
	auto const powered{in.contactors && in.position >= 1};
	auto const holdsLoad{in.position >= firstPosition};
	// the excitation contactor: not with the emergency contactor picked up, nor with the vehicle's protection cutting the
	// excitation; with the engine held at idling only on the positions the regulator doesn't hold the load at
	excited = powered && false == IsIdleForced() && false == in.excitationCut && (false == blowersMissing || false == holdsLoad);
}

void physics::GroupedCircuit::stepGroups(Inputs const &in, int const stage, VoltageSource const &source)
{
	auto const powered{in.contactors && in.position >= 1};
	MotorGroups::Inputs circuit{
	    .omega = in.motorOmega,
	    .stage = stage,
	    .ambient = in.ambient,
	    .blowers = in.blowers,
	    .dt = in.dt,
	};
	for (std::size_t g = 0; g < MotorGroups::maxGroups; ++g)
	{
		circuit.closed[g] = powered && false == groups.IsTripped(g) && false == in.groupsOut[g];
	}
	last = groups.Update(circuit, source, motor);
}
