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

void physics::sp32::DieselElectricCircuit::Restore(State const &saved)
{
	regulator.Restore(saved.regulator);
	voltageRelays.Restore(saved.voltageRelays);
	RestoreShared(saved.shared);
}

void physics::sp32::DieselElectricCircuit::Update(Inputs const &in)
{
	if (false == IsDefined() || in.dt <= 0.0)
	{
		return;
	}
	beginStep(in, regulator.config.firstPosition);
	auto const holdsLoad{in.position >= regulator.config.firstPosition};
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

	stepGroups(in, Stage(), AlternatorSource{alternator, 60.0 * in.engineRevolutions * alternator.config.gearRatio, excited ? regulator.Excitation() : 0.0});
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
