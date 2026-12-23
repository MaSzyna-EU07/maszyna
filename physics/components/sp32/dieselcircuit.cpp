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
	brake.Restore(saved.brake);
}

// the alternator feeds the fields of all the motors in series, the armatures of each group work on its resistor
void physics::sp32::DieselElectricCircuit::stepBrake(Inputs const &in, double const demand)
{
	brake.Update(
	    RheostaticBrake::Inputs{
	        .demand = demand,
	        // the switch of the groups of motors on I + II, the excitation of the alternator there
	        .allowed = in.engineRevolutions > 0.0 && false == in.excitationCut && false == IsIdleForced() && std::ranges::none_of(in.groupsOut, [](bool const out) { return out; }),
	        .omega = in.motorOmega,
	        .dt = in.dt,
	    },
	    groups, motor);
	if (false == brake.IsBraking())
	{
		return;
	}
	last.current = brake.FieldCurrent();
	last.voltage = brake.FieldVoltage(groups, motor);
	for (std::size_t index = 0; index < groups.Motors(); ++index)
	{
		last.moments[index] = brake.Moment(index);
	}
	shaftPower = alternator.ShaftPower(last.voltage, last.current);
}

void physics::sp32::DieselElectricCircuit::Update(Inputs const &driven, double const brakeDemand)
{
	if (false == IsDefined() || driven.dt <= 0.0)
	{
		return;
	}
	// the time relays of the change between driving and braking keep the line contactors open
	auto in{driven};
	in.contactors = in.contactors && false == brake.HoldsTraction();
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
	stepBrake(in, brakeDemand);
}
