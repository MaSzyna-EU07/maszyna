/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "physics/components/br285/dclink.h"

#include <algorithm>

void physics::br285::DcLink::Update(Inputs const &in)
{
	if (in.revolutionsShare <= 0.0 || config.ratedVoltage <= 0.0)
	{
		voltage = 0.0;
		current = 0.0;
		tractionCurrent = 0.0;
		resistorPower = 0.0;
		return;
	}
	auto const taken{in.tractionPower + in.auxiliaryPower};
	resistorPower = std::max(0.0, -taken);
	voltage = resistorPower > 0.0 ? config.ratedVoltage : std::max(config.leastVoltage, config.ratedVoltage * in.revolutionsShare);
	tractionCurrent = in.tractionPower / voltage;
	current = std::max(0.0, taken) / voltage;
}

void physics::br285::DcLink::Restore(State const &saved)
{
	voltage = saved.voltage;
	current = saved.current;
	tractionCurrent = saved.tractionCurrent;
}
