/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "vehicle/universalpositions.h"

#include <algorithm>

namespace universalpositions {

int FullBrake(physics::Vehicle const &Occupied)
{
	return Occupied.UniCtrlEmergencyPositions();
}

int PowerDown(physics::Vehicle const &Controlling)
{
	auto const lowest{Controlling.UniCtrlEmergencyPositions()};
	for (auto position{Controlling.MainCtrlPosNo}; position >= lowest; --position)
	{
		auto const &row{Controlling.UniCtrlList[position]};
		if (row.SetCtrlVal <= 0 && row.SpeedDown > 0.01)
		{
			return position;
		}
	}
	return lowest;
}

int PowerDownFast(physics::Vehicle const &Controlling)
{
	return std::max(PowerDown(Controlling) - 1, Controlling.UniCtrlEmergencyPositions());
}

int PowerHold(physics::Vehicle const &Controlling)
{
	for (auto position{Controlling.MainCtrlPosNo}; position >= Controlling.UniCtrlEmergencyPositions(); --position)
	{
		auto const &row{Controlling.UniCtrlList[position]};
		if (row.SetCtrlVal <= 0 && row.SpeedDown < 0.01) // no power asked for, and what is set stays
		{
			return position;
		}
	}
	return Controlling.MainCtrlPosNo - 1; // the last but one should hold, a working guess
}

Settling PowerSettling(physics::Vehicle const &Controlling)
{
	auto const lowest{Controlling.UniCtrlEmergencyPositions()};
	Settling result{lowest, lowest};
	for (auto position{Controlling.MainCtrlPosNo}; position >= lowest; --position)
	{
		auto const &row{Controlling.UniCtrlList[position]};
		if (row.SetCtrlVal > 0)
		{
			continue;
		}
		if (row.SpeedDown == 0.0)
		{
			result.keep = position;
		}
		if (row.SpeedDown > 0.01)
		{
			result.down = position;
			break;
		}
	}
	return result;
}

int PowerOff(physics::Vehicle const &Controlling)
{
	return Controlling.UniCtrlEmergencyPositions() > 0 ? Controlling.MainCtrlNoPowerPos() : 0;
}

void SwitchPowerOff(physics::Vehicle &Controlling)
{
	auto const off{PowerOff(Controlling)};
	while (Controlling.MainCtrlPos() > off && Controlling.DecMainCtrl(1))
	{
		// down to it
	}
}

bool StepDown(physics::Vehicle &Controlling, int const Amount)
{
	auto const off{PowerOff(Controlling)};
	if (off == 0)
	{
		return Controlling.DecMainCtrl(Amount);
	}
	if (Controlling.MainCtrlPos() <= off)
	{
		return false; // the AI repeats the step until it does nothing
	}
	auto const moved{Controlling.DecMainCtrl(Amount)};
	while (Controlling.MainCtrlPos() < off && Controlling.IncMainCtrl(1))
	{
		// a fast step may go too far
	}
	return moved;
}

} // namespace universalpositions
