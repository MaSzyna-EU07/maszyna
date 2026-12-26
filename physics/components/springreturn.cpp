/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "physics/components/springreturn.h"

#include "physics/brakes.h"

#include <algorithm>
#include <cmath>

double physics::springs::TrainBrakeHandle(TDriverHandle &valve, double const position)
{
	auto const filling{valve.GetPos(bh_FS)};
	auto const running{valve.GetPos(bh_RP)};
	auto const lap{valve.GetPos(bh_NP)};
	auto const emergency{valve.GetPos(bh_EB)};
	auto const at{std::round(position)};
	if (filling < running && at <= filling)
	{
		return running;
	}
	if ((at > running && at < lap) || (at > lap && at < emergency))
	{
		return lap;
	}
	return position;
}

double physics::springs::IndependentBrake(double const position)
{
	// a fifth of the travel either side of a position is that position
	if (position <= 0.125)
	{
		return 0.0;
	}
	if (position >= 0.875)
	{
		return 1.0;
	}
	return 0.5;
}

double physics::springs::IndependentBrakeStep(double const position, bool const increase)
{
	auto const quarters{position * 4.0};
	auto const next{increase ? std::floor(quarters + 1.0e-6) + 1.0 : std::ceil(quarters - 1.0e-6) - 1.0};
	return std::clamp(next, 0.0, 4.0) / 4.0;
}

void physics::springs::Release::Update(bool const isHeld, double const dt)
{
	since = isHeld ? 0.0 : since + dt;
	held = isHeld;
}

void physics::springs::Release::LetGo()
{
	since = 0.0;
	held = false;
}
