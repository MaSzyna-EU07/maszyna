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

double physics::springs::TrainBrakeHandle(TDriverHandle &Valve, double const Position)
{
	auto const filling{Valve.GetPos(bh_FS)};
	auto const running{Valve.GetPos(bh_RP)};
	auto const lap{Valve.GetPos(bh_NP)};
	auto const emergency{Valve.GetPos(bh_EB)};
	auto const at{std::round(Position)};
	if (filling < running && at <= filling)
	{
		return running;
	}
	if ((at > running && at < lap) || (at > lap && at < emergency))
	{
		return lap;
	}
	return Position;
}

double physics::springs::IndependentBrake(double const Position)
{
	// a fifth of the travel either side of a position is that position
	if (Position <= 0.125)
	{
		return 0.0;
	}
	if (Position >= 0.875)
	{
		return 1.0;
	}
	return 0.5;
}

double physics::springs::IndependentBrakeStep(double const Position, bool const Increase)
{
	auto const quarters{Position * 4.0};
	auto const next{Increase ? std::floor(quarters + 1.0e-6) + 1.0 : std::ceil(quarters - 1.0e-6) - 1.0};
	return std::clamp(next, 0.0, 4.0) / 4.0;
}

void physics::springs::Release::Update(bool const Held, double const Dt)
{
	since = Held ? 0.0 : since + Dt;
	held = Held;
}
