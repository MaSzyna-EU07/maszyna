/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "physics/components/independentwatch.h"

#include <algorithm>
#include <cmath>

void physics::IndependentBrakeWatch::Update(bool const Applied, double const Speed, double const Dt)
{
	auto const speed{std::abs(Speed)};
	if (false == config.IsEnabled() || (braking && speed < standing))
	{
		// no watch; or the vehicle braked by itself to a stand: the watch starts again
		time = 0.0;
		distance = 0.0;
		braking = false;
		return;
	}
	if (braking)
	{
		return;
	}
	if (false == Applied)
	{
		time = 0.0;
		distance = 0.0;
		return;
	}
	time = 3.6 * speed > config.speed ? time + Dt : 0.0;
	distance += speed * Dt;
	braking = (config.time > 0.0 && time >= config.time) || (config.distance > 0.0 && distance >= config.distance);
}

bool physics::IndependentBrakeWatch::UpdateTractionAck(bool const Applied, bool const TractionAsked, double const AckTime, double const Dt)
{
	if (Applied && TractionAsked && false == tractionAsked && AckTime > 0.0)
	{
		ackLeft = AckTime;
	}
	tractionAsked = TractionAsked;
	auto const held{Applied && TractionAsked && ackLeft <= 0.0};
	ackLeft = std::max(0.0, ackLeft - Dt);
	return held;
}

void physics::IndependentBrakeWatch::Restore(State const &Saved)
{
	time = Saved.time;
	distance = Saved.distance;
	braking = Saved.braking;
	ackLeft = Saved.ackLeft;
	tractionAsked = Saved.tractionAsked;
}
