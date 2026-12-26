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

void physics::IndependentBrakeWatch::Update(bool const applied, double const signedSpeed, double const dt)
{
	auto const speed{std::abs(signedSpeed)};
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
	if (false == applied)
	{
		time = 0.0;
		distance = 0.0;
		return;
	}
	time = 3.6 * speed > config.speed ? time + dt : 0.0;
	distance += speed * dt;
	braking = (config.time > 0.0 && time >= config.time) || (config.distance > 0.0 && distance >= config.distance);
}

bool physics::IndependentBrakeWatch::UpdateTractionAck(bool const applied, bool const asked, double const ackTime, double const dt)
{
	if (applied && asked && false == tractionAsked && ackTime > 0.0)
	{
		ackLeft = ackTime;
	}
	tractionAsked = asked;
	auto const held{applied && asked && ackLeft <= 0.0};
	ackLeft = std::max(0.0, ackLeft - dt);
	return held;
}

void physics::IndependentBrakeWatch::Restore(State const &saved)
{
	time = saved.time;
	distance = saved.distance;
	braking = saved.braking;
	ackLeft = saved.ackLeft;
	tractionAsked = saved.tractionAsked;
}
