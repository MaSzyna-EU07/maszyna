/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "physics/components/br285/slipcontroller.h"

#include <algorithm>
#include <cmath>
#include <iterator>

bool physics::br285::SlipController::Config::IsValid() const
{
	if (optimum.empty() || target <= 0.0 || gain <= 0.0 || recovery <= 0.0 || leastShare <= 0.0 || leastShare > 1.0)
	{
		return false;
	}
	if (std::ranges::any_of(optimum, [](Point const &point) { return point.optimum <= 0.0; }))
	{
		return false;
	}
	return std::ranges::adjacent_find(optimum, [](Point const &previous, Point const &next) { return next.speed <= previous.speed; }) == optimum.end();
}

double physics::br285::SlipController::Config::Optimum(double const speed) const
{
	if (optimum.empty())
	{
		return 0.0;
	}
	auto const rolling{std::abs(speed)};
	if (rolling <= optimum.front().speed)
	{
		return optimum.front().optimum;
	}
	auto const next{std::ranges::find_if(optimum, [rolling](Point const &point) { return point.speed >= rolling; })};
	if (next == optimum.end())
	{
		return optimum.back().optimum;
	}
	auto const &previous{*std::prev(next)};
	return std::lerp(previous.optimum, next->optimum, (rolling - previous.speed) / (next->speed - previous.speed));
}

void physics::br285::SlipController::Update(Inputs const &in)
{
	if (false == config.enabled)
	{
		return;
	}
	auto const aim{config.target * config.Optimum(in.speed)};
	auto const perBogie{in.slip.size() / bogies};
	auto direction{0.0};
	if (in.force > 0.0)
	{
		direction = 1.0;
	}
	else if (in.force < 0.0)
	{
		direction = -1.0;
	}
	for (std::size_t bogie = 0; bogie < bogies; ++bogie)
	{
		// the wheelset which slips the most decides: the other one has the same moment of its motor
		auto most{0.0};
		if (direction != 0.0 && perBogie > 0)
		{
			auto const wheelsets{in.slip.subspan(bogie * perBogie, perBogie)};
			most = direction * std::ranges::max(wheelsets, {}, [direction](double const value) { return direction * value; });
		}
		slip[bogie] = most;
		auto const change{std::min(-config.gain * (most - aim), config.recovery)};
		share[bogie] = std::clamp(share[bogie] + change * in.dt, config.leastShare, 1.0);
	}
	updateSand(in);
	emergencySand = config.sandPipe > 0.0 && in.brakePipePressure < config.sandPipe;
}

void physics::br285::SlipController::updateSand(Inputs const &in)
{
	// without SandSlip there is no sand, and none at the speed of SandMaxSpeed and over it
	if (config.sandSlip <= 0.0 || (config.sandSpeed > 0.0 && std::abs(in.speed) >= config.sandSpeed))
	{
		sanding = false;
		sandLeft = 0.0;
		sandEffort = 0.0;
		return;
	}
	auto const effort{std::min(std::abs(in.effort), 1.0)};
	auto const slipping{std::ranges::any_of(slip, [this](double const value) { return value > config.sandSlip; })};
	auto const holding{std::ranges::any_of(share, [this](double const value) { return value < config.sandRelease; })};
	if (slipping || holding)
	{
		sandEffort = sanding ? std::min(sandEffort, effort) : effort;
		sanding = true;
		sandLeft = config.sandHold;
		return;
	}
	if (sanding && effort > 0.0 && effort >= sandEffort)
	{
		// as much asked for as the rail didn't give without the sand
		sandLeft = config.sandHold;
		return;
	}
	if (sandLeft > 0.0)
	{
		sandLeft = std::max(0.0, sandLeft - in.dt);
		return;
	}
	sanding = false;
}

void physics::br285::SlipController::Restore(State const &saved)
{
	share = saved.share;
	sanding = saved.sanding;
	sandLeft = saved.sandLeft;
	sandEffort = saved.sandEffort;
	slip = saved.slip;
}
