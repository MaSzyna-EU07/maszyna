/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "physics/components/br285/tractioncontroller.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <iterator>

double physics::br285::PowerChain::ShaftFromWheel(double const wheelPower) const
{
	return (wheelPower / tractionEfficiency + auxiliaryPower) / generatorEfficiency + fanPower;
}

double physics::br285::PowerChain::WheelFromShaft(double const shaftPower) const
{
	return std::max(0.0, ((shaftPower - fanPower) * generatorEfficiency - auxiliaryPower) * tractionEfficiency);
}

bool physics::br285::LoadLine::IsValid() const
{
	if (points.size() < 2 || points.front().rpm <= 0.0)
	{
		return false;
	}
	for (std::size_t i = 1; i < points.size(); ++i)
	{
		if (points[i].share <= points[i - 1].share || points[i].rpm <= points[i - 1].rpm)
		{
			return false;
		}
	}
	return true;
}

double physics::br285::LoadLine::Revolutions(double const share) const
{
	if (points.empty())
	{
		return 0.0;
	}
	if (share <= points.front().share)
	{
		return points.front().rpm;
	}
	auto const next{std::ranges::find_if(points, [share](Point const &point) { return point.share >= share; })};
	if (next == points.end())
	{
		return points.back().rpm;
	}
	auto const &previous{*std::prev(next)};
	return std::lerp(previous.rpm, next->rpm, (share - previous.share) / (next->share - previous.share));
}

double physics::br285::LoadLine::Share(double const rpm) const
{
	if (points.empty())
	{
		return 0.0;
	}
	if (rpm <= points.front().rpm)
	{
		return points.front().share;
	}
	auto const next{std::ranges::find_if(points, [rpm](Point const &point) { return point.rpm >= rpm; })};
	if (next == points.end())
	{
		return points.back().share;
	}
	auto const &previous{*std::prev(next)};
	return std::lerp(previous.share, next->share, (rpm - previous.rpm) / (next->rpm - previous.rpm));
}

double physics::br285::TractionController::Envelope(double const speed, double const power) const
{
	auto const forwards{std::max(speed, 0.0)};
	return std::max(0.0, std::min(config.startingForce + config.forceSlope * forwards, power / std::max(forwards, leastPowerSpeed)));
}

void physics::br285::TractionController::Update(Inputs const &in)
{
	auto const speed{std::max(in.speed, 0.0)};
	auto const running{in.enginePower > 0.0 && in.ratedPower > 0.0};
	demand = in.effort > 0.0 ? in.effort * Envelope(speed, config.wheelPower) : 0.0;
	if (running)
	{
		// the engine is loaded with what its load line gives at the revolutions it has, and a margin which speeds it up
		// along the line: never with more than it can give at them
		auto const linePower{config.loadLine.Share(in.engineRpm) * in.ratedPower + config.lineMargin};
		auto const shaftAvailable{std::min({in.enginePower, linePower, in.ratedPower + config.lineMargin})};
		auto const wheelAvailable{std::min(config.wheelPower, in.chain.WheelFromShaft(shaftAvailable))};
		auto const target{std::min(demand, Envelope(speed, wheelAvailable))};
		auto const step{config.forceRate * in.dt};
		force += std::clamp(target - force, -step, step);
	}
	else
	{
		// no DC link without the generator turning
		force = 0.0;
	}
	wheelPower = force * speed;
	// the revolutions by the power the engine is asked for: that of the force there is, and ahead of it that of the
	// force asked for
	shaftDemand = in.chain.ShaftFromWheel(wheelPower);
	if (demand > 0.0)
	{
		shaftDemand = std::max(shaftDemand, in.chain.ShaftFromWheel(std::min(config.wheelPower, demand * speed + config.anticipation)));
	}
	auto const share{in.ratedPower > 0.0 ? std::clamp(shaftDemand / in.ratedPower, 0.0, 1.0) : 0.0};
	targetRevolutions = config.loadLine.Revolutions(share);
}

void physics::br285::TractionController::Restore(State const &saved)
{
	force = saved.force;
	targetRevolutions = saved.targetRevolutions;
}
