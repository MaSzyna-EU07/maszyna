/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "physics/components/fieldregulator.h"

#include <algorithm>
#include <cmath>

double physics::FieldRegulator::Update(Inputs const &in)
{
	if (false == IsDefined() || in.dt <= 0.0)
	{
		return Contact();
	}
	auto const last{static_cast<double>(config.steps.size())};
	auto const fullSpeed{(last - 1.0) / std::max(config.travelTime, 1e-3)};
	auto speed{0.0};
	if (false == in.regulating || in.towardsMinimum || in.slipping)
	{
		// towards the least excitation
		speed = fullSpeed * (in.slipping ? config.slipSpeed : 1.0);
	}
	else
	{
		auto opening{0.0};
		if (auto const error{in.rack - in.schedule}; std::abs(error) >= config.rackDeadBand)
		{
			// the pilot valve opens with the rack off its schedule: over it, the engine is overloaded
			opening = (error - std::copysign(config.rackDeadBand, error)) / std::max(config.rackBand, 1e-6);
		}
		if (config.speedBand > 0.0)
		{
			// and with the engine off the revolutions set: under them, it can't carry its load
			opening += in.revolutionsShortfall / config.speedBand;
		}
		speed = fullSpeed * std::clamp(opening, -1.0, 1.0);
	}
	if (config.currentLimit > 0.0 && in.current > currentLimitOnset * config.currentLimit)
	{
		// the nearer the limit, the slower towards the most excitation; over it, back towards the least
		speed = std::max(speed, -(last - 1.0) * currentLimitGain * (config.currentLimit - in.current) / config.currentLimit);
	}
	contact = std::clamp(Contact() + speed * in.dt, 1.0, last);
	return contact;
}

double physics::FieldRegulator::Excitation() const
{
	if (false == IsDefined())
	{
		return 0.0;
	}
	auto const last{static_cast<double>(config.steps.size())};
	return std::clamp((last - Contact()) / (last - 1.0), 0.0, 1.0);
}

double physics::FieldRegulator::Resistance() const
{
	if (config.steps.empty())
	{
		return 0.0;
	}
	auto const position{std::clamp(Contact(), 1.0, static_cast<double>(config.steps.size())) - 1.0};
	auto const lower{static_cast<std::size_t>(position)};
	if (lower + 1 >= config.steps.size())
	{
		return config.steps.back();
	}
	return std::lerp(config.steps[lower], config.steps[lower + 1], position - static_cast<double>(lower));
}
