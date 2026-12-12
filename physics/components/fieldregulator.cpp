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

double physics::FieldRegulator::Update(Inputs const &In)
{
	if (false == IsDefined() || In.dt <= 0.0)
	{
		return Contact();
	}
	auto const last{static_cast<double>(config.steps.size())};
	auto const fullSpeed{(last - 1.0) / std::max(config.travelTime, 1e-3)};
	auto speed{0.0};
	if (false == In.regulating || In.towardsMinimum || In.slipping)
	{
		// towards the least excitation
		speed = fullSpeed * (In.slipping ? config.slipSpeed : 1.0);
	}
	else if (auto const error{In.rack - In.schedule}; std::abs(error) >= config.rackDeadBand)
	{
		// the pilot valve opens with the rack off its schedule: over it, the engine is overloaded
		auto const opening{(error - std::copysign(config.rackDeadBand, error)) / std::max(config.rackBand, 1e-6)};
		speed = fullSpeed * std::clamp(opening, -1.0, 1.0);
	}
	contact = std::clamp(Contact() + speed * In.dt, 1.0, last);
	return contact;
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

double physics::FieldRegulator::Opening() const
{
	auto const last{static_cast<double>(config.steps.size())};
	return last > 1.0 ? (last - Contact()) / (last - 1.0) : 0.0;
}
