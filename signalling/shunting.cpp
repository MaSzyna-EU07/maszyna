/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "signalling/shuntingrules.h"

#include <array>
#include <cmath>

#include "signalling/edition.h"
#include "signalling/systems/plir9.h"

namespace signalling {

bool MayMove(std::optional<ShuntPermission> const &Permission, std::optional<ShuntOrder> const &Order)
{
	if (false == Permission.has_value())
		return false;
	if (Order == ShuntOrder::stop || Order == ShuntOrder::release || Order == ShuntOrder::slowDown)
		return false;
	if (Permission->withoutCrew)
		return true;
	return Order == ShuntOrder::towardsGiver || Order == ShuntOrder::awayFromGiver || Order == ShuntOrder::pressUp;
}

std::vector<ShuntStep> LegacyShunt(double const Vehicles, double const Couplings, bool const Loose)
{
	using enum ShuntStepKind;
	std::vector<ShuntStep> steps;
	auto const keep{static_cast<int>(std::floor(Vehicles))};
	if (Couplings != 0.0)
	{
		ShuntStep coupling{couple};
		coupling.couplings = static_cast<int>(std::floor(std::abs(Couplings)));
		steps.push_back(coupling);
		if (Vehicles >= 0.0)
		{
			// take the vehicles given: draw them, uncouple the rest behind
			steps.push_back(ShuntStep{reverse});
			ShuntStep uncoupling{uncouple};
			uncoupling.keep = keep;
			steps.push_back(uncoupling);
			// Loose_shunt with positive couplings pushes on after it
			if (Couplings > 0.0 && Loose)
				steps.push_back(ShuntStep{reverse});
		}
		else if (Couplings < 0.0)
			steps.push_back(ShuntStep{reverse});
	}
	else if (Vehicles >= 0.0)
	{
		ShuntStep uncoupling{uncouple};
		uncoupling.keep = keep;
		steps.push_back(uncoupling);
	}
	if (Vehicles < -1.5)
		steps.push_back(ShuntStep{wait});
	if (Vehicles < -2.5)
		steps.push_back(ShuntStep{becomeTrain});
	for (auto &step : steps)
		step.loose = Loose;
	return steps;
}

ShuntingRules const *FindShuntingRules(std::string_view const Id, std::chrono::year_month_day const Day)
{
	static PlIr9 const plIr9;
	static std::array<ShuntingRules const *, 1> const editions{&plIr9};
	return EditionOn(editions, Id, Day);
}

ShuntingRules const *FindShuntingRules(std::string_view const Id)
{
	return FindShuntingRules(Id, std::chrono::year::max() / std::chrono::December / 31);
}

} // namespace signalling
