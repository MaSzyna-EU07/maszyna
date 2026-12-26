/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the choice of the edition of an instruction (a signalling system, the shunting rules) for the day of the scenery. the
// editions of one instruction share its name, and each holds from its ValidFrom() until the next one comes

#pragma once

#include <chrono>
#include <ranges>
#include <string_view>

namespace signalling {

// of the editions given (pointers to them), the one of the name in force on the day: the newest one begun by then and not
// ended before it (ValidTo). with none in force, the nearest one: the newest one begun, or the oldest one for a day before
// them all; none for a name none of them has
template <std::ranges::input_range Editions>
std::ranges::range_value_t<Editions> EditionOn(Editions const &All, std::string_view const Id, std::chrono::year_month_day const Day)
{
	std::ranges::range_value_t<Editions> oldest{nullptr};
	std::ranges::range_value_t<Editions> begun{nullptr};
	std::ranges::range_value_t<Editions> inForce{nullptr};
	for (auto const edition : All)
	{
		if (edition->Id() != Id)
			continue;
		auto const from{edition->ValidFrom()};
		if (oldest == nullptr || from < oldest->ValidFrom())
			oldest = edition;
		if (from > Day)
			continue;
		if (begun == nullptr || from > begun->ValidFrom())
			begun = edition;
		if (auto const to{edition->ValidTo()}; (false == to.has_value() || Day <= *to) && (inForce == nullptr || from > inForce->ValidFrom()))
			inForce = edition;
	}
	if (inForce != nullptr)
		return inForce;
	return begun != nullptr ? begun : oldest;
}

} // namespace signalling
