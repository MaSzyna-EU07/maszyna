/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <algorithm>
#include <array>
#include <cstddef>
#include <optional>
#include <string_view>

namespace scene {

// what an event set off by the event of a cross switch does, told by its name: which of the four tracks it throws, and which way
struct cross_switch_throw {
	std::size_t part; // 0-3 for the tracks a-d
	char state; // '0' or '1'
};

// the throw the event named Event stands for, in the cross switch named Switch. nothing for an event which isn't a throw of it: one
// with a name shorter than that of the switch, or with more than four characters past it
inline std::optional<cross_switch_throw> throw_of(std::string_view const Event, std::string_view const Switch)
{
	if (Event.size() < Switch.size() || Event.size() - Switch.size() > 4)
		return std::nullopt;
	auto const ending{Event.substr(Switch.size())};
	// the place of the last such character, counted from 1; 0 without one
	auto const last = [ending](char const Character) { return ending.find_last_of(Character) + 1; };

	// the letter which comes last names the track, d without any of them
	std::array<std::size_t, 4> const letters{last('a'), last('b'), last('c'), last('d')};
	auto const latest{std::ranges::max_element(letters)};
	auto const part{*latest == 0 ? letters.size() - 1 : static_cast<std::size_t>(latest - letters.begin())};
	return cross_switch_throw{part, last('0') > last('1') ? '0' : '1'};
}

} // namespace scene
