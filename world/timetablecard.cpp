/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "world/timetablecard.h"

#include <algorithm>
#include <cctype>
#include <format>
#include <string_view>

namespace timetable {

namespace {

// HH:MM moved by the minutes, round the clock. any other text stays as it is
std::string movedClock(std::string const &text, int const minutes) {
	if (auto const digit = [&text](std::size_t const index) { return std::isdigit(static_cast<unsigned char>(text[index])) != 0; };
	    text.size() != 5 || text[2] != ':' || false == (digit(0) && digit(1) && digit(3) && digit(4))) {
		return text;
	}
	auto constexpr day{24 * 60};
	auto const time{((text[0] - '0') * 10 + (text[1] - '0')) * 60 + (text[3] - '0') * 10 + (text[4] - '0')};
	auto const moved{((time + minutes) % day + day) % day};
	return std::format("{:02}:{:02}", moved / 60, moved % 60);
}

} // namespace

std::shared_ptr<Card const> MovedInTime(Card const &Source, int const Minutes) {
	auto card{std::make_shared<Card>(Source)};
	for (auto &page : card->pages) {
		for (auto &element : page.elements) {
			if (element.clock) {
				element.text = movedClock(element.text, Minutes);
			}
		}
	}
	return card;
}

} // namespace timetable
