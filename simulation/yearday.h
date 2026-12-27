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

// the calendar of the scenario's clock (simulation/simulationtime.h)
namespace calendar {

struct date {
	int day;
	int month;
};

// the date of a day of the year, the 1st being the 1st of January. a day the year doesn't have gives the nearest one it has
constexpr date date_of_day(int const Yearday, bool const Leap) {
	std::array<int, 12> const lengths{31, Leap ? 29 : 28, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31};
	date result{std::clamp(Yearday, 1, Leap ? 366 : 365), 1};
	for (int const length : lengths) {
		if (result.day <= length) {
			break;
		}
		result.day -= length;
		++result.month;
	}
	return result;
}

constexpr bool leap_year(int const Year) {
	return (Year % 4 == 0 && Year % 100 != 0) || Year % 400 == 0;
}

// the day of the year of the date, back from date_of_day(). a month the year doesn't have is taken as the nearest one it has
constexpr int day_of_date(date const Date, bool const Leap) {
	std::array<int, 12> const lengths{31, Leap ? 29 : 28, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31};
	auto result{Date.day};
	for (int month{1}; month < std::clamp(Date.month, 1, 12); ++month) {
		result += lengths[month - 1];
	}
	return result;
}

} // namespace calendar
