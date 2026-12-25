/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <cmath>

namespace timetable_snapshot
{

// minutes from the scheduled time of the day to the other one, both in minutes of the day: positive when it is past the
// scheduled one. the shorter way round midnight
inline double MinutesAfter(double const now, double const scheduled)
{
	double constexpr day{24.0 * 60.0};
	auto const difference{std::fmod(now - scheduled, day)};
	if (difference > day / 2)
		return difference - day;
	if (difference < -day / 2)
		return difference + day;
	return difference;
}

} // namespace timetable_snapshot
