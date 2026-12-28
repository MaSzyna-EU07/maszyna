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
#include <optional>

// when the fireworks of the New Year's Eve are let off (world/fireworks.h): from 23:45 on the 31st of December slowly more and more,
// the most from 23:58 to 00:02, then fewer till 00:07. the moments are in seconds from midnight, below zero before it
namespace fireworks
{

inline constexpr double Start{-15.0 * 60.0};
inline constexpr double PeakStart{-2.0 * 60.0};
inline constexpr double PeakEnd{2.0 * 60.0};
inline constexpr double End{7.0 * 60.0};

// shells let off in a second: the first and the last ones, and the most
inline constexpr double FewestShells{0.04};
inline constexpr double MostShells{12.0};

// the moment of the show at the date and SecondOfDay seconds after its midnight; none out of the show
constexpr std::optional<double> MomentAt(int const Month, int const Day, double const SecondOfDay)
{
	if ((Month == 12) && (Day == 31) && (SecondOfDay >= Start + 86400.0))
	{
		return SecondOfDay - 86400.0;
	}
	if ((Month == 1) && (Day == 1) && (SecondOfDay < End))
	{
		return SecondOfDay;
	}
	return std::nullopt;
}

// shells let off in a second at a moment, on the average
constexpr double ShellsPerSecond(double const Moment)
{
	if ((Moment < Start) || (Moment >= End))
	{
		return 0.0;
	}
	// 0 at the ends of the show, 1 at the peak
	auto const share{std::min({1.0, (Moment - Start) / (PeakStart - Start), (End - Moment) / (End - PeakEnd)})};
	// few of them for long, most of the growth just before the peak
	return FewestShells + (MostShells - FewestShells) * share * share * share;
}

} // namespace fireworks
