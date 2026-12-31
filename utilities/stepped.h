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
#include <limits>
#include <vector>

// the places from From up to To (To itself included when a step falls on it), Step apart, each the one before it with the step added
inline std::vector<double> stepped(double const From, double const To, double const Step)
{
	std::vector<double> places;
	auto place{From};
	while (place <= To)
	{
		places.push_back(place);
		place += Step;
	}
	return places;
}

// the same, To itself left out
inline std::vector<double> stepped_below(double const From, double const To, double const Step)
{
	return stepped(From, std::nextafter(To, std::numeric_limits<double>::lowest()), Step);
}

// the values from From up to To, each the one before it so many times
inline std::vector<double> scaled(double const From, double const To, double const Times)
{
	std::vector<double> values;
	auto value{From};
	while (value <= To)
	{
		values.push_back(value);
		value *= Times;
	}
	return values;
}
