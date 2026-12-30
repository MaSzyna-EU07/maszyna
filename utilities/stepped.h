/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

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
