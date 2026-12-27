/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the frequency the inverters sound at, from the tables ffList and ffBrakeList of the .fiz

#pragma once

#include "physics/vehicle.h"

#include <algorithm>

namespace physics
{

// the frequency of the inverters at the given frequency of the motors, between the rows of the table, of which Size (1 or more) are
// given. above the last one it drops to nothing within 1 Hz, towards an empty row after it
inline double inverter_frequency(TFFSchemeTable const &Table, int const Size, double const Supply)
{
	auto const last{std::min(Size, static_cast<int>(std::size(Table))) - 1};
	auto row{0};
	while (row < last && Table[row + 1].v < Supply)
		++row;
	auto const next{row + 1 < static_cast<int>(std::size(Table)) ? Table[row + 1] : TFFScheme{}};
	return (Supply - Table[row].v) / std::max(1.0, next.v - Table[row].v) * (next.freq - Table[row].freq) + Table[row].freq;
}

} // namespace physics
