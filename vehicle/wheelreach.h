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

// m the outermost wheels of a bogie stand from its pivot, where the vehicle's axles of the track are (TDynamicObject::Axle0, Axle1):
// half of the axle base (AxleBase). none without bogies, where those are the wheels themselves (Pivots no longer than the axle base),
// and no further than the ends of a vehicle of the given Length, as some .fiz give more than fits
inline double WheelReach(double const Pivots, double const AxleBase, double const Length)
{
	return (Pivots > AxleBase) ? std::clamp(0.5 * AxleBase, 0.0, std::max(0.0, 0.5 * (Length - Pivots))) : 0.0;
}
