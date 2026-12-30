/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include "world/Track.h"

#include <algorithm>
#include <cmath>

// how much louder or quieter the vehicles on a track are heard for its quality and for what is around it
namespace track_noise
{

// by the quality flag of the track: from 0.8 for 0 to 1.2 for FullFlag, and in the same proportion on up to Limit times that way
inline double Quality(int const Flag, double const FullFlag = 20.0, double const Limit = 1.0)
{
	return std::lerp(0.8, 1.2, std::clamp(Flag / FullFlag, 0.0, Limit));
}

// the clatter of the wheels grows with the flag twice as fast as the other noise, and up to 1.4
inline double ClatterQuality(int const Flag)
{
	return Quality(Flag, 10.0, 1.5);
}

// by what is around the track: louder in a tunnel and on a bridge
constexpr double Environment(TEnvironmentType const Around)
{
	switch (Around)
	{
	case e_tunnel:
		return 1.3;
	case e_bridge:
		return 1.5;
	default:
		return 1.0;
	}
}

} // namespace track_noise
