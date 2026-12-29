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

#include "world/Track.h"

// how much light reaches a vehicle on the tracks of an environment (TDynamicObject::fShade)
namespace environment_shade
{

// the brightness on a track: less in a canyon, the least in a tunnel, full anywhere else
constexpr float Brightness(TEnvironmentType const Environment)
{
	switch (Environment)
	{
	case e_canyon:
		return 0.65f;
	case e_tunnel:
		return 0.2f;
	default:
		return 1.f;
	}
}

// the shade of a vehicle with an axle on a track of the environment First and the other one on a track of the environment Second,
// Share of the way between the axles lying on the first one. 0 stands for the ordinary light: both axles on flat ground.
// both on two tracks of one environment which is neither flat, a canyon nor a tunnel (a bridge, a bank, mountains): the shade stays
// as it was, Former
inline float Between(TEnvironmentType const First, TEnvironmentType const Second, float const Share, float const Former)
{
	if (First != Second)
		return std::lerp(Brightness(Second), Brightness(First), Share);
	if (First == e_flat)
		return 0.f;
	return ((First == e_canyon) || (First == e_tunnel)) ? Brightness(First) : Former;
}

} // namespace environment_shade
