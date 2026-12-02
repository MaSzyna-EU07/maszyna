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

// the power of a light point (FreeSpotLight) of an e3d file without the slot of its own for it: the files converted before the
// power was kept apart from the colour hold it in the slot of the former diffuse multiplier, or hold 0 in both slots. whether
// the diffuse colour was multiplied by it depended on what converted the model: the nvrenderer multiplied it, everything else
// left the colour as the t3d gave it. a colour of the t3d is at most 1, so a multiplied one is at most the multiplier, and a
// colour brighter than the multiplier was left as it was. dividing such a colour by a multiplier below 1 made the light of the
// lamps of a desk (HotspotPower 0.1, so 0.001) a thousand times too bright (EP09 104ec_kab_a.e3d)
namespace e3d
{

struct LegacyLightPower
{
	float power{1.f}; // the power of the light
	bool colourHoldsPower{false}; // the diffuse colour was multiplied by the power, and is to be divided by it
};

// Multiplier: the value of the slot of the former diffuse multiplier; Red, Green, Blue: the diffuse colour of the file
inline LegacyLightPower LegacyLightPowerOf(float const Multiplier, float const Red, float const Green, float const Blue)
{
	if (Multiplier <= 0.f)
	{
		// older than both: the colour as it is, at full power
		return {};
	}
	return {Multiplier, std::max({Red, Green, Blue}) <= Multiplier};
}

} // namespace e3d
