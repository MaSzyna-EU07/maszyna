/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "rendering/common/drawdistance.h"

#include "utilities/Globals.h"

#include <algorithm>

void gfx::AdjustDistanceFactor(float const Workframerate)
{
	if (Global.targetfps != 0.0f)
	{
		if (Global.targetfps - Workframerate > 0.0f)
		{
			Global.fDistanceFactor = std::max(0.5f, Global.fDistanceFactor - 0.05f);
		}
		else
		{
			Global.fDistanceFactor = std::min(Global.gfx_distance_factor_max, Global.fDistanceFactor + 0.05f);
		}
	}
	// legacy framerate parameters
	else if (Global.fFpsAverage != 0.f)
	{
		auto const difference{Workframerate - Global.fFpsAverage};
		if (difference < -Global.fFpsDeviation)
		{
			Global.fDistanceFactor = std::min(std::max(1.0f, Global.fDistanceFactor - 0.05f), Global.gfx_distance_factor_max);
		}
		else if (difference > Global.fFpsDeviation)
		{
			Global.fDistanceFactor = std::min(std::min(3.0f, Global.fDistanceFactor + 0.05f), Global.gfx_distance_factor_max);
		}
	}
}
