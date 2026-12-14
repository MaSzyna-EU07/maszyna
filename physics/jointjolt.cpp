/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "physics/jointjolt.h"

#include "utilities/utilities.h"

namespace joint_jolt {

double strength(double const Vmax, double const Velocity, int const Damage) {
	// the arguments keep the order they had up to 26.05.1, 0 in place of the value and the figure in place of the
	// upper limit, so they work out as the old clamp worked them out up to 26.05.1: the headroom is
	// Vmax - (Vel + 0.32 Vmax) whatever its sign. the float figures are those of 26.05.1 too
	double const headroom = safe_clamp(0.0, Vmax, Vmax - (Velocity + Vmax * 0.32f));
	return headroom * .05f * (static_cast<float>(Damage) * 0.25f);
}

shake on_plain_track(double const Strength) {
	return {safe_clamp(0.0, 4.0, Strength), 0.0};
}

shake on_switch(double const Strength, int const Axle) {
	return {safe_clamp(0.0, 2.0, Strength), safe_clamp(0.0, 1.0, Strength) * ((Axle % 2) != 0 ? 1 : -1)};
}

} // namespace joint_jolt
