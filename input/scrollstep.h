/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the steps of a control moved by scrolling

#pragma once

#include <cmath>

namespace input
{

// a wheel scrolls by whole notches, a trackpad by many small steps (a tenth of its deltas on macOS). the scrolling of one
// direction is gathered in gathered, and makes a step of the control once it amounts to a whole notch: 1 or -1, else 0.
// scrolling with Ctrl turns the field of view instead: it makes no step and drops what was gathered
inline int ScrollStep(double &gathered, double const offset, bool const fieldOfView)
{
	if (fieldOfView)
	{
		gathered = 0.0;
		return 0;
	}
	if (offset * gathered < 0.0)
	{
		// the direction changed
		gathered = 0.0;
	}
	gathered += offset;
	if (std::abs(gathered) < 1.0)
	{
		return 0;
	}
	gathered = 0.0;
	return offset > 0.0 ? 1 : -1;
}

} // namespace input
