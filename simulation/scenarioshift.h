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

// the shift of the hours of the scenario (scenario.time.offset, or what scenario.time.override and scenario.time.current make of it)
namespace scenario_shift {

// in whole minutes. the hours of a number of minutes are seldom an exact float: cut off instead of rounded, a shift of 5 minutes
// came out as 4. the clock, the timetables and the event launchers take it from here, so they go together
inline int Minutes(float const Hours) {
	return static_cast<int>(std::lround(Hours * 60.f));
}

} // namespace scenario_shift
