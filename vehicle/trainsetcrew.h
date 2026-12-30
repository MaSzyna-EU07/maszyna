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
#include <cstddef>
#include <span>

// which of the drivers of a trainset drives it. a trainset can have a driver in more than one of its vehicles, two locomotives
// coupled by control with a driver in each, say. the timetable went to the last of them, who then drove from the locomotive
// behind: the commands of a cab go only to the vehicles behind it (physics::Vehicle::SendCtrlToNext()), so the locomotive
// ahead never got the one closing its line breaker, and the train stood for good
namespace trainset_crew {

struct Driver
{
	bool facesFront; // the driver's cab looks towards the vehicle the trainset lists first, not towards the last one
};

// slower than this the trainset stands [km/h] (EU07_AI_NOMOVEMENT)
inline constexpr float standing{0.05f};

// whether the trainset goes with the vehicle listed last ahead. with a speed above 0 the first one goes ahead, in a trainset
// placed as reversed the last one
inline bool GoesBackwards(float const Velocity, bool const Reversed)
{
	return std::abs(Velocity) > standing && (Velocity > 0.f) == Reversed;
}

// the number of the driver who drives the trainset, of Drivers in the order of their vehicles in it: the one farthest ahead who
// looks the way the train goes, so that all of it is behind the cab. a trainset standing goes the way its first vehicle is at.
// with nobody looking that way it's the one farthest behind, who has all of the train on the other side.
// Drivers has at least one driver
inline std::size_t Leading(std::span<Driver const> const Drivers, float const Velocity, bool const Reversed)
{
	auto const count{Drivers.size()};
	auto const backwards{GoesBackwards(Velocity, Reversed)};
	for (std::size_t step = 0; step < count; ++step)
	{
		auto const index{backwards ? count - 1 - step : step};
		if (Drivers[index].facesFront != backwards)
		{
			return index;
		}
	}
	return backwards ? 0 : count - 1;
}

} // namespace trainset_crew
