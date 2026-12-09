/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

// the speed limits of the two paths of a switch: the main one, from point 1 to point 2, and the diverging one, from point 3 to
// point 4. the scenery gives them by two entries of the track:
// - "velocity": above 0 the limit of both paths, -2 and below the limit of the diverging path only, negated; -1 none;
// - "velocitystraight", optional: the limit of the main path, over what "velocity" says of it; -1 none.
// a release which doesn't read "velocitystraight" keeps the limit of the diverging path that "velocity" gives
namespace switch_speed {

struct Entries
{
	float velocity{-1.f};
	float straight{-1.f};
};

// [km/h] the limit of the Path (0 main, 1 diverging) a switch set to it takes; -1: none of its own
constexpr float PathLimit(Entries const &Speeds, int const Path)
{
	if (Path == 0 && Speeds.straight != -1.f)
		return Speeds.straight;
	if (Speeds.velocity <= -2.f)
		return Path == 0 ? -1.f : -Speeds.velocity;
	return Speeds.velocity;
}

// [km/h] the most an event may set on the switch set to the Path; -1: no cap, the event sets what it gives
constexpr float EventCap(Entries const &Speeds, int const Path)
{
	if (Path == 0 && Speeds.straight != -1.f)
		return Speeds.straight;
	if (Speeds.velocity == -1.f)
		return -1.f;
	if (Speeds.velocity > 0.f)
		return Speeds.velocity;
	return Path == 0 ? -1.f : -Speeds.velocity;
}

// the entries for the limits [km/h] of the main and of the diverging path, -1 for none, each of them -1 or at least 2: one
// "velocity" where it says both, the diverging limit in "velocity" otherwise
constexpr Entries EntriesFor(float const Main, float const Diverging)
{
	if (Main == Diverging)
		return {Main, -1.f};
	return {Diverging == -1.f ? -1.f : -Diverging, Main};
}

} // namespace switch_speed
