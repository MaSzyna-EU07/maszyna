/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include "world/TrkFoll.h"

#include <algorithm>
#include <array>

// the tracks the wheels of a bogie went over as its vehicle moved by Distance: from the ones Reach m before the pivot (Axle, where it
// is now) to those as far behind it, and back to where these were before the move. the Probe (TTrackFollower::MakeProbe()) gives the
// stretches of the tracks
inline void SweepWheels(TTrackFollower const &Axle, TTrackFollower &Probe, double const Reach, double const Distance)
{
	for (auto const way : std::array{Reach + std::max(0.0, -Distance), -Reach - std::max(0.0, Distance)})
	{
		if (Probe.Place(Axle.GetTrack(), Axle.Path(), Axle.GetTranslation(), Axle.GetDirection(), 0, 0))
			Probe.Move(way, false);
	}
}
