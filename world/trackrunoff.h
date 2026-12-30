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

// the tracks the simulation makes on the run past the free end of a railway track, one after another, for a vehicle which runs
// off it (TTrack::NullCreate())
namespace track_run_off {

// flags of TTrack::iCategoryFlag: made on the run, and taking the vehicles which get there off the scenery
inline constexpr int made{0x80};
inline constexpr int removing{0x100};

// how many are made in a row, 450 m each. a derailed train stops within a few of them; one which gets past them all runs away,
// and would have tracks made for it without an end
inline constexpr int limit{100};

// whether the track is the last one made: it takes the vehicles away, and none is made past it
inline bool last(TTrack const &Track)
{
	return (Track.iCategoryFlag & (made | removing)) == (made | removing);
}

// flags of the track made past the end of the Track
inline int flags_past(TTrack const &Track)
{
	auto row{1};
	for (auto const *track{&Track}; row < limit && track != nullptr && (track->iCategoryFlag & made) != 0; track = track->trPrev)
	{
		++row;
	}
	return (Track.iCategoryFlag & 15) | made | (row >= limit ? removing : 0);
}

} // namespace track_run_off
