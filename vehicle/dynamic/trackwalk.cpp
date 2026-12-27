/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "vehicle/dynamic/trackwalk.h"

#include <cstddef>
#include <cstdlib>

#include "world/Segment.h"
#include "world/Track.h"
#include "world/crossways.h"

namespace vehicle_dynamic
{

TTrack const *NextTrack(TTrack const *track, int &direction)
{
	if (track == nullptr)
	{
		return nullptr;
	}
	if (direction > 0)
	{
		// towards point 2 of the track
		if (track->iNextDirection != 0)
		{
			// the next track is joined by its point 2
			direction = -direction;
		}
		return track->CurrentNext();
	}
	// towards point 1
	if (track->iPrevDirection == 0)
	{
		// the previous track isn't joined by its point 2
		direction = -direction;
	}
	return track->CurrentPrev();
}

double WayLength(TTrack const &Track, int const Way)
{
	if (Way != 0 && Track.eType == tt_Cross && Track.SwitchExtension != nullptr)
	{
		if (auto const &segment{Track.SwitchExtension->Segments[static_cast<std::size_t>(std::abs(Way) - 1)]}; segment != nullptr)
		{
			return segment->GetLength();
		}
	}
	return Track.Length();
}

TrackWalk::TrackWalk(TTrack const *Track, int const Direction, int const Way) : track{Track}, direction{Direction}, way{Way} {}

bool TrackWalk::OnCrossroads() const
{
	return track != nullptr && track->eType == tt_Cross && track->SwitchExtension != nullptr;
}

int TrackWalk::Leave()
{
	if (track == nullptr)
	{
		return 0;
	}
	if (OnCrossroads())
	{
		crossed = true;
		if (way != 0)
		{
			// by the end the way leads to, as an axle leaves it. only plain roads are joined to a crossroads, never another one
			auto turned{static_cast<double>(direction)};
			track = track->Connected(way, turned);
			direction = turned > 0.0 ? 1 : -1;
			way = 0;
			return 0;
		}
	}
	auto const entry{direction > 0 ? track->iNextDirection : track->iPrevDirection};
	track = NextTrack(track, direction);
	return entry;
}

void TrackWalk::GetOn(int const Entry, int const Wish)
{
	way = cross_ways::Route(track->SwitchExtension->iRoads, Entry, Wish);
	direction = way > 0 ? 1 : -1;
}

} // namespace vehicle_dynamic
