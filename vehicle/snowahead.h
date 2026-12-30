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
#include <cmath>

// the snow lying on the track which an axle of a vehicle is about to run into (physics.snow)
namespace snow_ahead {

// m before the axle the snow is read at. at the axle itself there is none to find: in a frame it moves far less than the slack
// TTrack::snow_at() takes around what the passage cleared the frame before
inline constexpr double REACH{1.5};
// m at either end of a track the snow isn't read in: the wheels come to a track and leave it in steps of a frame (2 m at 144 km/h
// and 20 frames a second), so the leading axle may have left some of it uncleared there, which the ones behind don't meet
inline constexpr double ENDS{2.0};

class Axle {
public:
	// the axle came to Distance on Track, which is Length long: the snow it meets there, m. SnowAt gives the snow lying at a distance
	// on this track, without the slack
	template <typename Reading>
	double Meet(void const *Track, double const Distance, double const Length, Reading const &SnowAt)
	{
		if (Track != track)
		{
			track = Track;
			distance = Distance;
			way = 0;
		}
		else if (std::abs(Distance - distance) > 1e-4)
		{
			way = (Distance > distance ? 1 : -1);
			distance = Distance;
		}
		auto found{false};
		auto met{0.0};
		for (auto const side : {1, -1})
		{
			// the way it goes isn't known until it moves along this track: the more of the two sides
			auto const place{Distance + side * REACH};
			if ((way == -side) || (place < ENDS) || (place > Length - ENDS))
				continue;
			met = std::max(met, SnowAt(place));
			found = true;
		}
		// where nothing is read, about the join of two tracks, it goes on meeting what it met before
		if (found)
			snow = met;
		return snow;
	}
	// the axle is where no snow lies on the track
	void Clear()
	{
		*this = Axle{};
	}
	// what it met last, m
	double Snow() const
	{
		return snow;
	}

private:
	void const *track{nullptr}; // only compared, never read
	double distance{0.0};
	int way{0}; // 1 towards the end of the track, -1 towards its start, 0 not known
	double snow{0.0};
};

} // namespace snow_ahead
