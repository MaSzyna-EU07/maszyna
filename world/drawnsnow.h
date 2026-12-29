/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the snow on a track as it is drawn (TTrack::snow_drawn()): every stretch the wheels went over, and how much snow had been brought
// (snow_cover::brought()) as they last did. the physics keeps one stretch a passage (track_snow), told by the pivots of the bogies,
// which it forgets after a while; drawn by that one, the snow would come back under the vehicles standing

#pragma once

#include "world/trackpassages.h"

#include <vector>

class DrawnSnow
{
  public:
	// m within which two stretches touch, and a place is still on one: the maps of the snow hold the places in single precision
	static constexpr double EDGE{0.02};
	// m of the snow brought within which it counts as the same, what the maps show of it (sky_occlusion::update_track_snow())
	static constexpr double STEP{0.005};

	// m to the end of any track
	static constexpr double WHOLE{1.0e9};

	struct Stretch
	{
		double from{0.0};
		double to{0.0};
		double brought{0.0};
		bool operator==(Stretch const &) const = default;
	};

	// wheels went over First..Last with so much snow Brought until then. returns: whether anything was left there to clear
	bool Clear(double First, double Last, double Brought);
	// the snow which had been brought when wheels last went over the place at Distance, 0 where none did
	double BroughtAt(double Distance) const;
	// along the track, none over another
	std::vector<Stretch> const &Stretches() const
	{
		return m_stretches;
	}
	// those of a saved simulation
	void Restore(std::vector<Stretch> const &Stretches)
	{
		m_stretches = Stretches;
	}
	// what one saved without them knows: the passages of the physics, by the metre these count as cleared around them, about as far
	// as the wheels stand from the pivots
	void Restore(track_snow const &Passages);

  private:
	std::vector<Stretch> m_stretches;
};
