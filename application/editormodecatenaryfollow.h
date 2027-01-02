/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include "utilities/uuid.hpp"
#include "world/Segment.h"
#include "world/catenary_follow.h"

#include <cstddef>
#include <map>
#include <set>
#include <vector>

class TTrack;

// the catenary goes with the tracks edited (catenary::follower): the tracks changed are only noted while they're being changed, dragged
// ones included, and the poles over them go up or down once, when the change is over
class catenary_track_follower
{
  public:
	// what happens to the tracks, as the editor hears of it
	void track_captured(TTrack const &Track); // about to be changed or just taken away
	void tracks_committed(std::vector<TTrack *> const &Tracks);

	bool waiting() const { return false == m_before.empty() || false == m_made.empty(); }
	double changed_time() const { return m_time; } // of the last change waiting
	// the catenary fitted to the tracks as they are now
	catenary::follower::outcome follow();
	void forget(); // the changes waiting and what the poles were fitted to

	// a track as it was before the changes waiting
	struct kept_track
	{
		std::vector<segment_data> paths;
		UID uuid;
	};

  private:
	std::map<TTrack const *, kept_track> m_before;
	std::set<TTrack const *> m_made; // laid or brought back since, without a shape before
	double m_time{0.0};
	catenary::follower m_follower;
};
