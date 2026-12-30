/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/
#pragma once

#include "editor/editorGeometry.hpp"
#include "world/Track.h"

// what the terrain model and the tracks put onto it both ask of a track

// m, the squares of the plan the points of the lines are kept in
inline double constexpr kPlanCell{50.0};

// a path whose ends lie this far apart is an error of the scenery, as a point typed wrong: no grade line, no formation and no
// terrain along it
inline double constexpr broken_path{5000.0};

inline bool rail(TTrack const &Track)
{
	if ((Track.iCategoryFlag & 15) != 1 || Track.m_editorremoved || Track.m_paths.empty())
		return false;
	auto const &path{Track.m_paths.front()};
	return geometry::plan_distance(path.points[segment_data::point::start], path.points[segment_data::point::end]) <= broken_path;
}

// a bridge or a tunnel keeps the model under it as it is, and a turntable its pit
inline bool shapes_ground(TTrack const &Track)
{
	return Track.eEnvironment != e_bridge && Track.eEnvironment != e_tunnel && Track.eType != tt_Table;
}
