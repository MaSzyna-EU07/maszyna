/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "simulation/regiontrack.h"

#include "world/Track.h"

#include <format>

namespace simulation::region_release {

std::string refusal_of_inside_track(TTrack const *Track, std::unordered_set<TIsolated const *> const &Sharedsections)
{
	// the road stays in the table of the roads, and its junctions keep the lanes they join
	if (Track->m_road != nullptr)
		return std::format("its track \"{}\" is a lane of a road", Track->name());
	if (false == Track->Dynamics.empty())
		return std::format("a vehicle stands on its track \"{}\"", Track->name());
	if (Track->InMovement() || (Track->SwitchExtension != nullptr && Track->SwitchExtension->pNextAnim != nullptr))
		return std::format("its track \"{}\" is moving", Track->name());
	// loaded anew it would have the buckle of the scenery, or none
	if (Track->buckle_changed())
		return std::format("its track \"{}\" was buckled or straightened during the game", Track->name());
	for (auto const *isolated : Track->Isolated)
	{
		if (Sharedsections.contains(isolated))
			return std::format("its isolated section \"{}\" reaches tracks outside it", isolated->asName);
	}
	return {};
}

} // namespace simulation::region_release
