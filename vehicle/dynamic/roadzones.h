/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <cstddef>
#include <unordered_map>
#include <vector>

class TTrack;
class path_table;

// the crossing zones of the road collisions of vehicle_table::update_road_contacts() (vehicle/roadcontact.h): the tracks
// where a road crosses the rails (a level crossing, with a roadpoint of its own or a road of an older scenery laid across the
// rails) or another road (a junction, the ways of a crossroads track), found in the plan by world/WayCrossing.h. each zone
// takes the tracks within a vehicle length of the crossing too, so that a vehicle with its axles on the tracks next to a short
// piece of track at the crossing is found as well. made once, from the scenery, the first time the contacts are looked for, and
// again after the editor changed the tracks. a vehicle with no axle on any of these tracks is never looked at
class RoadZones
{
public:
	// the zones of all the tracks; again when a rail or road track was added, or the editor changed one in place (Invalidate())
	void Build(path_table const &paths);
	bool BuiltFor(path_table const &paths);
	void Invalidate() { built = false; }
	// the tracks whose vehicles a vehicle on the track can run into, none for a track in no zone. a crossroads track whose ways
	// cross has itself among them
	std::vector<TTrack const *> const *ZonesOf(TTrack const *track) const;
	// the pairs of tracks found crossing: a road and the rails, and two roads
	std::size_t RailCrossings() const { return railCrossings; }
	std::size_t RoadCrossings() const { return roadCrossings; }
	// the tracks in any zone
	std::size_t TrackCount() const { return byTrack.size(); }

private:
	std::unordered_map<TTrack const *, std::vector<TTrack const *>> byTrack;
	std::size_t railCrossings{0};
	std::size_t roadCrossings{0};
	std::size_t trackCount{0};
	bool built{false};
};
