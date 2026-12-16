/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <array>
#include <cstddef>
#include <unordered_map>
#include <vector>

class TTrack;
class path_table;

// the crossing zones of the road collisions of vehicle_table::updateRoadContacts() (vehicle/roadcontact.h): the tracks
// where a road crosses the rails (a level crossing, with a roadpoint of its own or a road of an older scenery laid across the
// rails) or another road (a junction, the ways of a crossroads track), found in the plan by world/WayCrossing.h. each zone
// takes the tracks within a vehicle length of the crossing too, so that a vehicle with its axles on the tracks next to a short
// piece of track at the crossing is found as well. made once, from the scenery, the first time the contacts are looked for, and
// again after the editor changed the tracks. a vehicle with no axle on any of these tracks is never looked at
class RoadZones
{
public:
	// the zones of all the tracks; again when a rail or road track was added, or the editor changed one in place (Invalidate())
	void Build(path_table const &paths, bool junctions);
	bool BuiltFor(path_table const &paths);
	void Invalidate()
	{
		built = false;
		lookups.clear();
	}
	// the tracks whose vehicles a vehicle on the track can run into, none for a track in no zone. a crossroads track whose ways
	// cross has itself among them
	std::vector<TTrack const *> const *ZonesOf(TTrack const *track) const;
	// the tracks a vehicle is on: the one it is listed on and those of its axles
	using Tracks = std::array<TTrack const *, 3>;
	using Zones = std::vector<std::vector<TTrack const *> const *>;
	// the zones of those tracks, each once: kept for the vehicle at the place in the vehicle table, and looked up again only when
	// its tracks change. most vehicles have none, for the price of comparing three pointers
	Zones const &ZonesOfVehicle(std::size_t place, Tracks const &tracks);
	// room for the zones of that many vehicles of the table, so that ZonesOfVehicle() of different ones can be called at once
	void MakeRoom(std::size_t vehicles);
	// the pairs of tracks found crossing: a road and the rails, and two roads
	std::size_t RailCrossings() const { return railCrossings; }
	std::size_t RoadCrossings() const { return roadCrossings; }
	// the tracks in any zone
	std::size_t TrackCount() const { return byTrack.size(); }

private:
	std::unordered_map<TTrack const *, std::vector<TTrack const *>> byTrack;
	struct Lookup
	{
		Tracks tracks{};
		Zones zones;
	};
	std::vector<Lookup> lookups;
	std::size_t railCrossings{0};
	std::size_t roadCrossings{0};
	std::size_t trackCount{0};
	bool built{false};
};
