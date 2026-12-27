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
#include <cmath>
#include <cstddef>
#include <deque>
#include <mutex>
#include <optional>
#include <unordered_map>
#include <vector>

#include <glm/glm.hpp>

class TTrack;
class path_table;

// what vehicle_table::CrossingClosed() found last at a level crossing, and when. the only part of a crossing which changes after
// RoadZones made it, so guarded, for the drivers of the cars which might some day be updated at once
class CrossingLook
{
public:
	// [s] of the simulation between two looks at the same crossing: a train at 160 km/h comes 44 m nearer meanwhile
	static constexpr double recheck{1.0};
	CrossingLook() = default;
	// a copy of a crossing is looked at anew
	CrossingLook(CrossingLook const &) {}
	CrossingLook(CrossingLook &&) noexcept {}
	CrossingLook &operator=(CrossingLook const &) { return *this; }
	CrossingLook &operator=(CrossingLook &&) noexcept { return *this; }
	~CrossingLook() = default;
	// what was found less than Within [s] before Now, if anything
	std::optional<bool> Recent(double const Now, double const Within) const
	{
		std::scoped_lock const guard{lock};
		if (std::abs(Now - checkedAt) < Within)
		{
			return closed;
		}
		return std::nullopt;
	}
	// when that was, for a simulation snapshot
	double CheckedAt() const
	{
		std::scoped_lock const guard{lock};
		return checkedAt;
	}
	void Store(double const Now, bool const Closed) const
	{
		std::scoped_lock const guard{lock};
		checkedAt = Now;
		closed = Closed;
	}

private:
	mutable std::mutex lock;
	mutable double checkedAt{-1.0e9};
	mutable bool closed{false};
};

// a level crossing: where a road track goes over a rail track, as the ways of the two overlap in the plan (waycrossing::Overlap).
// the AI of the road vehicles waits short of it while a train is on it or comes (crossing_yield)
struct LevelCrossing
{
	TTrack const *road{nullptr};
	TTrack const *rail{nullptr};
	double roadFrom{0.0}; // [m] along the road track from its point 1, where it comes into the room of the rails
	double roadTo{0.0}; // and where it leaves it
	double railFrom{0.0}; // [m] the same along the rail track
	double railTo{0.0};
	glm::dvec3 point{0.0}; // where the axes of the two come nearest to each other, in the world
	CrossingLook look;
};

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
	// the level crossings the road track goes over, none for one that goes over no rails. only a road track of one way has them:
	// the ways of a crossroads track at a crossing aren't told apart
	std::vector<LevelCrossing const *> const *CrossingsOf(TTrack const *road) const;
	// all of them, in the order they were found in
	std::deque<LevelCrossing> const &LevelCrossings() const { return crossings; }

private:
	std::unordered_map<TTrack const *, std::vector<TTrack const *>> byTrack;
	std::deque<LevelCrossing> crossings;
	std::unordered_map<TTrack const *, std::vector<LevelCrossing const *>> crossingsByRoad;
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
