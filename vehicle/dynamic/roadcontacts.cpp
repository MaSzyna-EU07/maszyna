/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the road collisions of the vehicles of the scenery (physics.collisions.road): the road vehicles and the trains at the level
// crossings, the road vehicles at the junctions, see vehicle/roadcontact.h

#include "stdafx.h"
#include "vehicle/DynObj.h"
#include "physics/vehicle.h"
#include "simulation/simulation.h"
#include "utilities/Globals.h"
#include "utilities/Logs.h"
#include "vehicle/dynamic/internal.h"
#include "vehicle/dynamic/roadzones.h"
#include "world/Track.h"

#include <algorithm>
#include <array>
#include <cstddef>
#include <cmath>
#include <format>
#include <utility>
#include <vector>

namespace
{

// a vehicle the road contacts take: enabled, on the rails or on a road, and not derailed. a wreck sliding off its lane, as any
// vehicle off the track, meets the others in update_off_track_contacts()
bool on_its_track(TDynamicObject const &vehicle)
{
	return vehicle.bEnabled && (vehicle.physics->CategoryFlag & 3) != 0 && false == vehicle.physics->OffTrack.active() && false == vehicle.physics->DamageFlag.HasAll(VehicleDamage::derailed);
}

// the vehicle with each of the others on the track
void pair_with(TDynamicObject *vehicle, TTrack const &track, std::vector<std::pair<TDynamicObject *, TDynamicObject *>> &pairs)
{
	for (auto *other : track.Dynamics)
	{
		if (other != vehicle)
		{
			pairs.emplace_back(vehicle, other);
		}
	}
}

} // namespace

void vehicle_table::updateRoadContacts(double const deltaTime)
{
	// physics.collisions new: the contacts act; monitor: the log tells of them, the vehicles go through each other as before
	auto const acting{Global.collisions == global_settings::collision_model::physical && Global.collisions_road};
	auto const watching{Global.collisions == global_settings::collision_model::monitor && Global.collisions_road};
	if ((false == acting && false == watching) || deltaTime <= 0.0)
	{
		return;
	}
	if (roadZones == nullptr)
	{
		roadZones = std::make_shared<RoadZones>();
	}
	if (false == roadZones->BuiltFor(simulation::Paths))
	{
		auto const started{off_track_clock::now()};
		roadZones->Build(simulation::Paths);
		WriteLog(std::format("road collisions: the crossing zones of {} level crossings and {} crossings of roads, over {} tracks, made in {:.0f} ms", roadZones->RailCrossings(),
		                     roadZones->RoadCrossings(), roadZones->TrackCount(), vehicle_dynamic::seconds_since(started) * 1000.0));
	}
	if (roadZones->TrackCount() == 0)
	{
		return;
	}
	// the moving vehicles with an axle in a crossing zone, with those on the other tracks of the zone: most have none
	roadPairs.clear();
	for (auto *vehicle : m_items)
	{
		if (on_its_track(*vehicle) && std::abs(vehicle->physics->V()) > 0.01)
		{
			gatherRoadPairs(vehicle);
		}
	}
}

void vehicle_table::gatherRoadPairs(TDynamicObject *vehicle)
{
	// the track it is listed on and those of its axles, each once
	std::array<TTrack const *, 3> const tracks{vehicle->MyTrack, vehicle->Axle0.GetTrack(), vehicle->Axle1.GetTrack()};
	for (std::size_t index = 0; index < tracks.size(); ++index)
	{
		auto const *track{tracks[index]};
		auto const before{tracks.begin() + static_cast<std::ptrdiff_t>(index)};
		if (track == nullptr || std::ranges::find(tracks.begin(), before, track) != before)
		{
			continue;
		}
		if (auto const *zones{roadZones->ZonesOf(track)}; zones != nullptr)
		{
			std::ranges::for_each(*zones, [this, vehicle](TTrack const *other) { pair_with(vehicle, *other, roadPairs); });
		}
	}
}
