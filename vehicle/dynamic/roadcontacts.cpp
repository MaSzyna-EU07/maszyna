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

// coupled to each other, or the neighbours the search along the track found: their ends meet, in the collisions of
// physics::Vehicle::CollisionDetect()
bool in_line(TDynamicObject const &first, TDynamicObject const &second)
{
	return std::ranges::any_of(VehicleEnds, [&first, &second](VehicleEnd const end) {
		auto const &coupler{first.physics->Couplers[end]};
		return (coupler.Connected == second.physics && coupler.CouplingFlag != Coupling::none) || first.physics->Neighbours[end].vehicle == &second ||
		       second.physics->Neighbours[end].vehicle == &first;
	});
}

bool road_vehicle(TDynamicObject const &vehicle)
{
	return (vehicle.physics->CategoryFlag & 1) == 0;
}

// the body of the vehicle on its track, for the contact: a road vehicle has no buffers, which derail_motion::footprint_of() takes
// off its length, and the height of its definition, which for a rail vehicle up to 2 m is the height of its floor
derail_motion::footprint contact_print_of(TDynamicObject const &vehicle)
{
	auto const &physics{*vehicle.physics};
	derail_motion::pose pose;
	pose.position = vehicle.GetPosition();
	pose.front = vehicle.VectorFront();
	pose.left = vehicle.VectorLeft();
	pose.up = vehicle.VectorUp();
	if (road_vehicle(vehicle))
	{
		return derail_motion::footprint_of(pose, physics.Dim.L + 2.0 * derail_motion::buffer_length, physics.Dim.W > 0.5 ? physics.Dim.W : 1.8, physics.Dim.H > 0.5 ? physics.Dim.H : 1.5);
	}
	return derail_motion::footprint_of(pose, physics.Dim.L, physics.Dim.W > 0.5 ? physics.Dim.W : 3.0, physics.Dim.H > 2.0 ? physics.Dim.H : 4.0);
}

// along its track, level, the way its front faces
glm::dvec3 guide_of(TDynamicObject const &vehicle)
{
	glm::dvec3 const front{vehicle.VectorFront().x, 0.0, vehicle.VectorFront().z};
	auto const length{glm::length(front)};
	return length > 1e-6 ? front / length : glm::dvec3{0.0, 0.0, 1.0};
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
	if (roadPairs.empty() && roadMeetings.empty())
	{
		return;
	}
	// each pair once, the first of it the earlier in the table: in the same order in every run
	for (auto &[first, second] : roadPairs)
	{
		if (second->m_tableindex < first->m_tableindex)
		{
			std::swap(first, second);
		}
	}
	std::ranges::sort(roadPairs, {}, [](auto const &pair) { return std::pair{pair.first->m_tableindex, pair.second->m_tableindex}; });
	auto const repeated{std::ranges::unique(roadPairs)};
	roadPairs.erase(repeated.begin(), repeated.end());
	for (auto &[vehicles, meeting] : roadMeetings)
	{
		meeting.seen = false;
	}
	for (auto const &[first, second] : roadPairs)
	{
		roadContact(*first, *second, acting);
	}
	// the contacts which ended: told in the log
	std::erase_if(roadMeetings, [acting](auto const &entry) {
		if (entry.second.seen)
		{
			return false;
		}
		WriteLog(std::format("{} {} no longer in contact, overlapped by up to {:.2f} m", acting ? "road collision:" : "road collision monitor:", entry.second.names, entry.second.depth));
		return true;
	});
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

void vehicle_table::roadContact(TDynamicObject &first, TDynamicObject &second, bool const acting)
{
	// the hits act from the next stage of the road collisions on; till then they are only told, with physics.collisions monitor
	if (acting)
	{
		return;
	}
	// two vehicles on the rails meet by their buffers and at the switches, not here
	if (false == on_its_track(first) || false == on_its_track(second) || (false == road_vehicle(first) && false == road_vehicle(second)) || in_line(first, second))
	{
		return;
	}
	// the bounding circles first
	auto const apart{second.GetPosition() - first.GetPosition()};
	if (auto const reach{0.5 * (first.physics->Dim.L + second.physics->Dim.L) + std::max(first.physics->Dim.W, second.physics->Dim.W) + 1.0};
	    glm::length(glm::dvec3{apart.x, 0.0, apart.z}) > reach)
	{
		return;
	}
	auto const hit{derail_motion::collide(contact_print_of(first), contact_print_of(second))};
	if (false == hit.has_value())
	{
		return;
	}
	auto const firstVelocity{guide_of(first) * first.physics->V()};
	auto const secondVelocity{guide_of(second) * second.physics->V()};
	auto const closing{-glm::dot(secondVelocity - firstVelocity, hit->normal)};
	auto const key{std::pair<TDynamicObject const *, TDynamicObject const *>{&first, &second}};
	auto found{roadMeetings.find(key)};
	if (found == roadMeetings.end())
	{
		if (closing <= 0.0)
		{
			// in each other without closing in: placed so by the scenery. nothing to tell
			return;
		}
		// the one that runs into the other: of the two the one going more towards it
		auto const strikes{glm::dot(firstVelocity, hit->normal) >= -glm::dot(secondVelocity, hit->normal)};
		auto const &striker{strikes ? first : second};
		auto const &struck{strikes ? second : first};
		WriteLog(std::format("{} {} {} {} at {:.0f} km/h, closing in at {:.0f} km/h", acting ? "road collision:" : "road collision monitor:", striker.physics->Name, acting ? "hit" : "would hit",
		                     struck.physics->Name, std::abs(striker.physics->V()) * 3.6, closing * 3.6));
		found = roadMeetings.try_emplace(key).first;
		found->second.names = std::format("{} and {}", first.physics->Name, second.physics->Name);
	}
	auto &meeting{found->second};
	meeting.seen = true;
	meeting.depth = std::max(meeting.depth, hit->depth);
}
