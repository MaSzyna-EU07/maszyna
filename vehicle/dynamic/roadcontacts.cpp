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
#include "vehicle/roadcontact.h"
#include "utilities/utilities.h"
#include "world/Track.h"

#include <algorithm>
#include <cmath>
#include <format>
#include <numbers>
#include <string>
#include <string_view>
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

// the two near enough to touch: their bounding circles meet
bool within_reach(TDynamicObject const &first, TDynamicObject const &second)
{
	auto const apart{second.GetPosition() - first.GetPosition()};
	auto const reach{0.5 * (first.physics->Dim.L + second.physics->Dim.L) + std::max(first.physics->Dim.W, second.physics->Dim.W) + 1.0};
	return glm::length(glm::dvec3{apart.x, 0.0, apart.z}) <= reach;
}

// the vehicle with each of the others on the track within its reach; two road vehicles only with
// physics.collisions.road.junctions
void pair_with(TDynamicObject *vehicle, TTrack const &track, std::vector<std::pair<TDynamicObject *, TDynamicObject *>> &pairs)
{
	auto const roads{Global.collisions_road_junctions || false == road_vehicle(*vehicle)};
	for (auto *other : track.Dynamics)
	{
		if (other != vehicle && (roads || false == road_vehicle(*other)) && within_reach(*vehicle, *other))
		{
			pairs.emplace_back(vehicle, other);
		}
	}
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

// the log of a new contact: the one that runs into the other, of the two the one going more towards it
void tell_hit(TDynamicObject const &first, TDynamicObject const &second, glm::dvec3 const &normal, double const closing, bool const acting)
{
	auto const strikes{glm::dot(guide_of(first) * first.physics->V(), normal) >= -glm::dot(guide_of(second) * second.physics->V(), normal)};
	auto const &striker{strikes ? first : second};
	auto const &struck{strikes ? second : first};
	WriteLog(std::format("{} {} {} {} at {:.0f} km/h, closing in at {:.0f} km/h", acting ? "road collision:" : "road collision monitor:", striker.physics->Name, acting ? "hit" : "would hit",
	                     struck.physics->Name, std::abs(striker.physics->V()) * 3.6, closing * 3.6));
}

// the vehicle in the hit of vehicle/roadcontact.h
roadcontact::Body road_body_of(TDynamicObject const &vehicle)
{
	roadcontact::Body body;
	body.rail = false == road_vehicle(vehicle);
	body.mass = vehicle.physics->TotalMass();
	body.print = contact_print_of(vehicle);
	body.guide = guide_of(vehicle);
	body.speed = vehicle.physics->V();
	if (body.rail)
	{
		body.frontYield = vehicle.physics->EndGivesAt(VehicleEnd::front);
		body.rearYield = vehicle.physics->EndGivesAt(VehicleEnd::rear);
	}
	return body;
}

// a rail vehicle: its end crushed, and pushed across hard enough its wheels jump the rail at once
void damage_rail_vehicle(physics::Vehicle &physics, roadcontact::Share const &share, std::string_view const why)
{
	if (share.crush > 0.0 && share.side != roadcontact::Side::side)
	{
		physics.CrushEnd(share.side == roadcontact::Side::front ? VehicleEnd::front : VehicleEnd::rear, share.crush, why);
	}
	auto const mass{physics.TotalMass() - physics.Mred()};
	if (mass <= 0.0 || physics.DamageFlag.HasAll(VehicleDamage::derailed))
	{
		return;
	}
	auto const across{std::abs(share.across)};
	if (auto const ratio{derail_motion::pull_ratio(across, 0.5 * std::numbers::pi, mass, physics.NAxles())}; ratio >= 3.0 * derailment::climbing_limit)
	{
		physics.DerailFlank(share.across >= 0.0 ? 1 : -1, across / mass, std::format("Y/Q {:.2f} from a road vehicle, {:.0f} kN across, {}", std::min(ratio, 99.0), across / 1000.0, why));
	}
}

// the share of the hit the vehicle takes: along its track, or as a wreck off its lane. returns: whether it has to leave its lane,
// which the vehicle table begins
bool take_hit(TDynamicObject &vehicle, roadcontact::Share const &share, std::string_view const why)
{
	auto &physics{*vehicle.physics};
	auto const along{glm::dot(share.velocity, guide_of(vehicle))};
	if (false == road_vehicle(vehicle))
	{
		physics.SetV(physics.V() + along);
		damage_rail_vehicle(physics, share, why);
		return false;
	}
	if (share.wrecked)
	{
		physics.WreckOnRoad(why);
		if (physics.leaves_track())
		{
			return true;
		}
	}
	physics.SetV(physics.V() + along);
	return false;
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
		roadZones->Build(simulation::Paths, Global.collisions_road_junctions);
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
	// the track it is listed on and those of its axles
	RoadZones::Tracks const tracks{vehicle->MyTrack, vehicle->Axle0.GetTrack(), vehicle->Axle1.GetTrack()};
	for (auto const *zones : roadZones->ZonesOfVehicle(vehicle->m_tableindex, tracks))
	{
		std::ranges::for_each(*zones, [this, vehicle](TTrack const *other) { pair_with(vehicle, *other, roadPairs); });
	}
}

void vehicle_table::roadContact(TDynamicObject &first, TDynamicObject &second, bool const acting)
{
	// two vehicles on the rails meet by their buffers and at the switches, not here
	if (false == on_its_track(first) || false == on_its_track(second) || (false == road_vehicle(first) && false == road_vehicle(second)) || in_line(first, second))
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
		tell_hit(first, second, hit->normal, closing, acting);
		found = roadMeetings.try_emplace(key).first;
		found->second.names = std::format("{} and {}", first.physics->Name, second.physics->Name);
	}
	auto &meeting{found->second};
	meeting.seen = true;
	meeting.depth = std::max(meeting.depth, hit->depth);
	// with no damage of the crashes (crashdamage no, the debug mode) the hits are only told, the vehicles go through each other
	if (false == acting || closing <= 0.0 || false == Global.crash_damage || DebugModeFlag)
	{
		return;
	}
	auto const outcome{roadcontact::Respond(*hit, road_body_of(first), road_body_of(second))};
	auto const why{std::format("{} and {} closing in at {:.0f} km/h", first.physics->Name, second.physics->Name, outcome.closing * 3.6)};
	// a wreck leaves its lane thrown by the hit, which the motion off the track (vehicle/derailmotion.h) takes on
	auto const take = [&why](TDynamicObject &vehicle, roadcontact::Share const &share) {
		if (take_hit(vehicle, share, why))
		{
			vehicle.begin_off_track();
			vehicle.physics->OffTrack.kick(share.velocity, share.yawRate);
			vehicle.physics->SetV(vehicle.physics->OffTrack.speed());
		}
	};
	take(first, outcome.first);
	take(second, outcome.second);
}
