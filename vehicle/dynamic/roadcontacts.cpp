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
#include "utilities/globalsimulation.h"
#include "utilities/Logs.h"
#include "utilities/Timer.h"
#include "vehicle/dynamic/internal.h"
#include "vehicle/dynamic/roadzones.h"
#include "vehicle/dynamic/vehiclecontacts.h"
#include "vehicle/crossingyield.h"
#include "vehicle/roadcontact.h"
#include "utilities/utilities.h"
#include "world/Track.h"
#include "world/WayCrossing.h"
#include "world/worldgeometry.h"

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
// vehicle off the track, meets the others in vehicle_contacts::update_off_track()
bool onItsTrack(TDynamicObject const &vehicle)
{
	return vehicle.bEnabled && (vehicle.physics->CategoryFlag & 3) != 0 && false == vehicle.physics->OffTrack.active() && false == vehicle.physics->DamageFlag.HasAll(VehicleDamage::derailed);
}

// coupled to each other, or the neighbours the search along the track found: their ends meet, in the collisions of
// physics::Vehicle::CollisionDetect()
bool inLine(TDynamicObject const &first, TDynamicObject const &second)
{
	return std::ranges::any_of(VehicleEnds, [&first, &second](VehicleEnd const end) {
		auto const &coupler{first.physics->Couplers[end]};
		return (coupler.Connected == second.physics && coupler.CouplingFlag != Coupling::none) || first.physics->Neighbours[end].vehicle == &second ||
		       second.physics->Neighbours[end].vehicle == &first;
	});
}

bool roadVehicle(TDynamicObject const &vehicle)
{
	return (vehicle.physics->CategoryFlag & 1) == 0;
}

// the two near enough to touch: their bounding circles meet
bool withinReach(TDynamicObject const &first, TDynamicObject const &second)
{
	auto const apart{second.GetPosition() - first.GetPosition()};
	auto const reach{0.5 * (first.physics->Dim.L + second.physics->Dim.L) + std::max(first.physics->Dim.W, second.physics->Dim.W) + 1.0};
	return glm::length(glm::dvec3{apart.x, 0.0, apart.z}) <= reach;
}

// the vehicle with each of the others on the track within its reach; two road vehicles only with
// physics.collisions.road.junctions
void pairWith(TDynamicObject *vehicle, TTrack const &track, std::vector<std::pair<TDynamicObject *, TDynamicObject *>> &pairs)
{
	auto const roads{Global.collisionsRoadJunctions || false == roadVehicle(*vehicle)};
	for (auto *other : track.Dynamics)
	{
		if (other != vehicle && (roads || false == roadVehicle(*other)) && withinReach(*vehicle, *other))
		{
			pairs.emplace_back(vehicle, other);
		}
	}
}

// a road vehicle in the Pose: it has no buffers, which derail_motion::footprint_of() takes off its length, and the height of
// its definition
derail_motion::footprint roadPrintOf(TDynamicObject const &vehicle, derail_motion::pose const &pose)
{
	auto const &physics{*vehicle.physics};
	return derail_motion::footprint_of(pose, physics.Dim.L + 2.0 * derail_motion::buffer_length, physics.Dim.W > 0.5 ? physics.Dim.W : 1.8, physics.Dim.H > 0.5 ? physics.Dim.H : 1.5);
}

// the body of the vehicle on its track, for the contact: a road vehicle as roadPrintOf(), a rail vehicle with the height of its
// definition, which up to 2 m is the height of its floor
derail_motion::footprint contactPrintOf(TDynamicObject const &vehicle)
{
	auto const &physics{*vehicle.physics};
	derail_motion::pose pose;
	pose.position = vehicle.GetPosition();
	pose.front = vehicle.VectorFront();
	pose.left = vehicle.VectorLeft();
	pose.up = vehicle.VectorUp();
	if (roadVehicle(vehicle))
	{
		return roadPrintOf(vehicle, pose);
	}
	// its ends as crushed in an earlier collision
	pose.crushed_front = physics.Couplers[VehicleEnd::front].crush;
	pose.crushed_rear = physics.Couplers[VehicleEnd::rear].crush;
	return derail_motion::footprint_of(pose, physics.Dim.L, physics.Dim.W > 0.5 ? physics.Dim.W : 3.0, physics.Dim.H > 2.0 ? physics.Dim.H : 4.0);
}

// along its track, level, the way its front faces
glm::dvec3 guideOf(TDynamicObject const &vehicle)
{
	glm::dvec3 const front{vehicle.VectorFront().x, 0.0, vehicle.VectorFront().z};
	auto const length{glm::length(front)};
	return length > 1e-6 ? front / length : glm::dvec3{0.0, 0.0, 1.0};
}

// a car and a rail vehicle going along each other, their guides nearer to parallel than two ways which cross
// (waycrossing::Rules): a car following a tram on a tram street, a road beside the rails near a level crossing. they don't meet
// here, as before the road collisions
bool alongEachOther(TDynamicObject const &first, TDynamicObject const &second)
{
	return roadVehicle(first) != roadVehicle(second) && std::abs(glm::dot(guideOf(first), guideOf(second))) > std::cos(waycrossing::Rules{}.angle);
}

// the log of a new contact: the one that runs into the other, of the two the one going more towards it
void tellHit(TDynamicObject const &first, TDynamicObject const &second, glm::dvec3 const &normal, double const closing, bool const acting)
{
	auto const strikes{glm::dot(guideOf(first) * first.physics->V(), normal) >= -glm::dot(guideOf(second) * second.physics->V(), normal)};
	auto const &striker{strikes ? first : second};
	auto const &struck{strikes ? second : first};
	WriteLog(std::format("{} {} {} {} at {:.0f} km/h, closing in at {:.0f} km/h", acting ? "road collision:" : "road collision monitor:", striker.physics->Name, acting ? "hit" : "would hit",
	                     struck.physics->Name, std::abs(striker.physics->V()) * 3.6, closing * 3.6));
}

// the vehicle in the hit of vehicle/roadcontact.h
roadcontact::Body roadBodyOf(TDynamicObject const &vehicle)
{
	roadcontact::Body body;
	body.rail = false == roadVehicle(vehicle);
	body.mass = vehicle.physics->TotalMass();
	body.print = contactPrintOf(vehicle);
	body.guide = guideOf(vehicle);
	body.speed = vehicle.physics->V();
	if (body.rail)
	{
		body.frontYield = vehicle.physics->EndGivesAt(VehicleEnd::front);
		body.rearYield = vehicle.physics->EndGivesAt(VehicleEnd::rear);
	}
	return body;
}

// a rail vehicle: its end crushed, and pushed across hard enough its wheels jump the rail at once
void damageRailVehicle(physics::Vehicle &physics, roadcontact::Share const &share, std::string_view const why)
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
// which vehicle_contacts::takeRoadShare() begins
bool takeHit(TDynamicObject &vehicle, roadcontact::Share const &share, std::string_view const why)
{
	auto &physics{*vehicle.physics};
	auto const along{glm::dot(share.velocity, guideOf(vehicle))};
	if (false == roadVehicle(vehicle))
	{
		physics.SetV(physics.V() + along);
		damageRailVehicle(physics, share, why);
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

void vehicle_contacts::makeRoadZones()
{
	if (roadZones == nullptr)
	{
		roadZones = std::make_shared<RoadZones>();
	}
	if (false == roadZones->BuiltFor(simulation::Paths))
	{
		auto const started{off_track_clock::now()};
		roadZones->Build(simulation::Paths, Global.collisionsRoadJunctions);
		WriteLog(std::format("road collisions: the crossing zones of {} level crossings and {} crossings of roads, over {} tracks, made in {:.0f} ms", roadZones->RailCrossings(),
		                     roadZones->RoadCrossings(), roadZones->TrackCount(), vehicle_dynamic::seconds_since(started) * 1000.0));
	}
}

void vehicle_contacts::updateRoad(vehicle_list const &vehicles, double const deltaTime)
{
	// physics.collisions new: the contacts act; monitor: the log tells of them, the vehicles go through each other as before
	auto const acting{Global.collisions == GlobalSimulation::collision_model::physical && Global.collisionsRoad};
	if (auto const watching{Global.collisions == GlobalSimulation::collision_model::monitor && Global.collisionsRoad}; (false == acting && false == watching) || deltaTime <= 0.0)
	{
		return;
	}
	makeRoadZones();
	if (roadZones->TrackCount() == 0)
	{
		return;
	}
	// the moving vehicles with an axle in a crossing zone, with those on the other tracks of the zone: most have none
	roadZones->MakeRoom(vehicles.size());
	parallel_checks::InOrder(roadPairs, vehicles.size(), vehicle_dynamic::CheckThreads(vehicles.size()), Workers(), [this, &vehicles](std::size_t const first, std::size_t const last, auto &pairs) {
		for (auto index{first}; index < last; ++index)
		{
			if (auto *vehicle{vehicles[index]}; onItsTrack(*vehicle) && std::abs(vehicle->physics->V()) > 0.01)
			{
				gatherRoadPairs(vehicle, pairs);
			}
		}
	});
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
	for (auto &[pair, meeting] : roadMeetings)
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

void vehicle_contacts::gatherRoadPairs(TDynamicObject *vehicle, std::vector<std::pair<TDynamicObject *, TDynamicObject *>> &pairs) const
{
	// the track it is listed on and those of its axles
	RoadZones::Tracks const tracks{vehicle->MyTrack, vehicle->Axle0.GetTrack(), vehicle->Axle1.GetTrack()};
	for (auto const *zones : roadZones->ZonesOfVehicle(vehicle->m_tableindex, tracks))
	{
		std::ranges::for_each(*zones, [vehicle, &pairs](TTrack const *other) { pairWith(vehicle, *other, pairs); });
	}
}

void vehicle_contacts::roadContact(TDynamicObject &first, TDynamicObject &second, bool const acting)
{
	// two vehicles on the rails meet by their buffers and at the switches, not here
	if (false == onItsTrack(first) || false == onItsTrack(second) || (false == roadVehicle(first) && false == roadVehicle(second)) || inLine(first, second))
	{
		return;
	}
	if (alongEachOther(first, second))
	{
		return;
	}
	auto const hit{derail_motion::collide(contactPrintOf(first), contactPrintOf(second))};
	if (false == hit.has_value())
	{
		return;
	}
	auto const firstVelocity{guideOf(first) * first.physics->V()};
	auto const secondVelocity{guideOf(second) * second.physics->V()};
	auto const closing{-glm::dot(secondVelocity - firstVelocity, hit->normal)};
	auto const key{std::pair{first.m_tableindex, second.m_tableindex}};
	auto found{roadMeetings.find(key)};
	if (found == roadMeetings.end())
	{
		if (closing < roadcontact::closingFloor)
		{
			// in each other without closing in: placed so by the scenery, or touching. nothing to tell
			return;
		}
		tellHit(first, second, hit->normal, closing, acting);
		found = roadMeetings.try_emplace(key).first;
		found->second.names = std::format("{} and {}", first.physics->Name, second.physics->Name);
	}
	auto &meeting{found->second};
	meeting.seen = true;
	meeting.depth = std::max(meeting.depth, hit->depth);
	// with no damage of the crashes (crashdamage no, the debug mode) the hits are only told, the vehicles go through each other
	if (false == acting || closing < roadcontact::closingFloor || false == Global.crash_damage || DebugModeFlag)
	{
		return;
	}
	auto const outcome{roadcontact::Respond(*hit, roadBodyOf(first), roadBodyOf(second))};
	auto const why{std::format("{} and {} closing in at {:.0f} km/h", first.physics->Name, second.physics->Name, outcome.closing * 3.6)};
	takeRoadShare(first, outcome.first, why);
	takeRoadShare(second, outcome.second, why);
	// a wreck meets the other one in the contacts off the track from now on, not here: the meeting ends, not told as a parting
	if (false == onItsTrack(first) || false == onItsTrack(second))
	{
		roadMeetings.erase(found);
	}
}

bool vehicle_dynamic::RoadWreckMeets(TDynamicObject const &other)
{
	auto const acting{Global.collisions == GlobalSimulation::collision_model::physical && Global.collisionsRoad && Global.crash_damage && false == DebugModeFlag};
	return acting && roadVehicle(other) && onItsTrack(other);
}

derail_motion::footprint vehicle_dynamic::RoadPrintOf(TDynamicObject const &car)
{
	derail_motion::pose pose;
	pose.position = world_geometry::plan_point(car.GetPosition());
	pose.front = world_geometry::plan_vector(car.VectorFront());
	pose.left = world_geometry::plan_vector(car.VectorLeft());
	pose.up = world_geometry::plan_vector(car.VectorUp());
	return roadPrintOf(car, pose);
}

void vehicle_contacts::takeRoadShare(TDynamicObject &vehicle, roadcontact::Share const &share, std::string_view const why)
{
	if (takeHit(vehicle, share, why))
	{
		vehicle.begin_off_track();
		vehicle.physics->OffTrack.kick(share.velocity, share.yawRate);
		vehicle.physics->SetV(vehicle.physics->OffTrack.speed());
	}
}

void vehicle_contacts::roadWreckContact(TDynamicObject &loose, derail_motion::footprint const &loosePrint, TDynamicObject &car, derail_motion::footprint const &carPrint, derail_motion::contact const &hit)
{
	auto &motion{loose.physics->OffTrack};
	roadcontact::Body looseBody;
	looseBody.rail = false == roadVehicle(loose);
	looseBody.mass = loose.physics->TotalMass();
	looseBody.print = loosePrint;
	looseBody.guide = loosePrint.axis;
	looseBody.loose = true;
	looseBody.velocity = motion.velocity();
	looseBody.yawRate = motion.yaw_rate();
	// the car along its lane, in the plan as the motion off the track is
	roadcontact::Body carBody;
	carBody.mass = car.physics->TotalMass();
	carBody.print = carPrint;
	auto const front{world_geometry::plan_vector(car.VectorFront())};
	glm::dvec3 const level{front.x, 0.0, front.z};
	carBody.guide = glm::length(level) > 1e-6 ? glm::normalize(level) : glm::dvec3{0.0, 0.0, 1.0};
	carBody.speed = car.physics->V();
	if (auto const outcome{roadcontact::Respond(hit, looseBody, carBody)}; outcome.closing >= roadcontact::closingFloor)
	{
		motion.kick(outcome.first.velocity, outcome.first.yawRate);
		loose.physics->SetV(motion.speed());
		takeRoadShare(car, outcome.second, std::format("{} and {} closing in at {:.0f} km/h", loose.physics->Name, car.physics->Name, outcome.closing * 3.6));
	}
	// moved out of the car, as out of a vehicle on the rails
	if (auto const correction{derail_motion::contact_correction * std::max(0.0, hit.depth - derail_motion::contact_slop)}; correction > 0.0)
	{
		motion.nudge(-hit.normal * correction);
		loose.place_off_track();
	}
}

RoadZones const *vehicle_contacts::CrossingZones() const
{
	return roadZones != nullptr && roadZones->TrackCount() > 0 ? roadZones.get() : nullptr;
}

bool vehicle_contacts::CrossingClosed(LevelCrossing const &crossing) const
{
	// no more tracks along the rails to each side than this, for the tracks of a few metres of some sceneries
	constexpr int mostTracks{200};
	auto const now{Timer::GetTime()};
	if (auto const recent{crossing.look.Recent(now, CrossingLook::recheck)}; recent.has_value())
	{
		return *recent;
	}
	// the half width of the room of the road along the rails
	auto const halfRoad{0.5 * std::abs(crossing.railTo - crossing.railFrom)};
	std::vector<crossing_yield::Train> trains;
	auto const gather = [&crossing, halfRoad, &trains](TTrack const &rail) {
		for (auto const *vehicle : rail.Dynamics)
		{
			trains.emplace_back(crossing_yield::TrainAt(crossing.point, halfRoad, vehicle->GetPosition(), vehicle->GetLength(), guideOf(*vehicle) * vehicle->physics->V()));
		}
	};
	gather(*crossing.rail);
	for (auto const side : {1, -1})
	{
		auto direction{side};
		auto const *rail{crossing.rail};
		auto covered{side > 0 ? rail->Length() - crossing.railTo : crossing.railFrom};
		auto count{0};
		while (covered < crossing_yield::lookRange && count < mostTracks)
		{
			rail = vehicle_dynamic::NextTrack(rail, direction);
			if (rail == nullptr || rail == crossing.rail)
			{
				break;
			}
			gather(*rail);
			covered += rail->Length();
			++count;
		}
	}
	auto const closed{crossing_yield::Closed(trains)};
	crossing.look.Store(now, closed);
	return closed;
}

std::vector<vehicle_contacts::CrossingFinding> vehicle_contacts::CrossingFindings() const
{
	std::vector<CrossingFinding> findings;
	if (roadZones == nullptr)
	{
		return findings;
	}
	auto const now{Timer::GetTime()};
	for (auto const &crossing : roadZones->LevelCrossings())
	{
		if (auto const closed{crossing.look.Recent(now, CrossingLook::recheck)}; closed.has_value())
		{
			findings.emplace_back(crossing.point, crossing.look.CheckedAt(), *closed);
		}
	}
	return findings;
}

bool vehicle_contacts::RestoreCrossingFinding(CrossingFinding const &finding)
{
	if (Global.collisions != GlobalSimulation::collision_model::physical || false == Global.collisionsRoad)
	{
		return true; // no driver looks at a crossing
	}
	// made at the first update otherwise, after the snapshot is put back
	makeRoadZones();
	auto found{false};
	for (auto const &crossing : roadZones->LevelCrossings())
	{
		// where two roads cross the rails at one point, both have the same trains
		if (glm::distance(crossing.point, finding.point) < 0.01)
		{
			crossing.look.Store(finding.checkedAt, finding.closed);
			found = true;
		}
	}
	return found;
}
