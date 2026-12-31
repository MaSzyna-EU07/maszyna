/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <cstdint>
#include <deque>
#include <map>
#include <memory>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include <glm/glm.hpp>

#include "vehicle/derailmotion.h"

class TDynamicObject;
class TTrack;
class flank_zones; // vehicle/dynamic/flankzones.h
class RoadZones; // vehicle/dynamic/roadzones.h
struct LevelCrossing; // vehicle/dynamic/roadzones.h
namespace roadcontact
{
struct Share; // vehicle/roadcontact.h
}

// the bodies of the vehicles of the scenery which run into each other: off the track (physics.derailment new), from the side at the
// switches (physics.collisions new) and on the roads (physics.collisions.road). the ends of the vehicles in line meet in the physics
// (physics::Vehicle::CollisionDetect()), not here. the table of the vehicles (vehicle_table) keeps one, and updates it once in its
// update, after the steps of the physics
class vehicle_contacts
{
public:
	// the vehicles of the table, by their places in it
	using vehicle_list = std::deque<TDynamicObject *>;

	// the contacts of an update of the vehicles, which took Deltatime
	void update(vehicle_list const &Vehicles, double Deltatime);
	// the editor changed the rail tracks in place (moved, reshaped, connected or retired one): the fouling zones of the flank
	// contacts and the crossing zones of the road collisions are made anew at the next update
	void tracks_changed() const;
	// physics.collisions new: the fouling zones and the flank contacts going on, for the snapshots
	// (simulation/simulationsnapshot.h, flank_contact). none before the first update looked for them; the one which isn't
	// const makes them, without the zones, which the next update builds
	flank_zones const *flank_state() const { return m_flankzones.get(); }
	flank_zones &flank_state();
	// the level crossings of the road collisions, none before the first update made them or without the road collisions
	RoadZones const *CrossingZones() const;
	// whether the rail vehicles near the level crossing keep it closed to the road traffic (crossing_yield::Closed()): looked at
	// again at most once a second of the simulation, for the drivers of the cars, which are updated one after another
	bool CrossingClosed(LevelCrossing const &Crossing) const;
	// for a simulation snapshot: what CrossingClosed() found and still goes by, at the crossing with that point. without it a
	// driver of the loaded simulation looks at another moment than the one of the run which went on, and stops or goes later
	struct CrossingFinding
	{
		glm::dvec3 point{0.0};
		double checkedAt{0.0}; // [s] by Timer::GetTime()
		bool closed{false};
	};
	std::vector<CrossingFinding> CrossingFindings() const;
	// returns: false if no crossing is there
	bool RestoreCrossingFinding(CrossingFinding const &Finding);

private:
	using vehicle_pairs = std::vector<std::pair<TDynamicObject *, TDynamicObject *>>;

	// physics.derailment new: the bodies of the vehicles off the track and those near them run into each other instead
	// of into one another: the impulses of the hits, the bodies moved apart, a vehicle on the rails pushed off them;
	// what the bodies overlap by goes to the log every second
	void update_off_track(vehicle_list const &Vehicles, double Deltatime);
	static void pushOnRails(TDynamicObject const &Vehicle, derail_motion::contact_body const &Body, TDynamicObject &Other, derail_motion::contact_body const &Otherbody, glm::dvec3 const &Impulse,
	                        derail_motion::contact const &Hit, double Deltatime);
	static void offTrackContact(TDynamicObject &vehicle, derail_motion::footprint const &print, TDynamicObject &other, double Deltatime, std::pair<double, std::string> &deepest);
	void log_overlaps(double Deltatime, double deepest, std::string_view deepestpair, bool resting);
	static void pushOffTrack(TDynamicObject &vehicle, std::pair<glm::dvec3, double> const &change, bool struck, glm::dvec3 const &shift, bool shifted);
	// a contact of update_off_track() of a vehicle off the track with a road vehicle on its lane
	// (vehicle_dynamic::RoadWreckMeets()), the footprints in the plan: the hit by the rules of the road collisions, not by those
	// of a vehicle on the rails, the road vehicle a wreck as it would be on its lane; then the one off the track moved out
	static void roadWreckContact(TDynamicObject &loose, derail_motion::footprint const &loosePrint, TDynamicObject &car, derail_motion::footprint const &carPrint, derail_motion::contact const &hit);
	// the share of a road hit the vehicle takes; a wreck leaves its lane thrown by the hit, which the motion off the track
	// (vehicle/derailmotion.h) takes on
	static void takeRoadShare(TDynamicObject &vehicle, roadcontact::Share const &share, std::string_view why);

	// physics.collisions new: the bodies of the vehicles on the rails at the switches, up to their fouling points, run into
	// each other from the side (vehicle/flankcontact.h): the force of the contact along their rails and across them, the
	// wheels of a vehicle pushed over the rail off it. looked at only for a vehicle moving with an axle in a fouling zone
	// with physics.collisions monitor the log tells of the contacts and they don't act; with physics.trackcheck the vehicles
	// standing foul of a switch at the start go to the log, whatever the collisions
	void update_flank(vehicle_list const &Vehicles, double Deltatime);
	// the fouling zones, made if they aren't, or made anew if the tracks changed
	void prepare_flank_zones();
	// physics.trackcheck: the vehicles with a corner of the body in the room of the other way of a switch, closer to its axis
	// than half the spacing of the axes at the fouling point (trackcheck: <vehicle>: stands foul of the switch ...)
	void log_foul_vehicles(vehicle_list const &Vehicles) const;
	// the vehicle and those on the other way of the switch of a zone it is in, added to Pairs: the pairs of update_flank()
	void gather_flank_pairs(TDynamicObject *Vehicle, vehicle_pairs &Pairs) const;
	// one pair of them in the update; not Acting (physics.collisions monitor) the log tells of it only
	void flank_contact(TDynamicObject &First, TDynamicObject &Second, double Deltatime, bool Acting) const;

	// physics.collisions.road: the road vehicles and the trains meet at the level crossings, the road vehicles at the junctions
	// (vehicle/roadcontact.h): looked at only for a vehicle moving with an axle on a track of a crossing zone
	// (vehicle/dynamic/roadzones.h). the zones are made at the first update, and again when the tracks changed
	void updateRoad(vehicle_list const &vehicles, double deltaTime);
	void makeRoadZones();
	// the vehicle and those on the tracks of the zones it is in, added to pairs: the pairs of updateRoad()
	void gatherRoadPairs(TDynamicObject *vehicle, vehicle_pairs &pairs) const;
	// one pair of them in the update; not Acting (physics.collisions monitor) the log tells of it only
	void roadContact(TDynamicObject &first, TDynamicObject &second, bool acting);

	// the most the bodies overlapped by, of the vehicles of update_off_track(), since it was logged last [m], and
	// which ones; till the next line in the log [s]; once all of them came to rest it is logged no more
	double m_overlapmost{0.0};
	std::string m_overlappair;
	double m_overlapdue{1.0};
	bool m_overlaplogged{false};
	// the fouling zones of the switches and the contacts going on, of update_flank(); the pairs of an update
	std::shared_ptr<flank_zones> m_flankzones;
	vehicle_pairs m_flankpairs;
	bool m_foulchecked{false}; // the vehicles standing foul went to the log (physics.trackcheck)
	// the crossing zones of updateRoad(); the pairs of an update
	std::shared_ptr<RoadZones> roadZones;
	vehicle_pairs roadPairs;
	// two vehicles in a road contact: what the log tells when they part
	struct RoadMeeting
	{
		std::string names; // "<first> and <second>"
		double depth{0.0}; // the most they overlapped by [m]
		bool seen{false}; // in the contact in this update
	};
	// by the pair, the places of the vehicles in the table, the earlier first: told in the same order in every run
	std::map<std::pair<std::uint32_t, std::uint32_t>, RoadMeeting> roadMeetings;
};
