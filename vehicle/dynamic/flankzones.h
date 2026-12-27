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
#include <map>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#include <glm/glm.hpp>

#include "vehicle/flankcontact.h"

class TTrack;
class TDynamicObject;
class path_table;

// the fouling zones of the switches, for the flank contacts of vehicle_table::update_flank_contacts() (vehicle/flankcontact.h):
// for each switch of the rail tracks, the tracks along each of its ways from its points on, up to its fouling point (where the
// axes of the two ways are 3.50 m apart, world/Fouling.h) and a vehicle length past it, over both ways of the switches of a
// ladder beyond it (flank::ZoneReach()). made once, from the scenery, the first time the contacts are looked for, and again
// after the editor changed the tracks. a vehicle with an axle on none of these tracks is never looked at
class flank_zones
{
public:
	// a track of the zone of a switch: the switch and the way of it the track lies on; on the switch itself -1, the way is
	// the one the axle is on
	struct zone
	{
		TTrack const *track{nullptr};
		int path{-1};
	};
	// the fouling zones of all the switches of the tracks; again when a rail track was added, or the editor changed one in
	// place (invalidate()). the tracks added on the run at the free ends of the tracks (TTrack::NullCreate(), flag 0x80) and the
	// roads leave them as they are
	void build(path_table const &Paths);
	bool built_for(path_table const &Paths);
	// the tracks changed in place (the editor moved, reshaped, connected or retired one): the next update builds the zones anew
	void invalidate() { m_built = false; }
	// the zones the track lies in, none for a track in none
	std::vector<zone> const *zones_of(TTrack const *Track) const;
	// the tracks of the zone of the switch along its way Path, past the switch
	std::vector<TTrack const *> const &tracks_of(TTrack const *Switch, int Path) const;
	// [m] from the points of the switch along its way to its fouling point
	double fouling(TTrack const *Switch, int Path) const;
	// [m] in the plan from the point to the axis of the way of the switch, from its points up to its fouling point; very far for a
	// switch without a zone
	double clearance(TTrack const *Switch, int Path, glm::dvec3 const &Point) const;
	std::size_t switch_count() const { return m_switches.size(); }

	// two vehicles in a flank contact: the climbing of the wheels of each, and what the log tells when they part
	struct contact
	{
		flank::Climb first;
		flank::Climb second;
		std::string names; // "<first> and <second>"
		double depth{0.0}; // the most they overlapped by [m]
		double force{0.0}; // [N]
		double ratio1{0.0}; // the most Y / Q of each
		double ratio2{0.0};
		bool seen{false}; // in the contact in this update
	};
	// by the pair, the vehicles in the order of the table
	using contact_map = std::map<std::pair<TDynamicObject const *, TDynamicObject const *>, contact>;
	contact_map &contacts() { return m_contacts; }
	contact_map const &contacts() const { return m_contacts; }

private:
	struct ways
	{
		std::array<std::vector<TTrack const *>, 2> tracks;
		std::array<double, 2> fouling{0.0, 0.0};
		// the axis of each way from the points up to the fouling point
		std::array<std::vector<glm::dvec3>, 2> axes;
	};
	std::unordered_map<TTrack const *, std::vector<zone>> m_bytrack;
	std::unordered_map<TTrack const *, ways> m_switches;
	contact_map m_contacts;
	std::size_t m_trackcount{0};
	bool m_built{false};
};
