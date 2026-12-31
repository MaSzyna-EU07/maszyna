/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <glm/glm.hpp>

#include "world/RoadBusService.h"

class road_order;
class TDynamicObject;
class TTrack;

// the stop of the buses in a bay beside a road, with its paths and the vehicles on them; what it goes by is in world/RoadBusService.h
namespace road_busstop
{

// the paths of a bay and of the lane beside it, in the order of the traffic: the lane forks into the bay and past it, and the two
// come together again
struct paths
{
	TTrack *before{nullptr};
	TTrack *fork{nullptr};
	TTrack *beside{nullptr};
	TTrack *stand{nullptr};
	TTrack *out{nullptr};
	TTrack *after{nullptr};
};

// a bay with the paths through it
class stop
{

  public:
	// Onright: the bay is on the right of the traffic. the orders are for the bus, at the end of the Stand, and for the lane beside it
	stop(paths const &Paths, bool const Onright, road_order *Busorder, road_order *Laneorder);
	// to be called with each step of the simulation
	void update(double const Deltatime);
	// lets everybody go, once the paths are given up
	void release() const;
	// true if the vehicle may stand for the sake of a bus in the bay: the bus itself, and the ones which wait behind it on the lane,
	// on the pieces of road before this one too. not for the sake of one which doesn't go
	bool holds(TDynamicObject const &Vehicle) const;
	// what the stop goes by from one step to the next, for a saved game
	struct memory
	{
		TDynamicObject const *bus{nullptr}; // the one it deals with, nullptr without one
		service_memory service;
		TDynamicObject const *opened{nullptr}; // the one whose doors it opened and has to close yet
	};
	// NOTE: the vehicles may be gone from the simulation since the last step
	memory remembered() const;
	void restore(memory const &Memory);
	// the place the buses stop at
	glm::dvec3 const &stopping_place() const;

  private:
	sight look() const;
	TDynamicObject const *bus_on_fork(double &Along) const;
	void look_at_lane(sight &Sight, double const Buslength) const;
	// tells the first bus on its way to the bay to wait ahead of it while there's no room
	void hold_back() const;
	TDynamicObject const *next_bus(double &Left) const;
	double taken_length() const;
	void operate_doors(TDynamicObject const *Bus, bool const Open) const;
	// members
	paths m_paths;
	bool m_onright{true};
	road_order *m_busorder{nullptr};
	road_order *m_laneorder{nullptr};
	double m_line{0.0}; // m from the place the traffic of the lane is held at to the one the bus comes back at
	service m_service;
	bool m_served_now{false}; // there's a bus in the bay the stop deals with, or one on its way out
	bool m_doors{false};
	TDynamicObject const *m_served{nullptr}; // the bus whose doors were opened
};

} // namespace road_busstop

//---------------------------------------------------------------------------
