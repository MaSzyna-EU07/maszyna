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

class TDynamicObject;

// the stop of the buses in a bay beside a road (world/RoadBusBay.h): a bus stands in the bay for a set time with its doors open,
// waits for a gap in the traffic of the lane it's to come back to, and after a while of waiting is let in by that traffic
namespace road_busstop
{

constexpr double stand_time{60.0}; // s a bus stands in the bay
constexpr double settle_time{5.0}; // s a bus which stands short of its place, behind others or something else, has to move up to it
constexpr double doors_time{57.0}; // s of these with the doors open, the rest is for them to close
constexpr double patience{8.0}; // s a bus waits for a gap before the traffic of the lane slows down for it
constexpr double long_patience{25.0}; // s until the traffic is stopped for it, however close it follows
constexpr double idle_time{10.0}; // s a bus which was let out can stand before the traffic is let go again
constexpr double first_pause{30.0}; // s until such a bus is let out again, twice as long each next time
constexpr double longest_pause{600.0};

// what's to be seen from the bay at a moment
struct sight
{
	TDynamicObject const *bus{nullptr}; // the first one in the bay, none without one
	bool still{false}; // it stands
	bool gap{false}; // nobody on the lane is in its way
	bool held{false}; // the ones on the lane would stop short of the place it comes back at
	bool leaving{false}; // one is on its way out of the bay
	bool placed{false}; // the first one is at the place the buses stop at
	bool braking{false}; // it has to brake now to stop there
};

enum class traffic : std::uint8_t
{
	free,
	slowed,
	stopped
};

// what the first bus in the bay is at
enum class phase : std::uint8_t
{
	arriving,
	standing,
	waiting,
	released
};

// how far the stop got with that bus, for a saved game; what the bus and the lane are told follows from it with the next step
struct service_memory
{
	phase now{phase::arriving};
	double settled{0.0}; // s it has stood short of its place
	double stood{0.0}; // s of its time in the bay
	double waited{0.0}; // s for a gap, below 0 through the pause of one which didn't go
	double idle{0.0}; // s it has stood since it was let out
	double pause{0.0}; // s the bus waits before it's let out again, 0 until it fails to go

	bool operator==(service_memory const &) const = default;
};

// what the bus and the lane beside it are told, a step at a time
class service
{

  public:
	void step(sight const &Sight, double const Deltatime);
	// the bus the stop deals with, nullptr without one. it may be gone from the simulation since the last step
	TDynamicObject const *bus() const
	{
		return m_bus;
	}
	service_memory const &remembered() const
	{
		return m_memory;
	}
	void restore(TDynamicObject const *Bus, service_memory const &Memory)
	{
		m_bus = Bus;
		m_memory = Memory;
	}
	bool doors() const
	{
		return m_memory.now == phase::standing && m_memory.stood < doors_time;
	}
	// true if the bus is to stand, wherever it is
	bool holds() const
	{
		return m_holds;
	}
	bool released() const
	{
		return m_memory.now == phase::released;
	}
	// true if the bus was let out time and again and doesn't go: there's nothing to wait for behind it
	bool stranded() const
	{
		return m_memory.pause > first_pause;
	}
	traffic lane() const
	{
		return m_lane;
	}

  private:
	void advance(sight const &Sight, double const Deltatime);
	// members
	service_memory m_memory;
	traffic m_lane{traffic::free};
	TDynamicObject const *m_bus{nullptr}; // only told apart from another
	bool m_holds{false};
};

} // namespace road_busstop

//---------------------------------------------------------------------------
