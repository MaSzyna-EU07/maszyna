/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "world/RoadBusService.h"

#include <algorithm>

namespace road_busstop
{

void service::step(sight const &Sight, double const Deltatime)
{
	if (Sight.bus != m_bus)
	{
		m_bus = Sight.bus;
		m_memory = {};
	}
	if (m_bus != nullptr)
		advance(Sight, Deltatime);
	m_holds = (m_bus != nullptr && (m_memory.now == phase::standing || m_memory.now == phase::waiting || (m_memory.now == phase::arriving && Sight.braking)));
	if (m_memory.now == phase::released || Sight.leaving || (m_memory.now == phase::waiting && m_memory.waited > long_patience))
		m_lane = traffic::stopped;
	else
		m_lane = (m_memory.now == phase::waiting && m_memory.waited > patience ? traffic::slowed : traffic::free);
}

void service::advance(sight const &Sight, double const Deltatime)
{
	switch (m_memory.now)
	{
	case phase::arriving:
		m_memory.settled = (Sight.still ? m_memory.settled + Deltatime : 0.0);
		if (Sight.still && (Sight.placed || m_memory.settled >= settle_time))
			m_memory.now = phase::standing;
		break;
	case phase::standing:
		m_memory.stood += Deltatime;
		if (m_memory.stood >= stand_time)
			m_memory.now = phase::waiting;
		break;
	case phase::waiting:
		m_memory.waited += Deltatime;
		// one bus after another
		if (m_memory.waited > 0.0 && false == Sight.leaving && (Sight.gap || (m_memory.waited > patience && Sight.held)))
		{
			m_memory.now = phase::released;
			m_memory.idle = 0.0;
		}
		break;
	case phase::released:
		// one which doesn't go, for whatever reason, isn't waited for forever: the traffic has the lane until it's let out again
		m_memory.idle = (Sight.still ? m_memory.idle + Deltatime : 0.0);
		if (m_memory.idle > idle_time)
		{
			m_memory.now = phase::waiting;
			m_memory.pause = std::clamp(2.0 * m_memory.pause, first_pause, longest_pause);
			m_memory.waited = -m_memory.pause;
		}
		break;
	}
}

} // namespace road_busstop
