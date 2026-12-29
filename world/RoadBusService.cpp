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
		m_phase = phase::arriving;
		m_settled = 0.0;
		m_stood = 0.0;
		m_waited = 0.0;
		m_idle = 0.0;
		m_pause = 0.0;
	}
	if (m_bus != nullptr)
		advance(Sight, Deltatime);
	m_holds = (m_bus != nullptr && (m_phase == phase::standing || m_phase == phase::waiting || (m_phase == phase::arriving && Sight.braking)));
	if (m_phase == phase::released || Sight.leaving || (m_phase == phase::waiting && m_waited > long_patience))
		m_lane = traffic::stopped;
	else
		m_lane = (m_phase == phase::waiting && m_waited > patience ? traffic::slowed : traffic::free);
}

void service::advance(sight const &Sight, double const Deltatime)
{
	switch (m_phase)
	{
	case phase::arriving:
		m_settled = (Sight.still ? m_settled + Deltatime : 0.0);
		if (Sight.still && (Sight.placed || m_settled >= settle_time))
			m_phase = phase::standing;
		break;
	case phase::standing:
		m_stood += Deltatime;
		if (m_stood >= stand_time)
			m_phase = phase::waiting;
		break;
	case phase::waiting:
		m_waited += Deltatime;
		// one bus after another
		if (m_waited > 0.0 && false == Sight.leaving && (Sight.gap || (m_waited > patience && Sight.held)))
		{
			m_phase = phase::released;
			m_idle = 0.0;
		}
		break;
	case phase::released:
		// one which doesn't go, for whatever reason, isn't waited for forever: the traffic has the lane until it's let out again
		m_idle = (Sight.still ? m_idle + Deltatime : 0.0);
		if (m_idle > idle_time)
		{
			m_phase = phase::waiting;
			m_pause = std::clamp(2.0 * m_pause, first_pause, longest_pause);
			m_waited = -m_pause;
		}
		break;
	}
}

} // namespace road_busstop
