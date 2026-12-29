/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <algorithm>
#include <cmath>
#include <optional>

// m, what the .fiz tells of where the wheels stand
struct WheelBase
{
	double pivots{0.0}; // between the pivots of the bogies (Bd)
	double axles{0.0}; // the axle base of a bogie (Ad), for one of three axles often only from an axle to the next
	double length{0.0}; // of the vehicle
	bool threeAxled{false}; // three axles in a bogie
};

// the wheels of a bogie as the .mmd places them (wheel_clatter:), m from the middle of the vehicle
class ListedWheels
{
  public:
	void Add(double const Place)
	{
		m_outer = m_outer.has_value() ? std::max(*m_outer, Place) : Place;
		m_inner = m_inner.has_value() ? std::min(*m_inner, Place) : Place;
	}
	// how far past the pivot the outermost of them stands. nothing where they aren't around it: such a list is of another vehicle
	std::optional<double> Reach(double const Pivots) const
	{
		if (auto const pivot{0.5 * Pivots}; m_outer.has_value() && std::abs(0.5 * (*m_outer + *m_inner) - pivot) <= AROUND)
			return std::max(0.0, *m_outer - pivot);
		return std::nullopt;
	}

  private:
	static constexpr double AROUND{0.3};
	std::optional<double> m_outer;
	std::optional<double> m_inner;
};

// m the outermost wheels of a bogie stand from its pivot, where the vehicle's axles of the track are (TDynamicObject::Axle0, Axle1): as
// they are listed, or half of the axle base, no further than the ends of the vehicle, as some .fiz give more than fits. none without
// bogies, where those are the wheels themselves (the pivots no further apart than the axle base)
inline double WheelReach(WheelBase const &Base, ListedWheels const &Wheels)
{
	if (Base.pivots <= Base.axles)
		return 0.0;
	if (auto const listed{Wheels.Reach(Base.pivots)}; listed.has_value())
		return *listed;
	// three axles don't fit into less than 3 m: that's from an axle to the next, up to 2.1 m, or between the two
	auto const reach{(Base.threeAxled && (Base.axles < 3.0)) ? std::min(Base.axles, 2.1) : 0.5 * Base.axles};
	return std::clamp(reach, 0.0, std::max(0.0, 0.5 * (Base.length - Base.pivots)));
}
