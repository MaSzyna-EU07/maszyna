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
#include <span>
#include <vector>

#include "environment/snowcover.h"

// the ice on the water of the scenery: the ponds, the lakes and the rivers freeze over in a frost and thaw in the warmth, by the
// heat they lost and gained over the days and the weeks before, not by the date. the simulation keeps it (world_weather::water())
// from the same weather the snow cover goes by (snow_weather). the fog over the water (water_fog) goes by it; nothing draws it
// yet, and nothing in the physics of the vehicles reads it.
// the state is one for the scenery, kept for three kinds of water, which differ in how fast they cool and how fast the ice grows:
// still water, slowly flowing water and fast flowing water.
// the numbers: the ice grows by the heat going through it, through the snow lying on it and through the air over it (Stefan's
// problem with the resistances in a row: conductivity of ice 2.2 W/(m K), of the snow on it 0.3, a heat transfer to the air of
// 20 W/(m2 K) in a calm, more in a wind; the heat of fusion of a cubic metre of ice 3.06e8 J). ten days at -10 degrees make some
// 26 cm on bare ice and some 12 cm under 5 cm of snow; a night at -5 some 1.3 cm. the flow slows the growth down (0.6 and 0.3 of
// it), the water cools to zero first (in about two days a pond, five a river), and the ice melts by the same transfer of the heat
// from warm air, faster in the rain and the sun, twice as fast on flowing water. the shares of the flow, of the melting and the
// times of the cooling are starting values, to be tuned against what is seen
class water_ice
{
  public:
	enum class water_kind
	{
		still, // ponds, lakes, ditches
		slow, // canals and lowland rivers; water of a kind not known is taken as this
		fast, // streams, weirs: no cover, ice at the banks and frazil
		count
	};

	// the water of a kind and what lies on it
	struct surface
	{
		float temperature{4.f}; // of the water at the top, degrees C; 0 under the ice
		float thickness{0.f}; // of the ice, m
		float snow{0.f}; // lying on the ice, m (it lies from 1 cm of ice on)
		float slush{0.f}; // frazil and the slush of the snow falling into water at zero, 0..1: what comes before the cover
		float melt{0.f}; // water standing on the ice in a thaw or in the rain, 0..1

		bool operator==(surface const &) const = default;
	};

	// the lowest and the highest temperature of a day, degrees C
	struct day
	{
		float lowest{0.f};
		float highest{0.f};
	};

	// the ice the snow begins to lie on, m
	static constexpr float snow_bearing{0.01f};

	// open water, as in the summer
	void reset();
	// the ice set by hand or by the ice entry of a weather section: Thickness on still water, m (flowing water gets what the same
	// frost makes on it), Snow lying on it, m. no thickness: open water at zero degrees
	void set(float const Thickness, float const Snow);
	// a step of Deltatime seconds of the simulation in the weather given; Daylight 0 at night .. 1 in the day
	void update(double const Deltatime, snow_weather const &Weather, float const Daylight);
	// the ice the days before the start left: Days the days of the cold season so far, the oldest first, Snow the snow lying on
	// the ground now, m (the ice had a part of it on it as it grew). no days: open water
	void settle(std::span<day const> const Days, float const Snow);

	surface const &state(water_kind const Kind) const
	{
		return m_surfaces[static_cast<std::size_t>(Kind)];
	}

	// the water of all the kinds, for a simulation snapshot
	using surfaces = std::array<surface, static_cast<std::size_t>(water_kind::count)>;
	surfaces const &state() const
	{
		return m_surfaces;
	}
	void state(surfaces const &Surfaces)
	{
		m_surfaces = Surfaces;
	}

	// the days from the first of October up to the day of the year Yearday (1..366) as the normals of the months give them (Months:
	// the mean lowest and highest temperature of a day of each month, January first), between the middles of the months. empty from
	// June to September: no ice is left from the winter then, and none of the autumn has come yet
	static std::vector<day> season_days(std::array<day, 12> const &Months, int const Yearday);

	// the last Count days up to the day of the year Yearday as the normals of the months give them, the oldest first: what the water
	// of the warm months, which has no ice to keep, is as warm as (the fog over it goes by its temperature, environment/waterfog.h)
	static std::vector<day> last_days(std::array<day, 12> const &Months, int const Yearday, int const Count = 20);

	// the last Count of Days turned towards Today, the nearer to it the more: the weather of the start stands for the days just
	// before it (a frost colder than the normals, a thaw milder)
	static void recent_days(std::vector<day> &Days, day const &Today, int const Count = 5);

	// the ice goes this many times faster than the time of the simulation (to see it grow and thaw, from the window)
	float time_scale() const
	{
		return m_timescale;
	}
	void set_time_scale(float const Scale)
	{
		m_timescale = Scale;
	}

  private:
	surfaces m_surfaces;
	float m_timescale{1.f};
};
