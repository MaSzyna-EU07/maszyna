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

#include "environment/waterice.h"

// the fog which rises over the water of the scenery, apart from the fog of the weather: the simulation keeps how thick it is
// (world_weather::water_fog_state()) from the air of the weather and the water of environment/waterice.h. nothing draws it yet and
// nothing in the physics of the vehicles or in the drivers reads it.
// two fogs come over a river:
// - the steam fog over water warmer than the air: the air saturated at the water mixes with the colder air over it, and the mix
//   holds more vapour than it can. the line of the mixes between the two airs, on the plane of the temperature and the vapour
//   pressure, is straight, the saturation pressure over it is convex (psychrometry::saturation_pressure(), Magnus), so the mix is
//   past the saturation where the line runs over the curve: always with saturated air, in drier air only over water warm enough
//   (about 4.5 K warmer than air of 2 degrees at 95% of humidity, 6 K at 90%, 8.5 K at 80%, 10 K at 70%). it lies low over the
//   water itself, in wisps; the ice closes it off;
// - the radiation fog of the valley: in a clear, nearly calm night the air at the ground cools to its dew point, the cold air
//   runs down into the valley and the river gives it moisture. it comes as the air cools past the dew point it had, goes with the
//   wind, under the clouds, in the rain and as the day warms the air up again.
// what the model works out is the fog over a place fit for it; where the water and the valleys are is for the one who draws it.
// the numbers of the two (the excess of vapour of a full steam fog, the winds, the cloudiness, the depths, the visibilities and
// the times of the coming and going) are starting values, to be tuned against what is seen
class water_fog
{
  public:
	// the air over the water
	struct air
	{
		float temperature{10.f}; // degrees C
		// the dew point the air came with, degrees C: above the temperature where the air cooled past it in the night
		float dew_point{5.f};
		float wind{2.f}; // the speed of the wind at the ground, m/s
		float cloudiness{0.f}; // the share of the sky the clouds hold back, 0..1
		float precipitation{0.f}; // how heavily it rains or snows, 0..1
	};

	// a fog
	struct layer
	{
		float strength{0.f}; // 0: none .. 1: as thick as it gets
		float thickness{0.f}; // of the layer over the water, m
		float visibility{0.f}; // inside it, m; 0 without the fog
	};

	// the most the vapour pressure of a mix of the air with the air saturated at the water is over the saturation, hPa; 0 where
	// no mix is past it: the steam fog comes where it is positive
	static float steam_excess(float const Temperature, float const Dewpoint, float const Water);
	// the steam fog the air makes over open water of a temperature once it has settled, 0..1
	static float steam_target(air const &Air, float const Water);
	// the radiation fog the air makes in a valley with water once it has settled, 0..1
	static float radiation_target(air const &Air);

	// no fog
	void reset();
	// a step of Deltatime seconds of the simulation in the air given over the water as it is
	void update(double const Deltatime, air const &Air, water_ice const &Water);
	// the fog the air and the water make with the time to settle: for the start of the simulation
	void settle(air const &Air, water_ice const &Water);

	// the steam fog over the water of a kind
	layer steam(water_ice::water_kind const Kind) const;
	// the radiation fog of the valleys with water
	layer radiation() const;

	// the fog goes this many times faster than the time of the simulation (to see it come and go, from the window)
	float time_scale() const
	{
		return m_timescale;
	}
	void set_time_scale(float const Scale)
	{
		m_timescale = Scale;
	}

  private:
	std::array<float, static_cast<std::size_t>(water_ice::water_kind::count)> m_steam{};
	float m_radiation{0.f};
	float m_timescale{1.f};
};
