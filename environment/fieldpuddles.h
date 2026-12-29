/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the puddles on the bare soil of the fields (gfx.puddles): the soil takes a light and a moderate rain, a downpour leaves water
// standing in the hollows, which soaks in once it eases. only drawn (puddles.glsl), nothing in the simulation reads it

#pragma once

#include <string_view>

#include "environment/snowcover.h"

class field_puddles
{
  public:
	// the soil dry
	void Reset()
	{
		m_level = 0.f;
	}
	// a step of Deltatime seconds in the weather given
	void Update(double const Deltatime, snow_weather const &Weather);
	// the puddles as the weather of the hours before the start left them
	void Settle(snow_weather const &Weather)
	{
		m_level = Standing(Weather);
	}
	// how much of the hollows is under water, 0..1
	float Level() const
	{
		return m_level;
	}
	// the level a rain keeps up in the end: none up to a moderate one, all of it in a downpour
	static float Standing(snow_weather const &Weather);

  private:
	float m_level{0.f};
};

// whether a texture shows a bare field, ploughed or harrowed, by its name: uprawy/zaorane and uprawy/zbronowane of the terrain, and
// of the classic ground farm02, farm03, farm08 and field_plowed_*, which the other farm textures show in the autumn
bool BareField(std::string_view Texture);

// what tells the shaders such a material, in place of the red of its tint (FIELD_MARK of puddles.glsl)
float constexpr FIELD_MARK{-1.f};
