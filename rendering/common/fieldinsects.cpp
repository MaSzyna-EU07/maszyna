/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "rendering/common/fieldinsects.h"

#include <algorithm>
#include <cmath>
#include <cstdint>

#include "utilities/Globals.h"

namespace gfx
{

namespace
{

float smooth(float const Edge0, float const Edge1, float const Value)
{
	auto const t{std::clamp((Value - Edge0) / (Edge1 - Edge0), 0.f, 1.f)};
	return t * t * (3.f - 2.f * t);
}

// at full: a butterfly over every so many square metres of grass, a swarm of flies over every so many
float constexpr BUTTERFLY_AREA{120.f};
float constexpr SWARM_AREA{300.f};
// the most instances of a tile, whatever its size
int constexpr MOST_BUTTERFLIES{12};
int constexpr MOST_SWARMS{6};

// a number 0 .. 1 of a tile, the same in every frame
float tile_random(float const NumberX, float const NumberZ, std::uint32_t const Salt)
{
	auto x{static_cast<std::uint32_t>(static_cast<std::int32_t>(NumberX)) * 0x9E3779B9u ^ static_cast<std::uint32_t>(static_cast<std::int32_t>(NumberZ)) * 0x85EBCA6Bu ^ Salt};
	x ^= x >> 16;
	x *= 0x7feb352du;
	x ^= x >> 15;
	x *= 0x846ca68bu;
	x ^= x >> 16;
	return static_cast<float>(x >> 8) * (1.f / 16777216.f);
}

} // namespace

field_insects field_insects::now()
{
	field_insects insects;
	if ((false == Global.insects) || (Global.insects_density <= 0.f) || (Global.Season == "winter:") || (Global.Weather == "rain:") || (Global.Weather == "snow:"))
	{
		return insects;
	}
	// daylight: the sun above the horizon (at night SunAngle can be the moon's, the light level tells them apart)
	auto const light{static_cast<float>(Global.fLuminance)};
	auto const day{smooth(2.f, 12.f, Global.SunAngle) * smooth(0.35f, 0.7f, light)};
	auto const dusk{smooth(-4.f, 4.f, Global.SunAngle) * smooth(0.1f, 0.35f, light)};
	// fewer under a heavy sky
	auto const sky{1.f - 0.6f * smooth(0.6f, 1.f, Global.Overcast)};
	auto const season{(Global.Season == "summer:") ? 1.f : (Global.Season == "spring:") ? 0.6f : 0.5f};
	auto const temperature{Global.AirTemperature};
	auto const butterflies{day * sky * season * smooth(12.f, 20.f, temperature)};
	auto const flies{dusk * smooth(8.f, 16.f, temperature) * (0.5f + 0.5f * season)};
	insects.butterflies = Global.insects_density * butterflies / BUTTERFLY_AREA;
	insects.swarms = Global.insects_density * flies / SWARM_AREA;
	insects.reach = Global.insects_range;
	return insects;
}

int field_insects::butterflies_of(float const Side, float const NumberX, float const NumberZ) const
{
	return std::clamp(static_cast<int>(std::floor(butterflies * Side * Side + tile_random(NumberX, NumberZ, 0x5BD1E995u))), 0, MOST_BUTTERFLIES);
}

int field_insects::flies_of(float const Side, float const NumberX, float const NumberZ) const
{
	return std::clamp(static_cast<int>(std::floor(swarms * Side * Side + tile_random(NumberX, NumberZ, 0x27D4EB2Fu))), 0, MOST_SWARMS) * FLIES_PER_SWARM;
}

} // namespace gfx
