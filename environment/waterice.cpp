/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "environment/waterice.h"

#include <algorithm>
#include <cmath>

#include "environment/psychrometry.h"

namespace
{

constexpr double MINUTE{60.0};
constexpr double HOUR{3600.0};
constexpr double DAY{24.0 * HOUR};
// the conductivity of ice and of the snow lying on it, W/(m K)
constexpr double ICE_CONDUCTIVITY{2.2};
constexpr double SNOW_CONDUCTIVITY{0.3};
// the heat it takes to melt a cubic metre of ice, J: 917 kg at 334 kJ/kg
constexpr double FUSION{917.0 * 334.0e3};
// the heat the air takes from a surface, W/(m2 K): in a calm, more for every m/s of the wind, and the most
constexpr double TRANSFER_CALM{20.0};
constexpr double TRANSFER_WIND{2.0};
constexpr double TRANSFER_MOST{50.0};
// the thickest ice kept, m, and the deepest snow kept on it
constexpr float THICKEST_ICE{1.f};
constexpr float DEEPEST_SNOW{0.5f};
// m of snow the heaviest snowfall of a frost lays in an hour (environment/snowcover.h has the same on the ground)
constexpr double HEAVIEST_SNOWFALL{0.07};
// m of the snow on the ice a degree above zero melts in a day
constexpr double SNOW_MELT{0.015};
// the wind from which the snow is blown off smooth ice, m/s: lower than over the ground
constexpr float SCOURING_WIND{3.f};
// the longest step worked out at once, s: a longer one is split
constexpr double LONGEST_STEP{10.0 * MINUTE};
// the first day of the cold season, a day of the year: the first of October
constexpr int SEASON_START{274};
// and its last one, the end of May
constexpr int SEASON_END{151};
constexpr int YEAR{365};

// what a kind of water is like
struct water_traits
{
	double cooling; // s over which the top of the water follows the air
	double growth; // the share of the growth of the ice the flow leaves
	double melting; // how many times faster than on still water the ice goes in a thaw
	bool flowing; // frazil forms in it in a frost
};

constexpr std::array<water_traits, static_cast<std::size_t>(water_ice::water_kind::count)> TRAITS{{
    {2.0 * DAY, 1.0, 1.0, false},
    {5.0 * DAY, 0.6, 2.0, true},
    {5.0 * DAY, 0.3, 2.0, true},
}};

float smoothstep(float const Edge0, float const Edge1, float const Value)
{
	auto const t{std::clamp((Value - Edge0) / (Edge1 - Edge0), 0.f, 1.f)};
	return t * t * (3.f - 2.f * t);
}

// a share moved towards Target over a time constant of Time seconds in a step of Deltatime
float approach(float const Value, float const Target, double const Deltatime, double const Time)
{
	auto const share{static_cast<float>(1.0 - std::exp(-Deltatime / std::max(Time, 1e-3)))};
	return Value + (Target - Value) * share;
}

double transfer(snow_weather const &Weather)
{
	return std::min(TRANSFER_CALM + TRANSFER_WIND * static_cast<double>(glm::length(Weather.wind)), TRANSFER_MOST);
}

// the open water follows the air; returns the seconds of the step it spends at zero under a frost, in which the ice forms
double cool(water_ice::surface &Surface, water_traits const &Traits, double const Deltatime, float const Air)
{
	auto const water{static_cast<double>(Surface.temperature)};
	auto const air{static_cast<double>(Air)};
	if (auto const next{air + (water - air) * std::exp(-Deltatime / Traits.cooling)}; (air >= 0.0) || (next >= 0.0))
	{
		Surface.temperature = static_cast<float>(std::max(next, 0.0));
		return 0.0;
	}
	// it gets to zero within the step: the rest of the step freezes it
	auto const cooled{water > 0.0 ? Traits.cooling * std::log((water - air) / -air) : 0.0};
	Surface.temperature = 0.f;
	return std::clamp(Deltatime - cooled, 0.0, Deltatime);
}

// the frazil of flowing water in a frost and the slush of the snow falling into water at zero
void slush(water_ice::surface &Surface, water_traits const &Traits, double const Deltatime, snow_weather const &Weather)
{
	if (Surface.temperature > 0.5f)
	{
		Surface.slush = approach(Surface.slush, 0.f, Deltatime, 10.0 * MINUTE);
		return;
	}
	auto const snowfall{std::clamp(Weather.snowfall, 0.f, 1.f)};
	auto target{0.f};
	if (snowfall > 0.f)
		target = std::min(1.f, 0.4f + snowfall);
	if (Traits.flowing && (Weather.temperature < 0.f))
		target = std::max(target, std::min(1.f, -Weather.temperature / 10.f));
	// the cover takes it in as it closes: at once on still water, slowly on flowing water, which keeps open leads
	auto const closed{Traits.flowing ? smoothstep(0.05f, 0.25f, Surface.thickness) : smoothstep(0.f, 0.03f, Surface.thickness)};
	target *= 1.f - closed;
	Surface.slush = approach(Surface.slush, target, Deltatime, target > Surface.slush ? 20.0 * MINUTE : 2.0 * HOUR);
}

// the ice grows by the heat going out through it, the snow on it and the air over it, for Seconds of a frost of Frost degrees.
// with the resistances of the snow and the air constant over the step, h^2 / 2k + R h grows evenly: solved for h
void grow(water_ice::surface &Surface, water_traits const &Traits, double const Seconds, snow_weather const &Weather)
{
	auto const frost{static_cast<double>(-Weather.temperature)};
	if ((Seconds <= 0.0) || (frost <= 0.0))
		return;
	auto const thickness{static_cast<double>(Surface.thickness)};
	auto const resistance{static_cast<double>(Surface.snow) / SNOW_CONDUCTIVITY + 1.0 / transfer(Weather)};
	// the slush already floating freezes together faster than clear water does
	auto const share{Traits.growth * (1.0 + 0.5 * static_cast<double>(Surface.slush))};
	auto const heat{thickness * thickness / (2.0 * ICE_CONDUCTIVITY) + resistance * thickness + share * frost * Seconds / FUSION};
	auto const grown{ICE_CONDUCTIVITY * (-resistance + std::sqrt(resistance * resistance + 2.0 * heat / ICE_CONDUCTIVITY))};
	Surface.thickness = std::min(static_cast<float>(grown), THICKEST_ICE);
}

// warm air, the rain and the sun melt the snow on the ice first, then the ice
void thaw(water_ice::surface &Surface, water_traits const &Traits, double const Deltatime, snow_weather const &Weather, float const Daylight)
{
	auto const warmth{static_cast<double>(Weather.temperature)};
	if ((warmth <= 0.0) || (Surface.thickness <= 0.f))
		return;
	auto const rain{1.0 + 2.0 * static_cast<double>(std::clamp(Weather.rainfall, 0.f, 1.f))};
	auto heat{transfer(Weather) * warmth * rain * (1.0 + 0.5 * static_cast<double>(std::clamp(Daylight, 0.f, 1.f))) * Deltatime};
	if (Surface.snow > 0.f)
	{
		Surface.snow = std::max(0.f, Surface.snow - static_cast<float>(SNOW_MELT * warmth * rain * Deltatime / DAY));
		// the snow left keeps most of the warmth off the ice
		if (Surface.snow > 0.f)
			heat *= 0.2;
	}
	Surface.thickness = std::max(0.f, Surface.thickness - static_cast<float>(Traits.melting * heat / FUSION));
}

// the snow falls on the ice which bears it, and the wind blows it off the smooth surface
void lie(water_ice::surface &Surface, double const Deltatime, snow_weather const &Weather)
{
	if (Surface.thickness < water_ice::snow_bearing)
	{
		Surface.snow = 0.f;
		return;
	}
	if (auto const snowfall{std::clamp(Weather.snowfall, 0.f, 1.f)}; (snowfall > 0.f) && (Weather.temperature <= 1.f))
	{
		// wet snow is denser: less of it in the depth
		auto const loose{std::lerp(1.f, 0.5f, smoothstep(-2.f, 1.f, Weather.wet_bulb))};
		Surface.snow += static_cast<float>(HEAVIEST_SNOWFALL * Deltatime / HOUR) * snowfall * loose;
	}
	if (auto const wind{glm::length(Weather.wind)}; wind > SCOURING_WIND)
	{
		auto const excess{static_cast<double>((wind - SCOURING_WIND) / SCOURING_WIND)};
		Surface.snow = approach(Surface.snow, 0.f, Deltatime, 6.0 * HOUR / (excess * excess * excess));
	}
	Surface.snow = std::clamp(Surface.snow, 0.f, DEEPEST_SNOW);
}

// the water standing on the ice in a thaw and in the rain; it freezes again in a frost
void pool(water_ice::surface &Surface, double const Deltatime, snow_weather const &Weather)
{
	if (Surface.thickness <= 0.f)
	{
		Surface.melt = 0.f;
		return;
	}
	if (Weather.temperature <= 0.f)
	{
		Surface.melt = approach(Surface.melt, 0.f, Deltatime, 30.0 * MINUTE);
		return;
	}
	auto const target{std::min(1.f, 0.3f + Weather.temperature / 5.f + std::clamp(Weather.rainfall, 0.f, 1.f))};
	Surface.melt = approach(Surface.melt, target, Deltatime, target > Surface.melt ? HOUR : 2.0 * HOUR);
}

void step(water_ice::surface &Surface, water_traits const &Traits, double const Deltatime, snow_weather const &Weather, float const Daylight)
{
	auto freezing{0.0};
	if (Surface.thickness > 0.f)
	{
		Surface.temperature = 0.f;
		freezing = (Weather.temperature < 0.f ? Deltatime : 0.0);
	}
	else
		freezing = cool(Surface, Traits, Deltatime, Weather.temperature);
	slush(Surface, Traits, Deltatime, Weather);
	grow(Surface, Traits, freezing, Weather);
	thaw(Surface, Traits, Deltatime, Weather, Daylight);
	lie(Surface, Deltatime, Weather);
	pool(Surface, Deltatime, Weather);
}

// an hour of the days before the start for every kind of water; the ice which bears snow has Snow on it
void settle_hour(std::array<water_ice::surface, TRAITS.size()> &Surfaces, snow_weather const &Weather, float const Daylight, float const Snow)
{
	for (std::size_t kind = 0; kind < Surfaces.size(); ++kind)
	{
		auto &water{Surfaces.at(kind)};
		step(water, TRAITS.at(kind), HOUR, Weather, Daylight);
		if (water.thickness >= water_ice::snow_bearing)
			water.snow = Snow;
	}
}

// the normals of a day of the year between the middles of the months around it
water_ice::day normal_day(std::array<water_ice::day, 12> const &Months, int const Yearday)
{
	constexpr std::array<int, 12> middles{15, 46, 74, 105, 135, 166, 196, 227, 258, 288, 319, 349};
	auto const after{std::ranges::upper_bound(middles, Yearday) - middles.begin()};
	auto const next{static_cast<std::size_t>(after % 12)};
	auto const previous{static_cast<std::size_t>((after + 11) % 12)};
	// around the turn of the year the months before and after are a year apart
	auto const from{middles.at(previous) - (after == 0 ? YEAR : 0)};
	auto const to{middles.at(next) + (after == 12 ? YEAR : 0)};
	auto const share{static_cast<float>(Yearday - from) / static_cast<float>(to - from)};
	return {std::lerp(Months.at(previous).lowest, Months.at(next).lowest, share), std::lerp(Months.at(previous).highest, Months.at(next).highest, share)};
}

} // namespace

void water_ice::reset()
{
	auto const scale{m_timescale};
	*this = water_ice{};
	m_timescale = scale;
}

void water_ice::set(float const Thickness, float const Snow)
{
	auto const thickness{std::clamp(Thickness, 0.f, THICKEST_ICE)};
	for (std::size_t kind = 0; kind < m_surfaces.size(); ++kind)
	{
		auto &water{m_surfaces.at(kind)};
		water = surface{};
		water.temperature = 0.f;
		// the same frost makes less ice on flowing water: the thickness goes with the root of the heat taken
		water.thickness = thickness * static_cast<float>(std::sqrt(TRAITS.at(kind).growth));
		if (water.thickness >= snow_bearing)
			water.snow = std::clamp(Snow, 0.f, DEEPEST_SNOW);
	}
}

void water_ice::update(double const Deltatime, snow_weather const &Weather, float const Daylight)
{
	if (Deltatime <= 0.0)
		return;
	auto left{Deltatime * static_cast<double>(std::max(m_timescale, 0.f))};
	while (left > 0.0)
	{
		auto const part{std::min(left, LONGEST_STEP)};
		for (std::size_t kind = 0; kind < m_surfaces.size(); ++kind)
			step(m_surfaces.at(kind), TRAITS.at(kind), part, Weather, Daylight);
		left -= part;
	}
}

void water_ice::settle(std::span<day const> const Days, float const Snow)
{
	reset();
	if (Days.empty())
		return;
	// the water starts as warm as the first day
	auto const first{std::max(0.5f * (Days.front().lowest + Days.front().highest), 0.f)};
	for (auto &water : m_surfaces)
		water.temperature = first;
	// an ordinary winter air: a light wind, no precipitation known. the snow lying now came bit by bit; the ice had about half of
	// it on it while it grew
	snow_weather weather;
	weather.wind = glm::vec2{2.f, 0.f};
	auto const lying{std::clamp(Snow, 0.f, DEEPEST_SNOW)};
	for (auto const &today : Days)
	{
		for (int hour = 0; hour < 24; ++hour)
		{
			weather.temperature = psychrometry::diurnal_temperature(today.lowest, today.highest, static_cast<float>(hour) + 0.5f);
			weather.wet_bulb = weather.temperature;
			settle_hour(m_surfaces, weather, ((hour >= 8) && (hour < 16)) ? 1.f : 0.f, 0.5f * lying);
		}
	}
	// what lies on it now: a little less than on the ground, the wind sweeps smooth ice
	for (auto &water : m_surfaces)
		water.snow = (water.thickness >= snow_bearing ? 0.8f * lying : 0.f);
}

std::vector<water_ice::day> water_ice::season_days(std::array<day, 12> const &Months, int const Yearday)
{
	std::vector<day> days;
	auto const today{std::clamp(Yearday, 1, YEAR)};
	if ((today > SEASON_END) && (today < SEASON_START))
		return days;
	// from the first of October, over the turn of the year where the day is past it
	auto const count{today >= SEASON_START ? today - SEASON_START + 1 : YEAR - SEASON_START + 1 + today};
	days.reserve(static_cast<std::size_t>(count));
	for (int index = 0; index < count; ++index)
		days.push_back(normal_day(Months, (SEASON_START - 1 + index) % YEAR + 1));
	return days;
}

std::vector<water_ice::day> water_ice::last_days(std::array<day, 12> const &Months, int const Yearday, int const Count)
{
	std::vector<day> days;
	auto const today{std::clamp(Yearday, 1, YEAR)};
	auto const count{std::max(Count, 0)};
	days.reserve(static_cast<std::size_t>(count));
	for (int index = count - 1; index >= 0; --index)
		days.push_back(normal_day(Months, (today - 1 - index + YEAR) % YEAR + 1));
	return days;
}

void water_ice::recent_days(std::vector<day> &Days, day const &Today, int const Count)
{
	auto const count{std::min(Count, static_cast<int>(Days.size()))};
	auto const first{Days.size() - static_cast<std::size_t>(std::max(count, 0))};
	for (int index = 0; index < count; ++index)
	{
		auto &past{Days.at(first + static_cast<std::size_t>(index))};
		auto const share{static_cast<float>(index + 1) / static_cast<float>(count)};
		past.lowest = std::lerp(past.lowest, Today.lowest, share);
		past.highest = std::lerp(past.highest, Today.highest, share);
	}
}
