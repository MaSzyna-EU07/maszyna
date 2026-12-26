/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "environment/waterfog.h"

#include <algorithm>
#include <cmath>

#include "environment/psychrometry.h"

namespace
{

constexpr double MINUTE{60.0};
// the mixes of the air with the air at the water looked at for the steam fog
constexpr int MIXES{16};
// the excess of the vapour pressure of the mix a full steam fog has, hPa
constexpr float STEAM_FULL{0.4f};
// the wind the steam fog stands whole in, m/s, the wind which leaves the least of it, and that least
constexpr float STEAM_WIND{3.f};
constexpr float STEAM_WIND_MOST{10.f};
constexpr float STEAM_WIND_LEFT{0.3f};
// the ice which closes the water off, m
constexpr float CLOSING_ICE{0.05f};
// how far the air has to cool past its dew point for the full radiation fog, K, and how far short of it the mist begins: the
// floor of a valley is colder than the open ground the air temperature is of
constexpr float RADIATION_BEGINS{-1.f};
constexpr float RADIATION_FULL{1.5f};
// the winds of the radiation fog, m/s: in a dead calm only the lowest air cools and the fog stays shallow, a light wind stirs
// the cold into a layer, a stronger one mixes it with the dry air above
constexpr float RADIATION_CALM{0.5f};
constexpr float RADIATION_CALM_SHARE{0.6f};
constexpr float RADIATION_WIND{2.5f};
constexpr float RADIATION_WIND_MOST{5.f};
// the cloudiness the ground still cools freely under, and the one it doesn't cool under
constexpr float RADIATION_CLEAR{0.3f};
constexpr float RADIATION_CLOUDED{0.8f};
// the times the fogs come and go over, s
constexpr double STEAM_COMES{5.0 * MINUTE};
constexpr double STEAM_GOES{10.0 * MINUTE};
constexpr double RADIATION_COMES{40.0 * MINUTE};
constexpr double RADIATION_GOES{30.0 * MINUTE};
// the depths, m, and the visibilities, m, of the thinnest and the thickest fog
constexpr float STEAM_THIN{1.5f};
constexpr float STEAM_THICK{8.f};
constexpr float STEAM_VISIBILITY_THIN{2000.f};
constexpr float STEAM_VISIBILITY_THICK{150.f};
constexpr float RADIATION_THIN{5.f};
constexpr float RADIATION_THICK{40.f};
constexpr float RADIATION_VISIBILITY_THIN{1500.f};
constexpr float RADIATION_VISIBILITY_THICK{100.f};

float smoothstep(float const Edge0, float const Edge1, float const Value)
{
	auto const t{std::clamp((Value - Edge0) / (Edge1 - Edge0), 0.f, 1.f)};
	return t * t * (3.f - 2.f * t);
}

// a share moved towards Target in a step of Deltatime, over the time it takes to come or to go
float approach(float const Value, float const Target, double const Deltatime, double const Comes, double const Goes)
{
	auto const time{Target > Value ? Comes : Goes};
	auto const share{static_cast<float>(1.0 - std::exp(-Deltatime / time))};
	return Value + (Target - Value) * share;
}

// the share of the water of a kind the ice leaves open
float open_water(water_ice::surface const &Surface)
{
	return 1.f - smoothstep(0.f, CLOSING_ICE, Surface.thickness);
}

// a fog of a strength between its thinnest and its thickest: the visibility falls evenly in its logarithm, as the density grows
water_fog::layer make_layer(float const Strength, float const Thin, float const Thick, float const Visibilitythin, float const Visibilitythick)
{
	water_fog::layer result;
	result.strength = std::clamp(Strength, 0.f, 1.f);
	if (result.strength <= 0.f)
		return result;
	result.thickness = std::lerp(Thin, Thick, result.strength);
	result.visibility = Visibilitythin * std::pow(Visibilitythick / Visibilitythin, result.strength);
	return result;
}

} // namespace

float water_fog::steam_excess(float const Temperature, float const Dewpoint, float const Water)
{
	if (Water <= Temperature)
		return 0.f;
	auto const vapour{psychrometry::saturation_pressure(std::min(Dewpoint, Temperature))};
	auto const atwater{psychrometry::saturation_pressure(Water)};
	auto most{0.f};
	for (int mix = 1; mix < MIXES; ++mix)
	{
		auto const share{static_cast<float>(mix) / static_cast<float>(MIXES)};
		auto const excess{std::lerp(vapour, atwater, share) - psychrometry::saturation_pressure(std::lerp(Temperature, Water, share))};
		most = std::max(most, excess);
	}
	return most;
}

float water_fog::steam_target(air const &Air, float const Water)
{
	auto const excess{steam_excess(Air.temperature, Air.dew_point, Water)};
	if (excess <= 0.f)
		return 0.f;
	auto const wind{std::lerp(1.f, STEAM_WIND_LEFT, smoothstep(STEAM_WIND, STEAM_WIND_MOST, Air.wind))};
	return std::clamp(excess / STEAM_FULL, 0.f, 1.f) * wind;
}

float water_fog::radiation_target(air const &Air)
{
	auto const cooled{smoothstep(RADIATION_BEGINS, RADIATION_FULL, Air.dew_point - Air.temperature)};
	if (cooled <= 0.f)
		return 0.f;
	auto const stirred{std::lerp(RADIATION_CALM_SHARE, 1.f, smoothstep(0.f, RADIATION_CALM, Air.wind))};
	auto const wind{stirred * (1.f - smoothstep(RADIATION_WIND, RADIATION_WIND_MOST, Air.wind))};
	auto const sky{1.f - smoothstep(RADIATION_CLEAR, RADIATION_CLOUDED, Air.cloudiness)};
	auto const dry{1.f - std::clamp(Air.precipitation, 0.f, 1.f)};
	return cooled * wind * sky * dry;
}

void water_fog::reset()
{
	auto const scale{m_timescale};
	*this = water_fog{};
	m_timescale = scale;
}

void water_fog::update(double const Deltatime, air const &Air, water_ice const &Water)
{
	auto const step{Deltatime * static_cast<double>(std::max(m_timescale, 0.f))};
	if (step <= 0.0)
		return;
	for (std::size_t kind = 0; kind < m_steam.size(); ++kind)
	{
		auto const &surface{Water.state(static_cast<water_ice::water_kind>(kind))};
		auto const target{steam_target(Air, surface.temperature) * open_water(surface)};
		m_steam.at(kind) = approach(m_steam.at(kind), target, step, STEAM_COMES, STEAM_GOES);
	}
	m_radiation = approach(m_radiation, radiation_target(Air), step, RADIATION_COMES, RADIATION_GOES);
}

void water_fog::settle(air const &Air, water_ice const &Water)
{
	for (std::size_t kind = 0; kind < m_steam.size(); ++kind)
	{
		auto const &surface{Water.state(static_cast<water_ice::water_kind>(kind))};
		m_steam.at(kind) = steam_target(Air, surface.temperature) * open_water(surface);
	}
	m_radiation = radiation_target(Air);
}

water_fog::layer water_fog::steam(water_ice::water_kind const Kind) const
{
	return make_layer(m_steam.at(static_cast<std::size_t>(Kind)), STEAM_THIN, STEAM_THICK, STEAM_VISIBILITY_THIN, STEAM_VISIBILITY_THICK);
}

water_fog::layer water_fog::radiation() const
{
	return make_layer(m_radiation, RADIATION_THIN, RADIATION_THICK, RADIATION_VISIBILITY_THIN, RADIATION_VISIBILITY_THICK);
}
