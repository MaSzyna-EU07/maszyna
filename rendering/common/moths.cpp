/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "rendering/common/moths.h"
#include <cmath>
#include <cstdint>
#include <string>
#include "utilities/globalgraphics.h"
#include "world/worldgeometry.h"

namespace
{

// a number 0-1 for the place, the same every time for the same place (whole half metres)
double place_number(glm::dvec3 const &Position)
{
	auto const x{static_cast<std::int64_t>(std::floor(Position.x * 2.0))};
	auto const y{static_cast<std::int64_t>(std::floor(Position.y * 2.0))};
	auto const z{static_cast<std::int64_t>(std::floor(Position.z * 2.0))};
	auto hash{static_cast<std::uint64_t>(x) * 0x9E3779B97F4A7C15ULL ^ static_cast<std::uint64_t>(y) * 0xC2B2AE3D27D4EB4FULL ^ static_cast<std::uint64_t>(z) * 0x165667B19E3779F9ULL};
	hash ^= hash >> 33;
	hash *= 0xff51afd7ed558ccdULL;
	hash ^= hash >> 33;
	hash *= 0xc4ceb9fe1a85ec53ULL;
	hash ^= hash >> 33;
	return static_cast<double>(hash >> 11) / static_cast<double>(1ULL << 53);
}

// the seed of a swarm at a place (its moths, their flight, moths.vert): of the whole metres of its place (the edges 0.37 away from
// the round values), hashed
std::uint32_t swarmSeed(glm::dvec3 const &position)
{
	auto const x{static_cast<std::uint32_t>(static_cast<std::int32_t>(std::floor(position.x + 0.37)))};
	auto const y{static_cast<std::uint32_t>(static_cast<std::int32_t>(std::floor(position.y + 0.37)))};
	auto const z{static_cast<std::uint32_t>(static_cast<std::int32_t>(std::floor(position.z + 0.37)))};
	std::uint32_t seed{x * 73856093u ^ y * 19349663u ^ z * 83492791u};
	seed ^= seed >> 16;
	seed *= 0x7feb352du;
	seed ^= seed >> 15;
	seed *= 0x846ca68bu;
	seed ^= seed >> 16;
	return seed;
}

// moths fly in the warm part of the year
bool moths_fly()
{
	return Global.moths && (Global.Season != "winter:") && (Global.AirTemperature >= Global.moths_temperature);
}

} // namespace

gfx::moths &gfx::Moths()
{
	static gfx::moths instance;
	return instance;
}

// a light point of the frame: the lamp met for the first time within the range is decided on, and gets a swarm if it's chosen
void gfx::moths::meetLamp(local_lights::light const &Light, glm::dvec3 const &Camera, unsigned int const Framestamp, double const Range)
{
	// the lamps of the scenery models, shining downwards (street and platform lamps; not the signals), along the vertical of the body
	if ((Light.owner == nullptr) || (Light.part == nullptr) || (static_cast<float>(world_geometry::to_local(Light.position, glm::dvec3{Light.direction}).y) > -0.5f))
	{
		return;
	}
	auto const key{std::make_pair(Light.owner, Light.part)};
	auto lookup{m_lamps.find(key)};
	if ((lookup != m_lamps.end()) && (glm::length(lookup->second.position - Light.position) > 0.5))
	{
		// another lamp in the place of the one met before (the editor took it away and put a new one)
		lookup = m_lamps.end();
		m_lamps.erase(key);
	}
	if (lookup == m_lamps.end())
	{
		if (glm::length(Light.position - Camera) > Range)
		{
			// decided when the lamp comes closer
			return;
		}
		swarm entry;
		entry.position = Light.position;
		auto chosen{place_number(Light.position) < static_cast<double>(Global.moths_share)};
		for (auto const &place : m_places)
		{
			if (glm::length(place - Light.position) < 1.0)
			{
				// the other light point of the same lamp has a swarm already
				chosen = false;
				break;
			}
		}
		if (chosen)
		{
			entry.chosen = true;
			m_places.emplace_back(Light.position);
			++m_count;
		}
		lookup = m_lamps.try_emplace(key, entry).first;
	}
	lookup->second.seen = Framestamp;
}

void gfx::moths::update(std::vector<local_lights::light> const &Lights, glm::dvec3 const &Camera, unsigned int const Framestamp)
{
	auto const flying{moths_fly() && (Global.moths_share > 0.f) && (Global.moths_range > 0.f)};
	if (flying)
	{
		auto const range{static_cast<double>(Global.moths_range)};
		for (auto const &light : Lights)
		{
			meetLamp(light, Camera, Framestamp, range);
		}
	}
	// the swarms of the lamps lit in this frame are shown. a swarm shown before stays so while its lamp is out of the lights of the
	// frame by its distance, not each time the camera passes the range of the lights; drawn to the range of the swarms
	auto const keepbeyond{static_cast<double>(Global.moths_range) * 0.9};
	auto const drawrange{std::ceil(static_cast<double>(Global.moths_range))};
	m_shown = 0;
	drawnSwarms.clear();
	for (auto &[key, entry] : m_lamps)
	{
		if (false == entry.chosen)
		{
			continue;
		}
		auto const distance{glm::length(entry.position - Camera)};
		entry.shown = flying && ((entry.seen == Framestamp) || (entry.shown && (distance > keepbeyond)));
		m_shown += (entry.shown ? 1 : 0);
		if (entry.shown && (distance <= drawrange))
		{
			drawnSwarms.emplace_back(entry.position, swarmSeed(entry.position));
		}
	}
}

void gfx::moths::reset()
{
	// the swarms go with the scenery
	m_lamps.clear();
	m_places.clear();
	drawnSwarms.clear();
	m_shown = 0;
	m_count = m_shown;
}

glm::mat4 gfx::LocalAxesView(glm::mat4 const &View, glm::dvec3 const &Point)
{
	auto const &body{world_geometry::current_body()};
	if (false == body.curved())
	{
		return View;
	}
	return View * glm::mat4{glm::mat3{glm::transpose(world_geometry::local_frame(body, Point))}};
}
