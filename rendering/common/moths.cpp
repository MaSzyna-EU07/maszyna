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
#include "utilities/Globals.h"

namespace
{

// a number 0-1 for the place, the same every time for the same place (whole half metres)
double place_number(glm::dvec3 const &Position)
{
	auto const x{static_cast<std::int64_t>(std::floor(Position.x * 2.0))};
	auto const y{static_cast<std::int64_t>(std::floor(Position.y * 2.0))};
	auto const z{static_cast<std::int64_t>(std::floor(Position.z * 2.0))};
	auto hash{static_cast<std::uint64_t>(x) * 0x9E3779B97F4A7C15ull ^ static_cast<std::uint64_t>(y) * 0xC2B2AE3D27D4EB4Full ^ static_cast<std::uint64_t>(z) * 0x165667B19E3779F9ull};
	hash ^= hash >> 33;
	hash *= 0xff51afd7ed558ccdull;
	hash ^= hash >> 33;
	hash *= 0xc4ceb9fe1a85ec53ull;
	hash ^= hash >> 33;
	return static_cast<double>(hash >> 11) / static_cast<double>(1ull << 53);
}

// the moment and the clip of the animation of a swarm at a place, as mat_vat.vert picks them for a model there (turned by 0): of
// the whole metres of its place (the edges 0.37 away from the round values), hashed
std::uint32_t vat_seed(glm::dvec3 const &Position)
{
	auto const x{static_cast<std::uint32_t>(static_cast<std::int32_t>(std::floor(Position.x + 0.37)))};
	auto const y{static_cast<std::uint32_t>(static_cast<std::int32_t>(std::floor(Position.y + 0.37)))};
	auto const z{static_cast<std::uint32_t>(static_cast<std::int32_t>(std::floor(Position.z + 0.37)))};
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

gfx::moths gfx::Moths;

void gfx::moths::update(std::vector<local_lights::light> const &Lights, glm::dvec3 const &Camera, unsigned int const Framestamp)
{
	auto const flying{moths_fly() && (Global.moths_share > 0.f) && (Global.moths_range > 0.f)};
	if (flying)
	{
		auto const range{static_cast<double>(Global.moths_range)};
		for (auto const &light : Lights)
		{
			// the lamps of the scenery models, shining downwards (street and platform lamps; not the signals)
			if ((light.owner == nullptr) || (light.part == nullptr) || (light.direction.y > -0.5f))
			{
				continue;
			}
			auto const key{std::make_pair(light.owner, light.part)};
			auto lookup{m_lamps.find(key)};
			if ((lookup != m_lamps.end()) && (glm::length(lookup->second.position - light.position) > 0.5))
			{
				// another lamp in the place of the one met before (the editor took it away and put a new one)
				lookup = m_lamps.end();
				m_lamps.erase(key);
			}
			if (lookup == m_lamps.end())
			{
				if (glm::length(light.position - Camera) > range)
				{
					// decided when the lamp comes closer
					continue;
				}
				swarm entry;
				entry.position = light.position;
				auto chosen{place_number(light.position) < static_cast<double>(Global.moths_share)};
				for (auto const &place : m_places)
				{
					if (glm::length(place - light.position) < 1.0)
					{
						// the other light point of the same lamp has a swarm already
						chosen = false;
						break;
					}
				}
				if (chosen)
				{
					entry.chosen = true;
					m_places.emplace_back(light.position);
					++m_count;
				}
				lookup = m_lamps.emplace(key, entry).first;
			}
			lookup->second.seen = Framestamp;
		}
	}
	// the swarms of the lamps lit in this frame are shown. a swarm shown before stays so while its lamp is out of the lights of the
	// frame by its distance, not each time the camera passes the range of the lights; drawn to the range of the swarms (the range
	// the instances of the model had)
	auto const keepbeyond{static_cast<double>(Global.moths_range) * 0.9};
	auto const drawrange{std::ceil(static_cast<double>(Global.moths_range))};
	m_shown = 0;
	m_drawn.clear();
	for (auto &lamp : m_lamps)
	{
		auto &entry{lamp.second};
		if (false == entry.chosen)
		{
			continue;
		}
		auto const distance{glm::length(entry.position - Camera)};
		entry.shown = flying && ((entry.seen == Framestamp) || (entry.shown && (distance > keepbeyond)));
		m_shown += (entry.shown ? 1 : 0);
		if (entry.shown && (distance <= drawrange))
		{
			m_drawn.push_back(drawn{entry.position, vat_seed(entry.position)});
		}
	}
}

void gfx::moths::reset()
{
	// the swarms go with the scenery
	m_lamps.clear();
	m_places.clear();
	m_drawn.clear();
	m_count = m_shown = 0;
}
