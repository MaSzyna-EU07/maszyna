/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "rendering/common/snowwakefield.h"

#include <algorithm>
#include <bit>
#include <cmath>
#include <format>

namespace gfx
{

namespace
{

// texels the camera may get from the middle of the map before the map is laid around it again
int constexpr DRIFT_TEXELS{24};
// and metres in height
double constexpr DRIFT_HEIGHT{48.0};
// the least radius of a slice in the map, texels: a narrower one would come and go between the texels
float constexpr LEAST_RADIUS{1.6f};
// the sum of the weights of the slices over a texel from which the haze is as thick there as the slices are: where they lie
// one after another along a track it is well above this, so the haze is even over the track and fades out to its sides and at
// its ends, however far apart the slices happen to be
float constexpr FULL_WEIGHT{1.f};
// share of the side of the map the haze fades out over at its edge, and how much it billows
float constexpr EDGE_SHARE{0.06f};
float constexpr BILLOWS{0.55f};

// a float as a half: without the rounding, the subnormals (zero) and the infinities (the largest) the values of the map never need
std::uint16_t half_of(float const Value)
{
	auto const bits{std::bit_cast<std::uint32_t>(Value)};
	auto const sign{static_cast<std::uint16_t>((bits >> 16U) & 0x8000U)};
	auto const exponent{static_cast<int>((bits >> 23U) & 0xffU) - 112};
	if (exponent <= 0)
	{
		return sign;
	}
	if (exponent >= 31)
	{
		return static_cast<std::uint16_t>(sign | 0x7bffU);
	}
	return static_cast<std::uint16_t>(sign | (static_cast<std::uint32_t>(exponent) << 10U) | ((bits >> 13U) & 0x3ffU));
}

// the texels of a row a slice reaches, the first and one past the last
struct span
{
	int first;
	int last;
};

// what a slice adds to the sums of a row of the map
struct splat
{
	float u; // the middle of the slice, texels
	float v;
	float radius; // texels
	float density;
	float top;
	float base;
};

void splat_row(splat const &Splat, int const Row, span const &Span, int const Side, std::vector<float> &Sums)
{
	auto const dv{static_cast<float>(Row) + 0.5f - Splat.v};
	auto const scale{1.f / (Splat.radius * Splat.radius)};
	auto *sums{Sums.data() + 4 * (static_cast<std::size_t>(Row) * Side + Span.first)};
	for (auto column = Span.first; column < Span.last; ++column, sums += 4)
	{
		auto const du{static_cast<float>(column) + 0.5f - Splat.u};
		auto const share{1.f - (du * du + dv * dv) * scale};
		if (share <= 0.f)
		{
			continue;
		}
		auto const weight{share * share};
		sums[0] += weight;
		sums[1] += weight * Splat.density;
		sums[2] += weight * Splat.top;
		sums[3] += weight * Splat.base;
	}
}

} // namespace

snow_wake_field::layout snow_wake_field::layout_of(int const Level)
{
	// 768 m across either way: the haze of a train is seen from afar, and a coarse texel is enough for what is a few metres wide
	// and smooth
	if (Level >= snow_wake::LEVEL_MAX)
	{
		return {512, 1.5f};
	}
	if (Level == snow_wake::LEVEL_MEDIUM)
	{
		return {256, 3.f};
	}
	return {};
}

void snow_wake_field::rectangle::include(rectangle const &Other)
{
	if (Other.empty())
	{
		return;
	}
	if (empty())
	{
		*this = Other;
		return;
	}
	x0 = std::min(x0, Other.x0);
	y0 = std::min(y0, Other.y0);
	x1 = std::max(x1, Other.x1);
	y1 = std::max(y1, Other.y1);
}

snow_wake_field::rectangle snow_wake_field::rasterize(std::vector<snow_wake::cloud> const &Clouds, placement const &Place, std::vector<float> &Sums, std::vector<float> &Texels)
{
	auto const side{Place.map.side};
	rectangle result;
	if ((side <= 0) || (Place.map.texel <= 0.f))
	{
		return result;
	}
	auto const count{4 * static_cast<std::size_t>(side) * side};
	// the sums are left zero by the call before
	Sums.resize(count, 0.f);
	Texels.resize(count, 0.f);
	// the texels of each row any slice reaches
	std::vector<span> rows(static_cast<std::size_t>(side), span{side, 0});
	for (auto const &cloud : Clouds)
	{
		if (cloud.density <= 0.f)
		{
			continue;
		}
		splat item;
		item.u = static_cast<float>((cloud.centre.x - Place.corner.x) / Place.map.texel);
		item.v = static_cast<float>((cloud.centre.z - Place.corner.z) / Place.map.texel);
		item.radius = std::max(cloud.radius / Place.map.texel, LEAST_RADIUS);
		item.density = cloud.density;
		item.top = cloud.top;
		item.base = static_cast<float>(cloud.centre.y - Place.corner.y);
		span const columns{std::max(static_cast<int>(std::floor(item.u - item.radius)), 0), std::min(static_cast<int>(std::ceil(item.u + item.radius)), side)};
		auto const firstrow{std::max(static_cast<int>(std::floor(item.v - item.radius)), 0)};
		auto const lastrow{std::min(static_cast<int>(std::ceil(item.v + item.radius)), side)};
		if ((columns.first >= columns.last) || (firstrow >= lastrow))
		{
			continue;
		}
		for (auto row = firstrow; row < lastrow; ++row)
		{
			splat_row(item, row, columns, side, Sums);
			auto &reached{rows[static_cast<std::size_t>(row)]};
			reached.first = std::min(reached.first, columns.first);
			reached.last = std::max(reached.last, columns.last);
		}
		result.include(rectangle{columns.first, firstrow, columns.last, lastrow});
	}
	// the sums into what the fog reads, and back to zero for the next call
	for (auto row = result.y0; row < result.y1; ++row)
	{
		auto const &reached{rows[static_cast<std::size_t>(row)]};
		auto const first{4 * (static_cast<std::size_t>(row) * side + result.x0)};
		std::fill_n(Texels.begin() + static_cast<std::ptrdiff_t>(first), 4 * static_cast<std::size_t>(result.x1 - result.x0), 0.f);
		for (auto column = reached.first; column < reached.last; ++column)
		{
			auto const texel{4 * (static_cast<std::size_t>(row) * side + column)};
			auto const weight{Sums[texel]};
			if (weight > 1e-4f)
			{
				Texels[texel] = Sums[texel + 1] / weight * std::min(weight / FULL_WEIGHT, 1.f);
				Texels[texel + 1] = Sums[texel + 2] / weight;
				Texels[texel + 2] = Sums[texel + 3] / weight;
			}
			std::fill_n(Sums.begin() + static_cast<std::ptrdiff_t>(texel), 4, 0.f);
		}
	}
	return result;
}

void snow_wake_field::place(glm::dvec3 const &Camera)
{
	auto const texel{static_cast<double>(m_layout.texel)};
	auto const half{0.5 * texel * m_layout.side};
	// on whole texels, so the haze doesn't crawl over them as the map follows the camera
	m_place.corner = glm::dvec3{std::floor((Camera.x - half) / texel) * texel, std::floor(Camera.y), std::floor((Camera.z - half) / texel) * texel};
	m_place.map = m_layout;
	m_placed = true;
}

void snow_wake_field::clear()
{
	m_active = false;
	m_versioned = false;
}

void snow_wake_field::lay_out(int const Level)
{
	auto const wanted{layout_of(Level)};
	if ((wanted.side == m_layout.side) && (wanted.texel == m_layout.texel) && m_allocated)
	{
		return;
	}
	if (m_allocated)
	{
		gpu_release();
	}
	m_layout = wanted;
	m_allocated = (wanted.side > 0) && gpu_allocate(wanted.side);
	m_placed = false;
	m_versioned = false;
	m_active = false;
	m_held = rectangle{};
	m_drawn = 0;
}

bool snow_wake_field::strayed(glm::dvec3 const &Camera) const
{
	if (false == m_placed)
	{
		return true;
	}
	auto const texel{static_cast<double>(m_layout.texel)};
	auto const half{0.5 * texel * m_layout.side};
	auto const aside{std::max(std::abs(Camera.x - (m_place.corner.x + half)), std::abs(Camera.z - (m_place.corner.z + half)))};
	return (aside > DRIFT_TEXELS * texel) || (std::abs(Camera.y - m_place.corner.y) > DRIFT_HEIGHT);
}

void snow_wake_field::gather(snow_wake::haze const &Haze)
{
	m_clouds.clear();
	auto const reach{static_cast<double>(m_layout.texel) * m_layout.side};
	for (auto const &slice : Haze.slices())
	{
		auto const cloud{Haze.state(slice)};
		// nothing left of it, or wide enough to be left out for the ones beside it
		if ((cloud.density <= 0.f) || (cloud.thinned && ((slice.serial & 1U) != 0U)))
		{
			continue;
		}
		auto const x{cloud.centre.x - m_place.corner.x};
		auto const z{cloud.centre.z - m_place.corner.z};
		if ((std::min(x, z) < -cloud.radius) || (std::max(x, z) > reach + cloud.radius))
		{
			continue;
		}
		m_clouds.push_back(cloud);
	}
	m_drawn = m_clouds.size();
}

void snow_wake_field::give(rectangle const &Filled)
{
	// where the haze is, and where it was and is no more
	auto given{m_held};
	given.include(Filled);
	auto const width{given.x1 - given.x0};
	auto const height{given.y1 - given.y0};
	m_halves.assign(4 * static_cast<std::size_t>(width) * height, 0);
	auto const values{4 * static_cast<std::size_t>(Filled.x1 - Filled.x0)};
	for (auto row = Filled.y0; row < Filled.y1; ++row)
	{
		auto const *source{m_texels.data() + 4 * (static_cast<std::size_t>(row) * m_layout.side + Filled.x0)};
		auto *target{m_halves.data() + 4 * (static_cast<std::size_t>(row - given.y0) * width + (Filled.x0 - given.x0))};
		std::transform(source, source + values, target, half_of);
	}
	gpu_upload(given.x0, given.y0, width, height, m_halves.data());
	m_held = Filled;
	m_active = (false == Filled.empty());
}

void snow_wake_field::update(snow_wake::haze const &Haze, glm::dvec3 const &Camera, int const Level)
{
	lay_out(Level);
	if (false == m_allocated)
	{
		return;
	}
	auto const moved{strayed(Camera)};
	if ((false == moved) && m_versioned && (m_version == Haze.version()))
	{
		return;
	}
	m_version = Haze.version();
	m_versioned = true;
	if (moved)
	{
		// what the gpu holds lies elsewhere now: all of it is given anew
		place(Camera);
		if (m_active)
		{
			m_held = rectangle{0, 0, m_layout.side, m_layout.side};
		}
	}
	gather(Haze);
	if (m_clouds.empty() && m_held.empty())
	{
		m_active = false;
		return;
	}
	give(rasterize(m_clouds, m_place, m_sums, m_texels));
}

glm::vec4 snow_wake_field::origin(glm::dvec3 const &Camera) const
{
	if ((false == m_active) || (false == m_placed))
	{
		return glm::vec4{0.f};
	}
	auto const half{0.5 * static_cast<double>(m_layout.texel) * m_layout.side};
	return glm::vec4{static_cast<float>(m_place.corner.x + half - Camera.x), static_cast<float>(m_place.corner.z + half - Camera.z), static_cast<float>(m_place.corner.y - Camera.y), 1.f};
}

glm::vec4 snow_wake_field::params() const
{
	if ((false == m_active) || (m_layout.side <= 0))
	{
		return glm::vec4{0.f};
	}
	return glm::vec4{1.f / (m_layout.texel * static_cast<float>(m_layout.side)), static_cast<float>(m_layout.side), EDGE_SHARE, BILLOWS};
}

std::string snow_wake_field::info() const
{
	if (false == m_allocated)
	{
		return {};
	}
	return std::format("snow wake: {} slices in a map of {} x {} texels of {} m, {} x {} of it given to the gpu", m_drawn, m_layout.side, m_layout.side, m_layout.texel, m_held.x1 - m_held.x0,
	                   m_held.y1 - m_held.y0);
}

} // namespace gfx
