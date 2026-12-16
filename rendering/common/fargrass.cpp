/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "rendering/common/fargrass.h"

#include <algorithm>
#include <cstddef>

namespace gfx
{

namespace
{

// rows of the table above the densities: the layers (two), the colours of the kinds, their distances
int constexpr far_grass_rows{4};
// the share of the colour of a field seen from afar the tops of the blades make, against their roots
float constexpr far_tops{0.7f};
// the share of a field of a crop its heads cover, seen from afar
float constexpr far_heads{0.35f};

} // namespace

glm::vec3 GrassSeason(int const Yearday)
{
	struct point
	{
		float day;
		glm::vec3 value;
	};
	static std::array<point, 11> const year{{{1.f, {0.80f, 0.f, 0.55f}},    {65.f, {0.80f, 0.f, 0.55f}},   {100.f, {0.45f, 0.3f, 0.70f}}, {135.f, {0.05f, 1.f, 0.90f}},
	                                         {170.f, {0.f, 0.4f, 1.f}},     {200.f, {0.10f, 0.f, 1.f}},    {240.f, {0.35f, 0.f, 1.f}},    {280.f, {0.50f, 0.f, 0.95f}},
	                                         {320.f, {0.65f, 0.f, 0.80f}},  {341.f, {0.80f, 0.f, 0.60f}},  {367.f, {0.80f, 0.f, 0.55f}}}};
	auto const day{std::clamp(static_cast<float>(Yearday), 1.f, 366.f)};
	for (std::size_t i = 1; i < std::size(year); ++i)
		if (day <= year[i].day)
		{
			auto const t{(day - year[i - 1].day) / (year[i].day - year[i - 1].day)};
			return glm::mix(year[i - 1].value, year[i].value, t * t * (3.f - 2.f * t));
		}
	return year[std::size(year) - 1].value;
}

glm::vec4 GrassFrameLod(float const Distance, float const FadeDistance)
{
	// whole up to the distance, thinning out to the fading distance
	auto const fade{std::max(5.f, Distance)};
	auto const reach{std::max(fade + 1.f, FadeDistance)};
	auto const thinning{std::max(3.f, fade * 0.2f)};
	return glm::vec4{thinning, fade, reach, 0.f};
}

glm::vec4 GrassKindLod(gfx::grass_kind const &Kind, glm::vec4 const &Frame, float const Crops)
{
	auto const reach{Kind.reach * std::max(0.f, Crops)};
	if (reach <= 0.f)
		return glm::vec4{Frame.x, Frame.y, Frame.z, 0.5f};
	auto const end{std::max(reach, 10.f)};
	return glm::vec4{std::max(3.f, end * 0.27f), end - std::max(15.f, end * 0.1f), end, 0.9f};
}

bool GrassKindIsCrop(gfx::grass_kind const &Kind)
{
	return Kind.archetype != 0 || Kind.reach > 0.f;
}

bool GrassKindDrawn(gfx::grass_kind const &Kind, float const Crops)
{
	return Crops > 0.f || false == GrassKindIsCrop(Kind);
}

glm::vec3 FarGrassColour(gfx::grass_kind const &Kind, glm::vec3 const &Season)
{
	// as the blades of grass_plant.glsl on average, which dry out at 0.6 to 1.4 times the dryness of the season
	auto const dry{std::clamp(Season.x * Kind.seasonal, 0.f, 1.f)};
	auto const bottom{glm::mix(Kind.base, Kind.dry * 0.45f, dry)};
	auto const fresh{glm::mix(glm::vec3{1.f}, glm::vec3{1.08f, 1.22f, 0.85f}, Season.y * Kind.seasonal * (1.f - dry))};
	auto const top{glm::mix(Kind.tip, Kind.dry, dry) * fresh};
	auto const field{glm::mix(bottom, top, far_tops)};
	return (Kind.archetype != 0 ? glm::mix(field, Kind.head, far_heads) : field);
}

far_grass_paint FarGrassPaint(int const Samples, std::uint8_t const *Density, std::array<int, 4> const &Kinds, std::vector<gfx::grass_kind> const &Palette)
{
	far_grass_paint paint;
	if (Samples < 1 || Density == nullptr)
		return paint;
	paint.side = Samples + 1;
	auto const samples{static_cast<std::size_t>(paint.side) * paint.side};
	paint.density.assign(samples * 4, 0);
	for (std::size_t kind = 0; kind < Kinds.size(); ++kind)
	{
		if (Kinds[kind] < 0)
			break;
		auto const index{static_cast<std::size_t>(Kinds[kind])};
		if (index >= Palette.size())
			continue;
		paint.kinds[kind] = Palette[index];
		paint.used[kind] = true;
		for (std::size_t i = 0; i < samples; ++i)
			paint.density[i * 4 + kind] = Density[kind * samples + i];
	}
	return paint;
}

std::vector<float> FarGrassTable(std::vector<float> const &Layers, int const Columns, far_grass_paint const &Paint, far_grass_frame const &Frame, int &Width, int &Height)
{
	if (Paint.side < 2 || Paint.density.size() != static_cast<std::size_t>(Paint.side) * Paint.side * 4)
	{
		Width = Columns;
		Height = 2;
		return Layers;
	}
	Width = std::max(Columns, Paint.side);
	Height = far_grass_rows + Paint.side;
	auto const width{static_cast<std::size_t>(Width)};
	std::vector<float> table(width * static_cast<std::size_t>(Height) * 4, 0.f);
	auto const texel = [&table, width](std::size_t const Column, std::size_t const Row) { return table.begin() + static_cast<std::ptrdiff_t>((Row * width + Column) * 4); };
	auto const columns{static_cast<std::size_t>(Columns)};
	for (std::size_t row = 0; row < 2; ++row)
		std::ranges::copy(Layers.begin() + static_cast<std::ptrdiff_t>(row * columns * 4), Layers.begin() + static_cast<std::ptrdiff_t>((row + 1) * columns * 4), texel(0, row));
	for (std::size_t kind = 0; kind < Paint.kinds.size(); ++kind)
	{
		if (false == Paint.used[kind] || false == GrassKindDrawn(Paint.kinds[kind], Frame.crops))
			continue;
		auto const colour{FarGrassColour(Paint.kinds[kind], Frame.season)};
		auto const lod{GrassKindLod(Paint.kinds[kind], Frame.lod, Frame.crops)};
		std::ranges::copy(std::array{colour.r, colour.g, colour.b, 1.f}, texel(kind, 2));
		std::ranges::copy(std::array{lod.y, lod.z}, texel(kind, 3));
	}
	*texel(4, 3) = static_cast<float>(Paint.side);
	auto const side{static_cast<std::size_t>(Paint.side)};
	for (std::size_t row = 0; row < side; ++row)
		for (std::size_t column = 0; column < side; ++column)
			for (std::size_t channel = 0; channel < 4; ++channel)
				*(texel(column, far_grass_rows + row) + static_cast<std::ptrdiff_t>(channel)) = Paint.density[(row * side + column) * 4 + channel] / 255.f;
	return table;
}

} // namespace gfx
