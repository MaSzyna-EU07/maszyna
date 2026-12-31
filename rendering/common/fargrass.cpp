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
#include <cmath>
#include <cstddef>
#include <utility>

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
// the densities kept along a side of a chunk, less one: about one every 4 m of a chunk of 250 m. the far grass is seen from where
// the blades end, 70 m and more away, and the table of a chunk stays small: 64 x 68 texels rather than 251 x 255 for a paint of a
// sample per metre
int constexpr far_grass_intervals{63};
// a kind which follows the seasons less than this stays green in winter
float constexpr follows_winter{0.5f};

// the samples of a paint of Samples intervals along a side the point Index of Intervals along it stands for: those nearer to it
// than to its neighbours
std::pair<int, int> far_grass_span(int const Index, int const Intervals, int const Samples)
{
	auto const step{static_cast<float>(Samples) / static_cast<float>(Intervals)};
	auto const centre{static_cast<float>(Index) * step};
	return {std::max(0, static_cast<int>(std::ceil(centre - step * 0.5f))), std::min(Samples, static_cast<int>(std::floor(centre + step * 0.5f)))};
}

// the average of a plane of Samples + 1 x Samples + 1 densities over the samples point (Column, Row) of Intervals stands for
std::uint8_t far_grass_average(std::uint8_t const *Plane, int const Samples, int const Intervals, int const Column, int const Row)
{
	auto const [first, last]{far_grass_span(Column, Intervals, Samples)};
	auto const [top, bottom]{far_grass_span(Row, Intervals, Samples)};
	auto sum{0};
	for (auto row{top}; row <= bottom; ++row)
		for (auto column{first}; column <= last; ++column)
			sum += Plane[static_cast<std::size_t>(row) * static_cast<std::size_t>(Samples + 1) + static_cast<std::size_t>(column)];
	auto const count{(last - first + 1) * (bottom - top + 1)};
	return static_cast<std::uint8_t>((sum + count / 2) / count);
}

// how deep the shade under a sward of the kind is with gfx.grass.natural: none under a lawn, whole under a meadow; below 0 for a crop,
// which is no part of the sward. 0 without the setting
float shadeDepth(grass_kind const &Kind, bool const Natural)
{
	if (false == Natural)
		return 0.f;
	return GrassKindIsCrop(Kind) ? -1.f : std::clamp((Kind.height - 0.05f) / 0.2f, 0.f, 1.f);
}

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

float GrassDormancy(glm::vec3 const &Season)
{
	auto const t{std::clamp((Season.x - 0.5f) / 0.15f, 0.f, 1.f)};
	return t * t * (3.f - 2.f * t);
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

float GrassKindDormancy(gfx::grass_kind const &Kind, float const Dormant)
{
	return (GrassKindIsCrop(Kind) || Kind.seasonal < follows_winter) ? 0.f : Dormant * Kind.seasonal;
}

bool GrassKindDrawn(gfx::grass_kind const &Kind, float const Crops)
{
	return Crops > 0.f || false == GrassKindIsCrop(Kind);
}

float GrassShade()
{
	float constexpr albedo{0.6f};
	float constexpr leaves{3.5f};
	return albedo * std::exp(-0.3f * leaves * (1.f - far_tops));
}

namespace
{

// how far a kind of the sward (gfx.grass.natural) is the straw of the winter, 0..1: the tall kinds which are dormant
float swardWinter(gfx::grass_kind const &Kind, float const Dormant)
{
	if (GrassKindDormancy(Kind, Dormant) <= 0.f)
		return 0.f;
	auto const tall{std::clamp((Kind.height - grassWinterLow) / (grassWinterTall - grassWinterLow), 0.f, 1.f)};
	return std::clamp(Dormant, 0.f, 1.f) * tall * tall * (3.f - 2.f * tall);
}

// the straw of a kind seen from afar, as the dead blades of natural_plant() on average: the lush ones are short, under it
glm::vec3 swardStraw(gfx::grass_kind const &Kind)
{
	// the patches of it which are rusty, darker or wet (natural_plant()), on average
	glm::vec3 const weathered{0.85f, 0.78f, 0.68f};
	auto const top{glm::mix(Kind.dry, glm::vec3{glm::dot(Kind.dry, glm::vec3{0.3f, 0.6f, 0.1f})} * grassWinterStraw, grassWinterBleach)};
	return glm::mix(top * 0.7f, top, far_tops) * weathered;
}

} // namespace

glm::vec3 FarGrassColour(gfx::grass_kind const &Kind, glm::vec3 const &Season, float const Dormant, bool const Sward)
{
	// as the blades of grass_plant.glsl on average, which dry out at 0.6 to 1.4 times the dryness of the season
	auto const dry{std::clamp(Season.x * Kind.seasonal, 0.f, 1.f)};
	auto const bottom{glm::mix(Kind.base, Kind.dry * 0.45f, dry)};
	auto const fresh{glm::mix(glm::vec3{1.f}, grassSpring, Season.y * Kind.seasonal * (1.f - dry))};
	auto const top{glm::mix(Kind.tip, Kind.dry, dry) * fresh};
	auto field{glm::mix(bottom, top, far_tops)};
	if (auto const dormant{GrassKindDormancy(Kind, Dormant)}; dormant > 0.f)
	{
		// the lush blades and the muddy ones, by their shares
		auto const lush{glm::mix(Kind.base, Kind.tip * glm::mix(glm::vec3{1.f}, grassSpring, grassLushFresh), far_tops)};
		field = glm::mix(field, glm::mix(field * grassMud, lush, grassLush), dormant);
	}
	if (Sward)
		field = glm::mix(field, swardStraw(Kind), swardWinter(Kind, Dormant));
	return (Kind.archetype != 0 ? glm::mix(field, Kind.head, far_heads) : field);
}

far_grass_paint FarGrassPaint(int const Samples, std::uint8_t const *Density, std::array<int, 4> const &Kinds, std::vector<gfx::grass_kind> const &Palette)
{
	far_grass_paint paint;
	if (Samples < 1 || Density == nullptr)
		return paint;
	auto const intervals{std::min(Samples, far_grass_intervals)};
	paint.side = intervals + 1;
	auto const plane{static_cast<std::size_t>(Samples + 1) * static_cast<std::size_t>(Samples + 1)};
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
		for (auto row{0}; row < paint.side; ++row)
			for (auto column{0}; column < paint.side; ++column)
				paint.density[(static_cast<std::size_t>(row) * paint.side + column) * 4 + kind] = far_grass_average(Density + kind * plane, Samples, intervals, column, row);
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
	std::vector table(width * static_cast<std::size_t>(Height) * 4, 0.f);
	auto const texel = [&table, width](std::size_t const Column, std::size_t const Row) { return table.begin() + static_cast<std::ptrdiff_t>((Row * width + Column) * 4); };
	auto const columns{static_cast<std::size_t>(Columns)};
	for (std::size_t row = 0; row < 2; ++row)
		std::ranges::copy(Layers.begin() + static_cast<std::ptrdiff_t>(row * columns * 4), Layers.begin() + static_cast<std::ptrdiff_t>((row + 1) * columns * 4), texel(0, row));
	for (std::size_t kind = 0; kind < Paint.kinds.size(); ++kind)
	{
		if (false == Paint.used[kind] || false == GrassKindDrawn(Paint.kinds[kind], Frame.crops))
			continue;
		// the blades of grass lit as the ground under them are darker with gfx.grass.shade, the crops and the blades of
		// gfx.grass.light are as they were
		auto const shaded{Frame.shade && false == Frame.light && Paint.kinds[kind].archetype == 0};
		auto const sward{Frame.natural && false == GrassKindIsCrop(Paint.kinds[kind])};
		auto tone{shaded ? GrassShade() : 1.f};
		if (sward)
			tone = grassNaturalAlbedo * grassNaturalShade;
		auto const colour{FarGrassColour(Paint.kinds[kind], Frame.season, Frame.dormant, sward) * tone};
		auto const lod{GrassKindLod(Paint.kinds[kind], Frame.lod, Frame.crops)};
		std::ranges::copy(std::array{colour.r, colour.g, colour.b, 1.f}, texel(kind, 2));
		// the blades of a sparse kind, or fewer of them drawn (gfx.grass.density), hide less of the ground: the cover was fitted to
		// those of a kind of the default density; gfx.grass.light draws more blades of the grasses
		auto const light{(Frame.light && false == GrassKindIsCrop(Paint.kinds[kind])) ? grassLightDensity : 1.f};
		auto const thickness{std::max(0.f, Paint.kinds[kind].density * Frame.density * light / gfx::grass_kind{}.density)};
		std::ranges::copy(std::array{lod.y, lod.z, thickness, shadeDepth(Paint.kinds[kind], Frame.natural)}, texel(kind, 3));
	}
	std::ranges::copy(std::array{static_cast<float>(Paint.side), Frame.natural ? 1.f : 0.f}, texel(4, 3));
	auto const side{static_cast<std::size_t>(Paint.side)};
	for (std::size_t row = 0; row < side; ++row)
		for (std::size_t column = 0; column < side; ++column)
			for (std::size_t channel = 0; channel < 4; ++channel)
				*(texel(column, far_grass_rows + row) + static_cast<std::ptrdiff_t>(channel)) = Paint.density[(row * side + column) * 4 + channel] / 255.f;
	return table;
}

} // namespace gfx
