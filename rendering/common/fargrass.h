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
#include <cstdint>
#include <vector>
#include <glm/glm.hpp>

#include "rendering/grasskind.h"

namespace gfx
{

// the grass through the year, by the day of the year: x how dry it is, y how fresh (the green of spring), z how grown (share
// of the height). the turns follow the seasons of the textures (world_environment::compute_season(): winter till day 65,
// spring till 158, summer till 252, autumn till 341): dormant and dry in winter, greening up and growing through spring,
// fresh in May, drying out from August, the dry grass lying lower towards winter
glm::vec3 GrassSeason(int const Yearday);

// how far the grass is dormant at the time of the year Season (as GrassSeason()), 0..1: from the late autumn (it starts in
// October, whole by the middle of November) till the early spring (gone at the start of April). a share of the blades
// (grassLush) is a lush green then, the rest turns brown and muddy green, as grass_plant.glsl has them
float GrassDormancy(glm::vec3 const &Season);

// the dormant grass, as grass_plant.glsl has it (GRASS_LUSH, GRASS_LUSH_FRESH, GRASS_MUD, GRASS_SPRING): the share of the blades which
// are lush, how fresh their green is, what the colour of the rest is multiplied by, and what the green of spring multiplies the tips by
float constexpr grassLush{0.2f};
float constexpr grassLushFresh{0.6f};
inline glm::vec3 const grassMud{0.72f, 0.62f, 0.45f};
inline glm::vec3 const grassSpring{1.08f, 1.22f, 0.85f};

// gfx.grass.natural, as grass_natural.glsl has it: metres the sward is drawn whole up to, and what of the colour of its kind a leaf
// reflects (NATURAL_ALBEDO), with the shade of the sward seen from afar
float constexpr grassNaturalWhole{6.f};
float constexpr grassNaturalAlbedo{0.85f};
float constexpr grassNaturalShade{0.9f};
// the dead sward of the winter, as grass_natural.glsl has it (WINTER_LOW, WINTER_TALL, WINTER_BLEACH, WINTER_STRAW): metres a kind is
// no taller than to stay as a lawn does, and from which it's all straw; how much of its colour the straw lost and what's left of it
float constexpr grassWinterLow{0.12f};
float constexpr grassWinterTall{0.3f};
float constexpr grassWinterBleach{0.45f};
inline glm::vec3 const grassWinterStraw{1.16f, 1.12f, 1.f};

// the distances of the grass of a frame (as grass_field::frame_draw::lod: where it thins out, where it fades, where it ends) by
// gfx.grass.distance and gfx.grass.fadedistance
glm::vec4 GrassFrameLod(float const Distance, float const FadeDistance);

// the distances of a kind (as grass_field::frame_draw::lod: where it thins out, where it fades, where it ends) and how much wider
// its blades grow as fewer of them are drawn (the power of the share); the grass has those of the frame (Frame), a crop with a
// reach of its own thins out later and keeps the field covered. Crops: gfx.grass.crops
glm::vec4 GrassKindLod(gfx::grass_kind const &Kind, glm::vec4 const &Frame, float const Crops);

// a kind which is a crop: a plant, or a kind with a reach of its own
bool GrassKindIsCrop(gfx::grass_kind const &Kind);

// how far the kind is dormant, 0..1, when the grass is by Dormant (GrassDormancy()). the crops aren't, nor is a kind which hardly
// follows the seasons: the winter cereals of the palettes older than the crops are such blades, green all winter
float GrassKindDormancy(gfx::grass_kind const &Kind, float const Dormant);

// whether the blades of a kind are drawn: with gfx.grass.crops 0 the crops (a plant, or a kind with a reach of its own) aren't
bool GrassKindDrawn(gfx::grass_kind const &Kind, float const Crops);

// the colour of a field of the kind seen from afar (linear rgb), at the time of the year Season (as GrassSeason()): the tops of
// the blades over their roots, dried out and greened up as the blades of grass_plant.glsl are on average, the heads of a crop.
// Dormant: GrassDormancy(), 0 without gfx.grass.winter. Sward: a grass of gfx.grass.natural, whose tall kinds are straw in the winter
glm::vec3 FarGrassColour(gfx::grass_kind const &Kind, glm::vec3 const &Season, float const Dormant, bool const Sward = false);

// the share of the colour of a field of blades of grass seen from afar which gfx.grass.shade leaves: what a blade reflects of
// the colour of its kind and the shade of the sward at the height the field is seen at, as grass_plant.glsl has them
// (GRASS_SHADE_ALBEDO, GRASS_SHADE_LEAVES) for a sward painted fully
float GrassShade();

// the grass painted on a chunk of the heightmap terrain, for the ground beyond the reach of the blades (gfx.grass.far)
struct far_grass_paint
{
	int side{0}; // samples along a side; 0: no grass
	std::vector<std::uint8_t> density; // side x side, the densities of the kinds in rgba, rows of growing z
	std::array<gfx::grass_kind, 4> kinds{};
	std::array<bool, 4> used{}; // the kinds of the channels
};

// the paint of a chunk: Samples + 1 samples along a side, the densities planar per kind of the chunk (Kinds: indices into
// Palette, -1 unused), as gfx::grass_chunk has them. kept coarser where the paint is finer than a sample every 4 m, each
// density the average of the samples around it
far_grass_paint FarGrassPaint(int const Samples, std::uint8_t const *Density, std::array<int, 4> const &Kinds, std::vector<gfx::grass_kind> const &Palette);

// what the far grass of every chunk is drawn with in a frame
struct far_grass_frame
{
	glm::vec3 season{0.f}; // GrassSeason()
	float dormant{0.f}; // GrassDormancy(), 0 without gfx.grass.winter
	glm::vec4 lod{0.f}; // of the grass of the frame, as grass_field::frame_draw::lod
	float crops{1.f}; // gfx.grass.crops
	float density{1.f}; // gfx.grass.density
	bool light{false}; // gfx.grass.light: the grasses have more blades (grassLightDensity)
	bool shade{false}; // gfx.grass.shade: the blades of grass are shaded by the sward (GrassShade())
	bool natural{false}; // gfx.grass.natural: the ground is covered by the sward, and dark under it
	bool operator==(far_grass_frame const &) const = default;
};

// the table of the layers of a terrain chunk (mat_terrain.glsl) with the far grass of the chunk under it. Layers: the table of the
// layers, Columns wide and two rows high, as rgba; Width, Height: of the table given back, the same as the table of the layers
// when the paint has no grass. under the layers: a row of the colours of the kinds (FarGrassColour(), a: whether the kind is
// drawn), a row of the distances the ground takes them over at (x: where the blades start to fade, y: where they end, z: how
// thick they are against a kind of the default density, with gfx.grass.density; a: how deep the shade under it is, with gfx.grass.natural, below 0 for a crop) with the
// samples along a side in x of its fifth texel and 1 with gfx.grass.natural in y, and the side x side densities of the kinds, 0..1
std::vector<float> FarGrassTable(std::vector<float> const &Layers, int const Columns, far_grass_paint const &Paint, far_grass_frame const &Frame, int &Width, int &Height);

} // namespace gfx
