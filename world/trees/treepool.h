/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

// the pool of the trees of TreeGenX: a tree of a scenery isn't a tree of its own but one of a few variants of its species, of its
// class of height and its form, scaled to its own height and width and turned. the name of a variant says all it is
// (dab_szypulkowy_h14_o_v2: the oak 14 m tall grown in the open, the second of its kind), so a scenery naming it as a model
// "treegenx/dab_szypulkowy_h14_o_v2" needs nothing else: the game makes the model of the variant the first time it's asked for,
// for the time of the year of the scenery, and keeps it. engine-free

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include "world/trees/treeexport.h"

namespace trees
{

// the folder of the models of the pool among the models of the game, as the sceneries name them
inline constexpr std::string_view pool_folder{"treegenx/"};
// raised with every change to what the generator makes: the models made before are then made again, in a folder of their own
inline constexpr int generator_version{17};

struct pool_settings
{
	int variants{3}; // of each species, height and form
	float step{0.3f}; // the classes of height: each this much taller than the one before (0.3: 2, 3, 3, 4, 6, 7 ... 37 m)
	float share{0.4f}; // of the leaves of the full tree: thousands of trees in a scenery carry fewer, larger leaves
};

// whether the model of the file (as the model manager names it: models/treegenx/summer_40/dab_szypulkowy_h14_o_v2, or as a scenery
// does: treegenx/...) is a tree the generator made. such a model, and no other, sways in the wind (gl::model_ubs::swaying,
// tree_sway.glsl)
bool is_tree_model(std::string_view Filename);
// a submodel of a model drawn from both sides, its faces not culled: the leaves of a tree of TreeGenX (seen_from_both_sides()).
// every submodel of any other model is culled as it always was. Filename: of the model, as is_tree_model() takes it
bool two_sided_submodel(std::string_view Filename, std::string_view Submodel);
// a texture of the leaves of a tree of TreeGenX (<species>_leaves<shade> in its folder), with or without the extension: the
// material made for it lets the sun through (treegenx.translucency, mat_leaves.frag). no texture of any other model is
bool translucent_leaves(std::string_view Texture);

// a variant of the pool
struct variant
{
	std::string species;
	int height{0}; // metres, the height of its class
	form grown{form::open};
	int index{0}; // 1..variants

	// dab_szypulkowy_h14_o_v2
	std::string name() const;
	// treegenx/dab_szypulkowy_h14_o_v2: as a scenery names the model
	std::string model() const;
};

// a variant of its name (with or without the folder and the extension); nothing for a name of anything else
std::optional<variant> parse_variant(std::string_view Name);

// the height of the class a tree falls in: the classes go up by the step from 2 m
int class_height(float Height, pool_settings const &Settings);

// one tree of a scenery: the variant it's drawn with and how it's scaled and turned
struct placement
{
	variant model;
	glm::vec3 scale{1.f}; // x, y (up), z of the model
	float yaw{0.f}; // degrees
};

// Seed: of the tree, its place in the scenery folded into a number; the same tree gets the same variant, turn and width
placement place(std::string_view Species, float Height, form Grown, std::uint32_t Seed, pool_settings const &Settings);

// the tree the variant is grown from
instance instance_of(variant const &Variant);

// the time of the year of a day of it (1..366)
season season_of(int YearDay);
// spring, summer, autumn, winter: as the folders of the made models are named
std::string_view season_name(season Season);

// what the models of the variants are made as: for a time of the year, with a share of the leaves of a full tree, and with
// treegenx.detail the trees near by in more detail (build_mesh())
struct MadeAs
{
	season time{season::summer};
	float share{1.f};
	bool detailed{false};
};

// the models of the variants made for a time of the year and a share of the leaves: treegenx/summer_40_g2/; those made in more
// detail in a folder of their own beside them, treegenx/summer_40_g2d/, so the models made without it stay as they are
std::string made_folder(season Season, float Share, bool detailed = false);

// how far each level of detail of a model of the pool is drawn, metres: the levels change as the leaves of a tree get smaller on
// the screen, one by one till a leaf is a few pixels, clumps beyond, the far one as far as a tree can be told from the others; a
// scenery's own range of the node limits it more. the one place they're set: the models are written with them, and whoever
// picks a level of a model by a distance (the sky occlusion) asks here
inline constexpr std::array<float, levels> pool_distances{300.f, 700.f, 1500.f, 3000.f};
// a distance a level is drawn at, the middle of its range
constexpr float level_distance(int const Level)
{
	auto const level{static_cast<std::size_t>(std::clamp(Level, 0, levels - 1))};
	return 0.5f * ((level == 0 ? 0.f : pool_distances[level - 1]) + pool_distances[level]);
}
// the height of a tree which keeps the distances of the pool, metres
inline constexpr float lod_reference_height{20.f};
// how far each level of detail of a variant of Height metres is drawn. a smaller tree is as small on the screen nearer by, so its
// nearest two levels, which carry nearly all the triangles, end the nearer (no nearer than a quarter of the pool's); a tree of
// lod_reference_height and taller keeps the pool's. the far two are the pool's, so the sky occlusion finds its level at
// level_distance() whatever the height
constexpr std::array<float, levels> variant_distances(int const Height)
{
	auto const scale{std::clamp(static_cast<float>(Height) / lod_reference_height, 0.25f, 1.f)};
	auto result{pool_distances};
	result[0] *= scale;
	result[1] *= scale;
	return result;
}
// a distance a level of detail of a made model ends at, with the levels drawn Range (0..1, treegenx.lodrange) as far as the model was
// written with: 1 as it was written. where the farthest level ends stays, so no tree goes sooner, and so does whatever ends within Near
// (the leaves drawn near by in their outline)
constexpr float ranged_distance(float const Distance, float const Range, float const Near)
{
	if ((Distance <= Near) || (Distance >= pool_distances.back()))
		return Distance;
	return std::max(Near, Distance * Range);
}
// the square of the distance the shadows of a tree pick its levels of detail by (treegenx.shadowlod): no nearer than the end of
// its nearest level (NearestEnd, squared), so near by the shadow is cast by its second level, of far fewer and larger leaves, and
// further off by the level drawn there. SquareDistance: of the tree, squared, as its levels are picked by in the colour pass
constexpr float shadow_square_distance(float const SquareDistance, float const NearestEnd)
{
	return std::max(SquareDistance, NearestEnd);
}
// the crossfade of the levels of detail of a tree (treegenx.lodfade): over the last lod_fade_width of the distance to a bound
// between two levels the level ending there is dithered out while the level starting there is dithered in, each pixel shown by
// exactly one of them (lod_fade.glsl), so the level changes with no jump. the shadows switch at the bound, as before
inline constexpr float lod_fade_width{0.1f};
// how far a tree is through the fade before Bound: 0 short of it, rising to 1 at the bound, 0 past it. SquareDistance and Bound
// squared, as the levels are picked by
inline float lod_fade(float const SquareDistance, float const Bound)
{
	auto const distance{std::sqrt(SquareDistance)};
	auto const bound{std::sqrt(Bound)};
	auto const start{bound * (1.f - lod_fade_width)};
	if ((distance <= start) || (distance >= bound))
		return 0.f;
	return (distance - start) / (bound * lod_fade_width);
}
// the level a tree shades the sky with (rendering/common/skyocclusion.cpp): its crown as full as the nearest, of a thousand
// triangles and not of tens of thousands, which a wood over a tile would make millions of to gather on the main thread
inline constexpr int occlusion_level{2};

// the variant grown and written as a text model, the levels of detail drawn up to their distances. returns: false with Error set
// for a species unknown (Profiles: a folder of profiles of species tried first, before those the game knows) and for a model which
// can't be written. Warnings: what the profile of the species was read with (species_named())
bool write_variant(variant const &Variant, MadeAs const &madeAs, std::string_view Profiles, std::filesystem::path const &Path, std::string &Error, std::vector<std::string> *Warnings = nullptr);

// the profile of a species: from the folder of profiles if it's there, else one the game knows. Warnings: the lines of the file
// left out and the numbers brought into their bounds (parse_species()), and a file which is no profile at all, the species then
// being the one the game knows
std::optional<species> species_named(std::string_view Id, std::string_view Profiles, std::vector<std::string> *Warnings = nullptr);

} // namespace trees
