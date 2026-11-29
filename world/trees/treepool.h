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

#include <cstdint>
#include <optional>
#include <string>
#include <string_view>

#include "world/trees/treeexport.h"

namespace trees
{

// the folder of the models of the pool among the models of the game, as the sceneries name them
inline constexpr std::string_view pool_folder{"treegenx/"};
// raised with every change to what the generator makes: the models made before are then made again, in a folder of their own
inline constexpr int generator_version{13};

struct pool_settings
{
	int variants{3}; // of each species, height and form
	float step{0.3f}; // the classes of height: each this much taller than the one before (0.3: 2, 3, 3, 4, 6, 7 ... 37 m)
	float share{0.4f}; // of the leaves of the full tree: thousands of trees in a scenery carry fewer, larger leaves
};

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

// the models of the variants made for a time of the year and a share of the leaves: treegenx/summer_40_g2/
std::string made_folder(season Season, float Share);

// the variant grown and written as a text model, the levels of detail drawn up to their distances. returns: false with Error set
// for a species unknown (Profiles: a folder of profiles of species tried first, before those the game knows)
bool write_variant(variant const &Variant, season Season, float Share, std::string_view Profiles, std::string const &Path, std::string &Error);

// the profile of a species: from the folder of profiles if it's there, else one the game knows
std::optional<species> species_named(std::string_view Id, std::string_view Profiles);

} // namespace trees
