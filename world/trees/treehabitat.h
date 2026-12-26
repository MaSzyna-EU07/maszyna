/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

// the species of a tree of the data (GUGiK gives only where it stands and how tall it is): from what grows there by the forest
// data (BDOT10k: a forest, a thicket, coniferous or broadleaved; the Forest Data Bank: the dominant species and the habitat of the
// stand) and from where it stands (by water, by the tracks, by a road, in the open), through mixes of species, one for each kind
// of place, which the editor lets be changed. engine-free

#include <array>
#include <cstdint>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace trees
{

enum class leaf_kind
{
	unknown,
	conifer,
	broadleaf,
	mixed,
};

enum class cover
{
	none, // no forest data there
	forest,
	young, // a young forest
	trees, // trees outside a forest: rows, groups, parks
	bushes,
};

// what the forest data say of a place
struct forest_record
{
	cover kind{cover::none};
	leaf_kind leaves{leaf_kind::unknown};
	std::string species; // the dominant species, as a species of the generator; empty if not known
	std::string habitat; // the code of the habitat of the stand (BMśw, Ol...), empty if not known
};

// what the answers of the services (GetFeatureInfo of BDOT10k and of the Forest Data Bank, as text or html, one after the other)
// say of the place: read by their words, as the names of the fields aren't known for sure
forest_record read_forest_answer(std::string_view Answer);
// the species of the generator for a code of the Forest Data Bank (SO, ŚW, DB...), empty for one unknown
std::string species_of_code(std::string_view Code);

// the kinds of place, each with its mix of species
enum class setting
{
	forest_conifer,
	forest_broadleaf,
	forest_mixed,
	forest_wet, // alder carr, riverside forest
	thicket, // trees outside a forest, bushes
	waterside,
	trackside,
	roadside,
	open,
};
inline constexpr std::size_t settings_count{9};
std::string_view setting_name(setting Setting); // forest_conifer...
std::optional<setting> setting_of_name(std::string_view Name);

// where a tree stands
struct context
{
	forest_record forest;
	float water{1e9f}; // metres to the nearest water
	float track{1e9f}; // to the axis of the nearest rail track
	float road{1e9f}; // to the edge of the nearest road
	float height{10.f}; // of the tree
};

// how near counts as by the water, the tracks, a road
struct nearness
{
	float water{25.f};
	float track{30.f};
	float road{15.f};
};

setting setting_of(context const &Place, nearness const &Near);

struct mix_entry
{
	std::string species;
	float weight{1.f};
	float lowest{0.f}; // metres: the species is chosen for the trees of this height only
	float tallest{100.f};
};

struct mixes
{
	std::array<std::vector<mix_entry>, settings_count> entries;
	nearness reach;
	float dominant{0.65f}; // how often the dominant species of the stand is chosen, where it's known

	std::vector<mix_entry> &of(setting Setting)
	{
		return entries[static_cast<std::size_t>(Setting)];
	}
	std::vector<mix_entry> const &of(setting Setting) const
	{
		return entries[static_cast<std::size_t>(Setting)];
	}

	// what the editor starts with
	static mixes defaults();
	// as a text file: "mix forest_conifer", then lines "species weight [lowest tallest]"; "near water track road"; "dominant 0.65"
	std::string write() const;
	static std::optional<mixes> read(std::string_view Text, std::string &Error);
};

// the species of a tree. Seed: of the tree, so it keeps its species; returns an empty text if no species fits
std::string choose(context const &Place, mixes const &Mixes, std::uint32_t Seed);
// the species of a tree of a given height from the mix of a kind of place (the brush)
std::string choose_from(setting Setting, mixes const &Mixes, float Height, std::uint32_t Seed);

} // namespace trees
