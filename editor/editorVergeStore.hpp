/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

// The green strips laid along the lines: what each of them is made of, kept beside the terrain (terrain/<name>/verge.yaml, with the
// memory of the ground of editorVergeMemory in verge.mem), and the recipes the strips are laid by. Nothing here knows of the editor

#include <array>
#include <cstdint>
#include <filesystem>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include <glm/glm.hpp>

#include "editor/editorVerge.hpp"
#include "editor/editorVergeMemory.hpp"

// what one zone of a green strip puts on the ground
struct VergeCover
{
	enum class Grass
	{
		left, // as it grows
		away,
		grown
	};
	// the models planted: those of a set, as the tools of the editor name one (model_set_ref)
	struct Models
	{
		int source{0}; // 0 none, 1 a user set, 2 a group of the node bank
		int set{-1};
		std::string group; // the name of the group of the node bank: its number changes with the bank
		float scaleLeast{0.8f};
		float scaleMost{1.2f};
		bool operator==(Models const &) const = default;
	};
	verge::Zone shape;
	std::string material; // empty: the ground keeps the texture it has
	Grass grass{Grass::left};
	std::string grassKind; // its name in the grass palette or among the presets
	double fullness{1.0}; // of the grass, 0 to 1
	Models models;
	bool Plants() const { return shape.density > 0.0 && models.source != 0; }
	bool operator==(VergeCover const &) const = default;
};

// how far the models planted keep off
struct VergeRoom
{
	double rails{6.0}; // m from the outermost rail
	double roads{3.0}; // m from the edge of a road
	bool signals{true}; // the signals stay in sight of the trains
	bool operator==(VergeRoom const &) const = default;
};

struct VergeRecipe
{
	std::string name;
	std::vector<VergeCover> covers;
	VergeRoom room;
	bool operator==(VergeRecipe const &) const = default;
};

// a strip laid. Its line is found again by the places, as the tracks have no names to go by which stay
struct VergeStrip
{
	std::string id;
	std::string label;
	glm::dvec2 at{0.0}; // x, z on the axis of the line, by which it's found: another track may run closer to the ends or to the middle
	glm::dvec2 from{0.0}; // the ends, on the axis
	glm::dvec2 to{0.0};
	std::array<bool, 2> sides{true, true}; // right and left, looking from the one to the other
	double across{40.0};
	std::uint32_t seed{0};
	std::vector<VergeCover> covers;
	VergeRoom room;
	std::vector<std::string> plants; // the areas of models (fill_store) of the zones, empty for a zone without
	std::shared_ptr<verge::Memory const> memory; // of the ground; none when it isn't known
	std::size_t lost{0}; // chunks it isn't known of any more
};

// the strips of a scenery; a changed one is a new book, so the history keeps the old one as it was
struct VergeBook
{
	std::vector<VergeStrip> strips;

	VergeStrip const *Find(std::string_view id) const;
	std::string NextId() const;
	// replaces the strip of the same id, or adds it
	void Put(VergeStrip strip);
	void Remove(std::string_view id);
	// what the other strips remember of the chunk
	std::vector<verge::ChunkMemory const *> OthersOn(std::string_view id, heightmap::chunk_key const &key) const;
	// the strips laid over the one of the id remember the ground from before it, where it was taken back (verge::HandDown)
	void HandDown(std::string_view id, verge::Memory const &gone, verge::Memory const &still);
};

namespace verge
{

std::string WriteStrips(VergeBook const &book);
// none for a text which isn't one
std::optional<VergeBook> ReadStrips(std::string const &text);
// a recipe in one line
std::string WriteRecipe(VergeRecipe const &recipe);
std::optional<VergeRecipe> ReadRecipe(std::string const &text);

// the files in the folder of the terrain. Written under other names and renamed, so a write broken off leaves the old ones whole;
// with no strips they're removed. aside: the ones there couldn't be read whole and are kept under other names. returns the error, if
// there was one
std::optional<std::string> SaveBook(std::filesystem::path const &folder, VergeBook const &book, Palette const &palette, bool aside = false);
// trouble: what was wrong with a file which is there and can't be read
VergeBook LoadBook(std::filesystem::path const &folder, Palette const &palette, std::string &trouble);

} // namespace verge
