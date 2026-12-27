/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <cstdint>
#include <filesystem>
#include <string>
#include <string_view>
#include <vector>

#include <glm/glm.hpp>

// the reach of the cells of the catenary of a scenario (docs/world-format-eu07.md, section 13, "The reach of the cells of the catenary"):
// the middle and the radius of the area of each cell with an end of a traction piece in it, as the load of the text has them when it joins
// the catenary (traction_table::InitTraction()). The search for the partner of the end of a section looks only in the cells whose area
// reaches the end (scene::basic_region::find_traction()), and the area grows with every model and shape put in the cell, so a load which
// leaves the models of the surroundings to the streaming would join the catenary otherwise. The load which makes the packages writes the
// file beside the index of the scenario, a load which streams reads it and makes the cells reach as far before it joins the catenary.
// A file of its own, beside the index, so that a build which doesn't know it reads the packages and the index as before
namespace traction_reach {

// the version of the layout of the fields; a reader refuses a newer one
constexpr std::uint32_t layoutVersion{1};
// no cell reaches farther: a radius above it is refused. a load of the text has cells reach thousands of kilometres (baltyk_km: up to
// 2957 km, from what its cells hold), so the bound is far beyond any body a world is placed on, not the size of a scenery
constexpr float largestRadius{1e8f};

struct Cell {
	glm::dvec3 centre{0.0};
	float radius{0.f};
	bool operator==(Cell const &) const = default;
};

// whether a load could have written the cell: every number finite, the radius from 0 to largestRadius, and no coordinate of the middle
// farther than largestRadius from the zero (so that the middle in centimetres fits a long long)
bool Sane(Cell const &cell);

// the file of the scenario: source/<scenario without .scn>.reach.eu07 in the folder of the sceneries; the one of <scenario> for the copy
// a launcher starts ($<scenario>)
std::string FileName(std::string_view sceneryFolder, std::string_view scenario);
// the cells in the binary form, and back. Decode() refuses a file of another kind, of a newer layout, with broken fields, or with a
// value no load writes (a number not finite, a radius negative or larger than a cell gets): the empty string on success, the reason otherwise
std::string Bytes(std::vector<Cell> const &cells);
std::string Decode(std::string_view bytes, std::vector<Cell> &result);
// the file written and read; the empty string on success, the reason otherwise
std::string Write(std::filesystem::path const &path, std::vector<Cell> const &cells);
std::string Read(std::filesystem::path const &path, std::vector<Cell> &result);

} // namespace traction_reach
