/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "world/tractionreach.h"

#include "utilities/utilities.h"
#include "world/worldsourcebinary.h"

#include <algorithm>
#include <cmath>
#include <format>
#include <fstream>
#include <iterator>
#include <system_error>

namespace traction_reach {

namespace {

inline constexpr std::uint32_t reach_type{world_cache::four_cc('E', 'S', 'T', 'R')};
// the file of the planet, with the placement ahead of the count of the cells
inline constexpr std::uint32_t planet_reach_type{world_cache::four_cc('E', 'S', 'P', 'R')};
// the bytes of a cell in the fields: its middle as three float64 and its radius as a float32
constexpr std::size_t cellBytes{3 * 8 + 4};

} // namespace

bool Sane(Cell const &cell) {
	auto const bounded{[](double const coordinate) { return std::isfinite(coordinate) && std::abs(coordinate) <= largestRadius; }};
	return bounded(cell.centre.x) && bounded(cell.centre.y) && bounded(cell.centre.z) && std::isfinite(cell.radius) && cell.radius >= 0.f && cell.radius <= largestRadius;
}

std::string FileName(std::string_view const sceneryFolder, std::string_view scenario, bool const planet) {
	if (scenario.ends_with(".scn"))
		scenario.remove_suffix(4);
	// a launcher starts its own copy of a scenario, with '$' ahead of the name: the maps are the same, so is the file made with them
	auto const name{scenario.find_last_of("/\\") + 1};
	auto const plain{std::min(scenario.find_first_not_of('$', name), scenario.size())};
	return std::format("{}source/{}{}.reach{}.eu07", sceneryFolder, scenario.substr(0, name), scenario.substr(plain), planet ? ".planet" : "");
}

std::string Bytes(std::vector<Cell> const &cells, std::string_view const placement) {
	world_source_binary::FieldWriter fields;
	fields.U32(layoutVersion);
	if (false == placement.empty())
		fields.Text(placement);
	fields.U32(static_cast<std::uint32_t>(cells.size()));
	for (auto const &cell : cells) {
		fields.F64(cell.centre.x);
		fields.F64(cell.centre.y);
		fields.F64(cell.centre.z);
		fields.F32(cell.radius);
	}
	return world_source_binary::Pack(placement.empty() ? reach_type : planet_reach_type, {fields.Bytes()});
}

std::string Decode(std::string_view const bytes, std::vector<Cell> &result, std::string_view const placement) {
	result.clear();
	std::string unpacked;
	if (auto const failure{world_source_binary::Unpack(bytes, placement.empty() ? reach_type : planet_reach_type, unpacked)}; false == failure.empty())
		return failure;
	world_source_binary::FieldReader fields{unpacked};
	if (auto const layout{fields.U32()}; layout > layoutVersion)
		return std::format("of the layout {}, newer than this build reads ({})", layout, layoutVersion);
	if (false == placement.empty() && fields.Text() != placement)
		return fields.Failed() ? "its fields are broken" : "made for another placement of the scenery or another planet";
	auto const count{fields.U32()};
	// no more cells than the fields can hold: a broken count isn't a reason to allocate it
	if (fields.Failed() || count > unpacked.size() / cellBytes)
		return "its fields are broken";
	result.reserve(count);
	for (auto left{count}; left > 0; --left) {
		Cell cell;
		cell.centre.x = fields.F64();
		cell.centre.y = fields.F64();
		cell.centre.z = fields.F64();
		cell.radius = fields.F32();
		if (fields.Failed())
			break;
		if (false == Sane(cell)) {
			result.clear();
			return "a cell with a value no load writes";
		}
		result.push_back(cell);
	}
	if (false == fields.Done()) {
		result.clear();
		return "its fields are broken";
	}
	return {};
}

std::string Write(std::filesystem::path const &path, std::vector<Cell> const &cells, std::string_view const placement) {
	std::error_code error;
	std::filesystem::create_directories(path.parent_path(), error);
	if (auto const bytes{Bytes(cells, placement)}; bytes.empty() || false == WriteFileWhole(path, bytes))
		return std::format(R"("{}" couldn't be written)", path.generic_string());
	return {};
}

std::string Read(std::filesystem::path const &path, std::vector<Cell> &result, std::string_view const placement) {
	result.clear();
	std::ifstream file{path, std::ios_base::binary};
	if (false == file.is_open())
		return std::format(R"("{}" can't be opened)", path.generic_string());
	std::string const bytes{std::istreambuf_iterator<char>{file}, std::istreambuf_iterator<char>{}};
	if (file.bad())
		return std::format(R"("{}" can't be read)", path.generic_string());
	return Decode(bytes, result, placement);
}

} // namespace traction_reach
