/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the cells of the grids of the terrain under an outline, and holes of whole cells: the ground of a structure meets the terrain
// edge to edge (application/editormoderoadstructures.cpp)

#include "stdafx.h"
#include "editor/editorTerrainStreamer.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <utility>
#include <vector>

namespace
{
// true if the point lies within the outline (x, z)
bool inside_outline(std::vector<glm::dvec2> const &Outline, double const X, double const Z)
{
	bool inside{false};
	auto j{Outline.size() - 1};
	for (std::size_t i = 0; i < Outline.size(); ++i)
	{
		auto const &a{Outline[i]};
		if (auto const &b{Outline[j]}; (a.y > Z) != (b.y > Z) && X < (b.x - a.x) * (Z - a.y) / (b.y - a.y) + a.x)
			inside = !inside;
		j = i;
	}
	return inside;
}

// true if the point lies within the outline (x, z); the same test as editorTerrainStreamer.cpp has for itself
bool square_touches(glm::dvec2 const &Low, double const Size, std::vector<glm::dvec2> const &Outline)
{
	auto const high{Low + glm::dvec2{Size}};
	std::array<glm::dvec2, 4> const corners{Low, glm::dvec2{high.x, Low.y}, high, glm::dvec2{Low.x, high.y}};
	for (auto const &corner : corners)
		if (inside_outline(Outline, corner.x, corner.y))
			return true;
	for (auto const &p : Outline)
		if (p.x > Low.x && p.x < high.x && p.y > Low.y && p.y < high.y)
			return true;
	auto const cross = [](glm::dvec2 const &A, glm::dvec2 const &B) { return A.x * B.y - A.y * B.x; };
	auto const crossing = [&cross](glm::dvec2 const &A, glm::dvec2 const &B, glm::dvec2 const &C, glm::dvec2 const &D) {
		auto const r{B - A};
		auto const q{D - C};
		auto const denominator{cross(r, q)};
		if (std::abs(denominator) < 1e-12)
			return false;
		auto const t{cross(C - A, q) / denominator};
		auto const u{cross(C - A, r) / denominator};
		return t > 0.0 && t < 1.0 && u > 0.0 && u < 1.0;
	};
	for (std::size_t i = 0; i < Outline.size(); ++i)
		for (std::size_t j = 0; j < 4; ++j)
			if (crossing(Outline[i], Outline[(i + 1) % Outline.size()], corners[j], corners[(j + 1) % 4]))
				return true;
	return false;
}

std::pair<glm::dvec2, glm::dvec2> bounds_of(std::vector<glm::dvec2> const &Outline)
{
	glm::dvec2 low{Outline.front()};
	glm::dvec2 high{Outline.front()};
	for (auto const &p : Outline)
	{
		low = glm::min(low, p);
		high = glm::max(high, p);
	}
	return {low, high};
}

// the cells of the grid of the chunk between Low and High which the outline touches, added to Cells
void add_cells_touched(std::vector<terrain_streamer::grid_cell> &Cells, editor_terrain const &Chunk, glm::dvec2 const &Low, glm::dvec2 const &High, std::vector<glm::dvec2> const &Outline)
{
	auto const &data{Chunk.data()};
	if (false == data.valid())
		return;
	auto const spacing{data.spacing()};
	auto const corner{data.corner()};
	auto const x0{std::clamp(static_cast<int>(std::floor((Low.x - corner.x) / spacing)), 0, data.cells - 1)};
	auto const x1{std::clamp(static_cast<int>(std::floor((High.x - corner.x) / spacing)), 0, data.cells - 1)};
	auto const z0{std::clamp(static_cast<int>(std::floor((Low.y - corner.y) / spacing)), 0, data.cells - 1)};
	auto const z1{std::clamp(static_cast<int>(std::floor((High.y - corner.y) / spacing)), 0, data.cells - 1)};
	for (int iz = z0; iz <= z1; ++iz)
		for (int ix = x0; ix <= x1; ++ix)
		{
			glm::dvec2 const at{corner.x + ix * spacing, corner.y + iz * spacing};
			if (false == square_touches(at, spacing, Outline))
				continue;
			Cells.push_back({at, spacing, {data.height(ix, iz), data.height(ix + 1, iz), data.height(ix, iz + 1), data.height(ix + 1, iz + 1)}, Chunk.key()});
		}
}

// the holes made finer where they're coarser than two samples a cell: one inside each cell, the cut of it not decided by its
// corners alone
void ensure_fine_holes(heightmap::chunk_data &Data)
{
	auto const cells{Data.cells};
	if (Data.holes >= 2 * cells)
		return;
	auto const finer{2 * cells};
	std::vector<std::uint8_t> mask(static_cast<std::size_t>(finer + 1) * (finer + 1));
	auto const step{heightmap::chunk_size / finer};
	auto const corner{Data.corner()};
	for (int iz = 0; iz <= finer; ++iz)
		for (int ix = 0; ix <= finer; ++ix)
			mask[static_cast<std::size_t>(iz) * (finer + 1) + ix] = static_cast<std::uint8_t>(std::lround(255.0 * Data.hole_value(corner.x + ix * step, corner.y + iz * step)));
	Data.holes = finer;
	Data.hole_mask = std::move(mask);
}

// the cells of a chunk reached into by the outline, and one past each edge: a sample on the edge of the chunk sees the cell beyond
struct reached_cells
{
	int x0{0};
	int x1{0};
	int z0{0};
	int z1{0};
	int width{0};
	std::vector<char> reached;
	bool any{false};

	bool cut(int const Ix, int const Iz) const
	{
		return Ix >= x0 && Ix <= x1 && Iz >= z0 && Iz <= z1 && reached[static_cast<std::size_t>(Iz - z0) * width + (Ix - x0)] != 0;
	}
};

reached_cells reached_of(heightmap::chunk_data const &Data, glm::dvec2 const &Low, glm::dvec2 const &High, std::vector<glm::dvec2> const &Outline)
{
	auto const cells{Data.cells};
	auto const spacing{Data.spacing()};
	auto const corner{Data.corner()};
	reached_cells result;
	result.x0 = static_cast<int>(std::floor((Low.x - corner.x) / spacing)) - 1;
	result.x1 = static_cast<int>(std::floor((High.x - corner.x) / spacing)) + 1;
	result.z0 = static_cast<int>(std::floor((Low.y - corner.y) / spacing)) - 1;
	result.z1 = static_cast<int>(std::floor((High.y - corner.y) / spacing)) + 1;
	if (result.x1 < -1 || result.z1 < -1 || result.x0 > cells || result.z0 > cells)
		return result;
	result.width = result.x1 - result.x0 + 1;
	result.reached.assign(static_cast<std::size_t>(result.width) * (result.z1 - result.z0 + 1), 0);
	for (int iz = result.z0; iz <= result.z1; ++iz)
		for (int ix = result.x0; ix <= result.x1; ++ix)
			if (square_touches({corner.x + ix * spacing, corner.y + iz * spacing}, spacing, Outline))
			{
				result.reached[static_cast<std::size_t>(iz - result.z0) * result.width + (ix - result.x0)] = 1;
				result.any = true;
			}
	return result;
}

// of the cells the sample belongs to (one inside a cell, two on a line of the grid, four at a grid point) how many are cut, and of
// how many
std::pair<int, int> cut_share(reached_cells const &Reached, int const Ix, int const Iz, int const Ratio)
{
	int const cx{Ix / Ratio};
	int const cz{Iz / Ratio};
	std::array<int, 2> const xs{Ix % Ratio == 0 ? cx - 1 : cx, cx};
	std::array<int, 2> const zs{Iz % Ratio == 0 ? cz - 1 : cz, cz};
	int reached_count{0};
	int total{0};
	for (auto const zc : zs)
		for (auto const xc : xs)
		{
			++total;
			if (Reached.cut(xc, zc))
				++reached_count;
		}
	return {reached_count, total};
}

// the samples of the holes over the cells reached cut (or closed), true if any of them changed
bool cut_samples(heightmap::chunk_data &Data, reached_cells const &Reached, int const Ratio, bool const Cut)
{
	auto const side{static_cast<std::size_t>(Data.holes + 1)};
	bool touched{false};
	auto const sx0{std::max(0, Reached.x0 * Ratio)};
	auto const sx1{std::min(Data.holes, (Reached.x1 + 1) * Ratio)};
	auto const sz0{std::max(0, Reached.z0 * Ratio)};
	auto const sz1{std::min(Data.holes, (Reached.z1 + 1) * Ratio)};
	for (int iz = sz0; iz <= sz1; ++iz)
		for (int ix = sx0; ix <= sx1; ++ix)
		{
			auto const [reached_count, total]{cut_share(Reached, ix, iz, Ratio)};
			if (reached_count == 0)
				continue;
			auto &sample{Data.hole_mask[static_cast<std::size_t>(iz) * side + ix]};
			std::uint8_t value{0};
			if (Cut)
				value = static_cast<std::uint8_t>(std::max<int>(sample, reached_count == total ? 255 : 127));
			if (sample == value)
				continue;
			sample = value;
			touched = true;
		}
	return touched;
}
} // namespace

std::vector<terrain_streamer::grid_cell> terrain_streamer::cells_under(std::vector<glm::dvec2> const &Outline)
{
	std::vector<grid_cell> cells;
	if (Outline.size() < 3)
		return cells;
	auto const [low, high]{bounds_of(Outline)};
	for (auto const *chunk : chunks_in(low, high, true))
		add_cells_touched(cells, *chunk, low, high, Outline);
	return cells;
}

bool terrain_streamer::cut_cells(std::vector<glm::dvec2> const &Outline, bool const Cut)
{
	if (Outline.size() < 3)
		return false;
	auto const [low, high]{bounds_of(Outline)};
	bool changed{false};
	for (auto *chunk : chunks_in(low - glm::dvec2{5.0}, high + glm::dvec2{5.0}, true))
	{
		auto const &current{chunk->data()};
		if (false == current.valid() || (false == Cut && false == current.has_holes()))
			continue;
		auto data{std::make_shared<heightmap::chunk_data>(current)};
		data->ensure_holes();
		auto const cells{data->cells};
		ensure_fine_holes(*data);
		auto const ratio{data->holes / cells};
		auto const reached{reached_of(*data, low, high, Outline)};
		if (false == reached.any)
			continue;
		if (false == cut_samples(*data, reached, ratio, Cut))
			continue;
		data->compact_holes();
		remember(*chunk);
		chunk->replace(std::move(data), true, true);
		changed = true;
	}
	return changed;
}
