/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the 3D grass grown in a band along a path clicked on the ground, and the material or the kind of grass picked under the cursor

#include "stdafx.h"
#include "application/editormodeterraintools.h"
#include "application/editormodeshared.h"
#include "application/editoruilayer.h"
#include "editor/editorFormat.hpp"
#include "utilities/translation.h"

#include "imgui/imgui.h"
#include <algorithm>
#include <cmath>

namespace
{

// m, the longest part of a piece of the path of the grass grown at once: half of a chunk of the terrain
double constexpr longest_grass_part{heightmap::chunk_size / 2.0};

} // namespace

void TerrainTool::renderGrassPathUi()
{
	if (tool != ToolKind::grass)
		return;
	auto path{grassPath ? 1 : 0};
	if (ImGui::RadioButton(STR_C("Under the brush##grasspath"), &path, 0))
		grassPath = false;
	ImGui::SameLine();
	if (ImGui::RadioButton(STR_C("Along a path##grasspath"), &path, 1))
		grassPath = true;
	item_tooltip(STR_C("Along a path: LMB clicks its points, Shift+LMB or Backspace takes the last one back. Enter grows the grass in a band along it, "
	                   "Shift+Enter takes the grass away along it, Esc drops the path. Alt+LMB picks the kind of grass under the cursor"));
	if (false == grassPath)
		return;
	if (auto width{static_cast<float>(grassBand.width)}; ImGui::SliderFloat(STR_C("Width each side##grasspath"), &width, 0.1f, 50.0f, "%.1f m", ImGuiSliderFlags_Logarithmic))
		grassBand.width = width;
	item_tooltip(STR_C("How far to each side of the path the grass grows fully"));
	if (auto feather{static_cast<float>(grassBand.feather)}; ImGui::SliderFloat(STR_C("Soft edge##grasspath"), &feather, 0.0f, 20.0f, "%.1f m"))
		grassBand.feather = feather;
	item_tooltip(STR_C("Metres beyond the width over which the grass thins out to nothing; 0: a sharp edge"));
	if (auto amount{static_cast<float>(grassBand.amount * 100.0)}; ImGui::SliderFloat(STR_C("Fullness##grasspath"), &amount, 1.0f, 100.0f, "%.0f%%"))
		grassBand.amount = amount / 100.0;
	item_tooltip(STR_C("100%: the full density of the kind, the other kinds there giving way; less: part of the way there. "
	                   "With Shift+Enter: how much of the grass is taken away"));
	ImGui::TextDisabled(STR_C("Points of the path: %zu"), grassPathPoints.size());
}

void TerrainTool::GrowGrassAlong(bool const Erase)
{
	auto &line{grassPathPoints};
	if (line.size() < 2)
	{
		services.ui()->set_status(STR_C("3D grass: a path needs two points at least"));
		return;
	}
	// the whole path one step of the history, the kind of grass added to the palette for it with it
	services.terrain_history_step();
	if (streamer.grass_kinds().empty() && false == Erase)
	{
		// the first kind of the presets, as the brush of the grass does
		streamer.add_grass_kind(heightmap::grass_presets().front());
		grassKind = 0;
	}
	grassKind = std::clamp(grassKind, 0, std::max(0, static_cast<int>(streamer.grass_kinds().size()) - 1));
	auto const kind{static_cast<std::uint16_t>(grassKind)};
	auto const &band{grassBand};
	bool changed{false};
	// piece by piece, and a long piece part by part, each with a rectangle of its own, so the chunks loaded and the places looked
	// at go with the length of the path, not with the rectangle around a long piece. each place is grown by one part of the piece
	// nearest to it alone, so where the pieces and the parts meet it isn't grown twice
	for (std::size_t piece = 0; piece + 1 < line.size(); ++piece)
	{
		for (auto const &part : scatter::piece_parts(line, piece, band, longest_grass_part))
		{
			changed |= streamer.grass_where(part.low, part.high, kind, Erase, [&line, &band, &part, piece](double const X, double const Z) {
				return scatter::part_amount(line, piece, part, band, {X, Z});
			});
		}
	}
	services.terrain_history_step();
	line.clear();
	if (false == changed)
		services.ui()->set_status(Erase ? STR_C("3D grass: no grass along the path to take away") : STR_C("3D grass: nothing grown, no chunk of the terrain under the path, or no room for another kind of grass"));
	else if (Erase)
		services.ui()->set_status(STR_C("3D grass taken away along the path; Ctrl+Z puts it back"));
	else
		services.ui()->set_status(format(STR_C("3D grass grown along the path: %s; Ctrl+Z takes it back"), streamer.grass_kinds()[kind].name.c_str()));
}

bool TerrainTool::grassAtCursor(std::uint16_t &Kind) const
{
	glm::dvec3 world;
	if (false == Cursor(world))
		return false;
	auto const *chunk{streamer.terrain_at(world.x, world.z)};
	if (chunk == nullptr)
		return false;
	auto const &data{chunk->data()};
	auto const count{data.grass_count()};
	auto const samples{data.grass};
	if (samples <= 0 || count == 0)
		return false;
	auto const plane{static_cast<std::size_t>(samples + 1) * static_cast<std::size_t>(samples + 1)};
	if (data.grass_density.size() < count * plane)
		return false;
	auto const low{data.corner()};
	auto const step{heightmap::chunk_size / samples};
	auto const ix{std::clamp(static_cast<int>(std::lround((world.x - low.x) / step)), 0, samples)};
	auto const iz{std::clamp(static_cast<int>(std::lround((world.z - low.y) / step)), 0, samples)};
	auto const sample{static_cast<std::size_t>(iz) * static_cast<std::size_t>(samples + 1) + static_cast<std::size_t>(ix)};
	int densest{0};
	for (std::size_t slot = 0; slot < count; ++slot)
	{
		if (int const density{data.grass_density[slot * plane + sample]}; density > densest)
		{
			densest = density;
			Kind = data.grass_kinds[slot];
		}
	}
	return densest > 0;
}

// what's painted at the point of the terrain under the cursor: the materials and how much of each, and how many of the 8 a chunk
// holds it has. returns: false if there's no terrain under it
bool TerrainTool::paintAtCursor(std::vector<std::pair<std::uint16_t, int>> &Weights, std::size_t &Used) const
{
	glm::dvec3 world;
	if (false == Cursor(world))
		return false;
	auto const *chunk{streamer.terrain_at(world.x, world.z)};
	if (chunk == nullptr)
		return false;
	auto const &data{chunk->data()};
	Weights.clear();
	Used = data.layer_count();
	if (data.paint <= 0)
	{
		Weights.emplace_back(data.layers[0], 100);
		return true;
	}
	auto const low{data.corner()};
	auto const step{heightmap::chunk_size / data.paint};
	auto const ix{std::clamp(static_cast<int>(std::lround((world.x - low.x) / step)), 0, data.paint)};
	auto const iz{std::clamp(static_cast<int>(std::lround((world.z - low.y) / step)), 0, data.paint)};
	for (std::size_t slot = 0; slot < Used; ++slot)
	{
		if (auto const weight{data.weight(slot, ix, iz)}; weight > 0)
			Weights.emplace_back(data.layers[slot], (weight * 100 + 127) / 255);
	}
	std::ranges::sort(Weights, [](auto const &A, auto const &B) { return A.second > B.second; });
	return true;
}

void TerrainTool::PickUnderCursor()
{
	if (tool == ToolKind::grass)
	{
		std::uint16_t kind{0};
		if (false == grassAtCursor(kind) || kind >= streamer.grass_kinds().size())
		{
			services.ui()->set_status(STR_C("3D grass: no grass under the cursor to pick"));
			return;
		}
		grassKind = kind;
		grassEditOf = -1;
		services.ui()->set_status(format(STR_C("3D grass: picked %s"), streamer.grass_kinds()[kind].name.c_str()));
		return;
	}
	std::vector<std::pair<std::uint16_t, int>> weights;
	std::size_t used{0};
	auto const &layers{streamer.manifest().layers};
	if (false == paintAtCursor(weights, used) || weights.empty() || weights.front().first >= layers.size())
	{
		services.ui()->set_status(STR_C("Ground texture: no terrain under the cursor to pick a material from"));
		return;
	}
	paletteEntry = weights.front().first;
	services.ui()->set_status(format(STR_C("Ground texture: picked %s"), layers[paletteEntry].material.c_str()));
}
