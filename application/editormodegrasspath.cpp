/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the list of the chunks of the heightmap terrain: the pack files they're kept in, their grids and triangles, and the camera
// taken to the chunk double clicked

// the 3D grass grown in a band along a path clicked on the ground, and the material or the kind of grass picked under the cursor

#include "stdafx.h"
#include "application/editormode.h"
#include "application/editormodeshared.h"
#include "application/editoruilayer.h"
#include "editor/editorFormat.hpp"
#include "utilities/Globals.h"
#include "utilities/translation.h"

#include "imgui/imgui.h"
#include <algorithm>
#include <cmath>
#include <ranges>

void editor_mode::render_grass_path_ui()
{
	if (m_terrain_tool != terrain_tool::grass)
		return;
	auto path{m_grass_path ? 1 : 0};
	if (ImGui::RadioButton(STR_C("Under the brush##grasspath"), &path, 0))
		m_grass_path = false;
	ImGui::SameLine();
	if (ImGui::RadioButton(STR_C("Along a path##grasspath"), &path, 1))
		m_grass_path = true;
	item_tooltip(STR_C("Along a path: LMB clicks its points, Shift+LMB or Backspace takes the last one back. Enter grows the grass in a band along it, "
	                   "Shift+Enter takes the grass away along it, Esc drops the path. Alt+LMB picks the kind of grass under the cursor"));
	if (false == m_grass_path)
		return;
	if (auto width{static_cast<float>(m_grass_band.width)}; ImGui::SliderFloat(STR_C("Width each side##grasspath"), &width, 0.1f, 50.0f, "%.1f m", ImGuiSliderFlags_Logarithmic))
		m_grass_band.width = width;
	item_tooltip(STR_C("How far to each side of the path the grass grows fully"));
	if (auto feather{static_cast<float>(m_grass_band.feather)}; ImGui::SliderFloat(STR_C("Soft edge##grasspath"), &feather, 0.0f, 20.0f, "%.1f m"))
		m_grass_band.feather = feather;
	item_tooltip(STR_C("Metres beyond the width over which the grass thins out to nothing; 0: a sharp edge"));
	if (auto amount{static_cast<float>(m_grass_band.amount * 100.0)}; ImGui::SliderFloat(STR_C("Fullness##grasspath"), &amount, 1.0f, 100.0f, "%.0f%%"))
		m_grass_band.amount = amount / 100.0;
	item_tooltip(STR_C("100%: the full density of the kind, the other kinds there giving way; less: part of the way there. "
	                   "With Shift+Enter: how much of the grass is taken away"));
	ImGui::TextDisabled(STR_C("Points of the path: %zu"), m_grass_path_points.size());
}

void editor_mode::grow_grass_along(bool const Erase)
{
	auto &line{m_grass_path_points};
	if (line.size() < 2)
	{
		ui()->set_status(STR_C("3D grass: a path needs two points at least"));
		return;
	}
	if (m_streamer.grass_kinds().empty() && false == Erase)
	{
		// the first kind of the presets, as the brush of the grass does
		m_streamer.add_grass_kind(heightmap::grass_presets().front());
		m_grass_kind = 0;
	}
	m_grass_kind = std::clamp(m_grass_kind, 0, std::max(0, static_cast<int>(m_streamer.grass_kinds().size()) - 1));
	auto const kind{static_cast<std::uint16_t>(m_grass_kind)};
	auto const &band{m_grass_band};
	// the whole path one step of the history
	terrain_history_step();
	bool changed{false};
	// piece by piece, each place grown by the piece nearest to it alone, so where the pieces meet it isn't grown twice
	for (std::size_t piece = 0; piece + 1 < line.size(); ++piece)
	{
		auto const [low, high]{scatter::piece_bounds(line, piece, band)};
		if (m_streamer.grass_where(low, high, kind, Erase, [&line, &band, piece](double const X, double const Z) {
			    auto const [nearest, distance]{scatter::nearest_piece(line, {X, Z})};
			    return nearest == piece ? scatter::band_amount(band, distance) : 0.0;
		    }))
			changed = true;
	}
	terrain_history_step();
	line.clear();
	if (false == changed)
		ui()->set_status(Erase ? STR_C("3D grass: no grass along the path to take away") : STR_C("3D grass: nothing grown, no chunk of the terrain under the path, or no room for another kind of grass"));
	else if (Erase)
		ui()->set_status(STR_C("3D grass taken away along the path; Ctrl+Z puts it back"));
	else
		ui()->set_status(format(STR_C("3D grass grown along the path: %s; Ctrl+Z takes it back"), m_streamer.grass_kinds()[kind].name.c_str()));
}

bool editor_mode::grass_at_cursor(std::uint16_t &Kind) const
{
	glm::dvec3 world;
	if (false == terrain_cursor(world))
		return false;
	auto const *chunk{m_streamer.terrain_at(world.x, world.z)};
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
bool editor_mode::paint_at_cursor(std::vector<std::pair<std::uint16_t, int>> &Weights, std::size_t &Used) const
{
	glm::dvec3 world;
	if (false == terrain_cursor(world))
		return false;
	auto const *chunk{m_streamer.terrain_at(world.x, world.z)};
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

void editor_mode::pick_terrain_under_cursor()
{
	if (m_terrain_tool == terrain_tool::grass)
	{
		std::uint16_t kind{0};
		if (false == grass_at_cursor(kind) || kind >= m_streamer.grass_kinds().size())
		{
			ui()->set_status(STR_C("3D grass: no grass under the cursor to pick"));
			return;
		}
		m_grass_kind = kind;
		m_grass_edit_of = -1;
		ui()->set_status(format(STR_C("3D grass: picked %s"), m_streamer.grass_kinds()[kind].name.c_str()));
		return;
	}
	std::vector<std::pair<std::uint16_t, int>> weights;
	std::size_t used{0};
	auto const &layers{m_streamer.manifest().layers};
	if (false == paint_at_cursor(weights, used) || weights.empty() || weights.front().first >= layers.size())
	{
		ui()->set_status(STR_C("Ground texture: no terrain under the cursor to pick a material from"));
		return;
	}
	m_terrain_layer = weights.front().first;
	ui()->set_status(format(STR_C("Ground texture: picked %s"), layers[m_terrain_layer].material.c_str()));
}
