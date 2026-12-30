/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the download area: a polygon drawn on the map, the boundary of what the orthophoto and the terrain model download in the background;
// and the hints of the view about it and about an empty scenery

#include "stdafx.h"
#include "application/editormode.h"
#include "application/editormodeterrainmodel.h"
#include "application/editormodetrackground.h"
#include "application/editormodeshared.h"
#include "application/editoruilayer.h"
#include "application/editorprojection.h"
#include "editor/editorFormat.hpp"
#include "editor/editorGeometry.hpp"
#include "editor/editorSettings.hpp"
#include "model/AnimModel.h"
#include "utilities/globalsession.h"
#include "simulation/simulation.h"
#include "utilities/Logs.h"
#include "utilities/translation.h"
#include "world/Track.h"

#include "imgui/imgui.h"
#include <algorithm>
#include <array>
#include <cfloat>
#include <cmath>
#include <optional>
#include <utility>

void editor_mode::show_photos()
{
	if (false == m_orthophoto.enabled() && false == m_orthophoto_chosen)
		m_orthophoto.enabled(true);
}

void editor_mode::refit_photos()
{
	m_orthophoto.refit();
	for (auto const &layer : m_wms)
		layer->refit();
}

void editor_mode::place_photos(glm::dvec2 const &Point)
{
	auto config{m_orthophoto.settings()};
	config.north = Point.y;
	config.east = Point.x;
	// another place than //$g of the scenery file gives: kept so in //$o, which //$g doesn't override when the scenery is opened again
	config.aligned = m_georeference && (config.north != m_georeference_origin.x || config.east != m_georeference_origin.y);
	m_orthophoto.settings(config);
	m_orthophoto_origin_edit = {config.north, config.east};
	save_orthophoto_settings();
}

std::optional<editor_mode::FileOrigin> editor_mode::file_georeference()
{
	read_georeference();
	if (false == m_georeference)
		return std::nullopt;
	return FileOrigin{m_georeference_origin, m_georeference_line};
}

void editor_mode::area_start()
{
	load_orthophoto_settings();
	// drawn over a scenery which lies nowhere the area would lie nowhere too
	if (false == scenery_placed())
	{
		ui()->set_status(STR("First show where the scenery lies: step 1"), true);
		return;
	}
	auto &drawing{m_area_drawing};
	drawing = {};
	drawing.active = true;
	// the map shows the area there is, taken up to be changed, or the surroundings of the scenery
	double constexpr around{3000.0};
	auto low{m_orthophoto.to_puwg({around, -around})};
	auto high{m_orthophoto.to_puwg({-around, around})};
	if (auto const &area{m_orthophoto.area()}; false == area.empty())
	{
		low = area.front();
		high = low;
		for (auto const &point : area)
		{
			drawing.points.push_back(m_orthophoto.to_world(point));
			low = glm::min(low, point);
			high = glm::max(high, point);
		}
	}
	m_area_map.fit(low, high);
	ui()->set_status({}, false);
	WriteLog("Editor: drawing the download area");
}

void editor_mode::area_finish(bool const Keep)
{
	auto &drawing{m_area_drawing};
	if (Keep)
	{
		// not taken as it is: it's drawn on, and told why
		if (auto const problem{area_problem()}; false == problem.empty())
		{
			ui()->set_status(problem, true);
			return;
		}
		std::vector<glm::dvec2> polygon;
		for (auto const &point : drawing.points)
			polygon.push_back(m_orthophoto.to_puwg(point));
		m_orthophoto.area(std::move(polygon));
		ui()->set_status({}, false);
		WriteLog(format("Editor: the download area of %zu points, %d tiles of the orthophoto", drawing.points.size(), m_orthophoto.stats().area_tiles));
	}
	else if (drawing.active)
		WriteLog("Editor: the drawing of the download area given up");
	drawing = {};
}

glm::dvec3 editor_mode::area_point(glm::dvec2 const &Point) const
{
	double height{Camera.Pos.y - 2.0};
	if (false == Global.EditorOrtho && false == m_streamer.height_at(Point.x, Point.y, height) && false == terrainModel->Ground(Point.x, Point.y, height))
		height = 0.0;
	return {Point.x, height, Point.y};
}

void editor_mode::area_click(bool const Shift)
{
	auto &drawing{m_area_drawing};
	screen_projection const projection;
	// the point under the cursor, within 10 pixels
	int nearest{-1};
	auto best{100.0f};
	for (std::size_t i = 0; i < drawing.points.size(); ++i)
		if (auto const distance{projection.mouse_distance2(area_point(drawing.points[i]))}; distance < best)
		{
			best = distance;
			nearest = static_cast<int>(i);
		}
	if (nearest >= 0)
	{
		if (Shift)
			drawing.points.erase(drawing.points.begin() + nearest);
		else
			drawing.dragged = nearest;
		return;
	}
	if (Shift)
		return;
	auto const cursor{std::as_const(*this).cursor_ground()};
	drawing.points.emplace_back(cursor.x, cursor.z);
}

void editor_mode::area_update()
{
	auto &drawing{m_area_drawing};
	// another field of work takes the mouse over: the area there was stays
	if (drawing.active && false == external_data_open())
		area_finish(false);
	if (false == drawing.active || drawing.dragged < 0)
		return;
	if (false == ImGui::IsMouseDown(0) || drawing.dragged >= static_cast<int>(drawing.points.size()))
	{
		drawing.dragged = -1;
		return;
	}
	auto const cursor{std::as_const(*this).cursor_ground()};
	drawing.points[drawing.dragged] = {cursor.x, cursor.z};
}

struct editor_mode::area_sketch
{
	editor_mode const &mode;
	screen_projection const projection{};
	ImDrawList *drawlist{ImGui::GetBackgroundDrawList()};

	void failed() const;
	void points_drawn(std::vector<glm::dvec2> const &points, ImU32 const edge, ImU32 const closing) const;
};

// the tiles of the area which failed
void editor_mode::area_sketch::failed() const
{
	auto const &drawing{mode.m_area_drawing};
	// the tiles of the area which failed: those in the cache or waiting left clear, the green over all the cached ones got in the way
	if (false == drawing.active)
		for (auto const &[low, high] : mode.m_orthophoto.area_failed())
		{
			std::array<ImVec2, 4> corners;
			auto seen{true};
			std::array<glm::dvec2, 4> const at{low, glm::dvec2{high.x, low.y}, high, glm::dvec2{low.x, high.y}};
			std::size_t i{0};
			while (seen && i < at.size())
			{
				seen = projection.project(mode.area_point(at[i]), corners[i]);
				++i;
			}
			if (seen)
				drawlist->AddQuadFilled(corners[0], corners[1], corners[2], corners[3], IM_COL32(240, 80, 70, 80));
		}
}

// the points of the area being drawn
void editor_mode::area_sketch::points_drawn(std::vector<glm::dvec2> const &points, ImU32 const edge, ImU32 const closing) const
{
	auto const &drawing{mode.m_area_drawing};
	// the points, the one under the cursor larger, and the line on to the cursor
	ImVec2 screen;
	for (auto const &point : points)
		if (projection.project(mode.area_point(point), screen))
			drawlist->AddCircleFilled(screen, projection.mouse_distance2(mode.area_point(point)) < 100.0f ? 6.0f : 4.0f, edge);
	if (false == points.empty() && drawing.dragged < 0 && false == ImGui::GetIO().WantCaptureMouse)
	{
		auto const cursor{std::as_const(mode).cursor_ground()};
		projection.line(drawlist, mode.area_point(points.back()), mode.area_point({cursor.x, cursor.z}), closing, 1.5f);
	}
}

void editor_mode::draw_download_area() const
{
	auto const &drawing{m_area_drawing};
	std::vector<glm::dvec2> points;
	if (drawing.active)
		points = drawing.points;
	else
		for (auto const &point : m_orthophoto.area())
			points.push_back(m_orthophoto.to_world(point));
	// shown among the external data, also while it's drawn
	if (points.empty() || false == external_data_open())
		return;
	if (false == drawing.active)
		draw_terrain_sheets();
	area_sketch const sketch{*this};
	sketch.failed();
	auto const edge{IM_COL32(80, 220, 255, 230)};
	auto const closing{IM_COL32(80, 220, 255, drawing.active ? 110 : 230)};
	// the edge back to the first point from three points on
	auto const edges{points.size() >= 3 ? points.size() : points.size() - 1};
	for (std::size_t i = 0; i < edges; ++i)
	{
		auto const last{i + 1 == points.size()};
		sketch.projection.line(sketch.drawlist, area_point(points[i]), area_point(points[(i + 1) % points.size()]), last ? closing : edge, 2.0f);
	}
	if (false == drawing.active)
		return;
	sketch.points_drawn(points, edge, closing);
}
bool editor_mode::in_download_area(glm::dvec2 const &Low, glm::dvec2 const &High) const
{
	auto const &area{m_orthophoto.area()};
	if (area.empty())
		return true;
	// the square in PUWG: the easting grows to the west of the scenery, the northing with z
	auto const &config{m_orthophoto.settings()};
	return geometry::square_touches(area, config.east - High.x, config.north + Low.y, High.x - Low.x);
}

void editor_mode::render_empty_scenery_hint() const
{
	// the panel of the empty scenery of the tracks shown, in this frame or the last: it says the same
	if (m_lay.active || m_terrain_open || external_data_open() || terrainModel->IsOffering() || m_streamer.resident() > 0 || ImGui::IsPopupOpen(nullptr, ImGuiPopupFlags_AnyPopupId) || ImGui::GetFrameCount() - m_empty_hint_frame <= 1)
		return;
	if (auto const &tracks{simulation::Paths.sequence()}; std::ranges::any_of(tracks, [](TTrack const *Track) { return Track != nullptr && false == Track->m_editorremoved && rail(*Track); }))
		return;
	// a scenery of models alone, such as one put up to look at a model, isn't empty either
	if (std::ranges::any_of(simulation::Instances.sequence(), [](TAnimModel const *Instance) { return Instance != nullptr; }))
		return;
	auto const low{editor_ui::view_min()};
	auto const high{editor_ui::view_max()};
	auto *list{ImGui::GetBackgroundDrawList(ImGui::GetMainViewport())};
	auto const line = [&](char const *Text, float const Size, float const Y, ImU32 const Color) {
		auto const width{ImGui::GetFont()->CalcTextSizeA(Size, FLT_MAX, 0.0f, Text).x};
		list->AddText(ImGui::GetFont(), Size, ImVec2(std::round((low.x + high.x - width) * 0.5f), Y), Color, Text);
	};
	auto const font{ImGui::GetFontSize()};
	auto const middle{(low.y + high.y) * 0.5f};
	line(STR_C("This scenery is still empty"), font * 1.6f, middle - font * 2.2f, IM_COL32(255, 255, 255, 255));
	auto const how{format(STR_C("Click Laying on the toolbar or press %s, then click the points of the track"), editor_commands::key_text(editor_commands::command::tracks_lay))};
	line(how.c_str(), font, middle, IM_COL32(210, 215, 225, 255));
}

void editor_mode::render_outside_area_hint()
{
	auto const &area{m_orthophoto.area()};
	// with no place of the scenery on the map the camera is nowhere in it
	if (auto const &config{m_orthophoto.settings()}; area.empty() || false == m_orthophoto.enabled() || (config.north == 0.0 && config.east == 0.0))
		return;
	if (geometry::point_in_polygon(area, m_orthophoto.to_puwg({Camera.Pos.x, Camera.Pos.z})))
	{
		m_outside_area_closed = false;
		return;
	}
	// the camera riding a track has its own lines at the bottom of the view, where this one would cover them
	if (m_outside_area_closed || m_area_drawing.active || m_ride.active() || ImGui::IsPopupOpen(nullptr, ImGuiPopupFlags_AnyPopupId))
		return;
	auto const low{editor_ui::view_min()};
	auto const high{editor_ui::view_max()};
	auto const font{ImGui::GetFontSize()};
	// above the strip of the profile and above the row of the keys of the tools at the bottom of the view
	auto const bottom{m_profile.strip_top > low.y + 4.0f * font ? std::min(high.y, m_profile.strip_top) : high.y};
	ImGui::SetNextWindowPos(ImVec2((low.x + high.x) * 0.5f, bottom - std::round(font * 2.8f)), ImGuiCond_Always, ImVec2(0.5f, 1.0f));
	ImGui::SetNextWindowViewport(ImGui::GetMainViewport()->ID);
	ImGui::SetNextWindowBgAlpha(0.88f);
	if (ImGui::Begin("##outsidearea", nullptr, ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_AlwaysAutoResize | ImGuiWindowFlags_NoSavedSettings | ImGuiWindowFlags_NoFocusOnAppearing | ImGuiWindowFlags_NoNav | ImGuiWindowFlags_NoDocking))
	{
		ImGui::AlignTextToFramePadding();
		ImGui::TextColored(ui_style::Ink(ImVec4(1.0f, 0.8f, 0.35f, 1.0f)), "%s", STR_C("The camera is outside the area: no photos and no terrain model here"));
		ImGui::SameLine();
		if (external_data_open())
		{
			if (ImGui::SmallButton(STR_C("Change the area")))
				area_start();
			item_tooltip("Opens the map with the corners of the area, to be dragged or clicked anew");
		}
		else
		{
			if (ImGui::SmallButton(external_data_text().c_str()))
				open_external_data();
			item_tooltip("Where the scenery lies, the download area, the aerial photos and the terrain model");
		}
		ImGui::SameLine();
		if (ImGui::SmallButton("x##outsidearea"))
			m_outside_area_closed = true;
		if (ImGui::IsItemHovered())
			ImGui::SetTooltip("%s", STR_C("Hidden until the camera is back inside the area and out again"));
	}
	ImGui::End();
}

void editor_mode::camera_above_ground() const
{
	std::vector<char> found;
	auto const ground{ground_heights({glm::dvec3{Camera.Pos.x, 5000.0, Camera.Pos.z}}, true, &found).front()};
	if (found.front() == 0 || Camera.Pos.y > ground + 2.0)
		return;
	Camera.Pos.y = ground + 40.0;
	// looking down, to see what the view from above showed around it
	Camera.Angle.x = static_cast<float>(-0.9);
	Camera.Velocity = {};
	m_focus_active = false;
	Global.pCamera = Camera;
}
