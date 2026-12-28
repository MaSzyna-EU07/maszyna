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
	auto &drawing{m_area_drawing};
	drawing = {};
	drawing.active = true;
	// the area there is taken up to be changed
	for (auto const &point : m_orthophoto.area())
		drawing.points.push_back(m_orthophoto.to_world(point));
	// drawn over the orthophoto of the top view, unless the user turned it off
	if (false == m_orthophoto.enabled() && false == m_orthophoto_chosen)
		m_orthophoto.enabled(true);
	if (false == Global.EditorOrtho)
		toggle_ortho();
	WriteLog("Editor: drawing the download area");
}

void editor_mode::area_finish(bool const Keep)
{
	auto &drawing{m_area_drawing};
	if (Keep && drawing.points.size() >= 3)
	{
		std::vector<glm::dvec2> polygon;
		for (auto const &point : drawing.points)
			polygon.push_back(m_orthophoto.to_puwg(point));
		m_orthophoto.area(std::move(polygon));
		WriteLog(format("Editor: the download area of %zu points, %d tiles of the orthophoto", drawing.points.size(), m_orthophoto.stats().area_tiles));
	}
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
	if (false == drawing.active && mode.orthophoto_settings_open())
		for (auto const &square : mode.m_orthophoto.area_squares())
		{
			if (square.state != 2)
				continue;
			std::array<ImVec2, 4> corners;
			auto seen{true};
			std::array<glm::dvec2, 4> const at{square.low, glm::dvec2{square.high.x, square.low.y}, square.high, glm::dvec2{square.low.x, square.high.y}};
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
	// shown while it's drawn and with the settings of the orthophoto open
	if (points.empty() || (false == drawing.active && false == orthophoto_settings_open()))
		return;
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

void editor_mode::area_square(int const Side)
{
	auto const centre{m_orthophoto.to_puwg({Camera.Pos.x, Camera.Pos.z})};
	auto const half{Side * 500.0};
	m_orthophoto.area({{centre.x - half, centre.y - half}, {centre.x + half, centre.y - half}, {centre.x + half, centre.y + half}, {centre.x - half, centre.y + half}});
	WriteLog(format("Editor: the download area a square of %d km around the camera, %d tiles of the orthophoto", Side, m_orthophoto.stats().area_tiles));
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

// the area being drawn on the map: what's clicked and the buttons to end it
void editor_mode::render_area_drawing()
{
	auto const &drawing{m_area_drawing};
	ImGui::TextColored(ui_style::Ink(ImVec4(1.0f, 0.85f, 0.3f, 1.0f)), "%s", STR_C("Click the points of the area on the map. Enter closes it, Backspace takes the last point back, Esc gives up;\n"
	                                                              "a point dragged moves, Shift+click removes it"));
	ImGui::Text(STR_C("%zu points"), drawing.points.size());
	ImGui::SameLine();
	if (drawing.points.size() >= 3 && ImGui::Button(STR_C("Done")))
		area_finish(true);
	if (drawing.points.size() >= 3)
		item_tooltip("The area closed with the points clicked, as Enter does; it replaces the area there was");
	ImGui::SameLine();
	if (ImGui::Button(STR_C("Cancel")))
		area_finish(false);
	item_tooltip("Gives up the drawing, as Esc does: the area there was stays as it was");
}

// asked before the square around the camera takes the place of an area there or a large one is downloaded
void editor_mode::render_area_square_popup()
{
	auto const &area{m_orthophoto.area()};
	if (ImGui::BeginPopup("##areasquare"))
	{
		auto const size{static_cast<double>(m_area_square) * m_area_square};
		ImGui::Text(STR_C("The range of the photos a square of %d x %d km around the camera?"), m_area_square, m_area_square);
		if (false == area.empty())
			ImGui::TextColored(ui_style::Ink(ImVec4(1.0f, 0.75f, 0.3f, 1.0f)), "%s", STR_C("It replaces the area there is now, which can't be taken back"));
		if (size >= 50.0)
			ImGui::TextColored(ui_style::Ink(ImVec4(1.0f, 0.75f, 0.3f, 1.0f)), STR_C("%.0f sq km: the download takes long and needs a lot of disk space"), size);
		if (ImGui::Button(STR_C("Replace")))
		{
			area_square(m_area_square);
			ImGui::CloseCurrentPopup();
		}
		item_tooltip("The download area becomes this square, the camera in its middle");
		ImGui::SameLine();
		if (ImGui::Button(STR_C("Cancel")))
			ImGui::CloseCurrentPopup();
		item_tooltip("Closes this without changing anything");
		ImGui::EndPopup();
	}
}

void editor_mode::render_area_squares()
{
	auto const &area{m_orthophoto.area()};
	// a square around the camera, in place of the one drawn: what the wizard of a new scenery gives. Where the scenery lies on
	// the map must be known for it, or the square would lie anywhere
	auto const &config{m_orthophoto.settings()};
	auto const located{config.north != 0.0 || config.east != 0.0};
	ImGui::BeginDisabled(false == located);
	ImGui::AlignTextToFramePadding();
	ImGui::TextUnformatted(STR_C("Square around the camera:"));
	for (auto const side : {1, 2, 5, 10})
	{
		// on to the next line where the panel ends: the last one was cut off at its edge
		auto const label{format(STR_C("%d x %d km##areasquare"), side, side)};
		same_line_if_fits(label.c_str());
		if (ImGui::SmallButton(label.c_str()))
		{
			// the area there is, drawn with care, or one this large, replaced only with a yes
			m_area_square = side;
			if (area.empty() && side < 10)
				area_square(side);
			else
				ImGui::OpenPopup("##areasquare");
		}
		if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled))
			ImGui::SetTooltip("%s", located ? format(STR_C("The range of the photos a square of %d x %d km, the camera in its middle"), side, side).c_str() : STR_C("Enter the origin of this scenery first"));
	}
	ImGui::EndDisabled();
	render_area_square_popup();
}

// how much of the area is downloaded and the terrain made of it
void editor_mode::render_area_progress(editor_orthophoto::statistics const &Stats)
{
	ImGui::Text(STR_C("Area: %d of %d tiles in the cache, %d failed"), Stats.area_cached, Stats.area_tiles, Stats.area_failed);
	ImGui::SameLine();
	if (ImGui::SmallButton(m_area_paused ? STR_C("Resume") : STR_C("Pause")))
	{
		m_area_paused = false == m_area_paused;
		m_orthophoto.area_paused(m_area_paused);
		terrainModel->Model().prefetch_paused(m_area_paused);
	}
	item_tooltip("Pause: the photos and the terrain model of the area aren't downloaded and its terrain isn't made until Resume; what is in the cache stays");
	if (auto const terrain{terrainModel->Model().prefetched()}; terrain.total > 0)
	{
		ImGui::Text(STR_C("Terrain model: %d of %d squares in the cache, %d failed"), terrain.cached, terrain.total, terrain.failed);
		// the ones there are only looked up again
		if (terrain.failed > 0)
		{
			ImGui::SameLine();
			if (ImGui::SmallButton((std::string{STR_C("Retry")} + "##terrainarea").c_str()))
				terrainModel->RetryArea();
			item_tooltip("The squares of the terrain model of the area which failed are asked for again");
		}
	}
	auto &model{EditorSettings.terrain_model()};
	// as it is for the scenery open: off after the answer Without terrain, and ticked, on again and kept so in the settings
	if (bool area{terrainModel->IsAreaOn()}; ImGui::Checkbox(STR_C("The terrain of the scenery around the camera"), &area))
	{
		terrainModel->SetDeclined(false);
		model.area = area;
		EditorSettings.save();
	}
	if (ImGui::IsItemHovered())
		ImGui::SetTooltip("%s", STR_C("Makes the terrain from the terrain model within the area, around the camera wherever it goes,\n"
		                              "a chunk at a time while the editor is idle. The terrain there is already isn't touched.\n"
		                              "The chunks made wait in memory until the scenery is saved (Ctrl+S)."));
	if (terrainModel->IsAreaOn() && terrainModel->AreaMade() > 0)
	{
		ImGui::SameLine();
		ImGui::TextDisabled("%s", format(STR_P("%zu chunk made", "%zu chunks made", terrainModel->AreaMade()), terrainModel->AreaMade()).c_str());
	}
}

void editor_mode::render_download_area_ui(editor_orthophoto::statistics const &Stats)
{
	auto const &drawing{m_area_drawing};
	ImGui::TextUnformatted(STR_C("Download area"));
	if (ImGui::IsItemHovered())
		ImGui::SetTooltip("%s", STR_C("A polygon drawn on the map: what the settings ask for inside it, the orthophoto and the terrain model,\n"
		                              "goes to the disk cache in the background, and nothing outside it is downloaded, also around the camera"));
	if (drawing.active)
	{
		render_area_drawing();
		return;
	}
	auto const &area{m_orthophoto.area()};
	ImGui::PushTextWrapPos(0.0f);
	ImGui::TextDisabled("%s", area.empty() ? STR_C("None: the photos are downloaded around the camera, wherever it goes")
	                                       : STR_C("The aerial photos and the shape of the ground are downloaded only inside it; outside it there are none"));
	ImGui::PopTextWrapPos();
	if (ImGui::Button(area.empty() ? STR_C("Draw on the map") : STR_C("Draw again")))
		area_start();
	item_tooltip("Turns the top view and the orthophoto on; the points of the area are clicked in the view, the points of the area there is can be moved");
	if (false == area.empty())
	{
		ImGui::SameLine();
		if (ImGui::Button(STR_C("Remove")))
			m_orthophoto.area({});
		if (ImGui::IsItemHovered())
			ImGui::SetTooltip("%s", STR_C("No range: the photos around the camera, wherever it goes. The photos downloaded already stay on the disk"));
	}
	render_area_squares();
	if (area.empty())
		return;
	render_area_progress(Stats);
}

void editor_mode::render_empty_scenery_hint() const
{
	// the panel of the empty scenery of the tracks shown, in this frame or the last: it says the same
	if (m_lay.active || m_terrain_open || terrainModel->IsOffering() || m_streamer.resident() > 0 || ImGui::IsPopupOpen(nullptr, ImGuiPopupFlags_AnyPopupId) || ImGui::GetFrameCount() - m_empty_hint_frame <= 1)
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
		ImGui::TextColored(ui_style::Ink(ImVec4(1.0f, 0.8f, 0.35f, 1.0f)), "%s", STR_C("The camera is outside the range: no aerial photos and no terrain model here"));
		ImGui::SameLine();
		if (ImGui::SmallButton(orthophoto_settings_open() ? STR_C("Draw the range again") : STR_C("Range settings...")))
		{
			if (orthophoto_settings_open())
				area_start();
			else
				m_orthophoto_window = true;
		}
		if (ImGui::IsItemHovered())
			ImGui::SetTooltip("%s", STR_C("The range is the download area in View > Map and underlay > Orthophoto settings...; drawn again it can take this place in"));
		ImGui::SameLine();
		if (ImGui::SmallButton("x##outsidearea"))
			m_outside_area_closed = true;
		if (ImGui::IsItemHovered())
			ImGui::SetTooltip("%s", STR_C("Hidden until the camera is back inside the range and out again"));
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
