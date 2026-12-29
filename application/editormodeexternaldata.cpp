/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// external data (F6): the field of work of what comes from the internet, the aerial photos and the terrain model of geoportal.gov.pl.
// Everything about them is set here and only here: where the scenery lies, the area they're downloaded in, what is downloaded by
// itself; how far it got and what holds it. The other fields of work lead here

#include "stdafx.h"
#include "application/editormode.h"
#include "application/editormodeshared.h"
#include "application/editoruilayer.h"
#include "application/editorprojection.h"
#include "editor/editorFormat.hpp"
#include "editor/editorGeometry.hpp"
#include "editor/editorSettings.hpp"
#include "utilities/Globals.h"
#include "utilities/Logs.h"
#include "utilities/translation.h"

#include "imgui/imgui.h"
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace
{

using editor_download::condition;

ImVec4 constexpr colour_good{0.45f, 0.85f, 0.5f, 1.0f};
ImVec4 constexpr colour_wait{1.0f, 0.8f, 0.35f, 1.0f};
ImVec4 constexpr colour_bad{1.0f, 0.5f, 0.35f, 1.0f};

// MB of the disk cache a square kilometre takes, as measured on the caches there are: the photos of 25 cm, those of 6 cm beside
// them, the terrain model at 1 m
double constexpr photos_size{4.0};
double constexpr fine_photos_size{52.0};
double constexpr terrain_size{4.0};

// some of the points of the chunk, before what was shaped on them. Without its edges, which are shared: they change with the chunk beside
std::vector<glm::dvec3> points_inside(heightmap::chunk_data const &Chunk)
{
	auto const &ground{Chunk.base.empty() ? Chunk.heights : Chunk.base};
	auto const low{Chunk.corner()};
	auto const step{std::max(1, Chunk.cells / 25)};
	std::vector<glm::dvec3> result;
	for (int z = step; z < Chunk.cells; z += step)
		for (int x = step; x < Chunk.cells; x += step)
			result.emplace_back(low.x + x * Chunk.spacing(), ground[static_cast<std::size_t>(z) * Chunk.side() + x], low.y + z * Chunk.spacing());
	return result;
}

ImU32 sheet_colour(editor_nmt::sheet_state const State)
{
	using enum editor_nmt::sheet_state;
	if (State == stored)
		return IM_COL32(110, 220, 125, 210);
	if (State == running)
		return IM_COL32(90, 170, 255, 230);
	return IM_COL32(255, 200, 80, 210);
}

// the sheets with their states in the order they're drawn in. They share their edges: the one being downloaded over those there
// already, and these over the ones which wait
std::vector<std::pair<editor_sheets::sheet const *, editor_nmt::sheet_state>> sheets_in_order(std::vector<editor_sheets::sheet> const &Sheets, editor_nmt::sheet_states const &States)
{
	using enum editor_nmt::sheet_state;
	std::vector<std::pair<editor_sheets::sheet const *, editor_nmt::sheet_state>> result;
	for (auto const &sheet : Sheets)
	{
		auto const found{States.find(sheet.file())};
		result.emplace_back(&sheet, found == States.end() ? waiting : found->second);
	}
	auto const rank = [](auto const &Entry) {
		if (Entry.second == waiting)
			return 0;
		return Entry.second == stored ? 1 : 2;
	};
	std::ranges::stable_sort(result, {}, rank);
	return result;
}

std::string size_text(double const Megabytes)
{
	return Megabytes >= 1000.0 ? format("%.1f GB", Megabytes / 1000.0) : format("%.0f MB", std::max(1.0, Megabytes));
}

// a time to wait for as the user reads it: seconds, then minutes
std::string wait_text(double const Seconds)
{
	return Seconds < 90.0 ? format(STR_C("%.0f s"), std::ceil(Seconds)) : format(STR_C("%.0f min"), Seconds / 60.0);
}

std::string fault_text(std::string const &Error)
{
	using enum editor_download::fault;
	switch (editor_download::fault_of(Error))
	{
	case timeout:
		return STR("geoportal.gov.pl doesn't answer in time");
	case connection:
		return STR("no connection with geoportal.gov.pl, check the internet");
	case service:
		return STR("geoportal.gov.pl answers with an error");
	case disk:
		return STR("the files can't be written, check the room on the disk");
	default:
		return {};
	}
}

bool in_trouble(condition const Condition)
{
	return Condition == condition::held || Condition == condition::retrying || Condition == condition::outside;
}

// what's wrong with a download; empty: nothing the user has to know of
std::string trouble_text(condition const Condition, editor_download::progress const &Progress)
{
	using enum condition;
	switch (Condition)
	{
	case no_client:
		return STR("This build of the simulator can't download anything");
	case outside:
		return STR("The area lies outside Poland, choose another one");
	case held:
	case retrying:
		return format(STR_C("%s. The next try in %s"), fault_text(Progress.error).c_str(), wait_text(Progress.retry_in).c_str());
	default:
		return {};
	}
}

void wrapped(ImVec4 const &Colour, std::string const &Text)
{
	ImGui::PushStyleColor(ImGuiCol_Text, Colour);
	ImGui::TextWrapped("%s", Text.c_str());
	ImGui::PopStyleColor();
}

// what's chosen of a download, beside its switch
void beside_switch(bool const On)
{
	ImGui::SameLine(std::round(ImGui::GetContentRegionAvail().x * 0.42f));
	ImGui::SetNextItemWidth(-FLT_MIN);
	ImGui::BeginDisabled(false == On);
}

} // namespace

bool editor_mode::scenery_placed() const
{
	auto const &config{m_orthophoto.settings()};
	return config.north != 0.0 || config.east != 0.0;
}

void editor_mode::open_external_data()
{
	choose_work_area(work_area::external);
}

void editor_mode::change_place()
{
	load_orthophoto_settings();
	open_external_data();
	if (false == scenery_placed())
		return;
	auto const &config{m_orthophoto.settings()};
	glm::dvec2 const point{config.east, config.north};
	auto const degrees{editor_geo::to_degrees(point)};
	m_nmt_map.pick(point);
	m_nmt_map.show(point, 8.0);
	std::snprintf(m_nmt_state.place, sizeof(m_nmt_state.place), "%.6f, %.6f", degrees.x, degrees.y);
	m_nmt_state.moving = true;
}

void editor_mode::update_downloads()
{
	auto const &wanted{std::as_const(EditorSettings).downloads()};
	m_orthophoto.area_download(wanted.photos);
	// the area is in PUWG 1992 already, so the model needs neither the scenery placed nor its terrain begun
	update_terrain_years();
	auto const area{wanted.terrain ? m_orthophoto.area() : std::vector<glm::dvec2>{}};
	if (area != m_nmt_prefetched)
	{
		m_nmt_prefetched = area;
		m_nmt.prefetch(area);
		// the terrain around the camera looked at again within the new area
		m_area_terrain.listed = false;
		m_area_terrain.empty.clear();
	}
	if (false == area.empty())
		m_nmt.prefetch_focus(m_orthophoto.to_puwg({Camera.Pos.x, Camera.Pos.z}));
}

editor_mode::download_report editor_mode::photos_download() const
{
	auto const progress{m_orthophoto.stats().area};
	editor_download::circumstances const around{editor_orthophoto::can_download(), std::as_const(EditorSettings).downloads().photos, scenery_placed(), false == m_orthophoto.area().empty()};
	return {editor_download::condition_of(around, progress), progress};
}

editor_mode::download_report editor_mode::terrain_download() const
{
	auto const progress{m_nmt.prefetched()};
	editor_download::circumstances const around{editor_nmt::can_download(), std::as_const(EditorSettings).downloads().terrain, scenery_placed(), false == m_orthophoto.area().empty()};
	return {editor_download::condition_of(around, progress), progress};
}

void editor_mode::draw_download_mark(ImVec2 const &Low, ImVec2 const &High, bool const Hovered, char const *Tooltip) const
{
	auto const photos{photos_download()};
	auto const terrain{terrain_download()};
	auto const done{downloaded(photos.progress, terrain.progress)};
	auto *list{ImGui::GetWindowDrawList()};
	auto const trouble{in_trouble(photos.condition) || in_trouble(terrain.condition)};
	if (done.has_value() && *done < 1.0f)
	{
		auto const colour{ImGui::GetColorU32(trouble ? colour_bad : colour_good)};
		list->AddRectFilled(Low, ImVec2(Low.x + (High.x - Low.x) * *done, Low.y + 3.0f), colour);
	}
	if (trouble)
		list->AddCircleFilled(ImVec2(High.x - 9.0f, Low.y + 11.0f), 4.5f, ImGui::GetColorU32(colour_bad));
	if (false == Hovered)
		return;
	auto text{std::string{Tooltip}};
	for (auto const &report : {photos, terrain})
		if (auto const told{trouble_text(report.condition, report.progress)}; false == told.empty())
		{
			text += "\n" + told;
			break;
		}
	ImGui::SetTooltip("%s", text.c_str());
}

void editor_mode::render_external_data()
{
	load_orthophoto_settings();
	render_external_place();
	render_external_area();
	step_heading(3, STR_C("What to download"));
	render_external_photos();
	render_external_terrain();
	ImGui::Spacing();
	render_external_state();
	ImGui::Spacing();
	if (ImGui::CollapsingHeader(STR_C("More settings")))
		render_external_more();
}

float editor_mode::terrain_fraction(editor_download::progress const &Progress) const
{
	if (Progress.total == 0)
		return 1.0f;
	auto const squares{static_cast<float>(Progress.stored) / static_cast<float>(Progress.total)};
	// of a year chosen the sheets come first, for minutes, and the squares are made of them at the end
	auto const sheets{m_nmt.sheets()};
	if (sheets.empty())
		return squares;
	auto const stored{std::ranges::count_if(sheets, [](auto const &Sheet) { return Sheet.second == editor_nmt::sheet_state::stored; })};
	return std::max(squares, 0.95f * static_cast<float>(stored) / static_cast<float>(sheets.size()));
}

std::optional<float> editor_mode::downloaded(editor_download::progress const &Photos, editor_download::progress const &Terrain) const
{
	auto const photos{Photos.total > 0 ? static_cast<float>(Photos.stored) / static_cast<float>(Photos.total) : 1.0f};
	auto const terrain{terrain_fraction(Terrain)};
	if (Photos.total == 0 && Terrain.total == 0)
		return std::nullopt;
	if (Photos.total == 0)
		return terrain;
	return Terrain.total == 0 ? photos : 0.5f * (photos + terrain);
}

void editor_mode::render_external_state()
{
	auto const photos{photos_download()};
	auto const terrain{terrain_download()};
	auto const done{downloaded(photos.progress, terrain.progress)};
	if (done.has_value() && *done >= 1.0f)
		ImGui::TextColored(colour_good, "%s", STR_C("Downloaded"));
	else if (done.has_value())
		ImGui::ProgressBar(*done, ImVec2(-FLT_MIN, 0.0f), format(STR_C("Downloading %.0f%%"), std::floor(100.0f * *done)).c_str());
	auto const &told{in_trouble(photos.condition) || photos.condition == condition::no_client ? photos : terrain};
	auto const text{trouble_text(told.condition, told.progress)};
	if (text.empty())
		return;
	wrapped(colour_bad, text);
	// what the service said, for a report
	if (false == told.progress.error.empty() && ImGui::IsItemHovered())
		ImGui::SetTooltip("%s", told.progress.error.substr(0, 300).c_str());
	if (photos.progress.failed + terrain.progress.failed > 0 && ImGui::SmallButton(STR_C("Try again now")))
	{
		m_orthophoto.retry_failed();
		m_nmt.prefetch_retry();
	}
}

void editor_mode::render_external_more()
{
	render_exact_place();
	auto config{m_orthophoto.settings()};
	if (render_photo_year(config))
	{
		m_orthophoto.settings(config);
		save_orthophoto_settings();
	}
	ImGui::BeginDisabled(false == EditorSettings.downloads().terrain);
	auto &model{EditorSettings.terrain_model()};
	if (ImGui::Checkbox(STR_C("Make the terrain of the scenery around the camera"), &model.area))
		EditorSettings.save();
	item_tooltip("Within the area, wherever the camera goes, while the editor is idle. The terrain there is already isn't touched.\n"
	             "What's made waits in memory until the scenery is saved (Ctrl+S)");
	ImGui::EndDisabled();
	ImGui::BeginDisabled(nmt_busy() || false == scenery_placed());
	if (ImGui::Button(STR_C("Make it around the camera now")))
	{
		nmt_locate();
		nmt_make(nmt_keys_around());
	}
	item_tooltip("At once, within the area, about 1 km around the camera; the terrain there is already stays as it is");
	ImGui::EndDisabled();
	ImGui::BeginDisabled(false == EditorSettings.downloads().terrain);
	if (ImGui::Checkbox(STR_C("Make the terrain under the tracks being laid"), &m_nmt_state.grow))
	{
		EditorSettings.terrain_while_laying(m_nmt_state.grow);
		EditorSettings.save();
	}
	item_tooltip("Where the terrain of the scenery ends, it's made around the cursor as the tracks are laid; the terrain there is already isn't touched");
	ImGui::EndDisabled();
	render_terrain_remake();
	render_orthophoto_ui();
	ImGui::TextDisabled("%s", STR_C("Aerial photos and terrain model: GUGiK, geoportal.gov.pl"));
}

void editor_mode::render_external_place()
{
	auto &state{m_nmt_state};
	step_heading(1, STR_C("Where the scenery lies"));
	if (false == scenery_placed() || state.moving)
	{
		if (render_nmt_place(state.moving, true))
			state.moving = false;
	}
	else
	{
		auto const &config{m_orthophoto.settings()};
		auto const degrees{editor_geo::to_degrees({config.east, config.north})};
		ImGui::AlignTextToFramePadding();
		ImGui::Text(STR_C("%.5f N, %.5f E"), degrees.x, degrees.y);
		ImGui::SameLine();
		ImGui::BeginDisabled(nmt_busy());
		if (ImGui::SmallButton(STR_C("Change...")))
			change_place();
		ImGui::EndDisabled();
	}
	// the place the scenery file itself gives is offered while another one, or none, is in use
	auto const &config{m_orthophoto.settings()};
	if (m_georeference && (config.north != m_georeference_origin.x || config.east != m_georeference_origin.y))
	{
		ImGui::TextWrapped(STR_C("The scenery file gives another place: X %.0f, Y %.0f"), m_georeference_origin.x, m_georeference_origin.y);
		if (ImGui::SmallButton(STR_C("Use it")))
		{
			nmt_place_scenery({m_georeference_origin.y, m_georeference_origin.x});
			state.moving = false;
		}
	}
}

void editor_mode::render_exact_place()
{
	if (false == ImGui::TreeNode(STR_C("Exact coordinates")))
		return;
	// applied once editing ends, so half-typed numbers don't trigger downloads; geodetic convention: X grows north, Y grows east
	ImGui::SetNextItemWidth(160.0f);
	ImGui::InputDouble(STR_C("X (northing, m)"), &m_orthophoto_origin_edit.x, 0.0, 0.0, "%.2f");
	auto edited{ImGui::IsItemDeactivatedAfterEdit()};
	item_tooltip("PUWG 1992 (EPSG:2180): the coordinate system of the maps of Poland, in metres; the numbers as on geoportal.gov.pl");
	ImGui::SetNextItemWidth(160.0f);
	ImGui::InputDouble(STR_C("Y (easting, m)"), &m_orthophoto_origin_edit.y, 0.0, 0.0, "%.2f");
	edited = ImGui::IsItemDeactivatedAfterEdit() || edited;
	item_tooltip("PUWG 1992 (EPSG:2180): the coordinate system of the maps of Poland, in metres; the numbers as on geoportal.gov.pl");
	// both of them: with one alone the scenery would lie nowhere
	if (edited && m_orthophoto_origin_edit.x != 0.0 && m_orthophoto_origin_edit.y != 0.0)
	{
		nmt_place_scenery({m_orthophoto_origin_edit.y, m_orthophoto_origin_edit.x});
		m_nmt_state.moving = false;
	}
	ImGui::TreePop();
}

void editor_mode::render_external_area()
{
	step_heading(2, STR_C("Download area"));
	auto const quiet{ImGui::GetStyleColorVec4(ImGuiCol_TextDisabled)};
	if (m_area_drawing.active)
	{
		wrapped(quiet, STR("Chosen on the map now, in its window"));
		return;
	}
	auto const &area{m_orthophoto.area()};
	if (false == scenery_placed())
	{
		wrapped(quiet, STR("First show where the scenery lies: step 1"));
		return;
	}
	if (area.empty())
	{
		if (main_button(STR_C("Choose on the map"), ImVec2(-FLT_MIN, tall_button_height())))
			area_start(false);
		item_tooltip("Without it the photos come only around the camera");
		return;
	}
	auto const size{geometry::polygon_area(area) / 1.0e6};
	auto const &wanted{std::as_const(EditorSettings).downloads()};
	auto const photos{photos_size + (m_orthophoto.settings().hires ? fine_photos_size : 0.0)};
	auto const taken{size * ((wanted.photos ? photos : 0.0) + (wanted.terrain ? terrain_size : 0.0))};
	ImGui::AlignTextToFramePadding();
	ImGui::Text(STR_C("%.1f sq km, about %s on the disk"), size, size_text(taken).c_str());
	item_tooltip("Nothing outside the area is downloaded, around the camera either. It's kept in the scenery, save it (Ctrl+S)");
	ImGui::SameLine();
	if (ImGui::SmallButton((std::string{STR_C("Change...")} + "##area").c_str()))
		area_start(false);
}

void editor_mode::render_area_drawing()
{
	auto &points{m_area_drawing.points};
	auto const problem{area_problem()};
	if (points.empty())
		wrapped(colour_wait, STR("Click the corners of the area around the line, or take a square:"));
	else if (problem.empty())
		ImGui::Text(STR_C("%.1f sq km. The corners can be dragged"), geometry::polygon_area(points) / 1.0e6);
	else
		wrapped(points.size() < 3 ? colour_wait : colour_bad, problem);
	// squares around the point 0,0,0 of the scenery, the cross on the map
	for (auto const side : {1, 2, 5, 10})
	{
		if (ImGui::Button(format("%d x %d km", side, side).c_str()))
		{
			auto const half{side * 500.0};
			points = {{-half, -half}, {half, -half}, {half, half}, {-half, half}};
			m_area_map.fit(m_orthophoto.to_puwg({half, -half}), m_orthophoto.to_puwg({-half, half}));
		}
		ImGui::SameLine();
	}
	ImGui::BeginDisabled(points.empty());
	if (ImGui::Button(STR_C("Clear")))
		points.clear();
	item_tooltip("The corners are taken off the map, to click them anew");
	ImGui::EndDisabled();
	ImGui::BeginDisabled(false == problem.empty());
	if (main_button(STR_C("Done"), ImVec2(0.0f, tall_button_height())))
		area_finish(true);
	ImGui::EndDisabled();
	ImGui::SameLine();
	if (ImGui::Button(STR_C("Cancel"), ImVec2(0.0f, tall_button_height())))
	{
		area_finish(false);
		return;
	}
	if (m_orthophoto.area().empty())
		return;
	ImGui::SameLine();
	if (ImGui::Button(STR_C("Remove the area"), ImVec2(0.0f, tall_button_height())))
	{
		m_orthophoto.area({});
		area_finish(false);
	}
	item_tooltip("The photos come only around the camera then. What's downloaded already stays on the disk");
}

std::string editor_mode::area_problem() const
{
	auto const &points{m_area_drawing.points};
	if (points.size() < 3)
		return format(STR_C("Corners: %zu, at least 3 are needed"), points.size());
	if (geometry::polygon_crosses_itself(points))
		return STR("The edges cross each other: click the corners in turn around the area");
	return {};
}

void editor_mode::render_area_map()
{
	auto &drawing{m_area_drawing};
	if (false == drawing.active)
		return;
	auto const *viewport{ImGui::GetMainViewport()};
	ImVec2 const size{std::min(viewport->WorkSize.x * 0.7f, 1100.0f * Global.ui_scale), std::min(viewport->WorkSize.y * 0.8f, 850.0f * Global.ui_scale)};
	ImGui::SetNextWindowPos(ImVec2(viewport->WorkPos.x + viewport->WorkSize.x * 0.5f, viewport->WorkPos.y + viewport->WorkSize.y * 0.5f), ImGuiCond_Appearing, ImVec2(0.5f, 0.5f));
	ImGui::SetNextWindowSize(size, ImGuiCond_Appearing);
	bool open{true};
	if (ImGui::Begin((std::string{STR_C("Download area")} + "###areamap").c_str(), &open, ImGuiWindowFlags_NoCollapse | ImGuiWindowFlags_NoDocking | ImGuiWindowFlags_NoSavedSettings))
	{
		std::vector<glm::dvec2> corners;
		for (auto const &point : drawing.points)
			corners.push_back(m_orthophoto.to_puwg(point));
		m_area_map.outline(corners, false);
		m_area_map.corners(true);
		m_area_map.picking(false);
		// the cross: the point 0,0,0 of the scenery
		m_area_map.pick(m_orthophoto.to_puwg({0.0, 0.0}));
		auto const available{ImGui::GetContentRegionAvail()};
		auto const controls{ImGui::GetTextLineHeightWithSpacing() * 4.0f + tall_button_height() + ImGui::GetStyle().ItemSpacing.y * 2.0f};
		if (m_area_map.render({available.x, std::max(150.0f, available.y - controls)}))
			drawing.points.push_back(m_orthophoto.to_world(m_area_map.clicked()));
		if (auto const &change{m_area_map.changed()}; change.has_value() && change->index < drawing.points.size())
		{
			if (change->removed)
				drawing.points.erase(drawing.points.begin() + static_cast<std::ptrdiff_t>(change->index));
			else
				drawing.points[change->index] = m_orthophoto.to_world(change->to);
		}
		render_area_drawing();
		ImGui::SameLine();
		ImGui::AlignTextToFramePadding();
		ImGui::TextDisabled("%s", STR_C("Map: (c) OpenStreetMap contributors, served by geoportal.gov.pl"));
	}
	// the keys the window has taken from the editor, which has them otherwise
	auto const keys{ImGui::IsWindowFocused(ImGuiFocusedFlags_ChildWindows) && ImGui::GetIO().WantCaptureKeyboard && false == ImGui::GetIO().WantTextInput};
	ImGui::End();
	if (false == open || (keys && ImGui::IsKeyPressed(ImGuiKey_Escape, false)))
		area_finish(false);
	else if (keys && (ImGui::IsKeyPressed(ImGuiKey_Enter, false) || ImGui::IsKeyPressed(ImGuiKey_KeypadEnter, false)))
		area_finish(true);
	else if (keys && ImGui::IsKeyPressed(ImGuiKey_Backspace) && false == drawing.points.empty())
		drawing.points.pop_back();
}

void editor_mode::render_external_photos()
{
	auto &wanted{EditorSettings.downloads()};
	ImGui::AlignTextToFramePadding();
	if (ImGui::Checkbox(STR_C("Aerial photos"), &wanted.photos))
		EditorSettings.save();
	item_tooltip("Off: only the photos around the camera");
	beside_switch(wanted.photos);
	auto config{m_orthophoto.settings()};
	auto fine{config.hires ? 1 : 0};
	std::array const kinds{STR_C("Ordinary"), STR_C("Detailed (4K)")};
	if (ImGui::Combo("##photokind", &fine, kinds.data(), static_cast<int>(kinds.size())))
	{
		config.hires = fine != 0;
		m_orthophoto.settings(config);
		save_orthophoto_settings();
	}
	ImGui::EndDisabled();
	item_tooltip("Detailed photos take about 13 times as much room on the disk");
}

bool editor_mode::render_photo_year(editor_orthophoto::config &Config) const
{
	auto changed{false};
	// newest imagery, or the newest imagery taken up to the end of the selected year
	auto const thisyear = static_cast<int>(std::chrono::year_month_day{std::chrono::floor<std::chrono::days>(std::chrono::system_clock::now())}.year());
	auto const label{Config.year != 0 ? std::to_string(Config.year) : STR("Newest")};
	ImGui::SetNextItemWidth(120.0f);
	if (false == ImGui::BeginCombo(STR_C("Photo year"), label.c_str()))
		return false;
	if (ImGui::Selectable(STR_C("Newest"), Config.year == 0))
	{
		Config.year = 0;
		changed = true;
	}
	for (int year = thisyear; year >= editor_orthophoto::oldest_year; --year)
		if (ImGui::Selectable(std::to_string(year).c_str(), Config.year == year))
		{
			Config.year = year;
			changed = true;
		}
	ImGui::EndCombo();
	return changed;
}

void editor_mode::render_external_terrain()
{
	auto &wanted{EditorSettings.downloads()};
	ImGui::AlignTextToFramePadding();
	if (ImGui::Checkbox(STR_C("Real terrain"), &wanted.terrain))
		EditorSettings.save();
	item_tooltip("Off: no terrain is made by itself");
	beside_switch(wanted.terrain);
	render_terrain_years();
	ImGui::EndDisabled();
	render_terrain_year_state();
}

void editor_mode::update_terrain_years()
{
	auto &years{m_terrain_years};
	if (years.scenery != m_orthophoto_scenery)
	{
		years.scenery = m_orthophoto_scenery;
		years.chosen = std::as_const(EditorSettings).terrain_survey(years.scenery);
		m_nmt.survey(terrain_year(), nullptr);
		years.area.clear();
	}
	// the index is asked only when it's of use: a year is chosen, or the list is there to be looked at
	auto const &area{m_orthophoto.area()};
	if (false == years.chosen.empty() && years.taken && years.index.current() == editor_sheets::index::state::failed && ImGui::GetTime() >= years.retry_at)
		years.area.clear();
	if (area != years.area && (m_external_open || false == years.chosen.empty()))
	{
		years.area = area;
		years.surveys.clear();
		years.taken = false;
		// no squares of the new area made of the sheets listed for the one before
		if (false == years.chosen.empty())
			m_nmt.survey(terrain_year(), nullptr);
		years.index.look(area);
	}
	using enum editor_sheets::index::state;
	if (years.taken || years.index.current() == looking)
		return;
	years.taken = true;
	years.retry_at = ImGui::GetTime() + 60.0;
	years.surveys = years.index.surveys();
	WriteLog(format("Editor: NMT - the index of the sheets: %zu years for the area%s", years.surveys.size(), years.index.current() == failed ? (", error: " + years.index.error()).c_str() : ""), logtype::generic);
	if (false == years.chosen.empty())
		choose_terrain_year(years.chosen);
}

std::string editor_mode::terrain_year() const
{
	return m_orthophoto.area().empty() ? std::string{} : m_terrain_years.chosen;
}

void editor_mode::choose_terrain_year(std::string const &Name)
{
	auto &years{m_terrain_years};
	years.chosen = Name;
	auto const found{std::ranges::find_if(years.surveys, [&Name](editor_sheets::survey const &Survey) { return Survey.name() == Name; })};
	m_nmt.survey(terrain_year(), found == years.surveys.end() ? nullptr : std::make_shared<editor_sheets::survey const>(*found));
	// the squares of the area looked up again, of this model
	m_nmt_prefetched.clear();
	m_nmt.prefetch({});
	WriteLog("Editor: NMT - the terrain model " + (Name.empty() ? std::string{"of the service"} : "of the year " + Name), logtype::generic);
}

void editor_mode::render_terrain_years()
{
	auto &years{m_terrain_years};
	years.pointed = -1;
	auto const text_of = [](editor_sheets::survey const &Survey) { return format(STR_C("%d, grid %g m"), Survey.year, Survey.cell); };
	auto const used{std::ranges::find_if(years.surveys, [&years](editor_sheets::survey const &Survey) { return Survey.name() == years.chosen; })};
	auto const in_use{terrain_year()};
	auto label{in_use.empty() ? STR("Any year, the fastest") : in_use.substr(0, 4)};
	if (used != years.surveys.end())
		label = text_of(*used);
	auto const open{ImGui::BeginCombo("##terrainyear", label.c_str(), ImGuiComboFlags_HeightLarge)};
	if (false == open)
	{
		item_tooltip("The year the ground was measured in; for the terrain made from now on");
		return;
	}
	std::optional<std::string> wanted;
	if (ImGui::Selectable((std::string{STR_C("Any year, the fastest")} + format(STR_C(", grid %g m"), 1.0)).c_str(), years.chosen.empty()))
		wanted = "";
	auto const best{std::ranges::min_element(years.surveys, {}, &editor_sheets::survey::error)};
	for (std::size_t i = 0; i < years.surveys.size(); ++i)
	{
		auto const &survey{years.surveys[i]};
		auto text{text_of(survey) + format(STR_C(", error %.0f cm"), survey.error * 100.0) + (survey.laser ? STR(", laser") : STR(", from photos"))};
		if (&survey == &*best)
			text += STR(" - the most exact");
		if (survey.covered < 0.995)
			text += format(STR_C(" (%.0f%% of the area)"), survey.covered * 100.0);
		if (ImGui::Selectable((text + "##" + survey.name()).c_str(), survey.name() == years.chosen))
			wanted = survey.name();
		if (false == ImGui::IsItemHovered())
			continue;
		// its sheets are shown on the view meanwhile
		years.pointed = static_cast<int>(i);
		ImGui::SetTooltip(STR_C("To download: %s"), size_text(survey.megabytes()).c_str());
	}
	if (years.index.current() == editor_sheets::index::state::failed)
	{
		// asked for again as the list is opened
		if (ImGui::IsWindowAppearing())
			years.area.clear();
		ImGui::TextDisabled("%s", STR_C("The other years can't be read now"));
	}
	else if (years.index.current() == editor_sheets::index::state::looking)
		ImGui::TextDisabled("%s", STR_C("Looking for other years..."));
	else if (years.surveys.empty())
		ImGui::TextDisabled("%s", m_orthophoto.area().empty() ? STR_C("Other years: once the area is chosen") : STR_C("No other years here"));
	ImGui::EndCombo();
	if (false == wanted.has_value() || *wanted == years.chosen)
		return;
	choose_terrain_year(*wanted);
	EditorSettings.terrain_survey(years.scenery, *wanted);
	EditorSettings.save();
}

void editor_mode::render_terrain_year_state() const
{
	auto const &years{m_terrain_years};
	if (false == std::as_const(EditorSettings).downloads().terrain || terrain_year().empty())
		return;
	using enum editor_sheets::index::state;
	auto const state{years.index.current()};
	if (state == failed)
		wrapped(colour_bad, fault_text(years.index.error()));
	// nothing would come: another year has to be chosen
	else if (state == ready && years.taken && m_nmt.sheets().empty())
		wrapped(colour_wait, STR("This year isn't there for this area, choose another one"));
}

void editor_mode::draw_terrain_sheets() const
{
	auto const &years{m_terrain_years};
	auto const shown{std::ranges::find_if(years.surveys, [&years](editor_sheets::survey const &Survey) { return years.pointed >= 0 ? &Survey == &years.surveys[static_cast<std::size_t>(years.pointed)] : Survey.name() == years.chosen; })};
	if (shown == years.surveys.end())
		return;
	auto const states{m_nmt.sheets()};
	// while a year is being chosen, or its sheets are on their way: with all of them there they'd only be in the way
	if (years.pointed < 0 && std::ranges::all_of(states, [](auto const &Sheet) { return Sheet.second == editor_nmt::sheet_state::stored; }))
		return;
	screen_projection const projection;
	auto *drawlist{ImGui::GetBackgroundDrawList()};
	auto const cursor{std::as_const(*this).cursor_ground()};
	auto const pointed{m_orthophoto.to_puwg({cursor.x, cursor.z})};
	auto const over_view{false == ImGui::GetIO().WantCaptureMouse};
	for (auto const &[item, state] : sheets_in_order(shown->sheets, states))
	{
		auto const &sheet{*item};
		auto const colour{sheet_colour(state)};
		auto const under{over_view && geometry::point_in_polygon(sheet.outline, pointed)};
		for (std::size_t i = 0; i < sheet.outline.size(); ++i)
			projection.line(drawlist, area_point(m_orthophoto.to_world(sheet.outline[i])), area_point(m_orthophoto.to_world(sheet.outline[(i + 1) % sheet.outline.size()])), colour, under ? 3.5f : 1.5f);
		if (under)
			ImGui::SetTooltip(STR_C("Sheet %s\n%d, %s, error %.2f m"), sheet.name.c_str(), sheet.year, sheet.laser ? STR_C("laser") : STR_C("aerial photos"), sheet.error);
	}
}

std::string editor_mode::terrain_origin_text() const
{
	auto const *chunk{m_streamer.terrain_at(Camera.Pos.x, Camera.Pos.z)};
	if (chunk == nullptr)
		return {};
	auto const &data{chunk->data()};
	auto year{STR("not known")};
	if (data.origin == heightmap::origin_service)
		year = STR("no year chosen");
	else if (false == data.origin.empty())
		year = data.origin.substr(0, 4);
	return format(STR_C("The terrain under the camera: %s"), year.c_str()) + (data.by_hand ? STR(", changed by hand") : std::string{});
}

std::vector<heightmap::chunk_key> editor_mode::area_chunks() const
{
	auto low{m_orthophoto.to_world(m_orthophoto.area().front())};
	auto high{low};
	for (auto const &point : m_orthophoto.area())
	{
		auto const corner{m_orthophoto.to_world(point)};
		low = glm::min(low, corner);
		high = glm::max(high, corner);
	}
	auto const [west, north]{heightmap::chunk_at(low.x, low.y)};
	auto const [east, south]{heightmap::chunk_at(high.x, high.y)};
	std::vector<heightmap::chunk_key> result;
	for (int z = north; z <= south; ++z)
		for (int x = west; x <= east; ++x)
			if (auto const corner{heightmap::chunk_corner({x, z})}; in_download_area(corner, corner + glm::dvec2{heightmap::chunk_size}))
				result.emplace_back(x, z);
	return result;
}

void editor_mode::render_terrain_remake()
{
	if (auto const text{terrain_origin_text()}; false == text.empty())
		wrapped(ImGui::GetStyleColorVec4(ImGuiCol_TextDisabled), text);
	auto &remake{m_terrain_remake};
	// all of it on the disk first: it's done in a moment then, as one step to be taken back
	auto const ready{m_streamer.active() && false == nmt_busy() && terrain_download().condition == condition::complete};
	ImGui::BeginDisabled(false == ready);
	if (ImGui::Button(STR_C("Make the terrain anew of this year...")))
	{
		remake = {};
		remake.keys = area_chunks();
		ImGui::OpenPopup("##terrainremake");
	}
	ImGui::EndDisabled();
	if (false == ready && ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled))
		ImGui::SetTooltip("%s", STR_C("Once the terrain of this year is downloaded"));
	if (false == ImGui::BeginPopup("##terrainremake"))
		return;
	if (remake.next < remake.keys.size())
	{
		terrain_remake_look();
		ImGui::ProgressBar(static_cast<float>(remake.next) / static_cast<float>(remake.keys.size()), ImVec2(ImGui::GetFontSize() * 18.0f, 0.0f), STR_C("Looking at the terrain..."));
		ImGui::EndPopup();
		return;
	}
	ImGui::Text(STR_C("Chunks to be made anew: %zu"), remake.plain.size() + (remake.all ? remake.by_hand.size() : 0));
	if (false == remake.by_hand.empty())
	{
		ImGui::Text(STR_C("Changed by hand: %zu"), remake.by_hand.size());
		ImGui::Checkbox(STR_C("These too, what was done by hand is lost"), &remake.all);
	}
	ImGui::BeginDisabled(remake.plain.empty() && false == remake.all);
	if (main_button(STR_C("Make anew"), ImVec2(0.0f, tall_button_height())))
	{
		terrain_remake_start();
		ImGui::CloseCurrentPopup();
	}
	ImGui::EndDisabled();
	item_tooltip("Ctrl+Z takes it back");
	ImGui::SameLine();
	if (ImGui::Button(STR_C("Cancel"), ImVec2(0.0f, tall_button_height())))
		ImGui::CloseCurrentPopup();
	ImGui::EndPopup();
}

void editor_mode::terrain_remake_look()
{
	auto &remake{m_terrain_remake};
	nmt_locate();
	for (int looked = 0; looked < 8 && remake.next < remake.keys.size(); ++looked, ++remake.next)
	{
		auto const &key{remake.keys[remake.next]};
		auto const chunk{m_streamer.chunk(key)};
		if (chunk == nullptr)
			continue;
		auto plain{false == chunk->by_hand && false == chunk->origin.empty()};
		if (false == chunk->by_hand && chunk->origin.empty())
		{
			// made before it was kept where the terrain is of: told by its heights, by hand where that can't be
			plain = chunk->adjust.empty() && m_nmt.service_ground(points_inside(*chunk)).value_or(false);
		}
		(plain ? remake.plain : remake.by_hand).push_back(key);
	}
}

void editor_mode::terrain_remake_start()
{
	auto const &remake{m_terrain_remake};
	auto &state{m_nmt_state};
	auto keys{remake.plain};
	if (remake.all)
		keys.insert(keys.end(), remake.by_hand.begin(), remake.by_hand.end());
	// what was done before it is a step of its own
	terrain_history_step();
	state.made = 0;
	state.empty = 0;
	state.foreign = 0;
	state.fetch_most = 0;
	state.error.clear();
	state.run = false;
	state.grown = false;
	state.reshape = false;
	state.refill.insert(keys.begin(), keys.end());
	state.pending.insert(state.pending.end(), keys.begin(), keys.end());
	WriteLog(format("Editor: NMT - %zu chunks to be made anew of the terrain model %s, %zu changed by hand %s", keys.size(), m_terrain_years.chosen.c_str(), remake.by_hand.size(), remake.all ? "with them" : "left"), logtype::generic);
}
