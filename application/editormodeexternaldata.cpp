/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// external data, the first page of GeoTools: what comes from the internet, the aerial photos and the terrain model of geoportal.gov.pl.
// Everything about them is set here and only here: where the scenery lies, the area they're downloaded in, what is downloaded by
// itself; how far it got and what holds it. The other fields of work lead here

#include "stdafx.h"
#include "application/editormode.h"
#include "application/editormodeshared.h"
#include "application/editormodeterrainmodel.h"
#include "application/editoruilayer.h"
#include "application/editorprojection.h"
#include "editor/editorForeign.hpp"
#include "editor/editorFormat.hpp"
#include "editor/editorGeometry.hpp"
#include "editor/editorSettings.hpp"
#include "utilities/Globals.h"
#include "utilities/translation.h"

#include "imgui/imgui.h"
#include <algorithm>
#include <array>
#include <cfloat>
#include <cmath>
#include <initializer_list>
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

std::string size_text(double const Megabytes)
{
	return Megabytes >= 1000.0 ? format("%.1f GB", Megabytes / 1000.0) : format("%.0f MB", std::max(1.0, Megabytes));
}

// a time to wait for as the user reads it: seconds, then minutes
std::string wait_text(double const Seconds)
{
	return Seconds < 90.0 ? format(STR_C("%.0f s"), std::ceil(Seconds)) : format(STR_C("%.0f min"), Seconds / 60.0);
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
		return format(STR_C("%s. The next try in %s"), download_fault_text(Progress.error).c_str(), wait_text(Progress.retry_in).c_str());
	default:
		return {};
	}
}

void wrapped(ImVec4 const &Colour, std::string const &Text)
{
	ImGui::PushStyleColor(ImGuiCol_Text, ui_style::Ink(Colour));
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

bool editor_mode::external_data_open() const
{
	return m_geotools_open && m_geotools_page == geotools_page::external;
}

void editor_mode::open_external_data()
{
	load_orthophoto_settings();
	choose_work_area(work_area::geotools);
	choose_geotools_page(geotools_page::external);
}

editor_download::report editor_mode::photos_download() const
{
	auto const progress{m_orthophoto.stats().area};
	editor_download::circumstances const around{editor_orthophoto::can_download(), EditorSettings.downloads().photos, scenery_placed(), false == m_orthophoto.area().empty()};
	return {editor_download::condition_of(around, progress), progress};
}

std::string editor_mode::download_trouble() const
{
	for (auto const &[condition, progress] : {photos_download(), terrainModel->Download()})
		if (auto const told{trouble_text(condition, progress)}; false == told.empty() && in_trouble(condition))
			return told;
	return {};
}

void editor_mode::draw_download_mark(ImVec2 const &Low, ImVec2 const &High) const
{
	auto const done{downloaded(photos_download().progress, terrainModel->Download().progress)};
	auto *list{ImGui::GetWindowDrawList()};
	auto const trouble{false == download_trouble().empty()};
	if (done.has_value() && *done < 1.0f)
		list->AddRectFilled(Low, ImVec2(Low.x + (High.x - Low.x) * *done, Low.y + 3.0f), ImGui::GetColorU32(trouble ? colour_bad : colour_good));
	if (trouble)
		list->AddCircleFilled(ImVec2(High.x - 9.0f, Low.y + 11.0f), 4.5f, ImGui::GetColorU32(colour_bad));
}

void editor_mode::render_external_data()
{
	load_orthophoto_settings();
	step_heading(1, STR_C("Where the scenery lies"));
	terrainModel->RenderLocation();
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
	auto const sheets{terrainModel->Model().sheets()};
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
	auto const terrain{terrainModel->Download()};
	auto const done{downloaded(photos.progress, terrain.progress)};
	if (done.has_value() && *done >= 1.0f)
		ImGui::TextColored(ui_style::Ink(colour_good), "%s", STR_C("Downloaded"));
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
	if (photos.progress.failed + terrain.progress.failed == 0)
		return;
	if (ImGui::SmallButton(STR_C("Try again now")))
	{
		m_orthophoto.retry_failed();
		terrainModel->RetryArea();
	}
	item_tooltip("What the service didn't give is asked for again at once, rather than after a while");
}

void editor_mode::render_external_more()
{
	render_exact_place();
	ImGui::BeginDisabled(false == terrainModel->IsWanted());
	// as it is for the scenery open: the terrain of the first track laid turns it on for this scenery alone
	if (auto around{terrainModel->IsAreaOn()}; ImGui::Checkbox(STR_C("Make the terrain of the scenery around the camera"), &around))
	{
		terrainModel->SetDeclined(false);
		EditorSettings.terrain_model().area = around;
		EditorSettings.save();
	}
	item_tooltip("Within the area, wherever the camera goes, while the editor is idle. The terrain there is already isn't touched.\n"
	             "What's made waits in memory until the scenery is saved (Ctrl+S)");
	ImGui::EndDisabled();
	ImGui::BeginDisabled(terrainModel->IsBusy() || false == scenery_placed());
	if (ImGui::Button(STR_C("Make it around the camera now")))
	{
		terrainModel->Locate();
		terrainModel->Make(terrainModel->KeysAround());
	}
	item_tooltip("At once, within the area, about 1 km around the camera; the terrain there is already stays as it is");
	ImGui::EndDisabled();
	ImGui::BeginDisabled(false == terrainModel->IsWanted());
	if (auto grow{terrainModel->GrowsWhileLaying()}; ImGui::Checkbox(STR_C("Make the terrain under the tracks being laid"), &grow))
	{
		terrainModel->SetGrowsWhileLaying(grow);
		EditorSettings.terrain_while_laying(grow);
		EditorSettings.save();
	}
	item_tooltip("Where the terrain of the scenery ends, it's made around the cursor as the tracks are laid; the terrain there is already isn't touched");
	ImGui::EndDisabled();
	terrainModel->RenderRemake();
	ImGui::Separator();
	render_orthophoto_ui();
	ImGui::TextDisabled("%s", STR_C("Aerial photos and terrain model: GUGiK, geoportal.gov.pl"));
	// outside Poland: the sources of editor/foreign_sources.txt they came from
	for (auto const kind : {editor_foreign::kind::ortho, editor_foreign::kind::terrain})
		if (auto const credits{editor_foreign::credits(kind)}; false == credits.empty())
			ImGui::TextDisabled(STR_C("Outside Poland: %s"), credits.c_str());
}

void editor_mode::render_exact_place()
{
	auto const open{ImGui::TreeNode(STR_C("Exact coordinates"))};
	item_tooltip("The point 0,0,0 of the scenery as numbers, to the centimetre");
	if (false == open)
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
		terrainModel->PlaceScenery({m_orthophoto_origin_edit.y, m_orthophoto_origin_edit.x});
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
			area_start();
		item_tooltip("Without it the photos come only around the camera");
		return;
	}
	auto const size{geometry::polygon_area(area) / 1.0e6};
	auto const &wanted{EditorSettings.downloads()};
	auto const photos{photos_size + (m_orthophoto.settings().hires ? fine_photos_size : 0.0)};
	auto const taken{size * ((wanted.photos ? photos : 0.0) + (wanted.terrain ? terrain_size : 0.0))};
	ImGui::AlignTextToFramePadding();
	ImGui::Text(STR_C("%.1f sq km, about %s on the disk"), size, size_text(taken).c_str());
	item_tooltip("Nothing outside the area is downloaded, around the camera either. It's kept in the scenery, save it (Ctrl+S)");
	ImGui::SameLine();
	if (ImGui::SmallButton((std::string{STR_C("Change...")} + "##area").c_str()))
		area_start();
	item_tooltip("Opens the map with the corners of the area, to be dragged or clicked anew");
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
		item_tooltip("A square around the point 0,0,0 of the scenery, the cross on the map");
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
	item_tooltip("The area is taken and its download begins; Enter does the same");
	ImGui::SameLine();
	auto const cancelled{ImGui::Button(STR_C("Cancel"), ImVec2(0.0f, tall_button_height()))};
	item_tooltip("The area there was stays; Esc does the same");
	if (cancelled)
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
		auto const credit{editor_map::credit()};
		ImGui::TextDisabled("%s", credit.empty() ? STR_C("Map: (c) OpenStreetMap contributors, served by geoportal.gov.pl") : credit.c_str());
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
	if (false == config.hires)
		wrapped(ImGui::GetStyleColorVec4(ImGuiCol_TextDisabled), STR("With the view zoomed in to 15 cm a pixel they come by themselves next to the camera"));
}

void editor_mode::render_external_terrain()
{
	auto wanted{terrainModel->IsWanted()};
	ImGui::AlignTextToFramePadding();
	if (ImGui::Checkbox(STR_C("Real terrain"), &wanted))
		terrainModel->SetWanted(wanted);
	item_tooltip("Off: no terrain is made by itself");
	beside_switch(wanted);
	terrainModel->RenderYears();
	ImGui::EndDisabled();
	terrainModel->RenderYearState();
}

void editor_mode::draw_terrain_sheets() const
{
	auto const &years{terrainModel->Years()};
	auto const shown{std::ranges::find_if(years.surveys, [&years](editor_sheets::survey const &Survey) { return years.pointed >= 0 ? &Survey == &years.surveys[static_cast<std::size_t>(years.pointed)] : Survey.name() == years.chosen; })};
	if (shown == years.surveys.end())
		return;
	auto const states{terrainModel->Model().sheets()};
	// while a year is being chosen, or its sheets are on their way: with all of them there they'd only be in the way
	if (years.pointed < 0 && std::ranges::all_of(states, [](auto const &Sheet) { return Sheet.second == editor_nmt::sheet_state::stored; }))
		return;
	screen_projection const projection;
	auto *drawlist{ImGui::GetBackgroundDrawList()};
	auto const cursor{std::as_const(*this).cursor_ground()};
	auto const pointed{m_orthophoto.to_puwg({cursor.x, cursor.z})};
	auto const over_view{false == ImGui::GetIO().WantCaptureMouse};
	auto const state_of = [&states](editor_sheets::sheet const &Sheet) {
		auto const found{states.find(Sheet.file())};
		return found == states.end() ? editor_nmt::sheet_state::waiting : found->second;
	};
	// the sheets share their edges: the one being downloaded over those there already, and these over the ones which wait
	std::vector<editor_sheets::sheet const *> order;
	for (auto const state : {editor_nmt::sheet_state::waiting, editor_nmt::sheet_state::stored, editor_nmt::sheet_state::running})
		for (auto const &sheet : shown->sheets)
			if (state_of(sheet) == state)
				order.push_back(&sheet);
	for (auto const *item : order)
	{
		auto const &sheet{*item};
		auto const state{state_of(sheet)};
		auto colour{IM_COL32(255, 200, 80, 210)};
		if (state == editor_nmt::sheet_state::stored)
			colour = IM_COL32(110, 220, 125, 210);
		else if (state == editor_nmt::sheet_state::running)
			colour = IM_COL32(90, 170, 255, 230);
		auto const under{over_view && geometry::point_in_polygon(sheet.outline, pointed)};
		for (std::size_t i = 0; i < sheet.outline.size(); ++i)
			projection.line(drawlist, area_point(m_orthophoto.to_world(sheet.outline[i])), area_point(m_orthophoto.to_world(sheet.outline[(i + 1) % sheet.outline.size()])), colour, under ? 3.5f : 1.5f);
		if (under)
			ImGui::SetTooltip(STR_C("Sheet %s\n%d, %s, error %.2f m"), sheet.name.c_str(), sheet.year, sheet.laser ? STR_C("laser") : STR_C("aerial photos"), sheet.error);
	}
}
