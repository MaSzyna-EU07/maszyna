/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "launcher/scenery_wizard.h"
#include "application/application.h"
#include "application/editorsetupui.h"
#include "editor/editorFormat.hpp"
#include "editor/editorGeoMap.hpp"
#include "editor/editorGeometry.hpp"
#include "editor/editorOrthophoto.hpp"
#include "editor/editorPlaces.hpp"
#include "editor/project/projectFile.hpp"
#include "utilities/Globals.h"
#include "utilities/Logs.h"
#include "utilities/translation.h"
#include "rendering/renderer.h"
#include "utilities/utilities.h"
#include "world/scenarioindex.h"
#include "world/worldsource.h"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <ctime>
#include <filesystem>
#include <format>
#include <optional>
#include <sstream>
#include <string_view>

namespace
{

bool valid_name(std::string_view const Name)
{
	return false == Name.empty() && std::ranges::all_of(Name, [](char const Character) { return (Character >= 'a' && Character <= 'z') || (Character >= '0' && Character <= '9') || Character == '_' || Character == '-'; });
}

// the sides of the square around the centre offered, km
std::array<int, 4> constexpr sides{1, 2, 5, 10};
// km², above it the download is told to take long
double constexpr large_range{50.0};
// m a pixel: zoomed out more than this the centre clicked may be off by hundreds of metres
double constexpr coarse_scale{60.0};
// the rows of the list of the places found seen at once
std::size_t constexpr town_rows{8};

ImVec4 const warning_colour{1.f, 0.78f, 0.3f, 1.f};
ImVec4 const error_colour{1.f, 0.45f, 0.35f, 1.f};

void wrapped(ImVec4 const &Colour, std::string const &Text)
{
	ImGui::PushStyleColor(ImGuiCol_Text, Colour);
	ImGui::TextWrapped("%s", Text.c_str());
	ImGui::PopStyleColor();
}

void wrapped_disabled(std::string const &Text)
{
	wrapped(ImGui::GetStyleColorVec4(ImGuiCol_TextDisabled), Text);
}

void bounds(std::vector<glm::dvec2> const &Points, glm::dvec2 &Low, glm::dvec2 &High)
{
	High = Points.front();
	Low = High;
	for (auto const &point : Points)
	{
		Low = glm::min(Low, point);
		High = glm::max(High, point);
	}
}

} // namespace

ui::scenerywizard_panel::scenerywizard_panel() : ui_panel(STR("New scenery"), false) {}

ui::scenerywizard_panel::~scenerywizard_panel() = default;

void ui::scenerywizard_panel::render_contents()
{
	auto const available{ImGui::GetContentRegionAvail()};
	auto const form{380.f * Global.ui_scale};
	glm::vec2 const map{std::max(200.f, available.x - form - ImGui::GetStyle().ItemSpacing.x), std::max(200.f, available.y)};

	// what the map shows and what a click on it does
	if (false == m_realistic)
	{
		m_map.outline({}, false);
		m_map.picking(false);
		m_map.hint(STR("A fictional scenery needs no place on the map"));
	}
	else if (m_drawing)
	{
		m_map.outline(m_drawn, false);
		m_map.picking(false);
		m_map.hint(m_drawn.size() < 3 ? STR("Click the corners of the area, one after another around it") : STR("Click the next corner, or Done when the area is whole"));
	}
	else
	{
		m_map.outline(range(), true);
		m_map.picking(true);
		m_map.hint(m_map.picked() ? STR("A click moves the centre of the scenery") : STR("Click the centre of the scenery. The wheel zooms the map, dragging moves it"));
	}

	ImGui::BeginChild("##wizardmap", ImVec2(map.x, map.y), true, ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoScrollWithMouse);
	if (m_map.render(map - glm::vec2{16.f}) && m_realistic)
	{
		if (m_drawing)
			m_drawn.push_back(m_map.clicked());
		else
			pick(m_map.point());
	}
	ImGui::EndChild();
	// the keys of the drawing as in the editor, unless a field is being typed in
	if (m_drawing && false == ImGui::GetIO().WantTextInput)
	{
		if (ImGui::IsKeyPressed(ImGuiKey_Enter, false) || ImGui::IsKeyPressed(ImGuiKey_KeypadEnter, false))
			stop_drawing(true);
		else if (ImGui::IsKeyPressed(ImGuiKey_Escape, false))
			stop_drawing(false);
		else if (ImGui::IsKeyPressed(ImGuiKey_Backspace) && false == m_drawn.empty())
			m_drawn.pop_back();
	}
	ImGui::SameLine();
	ImGui::BeginChild("##wizardform", ImVec2(0.f, map.y), true);
	render_form();
	ImGui::EndChild();
}

void ui::scenerywizard_panel::pick(glm::dvec2 const &Point)
{
	auto const first{false == m_map.picked() || m_map.scale() > coarse_scale};
	m_status.clear();
	m_map.pick(Point);
	auto const degrees{editor_geo::to_degrees(Point)};
	*std::format_to_n(m_place.data(), m_place.size() - 1, "{:.6f}, {:.6f}", degrees.x, degrees.y).out = '\0';
	// picked on the map of the whole country: the map goes to the place, to see the range around it and to put the centre exactly
	if (first)
		show_range();
}

void ui::scenerywizard_panel::start_drawing()
{
	m_before = m_drawn;
	m_drawn.clear();
	m_drawing = true;
}

void ui::scenerywizard_panel::stop_drawing(bool const Keep)
{
	if (false == m_drawing || (Keep && m_drawn.size() < 3))
		return;
	m_drawing = false;
	if (Keep)
	{
		show_range();
		return;
	}
	// given up: the area there was before, or the square when there was none
	m_drawn = m_before;
	if (m_drawn.size() < 3)
		m_shape = range_shape::square;
}

void ui::scenerywizard_panel::show_range()
{
	auto const area{range()};
	if (area.empty())
	{
		m_map.show(m_map.point(), 8.0);
		return;
	}
	glm::dvec2 low;
	glm::dvec2 high;
	bounds(area, low, high);
	m_map.fit(low, high);
}

std::vector<glm::dvec2> ui::scenerywizard_panel::range() const
{
	if (false == m_realistic)
		return {};
	if (m_shape == range_shape::drawn)
		return m_drawn.size() >= 3 ? m_drawn : std::vector<glm::dvec2>{};
	if (false == m_map.picked())
		return {};
	auto const half{m_side * 500.0};
	auto const &centre{m_map.point()};
	return {{centre.x - half, centre.y - half}, {centre.x + half, centre.y - half}, {centre.x + half, centre.y + half}, {centre.x - half, centre.y + half}};
}

std::string ui::scenerywizard_panel::missing(bool const Named, bool const Exists) const
{
	if (false == Named)
		return STR("Give the file a name (step 1)");
	if (Exists)
		return STR("A scenery of this name exists already: give another name (step 1)");
	if (false == m_realistic)
		return {};
	if (false == m_map.picked())
		return STR("Click the centre of the scenery on the map (step 2)");
	if (false == editor_geo::in_poland(m_map.point()))
		return STR("The centre is outside Poland: the aerial photos cover Poland only (step 2)");
	if (m_drawing)
		return STR("Finish drawing the area: Done (step 3)");
	auto const area{range()};
	if (area.empty())
		return STR("Draw the area of the aerial photos on the map (step 3)");
	if (geometry::polygon_crosses_itself(area))
		return STR("The edges of the area cross each other: draw it again (step 3)");
	return {};
}

void ui::scenerywizard_panel::render_form()
{
	ImGui::TextUnformatted(STR_C("New scenery"));
	ImGui::Separator();
	if (ImGui::RadioButton(STR_C("Realistic"), m_realistic))
		m_realistic = true;
	if (ImGui::IsItemHovered())
		ImGui::SetTooltip("%s", STR_C("A real place: the centre is picked on the map, the editor opens with the orthophoto under it, seen from above"));
	ImGui::SameLine();
	if (ImGui::RadioButton(STR_C("Fictional"), false == m_realistic))
	{
		// an area being drawn is given up, as with Cancel
		stop_drawing(false);
		m_realistic = false;
	}
	if (ImGui::IsItemHovered())
		ImGui::SetTooltip("%s", STR_C("No place on the map, no orthophoto: an empty plane seen from above"));

	ImGui::SeparatorText(STR_C("1. Name"));
	ImGui::SetNextItemWidth(-1.f);
	ImGui::InputTextWithHint("##name", STR_C("file name, e.g. my_line"), m_filename.data(), m_filename.size(), ImGuiInputTextFlags_CharsNoBlank);
	std::string name{m_filename.data()};
	std::ranges::transform(name, name.begin(), [](unsigned char const Character) { return static_cast<char>(std::tolower(Character)); });
	auto const path{Global.asCurrentSceneryPath + name + ".scn"};
	auto const named{valid_name(name)};
	auto const exists{named && (std::filesystem::exists(path) || std::filesystem::exists(world_source::StoredFileName(Global.asCurrentSceneryPath, path)))};
	if (name.empty())
		ImGui::TextDisabled("%s", STR_C("scenery/<name>.scn"));
	else if (false == named)
		ImGui::TextColored(error_colour, "%s", STR_C("Lower case letters, digits, _ and - only"));
	else if (exists)
		ImGui::TextColored(error_colour, STR_C("%s exists already"), path.c_str());
	else
		ImGui::TextDisabled("%s", path.c_str());
	ImGui::SetNextItemWidth(-1.f);
	ImGui::InputTextWithHint("##title", STR_C("title, written in the file"), m_title.data(), m_title.size());

	if (m_realistic)
	{
		render_place();
		render_range();
	}
	render_setup(m_realistic ? 4 : 2);

	ImGui::Spacing();
	ImGui::Separator();
	auto const reason{missing(named, exists)};
	ImGui::BeginDisabled(false == reason.empty());
	if (ImGui::Button(STR_C("Create and open in the editor"), ImVec2(-1.f, ImGui::GetFrameHeight() * 1.4f)))
		create_scenery();
	ImGui::EndDisabled();
	if (false == reason.empty())
		wrapped_disabled(reason);
	if (false == m_status.empty())
		wrapped(error_colour, m_status);

	ImGui::Spacing();
	// whose the picture of the map is: the photos of GUGiK zoomed in, the base map further out
	if (m_map.photos_shown())
		wrapped_disabled(STR("Imagery: GUGiK, geoportal.gov.pl"));
	else if (auto const credit{editor_map::credit()}; credit.empty())
		wrapped_disabled(STR("Map: (c) OpenStreetMap contributors, served by geoportal.gov.pl"));
	else
		wrapped_disabled(format(STR_C("Map: %s"), credit.c_str()));
}

void ui::scenerywizard_panel::render_place()
{
	ImGui::SeparatorText(STR_C("2. Where the scenery lies"));
	wrapped_disabled(STR("Click its centre on the map, or type the place and press Enter"));
	ImGui::SetNextItemWidth(-1.f);
	if (ImGui::InputTextWithHint("##place", STR_C("e.g. 52.2297, 21.0122"), m_place.data(), m_place.size(), ImGuiInputTextFlags_EnterReturnsTrue))
	{
		glm::dvec2 typed;
		if (editor_geo::parse_place(m_place.data(), typed))
			centre_on(typed);
		else
			m_status = STR("Not a place in Poland: two numbers, degrees or the X and Y of PUWG 1992");
	}
	if (ImGui::IsItemHovered())
		ImGui::SetTooltip("%s", STR_C("Degrees as the online maps copy them (latitude, longitude), or the X and Y of PUWG 1992, the coordinates of the Polish maps of geoportal.gov.pl"));
	render_town_search();
	if (false == m_map.picked())
		return;
	auto const degrees{editor_geo::to_degrees(m_map.point())};
	ImGui::TextDisabled(STR_C("%.5f N, %.5f E"), degrees.x, degrees.y);
	if (ImGui::IsItemHovered())
		ImGui::SetTooltip(STR_C("X %.0f, Y %.0f in PUWG 1992; the point 0 0 0 of the scenery"), m_map.point().y, m_map.point().x);
	if (m_map.scale() > coarse_scale)
		wrapped(warning_colour, STR("Zoom the map in with the wheel, to put the centre exactly"));
}

void ui::scenerywizard_panel::centre_on(glm::dvec2 const &Point)
{
	m_status.clear();
	m_map.pick(Point);
	// the square goes with the centre and is shown whole; an area of the user's stays, the map goes to the centre
	if (m_shape == range_shape::square)
		show_range();
	else
		m_map.show(Point, 8.0);
}

void ui::scenerywizard_panel::render_town_search()
{
	// a build which can't ask a server has the coordinates alone
	if (false == editor_places::search::available())
		return;
	m_towns.update();
	auto const button{STR("Search##town")};
	ImGui::SetNextItemWidth(std::max(80.f, ImGui::GetContentRegionAvail().x - ImGui::CalcTextSize(button.c_str(), nullptr, true).x - ImGui::GetStyle().FramePadding.x * 2.f - ImGui::GetStyle().ItemSpacing.x));
	auto const entered{ImGui::InputTextWithHint("##town", STR_C("or find a town or village by name"), m_town.data(), m_town.size(), ImGuiInputTextFlags_EnterReturnsTrue)};
	if (ImGui::IsItemHovered())
		ImGui::SetTooltip("%s", STR_C("The name written in full, with its Polish letters, searched on Enter or with the button: not as it's typed"));
	ImGui::SameLine();
	ImGui::BeginDisabled(m_towns.busy());
	if (ImGui::Button(button.c_str()) || entered)
	{
		m_towns.ask(m_town.data());
		m_town_listed = true;
	}
	ImGui::EndDisabled();
	if (false == m_town_listed)
		return;
	if (m_towns.busy())
		ImGui::TextDisabled("%s", STR_C("Searching..."));
	else if (m_towns.failed())
		wrapped(warning_colour, STR("The search isn't available now: the geocoding service of GUGiK didn't answer. The coordinates can be typed as before"));
	else if (m_towns.found().empty() && false == m_towns.query().empty())
		wrapped_disabled(STR("No town or village of that name. The name must be written in full, with its Polish letters"));
	else
		render_town_list();
	wrapped_disabled(STR("Towns and villages: GUGiK, Uniwersalna Usługa Geokodowania"));
}

void ui::scenerywizard_panel::render_town_list()
{
	auto const &found{m_towns.found()};
	if (found.empty())
		return;
	if (auto const rows{static_cast<float>(std::min(found.size(), town_rows))}; false == ImGui::BeginListBox("##towns", ImVec2(-1.f, rows * ImGui::GetTextLineHeightWithSpacing() + ImGui::GetStyle().FramePadding.y * 2.f)))
		return;
	std::optional<std::size_t> clicked;
	for (std::size_t i = 0; i < found.size(); ++i)
	{
		auto const &place{found[i]};
		if (auto const label{std::format("{}  {}##town{}", place.name, place.where, i)}; ImGui::Selectable(label.c_str(), false))
			clicked = i;
		// where it is, as the centre will be put
		if (auto const point{editor_places::position(place)}; point && ImGui::IsItemHovered())
		{
			auto const degrees{editor_geo::to_degrees(*point)};
			ImGui::SetTooltip(STR_C("%.4f N, %.4f E"), degrees.x, degrees.y);
		}
	}
	ImGui::EndListBox();
	if (clicked.has_value())
		go_to_town(found[*clicked]);
}

void ui::scenerywizard_panel::go_to_town(editor_places::place const &Place)
{
	// the service gives the place in PUWG 1992; one which isn't a number or lies outside Poland doesn't move the centre
	auto const point{editor_places::position(Place)};
	if (false == point.has_value() || false == editor_geo::in_poland(*point))
	{
		m_status = STR("The position of this place can't be used");
		return;
	}
	centre_on(*point);
	auto const degrees{editor_geo::to_degrees(*point)};
	auto const typed{std::format_to_n(m_place.data(), m_place.size() - 1, "{:.6f}, {:.6f}", degrees.x, degrees.y)};
	*typed.out = '\0';
	// the name stays in the field, the list goes away until the next search
	auto const named{std::format_to_n(m_town.data(), m_town.size() - 1, "{}", Place.name)};
	*named.out = '\0';
	m_town_listed = false;
}

// the sizes of the square around the centre
void ui::scenerywizard_panel::render_square_sides()
{
	for (auto const side : sides)
	{
		if (side != sides.front())
			ImGui::SameLine();
		if (ImGui::RadioButton(format(STR_C("%d x %d km##side"), side, side).c_str(), m_side == side))
		{
			m_side = side;
			if (m_map.picked())
				show_range();
		}
		if (ImGui::IsItemHovered())
			ImGui::SetTooltip(STR_C("%d km from edge to edge, the centre of the scenery in its middle, %.1f km from each edge"), side, side * 0.5);
	}
}

// the area drawn on the map: its corners, and the buttons which end the drawing
void ui::scenerywizard_panel::render_drawing()
{
	if (m_drawing)
	{
		ImGui::Text(STR_C("%zu corners"), m_drawn.size());
		ImGui::BeginDisabled(m_drawn.size() < 3);
		if (ImGui::Button(STR_C("Done")))
			stop_drawing(true);
		ImGui::EndDisabled();
		ImGui::SameLine();
		ImGui::BeginDisabled(m_drawn.empty());
		if (ImGui::Button(STR_C("Undo the corner")))
			m_drawn.pop_back();
		ImGui::EndDisabled();
		ImGui::SameLine();
		if (ImGui::Button(STR_C("Cancel")))
			stop_drawing(false);
		ImGui::TextDisabled("%s", STR_C("Enter: done, Backspace: undo the corner, Esc: cancel"));
	}
	else if (ImGui::Button(STR_C("Draw again")))
		start_drawing();
}

// how large the range is, and what is wrong with it
void ui::scenerywizard_panel::render_range_told() const
{
	auto const area{range()};
	if (area.empty())
		return;
	auto const squareKilometres{geometry::polygon_area(area) / 1.0e6};
	auto const tiles{geometry::squares_in(area, editor_orthophoto::tile_size).size()};
	ImGui::TextDisabled(STR_C("About %.1f sq km, %zu photos of 256 x 256 m"), squareKilometres, tiles);
	// while it's drawn the area isn't whole yet: what it holds is told once it's done
	if (m_drawing)
		return;
	if (geometry::polygon_crosses_itself(area))
		wrapped(error_colour, STR("The edges of the area cross each other: draw it again, clicking the corners in turn around it"));
	if (m_map.picked() && false == geometry::point_in_polygon(area, m_map.point()))
		wrapped(warning_colour, STR("The centre of the scenery is outside the area: there will be no photos under it"));
	if (squareKilometres > large_range)
		wrapped(warning_colour, STR("A large area: the download takes long and needs a lot of disk space. It goes on in the background, the editor can be used meanwhile."));
	wrapped_disabled(STR("It can be changed later in the editor: Map > Orthophoto settings... > Download area"));
}

void ui::scenerywizard_panel::render_range()
{
	ImGui::SeparatorText(STR_C("3. Range of the aerial photos"));
	wrapped_disabled(STR("The editor downloads the aerial photos and the shape of the ground only inside this area, blue on the map. Outside it there are no photos."));
	// the area is given around the centre: without it the clicks on the map would go to the corners of an area, not to the centre
	auto const placed{m_map.picked()};
	if (false == placed)
		wrapped(warning_colour, STR("Click the centre on the map first (step 2)"));
	ImGui::BeginDisabled(false == placed);
	ImGui::BeginDisabled(m_drawing);
	if (ImGui::RadioButton(STR_C("A square around the centre"), m_shape == range_shape::square))
	{
		m_shape = range_shape::square;
		if (m_map.picked())
			show_range();
	}
	ImGui::EndDisabled();
	if (m_shape == range_shape::square)
	{
		ImGui::Indent();
		render_square_sides();
		ImGui::Unindent();
	}
	if (ImGui::RadioButton(STR_C("My own area, drawn on the map"), m_shape == range_shape::drawn) && m_shape != range_shape::drawn)
	{
		m_shape = range_shape::drawn;
		// nothing drawn yet: the clicks on the map go to it straight away
		if (m_drawn.size() < 3)
			start_drawing();
	}
	if (ImGui::IsItemHovered())
		ImGui::SetTooltip("%s", STR_C("For a line: a long band along it, which downloads much less than a square around it"));
	if (m_shape == range_shape::drawn)
	{
		ImGui::Indent();
		render_drawing();
		ImGui::Unindent();
	}
	ImGui::EndDisabled();

	render_range_told();
}

void ui::scenerywizard_panel::render_setup(int const Step)
{
	ImGui::SeparatorText(format(STR_C("%d. What do you draw?"), Step).c_str());
	wrapped_disabled(STR("The tracks are laid to these norms and this speed, a fictional scenery's too: a curve they don't allow can't be laid. Changed later in the editor: Assumptions of the project"));
	setup_ui::fields("wizard", m_setup);
}

bool ui::scenerywizard_panel::create_scenery()
{
	std::string name{m_filename.data()};
	std::ranges::transform(name, name.begin(), [](unsigned char const Character) { return static_cast<char>(std::tolower(Character)); });
	auto const file{name + ".scn"};
	std::ostringstream output;
	auto const now{std::time(nullptr)};
	std::tm const local{local_tm(now)};
	auto const date{std::format("{:04}-{:02}-{:02}", local.tm_year + 1900, local.tm_mon + 1, local.tm_mday)};
	auto reference{std::format("//$g PUWG1992 {:.3f} {:.3f}", m_map.point().x / 1000.0, m_map.point().y / 1000.0)};
	auto const area{range()};
	if (m_realistic)
	{
		// the orthophoto on; it's shown as the settings of the editor have it, its origin is the one of //$g
		output << reference << "\n";
		output << "//$o " << editor_orthophoto::mark(editor_orthophoto::config{}, true, false) << "\n";
		// the range of the photos, the download area of the editor
		for (auto const &line : editor_orthophoto::area_lines(area))
			output << "//$z " << line << "\n";
	}
	else
		reference = "fictional";
	if (m_title[0] != '\0')
		output << "// " << m_title.data() << "\n";
	output << "// created in the editor " << date << "\n\n";
	output << "atmo 0.423 0.702 1.0 25000 25000 0.70 0.80 0.9 0 endatmo\n";
	output << "time 12:00 5:00 20:00 endtime\n\n";
	output << "FirstInit\n";
	// in the binary format from the start (a stored scenario), with what's drawn, the norms the tracks are laid to, in the model of its
	// tracks: a fictional scenery has them as any other
	project::document model;
	model.setup = m_setup;
	model.network.areas.scenery = m_setup.profile;
	if (auto const failure{scenario_index::StoreNew(Global.asCurrentSceneryPath, file, output.str(), project::write(model))}; false == failure.empty())
	{
		m_status = STR("The file can't be written");
		WriteLog("Scenery wizard: " + file + " not created: " + failure);
		return false;
	}
	if (m_realistic)
		WriteLog(format("Scenery wizard: created %s at %s, the range of the photos %zu points, %.1f km2", file.c_str(), reference.c_str(), area.size(), geometry::polygon_area(area) / 1.0e6));
	else
		WriteLog("Scenery wizard: created " + file + ", fictional");
	WriteLog("Scenery wizard: the assumptions of the project: " + project_setup::record(m_setup));

	Global.SceneryFile = file;
	Global.local_start_vehicle = "ghostview";
	Global.editor_session = true;
	Application.pop_mode();
	Application.push_mode(eu07_application::mode::scenarioloader);
	return true;
}
