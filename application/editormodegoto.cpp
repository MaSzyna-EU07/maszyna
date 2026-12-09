/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// Map, Go to: the map with the camera on it, a search of the towns and villages of the area of the IRT network, and the places
// of the camera kept next to the scenery (<scenery>.kamery)

#include "stdafx.h"
#include "application/editormode.h"
#include "application/editormodeshared.h"
#include "environment/georeference.h"
#include "utilities/Globals.h"
#include "utilities/Logs.h"
#include "utilities/translation.h"

#include <algorithm>
#include <array>
#include <cctype>
#include <cmath>
#include <format>
#include <fstream>
#include <sstream>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace
{

// a town or a village of the area of the IRT network (Lower Silesia)
struct place
{
	char const *name;
	char const *where;
	int east; // EPSG:2180
	int north;
	int city;
};
constexpr auto places = std::to_array<place>({
#include "application/editorplaces.inc"
});

std::size_t constexpr kMostFound{40};

// a name for the search: lower case, the Polish letters without their marks, so "zabkowice" finds "Ząbkowice"
std::string folded(std::string_view const Text)
{
	static std::array<std::pair<std::string_view, char>, 18> const marked{{{"ą", 'a'}, {"ć", 'c'}, {"ę", 'e'}, {"ł", 'l'}, {"ń", 'n'}, {"ó", 'o'},
	                                                                         {"ś", 's'}, {"ź", 'z'}, {"ż", 'z'}, {"Ą", 'a'}, {"Ć", 'c'}, {"Ę", 'e'},
	                                                                         {"Ł", 'l'}, {"Ń", 'n'}, {"Ó", 'o'}, {"Ś", 's'}, {"Ź", 'z'}, {"Ż", 'z'}}};
	std::string result;
	std::size_t at{0};
	while (at < Text.size())
	{
		auto const letter{static_cast<unsigned char>(Text[at])};
		if (letter < 0x80)
		{
			result += static_cast<char>(std::tolower(letter));
			++at;
			continue;
		}
		auto const found{std::ranges::find_if(marked, [&Text, at](auto const &Pair) { return Text.substr(at).starts_with(Pair.first); })};
		if (found == marked.end())
		{
			result += Text[at];
			++at;
			continue;
		}
		result += found->second;
		at += found->first.size();
	}
	return result;
}

// the places whose names start so first, then the ones holding it; the towns before the villages
std::vector<std::size_t> placesFound(std::string const &Query)
{
	std::vector<std::size_t> found;
	if (Query.size() < 2)
		return found;
	for (int pass = 0; pass < 2; ++pass)
		for (std::size_t i = 0; i < places.size() && found.size() < kMostFound; ++i)
		{
			auto const at{folded(places[i].name).find(Query)};
			if (at != std::string::npos && (pass == 0) == (at == 0))
				found.push_back(i);
		}
	std::ranges::stable_sort(found, [](std::size_t const A, std::size_t const B) { return places[A].city > places[B].city; });
	return found;
}

glm::dvec2 eastNorth(place const &Place)
{
	return {static_cast<double>(Place.east), static_cast<double>(Place.north)};
}

// the origin of the scenery in PUWG 1992 as east and north; none if it isn't known
std::optional<glm::dvec2> originEastNorth()
{
	auto const origin{georeference::scenery_origin()};
	if (false == origin.has_value())
		return std::nullopt;
	return glm::dvec2{origin->y, origin->x};
}

// east and north of PUWG 1992 as x and z of the scenery: E = E0 - x, N = N0 + z
glm::dvec2 planOf(glm::dvec2 const &Origin, glm::dvec2 const &EastNorth)
{
	return {Origin.x - EastNorth.x, EastNorth.y - Origin.y};
}

std::string camerasFile()
{
	return Global.asCurrentSceneryPath + Global.SceneryFile + ".kamery";
}

} // namespace

void editor_mode::go_to_plan(glm::dvec2 const &Plan)
{
	glm::dvec3 target{Plan.x, Camera.Pos.y, Plan.y};
	double ground{0.0};
	auto const known{m_streamer.height_at(Plan.x, Plan.y, ground)};
	if (known)
		target.y = ground;
	if (Global.EditorOrtho || false == known)
	{
		// the top view, or no ground there to look down at: the camera only moves over
		m_focus_active = false;
		Camera.Pos.x = target.x;
		Camera.Pos.z = target.z;
		Camera.Velocity = glm::dvec3{0.0};
		Global.pCamera = Camera;
		return;
	}
	// from the side the camera looks from, down at the point
	auto const yaw{static_cast<double>(Camera.Angle.y)};
	auto const pitch{glm::radians(35.0)};
	glm::dvec3 const look{-std::sin(yaw) * std::cos(pitch), -std::sin(pitch), -std::cos(yaw) * std::cos(pitch)};
	fly_to(target, look, 150.0);
}

void editor_mode::read_camera_places()
{
	if (m_camera_places_of == Global.SceneryFile)
		return;
	m_camera_places_of = Global.SceneryFile;
	m_camera_places.clear();
	// a place a line: x y z pitch yaw roll name
	std::ifstream file{camerasFile()};
	std::string line;
	while (std::getline(file, line))
	{
		if (line.empty() || line[0] == '#')
			continue;
		std::istringstream words{line};
		camera_place place;
		if (false == static_cast<bool>(words >> place.position.x >> place.position.y >> place.position.z >> place.angle.x >> place.angle.y >> place.angle.z))
			continue;
		std::getline(words >> std::ws, place.name);
		if (place.name.ends_with('\r'))
			place.name.pop_back();
		m_camera_places.push_back(std::move(place));
	}
}

void editor_mode::write_camera_places() const
{
	std::ofstream file{camerasFile(), std::ios::trunc};
	file << "# the places of the camera kept in the editor (Map, Go to): x y z pitch yaw roll name\n";
	for (auto const &place : m_camera_places)
		file << std::format("{:.2f} {:.2f} {:.2f} {:.5f} {:.5f} {:.5f} ", place.position.x, place.position.y, place.position.z, place.angle.x, place.angle.y, place.angle.z)
		     << place.name << '\n';
	if (false == static_cast<bool>(file))
		WriteLog("Editor: can't write the places of the camera next to the scenery", logtype::generic);
}

void editor_mode::render_go_to_map(std::optional<glm::dvec2> const &Origin)
{
	if (false == Origin.has_value())
	{
		ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(0.95f, 0.75f, 0.3f, 1.0f));
		ImGui::TextWrapped("%s", STR_C("The origin of the scenery in PUWG 1992 isn't known: the map can't show the camera. It's set in Terrain, Terrain model, Location"));
		ImGui::PopStyleColor();
	}
	auto const width{ImGui::GetContentRegionAvail().x};
	auto const height{std::round(std::min(width * 0.8f, ImGui::GetFontSize() * 20.0f))};
	ImGui::BeginChild("##gotomap", ImVec2(width, height), false, ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoScrollWithMouse);
	m_goto_map.render({width, height});
	ImGui::EndChild();
	if (false == Origin.has_value())
		return;
	glm::dvec2 const camera{Origin->x - Camera.Pos.x, Origin->y + Camera.Pos.z};
	if (ImGui::Button(STR_C("Show the camera##goto")))
	{
		m_goto_map.pick(camera);
		m_goto_map.show(camera, 8.0);
	}
	if (m_goto_map.picked())
	{
		ImGui::SameLine();
		if (ImGui::Button(STR_C("Go to the point clicked")))
			go_to_plan(planOf(*Origin, m_goto_map.point()));
	}
	auto const degrees{editor_geo::to_degrees(camera)};
	ImGui::TextDisabled(STR_C("Camera: %.5f N, %.5f E (X %.0f, Y %.0f in PUWG 1992)"), degrees.x, degrees.y, camera.y, camera.x);
}

void editor_mode::render_go_to_towns(std::optional<glm::dvec2> const &Origin)
{
	ImGui::SetNextItemWidth(-FLT_MIN);
	auto const entered{ImGui::InputTextWithHint("##gotosearch", STR_C("Find a town or village..."), m_goto_query.data(), m_goto_query.size(), ImGuiInputTextFlags_EnterReturnsTrue)};
	auto const query{folded(m_goto_query.data())};
	auto const found{placesFound(query)};
	if (std::ranges::find(found, m_goto_found) == found.end())
		m_goto_found = found.empty() ? places.size() : found.front();
	auto const rows{std::min(6.0f, static_cast<float>(found.size()) + 0.4f)};
	if (false == found.empty() && ImGui::BeginListBox("##gotofound", ImVec2(-FLT_MIN, rows * ImGui::GetTextLineHeightWithSpacing())))
	{
		for (auto const i : found)
		{
			auto const &entry{places[i]};
			auto const label{std::format("{}{}, {}##{}", entry.name, entry.city ? STR(" - town") : std::string{}, entry.where, i)};
			if (ImGui::Selectable(label.c_str(), i == m_goto_found))
			{
				m_goto_found = i;
				m_goto_map.pick(eastNorth(entry));
				m_goto_map.show(eastNorth(entry), 8.0);
			}
			if (ImGui::IsItemHovered() && ImGui::IsMouseDoubleClicked(0) && Origin.has_value())
				go_to_plan(planOf(*Origin, eastNorth(entry)));
		}
		ImGui::EndListBox();
	}
	else if (query.size() >= 2)
		ImGui::TextDisabled("%s", STR_C("Nothing found in the area of the network"));
	auto const chosen{m_goto_found < places.size() && Origin.has_value()};
	ImGui::BeginDisabled(false == chosen);
	if ((main_button(STR_C("Go to the place found"), ImVec2(-FLT_MIN, tall_button_height())) || entered) && chosen)
		go_to_plan(planOf(*Origin, eastNorth(places[m_goto_found])));
	ImGui::EndDisabled();
	ImGui::TextDisabled("%s", STR_C("The towns and villages of the area of the IRT network (Lower Silesia), PRNG 2021"));
}

void editor_mode::render_camera_places()
{
	read_camera_places();
	ImGui::SetNextItemWidth(std::max(80.0f, ImGui::GetContentRegionAvail().x - ImGui::CalcTextSize(STR_C("Add the camera")).x - ImGui::GetStyle().FramePadding.x * 4.0f));
	auto const named{ImGui::InputTextWithHint("##placename", STR_C("Name of the place..."), m_camera_place_name.data(), m_camera_place_name.size(), ImGuiInputTextFlags_EnterReturnsTrue)};
	ImGui::SameLine();
	if (ImGui::Button(STR_C("Add the camera")) || named)
	{
		camera_place place;
		place.position = Camera.Pos;
		place.angle = glm::dvec3{Camera.Angle};
		place.name = m_camera_place_name[0] != '\0' ? std::string{m_camera_place_name.data()} : std::format("{} {}", STR("place"), m_camera_places.size() + 1);
		m_camera_places.push_back(std::move(place));
		m_camera_place_name[0] = '\0';
		write_camera_places();
	}
	item_tooltip(STR_C("Keeps where the camera stands and where it looks; kept next to the scenery, in <scenery>.kamery"));
	if (m_camera_places.empty())
		ImGui::TextDisabled("%s", STR_C("None kept yet"));
	std::optional<std::size_t> removed;
	for (std::size_t i = 0; i < m_camera_places.size(); ++i)
	{
		auto const &place{m_camera_places[i]};
		ImGui::PushID(static_cast<int>(i));
		if (ImGui::Button(STR_C("Jump##place")))
		{
			m_focus_active = false;
			Camera.Pos = place.position;
			Camera.Angle = glm::vec3{place.angle};
			Camera.Velocity = glm::dvec3{0.0};
			Global.pCamera = Camera;
		}
		ImGui::SameLine();
		ImGui::TextUnformatted(place.name.c_str());
		if (ImGui::IsItemHovered())
			ImGui::SetTooltip("x %.1f, y %.1f, z %.1f", place.position.x, place.position.y, place.position.z);
		ImGui::SameLine(std::max(ImGui::GetCursorPosX(), ImGui::GetContentRegionMax().x - ImGui::CalcTextSize("X").x - ImGui::GetStyle().FramePadding.x * 3.0f));
		if (ImGui::SmallButton("X"))
			removed = i;
		item_tooltip(STR_C("Forget this place"));
		ImGui::PopID();
	}
	if (removed.has_value())
	{
		m_camera_places.erase(m_camera_places.begin() + static_cast<std::ptrdiff_t>(*removed));
		write_camera_places();
	}
}

void editor_mode::render_go_to_window()
{
	if (false == m_goto_open)
		return;
	ImGui::SetNextWindowSize(ImVec2(420.0f, 640.0f), ImGuiCond_FirstUseEver);
	if (ImGui::Begin(STR_C("Go to###goto"), &m_goto_open))
	{
		auto const origin{originEastNorth()};
		if (ImGui::CollapsingHeader(STR_C("Map##goto"), ImGuiTreeNodeFlags_DefaultOpen))
			render_go_to_map(origin);
		if (ImGui::CollapsingHeader(STR_C("Towns and villages##goto"), ImGuiTreeNodeFlags_DefaultOpen))
			render_go_to_towns(origin);
		if (ImGui::CollapsingHeader(STR_C("Places of the camera##goto"), ImGuiTreeNodeFlags_DefaultOpen))
			render_camera_places();
	}
	ImGui::End();
}
