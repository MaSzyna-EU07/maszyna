/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// Map, Go to: the map with the camera on it, a search of the towns and villages of Poland (editor_places, asked of GUGiK's UUG),
// and the places of the camera kept next to the scenery (<scenery>.kamery)

#include "stdafx.h"
#include "application/editormodegoto.h"
#include "application/editormodeshared.h"
#include "application/uistyle.h"
#include "editor/editorFormat.hpp"
#include "editor/editorGeoMap.hpp"
#include "editor/editorPlaces.hpp"
#include "editor/editorTerrainStreamer.hpp"
#include "environment/georeference.h"
#include "utilities/globalsession.h"
#include "utilities/Logs.h"
#include "utilities/translation.h"

#include <algorithm>
#include <cmath>
#include <format>
#include <fstream>
#include <limits>
#include <optional>
#include <sstream>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace
{

// a place of the search as east and north of PUWG 1992; none where its position can't be used, so it never moves the camera
std::optional<glm::dvec2> eastNorth(editor_places::place const &Place)
{
	// the service gives the place in PUWG 1992 itself
	auto const point{editor_places::position(Place)};
	if (false == point.has_value() || false == editor_geo::in_poland(*point))
		return std::nullopt;
	return point;
}

// a line of small print under a part of the window, whose source it names
void credit_line(std::string_view const Text)
{
	ImGui::PushStyleColor(ImGuiCol_Text, ImGui::GetStyleColorVec4(ImGuiCol_TextDisabled));
	ImGui::TextWrapped("%.*s", static_cast<int>(Text.size()), Text.data());
	ImGui::PopStyleColor();
}

// the credit of the tiles under the map: they're shown only with it, as in the new scenery wizard
void map_credit()
{
	if (auto const credit{editor_map::credit()}; credit.empty())
		credit_line(STR("Map: (c) OpenStreetMap contributors, served by geoportal.gov.pl"));
	else
		credit_line(format(STR_C("Map: %s"), credit.c_str()));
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

void GoToWindow::goToPlan(glm::dvec2 const &Plan)
{
	glm::dvec3 target{Plan.x, view.camera_position().y, Plan.y};
	double ground{0.0};
	auto const known{streamer.height_at(Plan.x, Plan.y, ground)};
	if (known)
		target.y = ground;
	if (Global.EditorOrtho || false == known)
	{
		// the top view, or no ground there to look down at: the camera only moves over
		view.place_camera({target.x, view.camera_position().y, target.z}, view.camera_angle());
		return;
	}
	// from the side the camera looks from, down at the point
	auto const yaw{static_cast<double>(view.camera_angle().y)};
	auto const pitch{glm::radians(35.0)};
	glm::dvec3 const look{-std::sin(yaw) * std::cos(pitch), -std::sin(pitch), -std::cos(yaw) * std::cos(pitch)};
	view.fly_to(target, look, 150.0);
}

void GoToWindow::readPlaces()
{
	if (placesOf == Global.SceneryFile)
		return;
	placesOf = Global.SceneryFile;
	places.clear();
	// a place a line: x y z pitch yaw roll name
	std::ifstream file{camerasFile()};
	std::string line;
	while (std::getline(file, line))
	{
		if (line.empty() || line[0] == '#')
			continue;
		std::istringstream words{line};
		CameraPlace place;
		if (false == static_cast<bool>(words >> place.position.x >> place.position.y >> place.position.z >> place.angle.x >> place.angle.y >> place.angle.z))
			continue;
		std::getline(words >> std::ws, place.name);
		if (place.name.ends_with('\r'))
			place.name.pop_back();
		places.push_back(std::move(place));
	}
}

void GoToWindow::writePlaces() const
{
	std::ofstream file{camerasFile(), std::ios::trunc};
	file << "# the places of the camera kept in the editor (Map, Go to): x y z pitch yaw roll name\n";
	for (auto const &place : places)
		file << std::format("{:.2f} {:.2f} {:.2f} {:.5f} {:.5f} {:.5f} ", place.position.x, place.position.y, place.position.z, place.angle.x, place.angle.y, place.angle.z)
		     << place.name << '\n';
	if (false == static_cast<bool>(file))
		WriteLog("Editor: can't write the places of the camera next to the scenery", logtype::generic);
}

void GoToWindow::renderMap(std::optional<glm::dvec2> const &Origin)
{
	if (false == Origin.has_value())
	{
		ImGui::PushStyleColor(ImGuiCol_Text, ui_style::Ink(ImVec4(0.95f, 0.75f, 0.3f, 1.0f)));
		ImGui::TextWrapped("%s", STR_C("The origin of the scenery in PUWG 1992 isn't known: the map can't show the camera. It's set in Terrain, Terrain model, Location"));
		ImGui::PopStyleColor();
	}
	auto const width{ImGui::GetContentRegionAvail().x};
	auto const height{std::round(std::min(width * 0.8f, ImGui::GetFontSize() * 20.0f))};
	ImGui::BeginChild("##gotomap", ImVec2(width, height), false, ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoScrollWithMouse);
	map.render({width, height});
	ImGui::EndChild();
	map_credit();
	if (false == Origin.has_value())
		return;
	glm::dvec2 const camera{Origin->x - view.camera_position().x, Origin->y + view.camera_position().z};
	if (ImGui::Button(STR_C("Show the camera##goto")))
	{
		map.pick(camera);
		map.show(camera, 8.0);
	}
	if (map.picked())
	{
		ImGui::SameLine();
		if (ImGui::Button(STR_C("Go to the point clicked")))
			goToPlan(planOf(*Origin, map.point()));
	}
	auto const degrees{editor_geo::to_degrees(camera)};
	ImGui::TextDisabled(STR_C("Camera: %.5f N, %.5f E (X %.0f, Y %.0f in PUWG 1992)"), degrees.x, degrees.y, camera.y, camera.x);
}

void GoToWindow::renderTowns(std::optional<glm::dvec2> const &Origin)
{
	// a build which can't ask a server has the map and the places of the camera alone
	if (false == editor_places::search::available())
		return;
	towns.update();
	auto const button{STR("Search##goto")};
	ImGui::SetNextItemWidth(std::max(80.0f, ImGui::GetContentRegionAvail().x - ImGui::CalcTextSize(button.c_str(), nullptr, true).x - ImGui::GetStyle().FramePadding.x * 2.0f - ImGui::GetStyle().ItemSpacing.x));
	auto const entered{ImGui::InputTextWithHint("##gotosearch", STR_C("Find a town or village..."), query.data(), query.size(), ImGuiInputTextFlags_EnterReturnsTrue)};
	item_tooltip(STR_C("The name written in full, with its Polish letters, searched on Enter or with the button: not as it's typed"));
	ImGui::SameLine();
	ImGui::BeginDisabled(towns.busy());
	if (ImGui::Button(button.c_str()) || entered)
	{
		towns.ask(query.data());
		chosenTown = std::numeric_limits<std::size_t>::max();
	}
	ImGui::EndDisabled();
	auto const &found{towns.found()};
	if (towns.busy())
		ImGui::TextDisabled("%s", STR_C("Searching..."));
	else if (towns.failed())
		ImGui::TextWrapped("%s", STR_C("The search isn't available now: the geocoding service of GUGiK didn't answer"));
	else if (found.empty() && false == towns.query().empty())
		ImGui::TextWrapped("%s", STR_C("No town or village of that name. The name must be written in full, with its Polish letters"));
	if (auto const rows{std::min(6.0f, static_cast<float>(found.size()) + 0.4f)}; false == found.empty() && ImGui::BeginListBox("##gotofound", ImVec2(-FLT_MIN, rows * ImGui::GetTextLineHeightWithSpacing())))
	{
		renderFound(Origin);
		ImGui::EndListBox();
	}
	std::optional<glm::dvec2> point;
	if (chosenTown < found.size())
		point = eastNorth(found[chosenTown]);
	auto const chosen{point.has_value() && Origin.has_value()};
	ImGui::BeginDisabled(false == chosen);
	if (main_button(STR_C("Go to the place found"), ImVec2(-FLT_MIN, tall_button_height())) && chosen)
		goToPlan(planOf(*Origin, *point));
	ImGui::EndDisabled();
	credit_line(STR("Towns and villages: GUGiK, Uniwersalna Usługa Geokodowania"));
}

void GoToWindow::renderFound(std::optional<glm::dvec2> const &Origin)
{
	auto const &found{towns.found()};
	for (std::size_t i = 0; i < found.size(); ++i)
	{
		auto const &entry{found[i]};
		auto const label{std::format("{}, {}##{}", entry.name, entry.where, i)};
		auto const point{eastNorth(entry)};
		if (ImGui::Selectable(label.c_str(), i == chosenTown))
		{
			chosenTown = i;
			if (point.has_value())
			{
				map.pick(*point);
				map.show(*point, 8.0);
			}
		}
		if (ImGui::IsItemHovered() && ImGui::IsMouseDoubleClicked(0) && Origin.has_value() && point.has_value())
			goToPlan(planOf(*Origin, *point));
	}
}

void GoToWindow::renderPlaces()
{
	readPlaces();
	ImGui::SetNextItemWidth(std::max(80.0f, ImGui::GetContentRegionAvail().x - ImGui::CalcTextSize(STR_C("Add the camera")).x - ImGui::GetStyle().FramePadding.x * 4.0f));
	auto const named{ImGui::InputTextWithHint("##placename", STR_C("Name of the place..."), placeName.data(), placeName.size(), ImGuiInputTextFlags_EnterReturnsTrue)};
	ImGui::SameLine();
	if (ImGui::Button(STR_C("Add the camera")) || named)
	{
		CameraPlace place;
		place.position = view.camera_position();
		place.angle = glm::dvec3{view.camera_angle()};
		place.name = placeName[0] != '\0' ? std::string{placeName.data()} : std::format("{} {}", STR("place"), places.size() + 1);
		places.push_back(std::move(place));
		placeName[0] = '\0';
		writePlaces();
	}
	item_tooltip(STR_C("Keeps where the camera stands and where it looks; kept next to the scenery, in <scenery>.kamery"));
	if (places.empty())
		ImGui::TextDisabled("%s", STR_C("None kept yet"));
	std::optional<std::size_t> removed;
	for (std::size_t i = 0; i < places.size(); ++i)
	{
		auto const &place{places[i]};
		ImGui::PushID(static_cast<int>(i));
		if (ImGui::Button(STR_C("Jump##place")))
		{
			view.place_camera(place.position, glm::vec3{place.angle});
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
		places.erase(places.begin() + static_cast<std::ptrdiff_t>(*removed));
		writePlaces();
	}
}

void GoToWindow::render_windows()
{
	if (false == shown)
		return;
	ImGui::SetNextWindowSize(ImVec2(420.0f, 640.0f), ImGuiCond_FirstUseEver);
	if (ImGui::Begin(STR_C("Go to###goto"), &shown))
	{
		auto const origin{originEastNorth()};
		if (ImGui::CollapsingHeader(STR_C("Map##goto"), ImGuiTreeNodeFlags_DefaultOpen))
			renderMap(origin);
		if (ImGui::CollapsingHeader(STR_C("Towns and villages##goto"), ImGuiTreeNodeFlags_DefaultOpen))
			renderTowns(origin);
		if (ImGui::CollapsingHeader(STR_C("Places of the camera##goto"), ImGuiTreeNodeFlags_DefaultOpen))
			renderPlaces();
	}
	ImGui::End();
}
