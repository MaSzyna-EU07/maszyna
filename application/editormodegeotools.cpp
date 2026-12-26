/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/


// GeoTools, the field of work of the maps: the maps of the map services shown on the ground, picked by what they show; what the
// topographic database has laid in the scenery (application/editormodefrommap.cpp); the photos taken in the field

#include "stdafx.h"
#include "application/editormode.h"
#include "application/editormodeshared.h"
#include "application/editoruilayer.h"
#include "editor/editorMapCatalogue.hpp"
#include "editor/editorRailSource.hpp"
#include "editor/editorSettings.hpp"
#include "environment/georeference.h"
#include "scene/scenelayers.h"
#include "utilities/Logs.h"
#include "utilities/translation.h"
#include "imgui/imgui.h"
#include "imgui/imgui_internal.h"

#include <algorithm>
#include <chrono>
#include <cstring>
#include <filesystem>
#include <format>
#include <fstream>
#include <iterator>

void editor_mode::choose_geotools_page(geotools_page const Page)
{
	m_geotools_page = Page;
	// the pins come with the page of the photos and stay until they're turned off on it
	if (Page == geotools_page::photos)
		m_photos.SetOpen(true);
}

void editor_mode::render_geotools_options()
{
	switch (m_geotools_page)
	{
	case geotools_page::layers:
		render_map_layers();
		break;
	case geotools_page::insert:
		m_mapimport.Render();
		break;
	case geotools_page::photos:
		m_photos.RenderPage();
		break;
	}
}

// ---- the layers

void editor_mode::turn_map_layers(char const *Url, char const *Title, std::string_view const Layers, bool const On, bool const Lowest)
{
	auto &stored{EditorSettings.wms_layers()};
	auto entry{std::ranges::find(stored, Url, &editorSettings::wms_layer::url)};
	if (On)
	{
		if (entry == stored.end())
		{
			editorSettings::wms_layer added;
			added.url = Url;
			added.title = STR(Title);
			// what covers the whole ground goes under the rest
			entry = stored.insert(Lowest ? stored.end() : stored.begin(), std::move(added));
		}
		entry->layers = map_catalogue::With(entry->layers, Layers);
		entry->visible = true;
	}
	else if (entry != stored.end())
	{
		entry->layers = map_catalogue::Without(entry->layers, Layers);
		if (entry->layers.empty())
			arrange_wms_layers(-1, static_cast<int>(entry - stored.begin()));
	}
	EditorSettings.save();
}

void editor_mode::render_map_set(std::size_t const Index)
{
	auto const &set{map_catalogue::Sets()[Index]};
	auto const &stored{EditorSettings.wms_layers()};
	auto const entry{std::ranges::find(stored, set.url, &editorSettings::wms_layer::url)};
	auto shown{entry != stored.end() && entry->visible && map_catalogue::Has(entry->layers, set.layers)};
	ImGui::PushID(static_cast<int>(Index));
	if (ImGui::Checkbox(STR_C(set.title), &shown))
	{
		auto const service{std::ranges::find_if(map_catalogue::Services(), [&set](map_catalogue::Service const &Of) { return std::strcmp(Of.url, set.url) == 0; })};
		turn_map_layers(set.url, service == map_catalogue::Services().end() ? set.title : service->title, set.layers, shown, set.group == map_catalogue::Sets().front().group);
	}
	item_tooltip(set.about);
	ImGui::PopID();
}

void editor_mode::render_map_layers()
{
	if (false == georeference::scenery_origin().has_value())
		ImGui::TextWrapped("%s", STR_C("The origin of the scenery in PUWG 1992 isn't known, so the map can't be laid on it. It's set in Terrain, Terrain model, Location"));
	render_orthophoto_row();
	auto const sets{map_catalogue::Sets()};
	auto open{false};
	for (std::size_t index = 0; index < sets.size(); ++index)
	{
		if (index == 0 || std::strcmp(sets[index].group, sets[index - 1].group) != 0)
			open = ImGui::CollapsingHeader(STR_C(sets[index].group), ImGuiTreeNodeFlags_DefaultOpen);
		if (open)
			render_map_set(index);
	}
	if (ImGui::CollapsingHeader(STR_C("Everything a service has")))
		render_map_service();
	if (false == EditorSettings.wms_layers().empty() && ImGui::CollapsingHeader(STR_C("Shown now: order and opacity"), ImGuiTreeNodeFlags_DefaultOpen))
		render_wms_list();
}

// every layer of a service of the catalogue, read from the service once it's chosen
void editor_mode::render_map_service()
{
	auto const services{map_catalogue::Services()};
	auto &reading{m_wms_service};
	auto const chosen{std::ranges::find_if(services, [&reading](map_catalogue::Service const &Of) { return reading.service == Of.url; })};
	auto const busy{reading.reading.valid()};
	ImGui::BeginDisabled(busy);
	ImGui::SetNextItemWidth(-1.0f);
	if (ImGui::BeginCombo("##service", chosen == services.end() ? STR_C("Choose a service...") : STR_C(chosen->title)))
	{
		for (auto const &service : services)
			if (ImGui::Selectable(STR_C(service.title), reading.service == service.url))
				read_wms_service(reading, service.url);
		ImGui::EndCombo();
	}
	ImGui::EndDisabled();
	if (busy)
	{
		if (reading.reading.wait_for(std::chrono::seconds(0)) == std::future_status::ready)
			reading.info = reading.reading.get();
		else
			ImGui::TextDisabled("%s", STR_C("Reading the capabilities of the service..."));
	}
	if (chosen == services.end() || false == reading.info.has_value())
		return;
	render_map_service_layers(*chosen, *reading.info);
}

void editor_mode::render_map_service_layers(map_catalogue::Service const &Of, editor_orthophoto::service_info const &Info)
{
	if (false == Info.error.empty())
	{
		ImGui::TextWrapped(STR_C("The service can't be read: %s"), Info.error.c_str());
		return;
	}
	if (false == Info.terms.empty())
		ImGui::TextWrapped("%s %s", STR_C("Terms of the service:"), Info.terms.c_str());
	ImGui::SetNextItemWidth(-1.0f);
	ImGui::InputTextWithHint("##filter", STR_C("Filter the layers"), m_wms_service.filter.data(), m_wms_service.filter.size());
	auto const filter{ToLower(m_wms_service.filter.data())};
	auto const &stored{EditorSettings.wms_layers()};
	ImGui::BeginChild("##servicelayers", ImVec2(0.0f, ImGui::GetFrameHeightWithSpacing() * 8.0f), true);
	for (std::size_t i = 0; i < Info.layers.size(); ++i)
	{
		auto const &[name, title]{Info.layers[i]};
		auto const label{title.empty() || title == name ? name : title + " (" + name + ")"};
		if (name.empty() || (false == filter.empty() && ToLower(label).find(filter) == std::string::npos))
			continue;
		auto const entry{std::ranges::find(stored, Of.url, &editorSettings::wms_layer::url)};
		auto shown{entry != stored.end() && entry->visible && map_catalogue::Has(entry->layers, name)};
		ImGui::PushID(static_cast<int>(i));
		if (ImGui::Checkbox(label.c_str(), &shown))
			turn_map_layers(Of.url, Of.title, name, shown, false);
		ImGui::PopID();
	}
	ImGui::EndChild();
}

// ---- laying from the map: what the tool asks of the editor

MapImport::Host editor_mode::map_import_host()
{
	MapImport::Host host;
	host.cameraPosition = [] { return Camera.Pos; };
	host.lookAt = [this](glm::dvec3 const &Place) { focus_sphere(Place, 25.0, 0.6); };
	host.cursor = [this]() -> std::optional<glm::dvec2> {
		if (glm::dvec3 world; cursor_on_ground(world))
			return glm::dvec2{world.x, world.z};
		return std::nullopt;
	};
	host.chunks = [this] {
		std::vector<heightmap::chunk_key> chunks;
		std::ranges::transform(m_streamer.stored_chunks(), std::back_inserter(chunks), [](auto const &Stored) { return Stored.first; });
		return chunks;
	};
	host.chunkThere = [this](heightmap::chunk_key const &Key) { return m_streamer.exists(Key); };
	host.height = [this](glm::dvec2 const &Plan, bool const Load, double &Height) { return m_streamer.height_at(Plan.x, Plan.y, Height, Load); };
	host.roadOffset = [this] { return m_roadtool.offset; };
	host.keepRoads = [this](editor_road::record Record) { push_road_snapshot(std::move(Record)); };
	host.chooseSet = [this](char const *Label, model_set_ref &Set) { return ui()->nodebank().set_combo(Label, Set, STR_C("no set chosen")); };
	host.modelsOf = [this](model_set_ref const &Set) { return ui()->nodebank().set_entries(Set).size(); };
	host.openSets = [this] { run_command(editor_commands::command::model_sets); };
	host.fill = [this](MapImport::Greenery const &Order) { return fill_from_map(Order); };
	host.layTracks = [this](std::vector<geo_data::Feature> const &Tracks, geo_data::Box const &Within) { return tracks_from_map(Tracks, Within); };
	return host;
}

// an area of the area fill: it's listed, changed and taken back with the ones drawn by hand
std::string editor_mode::fill_from_map(MapImport::Greenery const &Order)
{
	fill_store::area area;
	area.set_kind = static_cast<int>(Order.models.kind);
	area.set_id = Order.models.id;
	area.density = Order.density;
	area.spacing = Order.spacing;
	area.clearance = Order.clearance;
	area.scale_min = 0.85f;
	area.scale_max = 1.15f;
	for (auto const *entry : ui()->nodebank().set_entries(Order.models))
		if (false == entry->empty())
			area.templates.push_back(*entry);
	if (area.templates.empty())
		return STR("Selected model package is empty");
	for (auto const &point : Order.outline)
	{
		double height{0.0};
		m_streamer.height_at(point.x, point.y, height, true);
		area.outline.emplace_back(point.x, height, point.y);
	}
	area.rows = Order.rows;
	area.at_point = Order.atPoint;
	area.id = fill_store::next_id();
	area.label = Order.label;
	area.seed = static_cast<std::uint32_t>(LocalRandom(0.0, 4294967295.0));
	area.layer = scene::Layers.active();
	// the ground of all of it, not only of what the camera has loaded
	auto low{Order.outline.front()};
	auto high{low};
	for (auto const &point : Order.outline)
	{
		low = glm::min(low, point);
		high = glm::max(high, point);
	}
	m_streamer.LoadPlanChunks(low, high);
	std::size_t target{0};
	std::size_t unsupported{0};
	area.objects = place_fill_area(area, target, unsupported);
	if (area.objects == 0 && target > 0)
		return STR("Nothing planted: every place is too near the tracks or the roads");
	if (area.objects == 0)
		return STR("Density too low for this area, nothing to place");
	auto status{format(STR_C("%s: placed %zu of %zu objects"), area.label.c_str(), area.objects, target)};
	fill_store::put(area);
	auto const id{area.id};
	push_fill_step(id, std::nullopt, std::move(area), {});
	WriteLog("Editor: from the map - " + status);
	return status;
}

// the tracks go to the folder of the maps of the lines, where the window which designs them takes them from
std::string editor_mode::tracks_from_map(std::vector<geo_data::Feature> const &Tracks, geo_data::Box const &Within)
{
	std::error_code error;
	std::filesystem::create_directories(rails_folder(), error);
	auto const path{std::filesystem::path{rails_folder()} / rail_source::FileName("tory", Within)};
	std::ofstream file{path, std::ios::binary | std::ios::trunc};
	file << rail_source::GeoJson(Tracks);
	file.close();
	if (false == file.good())
		return STR("The tracks can't be written to the folder of the terrain");
	rails_read();
	m_rails_open = true;
	return STR("The tracks are in the window From data: look at them there and lay them");
}
