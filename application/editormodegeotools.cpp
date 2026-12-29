/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/


// GeoTools, the field of work of the maps: the maps of the map services shown on the ground, picked by what they show; what the
// topographic database has laid in the scenery (application/editormodefrommap.cpp); the photos taken in the field; the green strips
// along the lines (application/editormodeverge.cpp)

#include "stdafx.h"
#include "application/editormode.h"
#include "application/editormoderoad.h"
#include "application/editormoderails.h"
#include "application/editormodeshared.h"
#include "application/editoruilayer.h"
#include "editor/editorGeometry.hpp"
#include "editor/editorMapCatalogue.hpp"
#include "editor/editorRailSource.hpp"
#include "editor/editorSettings.hpp"
#include "editor/editorTrackPoints.hpp"
#include "environment/georeference.h"
#include "scene/scenelayers.h"
#include "utilities/Logs.h"
#include "utilities/translation.h"
#include "rendering/renderer.h"
#include "imgui/imgui.h"
#include "imgui/imgui_internal.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>
#include <filesystem>
#include <format>
#include <fstream>
#include <iterator>
#include <limits>
#include <optional>
#include <set>
#include <utility>

namespace
{

// the lowest and the highest place of the line, which has a point at least
std::pair<glm::dvec2, glm::dvec2> boundsOf(std::vector<glm::dvec2> const &Line)
{
	auto bounds{std::pair{Line.front(), Line.front()}};
	for (auto const &point : Line)
	{
		bounds.first = glm::min(bounds.first, point);
		bounds.second = glm::max(bounds.second, point);
	}
	return bounds;
}

} // namespace

void editor_mode::choose_geotools_page(geotools_page const Page)
{
	m_geotools_page = Page;
	// the pins come with the page of the photos and stay until they're turned off on it
	if (Page == geotools_page::photos)
		m_photos.SetOpen(true);
}

void editor_mode::render_geotools_options()
{
	using enum geotools_page;
	switch (m_geotools_page)
	{
	case external:
		render_external_data();
		break;
	case layers:
		render_map_layers();
		break;
	case insert:
		m_mapimport.Render();
		break;
	case photos:
		m_photos.RenderPage();
		break;
	case verge:
		m_verge.RenderPage();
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
	host.groundUnder = [this](glm::dvec2 const &Plan, double &Height) { return m_streamer.ground_at(Plan.x, Plan.y, Height); };
	host.roadOffset = [this] { return roadTool->Offset(); };
	host.keepRoads = [this](editor_road::record Record) { push_road_snapshot(std::move(Record)); };
	host.chooseSet = [this](char const *Label, model_set_ref &Set) { return ui()->nodebank().set_combo(Label, Set, STR_C("no set chosen")); };
	host.modelsOf = [this](model_set_ref const &Set) { return ui()->nodebank().set_entries(Set).size(); };
	host.openSets = [this] { run_command(editor_commands::command::model_sets); };
	host.fill = [this](MapImport::Greenery const &Order) { return fill_from_map(Order); };
	host.historySteps = [this] { return m_max_history_size < 0 ? std::numeric_limits<std::size_t>::max() : static_cast<std::size_t>(m_max_history_size); };
	host.makeBridges = [this](MapImport::Bridges const &Order) { return bridges_from_map(Order); };
	host.bridgeTextures = [this] { roadTool->RenderStructureTextures(); };
	host.makeWater = [this](MapImport::Water const &Order) { return water_from_map(Order); };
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

std::optional<water_plan::Plan> editor_mode::plan_pond(MapImport::Water::Shape const &Of)
{
	water_plan::Plan plan{.line = Of.line, .islands = Of.islands};
	if (plan.line.size() > 1 && glm::distance(plan.line.front(), plan.line.back()) < 0.01)
		plan.line.pop_back();
	if (plan.line.size() < 3)
		return std::nullopt;
	if (std::ranges::any_of(m_streamer.water(), [&plan](heightmap::water_body const &Body) { return Body.outline.size() == plan.line.size() && glm::distance(Body.outline.front(), plan.line.front()) < 0.1; }))
		return std::nullopt; // made before
	auto low{plan.line.front()};
	auto high{low};
	std::vector<double> ground;
	auto const take = [this, &ground](glm::dvec2 const &Place) {
		if (double height{0.0}; m_streamer.height_at(Place.x, Place.y, height, true))
			ground.push_back(height);
	};
	for (auto const &point : plan.line)
	{
		low = glm::min(low, point);
		high = glm::max(high, point);
		take(point);
	}
	auto const step{std::max(2.0, std::max(high.x - low.x, high.y - low.y) / 50.0)};
	for (auto x{low.x}; x <= high.x; x += step) // NOSONAR: a double, the places needn't be exact
		for (auto z{low.y}; z <= high.y; z += step) // NOSONAR: as above
			if (geometry::point_in_polygon(plan.line, {x, z}) && false == plan.OnIsland({x, z}))
				take({x, z});
	if (ground.empty())
		return std::nullopt;
	plan.levels = {water_plan::PondLevel(std::move(ground))};
	return plan;
}

void editor_mode::plan_stream(MapImport::Water::Shape const &Of, std::vector<water_plan::Plan> &Out)
{
	auto const places{water_plan::Sampled(Of.line, water_plan::sampleStep)};
	// the ground of a stream is the lowest near its axis, which the map and the terrain don't put in the very same place
	auto const lowest = [this](glm::dvec2 const &Place) {
		std::optional<double> found;
		for (int i = 0; i <= 8; ++i)
		{
			auto const angle{glm::radians(45.0 * i)};
			auto const at{i == 8 ? Place : Place + 4.0 * glm::dvec2{std::cos(angle), std::sin(angle)}};
			if (double height{0.0}; m_streamer.height_at(at.x, at.y, height, true))
				found = std::min(height, found.value_or(height));
		}
		return found;
	};
	water_plan::Plan plan;
	std::vector<double> ground;
	std::optional<double> first;
	auto const finish = [&Of, &Out, &plan, &ground, &first](std::optional<double> const Last) {
		if (plan.line.size() > 1)
		{
			plan.levels = water_plan::StreamLevels(ground, first, Last);
			plan.half = 0.5 * Of.width;
			Out.push_back(plan);
		}
		plan.line.clear();
		ground.clear();
		first.reset();
	};
	auto const add = [&plan, &ground](glm::dvec2 const &Place, double const Height) {
		plan.line.push_back(Place);
		ground.push_back(Height);
	};
	std::optional<std::pair<glm::dvec2, double>> water; // the place before, where there's water already
	for (auto const &place : places)
	{
		auto const height{lowest(place)};
		auto const level{water_plan::LevelAt(m_streamer.water(), place)};
		if (false == height.has_value())
		{
			finish(std::nullopt);
			water.reset();
			continue;
		}
		if (level.has_value())
		{
			if (false == plan.line.empty())
				add(place, *height);
			finish(level);
			water = {place, *level};
			continue;
		}
		if (plan.line.empty() && water.has_value())
		{
			add(water->first, *height);
			first = water->second;
		}
		add(place, *height);
		water.reset();
	}
	finish(std::nullopt);
}

double editor_mode::ground_under(std::vector<glm::dvec2> const &Line, double const Reach, float const Most)
{
	std::set<heightmap::chunk_key> chunks;
	for (auto const &point : water_plan::Sampled(Line, 0.5 * heightmap::chunk_size))
		for (auto const &corner : {glm::dvec2{-Reach, -Reach}, glm::dvec2{-Reach, Reach}, glm::dvec2{Reach, -Reach}, glm::dvec2{Reach, Reach}})
			chunks.insert(heightmap::chunk_at(point.x + corner.x, point.y + corner.y));
	auto coarsest{1.0};
	for (auto const &key : chunks)
	{
		auto const *chunk{m_streamer.chunk(key, true)};
		if (chunk == nullptr)
			continue;
		if (Most > 0.0f && chunk->data().spacing() > Most + 0.01)
			m_streamer.spacing(key.first, key.second, Most);
		coarsest = std::max(coarsest, m_streamer.chunk(key)->data().spacing());
	}
	return coarsest;
}

// the bodies of water of the terrain, listed and changed with the ones drawn by hand. The ground is led under the formations of the
// tracks, which keep their shape, and left as it is by the tracks and the roads
std::size_t editor_mode::water_from_map(MapImport::Water const &Order)
{
	std::vector<water_plan::Plan> plans;
	std::vector<std::string> names;
	for (auto const &shape : Order.shapes)
	{
		if (shape.width > 0.0)
			plan_stream(shape, plans);
		else if (auto pond{plan_pond(shape)}; pond.has_value())
			plans.push_back(std::move(*pond));
		names.resize(plans.size(), shape.name);
	}
	if (plans.empty())
		return 0;
	track_points rails;
	track_points roads;
	rails.gather(1, 4.0);
	roads.gather(2, 4.0);
	// under a bridge the bed goes on, but for what runs there beside it
	auto const decks{BridgeDecks()};
	track_points underBridges;
	auto const aside = [&decks](glm::dvec3 const &Point) { return false == decks.InTheWay(Point); };
	if (false == decks.All().empty())
	{
		underBridges.gather(1, 1.0, aside);
		underBridges.gather(2, 1.0, aside);
	}
	auto const dry{m_streamer.water()}; // the water there was, whose ground isn't raised
	auto water{dry};
	auto coarsest{1.0};
	for (auto &plan : plans)
	{
		plan.depth = Order.depth;
		coarsest = std::max(coarsest, ground_under(plan.line, plan.Reach(), Order.grid));
	}
	for (auto &plan : plans)
	{
		plan.grid = coarsest;
		// no narrower than the ground can be shaped to
		if (plan.Stream())
			plan.half = std::max(plan.half, 0.75 * coarsest);
	}
	auto const touchup{m_streamer.touch_up()};
	m_streamer.touch_up(false);
	auto const lead = [this, &rails, &roads, &decks, &underBridges, coarsest](water_plan::Plan const &Plan, auto const &Shape) {
		auto const [low, high]{boundsOf(Plan.line)};
		double constexpr fromRails{4.0}; // m from the axis of a track
		double constexpr fromRoads{1.5}; // m from the edge of a road
		m_streamer.reshape(low - Plan.Reach(), high + Plan.Reach(), [&Shape, &rails, &roads, &decks, &underBridges, coarsest](double const X, double const Z, float &Height) {
			double constexpr fromUnder{3.0}; // m from what runs under a bridge
			auto const bridged{decks.Through({X, Z}) && underBridges.distance(X, Z, fromUnder) >= fromUnder};
			auto const free{bridged || (rails.distance(X, Z, fromRails + coarsest) >= fromRails + coarsest && roads.distance(X, Z, fromRoads + coarsest) >= fromRoads + coarsest)};
			return free && Shape(glm::dvec2{X, Z}, Height);
		});
	};
	// all the banks before any bed, so that none closes the mouth of another
	for (auto const &plan : plans)
		lead(plan, [&plan, &dry](glm::dvec2 const &Place, float &Height) { return false == water_plan::LevelAt(dry, Place).has_value() && plan.Raise(Place, Height); });
	for (auto const &plan : plans)
		lead(plan, [&plan](glm::dvec2 const &Place, float &Height) { return plan.Dig(Place, Height); });
	m_streamer.touch_up(touchup);
	// the terrain names a material by default which not every installation has
	auto const missing{GfxRenderer->Fetch_Material(m_streamer.manifest().water_material) == null_handle};
	for (std::size_t i = 0; i < plans.size(); ++i)
	{
		auto body{plans[i].Body()};
		auto const *kind{plans[i].Stream() ? STR_C("stream") : STR_C("pond")};
		body.name = names[i].empty() ? format("%s %zu", kind, water.size() + 1) : names[i];
		if (missing)
			body.material = "@water06";
		m_streamer.grass(plans[i].Wet(), 0, true);
		water.push_back(std::move(body));
	}
	m_streamer.water(std::move(water));
	return plans.size();
}

// the tracks go to the folder of the maps of the lines, where the window which designs them takes them from
std::string editor_mode::tracks_from_map(std::vector<geo_data::Feature> const &Tracks, geo_data::Box const &Within)
{
	std::error_code error;
	std::filesystem::create_directories(m_railmap->Folder(), error);
	auto const path{std::filesystem::path{m_railmap->Folder()} / rail_source::FileName("tory", Within)};
	std::ofstream file{path, std::ios::binary | std::ios::trunc};
	file << rail_source::GeoJson(Tracks);
	file.close();
	if (false == file.good())
		return STR("The tracks can't be written to the folder of the terrain");
	m_railmap->Open();
	return STR("The tracks are in the window From data: look at them there and lay them");
}
