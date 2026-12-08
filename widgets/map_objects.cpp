#include "stdafx.h"
#include "widgets/map_objects.h"
#include "simulation/simulation.h"
#include "model/AnimModel.h"
#include "utilities/Globals.h"
#include "vehicle/DynObj.h"
#include "world/EvLaunch.h"
#include "world/Track.h"
#include "world/worldgeometry.h"
#include "rendering/renderer.h"
#include "scene/sortednames.h"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdint>
#include <functional>
#include <limits>
#include <map>
#include <ranges>
#include <string_view>
#include <unordered_map>
#include <unordered_set>

map::objects map::Objects;

namespace {

struct scene_map_group
{
	std::vector<scene::basic_node *> nodes;
	std::vector<basic_event *> events;
};

bool event_belongs_to_signal(std::string const &event_name, std::string const &signal_name)
{
	if (!event_name.starts_with(signal_name))
		return false;
	if (event_name.size() == signal_name.size())
		return true;

	char const separator = event_name[signal_name.size()];
	return separator == '_' || separator == '-' || separator == '+' || separator == ':';
}

void collect_signal_models_from_event(
	basic_event *current_event, std::vector<basic_event *> &pending_events, std::vector<TAnimModel *> &models,
	std::unordered_set<TAnimModel *> &visited_models)
{
	if (auto const *lights = dynamic_cast<lights_event const *>(current_event))
	{
		for (scene::basic_node *target : lights->target_nodes())
		{
			auto *model = dynamic_cast<TAnimModel *>(target);
			if (model && model->iNumLights > 0 && !model->name().ends_with("w24") &&
			    visited_models.insert(model).second)
				models.push_back(model);
		}
		return;
	}

	if (auto const *multi = dynamic_cast<multi_event const *>(current_event))
	{
		auto children = multi->children();
		pending_events.insert(pending_events.end(), children.begin(), children.end());
	}
}

void collect_signal_models(
	std::vector<basic_event *> const &root_events,
	std::vector<TAnimModel *> &models)
{
	std::vector<basic_event *> pending_events(root_events);
	std::unordered_set<basic_event *> visited_events;
	std::unordered_set<TAnimModel *> visited_models;

	while (!pending_events.empty())
	{
		basic_event *current_event = pending_events.back();
		pending_events.pop_back();
		if (!current_event || !visited_events.insert(current_event).second)
			continue;

		collect_signal_models_from_event(current_event, pending_events, models, visited_models);
	}
}

bool is_shp_event(basic_event const *source_event)
{
	if (!source_event)
		return false;

	std::string const &event_name = source_event->name();
	if (event_name.size() < 4)
		return false;

	std::size_t const suffix_start = event_name.size() - 3;
	return event_name[suffix_start - 1] == '_' &&
	       std::tolower(static_cast<unsigned char>(event_name[suffix_start])) == 's' &&
	       std::tolower(static_cast<unsigned char>(event_name[suffix_start + 1])) == 'h' &&
	       std::tolower(static_cast<unsigned char>(event_name[suffix_start + 2])) == 'p';
}

bool is_shp_launcher(basic_event const *first_event, basic_event const *second_event)
{
	return is_shp_event(first_event) || is_shp_event(second_event);
}

std::optional<map::track_indicator::type> track_indicator_model_type(std::string_view model_path)
{
	std::string path{model_path};
	std::ranges::transform(path, path.begin(), [](unsigned char character) {
		return character == '\\' ? '/' : static_cast<char>(std::tolower(character));
	});
	auto const filename_start = path.find_last_of('/');
	std::string_view const filename = filename_start == std::string::npos
		? std::string_view(path)
		: std::string_view(path).substr(filename_start + 1);
	if (filename.empty())
		return std::nullopt;
	auto const extension_start = filename.find('.');
	std::string_view const basename = filename.substr(0, extension_start);
	if (basename == "w4")
		return map::track_indicator::type::w4;
	if (basename == "w5")
		return map::track_indicator::type::w5;
	if (basename == "z1")
		return map::track_indicator::type::z1;
	return std::nullopt;
}

bool assign_cross_switch(map::track_switch &sw, std::string const &switch_name, std::string const &id, std::size_t index)
{
	sw.action[index] = simulation::Events.FindEvent(switch_name + ":" + id);
	if (!sw.action[index])
		sw.action[index] = simulation::Events.FindEvent(switch_name + id);
	if (!sw.action[index])
		return false;

	auto const *multi = dynamic_cast<multi_event const *>(sw.action[index]);
	if (!multi)
		return false;

	auto names = multi->dump_children_names();
	for (auto &name : names)
	{
		name = name.substr(switch_name.size());
		if (name.size() > 4)
			continue;

		auto const position_of = [&name](char const character) {
			auto const position = name.find_last_of(character);
			return position == std::string::npos ? -1 : static_cast<int>(position);
		};
		int const pos_a = position_of('a');
		int const pos_b = position_of('b');
		int const pos_c = position_of('c');
		int const pos_d = position_of('d');
		int const pos_0 = position_of('0');
		int const pos_1 = position_of('1');

		int position = 3;
		if (pos_a > pos_b && pos_a > pos_c && pos_a > pos_d)
			position = 0;
		else if (pos_b > pos_a && pos_b > pos_c && pos_b > pos_d)
			position = 1;
		else if (pos_c > pos_a && pos_c > pos_b && pos_c > pos_d)
			position = 2;
		sw.preview[index][position] = pos_0 > pos_1 ? '0' : '1';
	}
	return true;
}

template <typename NodeType>
void collect_group_nodes(
	std::unordered_map<scene::group_handle, scene_map_group> &groups,
	std::deque<NodeType *> const &items)
{
	for (NodeType *node : items)
	{
		if (node && node->group() != null_handle)
			groups[node->group()].nodes.push_back(node);
	}
}

// the side [m] of the squares the lines of the tracks are gathered in, each square drawn when its lines are in view
double constexpr geometry_chunk_size = scene::EU07_SECTIONSIZE;

using chunk_key = std::pair<std::int64_t, std::int64_t>;

chunk_key geometry_chunk(glm::dvec3 const &location)
{
	glm::dvec3 const plan = world_geometry::plan_point(location);
	return {
		static_cast<std::int64_t>(std::floor(plan.x / geometry_chunk_size)),
		static_cast<std::int64_t>(std::floor(plan.z / geometry_chunk_size))};
}

// the geometry with the bounds of its own vertices, which are in the plan: it's seen where its lines are, whatever the sections of
// the region (cube faces or squares beyond the classic grid) are
void append_geometry(
	std::vector<map::objects::prepared_section_geometry> &output,
	gfx::vertex_array const &vertices,
	gfx::geometrybank_handle const geometry)
{
	if (vertices.empty() || geometry == null_handle)
		return;

	glm::dvec2 minimum(std::numeric_limits<double>::max());
	glm::dvec2 maximum(std::numeric_limits<double>::lowest());
	for (auto const &vertex : vertices)
	{
		glm::dvec2 const point(vertex.position.x, vertex.position.z);
		minimum = glm::min(minimum, point);
		maximum = glm::max(maximum, point);
	}
	output.emplace_back(minimum, maximum, geometry);
}

void prepare_track_geometry()
{
	map::Objects.geometry_bank = GfxRenderer->Create_Bank();
	map::Objects.section_geometry.clear();
	map::Objects.road_geometry.clear();

	std::map<chunk_key, gfx::vertex_array> chunk_vertices;
	for (TTrack *track : simulation::Paths.sequence())
	{
		if (!track)
			continue;
		track->create_map_geometry(chunk_vertices[geometry_chunk(track->location())], map::Objects.geometry_bank);
	}

	for (auto &[key, vertices] : chunk_vertices)
	{
		if (vertices.empty())
			continue;

		gfx::userdata_array userdata{};
		gfx::geometrybank_handle const geometry =
			GfxRenderer->Insert(vertices, userdata, map::Objects.geometry_bank, GL_LINES);
		append_geometry(map::Objects.section_geometry, vertices, geometry);
	}

	for (TTrack const *track : simulation::Paths.sequence())
	{
		if (!track || track->iCategoryFlag != 2 || track->road_map_geometry == null_handle)
			continue;
		append_geometry(map::Objects.road_geometry, GfxRenderer->Vertices(track->road_map_geometry), track->road_map_geometry);
	}
}

void prepare_track_indicators(map::object_list &entries)
{
	for (TAnimModel *model : simulation::Instances.sequence())
	{
		if (!model || !model->Model())
			continue;
		auto indicator_type = track_indicator_model_type(model->Model()->NameGet());
		if (!indicator_type)
			indicator_type = track_indicator_model_type(model->name());
		if (!indicator_type)
			continue;

		auto indicator = std::make_shared<map::track_indicator>();
		indicator->indicator_type = *indicator_type;
		indicator->name = model->Model()->NameGet();
		indicator->location = world_geometry::plan_point(model->location());
		float const rotation_offset = *indicator_type == map::track_indicator::type::w4 ? 270.0f : 90.0f;
		float yaw_degrees = model->Angles().y + rotation_offset;
		if (float const nearest_right_angle = std::round(yaw_degrees / 90.0f) * 90.0f;
		    std::abs(yaw_degrees - nearest_right_angle) <= 5.0f)
			yaw_degrees = nearest_right_angle;
		float const yaw = glm::radians(yaw_degrees);
		indicator->direction_to_track = glm::vec2(-std::sin(yaw), -std::cos(yaw));
		entries.push_back(std::move(indicator));
	}
}

// the named models and the events of a group by their names, sorted once: the ones of a signal are a range of them, found without
// going through the whole group for each signal (groups are flattened: thousands of signals and tens of thousands of events)
struct group_names
{
	std::vector<TAnimModel *> models; // the named models of the group, in its order
	scene::sorted_names models_by_name;
	scene::sorted_names events_by_name;
};

group_names sorted_group_names(scene_map_group const &group)
{
	group_names names;
	for (scene::basic_node *node : group.nodes)
	{
		if (auto *model = dynamic_cast<TAnimModel *>(node); model && !model->name().empty())
			names.models.push_back(model);
	}
	for (std::size_t index = 0; index < names.models.size(); ++index)
		names.models_by_name.emplace_back(names.models[index]->name(), index);
	std::ranges::sort(names.models_by_name);
	for (std::size_t index = 0; index < group.events.size(); ++index)
		names.events_by_name.emplace_back(group.events[index]->name(), index);
	std::ranges::sort(names.events_by_name);
	return names;
}

// the events of the group which belong to the signal, but not those of its memory cell, in the order of the group
std::vector<basic_event *> signal_events(scene_map_group const &group, group_names const &names, std::string const &signal_name)
{
	std::vector<basic_event *> events;
	for (auto const index : scene::places_starting_with(names.events_by_name, signal_name))
	{
		basic_event *signal_event = group.events[index];
		if (event_belongs_to_signal(signal_event->name(), signal_name) &&
		    signal_event->name().substr(signal_name.size()).find("sem") == std::string::npos)
			events.push_back(signal_event);
	}
	return events;
}

bool has_shunting_board_model(group_names const &names, std::string const &signal_name)
{
	return std::ranges::any_of(
		scene::places_starting_with(names.models_by_name, signal_name), [&names, &signal_name](std::size_t const index) {
			TAnimModel const *model = names.models[index];
			if (!event_belongs_to_signal(model->name(), signal_name) || !model->Model())
				return false;
			std::string const model_path = model->Model()->NameGet();
			return model_path.find("sem/tm_") != std::string::npos ||
			       model_path.find("sem/karzelki/ktm") != std::string::npos ||
			       model_path.find("pkp/tmk_") != std::string::npos ||
			       model_path.ends_with("pkp/mk1un.t3d");
		});
}

struct TransparentStringHash
{
	using is_transparent = void;

	std::size_t operator()(std::string_view value) const noexcept
	{
		return std::hash<std::string_view>{}(value);
	}
};

using SignalMap = std::unordered_map<
	std::string, std::shared_ptr<map::semaphore>, TransparentStringHash, std::equal_to<>>;
using SignalCellMap = std::unordered_map<std::string, TMemCell *, TransparentStringHash, std::equal_to<>>;

// the models of the signal, those named after it first, then those its events light; a model named as a signal of its own (a
// repeater) makes one
void add_signal_models(
	map::semaphore const &signal, scene_map_group const &group, group_names const &names,
	SignalCellMap const &signal_cells, SignalMap &signals_by_name, map::object_list &entries)
{
	std::vector<TAnimModel *> signal_models;
	collect_signal_models(signal_events(group, names, signal.name), signal_models);
	std::vector<TAnimModel *> ordered_signal_models;
	for (auto const index : scene::places_starting_with(names.models_by_name, signal.name))
		ordered_signal_models.push_back(names.models[index]);
	for (TAnimModel *model : signal_models)
	{
		if (std::ranges::find(ordered_signal_models, model) == ordered_signal_models.end())
			ordered_signal_models.push_back(model);
	}

	for (TAnimModel *model : ordered_signal_models)
	{
		if (model->name().ends_with("_wk_el"))
			continue;

		auto [signal_it, inserted] = signals_by_name.try_emplace(model->name());
		if (inserted)
		{
			auto repeated_signal = std::make_shared<map::semaphore>();
			repeated_signal->location = world_geometry::plan_point(model->location());
			repeated_signal->name = model->name();
			repeated_signal->shunting =
				repeated_signal->name.starts_with("Tm") || repeated_signal->name.starts_with("tm_");
			if (auto const cell = signal_cells.find(std::string_view{repeated_signal->name});
			    cell != signal_cells.end())
				repeated_signal->memcell = cell->second;
			entries.push_back(repeated_signal);
			signal_it->second = std::move(repeated_signal);
		}

		if (auto &models = signal_it->second->models; std::ranges::find(models, model) == models.end())
			models.push_back(model);
		if (!signal_it->second->memcell)
			signal_it->second->location = world_geometry::plan_point(model->location());
	}
}

void prepare_group_signals(scene_map_group const &group, map::object_list &entries)
{
	group_names const names = sorted_group_names(group);
	SignalCellMap signal_cells;
	std::vector<TMemCell *> signal_memcells;
	for (scene::basic_node *node : group.nodes)
	{
		if (typeid(*node) != typeid(TMemCell) || !node->name().ends_with("_sem_mem"))
			continue;
		auto *memcell = static_cast<TMemCell *>(node);
		signal_cells.try_emplace(node->name().substr(0, node->name().size() - 8), memcell);
		signal_memcells.push_back(memcell);
	}

	SignalMap signals_by_name;
	std::vector<std::shared_ptr<map::semaphore>> semaphore_signals;
	for (TMemCell *memcell : signal_memcells)
	{
		std::string const signal_name = memcell->name().substr(0, memcell->name().size() - 8);
		auto signal = std::make_shared<map::semaphore>();
		signal->location = world_geometry::plan_point(memcell->location());
		signal->memcell = memcell;
		signal->name = signal_name;
		signal->shunting =
			signal_name.starts_with("Tm") || signal_name.starts_with("tm_") ||
			has_shunting_board_model(names, signal_name);
		signals_by_name.try_emplace(signal_name, signal);
		semaphore_signals.push_back(signal);
		entries.push_back(std::move(signal));
	}

	for (auto const &signal : semaphore_signals)
		add_signal_models(*signal, group, names, signal_cells, signals_by_name, entries);

	for (auto const &[signal_name, signal] : signals_by_name)
	{
		signal->shaped = !signal->models.empty() &&
			std::ranges::all_of(signal->models, [](TAnimModel const *model) {
				return model && model->iNumLights == 0;
			});
		for (basic_event *signal_event : signal_events(group, names, signal_name))
		{
			if (std::ranges::find(signal->events, signal_event) == signal->events.end())
				signal->events.push_back(signal_event);
		}
	}
}

using SwitchMap = std::unordered_map<
	std::string, std::shared_ptr<map::track_switch>, TransparentStringHash, std::equal_to<>>;

// a switch thrown by hand from the map: by its + and - events, or a cross switch once its four tracks are known
void add_manual_switch(TTrack *track, SwitchMap &last_switch_map, map::object_list &entries)
{
	basic_event *switch_plus = simulation::Events.FindEvent(track->name() + "+");
	if (basic_event *switch_minus = simulation::Events.FindEvent(track->name() + "-");
	    switch_plus && switch_minus)
	{
		auto map_switch = std::make_shared<map::track_switch>();
		entries.push_back(map_switch);
		map_switch->location = world_geometry::plan_point(track->location());
		map_switch->name = track->name();
		map_switch->action[0] = switch_plus;
		map_switch->action[1] = switch_minus;
		map_switch->track[0] = track;
		map_switch->preview[0][0] = '0';
		map_switch->preview[1][0] = '1';
		return;
	}

	std::string switch_name = track->name();
	if (switch_name.size() <= 2)
		return;
	char const last_character = switch_name.back();
	switch_name.pop_back();
	if (switch_name.back() == '_')
		switch_name.pop_back();
	if (!simulation::Events.FindEvent(switch_name + ":ac") &&
	    !simulation::Events.FindEvent(switch_name + "ac"))
		return;

	if (last_character < 'a' || last_character > 'd')
		return;
	auto [switch_it, inserted] = last_switch_map.try_emplace(switch_name);
	if (inserted)
	{
		switch_it->second = std::make_shared<map::track_switch>();
		switch_it->second->name = switch_name;
	}
	auto const &cross_switch = switch_it->second;
	cross_switch->track[last_character - 'a'] = track;
	if (!std::ranges::all_of(cross_switch->track, [](TTrack const *item) { return item != nullptr; }))
		return;
	if (!assign_cross_switch(*cross_switch, switch_name, "ac", 0) ||
	    !assign_cross_switch(*cross_switch, switch_name, "ad", 1) ||
	    !assign_cross_switch(*cross_switch, switch_name, "bc", 2) ||
	    !assign_cross_switch(*cross_switch, switch_name, "bd", 3))
		return;

	cross_switch->location = world_geometry::plan_point(
		(cross_switch->track[0]->location() + cross_switch->track[1]->location() +
		 cross_switch->track[2]->location() + cross_switch->track[3]->location()) / 4.0);
	entries.push_back(cross_switch);
	last_switch_map.erase(switch_name);
}

void add_launcher(scene::basic_node *node, map::object_list &entries)
{
	auto *launcher_node = dynamic_cast<TEventLauncher *>(node);
	if (!launcher_node || !launcher_node->Event1 || !launcher_node->Event2 ||
	    is_shp_launcher(launcher_node->Event1, launcher_node->Event2))
		return;

	auto map_launcher = std::make_shared<map::launcher>();
	entries.push_back(map_launcher);
	map_launcher->location = world_geometry::plan_point(node->location());
	map_launcher->name = node->name();
	map_launcher->first_event = launcher_node->Event1;
	map_launcher->second_event = launcher_node->Event2;
	if (map_launcher->name.empty())
		map_launcher->name = launcher_node->Event1->name();
	map_launcher->type = launcher_node->Event1->name().find_first_of("-+:") != std::string::npos
	                         ? map::launcher::track_switch
	                         : map::launcher::level_crossing;
}

void prepare_group_switches(scene_map_group const &group, SwitchMap &last_switch_map, map::object_list &entries)
{
	for (scene::basic_node *node : group.nodes)
	{
		if (!Global.map_manualswitchcontrol)
		{
			add_launcher(node, entries);
			continue;
		}
		if (auto *track = dynamic_cast<TTrack *>(node); track && track->eType == tt_Switch)
			add_manual_switch(track, last_switch_map, entries);
	}
}

} // namespace

void map::prepare()
{
	Objects.entries.clear();
	++Objects.revision;
	// the lines of the tracks are made when the map is first drawn (prepare_geometry()): until then they would only take time
	// and memory, and a game without the map never draws them
	Objects.geometry_bank = {};
	Objects.section_geometry.clear();
	Objects.road_geometry.clear();

	prepare_track_indicators(Objects.entries);

	std::unordered_map<scene::group_handle, scene_map_group> groups;
	collect_group_nodes(groups, simulation::Instances.sequence());
	collect_group_nodes(groups, simulation::Memory.sequence());
	collect_group_nodes(groups, simulation::Paths.sequence());

	for (TEventLauncher *launcher : simulation::Events.launchers())
	{
		if (launcher && launcher->group() != null_handle)
			groups[launcher->group()].nodes.push_back(launcher);
	}
	for (basic_event *source_event : simulation::Events.sequence())
	{
		if (source_event && source_event->group() != null_handle)
			groups[source_event->group()].events.push_back(source_event);
	}

	SwitchMap last_switch_map;
	for (auto const &[handle, group] : groups)
	{
		prepare_group_signals(group, Objects.entries);
		prepare_group_switches(group, last_switch_map, Objects.entries);
	}
}

void map::prepare_geometry()
{
	if (Objects.geometry_bank != null_handle)
		return;
	prepare_track_geometry();
}

map::sorted_object_list map::objects::find_in_range(glm::vec3 from, float distance) const
{
	sorted_object_list items;

	float max_distance2 = distance * distance;

	for (auto const &entry : entries)
	{
		if (std::dynamic_pointer_cast<track_indicator>(entry))
			continue;
		glm::vec3 entry_location = entry->location;
		glm::vec3 search_point = from;

		if (glm::isnan(from.y))
		{
			entry_location.y = 0.0f;
			search_point.y = 0.0f;
		}

		float dist = glm::distance2(entry_location, search_point);
		if (dist < max_distance2)
		{
			items.try_emplace(dist, entry);
		}
	}

	for (TDynamicObject *dynobj : simulation::Vehicles.sequence()) {
		if (!dynobj->Controller || dynobj->Prev())
			continue;

		glm::vec3 entry_location = world_geometry::plan_point(dynobj->GetPosition());
		glm::vec3 search_point = from;

		if (glm::isnan(from.y))
		{
			entry_location.y = 0.0f;
			search_point.y = 0.0f;
		}

		float dist = glm::distance2(entry_location, search_point);
		if (dist < max_distance2)
		{
			auto entry = std::make_shared<map::vehicle>();
			entry->dynobj = dynobj;
			entry->name = dynobj->name();
			items.try_emplace(dist, std::move(entry));
		}
	}

	return items;
}
