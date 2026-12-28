/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "application/editormodecatenaryfollow.h"
#include "application/editormode.h"
#include "application/editorprojection.h"
#include "application/editormodeshared.h"
#include "editor/editorFormat.hpp"
#include "editor/editorGeometry.hpp"

#include "editor/editorIncludeInfo.hpp"
#include "model/AnimModel.h"
#include "model/Model3d.h"
#include "scene/scenelayers.h"
#include "simulation/simulation.h"
#include "utilities/Logs.h"
#include "utilities/utilities.h"
#include "world/Event.h"
#include "world/EvLaunch.h"
#include "world/MemCell.h"
#include "world/Track.h"
#include "world/Traction.h"
#include "vehicle/DynObj.h"

#include "imgui/imgui.h"
#include "utilities/translation.h"
#include "utilities/transparenthash.h"
#include <format>
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <functional>
#include <map>
#include <set>
#include <span>
#include <optional>
#include <sstream>
#include <unordered_set>
#include <array>
#include <string_view>

namespace
{

using geometry::bezier;
using geometry::plan_distance;
using geometry::plan_of;

std::string const kBindingMark{"//$b"};
// the templates of the signalling which go with a path without a signal template of their own: the SHP resonator, read by its
// event, and the control of a block section, by the path nearest to it
std::string const kResonatorFile{"rezonator.inc"};
std::string const kControlFile{"sbl_odstep.inc"};
double constexpr kAdoptReach{12.0}; // m, of a point object from the axis of its path
double constexpr kBoundReach{30.0}; // m, of a point object bound by hand, as far as a changed path looks for it

template <typename Type_>
bool contains(std::vector<Type_> const &Items, Type_ const &Item)
{
	return std::ranges::find(Items, Item) != Items.end();
}

ImU32 colour(infra::category const Category, int const Alpha = 255)
{
	switch (Category)
	{
		using enum infra::category;
	case signal: return IM_COL32(255, 80, 80, Alpha);
	case sign: return IM_COL32(255, 220, 60, Alpha);
	case pole: return IM_COL32(160, 160, 255, Alpha);
	case catenary: return IM_COL32(80, 200, 255, Alpha);
	case logic: return IM_COL32(220, 120, 255, Alpha);
	case other: return IM_COL32(200, 200, 200, Alpha);
	case equipment: return IM_COL32(255, 150, 60, Alpha);
	case environment: return IM_COL32(110, 190, 110, Alpha);
	}
	return IM_COL32(200, 200, 200, Alpha);
}

// nodes still present in the scene; the editor deletes models outright
class live_nodes
{
  public:
	void refresh()
	{
		// a node deleted leaves an empty place in its table, which stays as long as it was
		std::array<std::size_t, 5> const sizes{simulation::Instances.sequence().size(), simulation::Traction.sequence().size(), simulation::Memory.sequence().size(), simulation::Events.launchers().size(),
		                                       static_cast<std::size_t>(std::ranges::count(simulation::Traction.sequence(), nullptr))};
		if (sizes == m_sizes && m_valid)
			return;
		m_sizes = sizes;
		m_valid = true;
		m_nodes.clear();
		for (auto const *node : simulation::Instances.sequence())
			m_nodes.insert(node);
		for (auto const *node : simulation::Traction.sequence())
			m_nodes.insert(node);
		for (auto const *node : simulation::Memory.sequence())
			m_nodes.insert(node);
		for (auto const *node : simulation::Events.launchers())
			m_nodes.insert(node);
	}
	bool alive(scene::basic_node const *Node) const
	{
		return Node != nullptr && m_nodes.contains(Node);
	}
	void forget(scene::basic_node const *Node)
	{
		m_nodes.erase(Node);
		m_valid = false;
	}

  private:
	std::unordered_set<scene::basic_node const *> m_nodes;
	std::array<std::size_t, 5> m_sizes{};
	bool m_valid{false};
};
live_nodes &live()
{
	static live_nodes nodes;
	return nodes;
}

bool alive(infra::binding const &Binding)
{
	if (Binding.type == infra::kind::include)
	{
		if (false == scene::Layers.tracked(Binding.include))
			return false;
		auto const &included{scene::Layers.instance(Binding.include)};
		return false == included.removed && false == included.dead;
	}
	return live().alive(Binding.node);
}

// placement parameters of an include
struct include_place
{
	std::string file;
	std::vector<std::string> values;
	std::array<int, 3> position{-1, -1, -1}; // indices of the values
	int yaw{-1};
	glm::dvec3 offset{0.0};
	std::string description; // name and category of the template
	std::string category; // of the description of the template
};

bool include_place_of(scene::instance_handle const Instance, include_place &Place)
{
	if (false == scene::Layers.tracked(Instance))
		return false;
	auto const &included{scene::Layers.instance(Instance)};
	if (included.removed || included.dead || included.file == nullptr)
		return false;
	// with a rotation or a scale in effect the parameters don't translate to a location in a single way
	if (included.context.rotation != glm::vec3{0.f} || included.context.scale != glm::vec3{1.f})
		return false;
	if (false == editor_includes::parse_directive(scene::Layers.directive(Instance), Place.file, Place.values))
		return false;
	static std::map<std::string, include_info, std::less<>> descriptions;
	auto found{descriptions.find(*included.file)};
	if (found == descriptions.end())
	{
		include_info info;
		std::string error;
		editor_includes::load(*included.file, info, error);
		editor_includes::suggest(*included.file, info);
		found = descriptions.try_emplace(*included.file, std::move(info)).first;
	}
	auto const &info{found->second};
	auto const index = [&](char const *Role) {
		auto const result{editor_includes::parameter_with_role(info, Role) - 1};
		double value;
		return (result >= 0 && result < static_cast<int>(Place.values.size()) && numeric(Place.values[result], value)) ? result : -1;
	};
	Place.position = {index("pos.x"), index("pos.y"), index("pos.z")};
	Place.yaw = index("rot.y");
	Place.offset = included.context.offset;
	Place.description = info.name + ' ' + info.category;
	Place.category = info.category;
	return Place.position[0] >= 0 && Place.position[1] >= 0 && Place.position[2] >= 0;
}

glm::dvec3 include_location(include_place const &Place)
{
	glm::dvec3 result{Place.offset};
	for (int axis = 0; axis < 3; ++axis)
	{
		double value{0.0};
		numeric(Place.values[Place.position[axis]], value);
		result[axis] += value;
	}
	return result;
}

// points which define the object, and its rotation around the vertical axis if it has one
bool object_points(infra::binding const &Binding, std::vector<glm::dvec3> &Points, std::optional<double> &Yaw)
{
	Points.clear();
	Yaw.reset();
	switch (Binding.type)
	{
	case infra::kind::model:
	{
		auto const *model{static_cast<TAnimModel const *>(Binding.node)};
		Points.push_back(model->location());
		Yaw = model->Angles().y;
		return true;
	}
	case infra::kind::include:
	{
		include_place place;
		if (false == include_place_of(Binding.include, place))
			return false;
		Points.push_back(include_location(place));
		if (place.yaw >= 0)
		{
			double value{0.0};
			numeric(place.values[place.yaw], value);
			Yaw = value;
		}
		return true;
	}
	case infra::kind::traction:
	{
		auto const *traction{static_cast<TTraction const *>(Binding.node)};
		Points = {traction->pPoint1, traction->pPoint2, traction->pPoint3, traction->pPoint4};
		return true;
	}
	case infra::kind::memcell:
	case infra::kind::launcher: Points.push_back(Binding.node->location()); return true;
	}
	return false;
}

std::string object_key(infra::binding const &Binding)
{
	std::string result;
	switch (Binding.type)
	{
	case infra::kind::model:
	{
		auto const *model{static_cast<TAnimModel const *>(Binding.node)};
		result = model->Model() != nullptr ? model->Model()->NameGet() : std::string{};
		break;
	}
	case infra::kind::include: result = *scene::Layers.instance(Binding.include).file; break;
	case infra::kind::traction: break;
	case infra::kind::memcell:
	case infra::kind::launcher: result = Binding.node->name(); break;
	}
	if (result.empty() || result.find_first_of(" \t\r\n") != std::string::npos)
		result = "-";
	return result;
}

std::string object_label(infra::binding const &Binding)
{
	switch (Binding.type)
	{
	case infra::kind::model:
	{
		auto const *model{static_cast<TAnimModel const *>(Binding.node)};
		auto name{model->Model() != nullptr ? model->Model()->NameGet() : std::string{}};
		if (false == model->name().empty() && model->name() != "none")
			name = model->name() + " (" + name + ')';
		return name;
	}
	case infra::kind::include: return *scene::Layers.instance(Binding.include).file;
	case infra::kind::traction: return Binding.node->name().empty() || Binding.node->name() == "none" ? std::string{"traction"} : Binding.node->name();
	case infra::kind::memcell: return "memcell " + Binding.node->name();
	case infra::kind::launcher: return "eventlauncher " + Binding.node->name();
	}
	return {};
}

void move_model(TAnimModel *Model, glm::dvec3 const &Location, glm::vec3 const &Angles)
{
	if (glm::distance(Model->location(), Location) > 1e-6)
	{
		simulation::Region->erase(Model);
		Model->location(Location);
		simulation::Region->insert(Model);
	}
	Model->Angles(Angles);
}

void move_traction(TTraction *Traction, std::array<glm::dvec3, 4> const &Points)
{
	if (Traction->pPoint1 == Points[0] && Traction->pPoint2 == Points[1] && Traction->pPoint3 == Points[2] && Traction->pPoint4 == Points[3])
		return;
	// the height of the lowest dropper stays the same
	auto const minheight{(Traction->pPoint3.y - Traction->pPoint1.y + Traction->pPoint4.y - Traction->pPoint2.y) * 0.5 - Traction->fHeightDifference};
	simulation::Region->erase_and_unregister(Traction);
	Traction->pPoint1 = Points[0];
	Traction->pPoint2 = Points[1];
	Traction->pPoint3 = Points[2];
	Traction->pPoint4 = Points[3];
	Traction->fHeightDifference = (Points[2].y - Points[0].y + Points[3].y - Points[1].y) * 0.5 - minheight;
	Traction->Init();
	Traction->location(glm::mix(Points[1], Points[0], 0.5));
	Traction->m_area.radius = -1.f;
	simulation::Region->insert_and_register(Traction);
	GfxRenderer->Erase(Traction->m_geometry);
	Traction->m_geometry = gfx::geometry_handle{};
	if (auto const &section{simulation::Region->section(Traction->location())}; section.m_geometrycreated)
		Traction->create_geometry(section.m_geometrybank);
	Traction->mark_dirty();
}

void move_memcell(TMemCell *Memcell, glm::dvec3 const &Location)
{
	if (glm::distance(Memcell->location(), Location) <= 1e-6)
		return;
	simulation::Region->erase(Memcell);
	Memcell->location(Location);
	simulation::Region->insert(Memcell);
}

void move_launcher(TEventLauncher *Launcher, glm::dvec3 const &Location)
{
	if (glm::distance(Launcher->location(), Location) <= 1e-6)
		return;
	// global and radio launchers aren't a part of the region
	auto const placed{false == Launcher->IsGlobal() && false == Launcher->IsRadioActivated()};
	if (placed)
		simulation::Region->erase(Launcher);
	Launcher->location(Location);
	if (placed)
		simulation::Region->insert(Launcher);
	Launcher->mark_dirty();
}

// bounding circle of the paths of a track, in the plan
struct track_area
{
	TTrack *track{nullptr};
	glm::dvec3 centre{0.0};
	double radius{0.0};
};

track_area area_of(TTrack &Track)
{
	track_area result;
	result.track = &Track;
	std::vector<glm::dvec3> points;
	for (auto const &path : Track.m_paths)
	{
		auto const &start{path.points[segment_data::point::start]};
		auto const &end{path.points[segment_data::point::end]};
		points.insert(points.end(), {start, end, start + path.points[segment_data::point::control1], end + path.points[segment_data::point::control2]});
	}
	if (points.empty())
		return result;
	for (auto const &point : points)
		result.centre += point / static_cast<double>(points.size());
	for (auto const &point : points)
		result.radius = std::max(result.radius, plan_distance(point, result.centre));
	return result;
}

// the point lies sideways of the path, not beyond one of its ends
bool beside(infra::station const &Station, glm::dvec3 const &Point, bool const Interior)
{
	if (Interior)
		return true;
	auto const axis{infra::frame_at(Station)};
	return std::abs(glm::dot(plan_of(Point - axis.point), axis.forward)) <= 0.5;
}

// nearest point of the tracks, sideways from the axis within the corridor
template <typename Areas_>
bool nearest_beside(Areas_ const &Areas, glm::dvec3 const &Point, double const Corridor, infra::station &Station)
{
	auto best{-1.0};
	for (auto const &entry : Areas)
	{
		track_area const &area = entry;
		if (plan_distance(Point, area.centre) > area.radius + Corridor)
			continue;
		infra::station station;
		bool interior;
		auto const distance{infra::project(*area.track, Point, station, interior)};
		if (distance <= Corridor && (best < 0.0 || distance < best) && beside(station, Point, interior))
		{
			best = distance;
			Station = station;
		}
	}
	return best >= 0.0;
}

// paths of the whole scenery by cells of the plan, for the lookups reaching up to kReach from the axis
class track_index
{
  public:
	static constexpr double kReach{55.0};
	void add(TTrack &Track)
	{
		auto const index{m_areas.size()};
		m_areas.push_back(area_of(Track));
		std::set<cell_key> cells;
		for (auto const &path : Track.m_paths)
			for (auto const &point : infra::outline(path, kCell * 0.5))
				add_cells(point, cells);
		for (auto const &cell : cells)
			m_cells[cell].push_back(index);
	}
	bool nearest(glm::dvec3 const &Point, double const Corridor, infra::station &Station) const
	{
		auto const cell{m_cells.find({key(Point.x), key(Point.z)})};
		if (cell == m_cells.end())
			return false;
		std::vector<std::reference_wrapper<track_area const>> areas;
		for (auto const index : cell->second)
			areas.emplace_back(m_areas[index]);
		return nearest_beside(areas, Point, std::min(Corridor, kReach), Station);
	}
	bool empty() const
	{
		return m_areas.empty();
	}

  private:
	static constexpr double kCell{64.0};
	using cell_key = std::pair<long long, long long>;
	static long long key(double const Value)
	{
		return static_cast<long long>(std::floor(Value / kCell));
	}
	// the cells within the reach of a point of the outline, a quarter of a cell over it
	static void add_cells(glm::dvec3 const &Point, std::set<cell_key> &Cells)
	{
		for (auto x = key(Point.x - kReach - kCell * 0.25); x <= key(Point.x + kReach + kCell * 0.25); ++x)
			for (auto z = key(Point.z - kReach - kCell * 0.25); z <= key(Point.z + kReach + kCell * 0.25); ++z)
				Cells.insert({x, z});
	}
	std::vector<track_area> m_areas;
	std::map<cell_key, std::vector<std::size_t>> m_cells;
};

struct cell_reader
{
	TTrack *track{nullptr};
	std::string event;
	std::string cell;
	bool loose{false};
};

class event_links
{
  public:
	event_links()
	{
		read_tracks();
		std::unordered_set<scene::basic_node const *> models(simulation::Instances.sequence().begin(), simulation::Instances.sequence().end());
		std::unordered_set<scene::basic_node const *> cells(simulation::Memory.sequence().begin(), simulation::Memory.sequence().end());
		for (auto *event : simulation::Events.sequence())
		{
			if (event == nullptr)
				continue;
			read_named(event);
			link_shown(event, models, cells);
		}
		add_cells();
		std::ranges::sort(m_named, [](auto const &A, auto const &B) { return A.first < B.first; });
	}
	std::vector<TMemCell *> cells_of(infra::binding const &Binding) const
	{
		std::vector<TMemCell *> result;
		switch (Binding.type)
		{
		case infra::kind::memcell: result.push_back(static_cast<TMemCell *>(Binding.node)); break;
		case infra::kind::include:
		{
			if (auto const found{m_included.find(Binding.include)}; found != m_included.end())
				result = found->second;
			break;
		}
		case infra::kind::model:
		{
			if (auto const found{m_cells.find(Binding.node)}; found != m_cells.end())
				result = found->second;
			if (auto const &name{Binding.node->name()}; result.empty() && name.size() >= 3 && name != "none")
				add_named_near(*Binding.node, result);
			break;
		}
		default: break;
		}
		return result;
	}
	std::vector<cell_reader> readers_of(std::span<TMemCell *const> const Cells) const
	{
		std::vector<cell_reader> result;
		for (auto const *cell : Cells)
		{
			auto const found{m_readers.find(cell)};
			if (found == m_readers.end())
				continue;
			for (auto const &reader : found->second)
				if (std::ranges::none_of(result, [&](cell_reader const &Reader) { return Reader.track == reader.track; }))
					result.push_back(reader);
		}
		return result;
	}

  private:
	static constexpr double kCellReach{60.0};
	using node_set = std::unordered_set<scene::basic_node const *>;
	// the paths by their names, for the events written loose
	std::unordered_map<std::string, TTrack *, transparent_string_hash, std::equal_to<>> named;

	void read_tracks()
	{
		for (auto *track : simulation::Paths.sequence())
			if (track != nullptr && false == track->m_editorremoved && false == track->name().empty() && track->name() != "none")
				named.try_emplace(track->name(), track);
		for (auto *track : simulation::Paths.sequence())
		{
			if (track == nullptr || track->m_editorremoved)
				continue;
			for (auto const *sequence : {&track->m_events0, &track->m_events1, &track->m_events2, &track->m_events0all, &track->m_events1all, &track->m_events2all})
				for (auto const &[name, target] : *sequence)
					read(track, target != nullptr ? target : simulation::Events.FindEvent(name), name.empty());
		}
	}
	// the event written loose as <path>:event<n>
	void read_named(basic_event *event)
	{
		static std::set<std::string, std::less<>> const kinds{"event0", "event1", "event2", "eventall0", "eventall1", "eventall2"};
		auto const &name{event->name()};
		auto const colon{name.rfind(':')};
		if (colon != std::string::npos && colon > 0 && kinds.contains(name.substr(colon + 1)))
		{
			auto const track{named.find(name.substr(0, colon))};
			if (track != named.end())
				read(track->second, event, true);
		}
	}
	// the models and the memory cells an event of a multiple one works on
	static void targets_of(basic_event const *child, node_set const &models, node_set const &cells, std::vector<scene::basic_node const *> &shown, std::vector<TMemCell *> &set)
	{
		auto const setter{dynamic_cast<updatevalues_event const *>(child) != nullptr || dynamic_cast<copyvalues_event const *>(child) != nullptr};
		for (auto *target : child->target_nodes()) // NOSONAR
		{
			if (models.contains(target) && false == contains(shown, static_cast<scene::basic_node const *>(target)))
				shown.push_back(target);
			else if (setter && cells.contains(target) && false == contains(set, static_cast<TMemCell *>(target)))
				set.push_back(static_cast<TMemCell *>(target));
		}
	}
	// the models a multiple event shows with the memory cells it sets
	void link_shown(basic_event const *event, node_set const &models, node_set const &cells)
	{
		auto const *multi{dynamic_cast<multi_event const *>(event)};
		if (multi == nullptr)
			return;
		std::vector<scene::basic_node const *> shown;
		std::vector<TMemCell *> set;
		for (auto const *child : multi->children())
			targets_of(child, models, cells, shown, set);
		if (shown.size() > 4 || set.size() > 4)
			return;
		for (auto const *model : shown)
			for (auto *cell : set)
				if (plan_distance(model->location(), cell->location()) <= kCellReach && false == contains(m_cells[model], cell))
					m_cells[model].push_back(cell);
	}
	void add_cells()
	{
		for (auto *cell : simulation::Memory.sequence())
		{
			if (cell == nullptr)
				continue;
			if (cell->m_instance != 0)
				m_included[cell->m_instance].push_back(cell);
			if (false == cell->name().empty() && cell->name() != "none")
				m_named.emplace_back(cell->name(), cell);
		}
	}
	void read(TTrack *Track, basic_event *Event, bool const Loose)
	{
		std::vector pending{Event};
		std::unordered_set<basic_event *> seen;
		while (false == pending.empty())
		{
			auto *pendingEvent{pending.back()};
			pending.pop_back();
			if (pendingEvent == nullptr || false == seen.insert(pendingEvent).second)
				continue;
			if (auto const *multi{dynamic_cast<multi_event const *>(pendingEvent)})
			{
				auto const children{multi->children()};
				pending.insert(pending.end(), children.begin(), children.end());
				continue;
			}
			if (dynamic_cast<getvalues_event const *>(pendingEvent) == nullptr)
				continue;
			auto const targets{pendingEvent->target_nodes()};
			if (targets.empty())
				continue;
			auto &list{m_readers[targets.front()]};
			if (std::ranges::none_of(list, [&](cell_reader const &Reader) { return Reader.track == Track; }))
				list.emplace_back(Track, Event->name(), targets.front()->name(), Loose);
		}
	}
	// the cells whose names start with the name of the node, within kCellReach of it
	void add_named_near(scene::basic_node const &Node, std::vector<TMemCell *> &Cells) const
	{
		auto const &name{Node.name()};
		for (auto entry{std::ranges::lower_bound(m_named, name, {}, &std::pair<std::string, TMemCell *>::first)};
		     entry != m_named.end() && entry->first.compare(0, name.size(), name) == 0; ++entry)
			if (plan_distance(entry->second->location(), Node.location()) <= kCellReach)
				Cells.push_back(entry->second);
	}
	std::unordered_map<scene::basic_node const *, std::vector<cell_reader>> m_readers;
	std::unordered_map<scene::basic_node const *, std::vector<TMemCell *>> m_cells;
	std::unordered_map<scene::instance_handle, std::vector<TMemCell *>> m_included;
	std::vector<std::pair<std::string, TMemCell *>> m_named;
};

// lookup of points by a grid of 1 m cells in the plan
template <typename Type_>
class point_grid
{
  public:
	void add(glm::dvec3 const &Point, Type_ Item)
	{
		m_cells[key(Point)].emplace_back(Point, Item);
	}
	template <typename Match_>
	std::optional<Type_> find(glm::dvec3 const &Point, double const Tolerance, Match_ const &Match) const
	{
		auto const [column, row]{key(Point)};
		for (auto x = column - 1; x <= column + 1; ++x)
			for (auto z = row - 1; z <= row + 1; ++z)
			{
				auto const cell{m_cells.find({x, z})};
				if (cell == m_cells.end())
					continue;
				if (auto const found{find_among(cell->second, Point, Tolerance, Match)}; found.has_value())
					return found;
			}
		return std::nullopt;
	}

  private:
	using cell_key = std::pair<long long, long long>;
	static cell_key key(glm::dvec3 const &Point)
	{
		return {static_cast<long long>(std::floor(Point.x)), static_cast<long long>(std::floor(Point.z))};
	}
	using cell_items = std::vector<std::pair<glm::dvec3, Type_>>;
	template <typename Match_>
	static std::optional<Type_> find_among(cell_items const &Items, glm::dvec3 const &Point, double const Tolerance, Match_ const &Match)
	{
		for (auto const &entry : Items)
			if (glm::distance(entry.first, Point) <= Tolerance && Match(entry.second))
				return entry.second;
		return std::nullopt;
	}
	std::map<cell_key, cell_items> m_cells;
};

double turn_of(infra::binding const &Binding, double const Yaw)
{
	auto const axis{infra::frame_at(Binding.anchors.front().at)};
	return clamp_circular(Yaw - infra::heading(axis.forward));
}

// the objects which the stored bindings can name, by their locations
struct bindable_objects
{
	point_grid<TTrack *> paths;
	point_grid<TAnimModel *> models;
	point_grid<TTraction *> traction;
	point_grid<scene::basic_node *> logic;
	point_grid<scene::instance_handle> includes;

	bindable_objects()
	{
		add_paths();
		add_models();
		add_logic();
		add_includes();
	}
	void add_paths()
	{
		for (auto *track : simulation::Paths.sequence())
			if (track != nullptr && false == track->m_editorremoved)
				for (auto const &path : track->m_paths)
					paths.add(path.points[segment_data::point::start], track);
	}
	// the models and the traction
	void add_models()
	{
		for (auto *model : simulation::Instances.sequence())
			if (model != nullptr && false == model->from_template() && model->Model() != nullptr)
				models.add(model->location(), model);
		for (auto *piece : simulation::Traction.sequence())
			if (piece != nullptr && false == piece->from_template())
				traction.add(piece->pPoint1, piece);
	}
	// the memory cells and the event launchers
	void add_logic()
	{
		for (auto *memcell : simulation::Memory.sequence())
			if (memcell != nullptr && false == memcell->from_template())
				logic.add(memcell->location(), memcell);
		for (auto *launcher : simulation::Events.launchers())
			if (launcher != nullptr && false == launcher->from_template())
				logic.add(launcher->location(), launcher);
	}
	void add_includes()
	{
		for (scene::instance_handle handle = 1; handle <= scene::Layers.instance_count(); ++handle)
		{
			include_place place;
			if (include_place_of(handle, place))
				includes.add(include_location(place), handle);
		}
	}
};

// the object of the kind named found at the location, into the binding; false when there's none
bool find_object(std::string_view const kindname, glm::dvec3 const &location, std::string const &key, double const tolerance, bindable_objects const &Objects, infra::binding &binding)
{
	auto found{false};
	if (kindname == infra::name(infra::kind::model))
	{
		binding.type = infra::kind::model;
		auto const model{Objects.models.find(location, tolerance, [&key](TAnimModel const *Model) { return Model->Model()->NameGet() == key; })};
		if ((found = model.has_value()))
			binding.node = *model;
	}
	else if (kindname == infra::name(infra::kind::include))
	{
		binding.type = infra::kind::include;
		auto const handle{Objects.includes.find(location, tolerance, [&key](scene::instance_handle Handle) { return *scene::Layers.instance(Handle).file == key; })};
		if ((found = handle.has_value()))
			binding.include = *handle;
	}
	else if (kindname == infra::name(infra::kind::traction))
	{
		binding.type = infra::kind::traction;
		auto const piece{Objects.traction.find(location, tolerance, [](TTraction *) { return true; })};
		if ((found = piece.has_value()))
			binding.node = *piece;
	}
	else if (kindname == infra::name(infra::kind::memcell) || kindname == infra::name(infra::kind::launcher))
	{
		binding.type = (kindname == infra::name(infra::kind::memcell) ? infra::kind::memcell : infra::kind::launcher);
		auto const node{Objects.logic.find(location, tolerance, [&binding, &key](scene::basic_node *Node) {
			auto const ismemcell{dynamic_cast<TMemCell *>(Node) != nullptr};
			return ismemcell == (binding.type == infra::kind::memcell) && (key == "-" || Node->name() == key);
		})};
		if ((found = node.has_value()))
			binding.node = *node;
	}
	return found;
}

// an anchor of the binding read from its line; false when no path has its ends there
bool read_anchor(std::istringstream &line, scene::layer_context const &Context, bindable_objects const &Objects, double const tolerance, std::vector<glm::dvec3> const &points, int const i, infra::binding &binding)
{
	int path{0};
	glm::dvec3 start;
	glm::dvec3 end;
	line >> path >> start.x >> start.y >> start.z >> end.x >> end.y >> end.z;
	start = Context.to_world(start);
	end = Context.to_world(end);
	auto const track{Objects.paths.find(start, tolerance, [&path, &start, &tolerance, &end](TTrack *Track) {
		return path >= 0 && path < static_cast<int>(Track->m_paths.size()) &&
		       glm::distance(Track->m_paths[path].points[segment_data::point::start], start) <= tolerance &&
		       glm::distance(Track->m_paths[path].points[segment_data::point::end], end) <= tolerance;
	})};
	if (line.fail() || false == track.has_value())
		return false;
	auto const &point{points[std::min<std::size_t>(i, points.size() - 1)]};
	binding.anchors.push_back(infra::make_anchor(*track, path, point));
	return true;
}

// format of the lines, coordinates in the space of the file:
//   <kind> <category> <x y z of the object> <file or name, - if none> <turns 0/1> <anchor count> { <path> <start x y z> <end x y z> }
// the object is the model, the include (position from its parameters), the traction piece (its first point), the memory
// cell or the event launcher found at the location; the anchors name the paths by their ends
std::optional<infra::binding> read_binding(std::string const &Text, scene::layer_context const &Context, bindable_objects const &Objects)
{
	double const tolerance{0.05};
	std::istringstream line{Text};
	std::string kindname;
	std::string key;
	int group{0};
	int turns{0};
	int count{0};
	glm::dvec3 location;
	line >> kindname >> group >> location.x >> location.y >> location.z >> key >> turns >> count;
	if (line.fail() || count < 1 || count > 4)
		return std::nullopt;
	location = Context.to_world(location);
	infra::binding binding;
	binding.group = static_cast<infra::category>(std::clamp(group, 0, static_cast<int>(infra::category::environment)));
	binding.turns = (turns != 0);
	auto found{find_object(kindname, location, key, tolerance, Objects, binding)};
	std::vector<glm::dvec3> points;
	std::optional<double> yaw;
	if (false == found || false == object_points(binding, points, yaw))
		return std::nullopt;
	int read{0};
	while (found && read < count)
	{
		found = read_anchor(line, Context, Objects, tolerance, points, read, binding);
		++read;
	}
	if (false == found || binding.anchors.size() != points.size())
		return std::nullopt;
	binding.turns = binding.turns && yaw.has_value();
	if (binding.turns)
		binding.yaw = turn_of(binding, *yaw);
	binding.label = object_label(binding);
	return binding;
}

} // namespace

void editor_mode::infra_load()
{
	if (m_bindings_loaded || scene::Layers.empty())
		return;
	m_bindings_loaded = true;
	auto const marked{scene::Layers.marked_layers(kBindingMark)};
	if (marked.empty())
		return;

	bindable_objects const objects;
	auto resolved{0};
	for (auto const layer : marked)
	{
		auto const &context{scene::Layers.layer(layer).context_insert()};
		for (auto const &text : scene::Layers.marked(layer, kBindingMark))
		{
			if (text.empty() || text.front() == '#')
				continue;
			auto binding{read_binding(text, context, objects)};
			if (false == binding.has_value())
			{
				m_bindings_unresolved.emplace_back(layer, text);
				continue;
			}
			m_bindings.push_back(std::move(*binding));
			++resolved;
		}
	}
	WriteLog(std::format("Editor: {} object(s) bound to the paths read from the scenery{}", resolved,
	                     m_bindings_unresolved.empty() ? std::string{} : std::format(", {} binding(s) whose objects or paths weren't found are kept as they are", m_bindings_unresolved.size())),
	         logtype::generic);
}

void editor_mode::infra_forget(scene::basic_node const *Node)
{
	live().forget(Node);
	auto const held = [Node](infra::binding const &Binding) { return Binding.type != infra::kind::include && Binding.node == Node; };
	std::erase_if(m_bindings, held);
	std::erase_if(m_infra_buffer, [&held](infra::object_state const &State) { return held(State.saved); });
	for (auto &candidate : m_infra.candidates)
		if (held(candidate.binding))
			candidate.binding.node = nullptr;
}

void editor_mode::infra_store()
{
	if (false == m_bindings_loaded || scene::Layers.empty())
		return;
	// the nodes of the scene are gathered only for bindings to check: in a big scenery that takes a tenth of a second
	if (false == m_bindings.empty())
		live().refresh();
	std::erase_if(m_bindings, [](infra::binding const &Binding) { return false == alive(Binding); });

	std::map<scene::layer_handle, std::vector<std::string>> lines;
	for (auto const layer : scene::Layers.marked_layers(kBindingMark))
		lines[layer];
	for (auto const &[entryFirst, entrySecond] : m_bindings_unresolved)
		lines[entryFirst].push_back(entrySecond);
	for (auto const &binding : m_bindings)
	{
		std::vector<glm::dvec3> points;
		if (std::optional<double> yaw; binding.adopted || binding.anchors.empty() || false == object_points(binding, points, yaw))
			continue;
		auto layer{scene::Layers.resolve(binding.anchors.front().at.track->layer())};
		if (false == scene::Layers.valid(layer) || false == scene::Layers.accepts(layer))
			layer = scene::Layers.active();
		if (false == scene::Layers.valid(layer))
			layer = 1;
		auto const &context{scene::Layers.layer(layer).context_insert()};
		auto const local = [&](glm::dvec3 const &Point) {
			auto const point{context.to_local(Point)};
			return format("%.4f %.4f %.4f", point.x, point.y, point.z);
		};
		auto text{std::format("{} {} {} {} {} {}", infra::name(binding.type), static_cast<int>(binding.group), local(points.front()), object_key(binding), binding.turns ? '1' : '0', binding.anchors.size())};
		for (auto const &anchor : binding.anchors)
		{
			auto const &path{anchor.at.track->m_paths[anchor.at.path]};
			text += std::format(" {} {} {}", anchor.at.path, local(path.points[segment_data::point::start]), local(path.points[segment_data::point::end]));
		}
		lines[layer].push_back(std::move(text));
	}
	for (auto &[entryFirst, entrySecond] : lines)
	{
		if (false == entrySecond.empty())
			entrySecond.emplace(entrySecond.begin(), "# objects bound to the paths in the track editor, they follow changes of the track; the simulation skips these lines");
		scene::Layers.mark(entryFirst, kBindingMark, std::move(entrySecond));
	}
}

std::vector<TTrack *> editor_mode::infra_scope() const
{
	std::vector<TTrack *> result;
	auto const add = [&](TTrack *Track) {
		if (Track != nullptr && false == Track->m_editorremoved && editor_track::is_supported(*Track) && false == contains(result, Track))
			result.push_back(Track);
	};
	auto *selected{selected_track()};
	switch (m_infra.scope)
	{
	case 0: add(selected); break;
	case 1:
		if (selected != nullptr)
			for (auto const &span : editor_track::run_route(*selected, m_infra.reach).spans)
				add(span.track);
		break;
	case 2:
		for (auto const &span : m_profile.route.spans)
			add(span.track);
		break;
	case 3:
		for (auto *track : simulation::Paths.sequence())
			if (track != nullptr && false == track->m_editorremoved && editor_track::is_supported(*track))
				result.push_back(track);
		break;
	default: break;
	}
	return result;
}

infra::binding *editor_mode::infra_find(infra::binding const &Binding)
{
	for (auto &binding : m_bindings)
		if (binding.same(Binding))
			return &binding;
	return nullptr;
}

std::string editor_mode::infra_carried_note()
{
	auto const count{m_infra_carried.size()};
	m_infra_carried.clear();
	return count > 0 ? format(STR_P("\n%zu object by the tracks moved sideways with them", "\n%zu objects by the tracks moved sideways with them", count), count) : std::string{};
}

int editor_mode::infra_bound_count() const
{
	return static_cast<int>(std::ranges::count_if(m_bindings, [](infra::binding const &Binding) { return false == Binding.adopted; }));
}

namespace
{

// the paths of the scope: an index of them, their names and the parts of them along the run of a path which reads an object
struct scope_paths
{
	track_index index;
	std::unordered_set<std::string, transparent_string_hash, std::equal_to<>> names;
	std::unordered_set<TTrack const *> scope;
	std::unordered_map<TTrack *, std::vector<track_area>> threads;

	std::vector<track_area> const &thread_of(TTrack *Reader)
	{
		if (auto const found{threads.find(Reader)}; found != threads.end())
			return found->second;
		std::vector<track_area> areas;
		for (auto const &span : editor_track::run_route(*Reader, 250.0).spans)
			if (scope.contains(span.track) && std::ranges::none_of(areas, [&](track_area const &Area) { return Area.track == span.track; }))
				areas.push_back(area_of(*span.track));
		return threads.try_emplace(Reader, std::move(areas)).first->second;
	}
};

} // namespace

// the objects standing by the paths of the scope being looked for
struct editor_mode::infra_recognition
{
	editor_mode &mode;
	infra_window &state;
	double const corridor;

	// an object looked at: the points which define it, the place of the scope nearest to it
	struct finding
	{
		infra::binding Binding;
		double Reach;
		std::vector<glm::dvec3> points{};
		infra_candidate candidate{};
		infra::station geometric{};
		bool nearby{false};
	};

	static void take_reader(scope_paths &paths, std::vector<cell_reader> const &readers, finding &found, infra::station &station);
	bool bind_read(scope_paths &paths, std::vector<cell_reader> const &readers, finding &found);
	static bool bind_nearest(scope_paths const &paths, finding &found);
	void add(scope_paths &paths, event_links const &links, infra::binding Binding, std::string_view const Reason, double const Reach);
	void add_models(scope_paths &paths, event_links const &links);
	void add_includes(scope_paths &paths, event_links const &links);
	void add_traction(scope_paths &paths, event_links const &links);
	void add_logic(scope_paths &paths, event_links const &links);
};

// of the paths reading the object the one whose run passes the nearest to it, station: the place on it
void editor_mode::infra_recognition::take_reader(scope_paths &paths, std::vector<cell_reader> const &readers, finding &found, infra::station &station)
{
	auto best{-1.0};
	for (auto const &reader : readers)
	{
		infra::station at;
		if (auto const &thread{paths.thread_of(reader.track)}; false == nearest_beside(thread, found.points.front(), std::max(found.Reach, 25.0), at))
			continue;
		auto const distance{plan_distance(infra::frame_at(at).point, found.points.front())};
		if (best < 0.0 || distance < best)
		{
			best = distance;
			station = at;
			found.candidate.reader = reader.track;
			found.candidate.event = reader.event;
			found.candidate.cell = reader.cell;
			found.candidate.loose = reader.loose;
		}
	}
}

// the object bound to the path which reads it; false when that one is elsewhere
bool editor_mode::infra_recognition::bind_read(scope_paths &paths, std::vector<cell_reader> const &readers, finding &found)
{
	infra::station station;
	take_reader(paths, readers, found, station);
	if (found.candidate.reader == nullptr)
	{
		state.elsewhere += found.nearby ? 1 : 0;
		return false;
	}
	if (auto const &thread{paths.thread_of(found.candidate.reader)}; found.nearby && found.geometric.track != station.track && std::ranges::none_of(thread, [&](track_area const &Area) { return Area.track == found.geometric.track; }))
	{
		found.candidate.nearer = found.geometric.track;
		found.candidate.nearer_foot = infra::frame_at(found.geometric).point;
	}
	found.Binding.anchors.push_back(infra::make_anchor(station, found.points.front()));
	if (found.Binding.group == infra::category::other && found.Binding.type != infra::kind::memcell)
		found.Binding.group = infra::category::signal;
	return true;
}

// the points of the object bound to the paths nearest to them; false when one of them has none
bool editor_mode::infra_recognition::bind_nearest(scope_paths const &paths, finding &found)
{
	for (auto const &point : found.points)
	{
		infra::station station;
		if (false == paths.index.nearest(point, found.Reach, station))
			return false;
		found.Binding.anchors.push_back(infra::make_anchor(station, point));
	}
	return true;
}

void editor_mode::infra_recognition::add(scope_paths &paths, event_links const &links, infra::binding Binding, std::string_view const Reason, double const Reach)
{
	finding found{std::move(Binding), Reach};
	std::optional<double> yaw;
	if (false == object_points(found.Binding, found.points, yaw))
		return;
	auto const cells{found.points.size() == 1 ? links.cells_of(found.Binding) : std::vector<TMemCell *>{}};
	auto const readers{links.readers_of(cells)};
	found.nearby = paths.index.nearest(found.points.front(), Reach, found.geometric);
	if (false == readers.empty())
	{
		if (false == bind_read(paths, readers, found))
			return;
	}
	else
	{
		if (false == bind_nearest(paths, found))
			return;
		found.candidate.unread = (false == cells.empty() && found.Binding.type != infra::kind::memcell && found.Binding.group == infra::category::signal);
	}
	if (std::abs(found.Binding.anchors.front().height) > 40.0)
		return;
	found.Binding.turns = yaw.has_value() && found.Binding.type != infra::kind::traction;
	if (found.Binding.turns)
		found.Binding.yaw = turn_of(found.Binding, *yaw);
	found.Binding.label = object_label(found.Binding);
	found.candidate.offset = found.Binding.anchors.front().offset;
	found.candidate.reason = Reason;
	auto const *existing{mode.infra_find(found.Binding)};
	found.candidate.bound = (existing != nullptr && false == existing->adopted);
	found.candidate.chosen = (false == found.candidate.bound && found.Binding.group != infra::category::other && found.Binding.group != infra::category::environment);
	found.candidate.binding = std::move(found.Binding);
	state.read += found.candidate.reader != nullptr ? 1 : 0;
	state.overruled += found.candidate.nearer != nullptr ? 1 : 0;
	state.unread += found.candidate.unread ? 1 : 0;
	state.candidates.push_back(std::move(found.candidate));
}

void editor_mode::infra_recognition::add_models(scope_paths &paths, event_links const &links)
{
	for (auto *model : simulation::Instances.sequence())
	{
		// models of the includes follow along with their include
		if (model == nullptr || model->from_template() || model->Model() == nullptr)
			continue;
		infra::binding binding;
		binding.type = infra::kind::model;
		binding.node = model;
		binding.group = infra::classify(model->Model()->NameGet() + ' ' + model->name(), state.rules);
		add(paths, links, binding, binding.group == infra::category::other ? STR("nearby, no rule matches the file name") : STR("the file name matches a rule"), corridor);
	}
}

void editor_mode::infra_recognition::add_includes(scope_paths &paths, event_links const &links)
{
	for (scene::instance_handle handle = 1; handle <= scene::Layers.instance_count(); ++handle)
	{
		include_place place;
		if (false == include_place_of(handle, place))
			continue;
		infra::binding binding;
		binding.type = infra::kind::include;
		binding.include = handle;
		// the kind the description of the template names, else by the rules
		if (auto const named{infra::category_named(place.category)})
		{
			binding.group = *named;
			add(paths, links, binding, STR("the description of the template says what it is"), corridor);
			continue;
		}
		binding.group = infra::classify(place.file + ' ' + place.description, state.rules);
		add(paths, links, binding, binding.group == infra::category::other ? STR("nearby, no rule matches the template or its description") : STR("the template or its description matches a rule"), corridor);
	}
}

void editor_mode::infra_recognition::add_traction(scope_paths &paths, event_links const &links)
{
	for (auto *piece : simulation::Traction.sequence())
	{
		if (piece == nullptr || piece->from_template())
			continue;
		infra::binding binding;
		binding.type = infra::kind::traction;
		binding.node = piece;
		binding.group = infra::category::catenary;
		add(paths, links, binding, STR("wire over the track"), corridor);
	}
}

// the memory cells and the event launchers
void editor_mode::infra_recognition::add_logic(scope_paths &paths, event_links const &links)
{
	for (auto *memcell : simulation::Memory.sequence())
	{
		if (memcell == nullptr || memcell->from_template())
			continue;
		infra::binding binding;
		binding.type = infra::kind::memcell;
		binding.node = memcell;
		binding.group = infra::category::logic;
		auto const named{false == memcell->asTrackName.empty() && paths.names.contains(memcell->asTrackName)};
		add(paths, links, binding, named ? format(STR_C("names the path %s"), memcell->asTrackName.c_str()) : STR("nearby"), named ? std::max(corridor, 50.0) : corridor);
	}
	for (auto *launcher : simulation::Events.launchers())
	{
		if (launcher == nullptr || launcher->from_template())
			continue;
		infra::binding binding;
		binding.type = infra::kind::launcher;
		binding.node = launcher;
		binding.group = infra::category::logic;
		add(paths, links, binding, STR("nearby"), corridor);
	}
}

void editor_mode::infra_recognize()
{
	auto &state{m_infra};
	infra_load();
	state.candidates.clear();
	state.hovered = -1;
	state.error.clear();
	state.status.clear();
	state.tracks = infra_scope();
	if (state.tracks.empty())
	{
		if (state.scope == 2)
			state.error = STR_C("Open the vertical profile of a route first");
		else if (state.scope == 3)
			state.error = STR_C("The scenery has no paths the editor can handle");
		else
			state.error = STR_C("Select a path first");
		return;
	}
	state.read = 0;
	state.overruled = 0;
	state.unread = 0;
	state.elsewhere = 0;
	scope_paths paths;
	paths.scope.insert(state.tracks.begin(), state.tracks.end());
	for (auto *track : state.tracks)
	{
		paths.index.add(*track);
		if (false == track->name().empty() && track->name() != "none")
			paths.names.insert(track->name());
	}
	live().refresh();
	event_links const links;
	infra_recognition recognition{*this, state, static_cast<double>(state.corridor)};
	recognition.add_models(paths, links);
	recognition.add_includes(paths, links);
	recognition.add_traction(paths, links);
	recognition.add_logic(paths, links);
	std::ranges::stable_sort(state.candidates, [](infra_candidate const &A, infra_candidate const &B) { return A.binding.group < B.binding.group; });
	state.status = format(STR_C("%d object(s) found along %d path(s)"), static_cast<int>(state.candidates.size()), static_cast<int>(state.tracks.size()));
	if (state.elsewhere > 0)
		state.status += format(STR_C("; %d left out: they stand by the scope, but the paths which read them are elsewhere"), state.elsewhere);
}

void editor_mode::infra_bind_chosen()
{
	auto &state{m_infra};
	auto count{0};
	live().refresh();
	for (auto &candidate : state.candidates)
	{
		if (false == candidate.chosen || candidate.bound || false == alive(candidate.binding))
			continue;
		if (auto *existing{infra_find(candidate.binding)})
			*existing = candidate.binding;
		else
			m_bindings.push_back(candidate.binding);
		candidate.bound = true;
		candidate.chosen = false;
		++count;
	}
	state.status = format(STR_C("%d object(s) bound, they follow the changes of the track. The bindings are kept in the scenery files on save"), count);
}

void editor_mode::infra_unbind(std::vector<std::size_t> Indices)
{
	std::ranges::sort(Indices);
	Indices.erase(std::ranges::unique(Indices).begin(), Indices.end());
	for (auto index{Indices.rbegin()}; index != Indices.rend(); ++index)
	{
		if (*index >= m_bindings.size())
			continue;
		for (auto &candidate : m_infra.candidates)
			if (candidate.binding.same(m_bindings[*index]))
				candidate.bound = false;
		m_bindings.erase(m_bindings.begin() + *index);
	}
}

infra::object_state editor_mode::infra_state_of(infra::binding const &Binding) const
{
	infra::object_state result;
	result.saved = Binding;
	switch (Binding.type)
	{
	case infra::kind::model:
	{
		auto const *model{static_cast<TAnimModel const *>(Binding.node)};
		result.location = model->location();
		result.angles = model->Angles();
		break;
	}
	case infra::kind::include: result.directive = scene::Layers.directive(Binding.include); break;
	case infra::kind::traction:
	{
		auto const *traction{static_cast<TTraction const *>(Binding.node)};
		result.points = {traction->pPoint1, traction->pPoint2, traction->pPoint3, traction->pPoint4};
		break;
	}
	case infra::kind::memcell:
	case infra::kind::launcher: result.location = Binding.node->location(); break;
	}
	return result;
}

void editor_mode::infra_restore_state(infra::object_state const &State)
{
	live().refresh();
	if (false == alive(State.saved))
		return;
	if (auto *binding{infra_find(State.saved)})
		*binding = State.saved;
	switch (State.saved.type)
	{
		using enum infra::kind;
	case model: move_model(static_cast<TAnimModel *>(State.saved.node), State.location, State.angles); break;
	case include:
		if (false == State.directive.empty() && State.directive != scene::Layers.directive(State.saved.include))
			set_include_directive(State.saved.include, State.directive);
		break;
	case traction: move_traction(static_cast<TTraction *>(State.saved.node), State.points); break;
	case memcell: move_memcell(static_cast<TMemCell *>(State.saved.node), State.location); break;
	case launcher: move_launcher(static_cast<TEventLauncher *>(State.saved.node), State.location); break;
	}
}

void editor_mode::infra_buffer(infra::binding const &Binding, bool const Refresh)
{
	for (auto &entry : m_infra_buffer)
	{
		if (false == entry.saved.same(Binding))
			continue;
		if (Refresh && false == entry.moved)
			entry = infra_state_of(Binding);
		return;
	}
	if (false == Refresh && false == m_history.empty() && m_history.back().action == EditorSnapshot::Action::TrackEdit)
	{
		// a drag keeps a single undo step, which holds the state from before the drag already
		for (auto const &entry : m_history.back().infra)
			if (entry.saved.same(Binding))
				return;
	}
	m_infra_buffer.push_back(infra_state_of(Binding));
}

namespace
{

using event_reader_map = std::unordered_map<std::string, TTrack *, transparent_string_hash, std::equal_to<>>;

void add_event_readers(TTrack *track, event_reader_map &readers)
{
	for (int list = 0; list < 6; ++list)
		for (auto const &[name, event] : editor_track::events(*track, list))
			if (false == name.empty())
				readers.try_emplace(ToLower(name), track);
}

} // namespace

// the point objects which go with the paths being gathered
struct editor_mode::point_gathering
{
	using plan_cells = std::map<std::pair<long long, long long>, std::vector<std::size_t>>;

	editor_mode const &mode;
	std::vector<point_object> &objects;
	std::unordered_map<std::string, TTrack *, transparent_string_hash, std::equal_to<>> readers{};
	// an indicator goes with its signal: by the path reading the signal named by its first parameter, not by the path nearest
	// to it, which can be another one
	std::unordered_map<std::string, std::string, transparent_string_hash, std::equal_to<>> signal_reads;
	std::vector<std::pair<point_object, std::string>> marks;
	std::vector<double> nearest{};

	void add(scene::instance_handle const handle);
	bool sort_in(include_place const &place, point_object &object, std::string &read);
	void add_marks();
	static long long key(double const Value);
	void find_nearest();
	void nearest_in_cells(TTrack *track, plan_cells const &cells);
	void take_nearer(TTrack *track, track_area const &area, std::size_t const i);
};

// the group of the include and the event a path reads it by; false when it doesn't go with the paths
bool editor_mode::point_gathering::sort_in(include_place const &place, point_object &object, std::string &read)
{
	static auto const rules{infra::default_rules()};
	auto const file{ToLower(place.file)};
	if (auto const *signal{mode.signal_template_of(place.file)}; signal != nullptr)
	{
		object.group = infra::category::signal;
		read = signal->read.empty() ? std::string{} : editor_includes::substitute(signal->read, place.values);
		signal_reads[ToLower(place.values.front())] = read;
	}
	else if (file == kResonatorFile)
	{
		object.group = infra::category::equipment;
		read = place.values.front() + "_shp";
	}
	else if (file == kControlFile)
		object.group = infra::category::logic;
	else
	{
		auto const named{infra::category_named(place.category)};
		object.group = named.has_value() ? *named : infra::classify(place.file + ' ' + place.description, rules);
		if (object.group != infra::category::signal && object.group != infra::category::sign)
			return false;
	}
	return true;
}

void editor_mode::point_gathering::add(scene::instance_handle const handle)
{
	include_place place;
	if (false == include_place_of(handle, place) || place.values.empty() || false == scene::Layers.removable(handle))
		return;
	point_object object;
	object.include = handle;
	object.location = include_location(place);
	if (mode.indicator_template_of(place.file) != nullptr)
	{
		object.group = infra::category::sign;
		marks.emplace_back(std::move(object), ToLower(place.values.front()));
		return;
	}
	std::string read;
	if (false == sort_in(place, object, read))
		return;
	if (false == read.empty())
		if (auto const reader{readers.find(ToLower(read))}; reader != readers.end())
			object.reader = reader->second;
	objects.push_back(std::move(object));
}

void editor_mode::point_gathering::add_marks()
{
	// one whose signal no path reads is left where it is
	for (auto &[object, name] : marks)
		if (auto const read{signal_reads.find(name)}; read != signal_reads.end() && false == read->second.empty())
			if (auto const reader{readers.find(ToLower(read->second))}; reader != readers.end())
			{
				object.reader = reader->second;
				objects.push_back(std::move(object));
			}
}

long long editor_mode::point_gathering::key(double const Value)
{
	auto constexpr cell{200.0};
	return static_cast<long long>(std::floor(Value / cell));
}

// the track the nearest to the object so far
void editor_mode::point_gathering::take_nearer(TTrack *track, track_area const &area, std::size_t const i)
{
	auto &object{objects[i]};
	if (plan_distance(object.location, area.centre) > area.radius + nearest[i])
		return;
	infra::station station;
	bool interior;
	auto const distance{infra::project(*track, object.location, station, interior)};
	if (distance < nearest[i] && beside(station, object.location, interior))
	{
		nearest[i] = distance;
		object.nearest = track;
	}
}

void editor_mode::point_gathering::nearest_in_cells(TTrack *track, plan_cells const &cells)
{
	auto const area{area_of(*track)};
	auto const reach{area.radius + kAdoptReach};
	for (auto x = key(area.centre.x - reach); x <= key(area.centre.x + reach); ++x)
		for (auto z = key(area.centre.z - reach); z <= key(area.centre.z + reach); ++z)
		{
			auto const found{cells.find({x, z})};
			if (found == cells.end())
				continue;
			for (auto const i : found->second)
				take_nearer(track, area, i);
		}
}

// the path nearest to each one no path reads, the objects by cells of the plan
void editor_mode::point_gathering::find_nearest()
{
	plan_cells cells;
	for (std::size_t i = 0; i < objects.size(); ++i)
		if (objects[i].reader == nullptr)
			cells[{key(objects[i].location.x), key(objects[i].location.z)}].push_back(i);
	nearest.assign(objects.size(), kAdoptReach);
	for (auto *track : simulation::Paths.sequence())
	{
		if (cells.empty() || track == nullptr || track->m_editorremoved || false == editor_track::is_supported(*track))
			continue;
		nearest_in_cells(track, cells);
	}
}

// the object of the plan bound to the track, when it goes with it
void editor_mode::infra_adopt_object(TTrack &Track, point_object const &object)
{
	infra::binding binding;
	binding.type = infra::kind::include;
	binding.include = object.include;
	if (infra_find(binding) != nullptr)
		return;
	// of the line of the track: read by it or by a path of its run, else nearest to it; not one of the track alongside
	if (object.reader != nullptr && object.reader != &Track)
	{
		auto const spans{editor_track::run_route(*object.reader, 250.0).spans};
		if (std::ranges::none_of(spans, [&](auto const &Span) { return Span.track == &Track; }))
			return;
	}
	if (object.reader == nullptr && object.nearest != &Track)
		return;
	infra::station station;
	if (bool interior{false}; infra::project(Track, object.location, station, interior) > kAdoptReach || false == beside(station, object.location, interior))
		return;
	std::vector<glm::dvec3> points;
	std::optional<double> yaw;
	if (false == object_points(binding, points, yaw) || points.empty())
		return;
	binding.group = object.group;
	binding.anchors.push_back(infra::make_anchor(station, points.front()));
	binding.turns = yaw.has_value() && object.group != infra::category::logic;
	if (binding.turns)
		binding.yaw = turn_of(binding, *yaw);
	binding.label = object_label(binding);
	binding.adopted = true;
	binding.measured = points.front();
	m_bindings.push_back(std::move(binding));
}

void editor_mode::infra_adopt(TTrack &Track)
{
	if (auto const revision{history_revision()}; revision != m_point_objects_revision || scene::Layers.instance_count() != m_point_objects_count)
	{
		m_point_objects_revision = revision;
		m_point_objects_count = scene::Layers.instance_count();
		m_point_objects.clear();
		point_gathering gathering{*this, m_point_objects};
		for (auto *track : simulation::Paths.sequence())
			if (track != nullptr && false == track->m_editorremoved)
				add_event_readers(track, gathering.readers);
		for (scene::instance_handle handle = 1; handle <= scene::Layers.instance_count(); ++handle)
			gathering.add(handle);
		gathering.add_marks();
		gathering.find_nearest();
	}
	auto const area{area_of(Track)};
	for (auto const &object : m_point_objects)
	{
		if (plan_distance(object.location, area.centre) > area.radius + kAdoptReach)
			continue;
		infra_adopt_object(Track, object);
	}
}

namespace
{

// the anchor of a point moved by hand measured again; true when the point is away from the track, off its side; single: the object has
// one point only
bool measured_away(infra::binding const &binding, infra::anchor &anchor, TTrack const &Track, glm::dvec3 const &point, bool const single)
{
	if (anchor.at.track != &Track || anchor.at.path >= static_cast<int>(Track.m_paths.size()))
		return false;
	if (auto const &path{Track.m_paths[anchor.at.path]}; glm::distance(path.points[segment_data::point::start], anchor.start) > 1e-4 || glm::distance(path.points[segment_data::point::end], anchor.end) > 1e-4)
		return false;
	if (auto placed{anchor}; glm::distance(infra::place(placed), point) <= 0.01)
		return false;
	infra::station station;
	bool interior{false};
	if (auto const reach{binding.adopted ? kAdoptReach : kBoundReach}; single && (infra::project(*anchor.at.track, point, station, interior) > reach || false == beside(station, point, interior)))
		return true;
	anchor = infra::make_anchor(anchor.at.track, anchor.at.path, point);
	return false;
}

// the anchors of the object on the track measured again where it was moved by hand; true when it was moved away from the track
bool moved_away(infra::binding &binding, TTrack const &Track, std::vector<glm::dvec3> &points)
{
	std::optional<double> yaw;
	auto away{false};
	if (object_points(binding, points, yaw) && points.size() == binding.anchors.size())
	{
		std::size_t i{0};
		while (false == away && i < points.size())
		{
			away = measured_away(binding, binding.anchors[i], Track, points[i], points.size() == 1);
			++i;
		}
		if (false == away && binding.turns && yaw.has_value() && binding.anchors.front().at.track == &Track)
			binding.yaw = turn_of(binding, *yaw);
	}
	return away;
}

} // namespace

void editor_mode::track_captured(TTrack const &Track)
{
	sweeps_captured(Track);
	switch_drive_captured(Track);
	grade_line_captured(Track);
	nmt_track_captured(Track);
	m_catenary_follow->track_captured(Track);
	if (m_infra_suspended || false == m_infra.follow)
		return;
	infra_load();
	// the signals and the like of the track follow it, staying where they stand along it
	infra_adopt(const_cast<TTrack &>(Track));
	if (m_bindings.empty())
		return;
	live().refresh();
	std::vector<std::size_t> gone;
	for (std::size_t index = 0; index < m_bindings.size(); ++index)
	{
		auto &binding{m_bindings[index]};
		if (std::ranges::none_of(binding.anchors, [&](infra::anchor const &Anchor) { return Anchor.at.track == &Track; }) || false == alive(binding))
			continue;
		// an object moved by hand since it was bound is measured again, as long as the path is the way it was measured. one of a single
		// point moved away from the track, off its side, doesn't follow it any more: measured along it, it would be taken back to its end
		std::vector<glm::dvec3> points;
		if (auto const away{moved_away(binding, Track, points)}; away)
		{
			WriteLog("Editor: " + binding.label + " moved away from track " + Track.name() + ", it doesn't follow it any more");
			gone.push_back(index);
			continue;
		}
		if (binding.adopted && false == points.empty())
			binding.measured = points.front();
		infra_buffer(binding, true);
	}
	infra_unbind(std::move(gone));
}

namespace
{

// the paths which may take the objects of the ones changed over: those changed first, then all of the scenery
struct taking_over
{
	std::vector<track_area> areas;
	std::optional<std::vector<track_area>> everywhere;

	explicit taking_over(std::vector<TTrack *> const &Tracks)
	{
		for (auto *track : Tracks)
			if (false == track->m_editorremoved)
				areas.push_back(area_of(*track));
	}
	bool take_over(glm::dvec3 const &Foot, infra::station &Station)
	{
		if (nearest_beside(areas, Foot, 30.0, Station))
			return true;
		if (false == everywhere.has_value())
		{
			everywhere.emplace();
			for (auto *track : simulation::Paths.sequence())
				if (track != nullptr && false == track->m_editorremoved && editor_track::is_supported(*track))
					everywhere->push_back(area_of(*track));
		}
		// only a path running where the old one did, not the one alongside
		return nearest_beside(*everywhere, Foot, 1.0, Station);
	}
};

bool on_changed(infra::binding const &binding, std::vector<TTrack *> const &Tracks)
{
	return std::ranges::any_of(binding.anchors, [&](infra::anchor const &Anchor) {
		return Anchor.at.track != nullptr && (Anchor.at.track->m_editorremoved || contains(Tracks, Anchor.at.track));
	});
}

// the object isn't where it was measured; standing, facing: how it stands
bool moved_since(infra::binding const &binding, std::vector<glm::dvec3> &standing, std::optional<double> &facing)
{
	return false == object_points(binding, standing, facing) || standing.empty() || glm::distance(standing.front(), binding.measured) > 0.01;
}

// the anchor on the path as it is now, or on the one which took over; false when there's none
bool carry_anchor(infra::binding &moved, infra::anchor &anchor, std::vector<TTrack *> const &Tracks, taking_over &over)
{
	auto *track{anchor.at.track};
	if (false == track->m_editorremoved && false == contains(Tracks, track))
		return true;
	// the object goes square to the new axis from the point of the old one, so a shift of the track carries it
	// sideways rather than along; its own path goes first, then the ones which took over
	infra::station station;
	auto found{false};
	if (false == track->m_editorremoved && anchor.at.path < static_cast<int>(track->m_paths.size()))
	{
		double s;
		bool interior;
		auto const distance{infra::project(track->m_paths[anchor.at.path], anchor.foot, s, interior)};
		station = {track, anchor.at.path, s};
		found = (distance <= 30.0 && beside(station, anchor.foot, interior));
	}
	if (false == found && false == over.take_over(anchor.foot, station))
		return false;
	auto const offset{anchor.offset};
	auto const height{anchor.height};
	// a path taking the object over may run the other way: the object stays on its side, turned as it was
	auto const before{plan_of(anchor.end - anchor.start)};
	anchor = infra::make_anchor(station, anchor.foot);
	auto const reversed{glm::length(before) > 1e-6 && glm::dot(before, infra::frame_at(anchor.at).forward) < 0.0};
	anchor.offset = reversed ? -offset : offset;
	anchor.height = height;
	if (reversed && &anchor == &moved.anchors.front())
		moved.yaw = clamp_circular(moved.yaw + 180.0);
	return true;
}

// the binding on the paths as they are now; none when no path took it over
std::optional<infra::binding> carried_binding(infra::binding const &binding, std::vector<TTrack *> const &Tracks, taking_over &over)
{
	auto moved{binding};
	for (auto &anchor : moved.anchors)
		if (false == carry_anchor(moved, anchor, Tracks, over))
			return std::nullopt;
	return moved;
}

} // namespace

// the object of the binding moved to where its paths carried it; standing, facing: how an adopted one stands
void editor_mode::infra_carry(infra::binding &binding, infra::binding &&moved, std::vector<glm::dvec3> const &standing, std::optional<double> const &facing)
{
	if (binding.adopted)
	{
		// where nothing moved, the directive stays as it is written
		auto const there{infra::place(moved.anchors.front())};
		auto const turned{facing.has_value() && moved.turns ? std::abs(clamp_circular(infra::heading(infra::frame_at(moved.anchors.front().at).forward) + moved.yaw - *facing + 180.0) - 180.0) : 0.0};
		if (glm::distance(there, standing.front()) < 0.005 && turned < 0.01)
		{
			moved.lost = false;
			binding = std::move(moved);
			return;
		}
	}
	infra_buffer(binding, false);
	moved.lost = false;
	binding = std::move(moved);
	infra_move(binding);
	m_infra_carried.emplace(binding.node, binding.include);
	if (binding.adopted)
	{
		std::vector<glm::dvec3> points;
		std::optional<double> yaw;
		if (object_points(binding, points, yaw) && false == points.empty())
			binding.measured = points.front();
	}
	for (auto &entry : m_infra_buffer)
		if (entry.saved.same(binding))
			entry.moved = true;
}

void editor_mode::tracks_committed(std::vector<TTrack *> const &Tracks)
{
	// the fouling zones of the flank contacts follow the switches moved, reshaped, connected or retired
	simulation::Vehicles.tracks_changed();
	nmt_track_changed(Tracks);
	m_catenary_follow->tracks_committed(Tracks);
	m_joints.tracks_committed(Tracks);
	sweeps_committed(Tracks);
	switch_drives_committed(Tracks);
	grade_lines_committed(Tracks);
	m_atp.TracksChanged(Tracks);
	if (m_infra_suspended || false == m_infra.follow)
		return;
	infra_load();
	if (m_bindings.empty())
		return;
	live().refresh();
	// paths which took over may have been committed before the old ones were retired
	taking_over over{Tracks};
	std::vector<scene::instance_handle> dropped;
	for (auto &binding : m_bindings)
	{
		if (false == on_changed(binding, Tracks) || false == alive(binding))
			continue;
		std::vector<glm::dvec3> standing;
		std::optional<double> facing;
		if (binding.adopted && moved_since(binding, standing, facing))
		{
			// moved by another tool while its track was being changed: it stays where that put it, bound again with the next change
			dropped.push_back(binding.include);
			continue;
		}
		auto moved{carried_binding(binding, Tracks, over)};
		if (false == moved.has_value())
		{
			if (binding.adopted)
				dropped.push_back(binding.include);
			else
				binding.lost = true;
			continue;
		}
		infra_carry(binding, std::move(*moved), standing, facing);
	}
	if (false == dropped.empty())
		std::erase_if(m_bindings, [&dropped](infra::binding const &Binding) { return Binding.adopted && contains(dropped, Binding.include); });
}

void editor_mode::track_retired(TTrack &Track)
{
	nmt_track_gone(Track);
	m_catenary_follow->track_captured(Track);
	tracks_committed({});
}

void editor_mode::track_renamed(TTrack const &Track, std::string const &Old)
{
	grade_line_renamed(Track, Old);
}

void editor_mode::track_split(TTrack &Original, TTrack &Created, segment_data const &First)
{
	simulation::Vehicles.tracks_changed();
	sweeps_split(Original, Created);
	grade_line_split(Original, Created);
	signal_split(Original, Created);
	if (m_infra_suspended || Created.m_paths.empty())
		return;
	auto const length{infra::plan_length(First)};
	auto const &second{Created.m_paths.front()};
	for (auto &binding : m_bindings)
		for (auto &anchor : binding.anchors)
		{
			if (anchor.at.track != &Original || anchor.at.path != 0)
				continue;
			if (anchor.at.s > length)
			{
				anchor.at.track = &Created;
				anchor.at.s -= length;
				anchor.start = second.points[segment_data::point::start];
				anchor.end = second.points[segment_data::point::end];
				anchor.length = infra::plan_length(second);
			}
			else
			{
				anchor.end = First.points[segment_data::point::end];
				anchor.length = length;
			}
		}
}

void editor_mode::infra_move(infra::binding &Binding)
{
	if (Binding.anchors.empty())
		return;
	auto const location{infra::place(Binding.anchors.front())};
	auto const facing = [&]() { return clamp_circular(infra::heading(infra::frame_at(Binding.anchors.front().at).forward) + Binding.yaw); };
	switch (Binding.type)
	{
	case infra::kind::model:
	{
		auto *model{static_cast<TAnimModel *>(Binding.node)};
		auto angles{model->Angles()};
		if (Binding.turns)
			angles.y = static_cast<float>(facing());
		move_model(model, location, angles);
		break;
	}
	case infra::kind::include:
	{
		include_place place;
		if (false == include_place_of(Binding.include, place))
			return;
		for (int axis = 0; axis < 3; ++axis)
			place.values[place.position[axis]] = editor_includes::number(location[axis] - place.offset[axis]);
		if (Binding.turns && place.yaw >= 0)
			place.values[place.yaw] = editor_includes::number(facing());
		if (auto const directive{editor_includes::compose_directive(place.file, place.values)}; directive != scene::Layers.directive(Binding.include))
			set_include_directive(Binding.include, directive);
		break;
	}
	case infra::kind::traction:
	{
		if (Binding.anchors.size() != 4)
			return;
		std::array<glm::dvec3, 4> points;
		for (std::size_t i = 0; i < 4; ++i)
			points[i] = infra::place(Binding.anchors[i]);
		move_traction(static_cast<TTraction *>(Binding.node), points);
		break;
	}
	case infra::kind::memcell: move_memcell(static_cast<TMemCell *>(Binding.node), location); break;
	case infra::kind::launcher: move_launcher(static_cast<TEventLauncher *>(Binding.node), location); break;
	}
}

void editor_mode::infra_attach(EditorSnapshot &Snapshot)
{
	auto const involved = [&](infra::object_state const &State) {
		if (State.moved)
			return true;
		// one the editor bound for the change which didn't move: its own changes, if any, are taken back by the tool which made them
		if (State.saved.adopted)
			return false;
		for (auto const &anchor : State.saved.anchors)
		{
			if (contains(Snapshot.created, anchor.at.track) || contains(Snapshot.removed, anchor.at.track))
				return true;
			for (auto const &[track, before] : Snapshot.tracks)
				if (track == anchor.at.track)
					return true;
		}
		return false;
	};
	for (auto &entry : m_infra_buffer)
		if (involved(entry))
			Snapshot.infra.push_back(std::move(entry));
	m_infra_buffer.clear();
}

void editor_mode::render_infra_body()
{
	auto &state{m_infra};
	infra_load();
	live().refresh();

	if (auto follow{state.follow}; ImGui::Checkbox(STR_C("Bound objects follow the changes of the track"), &follow))
	{
		state.follow = follow;
		if (follow)
			infra_rebase();
	}
	if (ImGui::IsItemHovered())
		ImGui::SetTooltip("%s", STR_C("Bound objects keep their chainage along the path, the offset from its axis and the height above the rail top;\n"
		                  "models and includes turn with the path and stay upright. The move is a part of the undo step of the change."));
	ImGui::SameLine();
	ImGui::Checkbox(STR_C("Show in 3D"), &state.show);
	item_tooltip("Draws in the view the objects bound and the ones found, each with a line from its path to it");
	ImGui::Text(STR_C("Objects bound in the scenery: %d"), infra_bound_count());
	if (false == m_bindings_unresolved.empty())
	{
		ImGui::SameLine();
		ImGui::TextColored(ImVec4(1.f, 0.8f, 0.3f, 1.f), STR_C("(%d stored binding(s) not found, kept as they are)"), static_cast<int>(m_bindings_unresolved.size()));
	}

	ImGui::Separator();
	render_infra_search();
	render_infra_candidates();
	render_infra_bound();
	if (false == state.error.empty())
		ImGui::TextColored(ImVec4(1.f, 0.4f, 0.35f, 1.f), "%s", state.error.c_str());
	else if (false == state.status.empty())
		ImGui::TextWrapped("%s", state.status.c_str());
}

// what changed while the bindings did not follow the track becomes their new starting point
void editor_mode::infra_rebase()
{
	for (auto &binding : m_bindings)
	{
		std::vector<glm::dvec3> points;
		std::optional<double> yaw;
		if (false == alive(binding) || false == object_points(binding, points, yaw) || points.size() != binding.anchors.size())
			continue;
		for (std::size_t i = 0; i < points.size(); ++i)
		{
			auto &anchor{binding.anchors[i]};
			if (anchor.at.track == nullptr || anchor.at.track->m_editorremoved || anchor.at.path >= static_cast<int>(anchor.at.track->m_paths.size()))
			{
				binding.lost = true;
				continue;
			}
			anchor = infra::make_anchor(anchor.at.track, anchor.at.path, points[i]);
		}
		if (binding.turns && yaw.has_value())
			binding.yaw = turn_of(binding, *yaw);
	}
}

namespace
{

// the parts of the names each rule looks for, edited in place
void infra_rule_fields(std::vector<infra::rule> &Rules)
{
	for (std::size_t i = 0; i < Rules.size(); ++i)
	{
		auto &rule{Rules[i]};
		std::array<char, 512> buffer{};
		std::format_to_n(buffer.data(), buffer.size() - 1, "{}", rule.keywords);
		ImGui::SetNextItemWidth(360.f);
		if (ImGui::InputText(std::format("{}##rule{}", STR_C(infra::name(rule.group)), i).c_str(), buffer.data(), buffer.size()))
			rule.keywords = buffer.data();
		item_tooltip("Parts of the names, separated by spaces: an object whose name holds one of them goes to this group");
	}
}

} // namespace

void editor_mode::render_infra_search()
{
	auto &state{m_infra};
	std::array const scopes = {STR_C("Selected path"), STR_C("Line through the selected path"), STR_C("Route of the vertical profile"), STR_C("Whole scenery")};
	ImGui::SetNextItemWidth(260.f);
	ImGui::Combo(STR_C("Look along"), &state.scope, scopes.data(), static_cast<int>(scopes.size()));
	item_tooltip("The paths along which the objects are looked for: the selected one, the line through it, the route of the vertical profile open, or all of them");
	auto const more{ImGui::TreeNode(STR_C("More settings"))};
	item_tooltip("How far along the line and how far from the axis the objects are looked for, and the rules sorting them into groups by their names");
	if (more)
	{
		if (state.scope == 1)
		{
			ImGui::SetNextItemWidth(120.f);
			ImGui::InputFloat(STR_C("Reach each way, m"), &state.reach, 100.f, 500.f, "%.0f");
			item_tooltip("How far the line runs each way from the selected path, 10 m to 20 km");
			state.reach = std::clamp(state.reach, 10.f, 20000.f);
		}
		ImGui::SetNextItemWidth(120.f);
		ImGui::InputFloat(STR_C("Corridor each side of the axis, m"), &state.corridor, 0.5f, 2.f, "%.1f");
		item_tooltip("Objects this near the axis of a path are found, 0.5 to 50 m");
		state.corridor = std::clamp(state.corridor, 0.5f, 50.f);
		auto const rules{ImGui::TreeNode(STR_C("Rules for names of the files"))};
		item_tooltip("Which group each object found goes to, by the parts of its name");
		if (rules)
		{
			ImGui::TextDisabled("%s", STR_C("Parts of the names, separated by spaces; the first rule which matches decides"));
			infra_rule_fields(state.rules);
			if (ImGui::SmallButton(STR_C("Default rules")))
				state.rules = infra::default_rules();
			item_tooltip("The rules back as the editor gives them, the changes lost");
			ImGui::TextDisabled("%s", STR_C("Includes are matched by the template name and its //$e description, models by the file and node name;\n"
			                          "traction is always the catenary, memory cells and event launchers the logic"));
			ImGui::TreePop();
		}
		ImGui::TreePop();
	}
	if (ImGui::Button(STR_C("Find objects")))
		infra_recognize();
	item_tooltip("Lists the objects near the paths of the scope, each with the path it would be bound to");

}

// the candidate goes through the filter chosen
bool editor_mode::infra_shown(infra_candidate const &Candidate) const
{
	auto const &state{m_infra};
	switch (state.filter)
	{
	case 1: return Candidate.reader != nullptr;
	case 2: return Candidate.nearer != nullptr;
	case 3: return Candidate.unread;
	default: return true;
	}
}

// the candidates shown ticked or unticked, of one group or of all of them
void editor_mode::infra_choose(std::optional<infra::category> const Group, bool const Chosen)
{
	for (auto &candidate : m_infra.candidates)
		if ((false == Group.has_value() || candidate.binding.group == *Group) && infra_shown(candidate))
			candidate.chosen = Chosen && false == candidate.bound;
}

void editor_mode::render_infra_filter()
{
	auto &state{m_infra};
	auto const &candidates{state.candidates};
	if (state.read > 0 || state.unread > 0)
	{
		std::array const labels{format("%s (%d)", STR_C("All"), static_cast<int>(candidates.size())), format("%s (%d)", STR_C("Read by a path"), state.read),
		                           format("%s (%d)", STR_C("Nearer to another path"), state.overruled), format("%s (%d)", STR_C("Not read"), state.unread)};
		choice_chips("infrafilter", state.filter,
		             {{0, labels[0].c_str(), "All the objects found"},
		              {1, labels[1].c_str(),
		               "The memory cell of the object is read by a getvalues event of a path, listed by the path, inside a multiple\n"
		               "event or written loose as <path>:event<n>. The object is bound to the thread of that path, not to the nearest one"},
		              {2, labels[2].c_str(), "By the distance alone these would go to the wrong thread. Check them in 3D: the dashed line goes to the nearer path"},
		              {3, labels[3].c_str(), "The signal has a memory cell, but no event of a path reads it: the vehicles won't see it.\nBound to the nearest path"}});
	}
}

std::string editor_mode::infra_candidate_text(infra_candidate const &candidate)
{
	auto const &anchor{candidate.binding.anchors.front()};
	std::string text{format(STR_C("%s, %s\n%.2f m %s of the axis, %.2f m above the rail top\n%s"), infra::name(candidate.binding.type), anchor.at.track != nullptr ? anchor.at.track->name().c_str() : "-", std::abs(candidate.offset),
	                        candidate.offset >= 0.0 ? STR_C("on the left") : STR_C("on the right"), anchor.height, candidate.reason.c_str())};
	if (candidate.reader != nullptr)
		text += format(STR_C("\nRead by the path %s: event %s, getvalues of the memory cell %s"), candidate.reader->name().c_str(), candidate.event.c_str(), candidate.cell.c_str()) +
		        (candidate.loose ? STR(" (written loose, the path takes it by the name)") : std::string{});
	if (candidate.nearer != nullptr)
		text += format(STR_C("\nThe path %s is nearer, but it doesn't read the object"), candidate.nearer->name().c_str());
	if (candidate.unread)
		text += STR("\nNo path reads the memory cell of the signal");
	text += STR("\nClick to look at it");
	return text;
}

void editor_mode::render_infra_candidate(int const i)
{
	auto &state{m_infra};
	auto &candidate{state.candidates[i]};
	ImVec4 const readcolour{0.45f, 0.85f, 1.f, 1.f};
	ImVec4 const warncolour{1.f, 0.75f, 0.3f, 1.f};
	auto const &anchor{candidate.binding.anchors.front()};
	ImGui::PushID(i);
	if (candidate.bound)
		ImGui::TextDisabled("%s", STR_C("[bound]"));
	else
	{
		ImGui::Checkbox("##chosen", &candidate.chosen);
		item_tooltip("Ticked: bound to its path by Bind the chosen");
	}
	ImGui::SameLine();
	if (ImGui::Selectable(candidate.binding.label.c_str(), false, ImGuiSelectableFlags_None, ImVec2(ImGui::CalcTextSize(candidate.binding.label.c_str()).x, 0.f)) && anchor.at.track != nullptr)
		focus_track(*anchor.at.track, anchor.at.path, anchor.foot);
	if (ImGui::IsItemHovered())
	{
		state.hovered = i;
		ImGui::SetTooltip("%s", infra_candidate_text(candidate).c_str());
	}
	ImGui::SameLine();
	ImGui::TextDisabled("%s %+.1f m", infra::name(candidate.binding.type), candidate.offset);
	if (candidate.reader != nullptr)
	{
		ImGui::SameLine();
		ImGui::TextColored(readcolour, STR_C("read by %s"), candidate.reader->name().c_str());
	}
	if (candidate.nearer != nullptr)
	{
		ImGui::SameLine();
		ImGui::TextColored(warncolour, STR_C("(nearer: %s)"), candidate.nearer->name().c_str());
	}
	if (candidate.unread)
	{
		ImGui::SameLine();
		ImGui::TextColored(warncolour, "%s", STR_C("not read"));
	}
	ImGui::PopID();
}

// a group of the candidates, those shown in it the rows
void editor_mode::render_infra_group(infra::category const group, std::vector<int> const &rows)
{
	ImGui::PushStyleColor(ImGuiCol_Text, ImGui::ColorConvertU32ToFloat4(colour(group)));
	auto const open{ImGui::TreeNodeEx(format("%s (%d)", STR_C(infra::name(group)), static_cast<int>(rows.size())).c_str(), group == infra::category::other || group == infra::category::environment ? 0 : ImGuiTreeNodeFlags_DefaultOpen)};
	ImGui::PopStyleColor();
	item_tooltip("The objects found of this group, sorted into it by the rules for the names of the files");
	ImGui::SameLine();
	if (ImGui::SmallButton((std::string{STR_C("all##g")} + infra::name(group)).c_str()))
		infra_choose(group, true);
	item_tooltip("Ticks the objects of this group shown that aren't bound yet");
	ImGui::SameLine();
	if (ImGui::SmallButton((std::string{STR_C("none##g")} + infra::name(group)).c_str()))
		infra_choose(group, false);
	item_tooltip("Unticks the objects of this group shown");
	if (false == open)
		return;
	ImGuiListClipper clipper;
	clipper.Begin(static_cast<int>(rows.size()));
	while (clipper.Step())
	{
		for (int row = clipper.DisplayStart; row < clipper.DisplayEnd; ++row)
			render_infra_candidate(rows[row]);
	}
	ImGui::TreePop();
}

void editor_mode::render_infra_candidates()
{
	auto &state{m_infra};
	auto const &candidates{state.candidates};
	state.hovered = -1;
	if (candidates.empty())
		return;
	int chosen{0};
	for (auto const &candidate : candidates)
		chosen += candidate.chosen ? 1 : 0;
	ImGui::SameLine();
	if (ImGui::Button(format(STR_C("Bind the chosen (%d)"), chosen).c_str()))
		infra_bind_chosen();
	item_tooltip("Binds the objects ticked to their paths: they follow the changes of the track from now on");
	ImGui::SameLine();
	if (ImGui::SmallButton(STR_C("All")))
		infra_choose({}, true);
	item_tooltip("Ticks all the objects shown that aren't bound yet");
	ImGui::SameLine();
	if (ImGui::SmallButton(STR_C("None")))
		infra_choose({}, false);
	item_tooltip("Unticks all the objects shown");

	render_infra_filter();

	ImGui::BeginChild("##infracandidates", ImVec2(0.f, 260.f), true);
	std::vector<int> rows;
	for (auto const group : infra::categories())
	{
		rows.clear();
		for (int i = 0; i < static_cast<int>(candidates.size()); ++i)
			if (candidates[i].binding.group == group && infra_shown(candidates[i]))
				rows.push_back(i);
		if (rows.empty())
			continue;
		render_infra_group(group, rows);
	}
	ImGui::EndChild();
}

// the objects bound to the paths of the scope
std::vector<std::size_t> editor_mode::infra_along() const
{
	auto const scope{infra_scope()};
	std::unordered_set<TTrack const *> const tracks(scope.begin(), scope.end());
	std::vector<std::size_t> along;
	for (std::size_t i = 0; i < m_bindings.size(); ++i)
		if (false == m_bindings[i].adopted && std::ranges::any_of(m_bindings[i].anchors, [&](infra::anchor const &Anchor) { return tracks.contains(Anchor.at.track); }))
			along.push_back(i);
	return along;
}

void editor_mode::render_infra_bound_row(std::size_t const index, std::optional<std::size_t> &unbind) const
{
	auto const &binding{m_bindings[index]};
	ImGui::PushID(static_cast<int>(index));
	if (ImGui::SmallButton(STR_C("unbind")))
		unbind = index;
	item_tooltip("This object stops following the track; it stays where it stands");
	ImGui::SameLine();
	ImGui::PushStyleColor(ImGuiCol_Text, ImGui::ColorConvertU32ToFloat4(binding.lost ? IM_COL32(255, 80, 70, 255) : colour(binding.group)));
	ImGui::Text("%s%s", binding.label.c_str(), binding.lost ? STR_C("  (no path to follow)") : "");
	ImGui::PopStyleColor();
	ImGui::PopID();
}

void editor_mode::render_infra_bound()
{
	auto const open{ImGui::TreeNode(STR_C("Bound objects along the scope"))};
	item_tooltip("The objects bound to the paths of the scope, to be unbound");
	if (open)
	{
		auto along{infra_along()};
		ImGui::Text(STR_C("%d of %d"), static_cast<int>(along.size()), infra_bound_count());
		if (false == along.empty())
		{
			ImGui::SameLine();
			if (ImGui::SmallButton(STR_C("Unbind all of these")))
			{
				infra_unbind(along);
				along.clear();
			}
			item_tooltip("All the objects listed stop following the track; they stay where they stand");
		}
		std::optional<std::size_t> unbind;
		ImGui::BeginChild("##infrabound", ImVec2(0.f, 160.f), true);
		ImGuiListClipper clipper;
		clipper.Begin(static_cast<int>(along.size()));
		while (clipper.Step())
		{
			for (int row = clipper.DisplayStart; row < clipper.DisplayEnd; ++row)
				render_infra_bound_row(along[row], unbind);
		}
		ImGui::EndChild();
		if (unbind.has_value())
			infra_unbind({*unbind});
		ImGui::TreePop();
	}
}

// what draw_infra_overlay() draws with
struct editor_mode::infra_sketch
{
	infra_window const &state;
	screen_projection const projection{};
	ImDrawList *drawlist{ImGui::GetBackgroundDrawList(ImGui::GetMainViewport())};
	glm::dvec3 const camera{GfxRenderer->Camera_Position()};

	void draw(infra::binding const &Binding, ImU32 const Colour, float const Size) const;
	static glm::dvec3 object(infra_candidate const &Candidate);
	void dashed(glm::dvec3 const &From, glm::dvec3 const &To, ImU32 const Colour) const;
	void candidate_drawn(int const i) const;
	void outline(TTrack const *Track, ImU32 const Colour, float const Width) const;
	void hovered_drawn() const;
};

void editor_mode::infra_sketch::draw(infra::binding const &Binding, ImU32 const Colour, float const Size) const
{
	if (Binding.anchors.empty() || glm::distance(Binding.anchors.front().foot, camera) > 2000.0)
		return;
	std::vector<glm::dvec3> points;
	if (std::optional<double> yaw; false == alive(Binding) || false == object_points(Binding, points, yaw))
		return;
	for (std::size_t i = 0; i < points.size() && i < Binding.anchors.size(); ++i)
	{
		auto anchor{Binding.anchors[i]};
		auto const foot{infra::frame_at(anchor.at).point};
		projection.line(drawlist, foot, points[i], Colour, 1.5f);
	}
	ImVec2 screen;
	if (projection.project(points.front(), screen))
		drawlist->AddCircleFilled(screen, Size, Colour);
}

glm::dvec3 editor_mode::infra_sketch::object(infra_candidate const &Candidate)
{
	std::vector<glm::dvec3> points;
	std::optional<double> yaw;
	return object_points(Candidate.binding, points, yaw) ? points.front() : Candidate.binding.anchors.front().foot;
}

void editor_mode::infra_sketch::dashed(glm::dvec3 const &From, glm::dvec3 const &To, ImU32 const Colour) const
{
	auto const steps{std::clamp(static_cast<int>(glm::distance(From, To) / 0.5), 2, 40)};
	for (int k = 0; k < steps; k += 2)
		projection.line(drawlist, glm::mix(From, To, static_cast<double>(k) / steps), glm::mix(From, To, static_cast<double>(k + 1) / steps), Colour, 2.f);
}

void editor_mode::infra_sketch::candidate_drawn(int const i) const
{
	auto const &candidate{state.candidates[i]};
	if (candidate.nearer != nullptr && alive(candidate.binding) && glm::distance(candidate.nearer_foot, camera) <= 2000.0)
	{
		auto const point{object(candidate)};
		if (ImVec2 screen; projection.project(point, screen))
			drawlist->AddCircle(screen, i == state.hovered ? 13.f : 8.f, IM_COL32(255, 190, 70, 230), 16, 2.f);
		if (i == state.hovered)
			dashed(point, candidate.nearer_foot, IM_COL32(255, 190, 70, 230));
	}
	if (candidate.bound)
		return;
	auto size{candidate.chosen ? 5.f : 3.f};
	if (i == state.hovered)
		size = 9.f;
	draw(candidate.binding, colour(candidate.binding.group, candidate.chosen ? 255 : 110), size);
}

void editor_mode::infra_sketch::outline(TTrack const *Track, ImU32 const Colour, float const Width) const
{
	if (Track == nullptr || Track->m_editorremoved)
		return;
	for (auto const &path : Track->m_paths)
	{
		bezier const curve{path};
		auto const count{std::clamp(static_cast<int>(curve.plan_length() / 3.0), 6, 64)};
		auto previous{curve.point(0.0)};
		for (int k = 1; k <= count; ++k)
		{
			auto const next{curve.point(static_cast<double>(k) / count)};
			projection.line(drawlist, previous, next, Colour, Width);
			previous = next;
		}
	}
}

// the paths of the candidate under the cursor: the one it's bound to and the one reading it
void editor_mode::infra_sketch::hovered_drawn() const
{
	auto const &candidate{state.candidates[state.hovered]};
	outline(candidate.binding.anchors.front().at.track, IM_COL32(255, 255, 255, 200), 3.f);
	if (candidate.reader != candidate.binding.anchors.front().at.track)
		outline(candidate.reader, IM_COL32(110, 215, 255, 220), 3.f);
}

void editor_mode::draw_infra_overlay() const
{
	auto const &state{m_infra};
	if (false == state.open || false == state.show)
		return;
	live().refresh();
	infra_sketch const sketch{state};
	for (auto const &binding : m_bindings)
		if (false == binding.adopted)
			sketch.draw(binding, binding.lost ? overlay_color::invalid : IM_COL32(90, 230, 110, 220), 3.5f);
	for (int i = 0; i < static_cast<int>(state.candidates.size()); ++i)
		sketch.candidate_drawn(i);
	if (state.hovered >= 0 && state.hovered < static_cast<int>(state.candidates.size()))
		sketch.hovered_drawn();
}
