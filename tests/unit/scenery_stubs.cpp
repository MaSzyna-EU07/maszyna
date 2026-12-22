// stand-ins for the nodes of a scenery and the tables they are kept in, for the layers of a scenery opened in the editor and
// their save (scene/scenelayers.cpp, scene/scenelayerssave.cpp): the classes are those of the game, made of what their headers
// hold and nothing more, and each writes itself to the text of a scenery in a short form of its own. the models, the tracks and
// the roads of the game reach into the whole of the simulator, so their files aren't linked

#include "stdafx.h"
#include "scenery_stubs.h"

#include "model/AnimModel.h"
#include "scene/scene.h"
#include "scene/scenenodegroups.h"
#include "simulation/simulation.h"
#include "world/Event.h"
#include "world/EvLaunch.h"
#include "world/MemCell.h"
#include "world/Road.h"
#include "world/RoadPoint.h"
#include "world/Sweep.h"
#include "world/Track.h"
#include "world/TrackPoint.h"
#include "world/powerline_entry.h"

#include <cmath>
#include <format>
#include <limits>
#include <memory>
#include <sstream>
#include <stdexcept>

namespace simulation {

event_manager Events; // NOSONAR(cpp:S5421) the engine's extern global, declared in the headers; it can't be const
memory_table Memory; // NOSONAR(cpp:S5421) the engine's extern global, declared in the headers; it can't be const
path_table Paths; // NOSONAR(cpp:S5421) the engine's extern global, declared in the headers; it can't be const
road_table Roads; // NOSONAR(cpp:S5421) the engine's extern global, declared in the headers; it can't be const
sweep_table Sweeps; // NOSONAR(cpp:S5421) the engine's extern global, declared in the headers; it can't be const
junction_table Junctions; // NOSONAR(cpp:S5421) the engine's extern global, declared in the headers; it can't be const
roadpoint_table Roadpoints; // NOSONAR(cpp:S5421) the engine's extern global, declared in the headers; it can't be const
TrackPointTable TrackPoints; // NOSONAR(cpp:S5421) the engine's extern global, declared in the headers; it can't be const
instance_table Instances; // NOSONAR(cpp:S5421) the engine's extern global, declared in the headers; it can't be const

} // namespace simulation

namespace {

std::string placed(glm::dvec3 const &Point)
{
	return std::format("{:.3f} {:.3f} {:.3f}", Point.x, Point.y, Point.z);
}

} // namespace

// the nodes ----------------------------------------------------------------------------------------------------------------

// as they stand in scene/scenenode.cpp
void scene::basic_node::export_as_text(std::ostream &Output) const
{
	if (m_generated)
	{
		return;
	}
	Output << "node"
	       << ' ' << (m_rangesquaredmax < std::numeric_limits<double>::max() ? std::sqrt(m_rangesquaredmax) : -1)
	       << ' ' << std::sqrt(m_rangesquaredmin)
	       << ' ' << (m_name.empty() ? "none" : m_name) << ' ';
	export_as_text_(Output);
}

void scene::basic_node::export_as_text(std::string &Output) const
{
	std::stringstream converter;
	export_as_text(converter);
	Output += converter.str();
}

// a model instance: its file is asText and its skin m_skintoken, which the definition gave
TAnimModel::TAnimModel(scene::node_data const &Nodedata) : basic_node(Nodedata) {}
float TAnimModel::radius_() const { return 0.f; }
void TAnimModel::serialize_(std::ostream &) const { /* not kept in a binary file here */ }
void TAnimModel::deserialize_(std::istream &) { /* not kept in a binary file here */ }
void TAnimModel::export_as_text_(std::ostream &Output) const
{
	Output << "model " << placed(location()) << " 0 " << asText << ' ' << m_skintoken;
	if (vAngle != glm::vec3{0.f})
	{
		Output << " angles " << placed(vAngle);
	}
	if (m_scale != glm::vec3{1.f})
	{
		Output << " scale " << placed(m_scale);
	}
	Output << " endmodel\n";
}

TMemCell::TMemCell(scene::node_data const &Nodedata) : basic_node(Nodedata) {}
void TMemCell::serialize_(std::ostream &) const { /* not kept in a binary file here */ }
void TMemCell::deserialize_(std::istream &) { /* not kept in a binary file here */ }
void TMemCell::export_as_text_(std::ostream &) const { /* the save of the layers patches the cells, it never writes one anew */ }

bool TEventLauncher::IsRadioActivated() const { return false; } // NOSONAR(cpp:S5817) signature from world/EvLaunch.h
float TEventLauncher::radius_() const { return 0.f; }
void TEventLauncher::serialize_(std::ostream &) const { /* not kept in a binary file here */ }
void TEventLauncher::deserialize_(std::istream &) { /* not kept in a binary file here */ }
void TEventLauncher::export_as_text_(std::ostream &) const { /* the save of the layers patches the launchers, it never writes one anew */ }
event_manager::~event_manager() = default;

TTrack::TTrack(scene::node_data const &Nodedata) : basic_node(Nodedata) {}
TTrack::~TTrack() = default;
std::string TTrack::tooltip() const { return name(); }
float TTrack::radius_() const { return 0.f; }
void TTrack::serialize_(std::ostream &) const { /* not kept in a binary file here */ }
void TTrack::deserialize_(std::istream &) { /* not kept in a binary file here */ }
void TTrack::export_as_text_(std::ostream &Output) const
{
	Output << "track normal";
	for (auto const &path : m_paths)
	{
		Output << ' ' << placed(path.points[segment_data::point::start]) << ' ' << placed(path.points[segment_data::point::end]);
	}
	Output << " endtrack\n";
}
path_table::~path_table() = default;

road_node::road_node(scene::node_data const &Nodedata) : basic_node(Nodedata) {}
void road_node::define(state const &State) { m_state = State; }
float road_node::radius_() const { return 0.f; }
void road_node::serialize_(std::ostream &) const { /* not kept in a binary file here */ }
void road_node::deserialize_(std::istream &) { /* not kept in a binary file here */ }
void road_node::export_as_text_(std::ostream &Output) const
{
	Output << "road " << placed(m_state.axis.points[segment_data::point::start]) << ' ' << placed(m_state.axis.points[segment_data::point::end]) << " endroad\n";
}

junction_node::junction_node(scene::node_data const &Nodedata) : basic_node(Nodedata) {}
void junction_node::define(state const &State) { m_state = State; }
float junction_node::radius_() const { return 0.f; }
void junction_node::serialize_(std::ostream &) const { /* not kept in a binary file here */ }
void junction_node::deserialize_(std::istream &) { /* not kept in a binary file here */ }
void junction_node::export_as_text_(std::ostream &Output) const
{
	Output << "junction " << placed(m_state.centre);
	for (auto const &arm : m_state.arms)
	{
		Output << " arm " << placed(arm.position);
	}
	Output << " endjunction\n";
}

sweep_node::sweep_node(scene::node_data const &Nodedata) : basic_node(Nodedata) {}
void sweep_node::define(state const &State) { m_state = State; }
float sweep_node::radius_() const { return 0.f; }
void sweep_node::serialize_(std::ostream &) const { /* not kept in a binary file here */ }
void sweep_node::deserialize_(std::istream &) { /* not kept in a binary file here */ }
void sweep_node::export_as_text_(std::ostream &Output) const
{
	Output << "sweep";
	for (auto const &piece : m_state.pieces)
	{
		Output << " piece " << placed(piece.points[segment_data::point::start]) << ' ' << placed(piece.points[segment_data::point::end]);
	}
	Output << " endsweep\n";
}

roadpoint_node::roadpoint_node(scene::node_data const &Nodedata) : basic_node(Nodedata) {}
void roadpoint_node::define(state const &State) { m_state = State; }
float roadpoint_node::radius_() const { return 0.f; }
void roadpoint_node::serialize_(std::ostream &) const { /* not kept in a binary file here */ }
void roadpoint_node::deserialize_(std::istream &) { /* not kept in a binary file here */ }
void roadpoint_node::export_as_text_(std::ostream &Output) const
{
	Output << "crossing " << placed(m_state.position) << " endcrossing\n";
}

TrackPoint::TrackPoint(scene::node_data const &Nodedata) : basic_node(Nodedata) {}
void TrackPoint::Define(TrackPointDefinition const &Definition) { definition = Definition; }
float TrackPoint::radius_() const { return 0.f; }
void TrackPoint::serialize_(std::ostream &) const { /* not kept in a binary file here */ }
void TrackPoint::deserialize_(std::istream &) { /* not kept in a binary file here */ }
void TrackPoint::export_as_text_(std::ostream &Output) const
{
	Output << "trackpoint " << placed(definition.position) << " endtrackpoint\n";
}

// as it stands in world/powerline_node.cpp
std::string powerline_entry::TextAt(glm::dvec3 const &Offset) const
{
	exportOffset = Offset;
	std::string text;
	export_as_text(text);
	exportOffset = glm::dvec3{0.0};
	text.erase(text.find_last_not_of(" \t\r\n") + 1);
	return text;
}

std::vector<std::unique_ptr<powerline_entry>> &test::powerlineEntries()
{
	static std::vector<std::unique_ptr<powerline_entry>> entries;
	return entries;
}

std::vector<powerline_entry *> PowerlineEntries()
{
	std::vector<powerline_entry *> entries;
	for (auto const &entry : test::powerlineEntries())
	{
		entries.push_back(entry.get());
	}
	return entries;
}

// the region the layers take the models of a rebuilt include out of: never made here ----------------------------------------

namespace scene {

namespace {

class NoRegion : public std::logic_error
{
  public:
	NoRegion() : std::logic_error{"no region in the unit tests"} {}
};

} // namespace

bool basic_region::point_inside(glm::dvec3 const &) const { return false; }
basic_section &basic_region::section(glm::dvec3 const &) { throw NoRegion{}; } // NOSONAR signature from scene/scene.h
basic_cell &basic_section::cell(glm::dvec3 const &, glm::ivec2 const &) { throw NoRegion{}; } // NOSONAR signature from scene/scene.h
void basic_cell::erase(TAnimModel *) { /* not reached by these tests */ } // NOSONAR signature from scene/scene.h

// the groups of nodes the editor makes and takes apart, as they stand in scene/scenenodegroups.cpp, which reaches for the map and
// the events

void node_groups::insert(group_handle const Group, basic_node *Node)
{
	Node->group(Group);
	m_groupmap[Group].nodes.emplace_back(Node);
}

group_handle node_groups::make(std::vector<basic_node *> const &Nodes)
{
	auto handle{std::max<group_handle>(2, static_cast<group_handle>(m_groupmap.size() + 1))};
	while (m_groupmap.contains(handle))
	{
		++handle;
	}
	for (auto *node : Nodes)
	{
		leave(node);
		m_loose.erase(node);
		insert(handle, node);
	}
	m_rewrite.insert(handle);
	return handle;
}

void node_groups::dissolve(group_handle const Group)
{
	auto const lookup{m_groupmap.find(Group)};
	if (lookup == m_groupmap.end())
	{
		return;
	}
	for (auto *node : lookup->second.nodes)
	{
		m_loose.insert(node);
		node->group(null_handle);
	}
	m_rewrite.erase(Group);
	m_groupmap.erase(lookup);
}

void node_groups::remove(basic_node *Node)
{
	leave(Node);
	m_loose.erase(Node);
}

void node_groups::leave(basic_node *Node)
{
	auto const group{Node->group()};
	Node->group(null_handle);
	auto const lookup{m_groupmap.find(group)};
	if (lookup == m_groupmap.end())
	{
		return;
	}
	std::erase(lookup->second.nodes, Node);
	if (lookup->second.nodes.empty())
	{
		m_rewrite.erase(group);
		m_groupmap.erase(lookup);
	}
}

bool node_groups::relocating(basic_node const *Node) const
{
	return m_loose.contains(Node) || m_rewrite.contains(Node->group());
}

std::vector<group_handle> node_groups::rewritten() const
{
	return {std::begin(m_rewrite), std::end(m_rewrite)};
}

std::vector<basic_node *> node_groups::loose() const
{
	std::vector<basic_node *> nodes;
	for (auto const *node : m_loose)
	{
		nodes.emplace_back(const_cast<basic_node *>(node)); // NOSONAR(cpp:S859): as in scene/scenenodegroups.cpp
	}
	return nodes;
}

void node_groups::saved()
{
	m_rewrite.clear();
	m_loose.clear();
}

} // namespace scene
