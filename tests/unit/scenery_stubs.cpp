// stand-ins for the nodes of a scenery and the tables they are kept in, for the nodes of the game the tests link as they are
// (world/EvLaunch.cpp, world/Sweep.cpp) and for the layers of a scenery opened in the editor and their save (scene/scenelayers.cpp,
// scene/scenelayerssave.cpp): the classes are those of the game, made of what their headers hold and nothing more, and those the save
// writes anew write themselves in a short form of their own. the models, the tracks and the region of the game reach into the whole of
// the simulator, so their files aren't linked. the events, the memory cells and the model instances have their tables in
// tools/package/eventstubs.cpp, linked here with eu07-package

#include "stdafx.h"
#include "scenery_stubs.h"

#include "application/application.h"
#include "model/AnimModel.h"
#include "model/MdlMngr.h"
#include "model/materialdata.h"
#include "rendering/renderer.h"
#include "scene/scene.h"
#include "scene/scenenodegroups.h"
#include "simulation/simulation.h"
#include "utilities/Timer.h"
#include "world/MemCell.h"
#include "world/Road.h"
#include "world/RoadPoint.h"
#include "world/Sweep.h"
#include "world/Track.h"
#include "world/TrackPoint.h"
#include "world/powerline_entry.h"

#include <algorithm>
#include <cmath>
#include <format>
#include <limits>
#include <memory>
#include <sstream>

// the window with the keyboard and the clock, which the launchers read as the simulation runs: no key is down

eu07_application Application; // NOSONAR(cpp:S5421) the engine's extern global, declared in the headers; it can't be const
GLFWwindow *eu07_application::window(int const, bool, int, int, GLFWmonitor *, bool, bool) { return nullptr; } // NOSONAR(cpp:S5817,cpp:S107) signature from application/application.h
double &test::delta_time()
{
	static double seconds{0.0};
	return seconds;
}
double Timer::GetDeltaTime() { return test::delta_time(); }

namespace simulation {

path_table Paths; // NOSONAR(cpp:S5421) the engine's extern global, declared in the headers; it can't be const
road_table Roads; // NOSONAR(cpp:S5421) the engine's extern global, declared in the headers; it can't be const
sweep_table Sweeps; // NOSONAR(cpp:S5421) the engine's extern global, declared in the headers; it can't be const
junction_table Junctions; // NOSONAR(cpp:S5421) the engine's extern global, declared in the headers; it can't be const
roadpoint_table Roadpoints; // NOSONAR(cpp:S5421) the engine's extern global, declared in the headers; it can't be const
TrackPointTable TrackPoints; // NOSONAR(cpp:S5421) the engine's extern global, declared in the headers; it can't be const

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

// a model instance: its file is asText and its skin m_skintoken, which the definition gave (the rest of it in light_stubs.cpp)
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

std::vector<test::memcell_question> &test::memcellQuestions()
{
	static std::vector<memcell_question> questions;
	return questions;
}

// notes what it was asked and says yes
bool TMemCell::Compare(std::string const &szTestText, double const fTestValue1, double const fTestValue2, int const CheckMask, comparison_operator const, comparison_operator const, // NOSONAR(cpp:S107) signature from world/MemCell.h
                       comparison_operator const, comparison_pass const) const
{
	test::memcellQuestions().emplace_back(szTestText, fTestValue1, fTestValue2, CheckMask);
	return true;
}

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
// even tracks, for the geometry of their segments (world/Segment.cpp)
track_uneven::amounts TTrack::uneven_at(double const, int const) { return {}; } // NOSONAR(cpp:S5817) signature from world/Track.h
double TTrack::uneven_bed_share(double const) const { return 0.0; }
double TTrack::joint_dip(double const) { return 0.0; } // NOSONAR(cpp:S5817) signature from world/Track.h
void TTrack::MovedUp1(float const) { /* no track to move */ } // NOSONAR(cpp:S5817) signature from world/Track.h
// a switch with nothing beside it, its paths given by the test
TSwitchExtension::TSwitchExtension(TTrack *, int const) : pNexts{}, pPrevs{}, iNextDirection{}, iPrevDirection{}
{
	fOffset1 = 0.f;
	fOffset2 = 0.f;
	RightSwitch = false;
}
TSwitchExtension::~TSwitchExtension() = default;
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

// the shapes ---------------------------------------------------------------------------------------------------------------

// as it stands in scene/scenenode.cpp, but for the sphere around the shape, which is about the mean of its vertices
scene::shape_node &scene::shape_node::make_terrain(material_handle const Material, std::vector<world_vertex> Vertices, glm::dvec3 const Origin)
{
	m_data.material = Material;
	m_data.translucent = false;
	m_data.visible = true;
	m_data.rangesquared_min = 0.0;
	m_data.rangesquared_max = std::numeric_limits<double>::max();
	m_data.origin = Origin;
	m_data.vertices = std::move(Vertices);
	m_data.area.center = glm::dvec3{0.0};
	for (auto const &vertex : m_data.vertices)
	{
		m_data.area.center += vertex.position / static_cast<double>(m_data.vertices.size());
	}
	for (auto const &vertex : m_data.vertices)
	{
		m_data.area.radius = std::max(m_data.area.radius, static_cast<float>(glm::length(vertex.position - m_data.area.center)));
	}
	return *this;
}

void owned_shapes::show(std::vector<scene::shape_node>, glm::dvec3 const &) { /* no scene to show them in */ } // NOSONAR(cpp:S5817) signature from world/Road.h
void owned_shapes::hide() { /* no scene to take them out of */ } // NOSONAR(cpp:S5817) signature from world/Road.h

// the models ---------------------------------------------------------------------------------------------------------------

std::map<std::string, TModel3d *, std::less<>> &test::models()
{
	static std::map<std::string, TModel3d *, std::less<>> models;
	return models;
}

TModel3d *TModelsManager::GetModel(std::string const &Name, bool const, bool const, int, bool const)
{
	auto const lookup{test::models().find(Name)};
	return lookup != test::models().end() ? lookup->second : nullptr;
}

TSubModel::~TSubModel() = default; // the submodels of a test are the test's own
TModel3d::~TModel3d() = default;

namespace
{

TSubModel *named(TSubModel *Submodel, std::string const &Name)
{
	for (auto *submodel = Submodel; submodel != nullptr; submodel = submodel->Next)
	{
		if (submodel->pName == Name)
		{
			return submodel;
		}
		if (auto *child{named(submodel->Child, Name)}; child != nullptr)
		{
			return child;
		}
	}
	return nullptr;
}

} // namespace

TSubModel *TModel3d::GetFromName(std::string const &Name) const { return named(Root, Name); }

TModel3d::instance_submodels const &TModel3d::instance_parts()
{
	for (std::size_t i = 0; i < m_instancesubmodels.lights_on.size(); ++i)
	{
		m_instancesubmodels.lights_on[i] = GetFromName(std::format("Light_On0{}", i));
		m_instancesubmodels.lights_off[i] = GetFromName(std::format("Light_Off0{}", i));
	}
	return m_instancesubmodels;
}

// the renderer of the game has a body of its own for this one only (rendering/renderer.cpp)
material_handle gfx_renderer::Terrain_Material(material_handle const, std::vector<gfx::terrain_layer> const &, int const, std::uint8_t const *, glm::vec3 const &, int const, std::uint8_t const *) { return null_handle; }

// the skin of the name in the first place, and of the name with 2, 3 and 4 after it in the others
void material_data::assign(std::string const &Replacableskin)
{
	for (int i = 1; i <= 4; ++i)
	{
		replacable_skins[i] = GfxRenderer->Fetch_Material(Replacableskin + (i == 1 ? std::string{} : std::to_string(i)));
	}
}

// the region: the sections and the cells of the plane, by the point alone --------------------------------------------------

namespace scene
{

basic_region::basic_region() = default;
basic_region::~basic_region()
{
	for (auto const &[key, section] : m_sections)
	{
		delete section; // NOSONAR(cpp:S5025) owned by the region as a plain pointer, as in scene/scene.cpp
	}
}

bool basic_region::point_inside(glm::dvec3 const &Location) const
{
	double const boundary{EU07_REGIONSIDESECTIONCOUNT / 2 * EU07_SECTIONSIZE};
	return std::abs(Location.x) < boundary && std::abs(Location.z) < boundary;
}

basic_section &basic_region::section(glm::dvec3 const &Location)
{
	section_key const key{static_cast<std::int32_t>(std::floor(Location.z / EU07_SECTIONSIZE + EU07_REGIONSIDESECTIONCOUNT / 2)), static_cast<std::int32_t>(std::floor(Location.x / EU07_SECTIONSIZE + EU07_REGIONSIDESECTIONCOUNT / 2))};
	auto &section{m_sections[key]};
	if (section == nullptr)
	{
		section = new basic_section(); // NOSONAR(cpp:S5025) owned by the region as a plain pointer, as in scene/scene.cpp
	}
	return *section;
}

basic_cell &basic_section::cell(glm::dvec3 const &Location, glm::ivec2 const &)
{
	auto constexpr cells{EU07_SECTIONSIZE / EU07_CELLSIZE};
	auto const place = [](double const Coordinate) {
		auto const index{static_cast<int>(std::floor(Coordinate / EU07_CELLSIZE)) % cells};
		return index < 0 ? index + cells : index;
	};
	return m_cells[place(Location.z) * cells + place(Location.x)];
}

void basic_cell::erase(TAnimModel *) { /* not reached by these tests */ } // NOSONAR signature from scene/scene.h
void basic_region::insert(shape_node const &, scratch_data &, bool const) { /* not reached by these tests */ } // NOSONAR(cpp:S5817) signature from scene/scene.h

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

test::scenery_scope::scenery_scope(bool const Region)
{
	if (Region)
	{
		m_region = std::make_unique<scene::basic_region>();
	}
	simulation::Region = m_region.get();
	simulation::Paths.sequence().clear();
}

test::scenery_scope::~scenery_scope()
{
	simulation::Region = nullptr;
	simulation::Paths.sequence().clear();
}

TTrack &test::scenery_scope::track(std::vector<segment_data> const &Paths, TTrackType const Type)
{
	auto &track{*m_tracks.emplace_back(std::make_unique<TTrack>(scene::node_data{}))};
	track.m_paths = Paths;
	track.eType = Type;
	simulation::Paths.sequence().push_back(&track);
	if (m_region == nullptr)
	{
		return track;
	}
	for (auto const &path : Paths)
	{
		for (auto const end : {segment_data::point::start, segment_data::point::end})
		{
			auto &paths{m_region->section(path.points[end]).cell(path.points[end]).m_directories.paths};
			if (std::ranges::find(paths, &track) == paths.end())
			{
				paths.push_back(&track);
			}
		}
	}
	return track;
}

void test::scenery_scope::no_track(glm::dvec3 const &Point)
{
	simulation::Paths.sequence().push_back(nullptr);
	if (m_region != nullptr)
	{
		m_region->section(Point).cell(Point).m_directories.paths.push_back(nullptr);
	}
}
