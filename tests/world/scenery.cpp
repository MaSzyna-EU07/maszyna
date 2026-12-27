// stand-ins for the tables of the simulation and for what a scenery is made of beside the tracks and the vehicles: the roads
// (world/Road.cpp), the memory cells (world/MemCell.cpp), the events (world/Event.cpp) and the particles (rendering/particles.cpp)

#include "stdafx.h"
#include "scenery.h"
#include "engine.h"
#include "vehicles.h"

#include "rendering/particles.h"
#include "simulation/simulation.h"
#include "vehicle/DynObj.h"
#include "world/Event.h"
#include "world/MemCell.h"
#include "world/RoadPoint.h"

#include <algorithm>
#include <format>
#include <memory>

// the engine's extern globals, simulation/simulation.h; they can't be const
namespace simulation {

path_table Paths; // NOSONAR(cpp:S5421)
road_table Roads; // NOSONAR(cpp:S5421)
memory_table Memory; // NOSONAR(cpp:S5421)
vehicle_table Vehicles; // NOSONAR(cpp:S5421)
roadpoint_table Roadpoints; // NOSONAR(cpp:S5421)
particle_manager Particles; // NOSONAR(cpp:S5421)
scene::basic_region *Region{nullptr}; // NOSONAR(cpp:S5421)
TTrain *Train{nullptr}; // NOSONAR(cpp:S5421)

} // namespace simulation

path_table::~path_table() = default;

namespace {

// empties a table, with what it owns
template <typename Table_> void make_anew(Table_ &Table)
{
	std::destroy_at(&Table);
	std::construct_at(&Table);
}

glm::dvec3 to_the_left(segment_data const &Axis)
{
	auto const way{glm::normalize(Axis.points[segment_data::point::end] - Axis.points[segment_data::point::start])};
	return {way.z, 0.0, -way.x};
}

// the path of a lane: the axis moved to the side, and the other way around for the traffic going against it
segment_data lane_path(segment_data const &Axis, double const Aside, bool const Against)
{
	auto path{Axis};
	auto const aside{to_the_left(Axis) * Aside};
	path.points[segment_data::point::start] += aside;
	path.points[segment_data::point::end] += aside;
	if (Against)
	{
		std::ranges::reverse(path.points);
	}
	return path;
}

} // namespace

// the roads ----------------------------------------------------------------------------------------------------------------

road_node::road_node(scene::node_data const &Nodedata) : basic_node(Nodedata) {}
road_node::~road_node() = default;
float road_node::radius_() const { return 0.f; }
void road_node::serialize_(std::ostream &) const { /* not kept in a binary file here */ }
void road_node::deserialize_(std::istream &) { /* not kept in a binary file here */ }
void road_node::export_as_text_(std::ostream &) const { /* never written here */ }

bool road_node::state::changing() const
{
	return missing[0][0] != 0 || missing[0][1] != 0 || missing[1][0] != 0 || missing[1][1] != 0;
}

// of the lanes of a common width, with the taper; the game counts in more
double road_node::state::span(double const T) const
{
	return lanewidth * static_cast<double>(lanes.size()) * glm::mix(static_cast<double>(taper[0]), static_cast<double>(taper[1]), T);
}

bool road_node::state::lane_at(std::size_t const Lane, int const End) const
{
	auto const lane{static_cast<int>(Lane)};
	auto const &short_of{missing[End]};
	return lane < backward ? lane >= short_of[1] : lane < backward + forward - short_of[0];
}

// no bays for the buses here: a lane is led to by the path it starts with
bool road_table::busstop_holds(TDynamicObject const &) const { return false; }
std::array<TTrack *, 2> road_node::bay_tracks(TTrack const *) const { return {}; }
TTrack *road_node::lane_track_before(std::size_t const Lane, double const) const
{
	return lane_track(Lane, Lane >= static_cast<std::size_t>(m_state.backward) ? 0 : 1);
}

void road_node::define(state const &State)
{
	m_state = State;
	m_state.lanes.resize(static_cast<std::size_t>(m_state.forward) + static_cast<std::size_t>(m_state.backward), {m_state.lanewidth, -1.f});
}

TTrack *road_node::create_track(std::string const &Name, segment_data const &Path, float const Width, float const)
{
	auto &track{test::lay_path(Name, Path, 2)};
	track.fTrackWidth = Width;
	track.m_road = this;
	return &track;
}

// a lane along the whole of the piece; or, on a piece which gains or loses lanes, the first and the last tenth of it, and the links
// between them (the game leads a lane it's short of into the next one, here it's left out)
void road_node::create_lanes()
{
	auto const count{m_state.lanes.size()};
	auto const &axis{m_state.axis};
	auto const start{axis.points[segment_data::point::start]};
	auto const end{axis.points[segment_data::point::end]};
	m_lanetracks[0].assign(count, nullptr);
	m_lanetracks[1].assign(count, nullptr);
	for (std::size_t lane = 0; lane < count; ++lane)
	{
		auto const against{lane < static_cast<std::size_t>(m_state.backward)};
		auto const aside{m_state.lanewidth * (0.5 * (static_cast<double>(count) - 1.0) - static_cast<double>(lane))};
		auto const width{m_state.lanes[lane].width};
		if (false == m_state.changing())
		{
			auto *track{create_track(std::format("{}:{}", m_name, lane), lane_path(axis, aside, against), width, -1.f)};
			m_tracks.push_back(track);
			m_lanetracks[0][lane] = track;
			m_lanetracks[1][lane] = track;
			continue;
		}
		for (auto const at : {0, 1})
		{
			if (m_state.lane_at(lane, at))
			{
				auto const part{test::straight_path(glm::mix(start, end, 0.9 * at), glm::mix(start, end, 0.1 + 0.9 * at))};
				auto *track{create_track(std::format("{}:{}:{}", m_name, lane, at), lane_path(part, aside, against), width, -1.f)};
				m_tracks.push_back(track);
				m_lanetracks[at][lane] = track;
			}
		}
		m_links.push_back(create_track(std::format("{}:{}:link", m_name, lane), lane_path(test::straight_path(glm::mix(start, end, 0.1), glm::mix(start, end, 0.9)), aside, against), width, -1.f));
	}
}

void owned_shapes::show(std::vector<scene::shape_node>, glm::dvec3 const &) { /* nothing is shown */ } // NOSONAR(cpp:S5817) signature from world/Road.h
void owned_shapes::hide() { m_section = nullptr; }

// the memory cells ---------------------------------------------------------------------------------------------------------

TMemCell::TMemCell(scene::node_data const &Nodedata) : basic_node(Nodedata) {}
void TMemCell::serialize_(std::ostream &) const { /* not kept in a binary file here */ }
void TMemCell::deserialize_(std::istream &) { /* not kept in a binary file here */ }
void TMemCell::export_as_text_(std::ostream &) const { /* never written here */ }

void TMemCell::UpdateValues(std::string_view const szNewText, double const fNewValue1, double const fNewValue2, int const CheckMask)
{
	test::note(std::format("cell {} told {} {} by {}", name(), fNewValue1, fNewValue2, CheckMask));
	if ((CheckMask & basic_event::flags::text) != 0)
	{
		szText = szNewText;
	}
	if ((CheckMask & basic_event::flags::value1) != 0)
	{
		fValue1 = fNewValue1;
	}
	if ((CheckMask & basic_event::flags::value2) != 0)
	{
		fValue2 = fNewValue2;
	}
}

// the events: the orders of the road points have a content of their own (world/RoadOrder.h) -------------------------------------

basic_event::~basic_event() = default;
void basic_event::collect_references(references &) const { /* refers to nothing */ }
void basic_event::collect_names(std::vector<std::string> &) const { /* names nothing */ }
void basic_event::deserialize(cParser &, scene::scratch_data &) { /* never read here */ }
void basic_event::setTargets(std::vector<std::string> const &) { /* never read here */ }
void basic_event::run() { /* never run here */ }
void basic_event::export_as_text(std::ostream &) const { /* never written here */ }
void basic_event::LeadRepeatedName(bool const Lead) { leadsName = Lead; }
bool basic_event::is_instant() const { return false; }
void basic_event::send_command(TController &) { /* sends none */ }
bool basic_event::is_command() const { return false; }
std::string basic_event::input_text() const { return {}; }
TCommandType basic_event::input_command() const { return TCommandType::cm_Unknown; }
double basic_event::input_value(int const) const { return 0.0; }
glm::dvec3 basic_event::input_location() const { return glm::dvec3{0.0}; }
TMemCell const *basic_event::input_cell() const { return nullptr; }

// the particles ------------------------------------------------------------------------------------------------------------

bool particle_manager::insert(std::string const &Sourcetemplate, TDynamicObject const *Vehicle, glm::dvec3 const Location) // NOSONAR(cpp:S5817) signature from rendering/particles.h
{
	test::note(std::format("{} of {} at {} {} {}", Sourcetemplate, Vehicle->name(), Location.x, Location.y, Location.z));
	return true;
}

// the scenery of a test ----------------------------------------------------------------------------------------------------

void test::reset_scenery()
{
	make_anew(simulation::Roadpoints);
	make_anew(simulation::Vehicles);
	make_anew(simulation::Roads);
	make_anew(simulation::Paths);
	make_anew(simulation::Memory);
	test::release_made_vehicles();
	simulation::Region = nullptr;
	simulation::Train = nullptr;
	TDynamicObject::bDynamicRemove = false;
}

segment_data test::straight_path(glm::dvec3 const &From, glm::dvec3 const &To)
{
	segment_data path;
	path.points[segment_data::point::start] = From;
	path.points[segment_data::point::end] = To;
	return path;
}

TTrack &test::lay_path(std::string_view const Name, segment_data const &Path, int const Category)
{
	scene::node_data data;
	data.name = Name;
	auto *track{std::make_unique<TTrack>(data).release()}; // the table owns it
	track->iCategoryFlag = Category;
	track->m_paths.push_back(Path);
	simulation::Paths.insert(track);
	return *track;
}

road_node &test::lay_road(std::string_view const Name, segment_data const &Axis, std::function<void(road_node::state &)> const &Define)
{
	scene::node_data data;
	data.name = Name;
	auto *road{std::make_unique<road_node>(data).release()}; // the table owns it
	road_node::state state;
	state.axis = Axis;
	Define(state);
	road->define(state);
	road->create_lanes();
	simulation::Roads.insert(road);
	return *road;
}

void test::join_paths(TTrack &First, TTrack &Second)
{
	First.trNext = &Second;
	Second.trPrev = &First;
}
