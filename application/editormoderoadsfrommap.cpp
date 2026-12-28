/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "application/editormodefrommap.h"
#include "application/editormodeshared.h"
#include "editor/editorRoadLimits.hpp"
#include "editor/editorRoadNetwork.hpp"
#include "utilities/Logs.h"
#include "utilities/translation.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <iterator>

// GeoTools, Insert from the map: the roads picked laid in the scenery, as pieces of road and junctions. The plan of them is made by
// editor/editorRoadNetwork; here they get their heights from the terrain, are led into the roads which are there already and are made

namespace
{

double constexpr margin{100.0}; // m round the rectangle the roads are looked at, as they were read
double constexpr pieceLength{25.0}; // m, a road is led over the ground at the ends of pieces no longer than this
double constexpr laneWidth{3.5};
double constexpr edgeReach{4.0}; // m past half the width of a road: an end of a road this near is the one it goes on from
double constexpr steepestArm{0.05}; // of a junction
double constexpr narrowestMarked{5.5}; // m, a road narrower than this has no lines painted


using road_network::EndKind;

road_surface_type typeOf(road_data::Road const &About)
{
	return About.paved ? road_surface_type::paved : road_surface_type::dirt;
}

int lanesOf(road_data::Road const &About)
{
	return std::max(1, static_cast<int>(std::lround(0.5 * About.width / laneWidth)));
}

// the more of it the more important a road is where a junction has no room for all of them
int importanceOf(road_data::Road const &About)
{
	return (About.paved ? 100 : 0) + static_cast<int>(std::lround(About.width));
}

road_network::Road plannedOf(road_data::Road const &About, std::vector<glm::dvec2> const &Axis, bool const Wanted)
{
	road_network::Road road;
	road.axis = Axis;
	road.width = About.width;
	road.tightest = road_limits_for(typeOf(About)).tightest_radius;
	road.importance = importanceOf(About);
	road.lanes = lanesOf(About);
	road.raised = About.raised;
	road.wanted = Wanted;
	return road;
}

road_node::state stateOf(road_data::Road const &About)
{
	road_node::state state;
	state.forward = lanesOf(About);
	state.backward = state.forward;
	state.lanewidth = static_cast<float>(0.5 * About.width / state.forward);
	state.surfacetype = typeOf(About);
	state.surface = road_surface::default_material(state.surfacetype);
	if (false == About.paved)
		state.rough = 0.05f;
	if (false == About.paved || About.width < narrowestMarked)
		state.markings = road_node::marking_colour::none;
	return state;
}

bool nearRectangle(std::vector<glm::dvec2> const &Axis, std::pair<glm::dvec2, glm::dvec2> const &Within)
{
	auto low{Axis.front()};
	auto high{low};
	for (auto const &point : Axis)
	{
		low = glm::min(low, point);
		high = glm::max(high, point);
	}
	return low.x < Within.second.x + margin && high.x > Within.first.x - margin && low.y < Within.second.y + margin && high.y > Within.first.y - margin;
}

// where a run starts or ends when that's not up to it: at a junction, or at a road which was there
struct Anchor
{
	glm::dvec3 at{0.0};
	glm::dvec2 away{0.0}; // the way the run goes from there
	double grade{0.0}; // that way
	bool graded{false};
};

// a piece with what it's to be like
struct Part
{
	segment_data axis;
	std::size_t road{0};
	float taper{1.0f}; // of its start
};

segment_data segmentOf(road_network::Piece const &Of)
{
	segment_data segment;
	segment.points[segment_data::point::start] = {Of.start.x, 0.0, Of.start.y};
	segment.points[segment_data::point::control1] = {Of.control1.x, 0.0, Of.control1.y};
	segment.points[segment_data::point::control2] = {Of.control2.x, 0.0, Of.control2.y};
	segment.points[segment_data::point::end] = {Of.end.x, 0.0, Of.end.y};
	return segment;
}

glm::dvec2 wayOut(road_network::Piece const &Of)
{
	auto const way{glm::length(Of.control2) > 1e-6 ? -Of.control2 : Of.end - Of.start};
	return glm::normalize(way);
}

road_network::Piece turnedRound(road_network::Piece const &Of)
{
	return {Of.end, Of.control2, Of.control1, Of.start};
}

// a curve from a place left one way to a place come to another way
road_network::Piece curveBetween(glm::dvec2 const &Start, glm::dvec2 const &Leaving, glm::dvec2 const &End, glm::dvec2 const &Coming)
{
	auto const third{glm::distance(Start, End) / 3.0};
	return {Start, Leaving * third, -Coming * third, End};
}

// the run starting at the anchor: its first piece led anew from there, or one put before it
void tie(std::vector<road_network::Section> &Sections, Anchor const &To)
{
	auto &pieces{Sections.front().pieces};
	glm::dvec2 const at{To.at.x, To.at.z};
	auto const &first{pieces.front()};
	if (glm::dot(first.start - at, To.away) > 2.0)
	{
		auto const leaving{glm::length(first.control1) > 1e-6 ? glm::normalize(first.control1) : glm::normalize(first.end - first.start)};
		pieces.insert(pieces.begin(), curveBetween(at, To.away, first.start, leaving));
		return;
	}
	pieces.front() = curveBetween(at, To.away, first.end, wayOut(first));
}

void turnRound(std::vector<road_network::Section> &Sections)
{
	std::ranges::reverse(Sections);
	for (auto &section : Sections)
	{
		std::ranges::reverse(section.pieces);
		for (auto &piece : section.pieces)
			piece = turnedRound(piece);
	}
}

} // namespace

// lays the roads within a rectangle: what it makes goes to the record of the laying
class MapRoadLayer
{
  public:
	// Under: the ground of a place where the road of that number goes under a bridge, false where it doesn't
	MapRoadLayer(std::function<bool(glm::dvec2 const &, double &)> Height, std::function<bool(glm::dvec2 const &, std::size_t, double &)> Under, double const Offset, std::vector<road_data::Road const *> Roads, editor_road::record &Record)
	    : m_height{std::move(Height)}, m_under{std::move(Under)}, m_offset{Offset}, m_roads{std::move(Roads)}, m_record{Record}
	{
	}

	struct Note
	{
		std::string text;
		glm::dvec2 at;
	};
	// what's told to the player
	std::vector<Note> const &Notes() const { return m_notes; }
	std::span<road_node const *const> Made() const { return m_made; }
	// how many junctions were made, and m of road
	std::size_t Junctions() const { return m_junctionsMade; }
	double Length() const { return m_length; }

	void Lay(road_network::Network const &Plan)
	{
		makeJunctions(Plan);
		for (auto const &run : Plan.runs)
			layRun(run);
		if (false == m_states.empty())
			m_made = editor_road::create(m_states);
		m_record.roads_created.insert(m_record.roads_created.end(), m_made.begin(), m_made.end());
	}

  private:
	double groundAt(glm::dvec2 const &Plan, double const Otherwise) const
	{
		double height{Otherwise};
		return m_height(Plan, height) ? height + m_offset : Otherwise;
	}

	void makeJunctions(road_network::Network const &Plan)
	{
		std::vector<junction_node::state> states;
		for (auto const &planned : Plan.junctions)
		{
			junction_node::state state;
			auto const height{groundAt(planned.centre, 0.0)};
			state.centre = {planned.centre.x, height, planned.centre.y};
			auto const *main{m_roads[planned.arms.front().road]};
			for (auto const &arm : planned.arms)
			{
				auto const &about{*m_roads[arm.road]};
				if (importanceOf(about) > importanceOf(*main))
					main = &about;
				// on a slope the junction leans with it, but no more than a junction may
				auto const reach{glm::distance(arm.at, planned.centre)};
				auto const rise{std::clamp(groundAt(arm.at, height) - height, -steepestArm * reach, steepestArm * reach)};
				auto const road{stateOf(about)};
				junction_node::arm_data data;
				data.position = {arm.at.x, height + rise, arm.at.y};
				data.direction = arm.outwards;
				data.incoming = road.forward;
				data.outgoing = road.forward;
				data.width = road.lanewidth;
				state.arms.push_back(data);
			}
			auto const look{stateOf(*main)};
			state.surface = look.surface;
			state.texturelength = look.texturelength;
			state.markings = look.markings;
			state.normalize();
			states.push_back(std::move(state));
		}
		if (states.empty())
			return;
		auto const created{editor_road::create(states)};
		m_junctions = created;
		m_junctionsMade = created.size();
		m_record.junctions_created.insert(m_record.junctions_created.end(), created.begin(), created.end());
	}

	std::optional<Anchor> anchorOf(road_network::RunEnd const &End, road_data::Road const &About)
	{
		if (End.kind == EndKind::junction)
		{
			auto const &junction{m_junctions[End.junction]->definition()};
			auto const &arm{*std::ranges::min_element(junction.arms, {}, [&End](junction_node::arm_data const &Arm) { return glm::distance(glm::dvec2{Arm.position.x, Arm.position.z}, End.at); })};
			auto const reach{std::max(0.1, glm::distance(glm::dvec2{arm.position.x, arm.position.z}, glm::dvec2{junction.centre.x, junction.centre.z}))};
			return Anchor{arm.position, arm.direction, (arm.position.y - junction.centre.y) / reach, true};
		}
		if (End.kind == EndKind::loose)
			return std::nullopt;
		glm::dvec3 const place{End.at.x, groundAt(End.at, 0.0), End.at.y};
		if (auto const goesOn{editor_road::find_end(place, 0.5 * About.width + edgeReach)}; goesOn.valid() && goesOn.half == 0)
			return fromEnd(goesOn, About);
		if (End.kind == EndKind::edge)
			return std::nullopt;
		return ledOut(place, End.away, About);
	}

	// going on from a road which ends there
	std::optional<Anchor> fromEnd(editor_road::loose_end const &End, road_data::Road const &About)
	{
		glm::dvec2 const away{End.outwards.x, End.outwards.z};
		auto const flat{std::max(1e-6, glm::length(away))};
		auto lanes{End.forward};
		if (End.road != nullptr)
			lanes = End.road->definition().lanes_at(End.atend ? 1 : 0, true);
		if (lanes != lanesOf(About))
			m_notes.push_back({STR_C("The road there has another number of lanes: join them by hand"), {End.position.x, End.position.z}});
		return Anchor{End.position, away / flat, End.outwards.y / flat, true};
	}

	// led out of a road which goes on through the place, or out of a junction
	std::optional<Anchor> ledOut(glm::dvec3 const &Place, glm::dvec2 const &Away, road_data::Road const &About)
	{
		auto const look{stateOf(About)};
		editor_road::branch branch;
		std::string error;
		auto good{false};
		if (auto *junction{editor_road::nearest_junction(Place)}; junction != nullptr)
			good = editor_road::branch_from(*junction, Away, look.backward, look.forward, look.lanewidth, look.surfacetype, branch, error);
		else if (auto *road{editor_road::nearest(Place, 1.0)}; road != nullptr)
			good = editor_road::branch_from(*road, editor_road::nearest_parameter(road->definition(), Place), Away, look.backward, look.forward, look.lanewidth, look.surfacetype, branch, error);
		auto const *const junction{good ? editor_road::carry_out(branch, m_record) : nullptr};
		if (junction == nullptr)
		{
			m_notes.push_back({STR_C("Not joined with the road there: ") + (error.empty() ? std::string{STR_C("there's none to join")} : STR(error)), {Place.x, Place.z}});
			return std::nullopt;
		}
		++m_junctionsMade;
		auto const &arm{junction->definition().arms[branch.arm]};
		return Anchor{arm.position, arm.direction, 0.0, true};
	}

	void layRun(road_network::Run const &Run)
	{
		auto sections{Run.sections};
		if (std::ranges::any_of(sections, [](road_network::Section const &Section) { return Section.pieces.empty(); }))
			std::erase_if(sections, [](road_network::Section const &Section) { return Section.pieces.empty(); });
		if (sections.empty())
			return;
		std::array const anchors{anchorOf(Run.ends[0], *m_roads[sections.front().road]), anchorOf(Run.ends[1], *m_roads[sections.back().road])};
		if (anchors[0].has_value() && Run.ends[0].kind != EndKind::junction)
			tie(sections, *anchors[0]);
		if (anchors[1].has_value() && Run.ends[1].kind != EndKind::junction)
		{
			turnRound(sections);
			tie(sections, *anchors[1]);
			turnRound(sections);
		}
		auto parts{partsOf(sections)};
		if (false == setHeights(parts, anchors))
		{
			m_notes.emplace_back(STR_C("Left out: there's no terrain under the road"), sections.front().pieces.front().start);
			return;
		}
		for (auto const &part : parts)
		{
			auto state{stateOf(*m_roads[part.road])};
			state.axis = part.axis;
			state.taper[0] = part.taper;
			state.normalize();
			m_length += editor_road::planar_length(part.axis);
			m_states.push_back(std::move(state));
		}
	}

	std::vector<Part> partsOf(std::vector<road_network::Section> const &Sections) const
	{
		std::vector<Part> parts;
		for (auto const &section : Sections)
		{
			std::vector<segment_data> pieces;
			std::ranges::transform(section.pieces, std::back_inserter(pieces), segmentOf);
			auto const first{parts.size()};
			for (auto &piece : editor_road::refine(pieces, pieceLength))
				parts.emplace_back(std::move(piece), section.road);
			if (section.startWidth > 0.0 && first < parts.size())
				parts[first].taper = static_cast<float>(section.startWidth / m_roads[section.road]->width);
		}
		return parts;
	}

	// returns: false where the terrain is nowhere under the road
	bool setHeights(std::vector<Part> &Parts, std::array<std::optional<Anchor>, 2> const &Anchors) const
	{
		auto const count{Parts.size()};
		std::vector heights(count + 1, 0.0);
		std::vector<char> known(count + 1, 0);
		auto const point = [&Parts, count](std::size_t const Index) {
			auto const &place{Index < count ? Parts[Index].axis.points[segment_data::point::start] : Parts[count - 1].axis.points[segment_data::point::end]};
			return glm::dvec2{place.x, place.z};
		};
		for (std::size_t i = 0; i <= count; ++i)
		{
			// a bridge goes straight from one end of it to the other
			auto const over{i > 0 && i < count && m_roads[Parts[i - 1].road]->raised && m_roads[Parts[i].road]->raised};
			if (double height{0.0}; false == over && (m_under(point(i), Parts[std::min(i, count - 1)].road, height) || m_height(point(i), height)))
			{
				heights[i] = height + m_offset;
				known[i] = 1;
			}
		}
		for (std::size_t side = 0; side < 2; ++side)
			if (Anchors[side].has_value())
			{
				heights[side == 0 ? 0 : count] = Anchors[side]->at.y;
				known[side == 0 ? 0 : count] = 1;
			}
		if (std::ranges::find(known, 1) == known.end())
			return false;
		bridgeGaps(Parts, heights, known);
		std::vector<segment_data> pieces;
		for (auto const &part : Parts)
			pieces.push_back(part.axis);
		auto const first{Anchors[0].has_value() ? Anchors[0]->grade : 0.0};
		auto const last{Anchors[1].has_value() ? -Anchors[1]->grade : 0.0};
		editor_road::profile(pieces, heights, Anchors[0].has_value() ? &first : nullptr, Anchors[1].has_value() ? &last : nullptr);
		for (std::size_t i = 0; i < count; ++i)
			Parts[i].axis = pieces[i];
		return true;
	}

	// the heights which aren't known from the ones on both sides, evenly along the road
	static void bridgeGaps(std::vector<Part> const &Parts, std::vector<double> &Heights, std::vector<char> const &Known)
	{
		std::vector stations(Heights.size(), 0.0);
		for (std::size_t i = 1; i < stations.size(); ++i)
			stations[i] = stations[i - 1] + editor_road::planar_length(Parts[i - 1].axis);
		auto before{road_network::none};
		for (std::size_t i = 0; i < Heights.size(); ++i)
		{
			if (Known[i] == 0)
				continue;
			for (auto gap{before == road_network::none ? std::size_t{0} : before + 1}; gap < i; ++gap)
				Heights[gap] = before == road_network::none ? Heights[i] : std::lerp(Heights[before], Heights[i], (stations[gap] - stations[before]) / std::max(0.01, stations[i] - stations[before]));
			before = i;
		}
		for (auto gap{before + 1}; gap < Heights.size(); ++gap)
			Heights[gap] = Heights[before];
	}

	std::function<bool(glm::dvec2 const &, double &)> m_height; // of the terrain
	std::function<bool(glm::dvec2 const &, std::size_t, double &)> m_under;
	double m_offset;
	std::vector<road_data::Road const *> m_roads;
	editor_road::record &m_record;
	std::vector<junction_node *> m_junctions;
	std::vector<road_node::state> m_states;
	std::vector<Note> m_notes;
	std::vector<road_node *> m_made;
	std::size_t m_junctionsMade{0};
	double m_length{0.0};
};

namespace
{

char const *textOf(road_network::Fault const What)
{
	using enum road_network::Fault;
	switch (What)
	{
	case crowded:
		return STR_C("More than four roads meet: one ends before the junction");
	case sharp:
		return STR_C("Two roads part at too sharp an angle: one ends before the junction");
	case shortRoad:
		return STR_C("Left out: too short for a road between its junctions");
	default:
		return STR_C("A bend tighter than the road should have");
	}
}

// what was made and taken out again within one step isn't there before it nor after it
template <typename Node_, typename State_>
void settleRecord(std::vector<Node_ *> &Created, std::vector<Node_ *> &Removed, std::vector<std::pair<Node_ *, State_>> &Changed)
{
	std::erase_if(Changed, [&Created](auto const &Entry) { return std::ranges::find(Created, Entry.first) != Created.end(); });
	auto const passing = [&Created, &Removed](Node_ *Node) { return std::ranges::find(Created, Node) != Created.end() && std::ranges::find(Removed, Node) != Removed.end(); };
	std::vector<Node_ *> gone;
	std::ranges::copy_if(Created, std::back_inserter(gone), passing);
	auto const isGone = [&gone](Node_ *Node) { return std::ranges::find(gone, Node) != gone.end(); };
	std::erase_if(Created, isGone);
	std::erase_if(Removed, isGone);
}

} // namespace

void MapImport::startLaying()
{
	m_remarks.clear();
	m_status.clear();
	if (std::string reason; false == editor_road::available(&reason))
	{
		m_status = STR(reason);
		return;
	}
	Laying laying;
	if (m_scope == Scope::whole)
		for (auto const &key : m_chunks)
		{
			auto const corner{heightmap::chunk_corner(key)};
			laying.waiting.emplace_back(corner, corner + heightmap::chunk_size);
		}
	else
		laying.waiting.push_back(m_readFor);
	laying.all = laying.waiting.size();
	m_laying = std::move(laying);
}

void MapImport::layNext()
{
	if (m_laying->waiting.empty())
	{
		finishLaying();
		return;
	}
	auto const next{m_laying->waiting.front()};
	m_laying->waiting.pop_front();
	layRoads(next);
}

bool MapImport::bridgeLaid(glm::dvec3 const &Place, std::vector<glm::dvec2> const &Bridge) const
{
	double constexpr storey{3.0}; // m over the ground: a road higher than that is on a bridge
	double constexpr sky{10000.0};
	if (auto const over{Place + glm::dvec3{0.0, storey + sky, 0.0}}; editor_road::nearest(over, 0.0, sky) != nullptr || editor_road::nearest_junction(over, sky) != nullptr)
		return true;
	// near the ground it's a low bridge or the end of one, or a street the bridge goes over
	if (auto const *junction{editor_road::nearest_junction(Place, storey)}; junction != nullptr)
	{
		auto const &centre{junction->definition().centre};
		if (std::ranges::any_of(Bridge, [&centre](glm::dvec2 const &Point) { return glm::distance(Point, glm::dvec2{centre.x, centre.z}) < storey; }))
			return true;
	}
	auto const *road{editor_road::nearest(Place, 0.0, storey)};
	if (road == nullptr)
		return false;
	auto const &state{road->definition()};
	auto const at{state.point(editor_road::nearest_parameter(state, Place))};
	std::vector<std::vector<glm::dvec2> const *> streets;
	for (auto const &other : m_roads)
		if (false == other.about.raised)
			streets.push_back(&other.axis);
	return false == road_network::IsStreet({at.x, at.z}, Bridge, streets);
}

void MapImport::layRoads(Rectangle const &Within)
{
	std::vector<road_network::Road> planned;
	std::vector<road_data::Road const *> about;
	std::vector<std::vector<glm::dvec2> const *> axes;
	for (auto const &road : m_roads)
		if (road.about.raised || nearRectangle(road.axis, Within)) // a bridge is laid whole, all of its parts are needed
		{
			planned.push_back(plannedOf(road.about, road.axis, road.wanted));
			about.push_back(&road.about);
			axes.push_back(&road.axis);
		}
	auto const height = [this](glm::dvec2 const &Plan, double &Height) { return m_editor.height(Plan, true, Height); };
	road_network::Ground ground;
	ground.within = Within;
	auto const under = [this, &axes](glm::dvec2 const &Plan, std::size_t const Road, double &Height) { return underBridge(Plan, *axes[Road]) && m_editor.groundUnder(Plan, Height); };
	ground.laid = [this, &height, &under, &about, &axes](glm::dvec2 const &Plan, std::size_t const Road) {
		double level{0.0};
		if (false == under(Plan, Road, level) && false == height(Plan, level))
			return false;
		glm::dvec3 const place{Plan.x, level, Plan.y};
		if (about[Road]->raised)
			return bridgeLaid(place, *axes[Road]);
		return editor_road::nearest(place, 0.0) != nullptr || editor_road::nearest_junction(place) != nullptr;
	};
	auto const plan{road_network::Plan(planned, ground)};
	MapRoadLayer layer{height, under, static_cast<double>(m_editor.roadOffset()), std::move(about), m_laying->record};
	layer.Lay(plan);
	m_laying->pieces += layer.Made().size();
	m_laying->junctions += layer.Junctions();
	m_laying->length += layer.Length();
	for (auto const &found : plan.remarks)
		remark(textOf(found.what), found.at);
	for (auto const &[text, at] : layer.Notes())
		remark(text, at);
	noteCrossings(layer.Made());
}

// where the rails run across a road just laid
void MapImport::noteCrossings(std::span<road_node const *const> const Roads)
{
	for (auto const *road : Roads)
	{
		auto const &state{road->definition()};
		glm::dvec3 middle{0.0};
		if (double half{0.0}; false == editor_road::rails_across(*road, state.point(0.5), 0.5 * state.length() + 1.0, middle, half))
			continue;
		glm::dvec2 const at{middle.x, middle.z};
		// several pieces across one group of tracks are one crossing
		if (std::ranges::any_of(m_remarks, [&at](Remark const &Other) { return Other.crossing && glm::distance(Other.at, at) < 30.0; }))
			continue;
		m_remarks.emplace_back(STR_C("Crosses the tracks: put a level crossing or a viaduct there"), at, true);
	}
}

void MapImport::finishLaying()
{
	auto laying{std::move(*m_laying)};
	m_laying.reset();
	auto &record{laying.record};
	settleRecord(record.roads_created, record.roads_removed, record.roads);
	settleRecord(record.junctions_created, record.junctions_removed, record.junctions);
	m_status = laying.pieces == 0 ? std::string{STR_C("Nothing to lay: the roads picked are there already, or none of them goes through the area")} :
	                                format(STR_C("Laid %.2f km of roads in %zu pieces, with %zu junctions. Ctrl+Z takes it back"), laying.length / 1000.0, laying.pieces, laying.junctions);
	WriteLog("Editor: " + m_status);
	if (false == record.empty())
		m_editor.keepRoads(std::move(record));
}
