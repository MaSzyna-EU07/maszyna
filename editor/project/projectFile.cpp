/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "editor/project/projectFile.hpp"
#include "editor/layout/layoutTurnout.hpp"
#include "world/worldsourcebinary.h"

#include <algorithm>
#include <array>
#include <charconv>
#include <cmath>
#include <format>
#include <system_error>
#include <utility>

namespace project
{

namespace
{

using layout::line_id;
using layout::node_id;
using layout::turnout_id;
using layout::vertex_id;
using world_source_binary::FieldReader;
using world_source_binary::FieldWriter;

// the values of the enumerations as the file numbers them, by their place here: a new one goes to the end
constexpr std::array profiles{norms::profile_id::plk, norms::profile_id::tsi, norms::profile_id::en13803, norms::profile_id::ch};
constexpr std::array traffics{norms::traffic::passenger, norms::traffic::mixed, norms::traffic::freight};
constexpr std::array track_kinds{norms::track_kind::main, norms::track_kind::side};
constexpr std::array transitions{layout::transition_shape::clothoid, layout::transition_shape::cubic_parabola, layout::transition_shape::bloss};
constexpr std::array ramps{layout::ramp_shape::linear, layout::ramp_shape::bloss};
constexpr std::array line_ends{layout::line_end::start, layout::line_end::end};
constexpr std::array signs{1, -1};
// never handed out: the one after it would be 0, none
constexpr std::uint32_t last_id{0xffffffffu};
constexpr std::array<std::string_view, 2> generated_kinds{"track", "switch"};

// the fields written: those of world_source_binary, and the values above by their numbers
class writer : public FieldWriter
{
  public:
	template <typename Values, typename Value>
	void choice(Values const &Among, Value const &Chosen)
	{
		U8(static_cast<std::uint8_t>(std::ranges::find(Among, Chosen) - Among.begin()));
	}
	void flag(bool const Value) { U8(Value ? 1 : 0); }
	void count(std::size_t const Value) { U32(static_cast<std::uint32_t>(Value)); }
	template <typename Id>
	void id(Id const Value)
	{
		U32(layout::number(Value));
	}
	void reals(std::initializer_list<double> const Values)
	{
		for (auto const value : Values)
			F64(value);
	}
};

// the fields read back; the first one which can't be is the error, and all after it is empty
class reader
{
  public:
	explicit reader(std::string_view const Fields) : m_fields{Fields} {}

	bool failed() const { return false == m_error.empty() || m_fields.Failed(); }
	bool done() const { return m_fields.Done(); }
	std::string error() const { return m_error.empty() ? std::string{"the fields end too early"} : m_error; }
	void fail(std::string Error)
	{
		if (m_error.empty())
			m_error = std::move(Error);
	}

	std::uint32_t whole() { return m_fields.U32(); }
	std::uint64_t sum() { return m_fields.U64(); }
	std::string text() { return std::string{m_fields.Text()}; }
	double real(std::string_view const What)
	{
		if (auto const value{m_fields.F64()}; std::isfinite(value))
			return value;
		fail(std::format("{} isn't a number", What));
		return 0.0;
	}
	template <typename Id>
	Id id()
	{
		auto const value{m_fields.U32()};
		if (value == last_id)
			fail("an identifier past the last one there can be");
		return static_cast<Id>(value);
	}
	template <typename Values>
	auto choice(std::string_view const What, Values const &Among)
	{
		auto const chosen{m_fields.U8()};
		if (chosen < Among.size())
			return Among[chosen];
		fail(std::format("{} {} isn't known", What, chosen));
		return Among.front();
	}
	bool flag(std::string_view const What) { return choice(What, std::array{false, true}); }
	// a list: its count, then each of it by Read, until the fields end
	template <typename Action>
	void list(Action const &Read)
	{
		auto const count{m_fields.U32()};
		for (std::uint32_t i = 0; i < count && false == failed(); ++i)
			Read();
	}

  private:
	FieldReader m_fields;
	std::string m_error;
};

bool same_areas(norms::area_map const &A, norms::area_map const &B)
{
	if (A.scenery != B.scenery || A.lines != B.lines || A.areas.size() != B.areas.size())
		return false;
	for (std::size_t i = 0; i < A.areas.size(); ++i)
	{
		auto const &a{A.areas[i]};
		auto const &b{B.areas[i]};
		if (a.name != b.name || a.profile != b.profile || a.outline.size() != b.outline.size())
			return false;
		for (std::size_t p = 0; p < a.outline.size(); ++p)
			if (a.outline[p].x != b.outline[p].x || a.outline[p].z != b.outline[p].z)
				return false;
	}
	return true;
}

// --- each part of the project, written and read side by side ---

void write_setup(writer &Out, std::optional<project_setup::setup> const &Setup)
{
	Out.flag(Setup.has_value());
	if (false == Setup.has_value())
		return;
	Out.choice(profiles, Setup->profile);
	Out.F64(Setup->speed);
	Out.choice(traffics, Setup->traffic);
	Out.choice(track_kinds, Setup->track);
	Out.count(static_cast<std::size_t>(Setup->gauge));
	Out.Text(Setup->rail);
	Out.Text(Setup->rails);
	Out.Text(Setup->ballast);
}

std::optional<project_setup::setup> read_setup(reader &In)
{
	if (false == In.flag("the assumptions"))
		return std::nullopt;
	project_setup::setup result;
	result.profile = In.choice("the profile", profiles);
	result.speed = In.real("the speed of the assumptions");
	result.traffic = In.choice("the traffic", traffics);
	result.track = In.choice("the kind of the track", track_kinds);
	auto const gauge{In.whole()};
	if (std::ranges::find(project_setup::gauges, static_cast<int>(gauge)) == project_setup::gauges.end())
		In.fail(std::format("the gauge {} isn't known", gauge));
	result.gauge = static_cast<int>(gauge);
	result.rail = In.text();
	result.rails = In.text();
	result.ballast = In.text();
	return result;
}

void write_areas(writer &Out, norms::area_map const &Areas)
{
	Out.choice(profiles, Areas.scenery);
	Out.count(Areas.areas.size());
	for (auto const &area : Areas.areas)
	{
		Out.Text(area.name);
		Out.choice(profiles, area.profile);
		Out.count(area.outline.size());
		for (auto const &point : area.outline)
			Out.reals({point.x, point.z});
	}
	Out.count(Areas.lines.size());
	for (auto const &[name, profile] : Areas.lines)
	{
		Out.Text(name);
		Out.choice(profiles, profile);
	}
}

void read_areas(reader &In, norms::area_map &Areas)
{
	Areas.scenery = In.choice("the profile of the scenery", profiles);
	In.list([&In, &Areas]() {
		norms::area area;
		area.name = In.text();
		area.profile = In.choice("the profile of an area", profiles);
		In.list([&In, &area]() {
			norms::plan_point point;
			point.x = In.real("x of an area");
			point.z = In.real("z of an area");
			area.outline.push_back(point);
		});
		Areas.areas.push_back(std::move(area));
	});
	In.list([&In, &Areas]() {
		auto name{In.text()};
		auto const profile{In.choice("the profile of a line", profiles)};
		Areas.lines.emplace_back(std::move(name), profile);
	});
}

void write_node(writer &Out, layout::node const &Node)
{
	Out.id(Node.id);
	Out.reals({Node.position.x, Node.position.y, Node.position.z, Node.heading.x, Node.heading.y, Node.curvature, Node.cant, Node.grade});
	Out.count(Node.ends.size());
	for (auto const &end : Node.ends)
	{
		Out.id(end.line);
		Out.choice(line_ends, end.end);
		Out.choice(signs, end.sense);
	}
}

layout::node read_node(reader &In)
{
	layout::node result;
	result.id = In.id<node_id>();
	for (auto *value : {&result.position.x, &result.position.y, &result.position.z, &result.heading.x, &result.heading.y, &result.curvature, &result.cant, &result.grade})
		*value = In.real("a value of a node");
	In.list([&In, &result]() {
		layout::end_ref end;
		end.line = In.id<line_id>();
		end.end = In.choice("the end of a line", line_ends);
		end.sense = In.choice("the sense of an end", signs);
		result.ends.push_back(end);
	});
	return result;
}

void write_line(writer &Out, layout::line const &Line)
{
	Out.id(Line.id);
	Out.id(Line.start);
	Out.id(Line.end);
	Out.id(Line.turnout);
	Out.reals({Line.category.vmax, Line.category.vmin, Line.category.load});
	Out.choice(traffics, Line.category.kind);
	Out.choice(track_kinds, Line.category.track);
	Out.count(Line.category.features);
	Out.flag(Line.profile.has_value());
	if (Line.profile.has_value())
		Out.choice(profiles, *Line.profile);
	Out.F64(Line.chainage_start);
	Out.choice(transitions, Line.shape.transition);
	Out.choice(ramps, Line.shape.ramp);
	Out.flag(Line.start_continues);
	Out.flag(Line.end_continues);
	Out.count(Line.shape.vertices.size());
	for (auto const &vertex : Line.shape.vertices)
	{
		Out.id(vertex.id);
		Out.reals({vertex.point.x, vertex.point.y, vertex.radius, vertex.transition_in, vertex.transition_out, vertex.cant});
	}
	Out.count(Line.shape.grades.size());
	for (auto const &grade : Line.shape.grades)
		Out.reals({grade.chainage, grade.elevation, grade.vertical_radius});
	Out.count(Line.hard_splits.size());
	for (auto const &split : Line.hard_splits)
	{
		Out.F64(split.chainage);
		Out.Text(split.track.name);
		Out.flag(split.track.reversed);
		Out.flag(split.track.continued);
		Out.Text(split.track.surface);
		Out.Text(split.track.attributes);
	}
}

layout::hard_split read_split(reader &In, layout::line const &Line)
{
	layout::hard_split result;
	result.chainage = In.real("the chainage of an old track");
	result.track.name = In.text();
	result.track.reversed = In.flag("the direction of an old track");
	result.track.continued = In.flag("the continuation of an old track");
	result.track.surface = In.text();
	result.track.attributes = In.text();
	// the joints along the line in their order: the generator looks them up so
	if (result.chainage < 0.0 || (false == Line.hard_splits.empty() && result.chainage < Line.hard_splits.back().chainage))
		In.fail(std::format("the old track {} at {} m is off the line, or out of the order of the ones before it", result.track.name, result.chainage));
	return result;
}

layout::line read_line(reader &In)
{
	layout::line result;
	result.id = In.id<line_id>();
	result.start = In.id<node_id>();
	result.end = In.id<node_id>();
	result.turnout = In.id<turnout_id>();
	for (auto *value : {&result.category.vmax, &result.category.vmin, &result.category.load})
		*value = In.real("a value of the class of a line");
	result.category.kind = In.choice("the traffic", traffics);
	result.category.track = In.choice("the kind of the track", track_kinds);
	result.category.features = In.whole();
	if (In.flag("the profile of a line"))
		result.profile = In.choice("the profile of a line", profiles);
	result.chainage_start = In.real("the chainage of a line");
	result.shape.transition = In.choice("the transition", transitions);
	result.shape.ramp = In.choice("the ramp", ramps);
	result.start_continues = In.flag("the continuation of a line");
	result.end_continues = In.flag("the continuation of a line");
	In.list([&In, &result]() {
		layout::vertex vertex;
		vertex.id = In.id<vertex_id>();
		if (vertex.id == vertex_id::none)
			In.fail("a vertex numbered 0");
		for (auto *value : {&vertex.point.x, &vertex.point.y, &vertex.radius, &vertex.transition_in, &vertex.transition_out, &vertex.cant})
			*value = In.real("a value of a vertex");
		result.shape.vertices.push_back(vertex);
	});
	In.list([&In, &result]() {
		layout::grade_break grade;
		grade.chainage = In.real("the chainage of a grade break");
		grade.elevation = In.real("the elevation of a grade break");
		grade.vertical_radius = In.real("the vertical radius");
		result.shape.grades.push_back(grade);
	});
	In.list([&In, &result]() { result.hard_splits.push_back(read_split(In, result)); });
	return result;
}

void write_turnout(writer &Out, layout::turnout const &Turnout)
{
	Out.id(Turnout.id);
	Out.Text(Turnout.type);
	Out.choice(signs, Turnout.hand);
	Out.choice(signs, Turnout.direction);
	for (auto const node : {Turnout.start, Turnout.main_end, Turnout.diverging_end, Turnout.second, Turnout.diverging2_end, Turnout.cross_start, Turnout.cross_end})
		Out.id(node);
	for (auto const line : {Turnout.main, Turnout.diverging, Turnout.main2, Turnout.diverging2, Turnout.crossing})
		Out.id(line);
	Out.reals({Turnout.chainage, Turnout.main_radius, Turnout.diverging_radius, Turnout.cant, Turnout.speed_main, Turnout.speed_diverging, Turnout.velocity});
	Out.flag(Turnout.movable);
}

layout::turnout read_turnout(reader &In)
{
	layout::turnout result;
	result.id = In.id<turnout_id>();
	result.type = In.text();
	result.hand = In.choice("the hand of a turnout", signs);
	result.direction = In.choice("the direction of a turnout", signs);
	for (auto *node : {&result.start, &result.main_end, &result.diverging_end, &result.second, &result.diverging2_end, &result.cross_start, &result.cross_end})
		*node = In.id<node_id>();
	for (auto *line : {&result.main, &result.diverging, &result.main2, &result.diverging2, &result.crossing})
		*line = In.id<line_id>();
	for (auto *value : {&result.chainage, &result.main_radius, &result.diverging_radius, &result.cant, &result.speed_main, &result.speed_diverging, &result.velocity})
		*value = In.real("a value of a turnout");
	result.movable = In.flag("the movable frog");
	result.type = layout::type_as_laid(result);
	return result;
}

void write_anchor(writer &Out, layout::anchor const &Anchor)
{
	Out.count(Anchor.id);
	Out.Text(Anchor.kind);
	Out.Text(Anchor.name);
	Out.Text(Anchor.key);
	Out.U8(static_cast<std::uint8_t>(Anchor.group));
	Out.reals({Anchor.location.x, Anchor.location.y, Anchor.location.z, Anchor.yaw});
	Out.id(Anchor.line);
	Out.reals({Anchor.at.chainage, Anchor.at.offset, Anchor.at.height, Anchor.turn, Anchor.confidence});
	Out.count(Anchor.points.size());
	for (auto const &point : Anchor.points)
		Out.reals({point.chainage, point.offset, point.height});
	Out.count(Anchor.poles.size());
	for (auto const pole : Anchor.poles)
		Out.count(pole);
	Out.count(Anchor.reasons.size());
	for (auto const &reason : Anchor.reasons)
		Out.Text(reason);
}

layout::anchor read_anchor(reader &In)
{
	layout::anchor result;
	result.id = In.whole();
	result.kind = In.text();
	result.name = In.text();
	result.key = In.text();
	std::array<infra::category, static_cast<std::size_t>(infra::category::environment) + 1> categories{};
	for (std::size_t i = 0; i < categories.size(); ++i)
		categories[i] = static_cast<infra::category>(i);
	result.group = In.choice("the category of an anchor", categories);
	for (auto *value : {&result.location.x, &result.location.y, &result.location.z, &result.yaw})
		*value = In.real("the place of an anchor");
	result.line = In.id<line_id>();
	for (auto *value : {&result.at.chainage, &result.at.offset, &result.at.height, &result.turn, &result.confidence})
		*value = In.real("the place of an anchor along its line");
	In.list([&In, &result]() {
		layout::anchor_point point;
		for (auto *value : {&point.chainage, &point.offset, &point.height})
			*value = In.real("a point of an anchor");
		result.points.push_back(point);
	});
	In.list([&In, &result]() { result.poles.push_back(In.whole()); });
	In.list([&In, &result]() { result.reasons.push_back(In.text()); });
	return result;
}

void write_generated(writer &Out, document const &Project)
{
	Out.count(Project.generated.size());
	for (auto const &node : Project.generated)
	{
		Out.choice(generated_kinds, std::string_view{node.kind});
		Out.Text(node.name);
		Out.id(node.line);
		Out.Text(node.file);
		Out.U64(node.sum);
	}
	Out.count(Project.hand_changed.size());
	for (auto const id : Project.hand_changed)
		Out.id(id);
}

void read_generated(reader &In, document &Project)
{
	In.list([&In, &Project]() {
		generated_node node;
		node.kind = std::string{In.choice("the kind of a generated node", generated_kinds)};
		node.name = In.text();
		node.line = In.id<line_id>();
		node.file = In.text();
		node.sum = In.sum();
		Project.generated.push_back(std::move(node));
	});
	In.list([&In, &Project]() { Project.hand_changed.insert(In.id<line_id>()); });
}

void write_legacy(writer &Out, std::vector<legacy_record> const &Records)
{
	Out.count(Records.size());
	for (auto const &record : Records)
	{
		Out.U8(static_cast<std::uint8_t>(record.mark));
		Out.Text(record.file);
		Out.id(record.line);
		Out.Text(record.why);
		Out.count(record.lines.size());
		for (auto const &line : record.lines)
			Out.Text(line);
	}
}

std::vector<legacy_record> read_legacy(reader &In)
{
	std::vector<legacy_record> result;
	In.list([&In, &result]() {
		legacy_record record;
		std::array<char, 128> letters{};
		for (auto const mark : std::string_view{"abcdefghijklmnopqrstuvwxyz"})
			letters[static_cast<std::size_t>(mark)] = mark;
		record.mark = In.choice("the mark of a record", letters);
		if (record.mark == '\0')
			In.fail("a record without the letter of its mark");
		record.file = In.text();
		record.line = In.id<line_id>();
		record.why = In.text();
		In.list([&In, &record]() { record.lines.push_back(In.text()); });
		result.push_back(std::move(record));
	});
	return result;
}

// the nodes, the lines and the turnouts, each identifier once
void read_network(reader &In, layout::network const &Network, layout::transaction &Change)
{
	auto const add = [&In, &Network, &Change](std::string_view const What, auto Item) {
		if (In.failed())
			return;
		if (layout::number(Item.id) == 0u)
			In.fail(std::format("a {} numbered 0", What));
		else if (Network.find(Item.id) != nullptr)
			In.fail(std::format("{} {} given twice", What, layout::number(Item.id)));
		else
			Change.add(std::move(Item));
	};
	In.list([&In, &add]() { add("node", read_node(In)); });
	In.list([&In, &add]() { add("line", read_line(In)); });
	In.list([&In, &add]() { add("turnout", read_turnout(In)); });
}

// the tracks of the turnout there and its, its legs there, the tracks it lays itself between its legs
bool whole_turnout(layout::network const &Network, layout::turnout const &Turnout)
{
	auto const held = [&](node_id const Node) { return Node == node_id::none || Network.find(Node) != nullptr; };
	auto const between = [&](line_id const Track, node_id const From, node_id const To) {
		auto const *track{Network.find(Track)};
		return Track == line_id::none || (track != nullptr && track->start == From && track->end == To);
	};
	auto const tracks{layout::tracks_of(Turnout)};
	if (Network.find(Turnout.main) == nullptr || (Turnout.diverging == line_id::none && Turnout.crossing == line_id::none))
		return false;
	if (false == std::ranges::all_of(tracks, [&](line_id const Track) { return Network.find(Track) != nullptr && Network.find(Track)->turnout == Turnout.id; }))
		return false;
	auto const slip{Turnout.crossing != line_id::none};
	// where the second track it lays starts: of a slip its crossing track, of a double switch its second switch, or the start of it all
	auto second{Turnout.second != node_id::none ? Turnout.second : Turnout.start};
	if (slip)
		second = Turnout.cross_start;
	return held(Turnout.start) && held(Turnout.main_end) && held(Turnout.diverging_end) && held(Turnout.second) && held(Turnout.diverging2_end) && held(Turnout.cross_start) &&
	       held(Turnout.cross_end) && between(Turnout.diverging, Turnout.start, slip ? Turnout.cross_end : Turnout.diverging_end) &&
	       between(Turnout.diverging2, second, Turnout.diverging2_end) && between(Turnout.crossing, Turnout.cross_start, Turnout.cross_end);
}

// true if the end of the line is held once by its node
bool held_once(layout::network const &Network, line_id const Id, layout::line const &Line, layout::line_end const End)
{
	auto const *at{Network.find(Line.node_at(End))};
	return at != nullptr && std::ranges::count_if(at->ends, [&](layout::end_ref const &Ref) { return Ref.line == Id && Ref.end == End; }) == 1;
}

// the lines and the nodes they end at, each of them of the other: the empty string, or what doesn't hold together
std::string check_ends(layout::network const &Network)
{
	for (auto const &[id, laid] : Network.lines())
		for (auto const end : line_ends)
			if (false == held_once(Network, id, laid, end))
				return std::format("line {}: its {} isn't held once by node {}", layout::number(id), end == layout::line_end::start ? "start" : "end", layout::number(laid.node_at(end)));
	for (auto const &[id, node] : Network.nodes())
		for (auto const &end : node.ends)
			if (auto const *owner{Network.find(end.line)}; owner == nullptr || owner->node_at(end.end) != id)
				return std::format("node {}: line {} doesn't end at it", layout::number(id), layout::number(end.line));
	return {};
}

// true if the turnout is there and has the track
bool laid_by(layout::network const &Network, turnout_id const Turnout, line_id const Track)
{
	auto const *turnout{Network.find(Turnout)};
	if (turnout == nullptr)
		return false;
	auto const tracks{layout::tracks_of(*turnout)};
	return std::ranges::find(tracks, Track) != tracks.end();
}

// what refers to what: the empty string, or what doesn't hold together
std::string check_links(layout::network const &Network)
{
	if (auto wrong{check_ends(Network)}; false == wrong.empty())
		return wrong;
	// the turnouts and their tracks, each of them of the other; the tracks it lays itself between its legs as written
	for (auto const &[id, turnout] : Network.turnouts())
		if (false == whole_turnout(Network, turnout))
			return std::format("turnout {}: its tracks or its legs aren't the ones written", layout::number(id));
	for (auto const &[id, laid] : Network.lines())
		if (laid.turnout != turnout_id::none && false == laid_by(Network, laid.turnout, id))
			return std::format("line {}: turnout {} hasn't it", layout::number(id), layout::number(laid.turnout));
	return {};
}

// the identifiers handed out, then the lines laid between their nodes and the tracks the turnouts lay; what can't be laid into notes
void lay(layout::network &network, layout::transaction &change, layout::network::handed_out const &handed, std::vector<std::string> &notes)
{
	// the identifiers: none handed out again, whatever the record of them says
	layout::network::handed_out last;
	for (auto const &[id, node] : network.nodes())
		last.node = std::max(last.node, layout::number(id));
	for (auto const &[id, laid] : network.lines())
	{
		last.line = std::max(last.line, layout::number(id));
		for (auto const &vertex : laid.shape.vertices)
			last.vertex = std::max(last.vertex, layout::number(vertex.id));
	}
	for (auto const &[id, turnout] : network.turnouts())
		last.turnout = std::max(last.turnout, layout::number(id));
	if (handed.node < last.node || handed.line < last.line || handed.vertex < last.vertex || handed.turnout < last.turnout)
		notes.emplace_back("the next identifiers written are lower than the ones in use, taken past them");
	network.hand_out(handed);
	network.hand_out(last);
	// the lines laid between their nodes as read; the tracks the turnouts lay themselves then, off their main tracks
	for (auto const &[id, laid] : network.lines())
	{
		if (layout::laid_by_turnout(network, id))
			continue;
		auto solved{layout::solve(laid.shape, network.condition(laid, layout::line_end::start), network.condition(laid, layout::line_end::end))};
		for (auto const &error : solved.errors)
			notes.push_back(std::format("line {}: {}", layout::number(id), error));
		change.change(id).solved = std::move(solved);
	}
	for (auto const &[id, turnout] : network.turnouts())
	{
		std::string why;
		auto const type{layout::turnout_type_of(turnout.type, &why)};
		if (false == type.has_value())
		{
			notes.push_back(std::format("turnout {}: {}", layout::number(id), why.empty() ? "no type " + turnout.type : why));
			continue;
		}
		auto const laid{layout::lay_tracks(network, turnout, *type)};
		for (auto const &error : laid.errors)
			notes.push_back(std::format("turnout {}: {}", layout::number(id), error));
		for (auto const &track : laid.tracks)
			change.change(track.line).solved = track.solved;
	}
}

} // namespace

std::string word(std::string_view const Text)
{
	if (Text.empty())
		return "-";
	if (Text == "-")
		return "%2D";
	std::string result;
	for (auto const c : Text)
	{
		if (c == ' ')
			result += "%20";
		else if (c == '%')
			result += "%25";
		else if (c == '\t')
			result += "%09";
		else
			result += c;
	}
	return result;
}

std::string unword(std::string_view const Word)
{
	if (Word == "-")
		return {};
	std::string result;
	std::size_t i{0};
	while (i < Word.size())
	{
		if (Word[i] == '%' && i + 2 < Word.size())
		{
			unsigned value{0};
			auto const [end, error]{std::from_chars(Word.data() + i + 1, Word.data() + i + 3, value, 16)};
			if (error == std::errc{} && end == Word.data() + i + 3)
			{
				result += static_cast<char>(value);
				i += 3;
				continue;
			}
		}
		result += Word[i];
		++i;
	}
	return result;
}

bool same(document const &A, document const &B)
{
	return A.network.same(B.network) && A.network.handed() == B.network.handed() && same_areas(A.network.areas, B.network.areas) && A.generated == B.generated && A.hand_changed == B.hand_changed && A.anchors == B.anchors &&
	       A.legacy == B.legacy && A.setup == B.setup;
}

std::string write(document const &Project)
{
	auto const &network{Project.network};
	writer out;
	out.U32(schema_version);
	auto const handed{network.handed()};
	for (auto const last : {handed.node, handed.line, handed.vertex, handed.turnout})
		out.U32(last);
	write_setup(out, Project.setup);
	write_areas(out, network.areas);
	out.count(network.nodes().size());
	for (auto const &[id, node] : network.nodes())
		write_node(out, node);
	out.count(network.lines().size());
	for (auto const &[id, line] : network.lines())
		write_line(out, line);
	out.count(network.turnouts().size());
	for (auto const &[id, turnout] : network.turnouts())
		write_turnout(out, turnout);
	out.count(Project.anchors.size());
	for (auto const &anchor : Project.anchors)
		write_anchor(out, anchor);
	write_generated(out, Project);
	write_legacy(out, Project.legacy);
	return world_source_binary::Pack(file_type, {out.Bytes()});
}

read_result read(std::string_view const Bytes)
{
	read_result result;
	std::string fields;
	if (auto const error{world_source_binary::Unpack(Bytes, file_type, fields)}; false == error.empty())
	{
		result.error = "not a project file of the track editor: " + error;
		return result;
	}
	reader in{fields};
	// the schema first: a newer one isn't read at all, since what it holds can't be told
	if (auto const version{in.whole()}; version != schema_version)
	{
		result.error = version > schema_version ? std::format("the project file is of version {} of the schema, newer than {} this editor reads; it was written by a newer editor", version, schema_version)
		                                        : std::format("the project file is of version {} of the schema, which never was", version);
		return result;
	}
	document project;
	layout::network::handed_out handed;
	for (auto *last : {&handed.node, &handed.line, &handed.vertex, &handed.turnout})
		*last = layout::number(in.id<line_id>());
	project.setup = read_setup(in);
	read_areas(in, project.network.areas);
	layout::transaction change{project.network};
	read_network(in, project.network, change);
	in.list([&in, &project]() { project.anchors.push_back(read_anchor(in)); });
	read_generated(in, project);
	project.legacy = read_legacy(in);
	if (false == in.failed() && false == in.done())
		in.fail("more fields than the project has");
	if (in.failed())
	{
		result.error = in.error();
		return result;
	}
	result.error = check_links(project.network);
	if (false == result.error.empty())
		return result;
	lay(project.network, change, handed, result.notes);
	result.project = std::move(project);
	return result;
}

} // namespace project
