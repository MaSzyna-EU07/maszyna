/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "editor/layout/layoutCommands.hpp"
#include "editor/layout/layoutTurnout.hpp"
#include "editor/editorGeometry.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <format>
#include <memory>
#include <optional>
#include <set>
#include <type_traits>

namespace layout
{

namespace
{

double constexpr kParallel{1e-9}; // rad: tangents within this run alike
double constexpr kTouching{1e-6}; // m: a cut this close to the end of an element is at the end
double constexpr kShortest{0.1}; // m: no part of a line split shorter; the simulation takes a path under 5 cm for one of no length

using reasons = std::vector<std::string>;

std::string line_name(line_id const Id)
{
	return std::format("line {}", number(Id));
}

std::string node_name(node_id const Id)
{
	return std::format("node {}", number(Id));
}

std::string turnout_name(turnout_id const Id)
{
	return std::format("turnout {}", number(Id));
}

// the line, or why there's none to edit: a track of a turnout is edited through its turnout
line const *own_line(network const &Network, line_id const Id, reasons &Why)
{
	if (auto const *found{Network.find(Id)}; found == nullptr)
		Why.push_back(std::format("there's no {}", line_name(Id)));
	else if (found->turnout != turnout_id::none)
		Why.push_back(std::format("{} is a track of {}: move it, change it or take it out", line_name(Id), turnout_name(found->turnout)));
	else
		return found;
	return nullptr;
}

// a radius, transitions and a cant a vertex may have, or why not
void check_curve(std::optional<double> const &Radius, std::optional<double> const &In, std::optional<double> const &Out, std::optional<double> const &Cant, reasons &Why)
{
	if (Radius && *Radius < 1.0)
		Why.push_back(std::format("a radius of {:.1f} m", *Radius));
	for (auto const *length : {&In, &Out})
		if (length->has_value() && **length < 0.0)
			Why.emplace_back("a transition curve of a length below 0");
	if (Cant && *Cant < 0.0)
		Why.emplace_back("a cant leaning out of the turn");
}

// the line laid between two nodes at the points, new ones, or the free ends given (From, To), which then hold its end, the line leaving
// them along their heading or against it as its leg there does; its vertices given their ids; the ids made told in the outcome
void add_line(transaction &Change, outcome &Result, glm::dvec3 const &Start, glm::dvec3 const &End, line Laid, node const *From = nullptr, node const *To = nullptr)
{
	auto &ids{Change.ids()};
	auto const id{ids.new_line()};
	auto const start{From != nullptr ? From->position : Start};
	auto const end{To != nullptr ? To->position : End};
	// the sense of an end at a node shared: the line runs from it along its heading, or against it, as its leg there does
	auto const plan = [](glm::dvec3 const &Point) { return glm::dvec2{Point.x, Point.z}; };
	auto const &vertices{Laid.shape.vertices};
	auto const first_leg{(vertices.empty() ? plan(end) : vertices.front().point) - plan(start)};
	auto const last_leg{plan(end) - (vertices.empty() ? plan(start) : vertices.back().point)};
	node first;
	if (From != nullptr)
		Change.change(From->id).ends.push_back({id, line_end::start, glm::dot(first_leg, From->heading) >= 0.0 ? 1 : -1});
	else
	{
		first.id = ids.new_node();
		first.position = start;
		first.ends.push_back({id, line_end::start, 1});
	}
	node last;
	if (To != nullptr)
		Change.change(To->id).ends.push_back({id, line_end::end, glm::dot(last_leg, To->heading) >= 0.0 ? 1 : -1});
	else
	{
		last.id = ids.new_node();
		last.position = end;
		last.ends.push_back({id, line_end::end, 1});
	}
	Laid.id = id;
	Laid.start = From != nullptr ? From->id : first.id;
	Laid.end = To != nullptr ? To->id : last.id;
	for (auto &vertex : Laid.shape.vertices)
		vertex.id = ids.new_vertex();
	Result.lines.push_back(id);
	Result.nodes.push_back(Laid.start);
	Result.nodes.push_back(Laid.end);
	if (From == nullptr)
		Change.add(std::move(first));
	if (To == nullptr)
		Change.add(std::move(last));
	Change.add(std::move(Laid));
}

reasons propose(transaction &Change, outcome &Result, create_line const &Command)
{
	reasons why;
	// a node given: the free end of a line of its own
	auto const free_end = [&](node_id const Id) -> node const * {
		if (Id == node_id::none)
			return nullptr;
		if (auto const *found{Change.view().find(Id)}; found == nullptr)
			why.push_back(std::format("there's no {}", node_name(Id)));
		else if (found->ends.size() != 1 || owner_of(Change.view(), found->ends.front().line) != nullptr)
			why.push_back(std::format("{} isn't the free end of a line", node_name(Id)));
		else
			return found;
		return nullptr;
	};
	auto const *from{free_end(Command.start_node)};
	auto const *to{free_end(Command.end_node)};
	if (Command.start_node != node_id::none && Command.start_node == Command.end_node)
		why.push_back(std::format("the line would start and end at {}", node_name(Command.start_node)));
	if (false == why.empty())
		return why;
	line laid;
	laid.shape.vertices = Command.vertices;
	laid.shape.grades = Command.grades;
	laid.shape.transition = Command.transition;
	laid.shape.ramp = Command.ramp;
	laid.category = Command.category;
	laid.chainage_start = Command.chainage_start;
	add_line(Change, Result, Command.start, Command.end, std::move(laid), from, to);
	return {};
}

reasons propose(transaction &Change, outcome &Result, take_over const &Command)
{
	if (Command.lines.empty())
		return {"no old tracks to take over"};
	for (auto const &each : Command.lines)
	{
		line laid;
		laid.shape = each.shape;
		laid.category = each.category;
		laid.hard_splits = each.hard_splits;
		add_line(Change, Result, each.start, each.end, std::move(laid));
	}
	return {};
}

// the vertex of the line, or why there's none
vertex *vertex_of(transaction &Change, line_id const Line, vertex_id const Vertex, reasons &Why)
{
	if (own_line(Change.view(), Line, Why) == nullptr)
		return nullptr;
	auto &vertices{Change.change(Line).shape.vertices};
	auto const found{std::ranges::find_if(vertices, [&](vertex const &Each) { return Each.id == Vertex; })};
	if (found == vertices.end())
	{
		Why.push_back(std::format("{} has no vertex {}", line_name(Line), number(Vertex)));
		return nullptr;
	}
	return std::to_address(found);
}

reasons propose(transaction &Change, outcome &, move_vertex const &Command)
{
	reasons why;
	if (auto *moved{vertex_of(Change, Command.line, Command.vertex, why)})
		moved->point = Command.point;
	return why;
}

reasons propose(transaction &Change, outcome &, set_vertex const &Command)
{
	reasons why;
	auto *set{vertex_of(Change, Command.line, Command.vertex, why)};
	if (set == nullptr)
		return why;
	check_curve(Command.radius, Command.transition_in, Command.transition_out, Command.cant, why);
	if (false == why.empty())
		return why;
	set->radius = Command.radius.value_or(set->radius);
	set->transition_in = Command.transition_in.value_or(set->transition_in);
	set->transition_out = Command.transition_out.value_or(set->transition_out);
	set->cant = Command.cant.value_or(set->cant);
	set->point = Command.point.value_or(set->point);
	return why;
}

// the point where the line through A along AlongA crosses the one through B along AlongB
std::optional<glm::dvec2> crossing(glm::dvec2 const &A, glm::dvec2 const &AlongA, glm::dvec2 const &B, glm::dvec2 const &AlongB)
{
	double first{0.0};
	if (double second{0.0}; false == geometry::lines_cross(A, AlongA, B, AlongB, first, second))
		return std::nullopt;
	return A + AlongA * first;
}

// the joints of the old tracks of a line cut at the chainage: those past it go with the part after it; the old track cut in two keeps its
// name and its events on the part it ran into first, the other part a stretch of it which the generator names, with the rest of what it had
void split_old_tracks(std::vector<hard_split> const &All, double const Chainage, std::vector<hard_split> &Head, std::vector<hard_split> &Tail)
{
	Head.clear();
	Tail.clear();
	for (auto const &split : All)
	{
		if (split.chainage < Chainage - 1e-6)
			Head.push_back(split);
		else
			Tail.emplace_back(std::max(0.0, split.chainage - Chainage), split.track);
	}
	if (Head.empty() || (false == Tail.empty() && Tail.front().chainage <= 1e-6))
		return;
	auto cut_off{Head.back().track};
	cut_off.continued = true;
	if (Head.back().track.reversed)
	{
		Tail.emplace(Tail.begin(), 0.0, Head.back().track);
		Head.back().track = cut_off;
	}
	else
		Tail.emplace(Tail.begin(), 0.0, cut_off);
}

// the new node and the new line a split made
struct split_made
{
	node_id node{node_id::none};
	line_id line{line_id::none};
};

// why the line can't be cut at the chainage: none where it can
reasons split_refusal(line const &Line, double const Chainage)
{
	auto const &solved{Line.solved};
	if (false == solved.valid())
		return {std::format("{} isn't laid", line_name(Line.id))};
	if (Chainage < kShortest || Chainage > solved.length - kShortest)
		return {std::format("{:.2f} m isn't within {} ({:.2f} m long)", Chainage, line_name(Line.id), solved.length)};
	for (std::size_t i = 1; i + 1 < solved.profile.size(); ++i)
		if (std::abs(Chainage - solved.profile[i].chainage) < solved.profile[i].tangent)
			return {std::format("{:.2f} m is inside the vertical curve at {:.1f} m", Chainage, solved.profile[i].chainage)};
	return {};
}

// the vertices of a line on both sides of a cut
struct vertices_cut
{
	std::vector<vertex> before;
	std::vector<vertex> after;
	bool held{false}; // the parts go on from the node at its curve
};

// the first Count of the vertices before the cut, the others after it
vertices_cut cut_between(std::vector<vertex> const &All, std::size_t const Count)
{
	auto const at{All.begin() + static_cast<std::ptrdiff_t>(Count)};
	return {{All.begin(), at}, {at, All.end()}, false};
}

// the curve of the vertex cut inside it, Into its element of the role: the curves of the parts before and after the cut, their points left
// where they were
std::pair<vertex, vertex> curve_parts(vertex const &Curve, element_role const Role, double const Into, node const &Cut)
{
	auto const radius{std::abs(Cut.curvature) > 0.0 ? 1.0 / std::abs(Cut.curvature) : 1e9};
	vertex head{Curve};
	vertex tail{Curve};
	switch (Role)
	{
		using enum element_role;
	case arc:
		head.transition_out = 0.0;
		tail.transition_in = 0.0;
		break;
	case transition_in:
		head.radius = radius;
		head.transition_in = Into;
		head.transition_out = 0.0;
		head.cant = std::abs(Cut.cant);
		tail.transition_in = Curve.transition_in - Into;
		break;
	case transition_out:
		head.transition_out = Into;
		tail.radius = radius;
		tail.transition_in = 0.0;
		tail.transition_out = Curve.transition_out - Into;
		tail.cant = std::abs(Cut.cant);
		break;
	default: break;
	}
	return {head, tail};
}

// the vertices of the line cut by the node at the chainage, in the element; or why they can't be
reasons cut_vertices(transaction &Change, line const &Line, element const &Element, double const Chainage, node const &Cut, vertices_cut &Result)
{
	auto const &vertices{Line.shape.vertices};
	auto const count{vertices.size()};
	auto const into{Chainage - Element.chainage};
	auto const index_of = [&vertices](unsigned const Vertex) {
		auto const at{std::ranges::find_if(vertices, [Vertex](vertex const &Each) { return number(Each.id) == Vertex; })};
		return static_cast<std::size_t>(at - vertices.begin());
	};
	if (Element.role == element_role::straight)
	{
		// the straight leading to the vertex, or to the end
		Result = cut_between(vertices, Element.vertex != 0 ? index_of(Element.vertex) : count);
		return {};
	}
	auto const k{index_of(Element.vertex)};
	auto const &curve{vertices[k]};
	auto const previous{k == 0 ? geometry::plan_of(Change.view().find(Line.start)->position) : vertices[k - 1].point};
	auto const next{k + 1 == count ? geometry::plan_of(Change.view().find(Line.end)->position) : vertices[k + 1].point};
	auto const in{glm::normalize(curve.point - previous)};
	auto const out{glm::normalize(next - curve.point)};
	// at the start or the end of the curve: where its transition leaves the straight, or at the tangent point of an arc with none,
	// whose curvature there is already the arc's
	auto const straight_there{std::abs(Cut.curvature) < 1e-12};
	auto const arc_starts{Element.role == element_role::arc && into < kTouching};
	auto const arc_ends{Element.role == element_role::arc && into > Element.length - kTouching};
	if (std::abs(geometry::signed_angle(in, Cut.heading)) <= kParallel && (straight_there || arc_starts))
	{
		// right at the start of the curve
		Result = cut_between(vertices, k);
		return {};
	}
	if (std::abs(geometry::signed_angle(Cut.heading, out)) <= kParallel && (straight_there || arc_ends))
	{
		Result = cut_between(vertices, k + 1);
		return {};
	}
	if (Element.role != element_role::arc && (Line.shape.transition != transition_shape::clothoid || Line.shape.ramp != ramp_shape::linear))
		return {std::format("{:.2f} m is inside a transition curve whose parts wouldn't be curves of its kind; split on a straight or an arc", Chainage)};
	auto const plan{geometry::plan_of(Cut.position)};
	auto const first{crossing(curve.point, in, plan, Cut.heading)};
	auto const second{crossing(plan, Cut.heading, curve.point, out)};
	if (false == first.has_value() || false == second.has_value())
		return {std::format("{:.2f} m: the tangent there doesn't cross the tangents of the curve", Chainage)};
	auto [head, tail]{curve_parts(curve, Element.role, into, Cut)};
	head.point = *first;
	tail.point = *second;
	tail.id = Change.ids().new_vertex();
	Result = cut_between(vertices, k);
	Result.before.push_back(head);
	Result.after.front() = tail;
	Result.held = true;
	return {};
}

// the line cut at the chainage by a node, the part after it a line of its own: the ids given to them, or new ones where none
reasons split_at(transaction &Change, line_id const Line, double const Chainage, node_id const Node, line_id const Tail, split_made &Made)
{
	auto const *found{Change.view().find(Line)};
	if (found == nullptr)
		return {std::format("there's no {}", line_name(Line))};
	auto const original{*found};
	if (auto why{split_refusal(original, Chainage)}; false == why.empty())
		return why;

	auto const &solved{original.solved};
	auto const &e{solved.elements[solved.element_at(Chainage)]};
	auto const u{Chainage - e.chainage};
	auto &ids{Change.ids()};
	node cut;
	cut.id = Node != node_id::none ? Node : ids.new_node();
	auto const plan{e.position(u)};
	cut.position = {plan.x, solved.elevation(Chainage), plan.y};
	cut.heading = glm::normalize(e.tangent(u));
	cut.curvature = e.curvature(u);
	cut.cant = solved.cant_at(Chainage);
	cut.grade = solved.grade(Chainage);
	auto const after_id{Tail != line_id::none ? Tail : ids.new_line()};
	cut.ends = {{original.id, line_end::end, 1}, {after_id, line_end::start, 1}};
	vertices_cut vertices;
	if (auto why{cut_vertices(Change, original, e, Chainage, cut, vertices)}; false == why.empty())
		return why;

	line tail_line{original};
	tail_line.id = after_id;
	tail_line.start = cut.id;
	tail_line.shape.vertices = std::move(vertices.after);
	tail_line.shape.grades.clear();
	tail_line.start_continues = vertices.held;
	tail_line.chainage_start = original.chainage_start + Chainage;
	auto &head_line{Change.change(original.id)};
	head_line.end = cut.id;
	head_line.shape.vertices = std::move(vertices.before);
	head_line.shape.grades.clear();
	head_line.end_continues = vertices.held;
	for (auto const &point : original.shape.grades)
	{
		if (point.chainage < Chainage)
			head_line.shape.grades.push_back(point);
		else if (point.chainage > Chainage)
			tail_line.shape.grades.emplace_back(point.chainage - Chainage, point.elevation, point.vertical_radius);
	}
	split_old_tracks(original.hard_splits, Chainage, head_line.hard_splits, tail_line.hard_splits);
	// the node at the end of the line holds the end of the new one now
	auto &last{Change.change(original.end)};
	for (auto &end : last.ends)
		if (end.line == original.id && end.end == line_end::end)
			end.line = after_id;
	Made = {cut.id, after_id};
	Change.add(std::move(cut));
	Change.add(std::move(tail_line));
	return {};
}

reasons propose(transaction &Change, outcome &Result, split_line const &Command)
{
	reasons why;
	if (own_line(Change.view(), Command.line, why) == nullptr)
		return why;
	split_made made;
	why = split_at(Change, Command.line, Command.chainage, node_id::none, line_id::none, made);
	if (why.empty())
	{
		Result.lines.push_back(made.line);
		Result.nodes.push_back(made.node);
	}
	return why;
}

// lays the line again between its nodes, in the change
solved_line const &lay(transaction &Change, line_id const Id)
{
	auto &laid{Change.change(Id)};
	laid.solved = solve(laid.shape, Change.view().condition(laid, line_end::start), Change.view().condition(laid, line_end::end));
	return laid.solved;
}

// two lines which could be laid as one: the first ends where the second starts
struct joined_pair
{
	line const *first{nullptr};
	line const *second{nullptr};
};

// they're alike: tracks of no turnout, the class, the profile, the transitions, the ramps, the grade going on
bool alike(line const &First, line const &Second)
{
	if (First.turnout != turnout_id::none || Second.turnout != turnout_id::none || First.category != Second.category || First.profile != Second.profile ||
	    First.shape.transition != Second.shape.transition || First.shape.ramp != Second.shape.ramp)
		return false;
	auto const &a{First.solved};
	auto const &b{Second.solved};
	return a.valid() && b.valid() && First.end_continues == Second.start_continues && false == (std::abs(a.grade(a.length) - b.grade(0.0)) > 1e-9);
}

// the lines meeting at the node where the second goes on from the end of the first, nothing else meets there and they're alike; none else
std::optional<joined_pair> pair_at(network const &Network, node_id const Node)
{
	auto const *at{Network.find(Node)};
	if (at == nullptr || at->ends.size() != 2)
		return std::nullopt;
	auto const ending{at->ends[0].end == line_end::end ? 0 : 1};
	auto const &first_end{at->ends[ending]};
	auto const &second_end{at->ends[1 - ending]};
	if (first_end.end != line_end::end || second_end.end != line_end::start || first_end.sense != second_end.sense)
		return std::nullopt;
	joined_pair const result{Network.find(first_end.line), Network.find(second_end.line)};
	if (result.first == nullptr || result.second == nullptr || result.first->id == result.second->id || result.second->end == result.first->start)
		return std::nullopt;
	return alike(*result.first, *result.second) ? std::optional{result} : std::nullopt;
}

// the vertices the two lines may have as one, to be tried in turn
std::vector<std::vector<vertex>> joined_vertices(network const &Network, line const &First, line const &Second)
{
	auto const &before{First.shape.vertices};
	auto const &after{Second.shape.vertices};
	std::vector<std::vector<vertex>> result;
	if (false == First.end_continues)
	{
		result.push_back(before);
		result.back().insert(result.back().end(), after.begin(), after.end());
		return result;
	}
	if (before.empty() || after.empty())
		return result;
	// the vertex split in two: where the tangent of the first part's last one and of the second part's first one meet, of the arc, or
	// of a transition cut in two
	auto const &head{before.back()};
	auto const &tail{after.front()};
	auto const previous{before.size() > 1 ? before[before.size() - 2].point : geometry::plan_of(Network.find(First.start)->position)};
	auto const next{after.size() > 1 ? after[1].point : geometry::plan_of(Network.find(Second.end)->position)};
	auto const corner{crossing(previous, head.point - previous, tail.point, next - tail.point)};
	if (false == corner.has_value())
		return result;
	auto const joined = [&before, &after, &corner](double const Radius, double const In, double const Out, double const Cant) {
		std::vector all(before.begin(), std::prev(before.end()));
		vertex one{before.back()};
		one.point = *corner;
		one.radius = Radius;
		one.transition_in = In;
		one.transition_out = Out;
		one.cant = Cant;
		all.push_back(one);
		all.insert(all.end(), std::next(after.begin()), after.end());
		return all;
	};
	if (head.transition_out == 0.0 && tail.transition_in == 0.0 && head.radius == tail.radius && head.cant == tail.cant)
		result.push_back(joined(head.radius, head.transition_in, tail.transition_out, head.cant));
	if (head.transition_out == 0.0)
		result.push_back(joined(tail.radius, head.transition_in + tail.transition_in, tail.transition_out, tail.cant));
	if (tail.transition_in == 0.0)
		result.push_back(joined(head.radius, head.transition_in, head.transition_out + tail.transition_out, head.cant));
	return result;
}

// the two lines are at the same point there, with the same cant, within a micrometre
bool same_there(solved_line const &One, double const Chainage, solved_line const &Other, double const Local)
{
	return glm::distance(One.point(Chainage), Other.point(Local)) < 1e-6 && std::abs(One.cant_at(Chainage) - Other.cant_at(Local)) < 1e-6;
}

// the line laid is the same track as the two one after the other were, within a micrometre
bool same_track(solved_line const &Laid, solved_line const &First, solved_line const &Second)
{
	auto const total{First.length + Second.length};
	if (false == Laid.valid() || std::abs(Laid.length - total) > 1e-6)
		return false;
	auto const steps{std::max(16, static_cast<int>(std::ceil(total)))};
	for (int i = 0; i <= steps; ++i)
	{
		if (auto const s{total * i / steps}; false == (s < First.length ? same_there(Laid, s, First, s) : same_there(Laid, s, Second, s - First.length)))
			return false;
	}
	return true;
}

// the two lines meeting at the node laid as one, the first one's: where the second goes on from the end of the first, nothing else meets
// there, they're alike (the class, the profile, the transitions, the ramps, the grade going on) and the line laid so is the same track as
// the two were, within a micrometre. False, nothing changed, where they can't be
bool merge_at(transaction &Change, node_id const Node)
{
	using enum line_end;
	auto const &view{Change.view()};
	auto const pair{pair_at(view, Node)};
	if (false == pair.has_value())
		return false;
	auto const &first{*pair->first};
	auto const &second{*pair->second};
	auto const length{first.solved.length};
	line merged{first};
	merged.end = second.end;
	merged.end_continues = second.end_continues;
	for (auto const &point : second.shape.grades)
		merged.shape.grades.emplace_back(point.chainage + length, point.elevation, point.vertical_radius);
	// the part of a line with no old track where it starts stays out of the old tracks: else the last old track of the first line ran
	// on over it, its name and its isolated circuit with it
	if (false == first.hard_splits.empty() && (second.hard_splits.empty() || second.hard_splits.front().chainage > 1e-6))
		merged.hard_splits.emplace_back(length, old_track{});
	for (auto const &split : second.hard_splits)
		merged.hard_splits.emplace_back(split.chainage + length, split.track);
	for (auto const &vertices : joined_vertices(view, first, second))
	{
		merged.shape.vertices = vertices;
		auto laid{solve(merged.shape, view.condition(first, start), view.condition(second, end))};
		if (false == same_track(laid, first.solved, second.solved))
			continue;
		merged.solved = std::move(laid);
		auto const kept{first.id};
		auto const gone{second.id};
		auto const beyond{second.end};
		Change.change(kept) = std::move(merged);
		for (auto &each : Change.change(beyond).ends)
			if (each.line == gone && each.end == end)
				each.line = kept;
		Change.erase(gone);
		Change.erase(Node);
		return true;
	}
	return false;
}

// the ids a turnout laid again keeps: of itself, its legs, its tracks and the line beyond its last leg; none where new ones are given
struct turnout_ids
{
	turnout_id turnout{turnout_id::none};
	node_id start{node_id::none};
	node_id main_end{node_id::none};
	node_id diverging_end{node_id::none};
	node_id second{node_id::none};
	node_id diverging2_end{node_id::none};
	node_id cross_start{node_id::none};
	node_id cross_end{node_id::none};
	line_id main{line_id::none};
	line_id main2{line_id::none};
	line_id beyond{line_id::none};
	line_id diverging{line_id::none};
	line_id diverging2{line_id::none};
	line_id crossing{line_id::none};
};

turnout_ids ids_of(turnout const &Turnout)
{
	turnout_ids result;
	result.turnout = Turnout.id;
	result.start = Turnout.start;
	result.main_end = Turnout.main_end;
	result.diverging_end = Turnout.diverging_end;
	result.second = Turnout.second;
	result.diverging2_end = Turnout.diverging2_end;
	result.cross_start = Turnout.cross_start;
	result.cross_end = Turnout.cross_end;
	result.main = Turnout.main;
	result.main2 = Turnout.main2;
	result.diverging = Turnout.diverging;
	result.diverging2 = Turnout.diverging2;
	result.crossing = Turnout.crossing;
	return result;
}

// the side of the node the line lies on at its end there
int side_at(network const &Network, line_id const Line, node_id const Node)
{
	auto const *owner{Network.find(Line)};
	if (owner == nullptr)
		return 1;
	auto const *held{Network.end_of(Line, owner->start == Node ? line_end::start : line_end::end)};
	return held != nullptr ? held->side() : 1;
}

// the end of a track of the turnout put into a node of the line it lies on, on the side given
void hold_end(transaction &Change, node_id const Node, line_id const Line, line_end const End, int const Side)
{
	auto &at{Change.change(Node)};
	if (std::ranges::any_of(at.ends, [Line, End](end_ref const &Each) { return Each.line == Line && Each.end == End; }))
		return;
	// the side of a start is its sense, of an end the other one
	at.ends.push_back({Line, End, End == line_end::start ? Side : -Side});
}

// a track the turnout lays itself, between the nodes, of the class of the line it lies on; a node of its own made where there's none yet,
// holding the ends given
void own_track(transaction &Change, line_id const Id, turnout const &Made, node_id const From, node_id const To, line const &Like)
{
	if (Change.view().find(Id) != nullptr)
	{
		auto &track{Change.change(Id)};
		track.start = From;
		track.end = To;
		track.turnout = Made.id;
		return;
	}
	line track;
	track.id = Id;
	track.turnout = Made.id;
	track.start = From;
	track.end = To;
	// the kilometrage of the start of the turnout, as a diverging track has always had
	track.chainage_start = Made.chainage;
	track.category = Like.category;
	track.profile = Like.profile;
	track.shape.transition = Like.shape.transition;
	track.shape.ramp = Like.shape.ramp;
	Change.add(std::move(track));
}

void own_node(transaction &Change, node_id const Id, std::vector<end_ref> const &Ends)
{
	if (Change.view().find(Id) != nullptr)
		return;
	node made;
	made.id = Id;
	made.ends = Ends;
	Change.add(std::move(made));
}

// the tracks the turnout lays itself laid off its frame, the nodes of its own put where they end
reasons lay_own(transaction &Change, turnout const &Made, turnout_type const &Type)
{
	auto const laid{lay_tracks(Change.view(), Made, Type)};
	if (false == laid.errors.empty())
		return laid.errors;
	for (auto const &track : laid.tracks)
	{
		Change.change(track.line).solved = track.solved;
		for (auto const at_end : {false, true})
		{
			if (false == (at_end ? track.sets_end : track.sets_start))
				continue;
			auto const &values{at_end ? track.solved.end : track.solved.start};
			auto &node{Change.change(at_end ? track.end : track.start)};
			node.position = values.position;
			node.heading = values.heading;
			node.curvature = values.curvature;
			node.cant = values.cant;
			node.grade = values.grade;
		}
	}
	return {};
}

// the tracks of the kind of the turnout it lays itself, with their nodes of its own, and the ends of them in the nodes of the line
void add_own_tracks(transaction &Change, turnout const &Made, turnout_type const &Type, line const &Like)
{
	using enum line_end;
	using enum turnout_kind;
	auto const &view{Change.view()};
	auto const main_side{side_at(view, Made.main, Made.start)};
	switch (Type.kind)
	{
	case twofold:
	{
		own_track(Change, Made.diverging, Made, Made.start, Made.diverging_end, Like);
		own_track(Change, Made.diverging2, Made, Made.second, Made.diverging2_end, Like);
		own_node(Change, Made.diverging_end, {{Made.diverging, end, 1}});
		own_node(Change, Made.diverging2_end, {{Made.diverging2, end, 1}});
		hold_end(Change, Made.start, Made.diverging, start, main_side);
		hold_end(Change, Made.second, Made.diverging2, start, side_at(view, Made.main2, Made.second));
		break;
	}
	case branched:
		own_track(Change, Made.diverging, Made, Made.start, Made.diverging_end, Like);
		own_track(Change, Made.diverging2, Made, Made.start, Made.diverging2_end, Like);
		own_node(Change, Made.diverging_end, {{Made.diverging, end, 1}});
		own_node(Change, Made.diverging2_end, {{Made.diverging2, end, 1}});
		hold_end(Change, Made.start, Made.diverging, start, main_side);
		hold_end(Change, Made.start, Made.diverging2, start, main_side);
		break;
	case slip:
	case crossing:
	{
		own_track(Change, Made.crossing, Made, Made.cross_start, Made.cross_end, Like);
		std::vector at_start{end_ref{Made.crossing, start, 1}};
		std::vector at_end{end_ref{Made.crossing, end, 1}};
		if (Type.slip_curves >= 1)
		{
			own_track(Change, Made.diverging, Made, Made.start, Made.cross_end, Like);
			at_end.emplace_back(Made.diverging, end, 1);
			hold_end(Change, Made.start, Made.diverging, start, main_side);
		}
		if (Type.slip_curves >= 2)
		{
			own_track(Change, Made.diverging2, Made, Made.cross_start, Made.main_end, Like);
			at_start.emplace_back(Made.diverging2, start, 1);
			hold_end(Change, Made.main_end, Made.diverging2, end, side_at(view, Made.main, Made.main_end));
		}
		own_node(Change, Made.cross_start, at_start);
		own_node(Change, Made.cross_end, at_end);
		break;
	}
	case symmetric:
	case ordinary:
	default:
		own_track(Change, Made.diverging, Made, Made.start, Made.diverging_end, Like);
		own_node(Change, Made.diverging_end, {{Made.diverging, end, 1}});
		hold_end(Change, Made.start, Made.diverging, start, main_side);
		break;
	}
}

// a node id given, or a new one
node_id given(transaction &Change, node_id const Id)
{
	return Id != node_id::none ? Id : Change.ids().new_node();
}

line_id given(transaction &Change, line_id const Id)
{
	return Id != line_id::none ? Id : Change.ids().new_line();
}

// the ids of the tracks and the legs of its own the kind of the turnout has, the given ones or new ones
void own_ids(transaction &Change, turnout &Made, turnout_type const &Type, turnout_ids const &Ids)
{
	using enum turnout_kind;
	if (Type.kind != crossing)
	{
		Made.diverging = given(Change, Ids.diverging);
		Made.diverging_end = Type.kind == slip ? node_id::none : given(Change, Ids.diverging_end);
	}
	if (Type.kind == twofold || Type.kind == branched)
	{
		Made.diverging2 = given(Change, Ids.diverging2);
		Made.diverging2_end = given(Change, Ids.diverging2_end);
	}
	if (Type.kind == slip || Type.kind == crossing)
	{
		Made.crossing = given(Change, Ids.crossing);
		Made.cross_start = given(Change, Ids.cross_start);
		Made.cross_end = given(Change, Ids.cross_end);
		if (Type.kind == slip)
			Made.diverging_end = Made.cross_end;
		if (Type.slip_curves >= 2)
		{
			Made.diverging2 = given(Change, Ids.diverging2);
			Made.diverging2_end = Made.main_end;
		}
	}
}

// a turnout to be laid: of what type, its hand, where along its line its start is and which way it runs, the ids it keeps
struct turnout_place
{
	double chainage{0.0};
	std::string type;
	int hand{1};
	int direction{1};
	turnout_ids ids;
};

// the turnout to be made at the place, of the id kept or a new one
turnout made_at(transaction &Change, turnout_place const &Place)
{
	turnout result;
	result.id = Place.ids.turnout != turnout_id::none ? Place.ids.turnout : Change.ids().new_turnout();
	result.type = Place.type;
	result.hand = Place.hand;
	result.direction = Place.direction;
	return result;
}

// a symmetric switch laid at the free end of the line, the start of the line (direction -1, chainage 0) or its end (1): its two tracks off
// the node there, to its free side
reasons lay_symmetric(transaction &Change, outcome &Result, line const &Line, turnout_place const &Place, turnout_type const &Kind)
{
	auto const at_end{Place.direction > 0};
	if (std::abs(Place.chainage - (at_end ? Line.solved.length : 0.0)) > 1e-6)
		return {std::format("{} is laid at a free end of a line: its start at 0 against {} or at {:.3f} m along it, not at {:.2f} m", Place.type, line_name(Line.id), Line.solved.length,
		                    Place.chainage)};
	auto const node{Line.node_at(at_end ? line_end::end : line_end::start)};
	auto const *at{Change.view().find(node)};
	if (at == nullptr || at->ends.size() != 1)
		return {std::format("{}: {} isn't a free end of {}", Place.type, node_name(node), line_name(Line.id))};
	// its tracks on the side of the node the line isn't on
	auto const side{-at->ends.front().side()};
	auto made{made_at(Change, Place)};
	made.start = node;
	made.main = given(Change, Place.ids.main);
	made.main_end = given(Change, Place.ids.main_end);
	own_ids(Change, made, Kind, Place.ids);
	own_track(Change, made.main, made, made.start, made.main_end, Line);
	own_node(Change, made.main_end, {{made.main, line_end::end, 1}});
	hold_end(Change, made.start, made.main, line_end::start, side);
	add_own_tracks(Change, made, Kind, Line);
	Change.add(made);
	if (auto const bent{bent_refusal(Change.view(), made, Kind)}; false == bent.empty())
		return {std::format("{}: {}", Place.type, bent)};
	if (auto why{lay_own(Change, made, Kind)}; false == why.empty())
		return why;
	derive_turnout(Change.view(), Change.change(made.id));
	Result.turnouts.push_back(made.id);
	Result.lines.insert(Result.lines.end(), {made.main, made.diverging});
	Result.nodes.insert(Result.nodes.end(), {made.start, made.main_end, made.diverging_end});
	return {};
}

// the line cut at the legs of the turnout, From the one nearer its start, the part between them the main track (cut again at the start of the
// second switch of a double one): the turnout with these in Made, the line past it in Beyond; or why it can't be
reasons cut_legs(transaction &Change, line_id const Line, double const From, turnout_place const &Place, turnout_type const &Type, turnout &Made, line_id &Beyond)
{
	auto const &ids{Place.ids};
	auto const along{Place.direction > 0};
	auto const twofold{Type.kind == turnout_kind::twofold};
	// the part between the legs: the main track, of a double switch against its line the main track of its second switch
	auto const between{twofold && Place.direction < 0 ? ids.main2 : ids.main};
	reasons const uncut{std::format("{}: the line can't be cut at the legs of {}", line_name(Line), Place.type)};
	split_made first;
	if (auto why{split_at(Change, Line, From, along ? ids.start : ids.main_end, between, first)}; false == why.empty())
		return why;
	if (false == lay(Change, first.line).valid())
		return uncut;
	split_made second;
	if (auto why{split_at(Change, first.line, Type.length, along ? ids.main_end : ids.start, ids.beyond, second)}; false == why.empty())
		return why;
	Beyond = second.line;
	Made = made_at(Change, Place);
	Made.start = along ? first.node : second.node;
	Made.main_end = along ? second.node : first.node;
	Made.main = first.line;
	if (false == twofold)
		return {};
	// the second switch starts on the main track at the stagger, as the turnout runs
	if (false == lay(Change, first.line).valid())
		return uncut;
	split_made third;
	if (auto why{split_at(Change, first.line, along ? Type.stagger : Type.length - Type.stagger, ids.second, along ? ids.main2 : ids.main, third)}; false == why.empty())
		return why;
	Made.second = third.node;
	Made.main = along ? first.line : third.line;
	Made.main2 = along ? third.line : first.line;
	return {};
}

// what was made of the turnout and the line past it, told in the outcome
void tell_laid(outcome &Result, turnout const &Made, line_id const Beyond)
{
	Result.turnouts.push_back(Made.id);
	// the main track and the line beyond it first, as for any turnout, then the tracks of its kind
	Result.lines.insert(Result.lines.end(), {Made.main, Beyond});
	for (auto const id : tracks_of(Made))
		if (id != Made.main)
			Result.lines.push_back(id);
	for (auto const id : {Made.start, Made.main_end, Made.diverging_end, Made.second, Made.diverging2_end, Made.cross_start, Made.cross_end})
		if (id != node_id::none && std::ranges::find(Result.nodes, id) == Result.nodes.end())
			Result.nodes.push_back(id);
}

// the turnout laid into the line, its start at the chainage: the line cut at its legs, the part between them its main track (cut again at
// the start of the second switch of a double one), its own tracks laid off its start to nodes of their own
reasons lay_turnout(transaction &Change, outcome &Result, line_id const Line, turnout_place const &Place)
{
	if (Place.hand != 1 && Place.hand != -1)
		return {"a turnout leaves to the left (1) or to the right (-1)"};
	if (Place.direction != 1 && Place.direction != -1)
		return {"a turnout runs along its line (1) or against it (-1)"};
	std::string problem;
	auto const type{turnout_type_of(Place.type, &problem)};
	if (false == type.has_value())
		return {problem};
	reasons why;
	auto const *found{own_line(Change.view(), Line, why)};
	if (found == nullptr)
		return why;
	if (false == found->solved.valid())
		return {std::format("{} isn't laid", line_name(Line))};
	if (type->kind == turnout_kind::symmetric)
		return lay_symmetric(Change, Result, *found, Place, *type);
	auto const length{type->length};
	auto const total{found->solved.length};
	auto const like{*found};
	// the leg nearer the start of the line
	auto const from{Place.direction > 0 ? Place.chainage : Place.chainage - length};
	if (from < kShortest || from + length > total - kShortest)
		return {std::format("{} is {:.2f} m long: it doesn't fit into {} ({:.2f} m long) with its start at {:.2f} m", Place.type, length, line_name(Line), total, Place.chainage)};
	turnout made;
	line_id beyond{line_id::none};
	why = cut_legs(Change, Line, from, Place, *type, made, beyond);
	if (false == why.empty())
		return why;
	for (auto const id : {made.main, made.main2})
		if (id != line_id::none)
		{
			Change.change(id).turnout = made.id;
			lay(Change, id);
		}
	if (auto const bent{bent_refusal(Change.view(), made, *type)}; false == bent.empty())
		return {std::format("{}: {}", Place.type, bent)};
	own_ids(Change, made, *type, Place.ids);
	add_own_tracks(Change, made, *type, like);
	Change.add(made);
	derive_turnout(Change.view(), Change.change(made.id));
	why = lay_own(Change, *Change.view().find(made.id), *type);
	if (why.empty())
		tell_laid(Result, made, beyond);
	return why;
}

// the line is a track of the turnout
bool track_of(turnout const &Turnout, line_id const Line)
{
	auto const tracks{tracks_of(Turnout)};
	return std::ranges::find(tracks, Line) != tracks.end();
}

// the line beside the turnout whose end of the kind is at the node, not a track of the turnout; none where there's no such line
line const *line_beside(network const &Network, turnout const &Turnout, node_id const Node, line_end const End)
{
	auto const *at{Network.find(Node)};
	if (at == nullptr)
		return nullptr;
	line const *result{nullptr};
	for (auto const &each : at->ends)
		if (each.end == End && false == track_of(Turnout, each.line))
			result = Network.find(each.line);
	return result;
}

// the nodes of the turnout's own, which its tracks put where they end: the ends of its diverging tracks, of its crossing track, of the main
// track of a symmetric switch
std::vector<node_id> own_nodes(network const &Network, turnout const &Turnout)
{
	std::vector<node_id> result;
	if (kind_of(Turnout) == turnout_kind::symmetric)
		result.push_back(Turnout.main_end);
	for (auto const id : {Turnout.diverging_end, Turnout.diverging2_end, Turnout.cross_start, Turnout.cross_end})
		if (id != node_id::none && id != Turnout.main_end && std::ranges::find(result, id) == result.end() && Network.find(id) != nullptr)
			result.push_back(id);
	return result;
}

// the ends of the tracks the turnout lays itself taken out of the nodes of the line it lies on
void unhold(transaction &Change, turnout const &Turnout)
{
	auto const own{own_nodes(Change.view(), Turnout)};
	for (auto const leg : {Turnout.start, Turnout.second, Turnout.main_end})
	{
		if (leg == node_id::none || Change.view().find(leg) == nullptr || std::ranges::find(own, leg) != own.end())
			continue;
		auto &at{Change.change(leg)};
		std::erase_if(at.ends, [&Change, &Turnout](end_ref const &End) { return laid_by_turnout(Change.view(), End.line) && owner_of(Change.view(), End.line)->id == Turnout.id; });
	}
}

// the turnout lifted off its line: its own tracks off the nodes of the line, its main track and the lines on both sides of it one line
// again, the first of them; none, and why, where they can't be. A symmetric switch leaves the line it ends as it was
std::optional<line_id> lift_turnout(transaction &Change, turnout const &Turnout, reasons &Why)
{
	auto const &view{Change.view()};
	unhold(Change, Turnout);
	if (kind_of(Turnout) == turnout_kind::symmetric)
	{
		if (auto const *at{view.find(Turnout.start)}; at != nullptr && at->ends.size() == 1)
			return at->ends.front().line;
		Why.push_back(std::format("{}: no line ends at its start", turnout_name(Turnout.id)));
		return std::nullopt;
	}
	// the line before it along the line it lies on: the one it starts from, or the one going on from the end of its main track
	auto const *before{line_beside(view, Turnout, Turnout.direction > 0 ? Turnout.start : Turnout.main_end, line_end::end)};
	auto const first{before != nullptr ? before->id : line_id::none};
	for (auto const id : {Turnout.main, Turnout.main2})
		if (id != line_id::none)
			Change.change(id).turnout = turnout_id::none;
	if (first == line_id::none || (Turnout.second != node_id::none && false == merge_at(Change, Turnout.second)) || false == merge_at(Change, Turnout.start) ||
	    false == merge_at(Change, Turnout.main_end))
	{
		Why.push_back(std::format("{}: the lines on both sides of it and its main track can't be laid as one line again", turnout_name(Turnout.id)));
		return std::nullopt;
	}
	return first;
}

// the lines going on from the nodes of the turnout's own carried with them, from where they were to where they are: the vertex next to
// each node turned and moved as the node was
void carry(transaction &Change, std::vector<std::pair<node_id, node>> const &Before, turnout const &Turnout)
{
	auto const own{tracks_of(Turnout)};
	for (auto const &[id, was] : Before)
	{
		auto const *at{Change.view().find(id)};
		if (at == nullptr)
			continue;
		auto const from{geometry::plan_of(was.position)};
		auto const to{geometry::plan_of(at->position)};
		auto const turn{geometry::signed_angle(was.heading, at->heading)};
		for (auto const &end : at->ends)
		{
			if (std::ranges::find(own, end.line) != own.end())
				continue;
			auto &vertices{Change.change(end.line).shape.vertices};
			if (vertices.empty())
				continue;
			auto &next{end.end == line_end::start ? vertices.front() : vertices.back()};
			next.point = to + geometry::turned(next.point - from, turn);
		}
	}
}

reasons propose(transaction &Change, outcome &Result, insert_turnout const &Command)
{
	return lay_turnout(Change, Result, Command.line, {Command.chainage, Command.type, Command.hand, Command.direction, {}});
}

// the ends of the line taken out of its nodes, and the nodes where nothing is left
void unhook(transaction &Change, line_id const Id)
{
	for (auto const end : {line_end::start, line_end::end})
	{
		auto const node{Change.view().find(Id)->node_at(end)};
		if (Change.view().find(node) == nullptr)
			continue;
		std::erase_if(Change.change(node).ends, [Id](end_ref const &Each) { return Each.line == Id; });
		if (Change.view().find(node)->ends.empty())
			Change.erase(node);
	}
}

// the turnout lifted off its line changes into another kind, with other tracks: the ones of the old kind it has no place for go. The ids it
// keeps
turnout_ids drop_kind(transaction &Change, turnout const &Old)
{
	auto const symmetric{kind_of(Old) == turnout_kind::symmetric};
	for (auto const id : tracks_of(Old))
	{
		if (auto const part_of_line{(id == Old.main || id == Old.main2) && false == symmetric}; part_of_line || Change.view().find(id) == nullptr)
			continue;
		unhook(Change, id);
		Change.erase(id);
	}
	turnout_ids kept{Old.id};
	if (false == symmetric)
	{
		kept.start = Old.start;
		kept.main_end = Old.main_end;
		kept.main = Old.main;
	}
	return kept;
}

// the start of the turnout along the line the lifting of it makes: past the line before it, and its main track where it runs against the line
double start_along(network const &Network, turnout const &Turnout)
{
	auto const *previous{line_beside(Network, Turnout, Turnout.direction > 0 ? Turnout.start : Turnout.main_end, line_end::end)};
	auto const offset{previous != nullptr ? previous->solved.length : 0.0};
	if (Turnout.direction > 0)
		return offset;
	auto main_length{Network.find(Turnout.main)->solved.length}; // NOSONAR: looked for by the caller
	if (auto const *main2{Network.find(Turnout.main2)})
		main_length += main2->solved.length;
	return offset + main_length;
}

// the turnout laid again along its line: moved by the distance, of the type and the hand
reasons relay_turnout(transaction &Change, outcome &Result, turnout_id const Id, double const Distance, std::string const &Type, int const Hand)
{
	auto const *found{Change.view().find(Id)};
	if (found == nullptr)
		return {std::format("there's no {}", turnout_name(Id))};
	auto const old{*found};
	if (Change.view().find(old.main) == nullptr)
		return {std::format("{} lacks a leg or a track", turnout_name(Id))};
	auto const symmetric{kind_of(old) == turnout_kind::symmetric};
	if (symmetric && Distance != 0.0)
		return {std::format("{} ends its line: it isn't moved along it, but taken out and laid at the new end", turnout_name(Id))};
	// where the nodes of its own were, for the lines going on from them
	std::vector<std::pair<node_id, node>> before;
	for (auto const id : own_nodes(Change.view(), old))
		before.emplace_back(id, *Change.view().find(id));
	auto const start{symmetric ? 0.0 : start_along(Change.view(), old)};
	// the line beyond its last leg along the line keeps its id
	turnout_place place{0.0, Type, Hand, old.direction, ids_of(old)};
	if (auto const next{old.direction > 0 ? old.main_end : old.start}; auto const *after{symmetric ? nullptr : line_beside(Change.view(), old, next, line_end::start)})
		place.ids.beyond = after->id;
	reasons why;
	auto const line{lift_turnout(Change, old, why)};
	if (false == line.has_value())
		return why;
	if (false == symmetric)
		place.chainage = start + old.direction * Distance;
	else if (old.direction > 0)
		place.chainage = Change.view().find(*line)->solved.length;
	std::string problem;
	auto const type{turnout_type_of(Type, &problem)};
	if (false == type.has_value())
		return {problem};
	if (type->kind != kind_of(old))
		place.ids = drop_kind(Change, old);
	why = lay_turnout(Change, Result, *line, place);
	if (false == why.empty())
		return why;
	if (auto const *made{Change.view().find(Id)})
		carry(Change, before, *made);
	return {};
}

reasons propose(transaction &Change, outcome &Result, move_turnout const &Command)
{
	auto const *found{Change.view().find(Command.turnout)};
	if (found == nullptr)
		return {std::format("there's no {}", turnout_name(Command.turnout))};
	return relay_turnout(Change, Result, Command.turnout, Command.distance, found->type, found->hand);
}

reasons propose(transaction &Change, outcome &Result, change_turnout const &Command)
{
	auto const *found{Change.view().find(Command.turnout)};
	if (found == nullptr)
		return {std::format("there's no {}", turnout_name(Command.turnout))};
	return relay_turnout(Change, Result, Command.turnout, 0.0, Command.type.empty() ? found->type : Command.type, Command.hand.value_or(found->hand));
}

reasons propose(transaction &Change, outcome &, remove_turnout const &Command)
{
	auto const *found{Change.view().find(Command.turnout)};
	if (found == nullptr)
		return {std::format("there's no {}", turnout_name(Command.turnout))};
	auto const gone{*found};
	// the tracks it lays itself, and the nodes of its own where nothing goes on from there
	for (auto const id : tracks_of(gone))
		if (laid_by_turnout(Change.view(), id))
			unhook(Change, id);
	for (auto const id : tracks_of(gone))
		if (laid_by_turnout(Change.view(), id))
			Change.erase(id);
	for (auto const id : {gone.main, gone.main2})
		if (id != line_id::none && Change.view().find(id) != nullptr)
			Change.change(id).turnout = turnout_id::none;
	Change.erase(gone.id);
	// the line again where it can be
	if (gone.second != node_id::none)
		merge_at(Change, gone.second);
	merge_at(Change, gone.start);
	merge_at(Change, gone.main_end);
	return {};
}

reasons propose(transaction &Change, outcome &Result, insert_vertex const &Command)
{
	reasons why;
	if (own_line(Change.view(), Command.line, why) == nullptr)
		return why;
	auto const &shape{Command.shape};
	check_curve(shape.radius, shape.transition_in, shape.transition_out, shape.cant, why);
	if (false == why.empty())
		return why;
	auto &vertices{Change.change(Command.line).shape.vertices};
	auto at{vertices.begin()};
	if (Command.after != vertex_id::none)
	{
		at = std::ranges::find_if(vertices, [&](vertex const &Each) { return Each.id == Command.after; });
		if (at == vertices.end())
			return {std::format("{} has no vertex {}", line_name(Command.line), number(Command.after))};
		++at;
	}
	vertex made{shape};
	made.id = Change.ids().new_vertex();
	Result.vertices.push_back(made.id);
	vertices.insert(at, made);
	return {};
}

reasons propose(transaction &Change, outcome &, remove_vertex const &Command)
{
	if (reasons why; vertex_of(Change, Command.line, Command.vertex, why) == nullptr)
		return why;
	std::erase_if(Change.change(Command.line).shape.vertices, [&Command](vertex const &Each) { return Each.id == Command.vertex; });
	return {};
}

reasons propose(transaction &Change, outcome &, set_grades const &Command)
{
	reasons why;
	if (own_line(Change.view(), Command.line, why) == nullptr)
		return why;
	for (std::size_t i = 0; i < Command.grades.size(); ++i)
	{
		if (Command.grades[i].vertical_radius <= 0.0)
			why.push_back(std::format("the grade break at {:.1f} m has no vertical radius", Command.grades[i].chainage));
		if (i > 0 && Command.grades[i].chainage <= Command.grades[i - 1].chainage)
			why.push_back(std::format("the grade break at {:.1f} m isn't after the one before it", Command.grades[i].chainage));
	}
	if (why.empty())
		Change.change(Command.line).shape.grades = Command.grades;
	return why;
}

reasons propose(transaction &Change, outcome &, set_line_class const &Command)
{
	if (Change.view().find(Command.line) == nullptr)
		return {std::format("there's no {}", line_name(Command.line))};
	if (Command.category.vmax <= 0.0)
		return {"a line of no speed"};
	Change.change(Command.line).category = Command.category;
	return {};
}

reasons propose(transaction &Change, outcome &, set_line_profile const &Command)
{
	if (Change.view().find(Command.line) == nullptr)
		return {std::format("there's no {}", line_name(Command.line))};
	Change.change(Command.line).profile = Command.profile;
	return {};
}

// the free end at the node: the node, the end it holds and the heading a line joined there leaves it with, its curvature and its cant along
// the new line
struct free_end
{
	node const *at{nullptr};
	end_ref held;
	int sense{1}; // of the new line's end
	glm::dvec2 heading{0.0};
	double curvature{0.0};
	double cant{0.0};
	bool curved() const { return std::abs(curvature) > 1e-9 || std::abs(cant) > 0.5; }
};

// a node with the ends on one side of it only: one line, or the two tracks of a turnout starting there
std::optional<free_end> free_end_at(network const &Network, node_id const Id, bool const Start, reasons &Why)
{
	auto const *at{Network.find(Id)};
	if (at == nullptr)
	{
		Why.push_back(std::format("there's no {}", node_name(Id)));
		return std::nullopt;
	}
	auto const turnout_start{at->ends.size() == 2 && (branch_end(Network, at->ends[0]) || branch_end(Network, at->ends[1]))};
	if (at->ends.size() != 1 && false == turnout_start)
	{
		Why.push_back(std::format("{} isn't a free end", node_name(Id)));
		return std::nullopt;
	}
	free_end result;
	result.at = at;
	result.held = turnout_start && branch_end(Network, at->ends[0]) ? at->ends[1] : at->ends[0];
	// the new line lies on the other side of the node: from its start, along the side; to its end, against it
	auto const side{-result.held.side()};
	result.sense = Start ? side : -side;
	result.heading = at->heading * static_cast<double>(result.sense);
	result.curvature = at->curvature * result.sense;
	result.cant = at->cant * result.sense;
	// the end of the diverging track of a turnout, where its curve runs through the frog: a line joined there may start from a straight,
	// the curvature stepping at the end of the turnout as the norms of the track connections allow (tab. 9.15)
	if (laid_by_turnout(Network, result.held.line))
		result.curvature = 0.0;
	return result;
}

// the curve of the radius at the vertex as the join lays it: the cant and the transitions given, or the ones the norms prefer
vertex join_vertex(glm::dvec2 const &Point, double const Radius, join_ends const &Command, norms::profile_id const Profile, norms::line_class const &Class)
{
	auto const preferred{preferred_curve(Profile, Class, Radius)};
	vertex result;
	result.point = Point;
	result.radius = Radius;
	result.cant = Command.cant >= 0.0 ? Command.cant : preferred.cant;
	result.transition_in = Command.transition >= 0.0 ? Command.transition : preferred.transition;
	result.transition_out = result.transition_in;
	return result;
}

// the breaks of the grade line of a line of the length between heights and grades at its ends: none where the even grade between the
// heights differs from both by less than half of what needs no rounding, else one break where the tangents of the ends meet or two
// with a grade between them, their vertical curves of the radius the norms prefer, or the least one which fits
std::optional<std::vector<grade_break>> join_grades(double const Length, double const Start, double const StartGrade, double const End, double const EndGrade, norms::profile_id const Profile,
                                                    norms::line_class const &Class)
{
	double constexpr unrounded{0.001};
	if (auto const even{(End - Start) / Length}; std::abs(StartGrade - even) <= unrounded && std::abs(EndGrade - even) <= unrounded)
		return std::vector<grade_break>{};
	norms::query where;
	where.speed = Class.vmax;
	where.kind = Class.kind;
	where.track = Class.track;
	auto const limits{norms::limits(Profile, norms::parameter::vertical_radius, where)};
	std::vector<double> radii;
	for (auto const *bound : {&limits.prefer, &limits.warn, &limits.block})
		if (bound->has_value())
			radii.push_back((*bound)->value);
	if (radii.empty())
		radii.push_back(5000.0);
	for (auto const radius : radii)
	{
		if (std::abs(StartGrade - EndGrade) > 1e-9)
		{
			auto const at{(End - Start - EndGrade * Length) / (StartGrade - EndGrade)};
			auto const tangent{radius * std::abs(EndGrade - StartGrade) * 0.5};
			if (at - tangent > 1.0 && Length - at - tangent > 1.0)
				return std::vector<grade_break>{{at, Start + StartGrade * at, radius}};
		}
		auto const reach{Length * 0.25};
		auto const first{Start + StartGrade * reach};
		auto const second{End - EndGrade * reach};
		auto const middle{(second - first) / (Length - 2.0 * reach)};
		auto const one{radius * std::abs(middle - StartGrade) * 0.5};
		auto const two{radius * std::abs(EndGrade - middle) * 0.5};
		if (one < reach - 1.0 && two < reach - 1.0 && one + two < Length - 2.0 * reach - 1.0)
			return std::vector<grade_break>{{reach, first, radius}, {Length - reach, second, radius}};
	}
	return std::nullopt;
}

// the tangents the curve of the vertex takes, between the directions
curve_fit join_fit(vertex const &Vertex, glm::dvec2 const &In, glm::dvec2 const &Out, transition_shape const Shape)
{
	return fit_curve(Shape, geometry::signed_angle(In, Out), Vertex.radius, Vertex.transition_in, Vertex.transition_out);
}

// the class of the new line: of the one it goes on from, at the speed given
norms::line_class joined_class(join_ends const &Command, line const &Neighbour)
{
	auto result{Neighbour.category};
	if (Command.vmax > 0.0)
		result.vmax = Command.vmax;
	return result;
}

// a new line from the free ends, its vertices, how its ends go on from their nodes, the grade line meeting the grades of the ends: one
// break where their tangents meet, or two with a grade between them
reasons add_joined(transaction &Change, outcome &Result, join_ends const &Command, free_end const &From, free_end const &To, std::vector<vertex> Vertices)
{
	auto const &view{Change.view()};
	auto const &neighbour{*view.find(From.held.line)};
	auto const profile{view.areas.at({From.at->position.x, From.at->position.z}, {})};
	auto &ids{Change.ids()};
	line joined;
	joined.id = ids.new_line();
	joined.start = Command.from;
	joined.end = Command.to;
	joined.shape.vertices = std::move(Vertices);
	for (auto &vertex : joined.shape.vertices)
		vertex.id = ids.new_vertex();
	joined.shape.transition = neighbour.shape.transition;
	joined.shape.ramp = neighbour.shape.ramp;
	joined.category = joined_class(Command, neighbour);
	joined.profile = neighbour.profile;
	joined.start_continues = From.curved();
	joined.end_continues = To.curved();
	auto const plan{solve(joined.shape, {From.at->position, joined.start_continues, From.curvature, From.cant}, {To.at->position, joined.end_continues, To.curvature, To.cant})};
	if (false == plan.valid())
		return {std::format("no line fits between {} and {}: {}", node_name(Command.from), node_name(Command.to), plan.errors.empty() ? std::string{} : plan.errors.front())};
	auto const breaks{join_grades(plan.length, From.at->position.y, From.at->grade * From.sense, To.at->position.y, To.at->grade * To.sense, profile, joined.category)};
	if (false == breaks.has_value())
		return {std::format("no grade line fits between the grades of {} and {}", node_name(Command.from), node_name(Command.to))};
	joined.shape.grades = *breaks;
	Change.change(Command.from).ends.emplace_back(joined.id, line_end::start, From.sense);
	Change.change(Command.to).ends.emplace_back(joined.id, line_end::end, To.sense);
	Result.lines.push_back(joined.id);
	Change.add(std::move(joined));
	return {};
}

// a curve of a radius laid from the curve at one end of the join to the straight at the other one, its transition at the curved end given
struct curve_on
{
	free_end const *from{nullptr};
	free_end const *to{nullptr};
	transition_shape shape{transition_shape::clothoid};
	double deflection{0.0};
	double radius{0.0};
	double leading{0.0}; // m, the transition at the curved end

	// the curve with the free transition, at the straight end, of the length
	curve_fit fit(double const Free) const
	{
		return from->curved() ? fit_curve(shape, deflection, radius, leading, Free, from->curvature, 0.0) : fit_curve(shape, deflection, radius, Free, leading, 0.0, to->curvature);
	}
	// how much longer than Held its tangent at the curved end is
	double over(double const Free, double const Held, bool &Fits) const
	{
		auto const laid{fit(Free)};
		Fits = laid.error.empty() && false == laid.elements.empty();
		return (from->curved() ? laid.tangent_in : laid.tangent_out) - Held;
	}
	// the length of the free transition which makes the tangent at the curved end as long as Held: none where no such one up to 400 m does
	std::optional<double> free_transition(double const Held) const
	{
		// the first span whose ends lie on both sides of the tangent wanted
		double low{0.0};
		double high{-1.0};
		bool fits{false};
		auto last{over(0.0, Held, fits)};
		auto last_fits{fits};
		for (int step{1}; step <= 200; ++step)
		{
			// every 2 m, as exact as the sum of the steps was
			auto const free{2.0 * step};
			auto const now{over(free, Held, fits)};
			if (fits && last_fits && (now == 0.0 || (now < 0.0) != (last < 0.0)))
			{
				low = free - 2.0;
				high = free;
				break;
			}
			last = now;
			last_fits = fits;
		}
		if (high < 0.0)
			return std::nullopt;
		bool const low_side{over(low, Held, fits) < 0.0};
		for (int i = 0; i < 80; ++i)
		{
			auto const middle{0.5 * (low + high)};
			((over(middle, Held, fits) < 0.0) == low_side ? low : high) = middle;
		}
		return 0.5 * (low + high);
	}
};

// a line going on from the curve at one end to a straight at the other: where the tangents of the ends meet, how far that is from the curved
// end and from the straight one, what it's laid by
struct curved_join
{
	join_ends command;
	free_end const *from{nullptr};
	free_end const *to{nullptr};
	norms::profile_id profile;
	norms::line_class category;
	transition_shape shape{transition_shape::clothoid};
	glm::dvec2 corner{0.0};
	double deflection{0.0};
	double held{0.0}; // the tangent which has to be the curve's own to the bit
	double other{0.0};

	free_end const &curved() const { return from->curved() ? *from : *to; }
	double going_on() const { return 1.0 / std::abs(curved().curvature); }
	// the radii tried: the curve going on, then the ones the norms prefer, the largest first
	std::vector<double> radii() const
	{
		std::vector result{going_on()};
		for (auto const radius : {6000.0, 4000.0, 3000.0, 2000.0, 1500.0, 1200.0, 1000.0, 800.0, 600.0, 500.0, 400.0, 300.0})
			if (radius != going_on())
				result.push_back(radius);
		return result;
	}
	// the curve of the radius: the one at the curved end going on, or another after a transition from it; none where it doesn't fit
	std::optional<vertex> curve_of(double const Radius) const
	{
		vertex result;
		double leading{0.0};
		if (Radius == going_on())
			result.cant = std::abs(curved().cant);
		else
		{
			// a cubic parabola runs between a straight and an arc only
			if (shape == transition_shape::cubic_parabola)
				return std::nullopt;
			auto const preferred{join_vertex(corner, Radius, command, profile, category)};
			result.cant = preferred.cant;
			leading = std::max(1.0, preferred.transition_in);
		}
		curve_on const curve{from, to, shape, deflection, Radius, leading};
		auto const free{curve.free_transition(held)};
		if (false == free.has_value())
			return std::nullopt;
		if (auto const fit{curve.fit(*free)}; false == fit.error.empty() || (from->curved() ? fit.tangent_out : fit.tangent_in) > other)
			return std::nullopt;
		result.point = corner;
		result.radius = Radius;
		result.transition_in = from->curved() ? leading : *free;
		result.transition_out = from->curved() ? *free : leading;
		return result;
	}
};

// a line going on from the curve of one of the ends (a line cut inside one), to a straight end: one curve where the tangents meet, which
// begins right at the curved end, its arc going on or a transition from its curvature to one the norms prefer; the transition at the
// straight end as long as makes the curve begin there
reasons join_curved(transaction &Change, outcome &Result, join_ends const &Command, free_end const &From, free_end const &To)
{
	if (From.curved() && To.curved())
		return {std::format("{} and {} both lie in curves: a line going on from both isn't solved yet", node_name(Command.from), node_name(Command.to))};
	auto const p0{geometry::plan_of(From.at->position)};
	auto const p1{geometry::plan_of(To.at->position)};
	double along{0.0};
	double back{0.0};
	if (false == geometry::lines_cross(p0, From.heading, p1, To.heading, along, back) || along <= 0.0 || back >= 0.0)
		return {std::format("the tangents of {} and {} don't meet ahead of them: no one curve going on from the curved end joins them", node_name(Command.from), node_name(Command.to))};
	auto const &view{Change.view()};
	auto const &neighbour{*view.find(From.held.line)};
	curved_join const join{Command,
	                       &From,
	                       &To,
	                       view.areas.at({From.at->position.x, From.at->position.z}, {}),
	                       joined_class(Command, neighbour),
	                       neighbour.shape.transition,
	                       p0 + From.heading * along,
	                       geometry::signed_angle(From.heading, To.heading),
	                       From.curved() ? along : -back,
	                       From.curved() ? -back : along};
	auto const curved_node{From.curved() ? Command.from : Command.to};
	if (auto const &curved{join.curved()}; curved.curvature * join.deflection <= 0.0 || curved.cant * join.deflection < -0.5)
		return {std::format("the curve at {} turns the other way from the one the line would take", node_name(curved_node))};
	for (auto const radius : join.radii())
		if (auto const curve{join.curve_of(radius)}; curve.has_value() && add_joined(Change, Result, Command, From, To, {*curve}).empty())
			return {};
	return {std::format("no curve going on from {} fits between {} and {}", node_name(curved_node), node_name(Command.from), node_name(Command.to))};
}

// a line between two straight ends: their places and the headings it leaves the one and comes to the other with, what it's laid by
struct straight_join
{
	join_ends command;
	norms::profile_id profile;
	norms::line_class category;
	transition_shape shape{transition_shape::clothoid};
	glm::dvec2 p0{0.0};
	glm::dvec2 p1{0.0};
	glm::dvec2 t0{0.0};
	glm::dvec2 t1{0.0};

	// the radii tried, the largest first: the one given, or from the largest down to the least the norms allow
	std::vector<double> radii() const
	{
		if (command.radius > 0.0)
			return {command.radius};
		std::vector<double> result;
		auto const least{std::max(preferred_curve(profile, category, 1000.0).radius_block, 150.0)};
		for (auto const radius : {10000.0, 8000.0, 6000.0, 5000.0, 4000.0, 3000.0, 2500.0, 2000.0, 1800.0, 1500.0, 1400.0, 1200.0, 1100.0, 1000.0, 900.0, 800.0, 700.0, 600.0, 550.0, 500.0, 450.0,
		                          400.0, 350.0, 300.0, 280.0, 250.0, 220.0, 200.0, 180.0, 150.0})
			if (radius >= least)
				result.push_back(radius);
		return result;
	}
	// one curve where the tangents meet, so far along the one of the start and so far back along the one of the end; none where none fits
	std::vector<vertex> one_curve(double const Along, double const Back) const
	{
		auto const corner{p0 + t0 * Along};
		for (auto const radius : radii())
		{
			auto const candidate{join_vertex(corner, radius, command, profile, category)};
			if (auto const fit{join_fit(candidate, t0, t1, shape)}; false == (fit.error.empty() && fit.tangent_in <= Along && fit.tangent_out <= Back))
				continue;
			return {candidate};
		}
		return {};
	}
	// two curves of the radius, each so far from its end; none where they don't fit
	std::vector<vertex> two_curves_of(double const Radius, double const Reach) const
	{
		auto const a{p0 + t0 * Reach};
		auto const b{p1 - t1 * Reach};
		if (glm::distance(a, b) < 1.0)
			return {};
		auto const middle{glm::normalize(b - a)};
		auto const first{join_vertex(a, Radius, command, profile, category)};
		auto const second{join_vertex(b, Radius, command, profile, category)};
		auto const fit_a{join_fit(first, t0, middle, shape)};
		auto const fit_b{join_fit(second, middle, t1, shape)};
		bool const both{fit_a.error.empty() && fit_b.error.empty() && fit_a.tangent_in <= Reach && fit_b.tangent_out <= Reach && fit_a.tangent_out + fit_b.tangent_in <= glm::distance(a, b)};
		return both ? std::vector{first, second} : std::vector<vertex>{};
	}
	// two curves: out along the heading of the start, into the heading of the end; Ahead: how far ahead of the start the end lies
	std::vector<vertex> two_curves(double const Ahead) const
	{
		for (auto const radius : radii())
			for (auto const share : {1.0 / 3.0, 0.25, 0.4, 0.2, 0.45})
				if (auto result{two_curves_of(radius, Ahead * share)}; false == result.empty())
					return result;
		return {};
	}
};

reasons propose(transaction &Change, outcome &Result, join_ends const &Command)
{
	reasons why;
	auto const &view{Change.view()};
	if (Command.from == Command.to)
		return {"a line can't join a node to itself"};
	auto const from{free_end_at(view, Command.from, true, why)};
	auto const to{free_end_at(view, Command.to, false, why)};
	// an end not found says why in Why
	if (false == from.has_value() || false == to.has_value())
		return why;
	if (from->curved() || to->curved())
		return join_curved(Change, Result, Command, *from, *to);
	auto const &neighbour{*view.find(from->held.line)};
	straight_join const join{Command,
	                         view.areas.at({from->at->position.x, from->at->position.z}, {}),
	                         joined_class(Command, neighbour),
	                         neighbour.shape.transition,
	                         geometry::plan_of(from->at->position),
	                         geometry::plan_of(to->at->position),
	                         from->heading,
	                         to->heading};
	auto const between{join.p1 - join.p0};
	if (glm::distance(join.p0, join.p1) < 1.0)
		return {"the ends are too close to lay a line between them"};

	auto const straight{glm::normalize(between)};
	double along{0.0};
	double back{0.0};
	// facing each other on one straight
	if (std::abs(geometry::signed_angle(join.t0, straight)) <= kParallel && std::abs(geometry::signed_angle(join.t1, straight)) <= kParallel)
		return add_joined(Change, Result, Command, *from, *to, {});
	if (geometry::lines_cross(join.p0, join.t0, join.p1, join.t1, along, back) && along > 0.0 && back < 0.0)
	{
		auto vertices{join.one_curve(along, -back)};
		if (vertices.empty())
			return {std::format("no curve fits between {} and {}: the tangents meet {:.1f} m and {:.1f} m from them", node_name(Command.from), node_name(Command.to), along, -back)};
		return add_joined(Change, Result, Command, *from, *to, std::move(vertices));
	}
	auto const ahead{glm::dot(between, join.t0)};
	if (ahead <= 0.0 || glm::dot(join.t0, join.t1) <= 0.0)
		return {std::format("{} doesn't lie ahead of {}; the line would have to turn back", node_name(Command.to), node_name(Command.from))};
	auto vertices{join.two_curves(ahead)};
	if (vertices.empty())
		return {std::format("no two curves fit between {} and {}", node_name(Command.from), node_name(Command.to))};
	return add_joined(Change, Result, Command, *from, *to, std::move(vertices));
}

reasons propose(transaction &Change, outcome &Result, connect_tracks const &Command)
{
	auto const plan{plan_connection(Change.view(), Command)};
	if (false == plan.fits)
		return plan.reasons;
	auto why{lay_turnout(Change, Result, Command.from, {Command.chainage, Command.type, plan.hand, Command.direction, {}})};
	if (false == why.empty())
		return why;
	auto const first{Result.turnouts.back()};
	why = lay_turnout(Change, Result, Command.to, {plan.chainage, Command.type, plan.hand2, plan.direction, {}});
	if (false == why.empty())
		return why;
	auto const second{Result.turnouts.back()};
	// the line between the ends of their diverging tracks: a straight where they face each other on one, else one arc with no transitions nor
	// cant, the element between the two turnouts; run at the speed of their diverging tracks
	auto const &one{*Change.view().find(first)};
	auto const &other{*Change.view().find(second)};
	auto const speed{std::min(one.speed_diverging, other.speed_diverging)};
	why = propose(Change, Result, join_ends{one.diverging_end, other.diverging_end, 0.0, 0.0, 0.0});
	if (false == why.empty())
		return why;
	// a part of the connection of the tracks (połączenie torów) for the norms, as the tracks of the turnouts are
	auto &between{Change.change(Result.lines.back())};
	between.category.vmax = std::min(between.category.vmax, speed);
	between.category.features |= norms::feature::switch_track;
	return {};
}

reasons propose(transaction &Change, outcome &, delete_line const &Command)
{
	reasons why;
	auto const *found{own_line(Change.view(), Command.line, why)};
	if (found == nullptr)
		return why;
	auto const gone{*found};
	for (auto const end : {line_end::start, line_end::end})
	{
		auto const id{gone.node_at(end)};
		if (Change.view().find(id) == nullptr)
			continue;
		auto &at{Change.change(id)};
		std::erase_if(at.ends, [&gone, end](end_ref const &Ref) { return Ref.line == gone.id && Ref.end == end; });
		if (at.ends.empty())
			Change.erase(id);
	}
	Change.erase(gone.id);
	return {};
}

double constexpr kSameHeight{0.0005}; // m: heights this near are one

// the grade of the line at its end, along the line
double grade_at(line const &Line, line_end const End)
{
	return End == line_end::start ? Line.solved.start.grade : Line.solved.end.grade;
}

// the lines the heights given change: off the heights measured on their tracks, or ending at a node which moves
std::set<line_id> lines_off(network const &Network, follow_heights const &Command, std::set<node_id> const &Moved)
{
	std::set<line_id> result;
	for (auto const &[id, line] : Network.lines())
	{
		if (laid_by_turnout(Network, id))
			continue;
		auto const measured{Command.lines.find(id)};
		if (Moved.contains(line.start) || Moved.contains(line.end) ||
		    (measured != Command.lines.end() && line.solved.valid() &&
		     std::ranges::any_of(measured->second, [&line](height_sample const &Each) { return std::abs(line.solved.elevation(Each.chainage) - Each.elevation) > kSameHeight; })))
			result.insert(id);
	}
	return result;
}

// the grade the tracks go through the node with, along its heading: of the turnout there, the mean of two; of the lines meeting there as
// measured; none at a free end
std::optional<double> grade_through(network const &Network, node const &At, follow_heights const &Command)
{
	double constexpr reach{15.0}; // m
	double turnouts{0.0};
	double lines{0.0};
	int of_turnouts{0};
	int of_lines{0};
	for (auto const &end : At.ends)
	{
		auto const *line{Network.find(end.line)};
		if (line == nullptr || false == line->solved.valid() || branch_end(Network, end))
			continue;
		if (owner_of(Network, end.line) != nullptr)
		{
			turnouts += end.sense * grade_at(*line, end.end);
			++of_turnouts;
			continue;
		}
		auto const measured{Command.lines.find(end.line)};
		auto const at_end{end.end == line_end::start ? 0.0 : line->solved.length};
		auto const grade{measured == Command.lines.end() ? std::nullopt : grade_near(measured->second, at_end, reach)};
		lines += end.sense * grade.value_or(grade_at(*line, end.end));
		++of_lines;
	}
	if (of_turnouts > 0)
		return turnouts / of_turnouts;
	if (of_lines > 1)
		return lines / of_lines;
	return std::nullopt;
}

// what the grade line of the line has to keep at its end
height_end end_kept(network const &Network, line const &Line, line_end const End, follow_heights const &Command)
{
	auto const &at{*Network.find(Line.node_at(End))}; // NOSONAR: the nodes of a line are in the network
	auto const *held{Network.end_of(Line.id, End)};
	auto const through{grade_through(Network, at, Command)};
	if (held == nullptr || false == through.has_value())
		return {at.position.y, std::nullopt};
	return {at.position.y, *through * held->sense};
}

// the main tracks of turnouts one after another run on into each other: the breaks they need for that
void ease_main_tracks(transaction &Change, std::set<line_id> const &Off, follow_heights const &Command)
{
	auto const &view{Change.view()};
	std::map<line_id, std::vector<grade_break>> grades;
	for (auto const id : Off)
	{
		auto const &line{*view.find(id)}; // NOSONAR: the lines off their heights are in the network
		if (owner_of(view, id) == nullptr || false == line.solved.valid())
			continue;
		if (auto const breaks{between_ends(line.solved.length, end_kept(view, line, line_end::start, Command), end_kept(view, line, line_end::end, Command), line.category)}; breaks.has_value() && false == breaks->empty())
			grades[id] = *breaks;
	}
	for (auto const &[id, breaks] : grades)
		Change.change(id).shape.grades = breaks;
}

// the grade line of a line between the turnouts, along the heights of its tracks, its ends at the grades of these
std::optional<std::vector<grade_break>> grade_line(network const &Network, line const &Line, follow_heights const &Command, reasons &Why)
{
	auto const start{end_kept(Network, Line, line_end::start, Command)};
	auto const end{end_kept(Network, Line, line_end::end, Command)};
	auto const length{Line.solved.length};
	std::optional<std::vector<grade_break>> result;
	if (auto const measured{Command.lines.find(Line.id)}; measured != Command.lines.end())
		result = follow_samples(measured->second, length, start, end, Line.category);
	// a short one, or one the ends leave no room to follow its tracks on: evenly between them
	if (false == result.has_value())
		result = between_ends(length, start, end, Line.category);
	if (false == result.has_value())
		Why.push_back(std::format("no grade line of {}, {:.1f} m long and rising by {:.3f} m, fits between the grades at its ends, {:.1f} and {:.1f} per mille", line_name(Line.id), length,
		                          end.elevation - start.elevation, 1000.0 * start.grade.value_or(0.0), 1000.0 * end.grade.value_or(0.0)));
	return result;
}

reasons propose(transaction &Change, outcome &Result, follow_heights const &Command)
{
	auto const &view{Change.view()};
	// the nodes a turnout puts where its tracks end go with it
	std::set<node_id> moved;
	for (auto const &[id, elevation] : Command.nodes)
		if (auto const *at{view.find(id)}; at != nullptr && std::abs(at->position.y - elevation) > kSameHeight)
		{
			moved.insert(id);
			Change.change(id).position.y = elevation;
		}
	auto off{lines_off(view, Command, moved)};
	if (off.empty())
		return {"the lines are at the heights of their tracks already"};
	for (auto const id : off)
		Change.change(id).shape.grades.clear();
	settle(Change);
	// the nodes the turnouts moved with them, the lines going on from there
	for (auto const id : Change.touched_nodes())
		for (auto const &end : view.find(id)->ends) // NOSONAR: the nodes touched here are in the network
			if (false == laid_by_turnout(view, end.line) && off.insert(end.line).second)
				Change.change(end.line).shape.grades.clear();
	ease_main_tracks(Change, off, Command);
	settle(Change);
	reasons why;
	for (auto const id : off)
	{
		auto const &line{*view.find(id)}; // NOSONAR: as above
		if (owner_of(view, id) != nullptr || false == line.solved.valid())
			continue;
		Result.lines.push_back(id);
		if (auto const breaks{grade_line(view, line, Command, why)}; breaks.has_value())
			Change.change(id).shape.grades = *breaks;
	}
	return why;
}

} // namespace

char const *command_name(command const &Command)
{
	static std::array<char const *, std::variant_size_v<command>> constexpr names{"create line", "move vertex",   "set vertex",     "split line",     "join ends",
	                                                                               "delete line", "insert vertex", "remove vertex",  "set grades",     "set line class",
	                                                                               "set line profile", "insert turnout", "move turnout", "change turnout", "remove turnout",
	                                                                               "connect tracks", "take over",     "follow heights"};
	return names[Command.index()];
}

namespace
{

// the BLOCK finding was there before the edit
bool was_there(std::vector<notice> const &Earlier, notice const &Found)
{
	return std::ranges::any_of(Earlier, [&Found](notice const &Old) { return same_finding(Old, Found); });
}

// the line whose vertices the command edits, which lays it anew in place: none for the other commands
std::optional<line_id> reshaped(command const &Command)
{
	return std::visit(
	    []<typename Kind_>(Kind_ const &Each) -> std::optional<line_id> {
		    if constexpr (std::is_same_v<Kind_, move_vertex> || std::is_same_v<Kind_, set_vertex> || std::is_same_v<Kind_, insert_vertex> || std::is_same_v<Kind_, remove_vertex>)
			    return Each.line;
		    else
			    return std::nullopt;
	    },
	    Command);
}

// the joints of the old tracks of a line laid anew stay where they were on the ground: each at the point of the new line nearest to where it
// was, in their order. Kept at their chainages, a curve made wider, which shortens the line, put a joint near its end past it, and the old
// track there went with its name, events and isolated circuit
void follow_joints(transaction &Change, line_id const Id, solved_line const &Before)
{
	auto const *now{Change.view().find(Id)};
	if (now == nullptr || now->hard_splits.empty() || false == Before.valid() || false == now->solved.valid() || now->solved == Before)
		return;
	auto splits{now->hard_splits};
	double previous{0.0};
	for (auto &split : splits)
	{
		split.chainage = std::max(previous, now->solved.nearest(Before.position(std::clamp(split.chainage, 0.0, Before.length))));
		previous = split.chainage;
	}
	if (splits != now->hard_splits)
		Change.change(Id).hard_splits = std::move(splits);
}

// the ones of the ids which the network has already
template <typename Id_> std::set<Id_> known(network const &Network, std::set<Id_> const &Ids)
{
	std::set<Id_> result;
	for (auto const id : Ids)
		if (Network.find(id) != nullptr)
			result.insert(id);
	return result;
}

// what the change breaks, the BLOCK findings which were there in the state before it left out, where that one is given
verdict judged(network const &Network, transaction const &Change, std::optional<network> const &Earlier)
{
	auto const lines{Change.touched_lines()};
	auto const nodes{Change.touched_nodes()};
	auto const turnouts{Change.touched_turnouts()};
	auto result{check(Network, lines, nodes, turnouts)};
	if (Earlier.has_value() && result.reasons.empty() && false == result.blocks.empty())
	{
		auto const there{check(*Earlier, known(*Earlier, lines), known(*Earlier, nodes), known(*Earlier, turnouts)).blocks};
		std::erase_if(result.blocks, [&there](notice const &Found) { return was_there(there, Found); });
	}
	return result;
}

} // namespace

outcome model::execute(command const &Command, edit_policy const Policy)
{
	outcome result;
	// the state before the edit, to tell the BLOCK findings it adds from the ones there were
	std::optional<network> earlier;
	if (Policy == edit_policy::no_new_block)
		earlier = m_network;
	// the lines with joints of old tracks laid as they were, for the joints to follow them: the one the command reshapes, and the ones
	// settle() lays again with it, a line going on from the diverging end of a turnout on it say
	std::map<line_id, solved_line> before;
	if (reshaped(Command).has_value())
		for (auto const &[id, each] : m_network.lines())
			if (false == each.hard_splits.empty())
				before.try_emplace(id, each.solved);
	transaction change{m_network};
	auto why{std::visit([&change, &result](auto const &Each) { return propose(change, result, Each); }, Command)};
	if (why.empty())
	{
		settle(change);
		for (auto const id : change.touched_lines())
			if (auto const laid{before.find(id)}; laid != before.end())
				follow_joints(change, id, laid->second);
		auto found{judged(m_network, change, earlier)};
		// the old tracks taken over as they are may break the norms: told, not refused
		if (std::holds_alternative<take_over>(Command) || std::holds_alternative<follow_heights>(Command))
		{
			result.broken = std::move(found.blocks);
			found.blocks.clear();
		}
		why = found.refusals();
		result.notices = std::move(found.notices);
	}
	if (false == why.empty())
	{
		change.roll_back();
		outcome refused;
		refused.reasons = std::move(why);
		return refused;
	}
	result.done = true;
	m_undo.emplace_back(command_name(Command), change.before(), change.after());
	m_redo.clear();
	return result;
}

namespace
{

// what differs between the two, as it was and as it is
template <typename Map, typename Kept> void changes(Map const &Before, Map const &After, Kept &As_before, Kept &As_after)
{
	for (auto const &[id, now] : After)
		if (auto const earlier{Before.find(id)}; earlier == Before.end() || false == (earlier->second == now))
		{
			As_before[id] = earlier == Before.end() ? std::nullopt : std::optional{earlier->second};
			As_after[id] = now;
		}
	for (auto const &[id, earlier] : Before)
		if (false == After.contains(id))
		{
			As_before[id] = earlier;
			As_after[id] = std::nullopt;
		}
}

} // namespace

bool model::adopt(std::string Name, network const &Network)
{
	step made;
	made.name = std::move(Name);
	changes(m_network.lines(), Network.lines(), made.before.lines, made.after.lines);
	changes(m_network.nodes(), Network.nodes(), made.before.nodes, made.after.nodes);
	changes(m_network.turnouts(), Network.turnouts(), made.before.turnouts, made.after.turnouts);
	if (made.after.lines.empty() && made.after.nodes.empty() && made.after.turnouts.empty())
		return false;
	restore(m_network, made.after);
	m_network.hand_out(Network.handed());
	m_undo.push_back(std::move(made));
	m_redo.clear();
	return true;
}

bool model::undo()
{
	if (m_undo.empty())
		return false;
	auto step{std::move(m_undo.back())};
	m_undo.pop_back();
	restore(m_network, step.before);
	m_redo.push_back(std::move(step));
	return true;
}

bool model::redo()
{
	if (m_redo.empty())
		return false;
	auto step{std::move(m_redo.back())};
	m_redo.pop_back();
	restore(m_network, step.after);
	m_undo.push_back(std::move(step));
	return true;
}

} // namespace layout
