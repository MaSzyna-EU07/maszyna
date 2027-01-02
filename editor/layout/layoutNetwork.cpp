/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "editor/layout/layoutNetwork.hpp"
#include "editor/layout/layoutTurnout.hpp"
#include "editor/editorGeometry.hpp"

#include <algorithm>
#include <cmath>
#include <format>
#include <memory>
#include <utility>

namespace layout
{

namespace
{

double constexpr kHeading{1e-9}; // rad: the ends of a node head the same way within this
double constexpr kCurvature{1e-9}; // 1/m: a smaller difference of the curvature isn't a step
double constexpr kCantStep{0.5}; // mm, as the norms engine takes a step of the cant
double constexpr kGradeBreak{0.002}; // a change of the grade up to 2 per mille needn't be rounded (ST-T1-A6 10.2 pkt 2)

std::string line_name(line_id const Id)
{
	return std::format("line {}", number(Id));
}

std::string node_name(node_id const Id)
{
	return std::format("node {}", number(Id));
}

// the values of the end of the line as the node sees them, along its heading
struct seen_end
{
	glm::dvec2 heading;
	double curvature;
	double cant;
	double grade;
};

seen_end seen(line const &Line, end_ref const &End)
{
	auto const &values{End.end == line_end::start ? Line.solved.start : Line.solved.end};
	auto const sense{static_cast<double>(End.sense)};
	return {values.heading * sense, values.curvature * sense, values.cant * sense, values.grade * sense};
}

// the node takes what the ends it holds tell: the heading of the only one, the curvature and the cant of the first one which doesn't go
// on from it (one going on reads them), the grade of the first; a track a turnout lays first at a node of the turnout's own (the end of a
// diverging track, the ends of a crossing track), which the turnout puts there, a branch of a turnout not at all (the start of a diverging
// track, which leaves the node at the curvature of the main track). True where the curvature or the cant changed
bool derive(network const &Network, node &Node)
{
	auto const before{std::make_pair(Node.curvature, Node.cant)};
	bool graded{false};
	bool curved{false};
	std::vector<end_ref> ends;
	for (auto const &end : Node.ends)
		if (auto const *owner{owner_of(Network, end.line)}; owner != nullptr && owner->start != Node.id && laid_by_turnout(Network, end.line) && false == branch_end(Network, end))
			ends.insert(ends.begin(), end);
		else if (false == branch_end(Network, end))
			ends.push_back(end);
	for (auto const &end : ends)
	{
		auto const *owner{Network.find(end.line)};
		if (owner == nullptr || false == owner->solved.valid())
			continue;
		auto const values{seen(*owner, end)};
		if (Node.ends.size() == 1)
			Node.heading = values.heading;
		if (false == graded)
		{
			Node.grade = values.grade;
			graded = true;
		}
		if (false == curved && false == owner->continues(end.end))
		{
			Node.curvature = values.curvature;
			Node.cant = values.cant;
			curved = true;
		}
	}
	return before != std::make_pair(Node.curvature, Node.cant);
}

// the lines touched by a change laid again and what depends on them with them. The nodes touched take the values of their ends too, the
// lines going on from them laid again where those changed; a few rounds settle it, each line going on from a curve depending on one node at
// each end, a track a turnout lays on the start and the main track of its turnout
class settling
{
  public:
	explicit settling(transaction &Change) : m_change{Change}, m_nodes{Change.touched_nodes()}
	{
		for (auto const id : Change.touched_lines())
			if (Change.view().find(id) != nullptr)
				m_lines.insert(id);
		for (auto const id : Change.touched_turnouts())
			if (Change.view().find(id) != nullptr)
				m_turnouts.insert(id);
	}

	void run()
	{
		int round{0};
		while (round < 8 && false == settled())
		{
			lay_lines();
			lay_turnouts();
			derive_nodes();
			m_lines = std::exchange(m_next, {});
			++round;
		}
	}

  private:
	transaction &m_change;
	std::set<line_id> m_lines; // to lay in this round
	std::set<line_id> m_next; // and in the next one
	std::set<node_id> m_nodes; // to derive in this round
	std::set<turnout_id> m_turnouts; // to lay in this round

	bool settled() const { return m_lines.empty() && m_nodes.empty() && m_turnouts.empty(); }

	// a track of a turnout is laid by the turnout
	void lay_lines()
	{
		auto const &view{m_change.view()};
		for (auto const id : m_lines)
		{
			if (laid_by_turnout(view, id))
			{
				m_turnouts.insert(owner_of(view, id)->id);
				continue;
			}
			auto &laid{m_change.change(id)};
			laid.solved = solve(laid.shape, view.condition(laid, line_end::start), view.condition(laid, line_end::end));
			m_nodes.insert(laid.start);
			m_nodes.insert(laid.end);
		}
	}

	// the turnouts whose main track or start changed lay their tracks, the nodes of their own where they end now, and the lines going on
	// from there laid again
	void lay_turnouts()
	{
		for (auto const &[id, each] : m_change.view().turnouts())
			if (m_lines.contains(each.main) || m_lines.contains(each.main2) || m_nodes.contains(each.start) || m_nodes.contains(each.second))
				m_turnouts.insert(id);
		for (auto const id : m_turnouts)
			lay_turnout(id);
		m_turnouts.clear();
	}

	// the turnout derives what it takes from the line under it again and lays its tracks
	void lay_turnout(turnout_id const Id)
	{
		auto const *existing{m_change.view().find(Id)};
		if (existing == nullptr)
			return;
		auto updated{*existing};
		derive_turnout(m_change.view(), updated);
		if (updated != *existing)
			m_change.change(Id) = updated;
		auto const type{turnout_type_of(updated.type)};
		if (false == type.has_value())
			return;
		auto const laid{lay_tracks(m_change.view(), updated, *type)};
		for (auto const &track : laid.tracks)
			take_track(track);
	}

	// the track as the turnout laid it, the nodes of the turnout's own at its ends
	void take_track(laid_track const &Track)
	{
		auto const *line{m_change.view().find(Track.line)};
		if (line == nullptr)
			return;
		if (Track.solved != line->solved)
			m_change.change(Track.line).solved = Track.solved;
		if (false == Track.solved.valid())
			return;
		if (Track.sets_start)
			move_node(Track.start, Track.solved.start, Track.line);
		if (Track.sets_end)
			move_node(Track.end, Track.solved.end, Track.line);
	}

	// the node put where the track ends now, the other lines meeting at it laid again
	void move_node(node_id const Id, end_values const &Values, line_id const Track)
	{
		auto const *at{m_change.view().find(Id)};
		if (at == nullptr)
			return;
		auto moved{*at};
		moved.position = Values.position;
		moved.heading = Values.heading;
		moved.curvature = Values.curvature;
		moved.cant = Values.cant;
		moved.grade = Values.grade;
		if (moved == *at)
			return;
		m_change.change(Id) = moved;
		m_nodes.insert(Id);
		for (auto const &end : moved.ends)
			if (end.line != Track)
				m_next.insert(end.line);
	}

	// the lines going on from the nodes whose curvature or cant changed are laid in the next round
	void derive_nodes()
	{
		for (auto const id : m_nodes)
		{
			auto const *existing{m_change.view().find(id)};
			if (existing == nullptr)
				continue;
			auto updated{*existing};
			auto const curved{derive(m_change.view(), updated)};
			if (updated != *existing)
				m_change.change(id) = updated;
			if (curved)
				lay_next(updated);
		}
		m_nodes.clear();
	}

	void lay_next(node const &Node)
	{
		for (auto const &end : Node.ends)
			if (auto const *owner{m_change.view().find(end.line)}; owner != nullptr && owner->continues(end.end))
				m_next.insert(end.line);
	}
};

norms::element reversed(norms::element Element, double const Length)
{
	auto const start{Element.start};
	Element.start = Length - (start + Element.length);
	auto const curvature{Element.curvature_start};
	Element.curvature_start = -Element.curvature_end;
	Element.curvature_end = -curvature;
	std::swap(Element.from, Element.to);
	std::swap(Element.open_start, Element.open_end);
	return Element;
}

// the elements run on alike: the same kind, the curvature going on as it did
bool runs_on(norms::element const &A, norms::element const &B)
{
	// two halves of Bloss curves make no Bloss curve
	if (A.kind != B.kind || A.bloss || B.bloss || std::abs(A.curvature_end - B.curvature_start) > kCurvature || A.speed != B.speed || A.features != B.features)
		return false;
	if (A.kind != norms::element_kind::transition)
		return std::abs(A.curvature_start - B.curvature_end) <= kCurvature;
	auto const rate_a{(A.curvature_end - A.curvature_start) / std::max(A.length, 1e-9)};
	auto const rate_b{(B.curvature_end - B.curvature_start) / std::max(B.length, 1e-9)};
	return std::abs(rate_a - rate_b) <= 1e-6 * std::max(std::abs(rate_a), std::abs(rate_b)) + 1e-12;
}

char const *parameter_name(norms::parameter const What)
{
	using enum norms::parameter;
	switch (What)
	{
	case cant_deficiency: return "cant deficiency";
	case cant_excess: return "cant excess";
	case deficiency_jump: return "step of the cant deficiency";
	case cant_gradient: return "cant ramp";
	case cant_rate: return "rate of the cant change";
	case deficiency_rate: return "rate of the cant deficiency change";
	case element_length: return "element length";
	case transition_length: return "transition length";
	case transition_shift: return "transition shift";
	case radius: return "radius";
	case cant: return "cant";
	case cant_min: return "least cant";
	case vertical_radius: return "vertical radius";
	case grade: return "grade";
	case intermediate_length: return "element between steps";
	case profile_boundary: return "arc across a profile boundary";
	case switch_straight: return "element between turnouts";
	default: return "value";
	}
}

// the other end at the node, where it holds two; at the start of a turnout the line it starts from runs on into its main track, its
// diverging track into none. Not into a line of another profile of its own
end_ref const *across(network const &Network, node_id const At, line_id const From, line_end const End)
{
	auto const *at{Network.find(At)};
	if (at == nullptr || branch_end(Network, {From, End, 1}))
		return nullptr;
	end_ref const *from{nullptr};
	std::vector<end_ref const *> others;
	for (auto const &end : at->ends)
		if (end.line == From && end.end == End)
			from = &end;
		else if (false == branch_end(Network, end))
			others.push_back(&end);
	if (from == nullptr || others.size() != 1 || others.front()->side() == from->side())
		return nullptr;
	if (auto const *next{Network.find(others.front()->line)}; next == nullptr || next->profile != Network.find(From)->profile)
		return nullptr;
	return others.front();
}

// the line running on beyond the end of the chain (Ahead) or behind its start, none where nothing does or the chain closes there
std::optional<chain_part> next_part(network const &Network, std::vector<chain_part> const &Chain, bool const Ahead)
{
	auto const &last{Ahead ? Chain.back() : Chain.front()};
	auto const *owner{Network.find(last.line)};
	if (owner == nullptr)
		return std::nullopt;
	auto const leaving{last.forward == Ahead ? line_end::end : line_end::start};
	auto const *other{across(Network, owner->node_at(leaving), last.line, leaving)};
	if (other == nullptr || std::ranges::any_of(Chain, [other](chain_part const &Part) { return Part.line == other->line; }))
		return std::nullopt;
	return chain_part{other->line, other->end == (Ahead ? line_end::start : line_end::end)};
}

// what a turnout makes of its track: a connection of tracks, its frog, bent or not, its own speed; the tracks crossing at a slip or a
// crossing over its crossings (the slip curves its diverging tracks)
void mark_track(turnout const &Turnout, line_id const Track, std::vector<norms::element> &Elements)
{
	auto const diverging{Turnout.diverging == Track || Turnout.diverging2 == Track};
	auto const crossing{Turnout.crossing != line_id::none && false == diverging};
	auto const features{norms::feature::switch_track | (Turnout.movable ? norms::feature::movable_frog : 0u) | (Turnout.bent() ? norms::feature::curved_switch : 0u) |
	                    (diverging ? norms::feature::diverging : 0u) | (crossing ? norms::feature::crossing : 0u)};
	auto const speed{diverging ? Turnout.speed_diverging : Turnout.speed_main};
	for (auto &element : Elements)
	{
		element.features |= features;
		if (speed > 0.0)
			element.speed = std::min(element.speed > 0.0 ? element.speed : speed, speed);
	}
}

// the line run the other way
void turn_round(norms::line &Line, double const Length)
{
	for (auto &element : Line.elements)
		element = reversed(element, Length);
	std::ranges::reverse(Line.elements);
	for (auto &point : Line.cant)
		point = {Length - point.chainage, -point.cant};
	std::ranges::reverse(Line.cant);
	for (auto &grade : Line.grades)
		grade = {Length - (grade.start + grade.length), grade.length, -grade.grade_end, -grade.grade_start};
	std::ranges::reverse(Line.grades);
}

// a line of the chain described on its own, as the chain runs it
norms::line describe_part(network const &Network, line const &Line, bool const Forward)
{
	auto result{described(Line.solved, Line.category)};
	// a line of a connection of the tracks, the track between the turnouts of a crossover, is judged as their tracks are
	if ((Line.category.features & norms::feature::switch_track) != 0u)
		for (auto &element : result.elements)
			element.features |= norms::feature::switch_track;
	if (auto const *switched{owner_of(Network, Line.id)})
		mark_track(*switched, Line.id, result.elements);
	if (false == Forward)
		turn_round(result, Line.solved.length);
	return result;
}

// the part put at the end of the line, from the offset on: an element running on alike made longer, a cant told twice told once
void append(norms::line &Line, norms::line const &Part, double const Offset)
{
	for (auto element : Part.elements)
	{
		element.start += Offset;
		if (Line.elements.empty() || false == runs_on(Line.elements.back(), element))
		{
			Line.elements.push_back(element);
			continue;
		}
		auto &last{Line.elements.back()};
		last.length = element.end() - last.start;
		last.curvature_end = element.curvature_end;
		last.to = element.to;
	}
	for (auto point : Part.cant)
	{
		point.chainage += Offset;
		if (Line.cant.empty() || std::abs(Line.cant.back().chainage - point.chainage) >= 1e-9 || std::abs(Line.cant.back().cant - point.cant) >= 1e-9)
			Line.cant.push_back(point);
	}
	for (auto grade : Part.grades)
	{
		grade.start += Offset;
		Line.grades.push_back(grade);
	}
}

// the ends of the chain are open, and so is an element cut by a turnout: its length isn't its own
void open_ends(std::vector<norms::element> &Elements)
{
	if (Elements.empty())
		return;
	Elements.front().open_start = true;
	Elements.back().open_end = true;
	for (std::size_t i = 1; i < Elements.size(); ++i)
		if ((Elements[i - 1].features & norms::feature::switch_track) != (Elements[i].features & norms::feature::switch_track))
		{
			Elements[i - 1].open_end = true;
			Elements[i].open_start = true;
		}
}

} // namespace

node const *network::find(node_id const Id) const
{
	auto const found{m_nodes.find(Id)};
	return found != m_nodes.end() ? &found->second : nullptr;
}

line const *network::find(line_id const Id) const
{
	auto const found{m_lines.find(Id)};
	return found != m_lines.end() ? &found->second : nullptr;
}

turnout const *network::find(turnout_id const Id) const
{
	auto const found{m_turnouts.find(Id)};
	return found != m_turnouts.end() ? &found->second : nullptr;
}

end_ref const *network::end_of(line_id const Line, line_end const End) const
{
	auto const *owner{find(Line)};
	if (owner == nullptr)
		return nullptr;
	auto const *at{find(owner->node_at(End))};
	if (at == nullptr)
		return nullptr;
	auto const found{std::ranges::find_if(at->ends, [&](end_ref const &Ref) { return Ref.line == Line && Ref.end == End; })};
	return found != at->ends.end() ? std::to_address(found) : nullptr;
}

end_condition network::condition(line const &Line, line_end const End) const
{
	end_condition result;
	auto const *at{find(Line.node_at(End))};
	if (at == nullptr)
		return result;
	result.position = at->position;
	result.continues = Line.continues(End);
	if (auto const *ref{end_of(Line.id, End)}; ref != nullptr && result.continues)
	{
		result.curvature = at->curvature * ref->sense;
		result.cant = at->cant * ref->sense;
	}
	return result;
}

line &transaction::change(line_id const Id)
{
	if (auto &kept{m_before.lines}; false == kept.contains(Id))
	{
		auto const found{m_network.m_lines.find(Id)};
		kept[Id] = found != m_network.m_lines.end() ? std::optional<line>{found->second} : std::nullopt;
	}
	return m_network.m_lines.at(Id);
}

node &transaction::change(node_id const Id)
{
	if (auto &kept{m_before.nodes}; false == kept.contains(Id))
	{
		auto const found{m_network.m_nodes.find(Id)};
		kept[Id] = found != m_network.m_nodes.end() ? std::optional<node>{found->second} : std::nullopt;
	}
	return m_network.m_nodes.at(Id);
}

turnout &transaction::change(turnout_id const Id)
{
	if (auto &kept{m_before.turnouts}; false == kept.contains(Id))
	{
		auto const found{m_network.m_turnouts.find(Id)};
		kept[Id] = found != m_network.m_turnouts.end() ? std::optional<turnout>{found->second} : std::nullopt;
	}
	return m_network.m_turnouts.at(Id);
}

line &transaction::add(line Line)
{
	auto const id{Line.id};
	if (false == m_before.lines.contains(id))
		m_before.lines[id] = m_network.find(id) != nullptr ? std::optional<line>{*m_network.find(id)} : std::nullopt;
	auto &added{m_network.m_lines[id]};
	added = std::move(Line);
	return added;
}

node &transaction::add(node Node)
{
	auto const id{Node.id};
	if (false == m_before.nodes.contains(id))
		m_before.nodes[id] = m_network.find(id) != nullptr ? std::optional<node>{*m_network.find(id)} : std::nullopt;
	auto &added{m_network.m_nodes[id]};
	added = std::move(Node);
	return added;
}

turnout &transaction::add(turnout Turnout)
{
	auto const id{Turnout.id};
	if (false == m_before.turnouts.contains(id))
		m_before.turnouts[id] = m_network.find(id) != nullptr ? std::optional<turnout>{*m_network.find(id)} : std::nullopt;
	auto &added{m_network.m_turnouts[id]};
	added = std::move(Turnout);
	return added;
}

void transaction::erase(line_id const Id)
{
	if (m_network.find(Id) == nullptr)
		return;
	change(Id);
	m_network.m_lines.erase(Id);
}

void transaction::erase(node_id const Id)
{
	if (m_network.find(Id) == nullptr)
		return;
	change(Id);
	m_network.m_nodes.erase(Id);
}

void transaction::erase(turnout_id const Id)
{
	if (m_network.find(Id) == nullptr)
		return;
	change(Id);
	m_network.m_turnouts.erase(Id);
}

std::set<line_id> transaction::touched_lines() const
{
	std::set<line_id> result;
	for (auto const &[id, before] : m_before.lines)
		result.insert(id);
	return result;
}

std::set<node_id> transaction::touched_nodes() const
{
	std::set<node_id> result;
	for (auto const &[id, before] : m_before.nodes)
		result.insert(id);
	return result;
}

std::set<turnout_id> transaction::touched_turnouts() const
{
	std::set<turnout_id> result;
	for (auto const &[id, before] : m_before.turnouts)
		result.insert(id);
	return result;
}

snapshot transaction::after() const
{
	snapshot result;
	for (auto const &[id, before] : m_before.lines)
		result.lines[id] = m_network.find(id) != nullptr ? std::optional<line>{*m_network.find(id)} : std::nullopt;
	for (auto const &[id, before] : m_before.nodes)
		result.nodes[id] = m_network.find(id) != nullptr ? std::optional<node>{*m_network.find(id)} : std::nullopt;
	for (auto const &[id, before] : m_before.turnouts)
		result.turnouts[id] = m_network.find(id) != nullptr ? std::optional<turnout>{*m_network.find(id)} : std::nullopt;
	return result;
}

void transaction::roll_back()
{
	restore(m_network, m_before);
	m_before = {};
}

void restore(network &Network, snapshot const &State)
{
	// through a transaction of its own, which is the friend of the network
	transaction change{Network};
	for (auto const &[id, kept] : State.lines)
	{
		if (kept.has_value())
			change.add(*kept);
		else
			change.erase(id);
	}
	for (auto const &[id, kept] : State.nodes)
	{
		if (kept.has_value())
			change.add(*kept);
		else
			change.erase(id);
	}
	for (auto const &[id, kept] : State.turnouts)
	{
		if (kept.has_value())
			change.add(*kept);
		else
			change.erase(id);
	}
}

turnout const *owner_of(network const &Network, line_id const Line)
{
	auto const *owner{Network.find(Line)};
	return owner != nullptr && owner->turnout != turnout_id::none ? Network.find(owner->turnout) : nullptr;
}

bool branch_end(network const &Network, end_ref const &End)
{
	auto const *owner{owner_of(Network, End.line)};
	if (owner == nullptr || (End.line != owner->diverging && End.line != owner->diverging2))
		return false;
	// a slip curve meets the crossing track or the main one at its end too
	return End.end == line_end::start || owner->crossing != line_id::none;
}

void settle(transaction &Change)
{
	settling{Change}.run();
}

std::vector<chain_part> chain_of(network const &Network, line_id const Line)
{
	std::vector<chain_part> result;
	if (Network.find(Line) == nullptr)
		return result;
	result.emplace_back(Line, true);
	while (auto const ahead{next_part(Network, result, true)})
		result.push_back(*ahead);
	while (auto const behind{next_part(Network, result, false)})
		result.insert(result.begin(), *behind);
	return result;
}

described_chain describe_chain(network const &Network, std::vector<chain_part> const &Chain)
{
	described_chain result;
	double offset{0.0};
	for (auto const &part : Chain)
	{
		// the chain is made of the lines of the network: one gone is a chain out of date, of which the rest is described
		result.starts.push_back(offset);
		if (auto const *owner{Network.find(part.line)})
		{
			append(result.line, describe_part(Network, *owner, part.forward), offset);
			offset += owner->solved.length;
		}
	}
	open_ends(result.line.elements);
	if (false == Chain.empty())
		result.line.name = std::format("l{}", number(Chain.front().line));
	return result;
}

bool same_finding(notice const &Old, notice const &Found)
{
	if (Found.turnout != turnout_id::none || Old.turnout != turnout_id::none)
		return Found.turnout == Old.turnout && Found.text == Old.text;
	if (Old.finding.what != Found.finding.what)
		return false;
	if (auto const margin{1e-6 * std::max(1.0, std::abs(Old.finding.value))}; norms::minimum(Found.finding.what) ? Found.finding.value < Old.finding.value - margin : Found.finding.value > Old.finding.value + margin)
		return false;
	for (auto const &a : Old.along)
		for (auto const &b : Found.along)
			if (glm::distance(a, b) <= 1.5)
				return true;
	return false;
}

std::vector<std::string> verdict::refusals() const
{
	auto result{reasons};
	for (auto const &block : blocks)
		result.push_back(block.turnout != turnout_id::none ? block.text : std::format("{} at {:.1f} m: {}", line_name(block.line), block.chainage, block.text));
	return result;
}

std::string finding_text(norms::finding const &Finding)
{
	auto text{std::format("{} {:.4g}, the limit {:.4g}", parameter_name(Finding.what), Finding.value, Finding.limit)};
	if (false == Finding.from.document.empty())
		text += std::format(" ({} {})", Finding.from.document, Finding.from.place);
	return text;
}

namespace
{

// the invariants of the line: laid between its nodes, which know its ends
void check_line(network const &Network, line const &Line, verdict &Result)
{
	for (auto const &error : Line.solved.errors)
		Result.reasons.push_back(std::format("{}: {}", line_name(Line.id), error));
	if (Line.start == Line.end)
		Result.reasons.push_back(std::format("{} starts and ends at {}", line_name(Line.id), node_name(Line.start)));
	if (Line.turnout != turnout_id::none)
	{
		auto const *owner{Network.find(Line.turnout)};
		auto const tracks{owner != nullptr ? tracks_of(*owner) : std::vector<line_id>{}};
		if (std::ranges::find(tracks, Line.id) == tracks.end())
			Result.reasons.push_back(std::format("{} is a track of turnout {}, which hasn't it", line_name(Line.id), number(Line.turnout)));
	}
	for (auto const end : {line_end::start, line_end::end})
	{
		if (Network.find(Line.node_at(end)) == nullptr)
			Result.reasons.push_back(std::format("{}: no {} at its {}", line_name(Line.id), node_name(Line.node_at(end)), end == line_end::start ? "start" : "end"));
		else if (Network.end_of(Line.id, end) == nullptr)
			Result.reasons.push_back(std::format("{} doesn't hold the {} of {}", node_name(Line.node_at(end)), end == line_end::start ? "start" : "end", line_name(Line.id)));
	}
}

// a track of the turnout carrying the line through the node on the side of it the end lies on (SameSide), or on the other one
bool carried(network const &Network, node const &Node, turnout_id const Turnout, end_ref const &End, bool const SameSide)
{
	return std::ranges::any_of(Node.ends, [&Network, &End, Turnout, SameSide](end_ref const &Each) {
		auto const *owner{owner_of(Network, Each.line)};
		return owner != nullptr && owner->id == Turnout && false == branch_end(Network, Each) && (Each.side() == End.side()) == SameSide;
	});
}

// the ends the line runs through the node by. A leg of a turnout: a branch of it (the start of a diverging track, the end of a slip curve)
// beside a track of it which carries the line through the node, on its side of the node; one line at most on the other
std::vector<end_ref> ends_through(network const &Network, node const &Node, verdict &Result)
{
	std::vector<end_ref> ends;
	for (auto const &end : Node.ends)
	{
		if (auto const *switched{branch_end(Network, end) ? owner_of(Network, end.line) : nullptr}; switched == nullptr)
			ends.push_back(end);
		else if (carried(Network, Node, switched->id, end, true))
			continue;
		else if (carried(Network, Node, switched->id, end, false))
			Result.reasons.push_back(std::format("{}: the tracks of turnout {} leave it to both sides", node_name(Node.id), number(switched->id)));
		else
			Result.reasons.push_back(std::format("{}: a diverging track of turnout {} meets it, no other track of it does", node_name(Node.id), number(switched->id)));
	}
	return ends;
}

// the line of the end ends at the node and runs on through it
void check_end(network const &Network, node const &Node, end_ref const &End, verdict &Result)
{
	auto const *owner{Network.find(End.line)};
	if (owner == nullptr || owner->node_at(End.end) != Node.id || std::abs(End.sense) != 1)
	{
		Result.reasons.push_back(std::format("{} holds an end of {}, which doesn't end there", node_name(Node.id), line_name(End.line)));
		return;
	}
	if (false == owner->solved.valid())
		return;
	if (auto const &values{End.end == line_end::start ? owner->solved.start : owner->solved.end}; values.position != Node.position)
		Result.reasons.push_back(std::format("{} doesn't end at {}", line_name(End.line), node_name(Node.id)));
	auto const met{seen(*owner, End)};
	if (auto const kink{std::abs(geometry::signed_angle(Node.heading, met.heading))}; kink > kHeading)
		Result.reasons.push_back(std::format("{} meets {} at an angle of {:.6f} deg", line_name(End.line), node_name(Node.id), glm::degrees(kink)));
	if (std::abs(met.cant - Node.cant) > kCantStep)
		Result.reasons.push_back(std::format("the cant steps by {:.1f} mm at {} where {} meets it", std::abs(met.cant - Node.cant), node_name(Node.id), line_name(End.line)));
	if (std::abs(met.grade - Node.grade) > kGradeBreak)
		Result.reasons.push_back(std::format("the grade breaks by {:.1f} per mille at {} with no vertical curve", 1000.0 * std::abs(met.grade - Node.grade), node_name(Node.id)));
	// a step of the curvature, which the norms judge along the chain (the step of the cant deficiency); one going on from the node
	// has its curvature by construction
	if (owner->continues(End.end) && std::abs(met.curvature - Node.curvature) > kCurvature)
		Result.reasons.push_back(std::format("{} goes on from the curve of {} at another curvature", line_name(End.line), node_name(Node.id)));
}

// the invariants of the node: its ends exist, two at most, on its two sides, and run on as one track through it
void check_node(network const &Network, node const &Node, verdict &Result)
{
	if (Node.ends.empty())
		Result.reasons.push_back(std::format("{} holds no end of a line", node_name(Node.id)));
	auto const ends{ends_through(Network, Node, Result)};
	if (ends.size() > 2)
		Result.reasons.push_back(std::format("{} holds {} ends; more than two meet only at a leg of a turnout", node_name(Node.id), Node.ends.size()));
	if (ends.size() == 2 && ends[0].side() == ends[1].side())
		Result.reasons.push_back(std::format("{}: both lines lie on the same side of it", node_name(Node.id)));
	for (auto const &end : Node.ends)
		check_end(Network, Node, end, Result);
}

// the findings of the norms along the chain, each by the class of the line it's on: the chain judged by each of the classes of its lines, the
// findings on the lines of that class kept. At the node of two lines of other classes the worse one of the two
std::vector<norms::finding> findings_of(network const &Network, std::vector<chain_part> const &Chain, described_chain const &Described, norms::area_map const &Areas)
{
	auto const class_at = [&](double const Chainage) -> norms::line_class const & {
		auto const next{std::ranges::upper_bound(Described.starts, Chainage)};
		auto const part{next == Described.starts.begin() ? 0 : std::distance(Described.starts.begin(), next) - 1};
		return Network.find(Chain[static_cast<std::size_t>(part)].line)->category; // NOSONAR: the lines of the chain are in the network
	};
	std::vector<norms::line_class> classes;
	for (auto const &part : Chain)
		if (auto const &own{Network.find(part.line)->category}; std::ranges::find(classes, own) == classes.end()) // NOSONAR: as above
			classes.push_back(own);
	if (classes.size() == 1)
		return norms::evaluate(Described.line, classes.front(), Areas);
	std::vector<norms::finding> result;
	for (auto const &own : classes)
		for (auto const &finding : norms::evaluate(Described.line, own, Areas))
		{
			// over a stretch by the line its middle is on, at a point by the lines on both sides of it
			if (auto const middle{finding.chainage + 0.5 * finding.length}; class_at(middle - 1e-6) != own && class_at(middle + 1e-6) != own)
				continue;
			auto const same{std::ranges::find_if(result, [&finding](norms::finding const &Each) { return Each.what == finding.what && Each.element == finding.element && std::abs(Each.chainage - finding.chainage) < 1e-6; })};
			if (same == result.end())
				result.push_back(finding);
			else if (finding.level > same->level)
				*same = finding;
		}
	std::ranges::stable_sort(result, {}, &norms::finding::chainage);
	return result;
}

// the part of the chain at the chainage along it
std::size_t part_at(described_chain const &Described, double const Chainage)
{
	auto const next{std::ranges::upper_bound(Described.starts, Chainage + 1e-9)};
	return next == Described.starts.begin() ? 0 : static_cast<std::size_t>(next - Described.starts.begin()) - 1;
}

glm::dvec2 position_at(network const &Network, std::vector<chain_part> const &Chain, described_chain const &Described, double const Chainage)
{
	auto const part{part_at(Described, Chainage)};
	auto const &line{Network.find(Chain[part].line)->solved}; // NOSONAR: every line of the chain is in the network (check_norms())
	auto const local{Chainage - Described.starts[part]};
	return line.position(std::clamp(Chain[part].forward ? local : line.length - local, 0.0, line.length));
}

// where along the chain the finding is: the element it's on, as points of the plan 2 m apart at most, and its own place
std::vector<glm::dvec2> points_along(network const &Network, std::vector<chain_part> const &Chain, described_chain const &Described, norms::finding const &Finding)
{
	std::vector<glm::dvec2> result;
	auto const &elements{Described.line.elements};
	auto const &element{elements[std::min(Finding.element, elements.size() - 1)]};
	auto const count{std::clamp(static_cast<int>(std::ceil(element.length / 2.0)), 1, 256)};
	for (int i = 0; i <= count; ++i)
		result.push_back(position_at(Network, Chain, Described, element.start + element.length * i / count));
	result.push_back(position_at(Network, Chain, Described, Finding.chainage));
	return result;
}

// the norms along the chain: the BLOCK limits passed anywhere on it, the notices on the lines given
void judge_chain(network const &Network, std::vector<chain_part> const &Chain, std::set<line_id> const &Lines, verdict &Result)
{
	auto const described{describe_chain(Network, Chain)};
	auto const &first{*Network.find(Chain.front().line)}; // NOSONAR: every line of the chain is in the network (check_norms())
	// the profile of the lines' own wins over the areas: the lines of a chain have the same
	auto areas{Network.areas};
	if (first.profile.has_value())
		areas.lines.emplace(areas.lines.begin(), described.line.name, *first.profile);
	for (auto const &finding : findings_of(Network, Chain, described, areas))
	{
		if (finding.level == norms::tier::none)
			continue;
		// the line it's on, by the chainage along the chain
		auto const part{part_at(described, finding.chainage)};
		auto const &owner{*Network.find(Chain[part].line)}; // NOSONAR: as above
		auto const along{finding.chainage - described.starts[part]};
		notice found{owner.id, Chain[part].forward ? along : owner.solved.length - along, finding, finding_text(finding)};
		if (finding.level == norms::tier::block)
		{
			found.along = points_along(Network, Chain, described, finding);
			Result.blocks.push_back(std::move(found));
		}
		else if (Lines.contains(owner.id))
			Result.notices.push_back(std::move(found));
	}
}

void check_norms(network const &Network, std::set<line_id> const &Lines, verdict &Result)
{
	std::set<line_id> done;
	for (auto const id : Lines)
	{
		if (done.contains(id) || Network.find(id) == nullptr)
			continue;
		auto const chain{chain_of(Network, id)};
		for (auto const &part : chain)
			done.insert(part.line);
		// none where a line of the chain isn't laid
		if (std::ranges::all_of(chain, [&Network](chain_part const &Part) {
			    auto const *line{Network.find(Part.line)};
			    return line != nullptr && line->solved.valid();
		    }))
			judge_chain(Network, chain, Lines, Result);
	}
}

// the turnouts whose legs end at the node
void add_turnouts(network const &Network, node const &Node, std::set<turnout_id> &Turnouts)
{
	for (auto const &end : Node.ends)
		if (auto const *switched{owner_of(Network, end.line)})
			Turnouts.insert(switched->id);
}

} // namespace

verdict check(network const &Network, std::set<line_id> const &Lines, std::set<node_id> const &Nodes, std::set<turnout_id> const &Turnouts)
{
	verdict result;
	std::set<node_id> nodes{Nodes};
	std::set<turnout_id> turnouts;
	for (auto const id : Turnouts)
		if (Network.find(id) != nullptr)
			turnouts.insert(id);
	for (auto const id : Lines)
	{
		auto const *owner{Network.find(id)};
		if (owner == nullptr)
			continue;
		check_line(Network, *owner, result);
		nodes.insert(owner->start);
		nodes.insert(owner->end);
		if (owner->turnout != turnout_id::none && Network.find(owner->turnout) != nullptr)
			turnouts.insert(owner->turnout);
	}
	for (auto const id : nodes)
		if (auto const *at{Network.find(id)}; at != nullptr)
		{
			check_node(Network, *at, result);
			// a turnout whose leg it is, and whose ramps it may come near
			add_turnouts(Network, *at, turnouts);
		}
	// the lines of the turnouts touched are judged with them
	std::set<line_id> lines{Lines};
	// the turnouts are the owners of lines found in the network
	std::erase_if(turnouts, [&Network](turnout_id const Id) { return Network.find(Id) == nullptr; });
	for (auto const id : turnouts)
		for (auto const track : tracks_of(*Network.find(id))) // NOSONAR: the turnouts not found were taken out above
			lines.insert(track);
	if (false == result.reasons.empty())
		return result;
	for (auto const id : turnouts)
		check_turnout(Network, *Network.find(id), result); // NOSONAR: the turnouts not found were taken out above
	if (result.reasons.empty())
		check_norms(Network, lines, result);
	return result;
}

verdict check_all(network const &Network)
{
	std::set<line_id> lines;
	std::set<node_id> nodes;
	std::set<turnout_id> turnouts;
	for (auto const &[id, owner] : Network.lines())
		lines.insert(id);
	for (auto const &[id, at] : Network.nodes())
		nodes.insert(id);
	for (auto const &[id, each] : Network.turnouts())
		turnouts.insert(id);
	return check(Network, lines, nodes, turnouts);
}

} // namespace layout
