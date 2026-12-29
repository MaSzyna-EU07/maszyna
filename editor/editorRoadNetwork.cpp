/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "editor/editorRoadNetwork.hpp"
#include "editor/editorGeometry.hpp"
#include "utilities/functionref.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <map>
#include <numbers>
#include <optional>
#include <utility>

namespace road_network
{

namespace
{

double constexpr samePoint{0.01}; // m, the ends of the roads of a map meet to the centimetre
double constexpr cornerRoom{4.0}; // m of an arm past the point where its edge meets the edge of the next one, as the road tool has it
double constexpr leastCornerRoom{1.0}; // where the roads between the junctions are short
double constexpr shortestPiece{2.0};
double constexpr simplifyBy{0.3}; // m, the points of the map this near the line through the others say nothing
double constexpr bendDeviation{1.0}; // m, an arc leaves the corner of the map by about this much where there's room
double constexpr headingReach{12.0}; // m, a road leaves a junction the way it goes over this length
double constexpr edgeRoom{30.0}; // m, a road is cut at the edge of the rectangle at least this far from its junctions
double constexpr joinRoom{12.0}; // m, a road led into one laid before ends this far from its edge, the rest is the junction's
double constexpr laidStep{3.0}; // m, a road laid before is looked for at places this far from one another
double constexpr shortestLaid{20.0}; // m, less of a road laid along another one is a junction it leads to, or a road it crosses
double constexpr shortestFree{8.0}; // m, less of a road left to lay isn't worth it
double const sharpest{glm::radians(15.0)};
double const widestCorner{glm::radians(120.0)}; // arms further apart don't have to make room for each other
std::size_t constexpr mostArms{4};

using Key = std::pair<std::int64_t, std::int64_t>;
using Line = std::vector<glm::dvec2>;

Key keyOf(glm::dvec2 const &Point)
{
	return {std::llround(Point.x / samePoint), std::llround(Point.y / samePoint)};
}

double angleBetween(glm::dvec2 const &One, glm::dvec2 const &Other)
{
	return std::acos(std::clamp(glm::dot(One, Other), -1.0, 1.0));
}

double lengthOf(Line const &Points)
{
	double length{0.0};
	for (std::size_t i = 1; i < Points.size(); ++i)
		length += glm::distance(Points[i - 1], Points[i]);
	return length;
}

double fromSegment(glm::dvec2 const &Point, glm::dvec2 const &Start, glm::dvec2 const &End)
{
	auto const along{End - Start};
	auto const square{glm::dot(along, along)};
	auto const t{square > 0.0 ? std::clamp(glm::dot(Point - Start, along) / square, 0.0, 1.0) : 0.0};
	return glm::distance(Point, Start + along * t);
}

// the points which matter, by the way of Douglas and Peucker
Line simplified(Line const &Points)
{
	std::vector<char> kept(Points.size(), 0);
	kept.front() = 1;
	kept.back() = 1;
	std::vector<std::pair<std::size_t, std::size_t>> waiting{{0, Points.size() - 1}};
	while (false == waiting.empty())
	{
		auto const [first, last]{waiting.back()};
		waiting.pop_back();
		double worst{simplifyBy};
		auto at{none};
		for (auto i{first + 1}; i < last; ++i)
			if (auto const away{fromSegment(Points[i], Points[first], Points[last])}; away > worst)
			{
				worst = away;
				at = i;
			}
		if (at == none)
			continue;
		kept[at] = 1;
		waiting.emplace_back(first, at);
		waiting.emplace_back(at, last);
	}
	Line made;
	for (std::size_t i = 0; i < Points.size(); ++i)
		if (kept[i] != 0)
			made.push_back(Points[i]);
	return made;
}

struct LinkEnd
{
	std::size_t link{0};
	bool atEnd{false};
};

// a road between two nodes
struct Link
{
	std::size_t road{0};
	Line points;
	std::array<std::size_t, 2> nodes{none, none};
	std::array<double, 2> cut{0.0, 0.0}; // m taken off its ends which lead to no junction
	std::array<RunEnd, 2> open; // what the ends which lead to no node lead to
	bool gone{false};
};

struct Node
{
	glm::dvec2 at{0.0};
	std::vector<LinkEnd> ends;
	std::vector<double> reaches; // of the arms of a junction, from its middle
};

// a part of a link, by the distance along it, with a road laid before or without one
struct Stretch
{
	double from{0.0};
	double to{0.0};
	bool laid{false};
};

// the stretches with a road laid, or the ones without, shorter than the least made a part of the ones beside them
void passOver(std::vector<Stretch> &Stretches, bool const Laid, double const Least)
{
	std::vector<Stretch> kept;
	for (auto const &stretch : Stretches)
	{
		auto next{stretch};
		if (Stretches.size() > 1 && next.laid == Laid && next.to - next.from < Least)
			next.laid = false == Laid;
		if (kept.empty() || kept.back().laid != next.laid)
			kept.push_back(next);
		else
			kept.back().to = next.to;
	}
	Stretches = std::move(kept);
}

class Planner
{
  public:
	Planner(std::vector<Road> const &Roads, Ground const &On) : m_roads{Roads}, m_ground{On} {}
	Network Make()
	{
		split();
		fence();
		leaveLaid();
		settle();
		makeJunctions();
		makeRuns();
		return std::move(m_made);
	}

  private:
	void split();
	void addLink(std::size_t Road, Line Points);
	void fence();
	void fenceLink(std::size_t At);
	std::vector<char> bridgesWithin() const;
	void leaveLaid();
	void leadInto(std::size_t At);
	std::vector<Stretch> freeOf(Link const &Of) const;
	void addPart(Link const &Of, double From, double To);
	void settle();
	bool settleOnce();
	void sift(std::size_t At);
	void setReaches(Node &Of, double Room) const;
	bool makeRoom(std::size_t At);
	bool merge(std::size_t At);
	void absorb(std::size_t At, std::size_t Into);
	void drop(std::size_t At);
	void detach(std::size_t At, LinkEnd const &End);
	void makeJunctions();
	void makeRuns();
	void makeRun(LinkEnd From);
	std::vector<LinkEnd> chainOf(LinkEnd From);
	void emit(std::vector<LinkEnd> const &Chain);
	RunEnd endOf(LinkEnd const &Of, glm::dvec2 const &At, glm::dvec2 const &Away);

	Road const &roadOf(std::size_t const At) const { return m_roads[m_links[At].road]; }
	bool plain(Node const &Of) const;
	bool junction(Node const &Of) const { return Of.ends.size() > 2 || (Of.ends.size() == 2 && false == plain(Of)); }
	bool junctionAt(std::size_t const Of) const { return junction(m_nodes[Of]); }
	double reachOf(LinkEnd const &End) const;
	// the way the link leaves the place its node is at
	glm::dvec2 heading(LinkEnd const &End, glm::dvec2 const &From) const;
	// the points of the link from the end given on
	Line pointsFrom(LinkEnd const &End) const;
	Line trimmed(std::size_t At) const;
	void remark(Fault What, glm::dvec2 const &At, std::size_t Road) { m_made.remarks.emplace_back(What, At, Road); }

	std::vector<Road> const &m_roads;
	Ground const &m_ground;
	std::vector<Link> m_links;
	std::vector<Node> m_nodes;
	std::map<Key, std::size_t> m_nodeAt;
	std::vector<std::size_t> m_junctionOf; // of the nodes, in what's made
	std::vector<char> m_done; // the links laid in a run
	Network m_made;
};

void Planner::addLink(std::size_t const Road, Line Points)
{
	Line cleaned;
	for (auto const &point : Points)
		if (cleaned.empty() || glm::distance(cleaned.back(), point) > 0.05)
			cleaned.push_back(point);
	// the end stays where the other roads have it
	if (cleaned.size() > 1)
		cleaned.back() = Points.back();
	if (cleaned.size() < 2)
		return;
	Link link{.road = Road, .points = std::move(cleaned)};
	for (std::size_t end = 0; end < 2; ++end)
	{
		auto const &point{end == 0 ? link.points.front() : link.points.back()};
		auto const [found, added]{m_nodeAt.try_emplace(keyOf(point), m_nodes.size())};
		if (added)
			m_nodes.push_back({.at = point});
		link.nodes[end] = found->second;
		m_nodes[found->second].ends.push_back({m_links.size(), end == 1});
	}
	m_links.push_back(std::move(link));
}

// the roads cut where another one ends at a point of theirs, or has the same point; a raised road only where one ends
void Planner::split()
{
	struct Use
	{
		int ends{0};
		int within{0};
	};
	std::map<Key, Use> uses;
	for (auto const &road : m_roads)
		for (std::size_t i = 0; i < road.axis.size(); ++i)
		{
			auto &use{uses[keyOf(road.axis[i])]};
			if (i == 0 || i + 1 == road.axis.size())
				++use.ends;
			else if (false == road.raised)
				++use.within;
		}
	for (std::size_t index = 0; index < m_roads.size(); ++index)
	{
		auto const &road{m_roads[index]};
		Line part;
		for (std::size_t i = 0; i < road.axis.size(); ++i)
		{
			part.push_back(road.axis[i]);
			if (auto const &use{uses[keyOf(road.axis[i])]}; i == 0 || i + 1 == road.axis.size() || (use.ends == 0 && (road.raised || use.within < 2)))
				continue;
			addLink(index, std::exchange(part, {road.axis[i]}));
		}
		if (part.size() > 1)
			addLink(index, std::move(part));
	}
}

bool Planner::plain(Node const &Of) const
{
	// where a road gains or loses lanes there's a junction of its two parts
	return roadOf(Of.ends[0].link).lanes == roadOf(Of.ends[1].link).lanes;
}

// the part of a line between two places given by their distance along it
Line partOf(Line const &Points, double const From, double const To)
{
	Line part;
	double before{0.0};
	for (std::size_t i = 1; i < Points.size(); ++i)
	{
		auto const length{glm::distance(Points[i - 1], Points[i])};
		auto const first{std::max(From, before)};
		if (auto const last{std::min(To, before + length)}; length > 0.0 && first < last)
		{
			if (part.empty())
				part.push_back(glm::mix(Points[i - 1], Points[i], (first - before) / length));
			part.push_back(glm::mix(Points[i - 1], Points[i], (last - before) / length));
		}
		before += length;
	}
	return part;
}

// the place where something changes between two others, found by halving: Before tells whether a place is still like the lower one
std::pair<double, double> halved(double Low, double High, int const Turns, function_ref<bool(double)> const Before)
{
	for (int turn = 0; turn < Turns; ++turn)
	{
		auto const middle{0.5 * (Low + High)};
		(Before(middle) ? Low : High) = middle;
	}
	return {Low, High};
}

// where the line goes in and out of the rectangle, by the distance along it, with its two ends when they're inside
std::vector<double> crossingsOf(Line const &Points, std::pair<glm::dvec2, glm::dvec2> const &Within)
{
	auto const inside = [&Within](glm::dvec2 const &Point) { return Point.x >= Within.first.x && Point.x < Within.second.x && Point.y >= Within.first.y && Point.y < Within.second.y; };
	double constexpr step{1.0};
	std::vector<double> places;
	auto was{inside(Points.front())};
	if (was)
		places.push_back(0.0);
	double before{0.0};
	for (std::size_t i = 1; i < Points.size(); ++i)
	{
		auto const length{glm::distance(Points[i - 1], Points[i])};
		auto const steps{std::max(1, static_cast<int>(std::ceil(length / step)))};
		for (int k = 1; k <= steps; ++k)
		{
			auto const t{static_cast<double>(k) / steps};
			auto const is{inside(glm::mix(Points[i - 1], Points[i], t))};
			if (is != was)
			{
				// halved down to the edge itself, for both sides of it to get the same place
				auto const [low, high]{halved(static_cast<double>(k - 1) / steps, t, 40, [&inside, &Points, i, was](double const Middle) { return inside(glm::mix(Points[i - 1], Points[i], Middle)) == was; })};
				places.push_back(before + 0.5 * (low + high) * length);
			}
			was = is;
		}
		before += length;
	}
	if (was)
		places.push_back(before);
	return places;
}

// the link left with its parts within the rectangle, each cut away from the junctions at its ends
void Planner::fenceLink(std::size_t const At)
{
	auto const link{m_links[At]};
	auto const length{lengthOf(link.points)};
	auto const places{crossingsOf(link.points, *m_ground.within)};
	if (places.size() == 2 && places.front() <= 0.0 && places.back() >= length)
		return;
	auto const room{std::min(edgeRoom, 0.5 * length)};
	drop(At);
	for (std::size_t i = 0; i + 1 < places.size(); i += 2)
	{
		auto const whole{std::array{places[i] <= 0.0, places[i + 1] >= length}};
		auto const from{whole[0] ? 0.0 : std::clamp(places[i], room, length - room)};
		auto const to{whole[1] ? length : std::clamp(places[i + 1], room, length - room)};
		addPart(link, from, to);
	}
}

// a part of a link taken out: an end of it which is the link's own leads where that one did, another one is a cut
void Planner::addPart(Link const &Of, double const From, double const To)
{
	Link part{.road = Of.road, .points = partOf(Of.points, From, To)};
	if (To - From < shortestPiece || part.points.size() < 2)
		return;
	std::array const own{From <= 0.0, To >= lengthOf(Of.points)};
	for (std::size_t end = 0; end < 2; ++end)
	{
		if (false == own[end])
			part.open[end] = {.kind = EndKind::edge, .at = end == 0 ? part.points.front() : part.points.back()};
		else if (Of.nodes[end] == none)
			part.open[end] = Of.open[end];
		else
		{
			part.nodes[end] = Of.nodes[end];
			m_nodes[Of.nodes[end]].ends.push_back({m_links.size(), end == 1});
		}
	}
	m_links.push_back(std::move(part));
}

void Planner::fence()
{
	if (false == m_ground.within.has_value())
		return;
	auto const whole{bridgesWithin()};
	for (std::size_t i = 0; i < whole.size(); ++i)
		if (whole[i] == 0)
			fenceLink(i);
}

// the links of the bridges which reach into the rectangle, each bridge with all of the links it goes on in
std::vector<char> Planner::bridgesWithin() const
{
	std::vector<char> within(m_links.size(), 0);
	std::vector<std::size_t> found;
	auto const take = [this, &within, &found](std::size_t const At) {
		if (within[At] != 0 || false == roadOf(At).raised)
			return;
		within[At] = 1;
		found.push_back(At);
	};
	auto const takeAt = [this, &take](std::size_t const Node) {
		for (auto const &end : m_nodes[Node].ends)
			take(end.link);
	};
	for (std::size_t i = 0; i < m_links.size(); ++i)
		if (roadOf(i).raised && false == crossingsOf(m_links[i].points, *m_ground.within).empty())
			take(i);
	while (false == found.empty())
	{
		auto const nodes{m_links[found.back()].nodes};
		found.pop_back();
		for (auto const node : nodes)
			if (node != none)
				takeAt(node);
	}
	return within;
}

// the parts of the link with no road laid there yet, from and to along it
std::vector<Stretch> Planner::freeOf(Link const &Of) const
{
	auto const length{lengthOf(Of.points)};
	if (false == static_cast<bool>(m_ground.laid))
		return {{0.0, length, false}};
	auto const laidAt = [this, &Of, length](double const Place) {
		auto const part{partOf(Of.points, 0.0, std::clamp(Place, 0.01, length))};
		return false == part.empty() && m_ground.laid(part.back(), Of.road);
	};
	std::vector<Stretch> stretches{{0.0, 0.0, laidAt(0.0)}};
	auto const steps{std::max(2, static_cast<int>(std::ceil(length / laidStep)))};
	for (int step = 1; step <= steps; ++step)
	{
		auto const place{length * step / steps};
		if (laidAt(place) != stretches.back().laid)
		{
			auto const high{halved(length * (step - 1) / steps, place, 8, [&laidAt, &stretches](double const Middle) { return laidAt(Middle) == stretches.back().laid; }).second};
			stretches.back().to = high;
			stretches.emplace_back(high, high, false == stretches.back().laid);
		}
		stretches.back().to = place;
	}
	// a chink between what's laid is none; and where a road laid is met or crossed, a bit of it is found
	passOver(stretches, false, std::min(shortestFree, 0.4 * length));
	passOver(stretches, true, std::min(shortestLaid, 0.45 * length));
	std::erase_if(stretches, [](Stretch const &Stretch) { return Stretch.laid; });
	return stretches;
}

// what was laid before taken out of the links, and what met it there is to be led into it; the ones not wanted go without a trace
void Planner::leaveLaid()
{
	std::vector<char> laidAt(m_nodes.size(), 0);
	auto const count{m_links.size()};
	for (std::size_t i = 0; i < count; ++i)
	{
		if (m_links[i].gone)
			continue;
		auto const link{m_links[i]};
		auto const length{lengthOf(link.points)};
		auto const open{freeOf(link)};
		std::array const ends{open.empty() || open.front().from > 0.0, open.empty() || open.back().to < length};
		for (std::size_t end = 0; end < 2; ++end)
			if (ends[end] && link.nodes[end] != none)
				laidAt[link.nodes[end]] = 1;
		auto const wanted{roadOf(i).wanted};
		if (wanted && false == ends[0] && false == ends[1] && open.size() == 1)
			continue;
		drop(i);
		for (auto const &stretch : open)
			if (wanted)
				addPart(link, stretch.from, stretch.to);
	}
	for (std::size_t i = 0; i < m_nodes.size(); ++i)
		if (laidAt[i] != 0)
			leadInto(i);
}

// the links which end at the node are to be led into what's laid there
void Planner::leadInto(std::size_t const At)
{
	auto const ends{m_nodes[At].ends};
	for (auto const &end : ends)
	{
		auto &link{m_links[end.link]};
		auto const side{std::size_t{end.atEnd ? 1U : 0U}};
		link.open[side] = {.kind = EndKind::laid, .at = m_nodes[At].at, .away = heading(end, m_nodes[At].at)};
		link.cut[side] = 0.5 * roadOf(end.link).width + joinRoom;
		detach(At, end);
	}
}

Line Planner::pointsFrom(LinkEnd const &End) const
{
	auto points{m_links[End.link].points};
	if (End.atEnd)
		std::ranges::reverse(points);
	return points;
}

glm::dvec2 Planner::heading(LinkEnd const &End, glm::dvec2 const &From) const
{
	auto const points{pointsFrom(End)};
	auto at{points.back()};
	for (std::size_t i = 1; i < points.size(); ++i)
		if (glm::distance(points[i], From) >= headingReach)
		{
			// the place on this piece the length away, found by halving
			auto low{points[i - 1]};
			auto high{points[i]};
			for (int step = 0; step < 20; ++step)
			{
				auto const middle{0.5 * (low + high)};
				(glm::distance(middle, From) < headingReach ? low : high) = middle;
			}
			at = high;
			break;
		}
	auto const way{at - From};
	return glm::length(way) > 1e-9 ? glm::normalize(way) : glm::dvec2{0.0, 1.0};
}

void Planner::detach(std::size_t const At, LinkEnd const &End)
{
	auto &node{m_nodes[At]};
	std::erase_if(node.ends, [&End](LinkEnd const &Other) { return Other.link == End.link && Other.atEnd == End.atEnd; });
	m_links[End.link].nodes[End.atEnd ? 1 : 0] = none;
}

void Planner::drop(std::size_t const At)
{
	auto &link{m_links[At]};
	for (std::size_t end = 0; end < 2; ++end)
		if (link.nodes[end] != none)
			detach(link.nodes[end], {At, end == 1});
	link.gone = true;
}

// the arms which can't be a part of the junction taken off it: past the fourth, or too close to a more important one
void Planner::sift(std::size_t const At)
{
	auto ends{m_nodes[At].ends};
	std::ranges::stable_sort(ends, [this](LinkEnd const &One, LinkEnd const &Other) { return roadOf(One.link).importance > roadOf(Other.link).importance; });
	std::vector<LinkEnd> kept;
	for (auto const &end : ends)
	{
		auto const &road{roadOf(end.link)};
		auto const way{heading(end, m_nodes[At].at)};
		auto const close{std::ranges::find_if(kept, [this, At, &way](LinkEnd const &Other) { return angleBetween(way, heading(Other, m_nodes[At].at)) < sharpest; })};
		if (close == kept.end() && kept.size() < mostArms)
		{
			kept.push_back(end);
			continue;
		}
		remark(close == kept.end() ? Fault::crowded : Fault::sharp, m_nodes[At].at, m_links[end.link].road);
		// it ends where it's clear of the other one
		auto clear{road.width + cornerRoom};
		if (close != kept.end())
			clear += 0.5 * (road.width + roadOf(close->link).width) / std::sin(std::max(glm::radians(3.0), angleBetween(way, heading(*close, m_nodes[At].at))));
		m_links[end.link].cut[end.atEnd ? 1 : 0] = clear;
		detach(At, end);
	}
}

void Planner::setReaches(Node &Of, double const Room) const
{
	Of.reaches.assign(Of.ends.size(), Room);
	std::vector<glm::dvec2> ways;
	for (auto const &end : Of.ends)
		ways.push_back(heading(end, Of.at));
	for (std::size_t i = 0; i < ways.size(); ++i)
		for (std::size_t j = 0; j < ways.size(); ++j)
		{
			auto const angle{angleBetween(ways[i], ways[j])};
			if (i == j || angle > widestCorner)
				continue;
			auto const mine{0.5 * roadOf(Of.ends[i].link).width};
			auto const others{0.5 * roadOf(Of.ends[j].link).width};
			Of.reaches[i] = std::max(Of.reaches[i], (others + mine * std::cos(angle)) / std::sin(std::max(angle, sharpest)) + Room);
		}
}

double Planner::reachOf(LinkEnd const &End) const
{
	auto const at{m_links[End.link].nodes[End.atEnd ? 1 : 0]};
	if (at == none)
		return m_links[End.link].cut[End.atEnd ? 1 : 0];
	auto const &node{m_nodes[at]};
	if (false == junction(node))
		return 0.0;
	auto const found{std::ranges::find_if(node.ends, [&End](LinkEnd const &Other) { return Other.link == End.link && Other.atEnd == End.atEnd; })};
	return node.reaches[static_cast<std::size_t>(found - node.ends.begin())];
}

// two junctions too near each other made one, half way between. returns: false if there'd be too many roads in it
bool Planner::merge(std::size_t const At)
{
	auto const [first, second]{m_links[At].nodes};
	if (first == none || second == none || first == second || false == junctionAt(first) || false == junctionAt(second) || m_nodes[first].ends.size() + m_nodes[second].ends.size() - 2 > mostArms)
		return false;
	auto const middle{0.5 * (m_nodes[first].at + m_nodes[second].at)};
	drop(At);
	auto &into{m_nodes[first]};
	for (auto const &end : m_nodes[second].ends)
	{
		m_links[end.link].nodes[end.atEnd ? 1 : 0] = first;
		into.ends.push_back(end);
	}
	m_nodes[second].ends.clear();
	into.at = middle;
	return true;
}

// a link too short to be a road by itself made a part of the one it goes on into
void Planner::absorb(std::size_t const At, std::size_t const Into)
{
	auto &link{m_links[At]};
	auto const side{link.nodes[0] == Into ? std::size_t{0} : std::size_t{1}};
	auto const &node{m_nodes[Into]};
	auto const other{node.ends[0].link == At ? node.ends[1] : node.ends[0]};
	auto &longer{m_links[other.link]};
	auto const beyond{link.nodes[1 - side]};
	auto points{pointsFrom({At, side == 1})}; // from the node the two meet at
	auto const cut{link.cut[1 - side]};
	auto const open{link.open[1 - side]};
	if (other.atEnd)
		longer.points.insert(longer.points.end(), points.begin() + 1, points.end());
	else
		longer.points.insert(longer.points.begin(), points.rbegin(), points.rend() - 1);
	auto const end{std::size_t{other.atEnd ? 1U : 0U}};
	longer.nodes[end] = beyond;
	longer.cut[end] = cut;
	longer.open[end] = open;
	m_nodes[Into].ends.clear();
	if (beyond != none)
		for (auto &entry : m_nodes[beyond].ends)
			if (entry.link == At && entry.atEnd == (side == 0))
				entry = other;
	link.nodes = {none, none};
	link.gone = true;
}

// room for a link between its junctions. returns: false if there was enough
bool Planner::makeRoom(std::size_t const At)
{
	auto const &link{m_links[At]};
	auto const length{lengthOf(link.points)};
	auto const nodes{link.nodes};
	auto const fits = [this, At, length]() { return reachOf({At, false}) + reachOf({At, true}) + shortestPiece <= length; };
	if (fits())
		return false;
	auto const place{0.5 * (link.points.front() + link.points.back())};
	for (auto const node : nodes)
		if (node != none && junctionAt(node))
			setReaches(m_nodes[node], leastCornerRoom);
	if (fits())
		return false;
	if (merge(At))
		return true;
	if (auto const goesOn{std::ranges::find_if(nodes, [this](std::size_t const Node) {
		    return Node != none && m_nodes[Node].ends.size() == 2 && plain(m_nodes[Node]) && m_nodes[Node].ends[0].link != m_nodes[Node].ends[1].link;
	    })};
	    goesOn != nodes.end())
	{
		absorb(At, *goesOn);
		return true;
	}
	remark(Fault::shortRoad, place, link.road);
	drop(At);
	return true;
}

bool Planner::settleOnce()
{
	for (std::size_t i = 0; i < m_nodes.size(); ++i)
		if (junctionAt(i))
		{
			sift(i);
			setReaches(m_nodes[i], cornerRoom);
		}
	auto changed{false};
	std::vector<char> touched(m_nodes.size(), 0);
	auto const touch = [this, &touched](std::size_t const Node) {
		touched[Node] = 1;
		for (auto const &end : m_nodes[Node].ends)
			for (auto const next : m_links[end.link].nodes)
				if (next != none)
					touched[next] = 1;
	};
	for (std::size_t i = 0; i < m_links.size(); ++i)
	{
		auto const nodes{m_links[i].nodes};
		if (auto const waits{std::ranges::any_of(nodes, [&touched](std::size_t const Node) { return Node != none && touched[Node] != 0; })}; m_links[i].gone || waits || false == makeRoom(i))
			continue;
		changed = true;
		// what's round it is worked out anew before anything else is changed there
		for (auto const node : nodes)
			if (node != none)
				touch(node);
	}
	return changed;
}

void Planner::settle()
{
	// each change takes a link away, so it comes to an end
	auto changed{true};
	while (changed)
		changed = settleOnce();
}

// the points of the line from where it leaves the circle round its start; the line isn't left with fewer than two
Line leaving(Line const &Points, glm::dvec2 const &From, double const Reach)
{
	if (Reach <= 0.0)
		return Points;
	for (auto i{Points.size() - 1}; i > 0; --i)
	{
		if (glm::distance(Points[i - 1], From) >= Reach)
			continue;
		auto low{Points[i - 1]};
		auto high{Points[i]};
		if (glm::distance(high, From) < Reach)
			break;
		for (int step = 0; step < 40; ++step)
		{
			auto const middle{0.5 * (low + high)};
			(glm::distance(middle, From) < Reach ? low : high) = middle;
		}
		Line made{high};
		for (auto j{i}; j < Points.size(); ++j)
			if (glm::distance(made.back(), Points[j]) > 0.05)
				made.push_back(Points[j]);
		return made;
	}
	return {};
}

Line Planner::trimmed(std::size_t const At) const
{
	auto points{m_links[At].points};
	for (auto const atEnd : {false, true})
	{
		if (atEnd)
			std::ranges::reverse(points);
		if (points.size() > 1)
		{
			auto const node{m_links[At].nodes[atEnd ? 1 : 0]};
			auto const from{node == none ? points.front() : m_nodes[node].at};
			points = leaving(points, from, reachOf({At, atEnd}));
		}
		if (atEnd)
			std::ranges::reverse(points);
	}
	return points;
}

void Planner::makeJunctions()
{
	m_junctionOf.assign(m_nodes.size(), none);
	for (std::size_t i = 0; i < m_nodes.size(); ++i)
		if (junctionAt(i))
		{
			m_junctionOf[i] = m_made.junctions.size();
			m_made.junctions.push_back({.centre = m_nodes[i].at});
		}
}

// the links which follow one another with no junction between them, each by the end it's come into
std::vector<LinkEnd> Planner::chainOf(LinkEnd From)
{
	std::vector<LinkEnd> chain;
	while (m_done[From.link] == 0)
	{
		m_done[From.link] = 1;
		chain.push_back(From);
		auto const node{m_links[From.link].nodes[From.atEnd ? 0 : 1]};
		if (node == none || m_nodes[node].ends.size() != 2 || junctionAt(node))
			break;
		auto const &ends{m_nodes[node].ends};
		From = ends[0].link == From.link ? ends[1] : ends[0];
	}
	return chain;
}

// a bend of the line: how much of the straights before and after it the arc takes
struct Bend
{
	double turn{0.0};
	double before{0.0};
	double after{0.0};
};

std::vector<Bend> bendsOf(Line const &Points, double const Tightest)
{
	std::vector<Bend> bends(Points.size());
	for (std::size_t i = 1; i + 1 < Points.size(); ++i)
	{
		auto const turn{angleBetween(glm::normalize(Points[i] - Points[i - 1]), glm::normalize(Points[i + 1] - Points[i]))};
		auto const half{0.5 * std::min(turn, glm::radians(170.0))};
		auto const radius{std::max(Tightest, half > 1e-6 ? bendDeviation / (1.0 / std::cos(half) - 1.0) : 0.0)};
		auto const wanted{half > 1e-6 ? radius * std::tan(half) : 0.0};
		bends[i] = {turn, wanted, wanted};
	}
	for (std::size_t i = 1; i < Points.size(); ++i)
	{
		auto const length{glm::distance(Points[i - 1], Points[i])};
		auto &before{bends[i - 1].after};
		auto &after{bends[i].before};
		// what's left between two arcs is a straight long enough to be one, or nothing. An end of the line keeps its way: a little
		// of a straight stays there
		auto const both{before + after};
		if (both > 0.0 && both > length - shortestPiece)
		{
			auto const scale{length / both};
			before *= scale;
			after *= scale;
		}
	}
	return bends;
}

Piece straight(glm::dvec2 const &Start, glm::dvec2 const &End)
{
	return {Start, glm::dvec2{0.0}, glm::dvec2{0.0}, End};
}

// the arc round a corner of the line
Piece arc(glm::dvec2 const &Corner, glm::dvec2 const &Start, glm::dvec2 const &End, double const Turn)
{
	auto const half{0.5 * std::min(Turn, glm::radians(170.0))};
	// the controls of a cubic curve nearest to a circle, as a part of the way to the corner
	auto const part{half > 1e-6 ? 4.0 / 3.0 * std::tan(0.5 * half) / std::tan(half) : 2.0 / 3.0};
	return {.start = Start, .control1 = (Corner - Start) * part, .control2 = (Corner - End) * part, .end = End};
}

std::pair<Piece, Piece> halved(Piece const &Of)
{
	auto const p1{Of.start + Of.control1};
	auto const p2{Of.end + Of.control2};
	auto const a{0.5 * (Of.start + p1)};
	auto const b{0.5 * (p1 + p2)};
	auto const c{0.5 * (p2 + Of.end)};
	auto const d{0.5 * (a + b)};
	auto const e{0.5 * (b + c)};
	auto const middle{0.5 * (d + e)};
	return {Piece{Of.start, a - Of.start, d - middle, middle}, Piece{middle, e - middle, c - Of.end, Of.end}};
}

// the points of a chain in one line, with the points where a link goes on into the next one marked with the number of that one
struct Joined
{
	Line points;
	std::vector<std::size_t> starts; // of the points: the place in the chain of the link starting there, or none
};

void append(Joined &To, Line const &Points, std::size_t const Place)
{
	auto const kept{simplified(Points)};
	for (std::size_t i = To.points.empty() ? 0 : 1; i < kept.size(); ++i)
	{
		To.points.push_back(kept[i]);
		To.starts.push_back(none);
	}
	if (Place > 0)
		To.starts[To.points.size() - kept.size()] = Place;
}

// the end of a run, with the arm of the junction it leads to made there
RunEnd Planner::endOf(LinkEnd const &Of, glm::dvec2 const &At, glm::dvec2 const &Away)
{
	auto const &link{m_links[Of.link]};
	auto const side{std::size_t{Of.atEnd ? 1U : 0U}};
	if (auto const node{link.nodes[side]}; node != none && m_junctionOf[node] != none)
	{
		m_made.junctions[m_junctionOf[node]].arms.emplace_back(link.road, At, Away);
		return {.kind = EndKind::junction, .junction = m_junctionOf[node], .at = At, .away = Away};
	}
	auto end{link.open[side]};
	if (end.kind == EndKind::loose)
		end.at = At;
	if (end.kind != EndKind::laid)
		end.away = Away;
	return end;
}

void Planner::emit(std::vector<LinkEnd> const &Chain)
{
	Joined line;
	double tightest{0.0};
	for (std::size_t i = 0; i < Chain.size(); ++i)
	{
		auto points{trimmed(Chain[i].link)};
		if (points.size() < 2)
			points = m_links[Chain[i].link].points;
		if (Chain[i].atEnd)
			std::ranges::reverse(points);
		append(line, points, i);
		auto const &road{roadOf(Chain[i].link)};
		tightest = std::max(tightest, std::max(road.tightest, 0.5 * road.width + 1.0));
	}
	auto const &points{line.points};
	auto const bends{bendsOf(points, tightest)};
	Run run;
	run.sections.emplace_back().road = m_links[Chain.front().link].road;
	auto const next = [this, &run, &Chain](std::size_t const Place) {
		auto const &before{roadOf(Chain[Place - 1].link)};
		auto &section{run.sections.emplace_back()};
		section.road = m_links[Chain[Place].link].road;
		section.startWidth = before.width;
	};
	for (std::size_t i = 1; i < points.size(); ++i)
	{
		auto const way{glm::normalize(points[i] - points[i - 1])};
		auto const from{points[i - 1] + way * bends[i - 1].after};
		auto const to{points[i] - way * bends[i].before};
		if (glm::distance(from, to) > 0.05)
			run.sections.back().pieces.push_back(straight(from, to));
		auto const starts{line.starts[i]};
		if (i + 1 == points.size())
			break;
		auto const out{points[i] + glm::normalize(points[i + 1] - points[i]) * bends[i].after};
		if (glm::distance(to, out) < 0.05)
		{
			if (starts != none)
				next(starts);
			continue;
		}
		auto const bend{arc(points[i], to, out, bends[i].turn)};
		if (auto const radius{std::min(bends[i].before, bends[i].after) / std::tan(0.5 * std::min(bends[i].turn, glm::radians(170.0)))}; radius < 0.9 * tightest)
			remark(Fault::tightBend, points[i], run.sections.back().road);
		if (starts == none)
		{
			run.sections.back().pieces.push_back(bend);
			continue;
		}
		auto const [first, second]{halved(bend)};
		run.sections.back().pieces.push_back(first);
		next(starts);
		run.sections.back().pieces.push_back(second);
	}
	auto const last{points.size() - 1};
	run.ends[0] = endOf(Chain.front(), points[0], glm::normalize(points[1] - points[0]));
	run.ends[1] = endOf({Chain.back().link, false == Chain.back().atEnd}, points[last], glm::normalize(points[last - 1] - points[last]));
	m_made.runs.push_back(std::move(run));
}

void Planner::makeRun(LinkEnd const From)
{
	if (m_links[From.link].gone || m_done[From.link] != 0)
		return;
	emit(chainOf(From));
}

void Planner::makeRuns()
{
	m_done.assign(m_links.size(), 0);
	// from the ends of the runs first; what's left are the rings with no junction
	for (std::size_t i = 0; i < m_links.size(); ++i)
		for (auto const atEnd : {false, true})
			if (auto const node{m_links[i].nodes[atEnd ? 1 : 0]}; node == none || m_nodes[node].ends.size() != 2 || junctionAt(node))
				makeRun({i, atEnd});
	for (std::size_t i = 0; i < m_links.size(); ++i)
		makeRun({i, false});
}

} // namespace

bool IsStreet(glm::dvec2 const &Place, std::vector<glm::dvec2> const &Bridge, std::vector<std::vector<glm::dvec2> const *> const &Streets)
{
	double constexpr offMap{3.0}; // m, a road laid is no farther from its line on the map
	double constexpr alike{1.0}; // m, a street right under the bridge is as near as the bridge
	auto const least{std::min(offMap, geometry::distance_to_line(Place, Bridge) + alike)};
	return std::ranges::any_of(Streets, [&Place, least](std::vector<glm::dvec2> const *const Street) { return geometry::distance_to_line(Place, *Street) < least; });
}

glm::dvec2 PointOf(Piece const &Of, double const T)
{
	auto const u{1.0 - T};
	if (Of.control1 == glm::dvec2{0.0} && Of.control2 == glm::dvec2{0.0})
		return u * Of.start + T * Of.end;
	return u * u * u * Of.start + 3.0 * u * u * T * (Of.start + Of.control1) + 3.0 * u * T * T * (Of.end + Of.control2) + T * T * T * Of.end;
}

double LengthOf(Piece const &Of)
{
	int constexpr steps{16};
	double length{0.0};
	for (int i = 1; i <= steps; ++i)
		length += glm::distance(PointOf(Of, static_cast<double>(i - 1) / steps), PointOf(Of, static_cast<double>(i) / steps));
	return length;
}

Network Plan(std::vector<Road> const &Roads, Ground const &On)
{
	return Planner{Roads, On}.Make();
}

} // namespace road_network
