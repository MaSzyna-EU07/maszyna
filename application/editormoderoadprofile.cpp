/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the vertical profile of a road in a window of its own: its nodes picked, dragged up or down and made level, of one grade,
// a vertical curve, over the ground or evened out by the class of the road

#include "stdafx.h"
#include "application/editormode.h"
#include "application/editoruilayer.h"
#include "editor/editorFormat.hpp"
#include "editor/editorRoad.hpp"
#include "editor/editorRoadGrade.hpp"
#include "utilities/translation.h"
#include "world/Road.h"
#include "simulation/simulation.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <optional>
#include <span>
#include <string>

namespace
{
// a tooltip of the item above, when hovered
void item_tooltip(char const *Text)
{
	if (ImGui::IsItemHovered())
		ImGui::SetTooltip("%s", STR_C(Text));
}
// a button which changes the road
bool change_button(char const *Label)
{
	return ImGui::Button(Label);
}
} // namespace

namespace
{

glm::dvec3 bezier(std::array<glm::dvec3, 4> const &P, double const T)
{
	auto const u{1.0 - T};
	return P[0] * (u * u * u) + P[1] * (3.0 * u * u * T) + P[2] * (3.0 * u * T * T) + P[3] * (T * T * T);
}

// the bezier parts a path is made of: one, the path itself
std::vector<std::array<glm::dvec3, 4> *> parts(segment_data &Path)
{
	return {&Path.points};
}

std::vector<std::array<glm::dvec3, 4> const *> parts(segment_data const &Path)
{
	return {&Path.points};
}

double constexpr kJoin{0.5}; // m: ends this close are the same point

struct oriented_piece
{
	road_node *road;
	bool reversed;
};

// the pieces of a road in order along it, each with the way it goes: from an end no other piece of the road meets; at a fork
// the run stops
std::vector<oriented_piece> ordered_chain(std::span<road_node *const> const Pieces)
{
	auto const &pieces{Pieces};
	using oriented = oriented_piece;
	// the pieces in order along the road, each with the way it goes: from an end no other piece of the road meets
	auto const end_of = [](road_node const *Road, int const End) { return Road->definition().point(static_cast<double>(End)); };
	auto const meets = [&](glm::dvec3 const &Point, road_node const *Except) {
		return std::ranges::any_of(pieces, [&](road_node const *Other) { return Other != Except && (glm::distance(end_of(Other, 0), Point) < kJoin || glm::distance(end_of(Other, 1), Point) < kJoin); });
	};
	road_node *start{pieces.front()};
	bool start_reversed{false};
	// the first piece with an end no other piece meets: the end it starts from
	if (auto const open{std::ranges::find_if(pieces, [&meets, &end_of](road_node const *Road) { return false == meets(end_of(Road, 0), Road) || false == meets(end_of(Road, 1), Road); })};
	    open != pieces.end())
	{
		start = *open;
		start_reversed = meets(end_of(*open, 0), *open);
	}
	std::vector<oriented> order{{start, start_reversed}};
	std::vector<road_node *> left(pieces.begin(), pieces.end());
	left.erase(std::ranges::find(left, start));
	while (false == left.empty())
	{
		auto const tail{end_of(order.back().road, order.back().reversed ? 0 : 1)};
		// the first piece with an end at the tail: the way it goes by the end that's there
		auto const next{std::ranges::find_if(left, [&tail, &end_of](road_node const *Road) { return glm::distance(end_of(Road, 0), tail) < kJoin || glm::distance(end_of(Road, 1), tail) < kJoin; })};
		if (next == left.end())
			break; // a fork: the rest isn't in line with this run
		bool const reversed{false == (glm::distance(end_of(*next, 0), tail) < kJoin)};
		order.push_back({*next, reversed});
		left.erase(next);
	}

	return order;
}

} // namespace

namespace
{

// the ends of a bezier part and its handles as points: the scenery keeps the handles as vectors from the ends,
// both zero for a straight
std::array<glm::dvec3, 4> absolute(std::array<glm::dvec3, 4> const &P)
{
	if (P[1] == glm::dvec3{0.0} && P[2] == glm::dvec3{0.0})
		return {P[0], P[0] + (P[3] - P[0]) / 3.0, P[3] - (P[3] - P[0]) / 3.0, P[3]};
	return {P[0], P[0] + P[1], P[3] + P[2], P[3]};
}

double flat(glm::dvec3 const &V)
{
	return glm::length(glm::dvec2{V.x, V.z});
}

// slope of a vector: metres up for a metre seen from above
double slope(glm::dvec3 const &V)
{
	auto const run{flat(V)};
	return run > 1e-6 ? V.y / run : 0.0;
}

// the road of a piece as a profile: the points where its bezier parts meet or end (the nodes), in order along it, with
// the run to each, the height and the grade there (along the run); the parts know which nodes are at their two ends
struct chain_profile
{
	struct part_ref
	{
		std::size_t entry; // in order
		std::size_t part; // of the path of that piece
		std::size_t node0; // node at the start of the part (its point 0)
		std::size_t node3; // node at its end
		std::size_t first; // of the two, the one earlier along the run
	};
	std::vector<oriented_piece> order;
	std::vector<road_node::state> states;
	std::vector<part_ref> refs;
	std::vector<double> runs;
	std::vector<double> heights;
	std::vector<double> grades;
	std::vector<glm::dvec3> positions;

	bool empty() const { return runs.size() < 2; }
};

chain_profile build_profile(road_node *Road)
{
	chain_profile profile;
	if (Road == nullptr)
		return profile;
	profile.order = ordered_chain(editor_road::chain(*Road));
	for (auto const &entry : profile.order)
		profile.states.push_back(entry.road->definition());
	std::vector<double> sums;
	std::vector<double> counts;
	auto const node = [&](glm::dvec3 const &Position, double const Run) {
		profile.positions.push_back(Position);
		profile.runs.push_back(Run);
		sums.push_back(0.0);
		counts.push_back(0.0);
		return profile.positions.size() - 1;
	};
	for (std::size_t n = 0; n < profile.order.size(); ++n)
	{
		auto const reversed{profile.order[n].reversed};
		auto list{parts(profile.states[n].axis)};
		for (std::size_t index = 0; index < list.size(); ++index)
		{
			auto const k{reversed ? list.size() - 1 - index : index};
			auto const a{absolute(*list[k])};
			auto const start{reversed ? a[3] : a[0]};
			auto const end{reversed ? a[0] : a[3]};
			if (profile.runs.empty())
				node(start, 0.0);
			double length{0.0};
			glm::dvec3 previous{a[0]};
			for (int i = 1; i <= 32; ++i)
			{
				auto const point{bezier(a, i / 32.0)};
				length += flat(point - previous);
				previous = point;
			}
			auto const from{profile.positions.size() - 1};
			auto const to{node(end, profile.runs.back() + length)};
			chain_profile::part_ref ref{n, k, reversed ? to : from, reversed ? from : to, from};
			profile.refs.push_back(ref);
			// the grades at the two ends, along the run
			auto const sign{reversed ? -1.0 : 1.0};
			auto const lead{flat(a[1] - a[0]) > 1e-6 ? a[1] - a[0] : a[3] - a[0]};
			auto const tail{flat(a[3] - a[2]) > 1e-6 ? a[3] - a[2] : a[3] - a[0]};
			sums[ref.node0] += sign * slope(lead);
			counts[ref.node0] += 1.0;
			sums[ref.node3] += sign * slope(tail);
			counts[ref.node3] += 1.0;
		}
	}
	for (std::size_t i = 0; i < profile.positions.size(); ++i)
	{
		profile.heights.push_back(profile.positions[i].y);
		profile.grades.push_back(counts[i] > 0.0 ? sums[i] / counts[i] : 0.0);
	}
	return profile;
}

// the grade at a node from its neighbours, for nodes whose heights were set without one
double neighbour_grade(chain_profile const &Profile, std::vector<double> const &Heights, std::size_t const I)
{
	auto const last{Heights.size() - 1};
	auto const a{I > 0 ? I - 1 : I};
	auto const b{I < last ? I + 1 : I};
	auto const run{Profile.runs[b] - Profile.runs[a]};
	return run > 1e-6 ? (Heights[b] - Heights[a]) / run : 0.0;
}

// the road along the run, sampled every couple of metres between two nodes, as it is now
void sample_between(chain_profile const &Profile, std::size_t const First, std::size_t const Last, std::vector<double> &Runs, std::vector<double> &Heights,
                    std::vector<glm::dvec3> *Points = nullptr)
{
	for (auto const &ref : Profile.refs)
	{
		auto const later{ref.first == ref.node0 ? ref.node3 : ref.node0};
		if (ref.first < First || later > Last)
			continue;
		auto const list{parts(Profile.states[ref.entry].axis)};
		auto const a{absolute(*list[ref.part])};
		auto const forward{ref.first == ref.node0};
		auto const s0{Profile.runs[ref.first]};
		auto const s1{Profile.runs[later]};
		int constexpr steps{32};
		std::vector along{0.0};
		std::vector points{bezier(a, forward ? 0.0 : 1.0)};
		glm::dvec3 previous{points.front()};
		for (int i = 1; i <= steps; ++i)
		{
			auto const t{forward ? i / static_cast<double>(steps) : 1.0 - i / static_cast<double>(steps)};
			auto const point{bezier(a, t)};
			along.push_back(along.back() + flat(point - previous));
			points.push_back(point);
			previous = point;
		}
		auto const scale{along.back() > 1e-9 ? (s1 - s0) / along.back() : 0.0};
		for (std::size_t i = (Runs.empty() ? 0 : 1); i < along.size(); ++i)
		{
			Runs.push_back(s0 + along[i] * scale);
			Heights.push_back(points[i].y);
			if (Points != nullptr)
				Points->push_back(points[i]);
		}
	}
}

// evened out between two nodes, which stay where they are: the grade no steeper than set, the bend of the profile no sharper
// than the radius of a crest (bending down) or a dip (bending up), and as near the heights it had as that lets it.
// The heights and the grades of the nodes between come out of it. returns: the grade it was evened out with, the one set or
// the mean one the two nodes need between them (road_grade::allow())
road_grade::allowed smooth_between(chain_profile const &Profile, std::size_t const First, std::size_t const Last, double const Grade, double const Crest, double const Sag,
                    std::vector<double> &Heights, std::vector<double> &Grades)
{
	std::vector<double> runs;
	std::vector<double> heights;
	sample_between(Profile, First, Last, runs, heights);
	if (runs.size() < 3)
		return {Grade, false};
	auto const from{Profile.runs[First]};
	auto const to{Profile.runs[Last]};
	auto const length{to - from};
	if (length < 1.0)
		return {Grade, false};
	auto const count{static_cast<std::size_t>(std::ceil(length / 2.0)) + 1};
	auto const ds{length / static_cast<double>(count - 1)};
	std::vector<double> design(count);
	for (std::size_t i = 0; i < count; ++i)
	{
		auto const s{from + ds * static_cast<double>(i)};
		auto const it{std::ranges::lower_bound(runs, s)};
		auto const k{static_cast<std::size_t>(std::clamp<std::ptrdiff_t>(it - runs.begin(), 1, static_cast<std::ptrdiff_t>(runs.size()) - 1))};
		auto const t{(s - runs[k - 1]) / std::max(1e-9, runs[k] - runs[k - 1])};
		design[i] = heights[k - 1] + (heights[k] - heights[k - 1]) * std::clamp(t, 0.0, 1.0);
	}
	design.front() = Heights[First];
	design.back() = Heights[Last];
	// the ends stay where they are: further apart in height than the grade set lets them be, they get the mean grade between
	// them, or what is over would all end up in the first couple of metres of the stretch
	auto const grade{road_grade::allow(Grade, design.back() - design.front(), length)};
	design = road_grade::even_out(design, ds, {grade.grade, Crest, Sag});
	auto const height_at = [&](double const S) {
		auto const x{std::clamp((S - from) / ds, 0.0, static_cast<double>(count - 1))};
		auto const i{std::min(static_cast<std::size_t>(x), count - 2)};
		return design[i] + (design[i + 1] - design[i]) * (x - static_cast<double>(i));
	};
	auto const grade_at = [&](double const S) {
		auto const a{std::max(from, S - ds)};
		auto const b{std::min(to, S + ds)};
		return b - a > 1e-9 ? (height_at(b) - height_at(a)) / (b - a) : 0.0;
	};
	for (std::size_t k = First; k <= Last; ++k)
	{
		if (k != First && k != Last)
			Heights[k] = height_at(Profile.runs[k]);
		Grades[k] = grade_at(Profile.runs[k]);
	}
	return grade;
}

// said when a stretch was evened out with more than the grade set
std::string raised_grade_note(double const Set, road_grade::allowed const &Used)
{
	return std::string{". "} + format(STR_C("The ends are too far apart in height for %.1f %%: evened out at %.1f %%, the least they allow"), Set * 100.0, Used.grade * 100.0);
}

// what was typed into a field of the window: kept between Least and Most, and the Fallback for what isn't a number at all
// ("nan", or "1e39", which a float holds as infinity). nothing which isn't a finite number goes on into the heights of a road
float typed(float const Value, float const Least, float const Most, float const Fallback)
{
	return std::isfinite(Value) ? std::clamp(Value, Least, Most) : Fallback;
}

// classes of roads with about the grades and the radii of vertical curves the rules give them
struct road_class
{
	char const *name;
	float grade; // %
	float crest; // m
	float sag; // m
};
std::array<road_class, 8> const kRoadClasses{{
    {"Field or forest track", 12.0f, 300.0f, 200.0f},
    {"Access road (D)", 10.0f, 600.0f, 300.0f},
    {"Local road (L)", 8.0f, 1000.0f, 600.0f},
    {"Collector road (Z)", 7.0f, 1500.0f, 1000.0f},
    {"Main road (G)", 6.0f, 2500.0f, 1500.0f},
    {"Main road of fast traffic (GP)", 5.0f, 4500.0f, 2500.0f},
    {"Expressway (S)", 4.5f, 8000.0f, 3500.0f},
    {"Motorway (A)", 4.0f, 12000.0f, 4500.0f},
}};

// a node of the run whose grade the operation changed: only there the handles of the parts are given the grade
bool grade_changed(chain_profile const &Profile, std::vector<double> const &Grades, std::size_t const Node)
{
	return std::abs(Grades[Node] - Profile.grades[Node]) > 1e-9;
}

// a node of the run whose height or grade the operation changed: only the parts ending at such a node are written
bool node_changed(chain_profile const &Profile, std::vector<double> const &Heights, std::vector<double> const &Grades, std::size_t const Node)
{
	return std::abs(Heights[Node] - Profile.heights[Node]) > 1e-9 || grade_changed(Profile, Grades, Node);
}

// the grades of the selected nodes after they were moved up or down together: a node whose two neighbours moved with it keeps its
// grade (the road there only went up or down, breaks of grade included), a node at the edge of what moved takes the grade its
// neighbours give
void moved_grades(chain_profile const &Profile, std::vector<double> const &Heights, std::vector<char> const &Selected, std::vector<double> &Grades)
{
	auto const last{Heights.size() - 1};
	for (std::size_t i = 0; i <= last; ++i)
	{
		if (Selected[i] == 0)
			continue;
		auto const before{i == 0 || Selected[i - 1] != 0};
		auto const after{i == last || Selected[i + 1] != 0};
		if (false == before || false == after)
			Grades[i] = neighbour_grade(Profile, Heights, i);
	}
}

// a run closed in a loop: its first and last node are one point, at one height; the end which was changed gives the height. The
// grades (the one out of the seam, the one into it) are left as they were when the operation changed neither, so a seam moved only
// up or down keeps its break of grade. A grade the operation set at one end is given to the other one too, and two set at once
// meet in their mean, so the seam gets no kink
void close_loop(chain_profile const &Profile, std::vector<double> &Heights, std::vector<double> &Grades)
{
	auto const last{Heights.size() - 1};
	if (false == node_changed(Profile, Heights, Grades, 0) && false == node_changed(Profile, Heights, Grades, last))
		return;
	if (std::abs(Heights.back() - Profile.heights.back()) > 1e-9 && std::abs(Heights.front() - Profile.heights.front()) <= 1e-9)
		Heights.front() = Heights.back();
	else
		Heights.back() = Heights.front();
	auto const front{grade_changed(Profile, Grades, 0)};
	auto const back{grade_changed(Profile, Grades, last)};
	if (front && back)
	{
		auto const grade{0.5 * (Grades.front() + Grades.back())};
		Grades.front() = grade;
		Grades.back() = grade;
	}
	else if (front)
		Grades.back() = Grades.front();
	else if (back)
		Grades.front() = Grades.back();
}

// the run's direction seen from above at its end node End, pointing out of the run: along the chord from the node next to it
glm::dvec2 out_of_run(chain_profile const &Profile, std::size_t const End)
{
	auto const next{End == 0 ? std::size_t{1} : End - 1};
	auto const out{Profile.positions[End] - Profile.positions[next]};
	return {out.x, out.z};
}

// how another piece at the joint with an end of the run goes on from it, seen from above: 1 straight on (a change of lanes, a fork),
// -1 back along the run (a merge from behind), 0 across it (a road meeting the run in a T), which takes no grade from the run
int continues_run(std::array<glm::dvec3, 4> const &P, bool const AtEnd, glm::dvec2 const &Out)
{
	auto const a{absolute(P)};
	auto const into{AtEnd ? a[2] - a[3] : a[1] - a[0]}; // from the joint into the piece
	glm::dvec2 const level{into.x, into.z};
	if (glm::length(level) < 1e-9 || glm::length(Out) < 1e-9)
		return 0;
	auto const cosine{glm::dot(glm::normalize(level), glm::normalize(Out))};
	if (cosine > 0.7)
		return 1;
	return cosine < -0.7 ? -1 : 0;
}

// the handle of another piece at its joint with an end of the run, made to rise with the grade the run has there (Grade: metres up
// for a metre away from the joint, into that piece); a straight gets its handles made first, so it can bend up and down
void join_handle(std::array<glm::dvec3, 4> &P, bool const AtEnd, double const Grade)
{
	if (P[1] == glm::dvec3{0.0} && P[2] == glm::dvec3{0.0})
	{
		auto const a{absolute(P)};
		P[1] = a[1] - a[0];
		P[2] = a[2] - a[3];
	}
	auto &handle{AtEnd ? P[2] : P[1]};
	handle.y = Grade * flat(handle);
}

// the end of the run at node End changed: the other pieces ending there (a change of lanes, three or more meeting with no junction)
// and the arms of the junctions there go with its height, as the Raise of the road tool takes them, so the road isn't pulled apart.
// Where the operation gave the end a new grade (Grade: metres up for a metre along the run), the handles of the pieces going on
// from the run at the joint take it as well, so the joint gets no kink; a piece across the run (a T) keeps its handle, so the road
// through gets no V, and an arm of a junction has no grade of its own to take
void write_run_end(chain_profile const &Profile, std::size_t const End, double const Height, std::optional<double> const Grade,
                   std::vector<std::pair<road_node *, road_node::state>> &Changes, std::vector<std::pair<junction_node *, junction_node::state>> &Junctions)
{
	auto const moved{std::abs(Height - Profile.heights[End]) > 1e-9};
	if (false == moved && false == Grade.has_value())
		return;
	// the pieces beyond the first node lie before the run: away from the joint into them is down the run
	auto const away{End == 0 ? -1.0 : 1.0};
	auto const out{out_of_run(Profile, End)};
	for (auto const &other : editor_road::ends_at(Profile.positions[End]))
	{
		if (std::ranges::any_of(Profile.order, [&other](oriented_piece const &Piece) { return Piece.road == other.road; }))
			continue;
		auto listed{std::ranges::find_if(Changes, [&other](auto const &Change) { return Change.first == other.road; })};
		if (listed == Changes.end())
		{
			Changes.emplace_back(other.road, other.road->definition());
			listed = std::prev(Changes.end());
		}
		auto &points{listed->second.axis.points};
		points[other.atend ? segment_data::point::end : segment_data::point::start].y = Height;
		if (auto const along{continues_run(points, other.atend, out)}; Grade.has_value() && along != 0)
			join_handle(points, other.atend, along * away * *Grade);
	}
	if (false == moved)
		return;
	for (auto const &[junctionNode, armIndex] : editor_road::arms_at(Profile.positions[End]))
	{
		auto entry{std::ranges::find_if(Junctions, [junctionNode](auto const &Listed) { return Listed.first == junctionNode; })};
		if (entry == Junctions.end())
		{
			Junctions.emplace_back(junctionNode, junctionNode->definition());
			entry = std::prev(Junctions.end());
		}
		entry->second.arms[armIndex].position.y = Height;
	}
}

// the heights and the grades given to the nodes written into the pieces, only where the operation changed a node: the ends of a
// part at the heights, the handle at a changed node rising with its grade, the handle at an unchanged one left with the slope it
// had. A straight gets its handles made, so it can bend up and down, only when one of its ends changes; the pieces and the
// junctions nothing changed in aren't touched, recorded or saved anew
void write_profile(chain_profile &Profile, std::vector<double> const &Given, std::vector<double> const &GivenGrades,
                   std::vector<std::pair<road_node *, road_node::state>> &Changes, std::vector<std::pair<junction_node *, junction_node::state>> &Junctions)
{
	auto Heights{Given};
	auto Grades{GivenGrades};
	if (Profile.positions.size() > 2 && glm::distance(Profile.positions.front(), Profile.positions.back()) < kJoin)
		close_loop(Profile, Heights, Grades);
	std::vector<char> touched(Profile.order.size(), 0);
	for (auto const &ref : Profile.refs)
	{
		if (false == node_changed(Profile, Heights, Grades, ref.node0) && false == node_changed(Profile, Heights, Grades, ref.node3))
			continue;
		auto list{parts(Profile.states[ref.entry].axis)};
		auto &p{*list[ref.part]};
		auto const a{absolute(p)};
		if (p[1] == glm::dvec3{0.0} && p[2] == glm::dvec3{0.0})
		{
			p[1] = a[1] - a[0];
			p[2] = a[2] - a[3];
		}
		auto const sign{Profile.order[ref.entry].reversed ? -1.0 : 1.0};
		p[0].y = Heights[ref.node0];
		p[3].y = Heights[ref.node3];
		// a node which only went up or down keeps the slopes of its handles: each piece its own, a break of grade stays a break
		if (grade_changed(Profile, Grades, ref.node0))
			p[1].y = sign * Grades[ref.node0] * flat(p[1]);
		if (grade_changed(Profile, Grades, ref.node3))
			p[2].y = -sign * Grades[ref.node3] * flat(p[2]);
		touched[ref.entry] = 1;
	}
	for (std::size_t n = 0; n < Profile.order.size(); ++n)
		if (touched[n] != 0)
			Changes.emplace_back(Profile.order[n].road, Profile.states[n]);
	for (auto const end : {std::size_t{0}, Profile.positions.size() - 1})
	{
		std::optional<double> grade;
		if (grade_changed(Profile, Grades, end))
			grade = Grades[end];
		write_run_end(Profile, end, Heights[end], grade, Changes, Junctions);
	}
}

// whether something else meets the run at that end node (another piece or a junction arm): only there the end keeps its grade,
// a free end takes the grade the evening out gives it
bool end_joined(chain_profile const &Profile, std::size_t const End)
{
	for (auto const &other : editor_road::ends_at(Profile.positions[End]))
		if (std::ranges::none_of(Profile.order, [&other](oriented_piece const &Piece) { return Piece.road == other.road; }))
			return true;
	return false == editor_road::arms_at(Profile.positions[End]).empty();
}

// an end node of the run moved up or down where something else meets it keeps its grade: the piece or the arm beyond it keeps the
// slope of its handle at the joint, so a new grade there would leave a kink
void keep_joined_ends(chain_profile const &Profile, std::vector<char> const &Selected, std::vector<double> &Grades)
{
	auto const last{Grades.size() - 1};
	if (Selected.front() != 0 && end_joined(Profile, 0))
		Grades.front() = Profile.grades.front();
	if (Selected[last] != 0 && end_joined(Profile, last))
		Grades[last] = Profile.grades[last];
}

} // namespace

void editor_mode::road_profile_smooth()
{
	auto &tool{m_roadtool};
	auto *road{m_road_profile.road != nullptr ? m_road_profile.road : tool.selected};
	auto profile{build_profile(road)};
	if (profile.empty() || profile.runs.back() < 5.0)
	{
		tool.status = STR_C("The road is too short to even out");
		return;
	}
	auto heights{profile.heights};
	auto grades{profile.grades};
	auto const grade{std::clamp(static_cast<double>(tool.maxgrade), 0.1, 30.0) / 100.0};
	auto const used{smooth_between(profile, 0, heights.size() - 1, grade, std::max(50.0, static_cast<double>(tool.crest)), std::max(50.0, static_cast<double>(tool.sag)), heights, grades)};
	// the ends meet the neighbours as they did: their grades kept, or the road gets a kink there; a free end takes the evened grade
	if (end_joined(profile, 0))
		grades.front() = profile.grades.front();
	if (end_joined(profile, grades.size() - 1))
		grades.back() = profile.grades.back();
	double moved{0.0};
	double steepest{0.0};
	for (std::size_t i = 0; i < heights.size(); ++i)
	{
		moved = std::max(moved, std::abs(heights[i] - profile.heights[i]));
		steepest = std::max(steepest, std::abs(grades[i]));
	}
	// nothing is said of a change which wasn't made
	if (false == road_profile_commit(road, heights, grades))
		return;
	tool.status = format(STR_C("Profile evened out over %.0f m, nodes: %zu; steepest %.1f %%, moved by up to %.2f m. Ctrl+Z takes it back"), profile.runs.back(), heights.size(),
	                     steepest * 100.0, moved);
	if (used.raised)
		tool.status += raised_grade_note(grade, used);
	if (profile.order.size() < editor_road::chain(*road).size())
		tool.status += std::string{". "} + STR_C("The road forks: only the run from its end to the fork was evened out");
}

bool editor_mode::road_profile_commit(road_node *Road, std::vector<double> const &Heights, std::vector<double> const &Grades)
{
	auto profile{build_profile(Road)};
	if (profile.empty() || Heights.size() != profile.runs.size() || Grades.size() != profile.runs.size())
		return false;
	std::vector<std::pair<road_node *, road_node::state>> changes;
	std::vector<std::pair<junction_node *, junction_node::state>> junctions;
	write_profile(profile, Heights, Grades, changes, junctions);
	if (false == road_points_apply(changes, junctions))
		return false;
	road_profile_sample();
	// the points selected in the view go up or down with the nodes
	if (std::ranges::any_of(m_road_profile.selected, [](char const Selected) { return Selected != 0; }))
		road_profile_select_points();
	return true;
}

void editor_mode::road_profile_operation()
{
	auto &view{m_road_profile};
	auto &tool{m_roadtool};
	auto profile{build_profile(view.road)};
	if (profile.empty() || view.selected.size() != profile.runs.size())
		return;
	std::size_t first{profile.runs.size()};
	std::size_t last{0};
	std::size_t count{0};
	for (std::size_t i = 0; i < view.selected.size(); ++i)
		if (view.selected[i] != 0)
		{
			first = std::min(first, i);
			last = std::max(last, i);
			++count;
		}
	if (count == 0)
	{
		tool.status = STR_C("Select the nodes in the graph first");
		return;
	}
	// the fields of the window keep what is typed into them a number (typed()); a value set any other way is held to it too
	if (false == std::isfinite(view.level + view.grade + view.radius + view.offset + view.shift))
	{
		tool.status = STR_C("A value of the operation isn't a number: type it in again");
		return;
	}
	auto heights{profile.heights};
	auto grades{profile.grades};
	auto const &runs{profile.runs};
	std::string done;
	switch (view.op)
	{
	case 0: // level, the selected nodes only
		for (std::size_t i = first; i <= last; ++i)
			if (view.selected[i] != 0)
			{
				heights[i] = view.level;
				grades[i] = 0.0;
			}
		done = format(STR_C("Level at %.2f m over %.0f m"), view.level, runs[last] - runs[first]);
		break;
	case 1: // one grade
	{
		if (view.grade_ends && last == first)
		{
			tool.status = STR_C("Select two nodes at least: the grade runs from the first to the last");
			return;
		}
		// two nodes at one place along the road (a piece of no length, or one going straight up) have no grade between them
		if (view.grade_ends && runs[last] - runs[first] < 0.1)
		{
			tool.status = STR_C("The first and the last selected node are at one place along the road: there's no grade between them");
			return;
		}
		auto const grade{view.grade_ends ? (heights[last] - heights[first]) / (runs[last] - runs[first]) : view.grade / 100.0};
		for (std::size_t i = first; i <= last; ++i)
		{
			heights[i] = profile.heights[first] + grade * (runs[i] - runs[first]);
			grades[i] = grade;
		}
		done = format(STR_C("One grade of %.2f %% over %.0f m"), grade * 100.0, runs[last] - runs[first]);
		break;
	}
	case 2: // a vertical curve between the grade coming in and the one going out
	{
		if (last == first)
		{
			tool.status = STR_C("Select two nodes at least: the curve goes between the first and the last");
			return;
		}
		auto const g1{first > 0 ? (heights[first] - heights[first - 1]) / std::max(1e-6, runs[first] - runs[first - 1]) : grades[first]};
		auto const g2{last + 1 < heights.size() ? (heights[last + 1] - heights[last]) / std::max(1e-6, runs[last + 1] - runs[last]) : grades[last]};
		if (std::abs(g2 - g1) < 1e-5)
		{
			for (std::size_t i = first; i <= last; ++i)
			{
				heights[i] = heights[first] + g1 * (runs[i] - runs[first]);
				grades[i] = g1;
			}
			done = STR_C("The grades on both sides are the same: a straight grade between them");
			break;
		}
		// where the two grades meet, and the parabola rounding them off (road_grade::curve_between())
		auto const curve{road_grade::curve_between({runs[first], heights[first], g1}, {runs[last], heights[last], g2}, static_cast<double>(view.radius))};
		if (false == curve.fits)
		{
			tool.status = STR_C("The grades before and after the selected nodes don't meet between them: select more of the road, or set a grade first");
			return;
		}
		for (std::size_t i = first; i <= last; ++i)
		{
			auto const point{curve.at(runs[i])};
			heights[i] = point.height;
			grades[i] = point.grade;
		}
		done = format(g2 < g1 ? STR_C("A crest curve of R %.0f m, %.0f m long, between %.2f %% and %.2f %%") : STR_C("A dip curve of R %.0f m, %.0f m long, between %.2f %% and %.2f %%"),
		              curve.radius(), curve.length, g1 * 100.0, g2 * 100.0);
		if (curve.radius() + 1.0 < view.radius)
			done += std::string{". "} + STR_C("No room for the radius set: the curve is as long as the selection lets it be");
		break;
	}
	case 3: // over the ground
	{
		std::size_t found{0};
		std::vector<char> grounded(heights.size(), 0);
		for (std::size_t i = first; i <= last; ++i)
		{
			double ground{0.0};
			if (view.selected[i] != 0 && m_streamer.height_at(profile.positions[i].x, profile.positions[i].z, ground))
			{
				heights[i] = ground + view.offset;
				grounded[i] = 1;
				++found;
			}
		}
		if (found == 0)
		{
			tool.status = STR_C("No terrain under the selected nodes");
			return;
		}
		// the grades of the nodes put on the ground only, the others are as they were
		for (std::size_t i = first; i <= last; ++i)
			if (grounded[i] != 0)
				grades[i] = neighbour_grade(profile, heights, i);
		// it's about heights: an end something meets keeps its grade, as a move up or down keeps it
		keep_joined_ends(profile, grounded, grades);
		done = format(STR_C("Nodes put %.2f m over the ground: %zu"), view.offset, found);
		break;
	}
	case 4: // moved up or down, the grades as a drag of the same nodes gives them
		for (std::size_t i = 0; i < heights.size(); ++i)
			if (view.selected[i] != 0)
				heights[i] += view.shift;
		moved_grades(profile, heights, view.selected, grades);
		keep_joined_ends(profile, view.selected, grades);
		done = format(STR_C("Selected nodes moved by %+.2f m"), view.shift);
		break;
	case 5: // evened out between the first and the last
	{
		if (last == first)
		{
			tool.status = STR_C("Select two nodes at least: what's between them is evened out");
			return;
		}
		auto const grade{std::clamp(static_cast<double>(tool.maxgrade), 0.1, 30.0) / 100.0};
		auto const used{smooth_between(profile, first, last, grade, std::max(50.0, static_cast<double>(tool.crest)), std::max(50.0, static_cast<double>(tool.sag)), heights, grades)};
		if (first == 0 && end_joined(profile, 0))
			grades.front() = profile.grades.front();
		if (last + 1 == grades.size() && end_joined(profile, grades.size() - 1))
			grades.back() = profile.grades.back();
		done = format(STR_C("Evened out over %.0f m: grade up to %.1f %%, crests R %.0f m, dips R %.0f m"), runs[last] - runs[first], used.raised ? static_cast<float>(used.grade * 100.0) : tool.maxgrade,
		              tool.crest, tool.sag);
		if (used.raised)
			done += raised_grade_note(grade, used);
		break;
	}
	default:
		return;
	}
	if (road_profile_commit(view.road, heights, grades))
		tool.status = done + ". " + STR_C("Ctrl+Z takes it back");
}

void editor_mode::road_profile_view::follow(road_node *const Road)
{
	road = Road;
	road_id = Road != nullptr ? Road->uuid : UID{};
}

void editor_mode::road_profile_window_open()
{
	m_road_profile.open = true;
	m_road_profile.follow(m_roadtool.selected);
	road_profile_sample();
}

void editor_mode::road_profile_window_toggle()
{
	if (m_road_profile.open)
		m_road_profile.open = false;
	else
		road_profile_window_open();
}

void editor_mode::road_profile_sample()
{
	auto &view{m_road_profile};
	view.runs.clear();
	view.heights.clear();
	view.ground.clear();
	view.history = m_history.size();
	view.history_changes = m_history_changes;
	auto const profile{build_profile(view.road)};
	if (profile.empty())
	{
		view.node_runs.clear();
		view.node_heights.clear();
		view.node_positions.clear();
		view.selected.clear();
		return;
	}
	// the selection kept where the nodes are the same ones
	if (profile.positions.size() != view.node_positions.size())
		view.selected.assign(profile.positions.size(), 0);
	view.node_runs.assign(profile.runs.begin(), profile.runs.end());
	view.node_heights.assign(profile.heights.begin(), profile.heights.end());
	view.node_positions = profile.positions;
	std::vector<double> runs;
	std::vector<double> heights;
	std::vector<glm::dvec3> points;
	sample_between(profile, 0, profile.runs.size() - 1, runs, heights, &points);
	for (std::size_t i = 0; i < runs.size(); ++i)
	{
		view.runs.push_back(static_cast<float>(runs[i]));
		view.heights.push_back(static_cast<float>(heights[i]));
	}
	// the ground under the road, every few metres of it
	view.ground_runs.clear();
	double last{-1e9};
	for (std::size_t i = 0; i < points.size(); ++i)
	{
		if (runs[i] - last < 3.0 && i + 1 < points.size())
			continue;
		last = runs[i];
		double ground{0.0};
		view.ground_runs.push_back(static_cast<float>(runs[i]));
		view.ground.push_back(m_streamer.height_at(points[i].x, points[i].z, ground) ? static_cast<float>(ground) : std::numeric_limits<float>::quiet_NaN());
	}
}

// the selection of the nodes in the graph given to the road tool as its selected points, so the view shows them too
void editor_mode::road_profile_select_points()
{
	auto &view{m_road_profile};
	auto &tool{m_roadtool};
	tool.points.clear();
	for (std::size_t i = 0; i < view.selected.size() && i < view.node_positions.size(); ++i)
		if (view.selected[i] != 0)
			tool.points.push_back(view.node_positions[i]);
	if (false == tool.points.empty())
	{
		tool.selected = nullptr;
		tool.junction = nullptr;
		tool.marker = nullptr;
	}
	view.synced = tool.points;
}

void editor_mode::render_road_profile_window()
{
	auto &view{m_road_profile};
	if (false == view.open)
		return;
	auto &tool{m_roadtool};
	// the road gone (deleted, or another scenery): the window waits for another one
	if (view.road != nullptr)
	{
		bool alive{false};
		for (auto const *road : simulation::Roads.sequence())
			if (road == view.road && road->uuid == view.road_id && false == road->m_editorremoved)
				alive = true;
		if (false == alive)
		{
			view.follow(nullptr);
			road_profile_sample();
		}
	}
	// the window follows the road selected: another piece clicked, the profile of its road read
	if (tool.selected != nullptr && tool.selected != view.road)
	{
		view.follow(tool.selected);
		view.selected.clear();
		view.node_positions.clear();
		road_profile_sample();
	}
	// undone or done again: read anew
	if (view.road != nullptr && (view.history != m_history.size() || view.history_changes != m_history_changes))
		road_profile_sample();
	// points selected in the view: the nodes of the graph with them
	if (tool.points != view.synced)
	{
		view.synced = tool.points;
		for (std::size_t i = 0; i < view.selected.size(); ++i)
			view.selected[i] = std::any_of(tool.points.begin(), tool.points.end(), [&](glm::dvec3 const &Point) { return glm::distance(Point, view.node_positions[i]) < 0.3; }) ? 1 : 0;
		// a point of another road: the window goes to it
		if (false == tool.points.empty() && std::none_of(view.selected.begin(), view.selected.end(), [](char const Selected) { return Selected != 0; }))
		{
			auto const ends{editor_road::ends_at(tool.points.front())};
			if (false == ends.empty() && ends.front().road != view.road)
			{
				view.follow(ends.front().road);
				view.node_positions.clear();
				road_profile_sample();
				for (std::size_t i = 0; i < view.selected.size(); ++i)
					view.selected[i] = std::any_of(tool.points.begin(), tool.points.end(), [&](glm::dvec3 const &Point) { return glm::distance(Point, view.node_positions[i]) < 0.3; }) ? 1 : 0;
			}
		}
	}
	ImGui::SetNextWindowSize(ImVec2(820.0f, 560.0f), ImGuiCond_FirstUseEver);
	if (false == ImGui::Begin(STR_C("Vertical profile of the road###roadprofile"), &view.open))
	{
		ImGui::End();
		return;
	}
	if (view.road == nullptr || view.node_runs.size() < 2)
	{
		ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(1.0f, 0.82f, 0.24f, 1.0f));
		ImGui::TextWrapped("%s", STR_C("Select a road (Roads, Select, LMB on a piece) and its profile shows here"));
		ImGui::PopStyleColor();
		ImGui::End();
		return;
	}
	ImGui::TextUnformatted(view.road->name().c_str());
	ImGui::SameLine();
	if (ImGui::SmallButton(STR_C("Read again##roadprofile")))
		road_profile_sample();
	ImGui::SameLine();
	std::array<char const *, 7> const exaggerations{STR_C("fit to the window"), "1 : 1", "1 : 2", "1 : 5", "1 : 10", "1 : 20", "1 : 50"};
	std::array const factors{0, 1, 2, 5, 10, 20, 50};
	ImGui::SetNextItemWidth(150.0f);
	ImGui::Combo(STR_C("Heights stretched##roadprofile"), &view.exaggeration, exaggerations.data(), static_cast<int>(exaggerations.size()));
	item_tooltip("How much more the heights are drawn than the lengths: fit to the window shows every little change as a hill;\n1:10 is what the profiles of roads are usually drawn at");

	// the graph
	auto const size{ImVec2(ImGui::GetContentRegionAvail().x, 230.0f)};
	auto const origin{ImGui::GetCursorScreenPos()};
	ImGui::InvisibleButton("##roadprofilegraph", size);
	auto const graph_hovered{ImGui::IsItemHovered()};
	auto *draw{ImGui::GetWindowDrawList()};
	draw->AddRectFilled(origin, ImVec2(origin.x + size.x, origin.y + size.y), IM_COL32(25, 28, 32, 255));
	auto const length{std::max(1.0f, view.node_runs.back())};
	float low{std::numeric_limits<float>::max()};
	float high{-low};
	for (auto const h : view.heights)
	{
		low = std::min(low, h);
		high = std::max(high, h);
	}
	for (auto const h : view.ground)
		if (std::isfinite(h))
		{
			low = std::min(low, h);
			high = std::max(high, h);
		}
	auto const factor{factors[std::clamp(view.exaggeration, 0, 6)]};
	if (factor == 0)
	{
		high = std::max(high, low + 2.0f);
		auto const margin{(high - low) * 0.08f};
		low -= margin;
		high += margin;
	}
	else
	{
		// metres for a pixel across, and that over the factor up
		auto const span{length / size.x * size.y / static_cast<float>(factor)};
		auto const middle{(low + high) * 0.5f};
		low = middle - span * 0.5f;
		high = middle + span * 0.5f;
	}
	auto const at = [&](float const Run, float const Height) {
		return ImVec2(origin.x + Run / length * size.x, origin.y + size.y - (Height - low) / (high - low) * size.y);
	};
	auto const metres_per_pixel{(high - low) / size.y};
	draw->PushClipRect(origin, ImVec2(origin.x + size.x, origin.y + size.y), true);
	// the grid: heights every round number of metres, the run every round number of metres
	auto const round_step = [](float const Range, float const Lines) {
		std::array const steps{0.1f, 0.2f, 0.5f, 1.0f, 2.0f, 5.0f, 10.0f, 20.0f, 50.0f, 100.0f, 200.0f, 500.0f, 1000.0f, 2000.0f, 5000.0f};
		for (auto const step : steps)
			if (Range / step <= Lines)
				return step;
		return 10000.0f;
	};
	auto const ystep{round_step(high - low, 6.0f)};
	auto const first_line{static_cast<int>(std::ceil(low / ystep))};
	auto const last_line{static_cast<int>(std::floor(high / ystep))};
	for (int line = first_line; line <= last_line; ++line)
	{
		auto const y{static_cast<float>(line) * ystep};
		auto const p{at(0.0f, y)};
		draw->AddLine(ImVec2(origin.x, p.y), ImVec2(origin.x + size.x, p.y), IM_COL32(255, 255, 255, 22));
		auto const label{format("%.*f m", ystep < 1.0f ? 1 : 0, y)};
		draw->AddText(ImVec2(origin.x + 4.0f, p.y - ImGui::GetTextLineHeight()), IM_COL32(200, 200, 200, 140), label.c_str());
	}
	auto const xstep{round_step(length, 8.0f)};
	for (int line = 1; static_cast<float>(line) * xstep < length; ++line)
	{
		auto const x{static_cast<float>(line) * xstep};
		auto const p{at(x, low)};
		draw->AddLine(ImVec2(p.x, origin.y), ImVec2(p.x, origin.y + size.y), IM_COL32(255, 255, 255, 18));
		auto const label{format("%.0f", x)};
		draw->AddText(ImVec2(p.x + 3.0f, origin.y + size.y - ImGui::GetTextLineHeight() - 2.0f), IM_COL32(200, 200, 200, 120), label.c_str());
	}
	// the ground brown, the road grey
	for (std::size_t i = 1; i < view.ground.size(); ++i)
		if (std::isfinite(view.ground[i - 1]) && std::isfinite(view.ground[i]))
			draw->AddLine(at(view.ground_runs[i - 1], view.ground[i - 1]), at(view.ground_runs[i], view.ground[i]), IM_COL32(170, 120, 70, 255), 2.0f);
	for (std::size_t i = 1; i < view.runs.size(); ++i)
		draw->AddLine(at(view.runs[i - 1], view.heights[i - 1]), at(view.runs[i], view.heights[i]), IM_COL32(220, 220, 225, 255), 2.0f);

	// the nodes: picked, dragged up or down, boxed
	auto const &io{ImGui::GetIO()};
	auto const mouse{io.MousePos};
	int hovered_node{-1};
	{
		float best{8.0f * 8.0f};
		for (std::size_t i = 0; i < view.node_runs.size(); ++i)
		{
			auto const p{at(view.node_runs[i], view.node_heights[i])};
			auto const d{(p.x - mouse.x) * (p.x - mouse.x) + (p.y - mouse.y) * (p.y - mouse.y)};
			if (d < best)
			{
				best = d;
				hovered_node = static_cast<int>(i);
			}
		}
	}
	if (view.selected.size() != view.node_runs.size())
		view.selected.assign(view.node_runs.size(), 0);
	auto const drag_offset = [&]() {
		auto offset{(view.drag_mouse - mouse.y) * view.drag_scale};
		if (io.KeyCtrl)
			offset *= 0.1f;
		return std::round(offset * 100.0f) / 100.0f;
	};
	if (graph_hovered && ImGui::IsMouseClicked(ImGuiMouseButton_Left))
	{
		if (hovered_node >= 0)
		{
			auto &chosen{view.selected[hovered_node]};
			if (io.KeyShift)
				chosen = chosen != 0 ? 0 : 1;
			else if (chosen == 0)
			{
				std::ranges::fill(view.selected, 0);
				chosen = 1;
			}
			if (chosen != 0)
			{
				view.dragging = true;
				view.drag_mouse = mouse.y;
				view.drag_scale = metres_per_pixel;
			}
			road_profile_select_points();
		}
		else
		{
			view.boxing = true;
			view.box_from = mouse;
		}
	}
	if (view.dragging && false == ImGui::IsMouseDown(ImGuiMouseButton_Left))
	{
		view.dragging = false;
		auto const offset{drag_offset()};
		auto profile{build_profile(view.road)};
		if (std::abs(offset) >= 0.005f && profile.runs.size() == view.selected.size())
		{
			auto heights{profile.heights};
			auto grades{profile.grades};
			for (std::size_t i = 0; i < heights.size(); ++i)
				if (view.selected[i] != 0)
					heights[i] += offset;
			moved_grades(profile, heights, view.selected, grades);
			keep_joined_ends(profile, view.selected, grades);
			if (road_profile_commit(view.road, heights, grades))
			{
				tool.status = format(STR_C("Nodes moved by %+.2f m. Ctrl+Z takes it back"), offset);
				road_profile_select_points();
			}
		}
	}
	if (view.boxing)
	{
		auto const a{ImVec2(std::min(view.box_from.x, mouse.x), std::min(view.box_from.y, mouse.y))};
		auto const b{ImVec2(std::max(view.box_from.x, mouse.x), std::max(view.box_from.y, mouse.y))};
		if (ImGui::IsMouseDown(ImGuiMouseButton_Left))
		{
			draw->AddRectFilled(a, b, IM_COL32(40, 220, 255, 30));
			draw->AddRect(a, b, IM_COL32(40, 220, 255, 160));
		}
		else
		{
			view.boxing = false;
			auto const tiny{b.x - a.x < 3.0f && b.y - a.y < 3.0f};
			if (false == io.KeyShift)
				std::ranges::fill(view.selected, 0);
			if (false == tiny)
				for (std::size_t i = 0; i < view.node_runs.size(); ++i)
				{
					auto const p{at(view.node_runs[i], view.node_heights[i])};
					// across the run is enough: a box over a stretch takes all its nodes, whatever their heights
					if (p.x >= a.x && p.x <= b.x)
						view.selected[i] = 1;
				}
			road_profile_select_points();
		}
	}
	auto const preview{view.dragging ? drag_offset() : 0.0f};
	for (std::size_t i = 0; i < view.node_runs.size(); ++i)
	{
		auto const chosen{view.selected[i] != 0};
		auto const p{at(view.node_runs[i], view.node_heights[i] + (chosen ? preview : 0.0f))};
		if (chosen && view.dragging)
			draw->AddLine(at(view.node_runs[i], view.node_heights[i]), p, IM_COL32(255, 210, 60, 200), 1.5f);
		draw->AddCircleFilled(p, chosen ? 5.5f : 4.0f, chosen ? IM_COL32(40, 220, 255, 255) : IM_COL32(255, 255, 255, 230));
		if (static_cast<int>(i) == hovered_node)
			draw->AddCircle(p, 8.0f, IM_COL32(255, 255, 255, 200), 0, 1.5f);
	}
	draw->PopClipRect();
	if (view.dragging)
		ImGui::SetTooltip(STR_C("%+.2f m"), preview);
	else if (graph_hovered && view.runs.size() >= 2)
	{
		auto const run{(mouse.x - origin.x) / size.x * length};
		auto const it{std::ranges::lower_bound(view.runs, run)};
		auto const i{static_cast<std::size_t>(std::clamp<std::ptrdiff_t>(it - view.runs.begin(), 1, static_cast<std::ptrdiff_t>(view.runs.size()) - 1))};
		auto const grade{(view.heights[i] - view.heights[i - 1]) / std::max(0.01f, view.runs[i] - view.runs[i - 1]) * 100.0f};
		auto const g{std::ranges::lower_bound(view.ground_runs, run)};
		auto const gi{static_cast<std::size_t>(std::clamp<std::ptrdiff_t>(g - view.ground_runs.begin(), 0, static_cast<std::ptrdiff_t>(view.ground.size()) - 1))};
		draw->AddLine(ImVec2(mouse.x, origin.y), ImVec2(mouse.x, origin.y + size.y), IM_COL32(255, 255, 255, 60));
		if (hovered_node >= 0)
			ImGui::SetTooltip(STR_C("Node %d: %.0f m, height %.2f m"), hovered_node + 1, view.node_runs[hovered_node], view.node_heights[hovered_node]);
		else
			ImGui::SetTooltip(STR_C("%.0f m: road %.2f m, ground %.2f m, grade %.1f %%"), view.runs[i], view.heights[i], view.ground.empty() ? 0.0f : view.ground[gi], grade);
	}
	// the hints, yellow as everywhere
	ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(1.0f, 0.82f, 0.24f, 1.0f));
	ImGui::TextWrapped("%s", STR_C("LMB on a node: select it   Shift+LMB: add or take out   drag a node up or down: its height (Ctrl: finer)   drag over the graph: select a stretch   the selected nodes show in the view too"));
	ImGui::PopStyleColor();
	ImGui::TextDisabled(STR_C("%.0f m long, nodes: %zu, heights %.1f - %.1f m; the road grey, the ground brown"), length, view.node_runs.size(), low, high);

	// what's done to the selected nodes
	std::size_t count{0};
	std::size_t first{view.selected.size()};
	std::size_t last{0};
	float sum{0.0f};
	for (std::size_t i = 0; i < view.selected.size(); ++i)
		if (view.selected[i] != 0)
		{
			++count;
			first = std::min(first, i);
			last = std::max(last, i);
			sum += view.node_heights[i];
		}
	ImGui::SeparatorText(STR_C("Selected nodes##roadprofile"));
	if (ImGui::SmallButton(STR_C("Select all##roadprofile")))
	{
		std::ranges::fill(view.selected, 1);
		road_profile_select_points();
	}
	ImGui::SameLine();
	if (ImGui::SmallButton(STR_C("Select none##roadprofile")))
	{
		std::ranges::fill(view.selected, 0);
		road_profile_select_points();
	}
	ImGui::SameLine();
	if (count == 0)
		ImGui::TextDisabled("%s", STR_C("none: click the nodes in the graph or the points in the view"));
	else
		ImGui::Text(STR_C("%zu, from %.0f m to %.0f m"), count, view.node_runs[first], view.node_runs[last]);
	std::array<char const *, 6> const operations{STR_C("Level##roadop"), STR_C("One grade"), STR_C("Vertical curve"), STR_C("Over the ground"), STR_C("Up or down by"), STR_C("Even out")};
	ImGui::SetNextItemWidth(200.0f);
	ImGui::Combo(STR_C("What to make of them##roadprofile"), &view.op, operations.data(), static_cast<int>(operations.size()));
	switch (view.op)
	{
	case 0:
		ImGui::SetNextItemWidth(120.0f);
		ImGui::InputFloat(STR_C("Height (m)##roadlevel"), &view.level, 0.1f, 1.0f, "%.2f");
		view.level = typed(view.level, -10000.0f, 10000.0f, 0.0f);
		ImGui::SameLine();
		if (ImGui::SmallButton(STR_C("their average")) && count > 0)
			view.level = std::round(sum / static_cast<float>(count) * 100.0f) / 100.0f;
		item_tooltip("All the selected nodes at this height, with no grade at them");
		break;
	case 1:
		ImGui::Checkbox(STR_C("From the first selected node to the last##roadgrade"), &view.grade_ends);
		if (false == view.grade_ends)
		{
			ImGui::SetNextItemWidth(120.0f);
			ImGui::InputFloat(STR_C("Grade (%)##roadgrade"), &view.grade, 0.1f, 1.0f, "%.2f");
			view.grade = typed(view.grade, -100.0f, 100.0f, 0.0f);
			item_tooltip("From the first selected node on, up along the road where it's more than 0");
		}
		break;
	case 2:
		ImGui::SetNextItemWidth(120.0f);
		ImGui::InputFloat(STR_C("Radius (m)##roadcurve"), &view.radius, 100.0f, 1000.0f, "%.0f");
		view.radius = typed(view.radius, 20.0f, 100000.0f, 2000.0f);
		item_tooltip("A curve rounding off where the grade before the selected nodes meets the one after them:\n"
		             "the grades are read from the nodes just outside the selection, so select a stretch with some of the road left on both sides");
		break;
	case 3:
		ImGui::SetNextItemWidth(120.0f);
		ImGui::InputFloat(STR_C("Over the ground by (m)##roadground"), &view.offset, 0.05f, 0.5f, "%.2f");
		view.offset = typed(view.offset, -1000.0f, 1000.0f, 0.0f);
		item_tooltip("Each selected node put this much over the ground under it; less than 0 puts it into a cutting");
		break;
	case 4:
		ImGui::SetNextItemWidth(120.0f);
		ImGui::InputFloat(STR_C("By (m)##roadshift"), &view.shift, 0.1f, 1.0f, "%+.2f");
		view.shift = typed(view.shift, -1000.0f, 1000.0f, 0.0f);
		item_tooltip("Less than 0 lowers them: a road into a cutting, then lead the terrain to it");
		break;
	case 5:
		ImGui::TextDisabled("%s", STR_C("By the grade and the radii of the class of the road below; the first and the last selected node stay"));
		break;
	default:
		break;
	}
	ImGui::BeginDisabled(count == 0);
	if (change_button(STR_C("Apply to the selected nodes##roadprofile")))
		road_profile_operation();
	ImGui::EndDisabled();

	ImGui::SeparatorText(STR_C("The whole road##roadprofile"));
	{
		std::vector<char const *> classes;
		for (auto const &entry : kRoadClasses)
			classes.push_back(STR_C(entry.name));
		ImGui::SetNextItemWidth(260.0f);
		if (ImGui::Combo(STR_C("Class of the road##roadprofile"), &view.road_class, classes.data(), static_cast<int>(classes.size())))
		{
			auto const &entry{kRoadClasses[std::clamp(view.road_class, 0, static_cast<int>(classes.size()) - 1)]};
			tool.maxgrade = entry.grade;
			tool.crest = entry.crest;
			tool.sag = entry.sag;
			view.radius = entry.crest;
		}
		item_tooltip("Sets the steepest grade and the smallest radii of the vertical curves about as the rules have them for that class");
	}
	if (ImGui::TreeNode(STR_C("Grade and radii##roadprofile")))
	{
		ImGui::SetNextItemWidth(120.0f);
		ImGui::DragFloat(STR_C("Steepest grade (%)##road"), &tool.maxgrade, 0.1f, 0.5f, 20.0f, "%.1f");
		ImGui::SetNextItemWidth(120.0f);
		ImGui::DragFloat(STR_C("Crest radius (m)##road"), &tool.crest, 50.0f, 50.0f, 50000.0f, "%.0f");
		item_tooltip("The smallest radius of the vertical curve over a hilltop: the larger, the farther a driver sees over it");
		ImGui::SetNextItemWidth(120.0f);
		ImGui::DragFloat(STR_C("Dip radius (m)##road"), &tool.sag, 50.0f, 50.0f, 50000.0f, "%.0f");
		ImGui::TreePop();
	}
	if (change_button(STR_C("Even out the whole road")))
		road_profile_smooth();
	item_tooltip("The heights of the whole road: grades no steeper and curves no sharper than set, as near the heights it had as that lets;\n"
	             "its two ends stay where they are, so it keeps meeting the junctions. Ctrl+Z takes it back");


	// the terrain and the tunnels work on the road shown: it's selected for them while they're done
	ImGui::SeparatorText(STR_C("Terrain##roadprofile"));
	ImGui::SetNextItemWidth(120.0f);
	if (ImGui::InputFloat(STR_C("Bank slope 1:n"), &tool.bankgrade, 0.25f, 0.5f, "%.2f"))
		tool.bankgrade = std::clamp(tool.bankgrade, 0.25f, 10.0f);
	ImGui::SetNextItemWidth(120.0f);
	if (ImGui::InputFloat(STR_C("Flat ground past the road (m)##roadterrain"), &tool.terrain_beside, 0.25f, 1.0f, "%.2f"))
		tool.terrain_beside = std::clamp(tool.terrain_beside, 0.0f, 20.0f);
	item_tooltip(STR_C("The ground is levelled wider than the road by this much either side, then the slopes begin: the edges of the road don't hang over them"));
	ImGui::Checkbox(STR_C("Take the grass from under the road##roadterrain"), &tool.terrain_grass);
	item_tooltip(STR_C("The grass grown on the terrain is taken away under the surface of the road and what's built beside it, so it doesn't stand out of the asphalt"));
	ImGui::Checkbox(STR_C("All the roads of the scenery##roadterrain"), &tool.every_road);
	if (change_button(STR_C("Lead the terrain to the road")))
	{
		{
			auto const road{view.road};
			auto const before{m_roadtool.selected};
			m_roadtool.selected = road;
			road_terrain(false);
			m_roadtool.selected = before;
			road_profile_sample();
		}
	}
	item_tooltip("The terrain made flat under the roadway and its sides, with slopes of the grade set for the banks (1:n) down or up to the ground around,\n"
	             "rough as the natural slopes of the track bed are set. It follows the road when it's led again. Ctrl+Z takes it back");
	ImGui::SameLine();
	if (change_button(STR_C("Let go##roadterrain")))
	{
		{
			auto const road{view.road};
			auto const before{m_roadtool.selected};
			m_roadtool.selected = road;
			road_terrain(true);
			m_roadtool.selected = before;
			road_profile_sample();
		}
	}
	item_tooltip("The terrain no longer shaped by the road (of the selected one, or of all of them)");
	ImGui::SeparatorText(STR_C("Structure under the track##roadprofile"));
	{
		std::array<char const *, 8> const types{STR_C("Pipe of corrugated steel"),
		                                        STR_C("Box culvert (reinforced concrete)"),
		                                        STR_C("Masonry arch (stone, brick)"),
		                                        STR_C("Frame viaduct (reinforced concrete)"),
		                                        STR_C("Slab of encased steel beams on abutments"),
		                                        STR_C("Deck plate girders, the track over them"),
		                                        STR_C("Through plate girders, the track between them"),
		                                        STR_C("Through truss, the track between the trusses")};
		std::array<float, 8> const clearances{3.5f, 3.5f, 4.7f, 4.7f, 4.7f, 4.7f, 4.7f, 4.7f};
		ImGui::BeginGroup();
		ImGui::SetNextItemWidth(260.0f);
		if (ImGui::Combo(STR_C("Kind##structure"), &tool.structure_type, types.data(), static_cast<int>(types.size())))
			tool.structure_clearance = clearances[static_cast<std::size_t>(std::clamp(tool.structure_type, 0, 7))];
		{
			// how much of the height over the road the kind takes under the formation: the bridges with the track between the girders the least
			auto const span{tool.structure_width > 0.5f ? static_cast<double>(tool.structure_width) : 8.0};
			ImGui::TextDisabled(STR_C("Takes %.2f m under the formation over the clearance"), crossing::depth_under(static_cast<crossing::kind>(std::clamp(tool.structure_type, 0, 7)), span));
		}
		item_tooltip("Where the road crosses the formation of a track (its modifier of the terrain). Under the embankment (a pipe, a box culvert, an arch,\n"
		             "a frame, a slab): faces where the slopes come down to them, wings along the slopes, the ground over them raised to cover them.\n"
		             "Bridges (deck or through plate girders, a truss): the embankment cut away between the abutments, the deck on bearings.\n"
		             "Every edge of the cut ground lies inside a wall or a wing, the opening has a floor of its own");
		ImGui::SetNextItemWidth(120.0f);
		ImGui::InputFloat(STR_C("Clearance over the road (m)##structure"), &tool.structure_clearance, 0.1f, 0.5f, "%.2f");
		tool.structure_clearance = std::clamp(tool.structure_clearance, 1.5f, 12.0f);
		ImGui::SetNextItemWidth(120.0f);
		ImGui::InputFloat(STR_C("Width of the opening (m)##structure"), &tool.structure_width, 0.5f, 1.0f, tool.structure_width > 0.5f ? "%.1f" : STR_C("as the road"));
		tool.structure_width = std::max(0.0f, tool.structure_width);
		item_tooltip("Between the walls; 0: the road with its shoulders and kerbs, half a metre more");
		ImGui::Checkbox(STR_C("As high as fits where the clearance doesn't##structure"), &tool.structure_fit);
		item_tooltip(STR_C("Where the formation of the track isn't high enough over the road for the clearance set, the structure is built with the clearance there's room for (2.5 m at least) and says so, instead of being refused"));
		ImGui::SetNextItemWidth(120.0f);
		ImGui::SliderInt(STR_C("Spans##structure"), &tool.structure_spans, 1, 6);
		item_tooltip(STR_C("More than one: piers stand between the spans, the width set shared by the spans and the piers; set the width for what's crossed, a road and a river beside it. A span narrower than 2 m isn't made"));
		std::array<char const *, 4> const parapets{STR_C("As the kind has it##parapet"), STR_C("Nothing##parapet"), STR_C("Railing (steel)##parapet"), STR_C("Wall##parapet")};
		ImGui::SetNextItemWidth(160.0f);
		ImGui::Combo(STR_C("On top of the faces##structure"), &tool.structure_parapet, parapets.data(), static_cast<int>(parapets.size()));
		item_tooltip(STR_C("What stands over each face along the track: an arch has a wall of its masonry, a viaduct and a span of girders a railing of steel, a culvert nothing"));
		ImGui::SetNextItemWidth(120.0f);
		ImGui::InputFloat(STR_C("Texture repeats every (m)##structure"), &tool.structure_tile, 0.25f, 1.0f, "%.2f");
		tool.structure_tile = std::clamp(tool.structure_tile, 0.25f, 50.0f);
		item_tooltip(STR_C("Lower lays the texture denser on the walls, higher stretches it"));
		char material[256];
		std::snprintf(material, sizeof(material), "%s", tool.structure_material.c_str());
		ImGui::SetNextItemWidth(220.0f);
		if (ImGui::InputText(STR_C("Texture##structure"), material, sizeof(material)))
			tool.structure_material = material;
		ImGui::SameLine();
		if (ImGui::BeginCombo("##structuretextures", nullptr, ImGuiComboFlags_NoPreview))
		{
			if (tool.structure_textures.empty())
				ImGui::TextDisabled("%s", STR_C("Look for them first"));
			for (auto const &entry : tool.structure_textures)
				if (ImGui::Selectable(entry.c_str(), entry == tool.structure_material))
					tool.structure_material = entry;
			ImGui::EndCombo();
		}
		ImGui::SameLine();
		if (ImGui::SmallButton(STR_C("Look for textures##structure")))
			structure_textures_search(false);
		item_tooltip("Textures under textures/ with concrete, brick, stone or wall in the name; one texture covers the whole structure");
		std::array<char, 256> steelwork{};
		std::snprintf(steelwork.data(), steelwork.size(), "%s", tool.structure_steel.c_str());
		ImGui::SetNextItemWidth(220.0f);
		if (ImGui::InputText(STR_C("Texture of the steel##structure"), steelwork.data(), steelwork.size()))
			tool.structure_steel = steelwork.data();
		item_tooltip(STR_C("Of the girders, the railings and the tube; empty: a plain dark colour with no texture"));
		std::array<char, 256> heap{};
		std::snprintf(heap.data(), heap.size(), "%s", tool.structure_earth.c_str());
		ImGui::SetNextItemWidth(220.0f);
		if (ImGui::InputText(STR_C("Texture of the earth##structure"), heap.data(), heap.size()))
			tool.structure_earth = heap.data();
		ImGui::SameLine();
		if (ImGui::BeginCombo("##structureearths", nullptr, ImGuiComboFlags_NoPreview))
		{
			if (tool.earth_textures.empty())
				ImGui::TextDisabled("%s", STR_C("Look for them first"));
			for (auto const &entry : tool.earth_textures)
				if (ImGui::Selectable(entry.c_str(), entry == tool.structure_earth))
					tool.structure_earth = entry;
			ImGui::EndCombo();
		}
		ImGui::SameLine();
		if (ImGui::SmallButton(STR_C("Look for textures##earth")))
			structure_textures_search(true);
		item_tooltip(STR_C("The earth heaped along the wings and the cornices, over the edges where the terrain is cut, down into the terrain round about; "
		                   "textures with earth, gravel, stone or soil in the name. Empty: the material of the terrain there"));
		ImGui::EndGroup();
		ImGui::SameLine();
		{
			crossing::options shown;
			shown.type = static_cast<crossing::kind>(std::clamp(tool.structure_type, 0, static_cast<int>(crossing::kind::count) - 1));
			shown.clearance = tool.structure_clearance;
			shown.width = tool.structure_width;
			shown.spans = tool.structure_spans;
			shown.fit = tool.structure_fit;
			shown.parapet = tool.structure_parapet;
			render_structure_preview(shown);
		}
		if (change_button(STR_C("Build the structures under the tracks")))
			{
				auto const road{view.road};
				auto const before{m_roadtool.selected};
				m_roadtool.selected = road;
				road_structures(false);
				m_roadtool.selected = before;
				road_profile_sample();
			}
		item_tooltip("At every crossing of this road with the formation of a track, where the road runs under it at the height set in the profile.\n"
		             "The structures of the road built before are taken away first. Ctrl+Z brings the terrain back, the button beside takes the models away");
		ImGui::SameLine();
		if (change_button(STR_C("Take them away##structure")))
			{
				auto const road{view.road};
				auto const before{m_roadtool.selected};
				m_roadtool.selected = road;
				road_structures(true);
				m_roadtool.selected = before;
				road_profile_sample();
			}
		item_tooltip("The structures of this road taken away and the holes before their faces closed");
		if (false == tool.structure_note.empty())
			ImGui::TextColored(ImVec4(1.0f, 0.8f, 0.3f, 1.0f), "%s", tool.structure_note.c_str());
	}
	if (false == tool.status.empty())
		ImGui::TextWrapped("%s", tool.status.c_str());
	ImGui::End();
}


