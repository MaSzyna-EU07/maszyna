/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "editor/editorStation.hpp"
#include "editor/editorAlignmentStore.hpp"
#include "editor/editorGeometry.hpp"
#include "editor/editorKilometrage.hpp"
#include "editor/editorSwitchStore.hpp"
#include "editor/editorTrack.hpp"
#include "simulation/simulation.h"
#include "world/Track.h"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <limits>
#include <map>
#include <span>
#include <numeric>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <format>

namespace station
{

using geometry::bezier;
using geometry::plan_distance;
using geometry::same_point;

namespace
{

bool rail(TTrack const &Track)
{
	return (Track.iCategoryFlag & 15) == 1 && false == Track.m_editorremoved && false == Track.m_paths.empty();
}

// switches, crossings and turntables: where the plain track between them ends
bool node(TTrack const &Track)
{
	return Track.eType != tt_Normal;
}

glm::dvec3 end_of(TTrack const &Track, int const Path, bool const Atend)
{
	return Track.m_paths[Path].points[Atend ? segment_data::point::end : segment_data::point::start];
}

TTrack *neighbour(TTrack const &Track, int const Path, bool const Atend)
{
	if (Track.SwitchExtension != nullptr && (Track.eType == tt_Switch || Track.eType == tt_Cross))
		return Atend ? Track.SwitchExtension->pNexts[Path & 1] : Track.SwitchExtension->pPrevs[Path & 1]; // NOSONAR
	return Atend ? Track.trNext : Track.trPrev;
}

// the end of the track at the point
bool end_at(TTrack const &Track, glm::dvec3 const &Point, int &Path, bool &Atend)
{
	for (int path = 0; path < static_cast<int>(Track.m_paths.size()); ++path)
		for (auto const atend : {false, true})
			if (glm::distance(end_of(Track, path, atend), Point) < same_point)
			{
				Path = path;
				Atend = atend;
				return true;
			}
	return false;
}

// the ends of the paths of a switch, each place once: its start, the ends of its paths
std::vector<std::pair<int, bool>> ends_of(TTrack const &Track)
{
	std::vector<std::pair<int, bool>> result;
	for (int path = 0; path < static_cast<int>(Track.m_paths.size()); ++path)
		for (auto const atend : {false, true})
		{
			auto const point{end_of(Track, path, atend)};
			if (std::ranges::none_of(result, [&](auto const &End) { return glm::distance(end_of(Track, End.first, End.second), point) < same_point; }))
				result.emplace_back(path, atend);
		}
	return result;
}

double plan_length(TTrack const &Track, int const Path)
{
	return bezier{Track.m_paths[Path]}.plan_length(16);
}

// plain track from an end of a switch on, up to the next switch, a free end or past the limit
struct chain
{
	std::vector<TTrack *> tracks;
	double length{0.0};
	TTrack *reached{nullptr}; // the switch met at its other end
	bool ended{false}; // at a free end
	TTrack const *from{nullptr}; // the switch it leads out of, with the end of it
	int path{0};
	bool atend{false};
};

chain follow(TTrack const &From, int const Path, bool const Atend, double const Limit)
{
	chain result;
	result.from = &From;
	result.path = Path;
	result.atend = Atend;
	auto point{end_of(From, Path, Atend)};
	auto *next{neighbour(From, Path, Atend)};
	while (next != nullptr && result.length <= Limit && rail(*next))
	{
		if (node(*next))
		{
			result.reached = next;
			return result;
		}
		int path{0};
		bool atend{false};
		if (false == end_at(*next, point, path, atend) || std::ranges::find(result.tracks, next) != result.tracks.end())
			break;
		result.tracks.push_back(next);
		result.length += plan_length(*next, 0);
		point = end_of(*next, 0, false == atend);
		next = neighbour(*next, 0, false == atend);
	}
	result.ended = next == nullptr || false == rail(*next);
	return result;
}

// the switches and the plain tracks of the station, and the lines leading out of it
struct area
{
	std::vector<TTrack *> switches;
	std::vector<TTrack *> plain;
	std::vector<chain> exits;
	std::vector<chain> ends; // tracks ending free: sidings, or lines cut off by the edge of the scenery
};

// the switch the station is searched from: the track itself, or the nearest one within the link
TTrack *first_switch(TTrack &From, options const &Options)
{
	auto *first{node(From) ? &From : nullptr};
	if (first == nullptr)
	{
		auto nearest{Options.link};
		for (auto const atend : {false, true})
			if (auto const line{follow(From, 0, atend, Options.link)}; line.reached != nullptr && line.length < nearest)
			{
				nearest = line.length;
				first = line.reached;
			}
	}
	return first;
}

// the tracks not known before: known from now on, plain tracks of the station
void addPlainTracks(area &Result, std::unordered_set<TTrack const *> &Known, std::vector<TTrack *> const &Tracks)
{
	for (auto *track : Tracks)
		if (Known.insert(track).second)
			Result.plain.push_back(track);
}

// the switches reached from the first one, the tracks between them and the lines out of the station
void gather_switches(area &Result, std::unordered_set<TTrack const *> &Known, options const &Options)
{
	for (std::size_t i = 0; i < Result.switches.size(); ++i)
	{
		auto const &from{*Result.switches[i]};
		for (auto const &[path, atend] : ends_of(from))
		{
			auto line{follow(from, path, atend, Options.link)};
			if (line.reached == nullptr)
			{
				(line.ended ? Result.ends : Result.exits).push_back(std::move(line));
				continue;
			}
			addPlainTracks(Result, Known, line.tracks);
			if (line.reached != nullptr && Known.insert(line.reached).second)
				Result.switches.push_back(line.reached);
		}
	}
}

// a link longer than the limit between two switches of the station is a track of it, not two lines out
void join_long_links(area &Result, std::unordered_set<TTrack const *> &Known)
{
	auto exits{std::move(Result.exits)};
	Result.exits.clear();
	for (auto &line : exits)
	{
		if (false == line.ended)
			if (auto const whole{follow(*line.from, line.path, line.atend, std::numeric_limits<double>::max())}; whole.reached != nullptr && Known.contains(whole.reached))
			{
				addPlainTracks(Result, Known, whole.tracks);
				continue;
			}
		if (std::ranges::none_of(line.tracks, [&Known](TTrack const *Track) { return Known.contains(Track); }))
			Result.exits.push_back(std::move(line));
	}
}

area collect(TTrack &From, options const &Options)
{
	area result;
	if (false == rail(From))
		return result;
	auto *first{first_switch(From, Options)};
	if (first == nullptr)
		return result;
	std::unordered_set<TTrack const *> known{first};
	result.switches.push_back(first);
	gather_switches(result, known, Options);
	join_long_links(result, known);
	return result;
}

std::vector<glm::dvec3> points_of(TTrack const &Track, int const Path, double &Length)
{
	bezier const curve{Track.m_paths[Path]};
	Length = curve.plan_length(16);
	auto const count{std::clamp(static_cast<int>(Length / 2.0), 2, 64)};
	std::vector<glm::dvec3> result;
	for (int i = 0; i <= count; ++i)
		result.push_back(curve.point(static_cast<double>(i) / count));
	return result;
}

// the points of the path a metre or so apart, for the joints to come out the same however the tracks are cut
std::vector<glm::dvec3> dense_points(TTrack const &Track, int const Path, double &Length)
{
	bezier const curve{Track.m_paths[Path]};
	Length = curve.plan_length(64);
	auto const count{std::clamp(static_cast<int>(std::ceil(Length)), 2, 4000)};
	std::vector<glm::dvec3> result;
	for (int i = 0; i <= count; ++i)
		result.push_back(curve.point(static_cast<double>(i) / count));
	return result;
}

// the map shows the east to the right and the north up: the x of the scenery runs to the west
glm::dvec2 map_of(glm::dvec3 const &Point)
{
	return {-Point.x, Point.z};
}

double constexpr kStart{1.5}; // m, a joint before the start of a switch
double constexpr kFouling{3.5}; // m, between the axes at the fouling point of two tracks
double constexpr kBeyond{4.2}; // m, from a fouling point on to the joint beyond it, Ie-4 § 33
double constexpr kBranches{10.0}; // m, the ends of a switch closer together are the ends of its paths at the frog
double constexpr kReach{120.0}; // m, along a branch looked for its fouling point
double constexpr kSection{30.0}; // m, the shortest stretch between two joints made a track circuit of its own
double constexpr kSnap{0.3}; // m, a joint this close to the end of a track lies at the end
double constexpr kThrough{400.0}; // m, of the switches a station track is followed through for its circuits beyond
double constexpr kEntry{300.0}; // m, from the joint of the station out to its entry signal
double constexpr kJoint{3.5}; // m, from a shunting signal to the joint of the circuit it guards
double constexpr kStopping{200.0}; // m, the shortest circuit of a station track a train is sent out of by an exit signal
double constexpr kSignalSide{2.25}; // m, from the axis to a signal
double constexpr kSignalClear{2.5}; // m, the least from a signal to the axis of another track
double constexpr kSignalApart{3.0}; // m, the least between two signals

// the points of the way out of an end of the track, as a train runs: along the main path of a switch run into from its start,
// back along the path of one run into from the end of it
std::vector<glm::dvec3> ahead(TTrack const &From, int const Path, bool const Atend, double const Length)
{
	std::vector result{end_of(From, Path, Atend)};
	auto const *next{neighbour(From, Path, Atend)};
	std::unordered_set<TTrack const *> seen{&From};
	double length{0.0};
	while (next != nullptr && length < Length && rail(*next) && seen.insert(next).second)
	{
		int path{0};
		bool atend{false};
		if (false == end_at(*next, result.back(), path, atend))
			break;
		if (next->eType == tt_Switch && false == atend)
			path = 0;
		double plan{0.0};
		auto points{dense_points(*next, path, plan)};
		if (atend)
			std::ranges::reverse(points);
		result.insert(result.end(), points.begin() + 1, points.end());
		length += plan;
		auto const *track{next};
		next = neighbour(*track, path, false == atend);
	}
	return result;
}

// the path of a switch a train run into from its start goes on along: the one turning the least
int straighter(TTrack const &Switch)
{
	if (Switch.eType != tt_Switch || Switch.m_paths.size() < 2)
		return 0;
	auto const turn = [&](int const Path) {
		bezier const curve{Switch.m_paths[Path]};
		auto const from{curve.first(0.0)};
		auto const to{curve.first(1.0)};
		return std::abs(std::atan2(from.x * to.z - from.z * to.x, from.x * to.x + from.z * to.z));
	};
	return turn(1) < turn(0) ? 1 : 0;
}

// the tracks of the run from the end of the track at the point on, through the switches along their straighter paths
std::vector<TTrack *> straight_run(TTrack &Track, glm::dvec3 Point, double const Limit)
{
	std::vector result{&Track};
	std::unordered_set<TTrack const *> seen{&Track};
	int path{0};
	bool atend{false};
	if (false == end_at(Track, Point, path, atend))
		return result;
	auto *next{neighbour(Track, path, atend)};
	double length{0.0};
	while (next != nullptr && length < Limit && rail(*next) && seen.insert(next).second)
	{
		if (false == end_at(*next, Point, path, atend))
			break;
		if (next->eType == tt_Switch && false == atend)
			path = straighter(*next);
		result.push_back(next);
		length += plan_length(*next, path);
		Point = end_of(*next, path, false == atend);
		auto const *track{next};
		next = neighbour(*track, path, false == atend);
	}
	return result;
}

double plan_gap(glm::dvec3 const &Point, std::vector<glm::dvec3> const &Line)
{
	glm::dvec2 const point{Point.x, Point.z};
	auto best{glm::distance(point, glm::dvec2{Line.front().x, Line.front().z})};
	for (std::size_t i = 1; i < Line.size(); ++i)
	{
		glm::dvec2 const a{Line[i - 1].x, Line[i - 1].z};
		glm::dvec2 const along{glm::dvec2{Line[i].x, Line[i].z} - a};
		auto const length2{glm::dot(along, along)};
		auto const t{length2 > 1e-12 ? std::clamp(glm::dot(point - a, along) / length2, 0.0, 1.0) : 0.0};
		best = std::min(best, glm::distance(point, a + along * t));
	}
	return best;
}

// how far out from the end of the switch along the track leading on its fouling point lies, below 0 within the switch: where the
// axes of the path there and of the other one are 3.5 m apart; none at the start of a switch
std::optional<double> fouling(TTrack const &Switch, int const Path, bool const Atend)
{
	auto const point{end_of(Switch, Path, Atend)};
	std::optional<std::pair<int, bool>> other;
	auto nearest{kBranches};
	for (auto const &[path, atend] : ends_of(Switch))
		if (auto const distance{plan_distance(end_of(Switch, path, atend), point)}; distance > same_point && distance < nearest)
		{
			nearest = distance;
			other = std::make_pair(path, atend);
		}
	if (false == other.has_value())
		return std::nullopt;
	auto const theirs{ahead(Switch, other->first, other->second, kReach + 50.0)};
	if (plan_gap(point, theirs) >= kFouling)
	{
		// the fouling point within the switch: back along its paths to it
		double length{0.0};
		auto mine{dense_points(Switch, Path, length)};
		auto const own{dense_points(Switch, other->first, length)};
		if (Atend)
			std::ranges::reverse(mine);
		double back{0.0};
		for (std::size_t i = 1; i < mine.size() && plan_gap(mine[i], own) >= kFouling; ++i)
			back += plan_distance(mine[i - 1], mine[i]);
		return -back;
	}
	auto const mine{ahead(Switch, Path, Atend, kReach)};
	double along{0.0};
	auto gap{plan_gap(mine.front(), theirs)};
	for (std::size_t i = 1; i < mine.size(); ++i)
	{
		auto const step{plan_distance(mine[i - 1], mine[i])};
		auto const next{plan_gap(mine[i], theirs)};
		if (next >= kFouling)
			return along + (next > gap ? step * std::clamp((kFouling - gap) / (next - gap), 0.0, 1.0) : step);
		along += step;
		gap = next;
	}
	return along - kBeyond;
}

// how far from the end of the switch its joint lies: 4.2 m beyond the fouling point at a branch, before the start elsewhere
double clearance(TTrack const &Switch, int const Path, bool const Atend)
{
	auto const point{fouling(Switch, Path, Atend)};
	return point.has_value() ? std::max(0.0, *point + kBeyond) : kStart;
}

// the tracks the run through the station is searched from: the first ones of the lines leading out and of those ending free
std::vector<TTrack *> runStarts(area const &Found)
{
	std::vector<TTrack *> starts;
	for (auto const *lines : {&Found.exits, &Found.ends})
		for (auto const &line : *lines)
			if (false == line.tracks.empty())
				starts.push_back(line.tracks.front());
	if (starts.empty())
		starts.push_back(Found.switches.front());
	return starts;
}

// the axis: the run through the station along the main paths of its switches which passes the most of them
editor_track::route mainRun(area const &Found, std::unordered_set<TTrack const *> const &Switches)
{
	editor_track::route best;
	std::size_t most{0};
	double longest{0.0};
	for (auto *start : runStarts(Found))
	{
		auto route{editor_track::run_route(*start, 20000.0)};
		std::size_t passed{0};
		double length{0.0};
		for (auto const &span : route.spans)
		{
			passed += Switches.count(span.track);
			length += plan_length(*span.track, span.path);
		}
		if (passed > most || (passed == most && length > longest))
		{
			most = passed;
			longest = length;
			best = std::move(route);
		}
	}
	return best;
}

void layAxis(layout &Layout, editor_track::route const &Run)
{
	for (auto const &span : Run.spans)
	{
		double length{0.0};
		auto points{points_of(*span.track, span.path, length)};
		if (false == span.forward)
			std::ranges::reverse(points);
		for (auto const &point : points)
			if (Layout.axis.empty() || plan_distance(Layout.axis.back(), point) > 0.01)
				Layout.axis.push_back(point);
	}
}

// the chainage of the points of the axis
void measureAxis(layout &Layout)
{
	Layout.chainage.assign(1, 0.0);
	for (std::size_t i = 1; i < Layout.axis.size(); ++i)
		Layout.chainage.push_back(Layout.chainage.back() + plan_distance(Layout.axis[i - 1], Layout.axis[i]));
}

void reverseAxis(layout &Layout)
{
	std::ranges::reverse(Layout.axis);
	measureAxis(Layout);
}

// the km of the start of the switch, in m: of the kilometrage of the line, of its record, of the alignment
std::optional<double> switchKm(TTrack const &Switch, glm::dvec3 const &Start)
{
	double line_km{0.0};
	if (auto const line{kilometrage::line_at(Start)}; false == line.empty() && kilometrage::km_at(line, Start, line_km))
		return line_km * 1000.0;
	if (auto const record{switch_store::named(Switch)}; record && record->km.has_value())
		return record->km;
	return alignment_store::chainage_at(Start);
}

using KmMarks = std::vector<std::pair<double, double>>; // the chainage and the km, in m

KmMarks kmMarks(layout const &Layout, std::span<TTrack *const> const Switches)
{
	KmMarks marks;
	for (auto const *track : Switches)
	{
		auto const start{end_of(*track, 0, false)};
		if (auto const km{switchKm(*track, start)}; km.has_value())
			marks.emplace_back(project(Layout, start).x, *km);
	}
	return marks;
}

struct KmFit
{
	std::size_t agree{0};
	double origin{0.0};
};

// the km at chainage 0 by the middle one of the marks, and how many of them agree on it; Length: of the axis
KmFit fitKm(KmMarks const &Marks, double const Length, bool const Reversed)
{
	double constexpr kAgree{50.0}; // m
	std::vector<double> origins;
	for (auto const &[chainage, km] : Marks)
		origins.push_back(km - (Reversed ? Length - chainage : chainage));
	std::ranges::nth_element(origins, origins.begin() + origins.size() / 2);
	KmFit result{0, origins[origins.size() / 2]};
	for (auto const origin : origins)
		result.agree += std::abs(origin - result.origin) <= kAgree ? 1 : 0;
	return result;
}

// the chainage runs with the km of the switches, when they have one and most of them agree on it
void orientByKm(layout &Layout, KmMarks const &Marks)
{
	if (Marks.empty())
		return;
	auto const length{Layout.chainage.back()};
	auto const along{fitKm(Marks, length, false)};
	auto const against{fitKm(Marks, length, true)};
	auto const reversed{against.agree > along.agree};
	auto const &chosen{reversed ? against : along};
	if (chosen.agree * 2 < Marks.size())
		return;
	if (reversed)
		reverseAxis(Layout);
	Layout.kilometrage = true;
	Layout.km = chosen.origin / 1000.0;
}

// how far the tracks of the line run out of the chainage of the switches, from Low to High
double beyondSwitches(layout const &Layout, chain const &Line, double const Low, double const High)
{
	auto beyond{0.0};
	for (auto const *track : Line.tracks)
		for (auto const atend : {false, true})
		{
			auto const at{project(Layout, end_of(*track, 0, atend))};
			beyond = std::max({beyond, Low - at.x, at.x - High});
		}
	return beyond;
}

// a long track ending free far beyond the switches is a line cut off by the edge of the scenery, else a siding
void partEnds(layout const &Layout, area const &Found, options const &Options, std::vector<chain> &Exits, std::vector<TTrack *> &Plain)
{
	auto low{std::numeric_limits<double>::max()};
	auto high{std::numeric_limits<double>::lowest()};
	for (auto const *track : Found.switches)
	{
		auto const along{project(Layout, end_of(*track, 0, false)).x};
		low = std::min(low, along);
		high = std::max(high, along);
	}
	for (auto const &line : Found.ends)
	{
		if (beyondSwitches(Layout, line, low, high) > Options.approach * 0.5 && line.length > Options.approach)
			Exits.push_back(line);
		else
			Plain.insert(Plain.end(), line.tracks.begin(), line.tracks.end());
	}
}

// the paths of the track, laid out along the axis
void addPaths(layout &Layout, TTrack &Track, bool const Approach)
{
	for (int index = 0; index < static_cast<int>(Track.m_paths.size()); ++index)
	{
		path entry;
		entry.track = &Track;
		entry.index = index;
		entry.approach = Approach;
		entry.points = points_of(Track, index, entry.length);
		for (auto const &point : entry.points)
			entry.schematic.push_back(project(Layout, point));
		Layout.paths.push_back(std::move(entry));
	}
}

// the line leading out, as far as the approach
void addLine(layout &Layout, chain const &Line, double const Approach)
{
	double length{0.0};
	Layout.lines.emplace_back();
	for (auto *track : Line.tracks)
	{
		if (length >= Approach)
			break;
		addPaths(Layout, *track, true);
		Layout.lines.back().push_back(track);
		length += plan_length(*track, 0);
	}
}

// the chainage over which the switches lie and the offsets of the outermost tracks
void measureStation(layout &Layout, std::unordered_set<TTrack const *> const &Switches)
{
	Layout.from = std::numeric_limits<double>::max();
	Layout.to = std::numeric_limits<double>::lowest();
	Layout.low = std::numeric_limits<double>::max();
	Layout.high = std::numeric_limits<double>::lowest();
	for (auto const &entry : Layout.paths)
	{
		if (entry.approach)
			continue;
		for (auto const &point : entry.schematic)
		{
			if (Switches.contains(entry.track))
			{
				Layout.from = std::min(Layout.from, point.x);
				Layout.to = std::max(Layout.to, point.x);
			}
			Layout.low = std::min(Layout.low, point.y);
			Layout.high = std::max(Layout.high, point.y);
		}
	}
}

// of each line leading out its index and its point the nearest to 60 m beyond the switches
std::vector<std::pair<std::size_t, glm::dvec2>> leavingLines(layout const &Layout)
{
	std::vector<std::pair<std::size_t, glm::dvec2>> leaving;
	auto const beyond = [&Layout](glm::dvec2 const &Point) { return std::abs(std::max(Layout.from - Point.x, Point.x - Layout.to) - 60.0); };
	for (std::size_t index = 0; index < Layout.lines.size(); ++index)
	{
		std::vector<glm::dvec2> points;
		for (auto const &path : Layout.paths)
			if (path.approach && std::ranges::find(Layout.lines[index], path.track) != Layout.lines[index].end())
				points.insert(points.end(), path.schematic.begin(), path.schematic.end());
		if (false == points.empty())
			leaving.emplace_back(index, *std::ranges::min_element(points, [&beyond](glm::dvec2 const &A, glm::dvec2 const &B) { return beyond(A) < beyond(B); }));
	}
	return leaving;
}

// the run from the line on along the main paths of the switches is the other main track
void takeSecond(layout &Layout, std::span<TTrack *const> const Line, std::unordered_set<TTrack const *> const &Axis, std::unordered_set<TTrack const *> const &Switches, double const Approach)
{
	// the run goes in from the end of the line at the station
	auto &first{*Line.front()};
	auto const *start{neighbour(first, 0, false)};
	auto const inwards{start == nullptr || false == Switches.contains(start)};
	for (auto *track : straight_run(first, end_of(first, 0, inwards), Layout.chainage.back() + 2.0 * Approach))
		if (false == Axis.contains(track) && std::ranges::find(Layout.second, track) == Layout.second.end())
			Layout.second.push_back(track);
}

// a double-track line: another line leaves the station by the one along the axis a few metres aside; the run from it along
// the main paths of the switches is the other main track
void findSecond(layout &Layout, std::unordered_set<TTrack const *> const &Switches, double const Approach)
{
	std::unordered_set<TTrack const *> const axis(Layout.main.begin(), Layout.main.end());
	auto const leaving{leavingLines(Layout)};
	for (auto const &[along, at] : leaving)
	{
		if (false == axis.contains(Layout.lines[along].front()) || false == Layout.second.empty())
			continue;
		for (auto const &[aside, there] : leaving)
		{
			if (aside == along || axis.contains(Layout.lines[aside].front()) || (at.x < Layout.from) != (there.x < Layout.from) || std::abs(there.y - at.y) < 3.0 || std::abs(there.y - at.y) > 7.0)
				continue;
			takeSecond(Layout, Layout.lines[aside], axis, Switches, Approach);
			break;
		}
	}
}

} // namespace

std::optional<layout> find(TTrack &From, options const &Options)
{
	auto const found{collect(From, Options)};
	if (found.switches.empty())
		return std::nullopt;
	std::unordered_set<TTrack const *> const switches(found.switches.begin(), found.switches.end());
	auto const best{mainRun(found, switches)};
	layout result;
	layAxis(result, best);
	if (result.axis.size() < 2)
		return std::nullopt;
	measureAxis(result);
	orientByKm(result, kmMarks(result, found.switches));
	// without the km the station runs from the west to the east, as the map shows it
	if (false == result.kilometrage && map_of(result.axis.back()).x < map_of(result.axis.front()).x)
		reverseAxis(result);
	std::vector<chain> exits{found.exits};
	std::vector<TTrack *> plain{found.plain};
	partEnds(result, found, Options, exits, plain);
	for (auto *track : found.switches)
		addPaths(result, *track, false);
	for (auto *track : plain)
		addPaths(result, *track, false);
	for (auto const &line : exits)
		addLine(result, line, Options.approach);
	measureStation(result, switches);
	result.switches = found.switches;
	std::ranges::sort(result.switches, [&result](TTrack const *A, TTrack const *B) { return project(result, end_of(*A, 0, false)).x < project(result, end_of(*B, 0, false)).x; });
	for (auto const &span : best.spans)
		result.main.push_back(span.track);
	findSecond(result, switches, Options.approach);
	return result;
}

glm::dvec2 project(layout const &Layout, glm::dvec3 const &Point)
{
	auto const point{map_of(Point)};
	auto best{std::numeric_limits<double>::max()};
	glm::dvec2 result{0.0};
	for (std::size_t i = 1; i < Layout.axis.size(); ++i)
	{
		auto const a{map_of(Layout.axis[i - 1])};
		auto const b{map_of(Layout.axis[i])};
		auto const along{b - a};
		auto const length{glm::length(along)};
		if (length < 1e-9)
			continue;
		auto const unit{along / length};
		// beyond the ends of the axis it goes on straight
		auto const t{std::clamp(glm::dot(point - a, unit), i == 1 ? std::numeric_limits<double>::lowest() : 0.0, i + 1 == Layout.axis.size() ? std::numeric_limits<double>::max() : length)};
		auto const foot{a + unit * t};
		auto const distance{glm::distance(point, foot)};
		if (distance >= best)
			continue;
		best = distance;
		auto const side{point - foot};
		result = {Layout.chainage[i - 1] + t, unit.x * side.y - unit.y * side.x};
	}
	return result;
}

double km_of(layout const &Layout, double const Chainage)
{
	return Layout.km + Chainage / 1000.0;
}

namespace
{

// a track rising more than this to the chainage runs across the rows
double constexpr kAcross{0.04};
// m, two tracks this far apart lie side by side
double constexpr kSideBySide{1.0};
// m of the chainage, points of two tracks compared side by side
double constexpr kAbreast{3.0};
// m, a plain stretch between the switches keeps this much of its length in the plot, the rest shortened to kKept of it
double constexpr kWhole{60.0};
double constexpr kKept{0.3};
// m, how far a slant is followed over the tracks to the row it ends on
double constexpr kSlantSearch{400.0};
// m, the plot puts a point of the schematic on a path no farther from it
double constexpr kNearPath{15.0};

double shortened(double const Length)
{
	return Length <= kWhole ? Length : kWhole + (Length - kWhole) * kKept;
}

double lengthened(double const Length)
{
	return Length <= kWhole ? Length : kWhole + (Length - kWhole) / kKept;
}

// rows, for the offset gone off a row: at most three rows further
double rows_off(double const Steps)
{
	auto const size{std::abs(Steps)};
	return std::copysign(size <= 1.0 ? size : 1.0 + 2.0 * (1.0 - std::exp((1.0 - size) * 0.5)), Steps);
}

} // namespace

double drawing::x(double const Chainage) const
{
	if (warp.empty())
		return Chainage;
	if (Chainage <= warp.front().x)
		return warp.front().y - shortened(warp.front().x - Chainage);
	if (Chainage >= warp.back().x)
		return warp.back().y + shortened(Chainage - warp.back().x);
	auto const next{std::ranges::upper_bound(warp, Chainage, std::less{}, [](glm::dvec2 const &Point) { return Point.x; })};
	auto const &a{*(next - 1)};
	auto const &b{*next};
	return a.y + (b.y - a.y) * (Chainage - a.x) / std::max(1e-9, b.x - a.x);
}

double drawing::chainage(double const X) const
{
	if (warp.empty())
		return X;
	if (X <= warp.front().y)
		return warp.front().x - lengthened(warp.front().y - X);
	if (X >= warp.back().y)
		return warp.back().x + lengthened(X - warp.back().y);
	auto const next{std::ranges::upper_bound(warp, X, std::less{}, [](glm::dvec2 const &Point) { return Point.y; })};
	auto const &a{*(next - 1)};
	auto const &b{*next};
	return a.x + (b.x - a.x) * (X - a.y) / std::max(1e-9, b.y - a.y);
}

glm::dvec2 drawing::at(glm::dvec2 const &Schematic) const
{
	auto best{kNearPath * kNearPath};
	glm::dvec2 result{x(Schematic.x), Schematic.y / spacing * row_height};
	if (false == runs.empty())
	{
		auto const [low, high]{std::ranges::minmax_element(runs, [](run const &A, run const &B) { return A.row < B.row; })};
		result.y = std::clamp(result.y, (low->row - 3.0) * row_height, (high->row + 3.0) * row_height);
	}
	for (std::size_t p = 0; p < schematic.size() && p < paths.size(); ++p)
	{
		auto const &points{schematic[p]};
		if (points.empty() || std::max(points.front().x, points.back().x) + 2.0 * kNearPath < Schematic.x || std::min(points.front().x, points.back().x) - 2.0 * kNearPath > Schematic.x)
			continue;
		for (std::size_t i = 1; i < points.size(); ++i)
		{
			auto const &a{points[i - 1]};
			auto const along{points[i] - a};
			auto const length2{glm::dot(along, along)};
			auto const t{length2 > 1e-12 ? std::clamp(glm::dot(Schematic - a, along) / length2, 0.0, 1.0) : 0.0};
			auto const gap{a + along * t - Schematic};
			if (auto const distance2{glm::dot(gap, gap)}; distance2 < best)
			{
				best = distance2;
				result = paths[p][i - 1] + (paths[p][i] - paths[p][i - 1]) * t;
			}
		}
	}
	return result;
}

namespace
{

int constexpr kNoRow{std::numeric_limits<int>::min()}; // of a point off the rows

// the rows of two tracks lying side by side pushed apart, away from the axis; whether they had to be
bool pushApart(drawing::run &Left, drawing::run &Right)
{
	if (Left.row > Right.row)
		return false;
	if (Left.offset + Right.offset >= 0.0)
		Left.row = Right.row + 1;
	else
		Right.row = Left.row - 1;
	return true;
}

// lays the schematic of a station out on rows
class Generalizer
{
  public:
	explicit Generalizer(layout const &Layout) : station{Layout}, paths{Layout.paths}, count{Layout.paths.size()}, met(count), along(count), runOf(count, -1), rows(count) {}

	drawing draw()
	{
		for (auto const &path : paths)
			result.schematic.push_back(path.schematic);
		findMeetings();
		findAlong();
		findRuns();
		sampleRuns();
		findNeighbours();
		placeRuns();
		centreMain();
		closeGaps();
		findWarp();
		findRows();
		drawPaths();
		return std::move(result);
	}

  private:
	struct OnRow
	{
		glm::dvec2 drawn{0.0};
		double offset{0.0}; // in the schematic
	};

	bool plain(std::size_t const Path) const
	{
		return paths[Path].track == nullptr || false == node(*paths[Path].track);
	}

	bool usable(std::size_t const Path) const
	{
		return paths[Path].points.size() >= 2 && paths[Path].points.size() == paths[Path].schematic.size();
	}

	glm::dvec3 const &endPoint(std::size_t const Path, bool const Atend) const
	{
		return Atend ? paths[Path].points.back() : paths[Path].points.front();
	}

	static double height(int const Row)
	{
		return static_cast<double>(Row) * row_height;
	}

	// the path is of a run which has points along the axis
	bool onLevelRun(std::size_t const Path) const
	{
		return runOf[Path] >= 0 && level[runOf[Path]];
	}

	void meetEnds(std::size_t const P, std::size_t const Q)
	{
		for (auto const pend : {false, true})
			for (auto const qend : {false, true})
				if (plan_distance(endPoint(P, pend), endPoint(Q, qend)) < 0.05)
				{
					met[P][pend].emplace_back(Q, qend);
					met[Q][qend].emplace_back(P, pend);
				}
	}

	// the ends of the paths which meet
	void findMeetings()
	{
		for (std::size_t p = 0; p < count; ++p)
			for (std::size_t q = p + 1; q < count && usable(p); ++q)
				if (usable(q))
					meetEnds(p, q);
	}

	// the points running along the axis rather than across it
	void findAlong()
	{
		for (std::size_t p = 0; p < count; ++p)
		{
			auto const &points{paths[p].schematic};
			for (std::size_t i = 0; i < points.size(); ++i)
			{
				auto const &a{points[i > 0 ? i - 1 : i]};
				auto const &b{points[i + 1 < points.size() ? i + 1 : i]};
				along[p].push_back(std::abs(b.x - a.x) > 1e-3 && std::abs(b.y - a.y) < std::abs(b.x - a.x) * kAcross);
			}
		}
	}

	// the paths joined end to end with the path where nothing else meets them, into the run
	void followRun(std::size_t const Path, int const Index)
	{
		runOf[Path] = Index;
		std::vector stack{Path};
		while (false == stack.empty())
		{
			auto const current{stack.back()};
			stack.pop_back();
			result.runs[Index].paths.push_back(current);
			for (auto const atend : {false, true})
			{
				if (met[current][atend].size() != 1)
					continue;
				auto const [other, otherend]{met[current][atend].front()};
				if (plain(other) && runOf[other] < 0 && met[other][otherend].size() == 1)
				{
					runOf[other] = Index;
					stack.push_back(other);
				}
			}
		}
	}

	// the station tracks: plain paths joined end to end where nothing else meets them, each on a row of its own
	void findRuns()
	{
		for (std::size_t p = 0; p < count; ++p)
		{
			if (runOf[p] >= 0 || false == plain(p) || false == usable(p))
				continue;
			auto const index{static_cast<int>(result.runs.size())};
			result.runs.emplace_back();
			followRun(p, index);
		}
	}

	// the points of the path which lie along the axis
	void samplePath(std::size_t const Path, std::vector<glm::dvec2> &Samples) const
	{
		for (std::size_t i = 0; i < paths[Path].schematic.size(); ++i)
			if (along[Path][i])
				Samples.push_back(paths[Path].schematic[i]);
	}

	// of each run the points along the axis, by the chainage: the middle offset of them
	void sampleRuns()
	{
		auto &runs{result.runs};
		samples.resize(runs.size());
		level.resize(runs.size(), 0);
		for (std::size_t r = 0; r < runs.size(); ++r)
		{
			for (auto const p : runs[r].paths)
				samplePath(p, samples[r]);
			if (samples[r].empty())
				continue;
			level[r] = 1;
			std::ranges::sort(samples[r], [](glm::dvec2 const &A, glm::dvec2 const &B) { return A.x < B.x; });
			std::vector<double> offsets;
			for (auto const &sample : samples[r])
				offsets.push_back(sample.y);
			std::ranges::nth_element(offsets, offsets.begin() + offsets.size() / 2);
			runs[r].offset = offsets[offsets.size() / 2];
		}
	}

	// above 0 when the run B lies beside the run A on its right, below 0 when on its left; Gaps: between those next to each other
	int votesBeside(std::size_t const A, std::size_t const B, std::vector<double> &Gaps) const
	{
		auto votes{0};
		for (auto const &sample : samples[A])
		{
			auto const found{std::ranges::lower_bound(samples[B], sample.x - kAbreast, std::less{}, [](glm::dvec2 const &Sample) { return Sample.x; })};
			if (found == samples[B].end() || found->x > sample.x + kAbreast || std::abs(sample.y - found->y) <= kSideBySide)
				continue;
			votes += sample.y > found->y ? 1 : -1;
			// of the tracks next to each other
			if (auto const gap{std::abs(sample.y - found->y)}; gap > 3.0 && gap < 8.0)
				Gaps.push_back(gap);
		}
		return votes;
	}

	// which other runs lie beside each run on the right, and the spacing of the tracks
	void findNeighbours()
	{
		auto const size{result.runs.size()};
		below.resize(size);
		std::vector<double> gaps;
		for (std::size_t a = 0; a < size; ++a)
			for (std::size_t b = a + 1; b < size; ++b)
			{
				if (0 == level[a] || 0 == level[b] || samples[a].back().x + kAbreast < samples[b].front().x || samples[b].back().x + kAbreast < samples[a].front().x)
					continue;
				auto const votes{votesBeside(a, b, gaps)};
				if (votes > 0)
					below[a].push_back(b);
				else if (votes < 0)
					below[b].push_back(a);
			}
		if (false == gaps.empty())
		{
			std::ranges::nth_element(gaps, gaps.begin() + gaps.size() / 2);
			result.spacing = std::clamp(gaps[gaps.size() / 2], 3.5, 12.0);
		}
	}

	// the runs below the one given pushed apart from it; whether any has moved
	bool pushBelow(std::size_t const Run)
	{
		auto changed{false};
		for (auto const other : below[Run])
			if (pushApart(result.runs[Run], result.runs[other]))
				changed = true;
		return changed;
	}

	// the rows: by the offsets, then pushed apart away from the axis where a track lies beside another on the same row or beyond
	void placeRuns()
	{
		auto &runs{result.runs};
		for (auto &run : runs)
			run.row = static_cast<int>(std::lround(run.offset / result.spacing));
		for (std::size_t pass = 0; pass < runs.size() + 1; ++pass)
		{
			auto changed{false};
			for (std::size_t a = 0; a < runs.size(); ++a)
				changed = pushBelow(a) || changed;
			if (false == changed)
				break;
		}
	}

	// the main track through the station on the middle row
	void centreMain()
	{
		if (station.main.empty())
			return;
		for (std::size_t p = 0; p < count; ++p)
			if (onLevelRun(p) && paths[p].track == station.main.front())
			{
				auto const shift{result.runs[runOf[p]].row};
				for (auto &run : result.runs)
					run.row -= shift;
				return;
			}
	}

	// a group of tracks far aside, as a yard, closer: no more than one row left empty before it
	void closeGaps()
	{
		auto &runs{result.runs};
		std::vector<int> used;
		for (std::size_t r = 0; r < runs.size(); ++r)
			if (level[r])
				used.push_back(runs[r].row);
		used.push_back(0);
		std::ranges::sort(used);
		used.erase(std::ranges::unique(used).begin(), used.end());
		std::map<int, int> closer{{0, 0}};
		auto const middle{static_cast<std::size_t>(std::ranges::find(used, 0) - used.begin())};
		for (auto i{middle + 1}; i < used.size(); ++i)
			closer[used[i]] = closer[used[i - 1]] + std::min(used[i] - used[i - 1], 2);
		for (auto i{middle}; i > 0; --i)
			closer[used[i - 1]] = closer[used[i]] - std::min(used[i] - used[i - 1], 2);
		for (std::size_t r = 0; r < runs.size(); ++r)
			if (level[r])
				runs[r].row = closer[runs[r].row];
	}

	// the breakpoints at the ends of the switches, the stretches between them shortened
	void findWarp()
	{
		std::vector<double> stops;
		for (std::size_t p = 0; p < count; ++p)
			if (false == paths[p].approach && false == plain(p) && false == paths[p].schematic.empty())
			{
				stops.push_back(paths[p].schematic.front().x);
				stops.push_back(paths[p].schematic.back().x);
			}
		if (stops.empty())
			stops = {station.from, station.to};
		std::ranges::sort(stops);
		for (auto const stop : stops)
			if (result.warp.empty())
				result.warp.emplace_back(stop, stop);
			else if (stop - result.warp.back().x > 1.0)
				result.warp.emplace_back(stop, result.warp.back().y + shortened(stop - result.warp.back().x));
	}

	// the row of the first path with one there met at the end of the path
	int joinedRow(std::size_t const Path, bool const Atend) const
	{
		for (auto const &[other, otherend] : met[Path][Atend])
			if (auto const value{otherend ? rows[other].back() : rows[other].front()}; value != kNoRow)
				return value;
		return kNoRow;
	}

	// the rows of the points of the switch by those of the tracks it joins; whether they changed
	bool settleSwitch(std::size_t const Path)
	{
		auto &row{rows[Path]};
		auto const straight{std::ranges::all_of(along[Path], [](char const Along) { return Along != 0; })};
		auto const first{along[Path].front() ? joinedRow(Path, false) : kNoRow};
		auto const last{along[Path].back() ? joinedRow(Path, true) : kNoRow};
		std::vector wanted(row.size(), kNoRow);
		if (straight && first != kNoRow && (last == kNoRow || last == first))
			std::ranges::fill(wanted, first);
		else if (straight && last != kNoRow && first == kNoRow)
			std::ranges::fill(wanted, last);
		else
		{
			wanted.front() = first;
			wanted.back() = last;
		}
		if (wanted == row)
			return false;
		row = std::move(wanted);
		return true;
	}

	// the row of each point: the row of its track where it runs along it; a switch going straight on takes the row of the track it
	// joins, its curved path keeps it at its ends only
	void findRows()
	{
		for (std::size_t p = 0; p < count; ++p)
		{
			rows[p].assign(paths[p].schematic.size(), kNoRow);
			if (false == onLevelRun(p))
				continue;
			for (std::size_t i = 0; i < rows[p].size(); ++i)
				if (along[p][i])
					rows[p][i] = result.runs[runOf[p]].row;
		}
		for (int pass = 0; pass < 32; ++pass)
		{
			auto changed{false};
			for (std::size_t p = 0; p < count; ++p)
				if (false == plain(p) && usable(p) && settleSwitch(p))
					changed = true;
			if (false == changed)
				break;
		}
	}

	// the way along the path from its end, the chord of its first metres
	glm::dvec2 leaving(std::size_t const Path, bool const Atend) const
	{
		auto const &points{paths[Path].points};
		auto const reach{std::min<std::size_t>(5, points.size() - 1)};
		auto const way{Atend ? points[points.size() - 1 - reach] - points.back() : points[reach] - points.front()};
		return glm::normalize(glm::dvec2{way.x, way.z} + glm::dvec2{1e-12, 0.0});
	}

	// the path not seen yet going on the straightest from the end of the path, the count of the paths for none; Entered: by its end
	std::size_t straightestOn(std::size_t const Path, bool const Atend, std::unordered_set<std::size_t> const &Seen, bool &Entered) const
	{
		auto const away{-leaving(Path, Atend)};
		auto best{0.0};
		auto next{count};
		for (auto const &[other, otherend] : met[Path][Atend])
		{
			if (Seen.contains(other))
				continue;
			if (auto const straightness{glm::dot(leaving(other, otherend), away)}; straightness > best)
			{
				best = straightness;
				next = other;
				Entered = otherend;
			}
		}
		return next;
	}

	// the first point on a row along the path from the end it is entered by, within the search
	bool firstOnRow(std::size_t const Path, bool const Entered, double &Walked, OnRow &Found) const
	{
		auto const &row{rows[Path]};
		auto const &schematic{paths[Path].schematic};
		auto const size{row.size()};
		for (std::size_t k = 0; k < size; ++k)
		{
			auto const index{Entered ? size - 1 - k : k};
			if (k > 0)
				Walked += glm::distance(schematic[index], schematic[Entered ? index + 1 : index - 1]);
			if (Walked > kSlantSearch)
				return false;
			if (row[index] != kNoRow)
			{
				Found = {{result.x(schematic[index].x), height(row[index])}, schematic[index].y};
				return true;
			}
		}
		return false;
	}

	// the first point on a row along the tracks on from the end of the path, away from it: at a switch along the path going on the
	// straightest, so a slant over a ladder of switches runs to its far end
	bool outward(std::size_t const From, bool const Atend, OnRow &Found) const
	{
		auto current{From};
		auto exit{Atend};
		auto walked{0.0};
		std::unordered_set<std::size_t> seen{From};
		while (walked <= kSlantSearch)
		{
			auto entered{false};
			auto const next{straightestOn(current, exit, seen, entered)};
			if (next == count)
				return false;
			seen.insert(next);
			if (firstOnRow(next, entered, walked, Found))
				return true;
			current = next;
			exit = false == entered;
		}
		return false;
	}

	// the points of the path from First to Last, off the rows, on a slant between the rows before them and after them
	void slant(std::size_t const Path, std::size_t const First, std::size_t const Last)
	{
		auto const &points{paths[Path].schematic};
		auto &drawn{result.paths[Path]};
		OnRow before{First > 0 ? OnRow{drawn[First - 1], points[First - 1].y} : OnRow{}};
		OnRow after{Last + 1 < points.size() ? OnRow{drawn[Last + 1], points[Last + 1].y} : OnRow{}};
		auto const from{First > 0 || outward(Path, false, before)};
		auto const to{Last + 1 < points.size() || outward(Path, true, after)};
		for (auto k{First}; k <= Last; ++k)
		{
			if (from && to && std::abs(after.drawn.x - before.drawn.x) > 0.5)
			{
				auto const t{std::clamp((drawn[k].x - before.drawn.x) / (after.drawn.x - before.drawn.x), 0.0, 1.0)};
				drawn[k].y = before.drawn.y + (after.drawn.y - before.drawn.y) * t;
			}
			// off a row towards no other, a line out leaving the station aside
			else if (from || to)
			{
				auto const &known{from ? before : after};
				drawn[k].y = known.drawn.y + row_height * rows_off((points[k].y - known.offset) / result.spacing);
			}
		}
	}

	// the stretches of the path off the rows
	void slantStretches(std::size_t const Path)
	{
		auto const &row{rows[Path]};
		auto const size{paths[Path].schematic.size()};
		std::size_t i{0};
		while (i < size)
		{
			if (row[i] != kNoRow)
			{
				++i;
				continue;
			}
			auto end{i};
			while (end + 1 < size && row[end + 1] == kNoRow)
				++end;
			slant(Path, i, end);
			i = end + 1;
		}
	}

	// the points in the plot: on their rows, between them on a straight slant from the last row to the next; far from any row a few
	// rows beyond the outer ones at most
	void drawPaths()
	{
		auto lowest{0};
		auto highest{0};
		for (std::size_t r = 0; r < result.runs.size(); ++r)
			if (level[r])
			{
				lowest = std::min(lowest, result.runs[r].row);
				highest = std::max(highest, result.runs[r].row);
			}
		auto const loose = [this, lowest, highest](double const Offset) { return std::clamp(Offset / result.spacing, lowest - 3.0, highest + 3.0) * row_height; };
		result.paths.resize(count);
		for (std::size_t p = 0; p < count; ++p)
		{
			auto const &points{paths[p].schematic};
			auto const &row{rows[p]};
			for (std::size_t i = 0; i < points.size(); ++i)
				result.paths[p].emplace_back(result.x(points[i].x), row[i] != kNoRow ? height(row[i]) : loose(points[i].y));
			if (usable(p))
				slantStretches(p);
		}
	}

	layout const &station;
	std::vector<path> const &paths;
	std::size_t count;
	drawing result;
	std::vector<std::array<std::vector<std::pair<std::size_t, bool>>, 2>> met; // of each path, at its start and at its end
	std::vector<std::vector<char>> along; // of each point of each path
	std::vector<int> runOf; // of each path, -1 for none
	std::vector<std::vector<glm::dvec2>> samples; // of each run
	std::vector<char> level; // of each run: it has points along the axis
	std::vector<std::vector<std::size_t>> below; // of each run, those beside it on the right
	std::vector<std::vector<int>> rows; // of each point of each path
};

} // namespace

drawing generalize(layout const &Layout)
{
	return Generalizer{Layout}.draw();
}

std::vector<TTrack *> stations(options const &Options)
{
	std::vector<TTrack *> result;
	std::unordered_set<TTrack const *> taken;
	for (auto *track : simulation::Paths.sequence())
	{
		if (track == nullptr || false == rail(*track) || false == node(*track) || taken.contains(track))
			continue;
		auto const found{collect(*track, Options)};
		for (auto const *member : found.switches)
			taken.insert(member);
		result.push_back(track);
	}
	return result;
}

namespace
{

// the parts of the record of a switch which belong to the station and weren't taken yet, into its unit
void takeParts(unit &Entry, std::vector<std::string> const &Names, std::unordered_set<TTrack const *> const &Members, std::unordered_set<TTrack const *> &Taken)
{
	for (auto const &name : Names)
		if (auto *part{simulation::Paths.find(name)}; part != nullptr && Members.contains(part) && Taken.insert(part).second)
			Entry.parts.push_back(part);
}

} // namespace

// the unit a switch of the layout makes with the parts of its record which belong to the station and weren't taken yet
unit unit_of(layout const &Layout, TTrack &Track, std::unordered_set<TTrack const *> const &Members, std::unordered_set<TTrack const *> &Taken)
{
	unit entry;
	if (auto const record{switch_store::named(Track)})
	{
		entry.record = record->name;
		if (record->kind != "switch")
			takeParts(entry, record->parts, Members, Taken);
	}
	if (Taken.insert(&Track).second)
		entry.parts.push_back(&Track);
	entry.chainage = std::numeric_limits<double>::max();
	for (auto const *part : entry.parts)
		entry.chainage = std::min(entry.chainage, project(Layout, end_of(*part, 0, false)).x);
	return entry;
}

std::vector<unit> numbering(layout const &Layout, bool const Reversed)
{
	std::unordered_set<TTrack const *> members;
	for (auto const &entry : Layout.paths)
		if (false == entry.approach)
			members.insert(entry.track);
	std::unordered_set<TTrack const *> taken;
	std::vector<unit> result;
	for (auto *track : Layout.switches)
	{
		if (track->eType == tt_Table || taken.contains(track))
			continue;
		result.push_back(unit_of(Layout, *track, members, taken));
	}
	std::ranges::stable_sort(result, [Reversed](unit const &A, unit const &B) { return Reversed ? A.chainage > B.chainage : A.chainage < B.chainage; });
	return result;
}

std::string prefix(std::string const &Code)
{
	std::string result;
	for (auto const c : Code)
		result += static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
	return result + '_';
}

std::string switch_name(std::string const &Code, int const Number, std::size_t const Part, std::size_t const Parts)
{
	auto result{std::format("{}{}", prefix(Code), Number)};
	if (Parts > 1)
		result += static_cast<char>('a' + std::min<std::size_t>(Part, 25));
	return result;
}

namespace
{

// the link out of an end of a switch as one line from there on, and where each of its tracks ends along it
struct LinkLine
{
	std::vector<glm::dvec3> points;
	std::vector<double> lengths; // of the points from the switch
	std::vector<std::pair<double, TTrack *>> pieces;
};

LinkLine linkLine(std::vector<TTrack *> const &Tracks, glm::dvec3 const &Start)
{
	LinkLine link{{Start}, {0.0}, {}};
	auto &[points, lengths, pieces]{link};
	for (auto *track : Tracks)
	{
		double plan{0.0};
		auto samples{dense_points(*track, 0, plan)};
		if (plan_distance(samples.back(), points.back()) < plan_distance(samples.front(), points.back()))
			std::ranges::reverse(samples);
		for (std::size_t i = 1; i < samples.size(); ++i)
		{
			lengths.push_back(lengths.back() + plan_distance(points.back(), samples[i]));
			points.push_back(samples[i]);
		}
		pieces.emplace_back(lengths.back(), track);
	}
	return link;
}

// the track of the link the joint at the distance is to be cut in, none where two tracks meet: the distance moved there when close to it
TTrack *pieceAt(LinkLine const &Link, double &Distance)
{
	auto previous{0.0};
	for (auto const &[end, piece] : Link.pieces)
	{
		if (std::abs(Distance - previous) <= kSnap || std::abs(Distance - end) <= kSnap)
		{
			Distance = std::abs(Distance - previous) <= kSnap ? previous : end;
			return nullptr;
		}
		if (Distance < end)
			return piece;
		previous = end;
	}
	return nullptr;
}

joint jointAt(LinkLine const &Link, double const Place)
{
	auto const &[points, lengths, pieces]{Link};
	auto distance{std::clamp(Place, 0.0, lengths.back())};
	auto *track{pieceAt(Link, distance)};
	auto const after{std::min<std::size_t>(std::ranges::upper_bound(lengths, distance) - lengths.begin(), lengths.size() - 1)};
	auto const before{after > 0 ? after - 1 : 0};
	auto const span{lengths[after] - lengths[before]};
	return {track, glm::mix(points[before], points[after], span > 1e-9 ? (distance - lengths[before]) / span : 0.0)};
}

// finds the joints of the track circuits along the links out of the switches
class JointFinder
{
  public:
	JointFinder(layout const &Layout, std::vector<unit> const &Units) : station{Layout}
	{
		for (std::size_t index = 0; index < Units.size(); ++index)
			for (auto const *part : Units[index].parts)
				unitOfPart[part] = index;
	}

	std::vector<joint> find()
	{
		for (auto const *from : station.switches)
			for (auto const &[path, atend] : ends_of(*from))
				addLink(*from, path, atend);
		return std::move(result);
	}

  private:
	bool oneUnit(TTrack const *A, TTrack const *B) const
	{
		auto const a{unitOfPart.find(A)};
		auto const b{unitOfPart.find(B)};
		return a != unitOfPart.end() && b != unitOfPart.end() && a->second == b->second;
	}

	// out of the station: to a switch of another one, along a line cut off by the edge of the scenery
	bool leavesStation(chain const &Line) const
	{
		return (Line.reached != nullptr && std::ranges::find(station.switches, Line.reached) == station.switches.end()) ||
		       (Line.ended && false == Line.tracks.empty() && std::ranges::any_of(station.lines, [&Line](std::span<TTrack *const> const Other) { return false == Other.empty() && Other.front() == Line.tracks.front(); }));
	}

	// two switches meeting: the joint lies where they meet, unless they're parts of one
	void addMeeting(TTrack const &From, TTrack const *Reached, glm::dvec3 const &Start)
	{
		if (Reached == nullptr || oneUnit(&From, Reached) || std::ranges::any_of(meets, [&Start](glm::dvec3 const &Meet) { return glm::distance(Meet, Start) < same_point; }))
			return;
		meets.push_back(Start);
		result.emplace_back(nullptr, Start);
	}

	// the distances of the joints along the link
	std::vector<double> placesOn(chain const &Line, LinkLine const &Link) const
	{
		auto const length{Link.lengths.back()};
		auto const own{clearance(*Line.from, Line.path, Line.atend)};
		if (Line.reached == nullptr)
		{
			if (false == Line.ended || length - own >= kSection)
				return {own};
			return {};
		}
		int far_path{0};
		bool far_atend{false};
		if (oneUnit(Line.from, Line.reached) || false == end_at(*Line.reached, Link.points.back(), far_path, far_atend))
			return {};
		auto const theirs{clearance(*Line.reached, far_path, far_atend)};
		if (length - own - theirs >= kSection)
			return {own, length - theirs};
		return {(own + length - theirs) * 0.5};
	}

	// the joints of the link out of the end of the switch
	void addLink(TTrack const &From, int const Path, bool const Atend)
	{
		auto line{follow(From, Path, Atend, std::numeric_limits<double>::max())};
		auto const start{end_of(From, Path, Atend)};
		if (leavesStation(line))
		{
			line.reached = nullptr;
			line.ended = false;
		}
		if (line.reached == nullptr && false == line.ended)
			shorten(line);
		if (line.tracks.empty())
		{
			addMeeting(From, line.reached, start);
			return;
		}
		if (through.contains(line.tracks.front()))
			return;
		through.insert(line.tracks.begin(), line.tracks.end());
		auto const link{linkLine(line.tracks, start)};
		for (auto const place : placesOn(line, link))
			result.push_back(jointAt(link, place));
	}

	// the line up to its first track which ends out of the reach
	static void shorten(chain &Line)
	{
		double length{0.0};
		for (std::size_t index = 0; index < Line.tracks.size(); ++index)
		{
			length += plan_length(*Line.tracks[index], 0);
			if (length > kReach * 2.0)
			{
				Line.tracks.resize(index + 1);
				return;
			}
		}
	}

	layout const &station;
	std::unordered_map<TTrack const *, std::size_t> unitOfPart;
	std::unordered_set<TTrack const *> through; // the tracks of the links done
	std::vector<glm::dvec3> meets; // where two switches meet
	std::vector<joint> result;
};

} // namespace

std::vector<joint> joints(layout const &Layout, std::vector<unit> const &Units, options const &)
{
	return JointFinder{Layout, Units}.find();
}

namespace
{

// the tracks reached from those of the circuit up to the joints; Members: the tracks of the station, Taken: those of the circuits known
void gatherCircuit(circuit &Entry, std::vector<glm::dvec3> const &Joints, std::unordered_set<TTrack const *> const &Members, std::unordered_set<TTrack const *> &Taken)
{
	auto const barrier = [&Joints](glm::dvec3 const &Point) {
		return std::ranges::any_of(Joints, [&Point](glm::dvec3 const &Joint) { return glm::distance(Joint, Point) < 0.05; });
	};
	for (std::size_t i = 0; i < Entry.tracks.size(); ++i)
	{
		auto const &track{*Entry.tracks[i]};
		auto const ends{node(track) ? ends_of(track) : std::vector<std::pair<int, bool>>{{0, false}, {0, true}}};
		for (auto const &[path, atend] : ends)
		{
			if (barrier(end_of(track, path, atend)))
				continue;
			auto *next{neighbour(track, path, atend)};
			if (next != nullptr && Members.contains(next) && Taken.insert(next).second)
				Entry.tracks.push_back(next);
		}
	}
}

// the unit the first of the tracks which belongs to one is a part of, -1 for none
int unitOf(std::span<TTrack *const> const Tracks, std::unordered_map<TTrack const *, std::size_t> const &Units)
{
	for (auto const *track : Tracks)
		if (auto const found{Units.find(track)}; found != Units.end())
			return static_cast<int>(found->second);
	return -1;
}

// the chainage the circuit spans, its length and its mean offset in the schematic
void measureCircuit(circuit &Entry, layout const &Layout)
{
	Entry.from = std::numeric_limits<double>::max();
	Entry.to = std::numeric_limits<double>::lowest();
	double weighted{0.0};
	std::unordered_set<TTrack const *> own(Entry.tracks.begin(), Entry.tracks.end());
	for (auto const &path : Layout.paths)
	{
		if (false == own.contains(path.track))
			continue;
		for (std::size_t i = 1; i < path.schematic.size(); ++i)
		{
			auto const step{glm::distance(path.points[i - 1], path.points[i])};
			weighted += step * (path.schematic[i - 1].y + path.schematic[i].y) * 0.5;
			Entry.length += step;
		}
		for (auto const &point : path.schematic)
		{
			Entry.from = std::min(Entry.from, point.x);
			Entry.to = std::max(Entry.to, point.x);
		}
	}
	Entry.offset = Entry.length > 0.0 ? weighted / Entry.length : 0.0;
}

} // namespace

std::vector<circuit> circuits(layout const &Layout, std::vector<unit> const &Units, std::vector<glm::dvec3> const &Joints)
{
	std::unordered_map<TTrack const *, std::size_t> unit_of;
	for (std::size_t index = 0; index < Units.size(); ++index)
		for (auto const *part : Units[index].parts)
			unit_of[part] = index;
	std::vector<TTrack *> tracks{Layout.switches};
	std::unordered_set<TTrack const *> members(tracks.begin(), tracks.end());
	std::unordered_set<TTrack const *> approach;
	for (auto const &entry : Layout.paths)
	{
		if (members.insert(entry.track).second)
			tracks.push_back(entry.track);
		if (entry.approach)
			approach.insert(entry.track);
	}
	std::unordered_set<TTrack const *> taken;
	std::vector<circuit> result;
	for (auto *seed : tracks)
	{
		if (taken.contains(seed))
			continue;
		taken.insert(seed);
		circuit entry;
		entry.tracks.push_back(seed);
		gatherCircuit(entry, Joints, members, taken);
		entry.unit = unitOf(entry.tracks, unit_of);
		if (entry.unit < 0 && std::ranges::any_of(entry.tracks, [&](TTrack const *Track) { return approach.contains(Track); }))
			continue;
		measureCircuit(entry, Layout);
		result.push_back(std::move(entry));
	}
	return result;
}

namespace
{

// the mean offset of the circuits of the group, by their lengths; Otherwise for those of no length
double meanOffset(std::vector<circuit> const &Circuits, std::vector<std::size_t> const &Group, double const Otherwise)
{
	double weighted{0.0};
	double length{0.0};
	for (auto const index : Group)
	{
		weighted += Circuits[index].offset * Circuits[index].length;
		length += Circuits[index].length;
	}
	return length > 0.0 ? weighted / length : Otherwise;
}

// the circuits of the station tracks which share a number: a station track goes on through the switches along their straighter paths
class TrackGroups
{
  public:
	TrackGroups(std::vector<circuit> const &Circuits, std::unordered_map<TTrack const *, std::size_t> const &Owners, std::vector<std::size_t> const &Plain)
	    : all{Circuits}, owners{Owners}, plain(Plain.begin(), Plain.end()), group(Circuits.size())
	{
		std::iota(group.begin(), group.end(), 0);
	}

	// the circuit all of the group of the circuit are known by
	std::size_t root(std::size_t Index)
	{
		while (group[Index] != Index)
		{
			group[Index] = group[group[Index]];
			Index = group[Index];
		}
		return Index;
	}

	// the circuits the tracks of the circuit go on into joined with it
	void join(std::size_t const Index)
	{
		for (auto const *track : all[Index].tracks)
		{
			if (node(*track))
				continue;
			for (auto const atend : {false, true})
				if (auto const there{beyond(*track, atend, Index)}; plain.contains(there))
					group[root(there)] = root(Index);
		}
	}

  private:
	// the circuit without a switch of its own the track of the circuit Index goes on into from its end, the count of the circuits for none
	std::size_t beyond(TTrack const &Track, bool const Atend, std::size_t const Index) const
	{
		auto const none{all.size()};
		auto point{end_of(Track, 0, Atend)};
		auto const *next{neighbour(Track, 0, Atend)};
		double length{0.0};
		while (next != nullptr && length < kThrough && rail(*next))
		{
			auto const there{owners.find(next)};
			if (there == owners.end() || there->second == Index)
				return none;
			if (all[there->second].unit < 0)
				return there->second;
			int path{0};
			bool end{false};
			if (false == end_at(*next, point, path, end))
				return none;
			if (next->eType == tt_Switch)
			{
				if (end && path != straighter(*next))
					return none;
				path = straighter(*next);
			}
			length += plan_length(*next, path);
			point = end_of(*next, path, false == end);
			auto const *through{next};
			next = neighbour(*through, path, false == end);
		}
		return none;
	}

	std::vector<circuit> const &all;
	std::unordered_map<TTrack const *, std::size_t> const &owners; // the circuit of each track
	std::unordered_set<std::size_t> plain; // the circuits which can be joined
	std::vector<std::size_t> group;
};

using NumberedGroups = std::vector<std::pair<std::vector<std::size_t>, int>>;
using OffsetGroups = std::vector<std::pair<std::vector<std::size_t>, double>>;

// the groups of the circuits given on the right of the axis and on the left of it, with their mean offsets
std::pair<OffsetGroups, OffsetGroups> groupsBeside(TrackGroups &Groups, std::vector<circuit> const &Circuits, std::vector<std::size_t> const &Rest)
{
	OffsetGroups right;
	OffsetGroups left;
	std::map<std::size_t, std::vector<std::size_t>> groups;
	for (auto const index : Rest)
		groups[Groups.root(index)].push_back(index);
	for (auto &[first, members] : groups)
	{
		auto const offset{meanOffset(Circuits, members, Circuits[first].offset)};
		(offset < 0.0 ? right : left).emplace_back(std::move(members), offset);
	}
	return {std::move(right), std::move(left)};
}

// the tracks of one side after those numbered, the nearest first, every other number from the one given on
void numberSide(NumberedGroups &Tracks, OffsetGroups &Side, int const First)
{
	std::ranges::sort(Side, [](auto const &A, auto const &B) { return std::abs(A.second) < std::abs(B.second); });
	auto number{First};
	for (auto &[members, offset] : Side)
	{
		Tracks.emplace_back(std::move(members), number);
		number += 2;
	}
}

// the letter of one of the circuits of a track along it, none for the only one
std::string circuitLetter(std::size_t const Index, std::size_t const Count)
{
	return Count > 1 ? std::string(1, static_cast<char>('a' + std::min<std::size_t>(Index, 25))) : std::string{};
}

} // namespace

std::vector<std::string> track_numbers(layout const &Layout, std::vector<circuit> const &Circuits)
{
	std::unordered_set<TTrack const *> const main(Layout.main.begin(), Layout.main.end());
	std::unordered_set<TTrack const *> const second(Layout.second.begin(), Layout.second.end());
	auto const on = [&](circuit const &Circuit, std::unordered_set<TTrack const *> const &Tracks) { return std::ranges::any_of(Circuit.tracks, [&](TTrack const *Track) { return Tracks.contains(Track); }); };
	std::vector<std::size_t> axis;
	std::vector<std::size_t> other;
	std::vector<std::size_t> rest;
	std::unordered_map<TTrack const *, std::size_t> circuit_of;
	for (std::size_t index = 0; index < Circuits.size(); ++index)
	{
		for (auto const *track : Circuits[index].tracks)
			circuit_of[track] = index;
		if (Circuits[index].unit >= 0)
			continue;
		else if (on(Circuits[index], main))
			axis.push_back(index);
		else if (on(Circuits[index], second))
			other.push_back(index);
		else
			rest.push_back(index);
	}
	// a station track goes on through the switches along their straighter paths: its circuits beyond them share its number
	TrackGroups groups{Circuits, circuit_of, rest};
	for (auto const index : rest)
		groups.join(index);
	auto [right, left]{groupsBeside(groups, Circuits, rest)};
	// track 1 on the right along the chainage: the other main track of a double-track line when it lies to the right of the axis
	auto const swapped{false == other.empty() && meanOffset(Circuits, other, 0.0) < meanOffset(Circuits, axis, 0.0)};
	std::vector<std::pair<std::vector<std::size_t>, int>> tracks{{axis, swapped ? 2 : 1}};
	if (false == other.empty())
		tracks.emplace_back(other, swapped ? 1 : 2);
	// beyond the main tracks the others side by side, the nearest first, the odd numbers to the right, the even ones to the left
	numberSide(tracks, right, 3);
	numberSide(tracks, left, other.empty() ? 2 : 4);
	std::vector<std::string> result(Circuits.size());
	for (auto &[members, number] : tracks)
	{
		std::ranges::sort(members, [&](std::size_t A, std::size_t B) { return Circuits[A].from < Circuits[B].from; });
		for (std::size_t index = 0; index < members.size(); ++index)
			result[members[index]] = std::format("{}{}", number, circuitLetter(index, members.size()));
	}
	return result;
}

std::vector<TTrack *> switches_of(TTrack &Switch, options const &Options)
{
	return collect(Switch, Options).switches;
}

namespace
{

// the point the distance in from the end of the plain track, and the way to the end there
std::pair<glm::dvec3, glm::dvec3> in_from(TTrack const &Track, bool const Atend, double const Distance)
{
	double length{0.0};
	auto points{dense_points(Track, 0, length)};
	if (Atend)
		std::ranges::reverse(points);
	double along{0.0};
	for (std::size_t i = 1; i < points.size(); ++i)
	{
		auto const step{plan_distance(points[i - 1], points[i])};
		if (along + step >= Distance || i + 1 == points.size())
		{
			auto const t{step > 1e-9 ? std::clamp((Distance - along) / step, 0.0, 1.0) : 0.0};
			return {glm::mix(points[i - 1], points[i], t), points[i - 1] - points[i]};
		}
		along += step;
	}
	return {points.front(), glm::dvec3{0.0, 0.0, 1.0}};
}

// the point the distance in from the end of the track, on into the tracks before it while they're shorter, short of a switch: the
// track, the end of it the trains running out reach, the point and the way to that end
std::tuple<TTrack *, bool, glm::dvec3, glm::dvec3> back_from(TTrack *Track, bool Atend, double Distance)
{
	std::unordered_set<TTrack const *> seen{Track};
	// plan_length() only reads the track: worked out again in the body rather than kept in a floating-point loop counter
	while (false == (Distance < plan_length(*Track, 0) - 1.0))
	{
		auto const length{plan_length(*Track, 0)};
		auto const inner{end_of(*Track, 0, false == Atend)};
		auto *before{neighbour(*Track, 0, false == Atend)};
		int path{0};
		bool atend{false};
		if (before == nullptr || node(*before) || false == rail(*before) || false == seen.insert(before).second || false == end_at(*before, inner, path, atend))
		{
			Distance = std::min(Distance, length * 0.5);
			break;
		}
		Distance -= length;
		Track = before;
		Atend = atend;
	}
	auto const [at, way] = in_from(*Track, Atend, Distance);
	return {Track, Atend, at, way};
}

// where a signal on the side of the track at the point stands, in the plan; Way: of the path there
glm::dvec2 side_spot(glm::dvec3 const &Point, glm::dvec3 const &Way, int const Side)
{
	glm::dvec2 const way{glm::normalize(glm::dvec2{Way.x, Way.z} + glm::dvec2{1e-12, 0.0})};
	return glm::dvec2{Point.x, Point.z} + glm::dvec2{-way.y, way.x} * (Side * kSignalSide);
}

// how far a signal on the side of the track at the point keeps from the other tracks, none where another signal stands already
double side_gap(layout const &Layout, glm::dvec3 const &Point, glm::dvec3 const &Way, int const Side, std::vector<glm::dvec2> const &Taken)
{
	auto const spot{side_spot(Point, Way, Side)};
	if (std::ranges::any_of(Taken, [&](glm::dvec2 const &Other) { return glm::distance(Other, spot) < kSignalApart; }))
		return 0.0;
	glm::dvec3 const at{spot.x, Point.y, spot.y};
	auto gap{std::numeric_limits<double>::max()};
	for (auto const &path : Layout.paths)
		if (plan_gap(Point, path.points) > 1.0)
			gap = std::min(gap, plan_gap(at, path.points));
	return gap;
}

// on the right of the trains, unless another track runs too close by there or another signal stands there, and less so on the left;
// the spot taken
int side_for(layout const &Layout, glm::dvec3 const &Point, glm::dvec3 const &Way, int const Facing, std::vector<glm::dvec2> &Taken)
{
	auto const right{side_gap(Layout, Point, Way, Facing, Taken)};
	auto side{Facing};
	if (right < kSignalClear)
	{
		auto const left{side_gap(Layout, Point, Way, -Facing, Taken)};
		if (left >= kSignalClear || left > right)
			side = -Facing;
	}
	Taken.push_back(side_spot(Point, Way, side));
	return side;
}

// the ends of the tracks out of the set, Free where no track goes on
struct track_end
{
	TTrack *track{nullptr};
	bool atend{false};
	glm::dvec3 point{0.0};
	bool free{false};
};

std::vector<track_end> ends_out(std::vector<TTrack *> const &Tracks)
{
	std::unordered_set<TTrack const *> const own(Tracks.begin(), Tracks.end());
	std::vector<track_end> result;
	for (auto *track : Tracks)
	{
		if (node(*track))
			continue;
		for (auto const atend : {false, true})
		{
			auto const *next{neighbour(*track, 0, atend)};
			if (next != nullptr && rail(*next) && own.contains(next))
				continue;
			result.emplace_back(track, atend, end_of(*track, 0, atend), next == nullptr || false == rail(*next));
		}
	}
	return result;
}

char next_letter(char Letter, int const Step)
{
	do
		Letter = static_cast<char>(Letter + Step);
	while (Letter == 'I' || Letter == 'Q');
	return Letter;
}

// an entry signal found on a line out of the station
struct EntrySignal
{
	signal placed;
	double offset{0.0};
	bool start{false};
};

// the end of the first track of the line out of the station by the track before it
bool jointEnd(layout const &Layout, std::vector<TTrack *> const &Line, std::vector<TTrack *>::const_iterator const Outside)
{
	auto const start{end_of(**Outside, 0, false)};
	if (Outside != Line.begin())
	{
		int path{0};
		bool end{false};
		return false == end_at(**std::prev(Outside), start, path, end);
	}
	auto const atStart = [&start](segment_data const &Path) { return glm::distance(Path.points[segment_data::point::start], start) < same_point || glm::distance(Path.points[segment_data::point::end], start) < same_point; };
	return std::ranges::none_of(Layout.switches, [&atStart](TTrack const *Switch) { return std::ranges::any_of(Switch->m_paths, atStart); });
}

char letterAfter(char Letter, char const Limit, int const Step)
{
	while (Step > 0 ? Letter <= Limit : Letter >= Limit)
		Letter = next_letter(Letter, Step);
	return Letter;
}

// the outer ends of the tracks along the station
struct OuterEnds
{
	track_end low;
	track_end high;
	double low_x{std::numeric_limits<double>::max()};
	double high_x{std::numeric_limits<double>::lowest()};

	void take(track_end const &End, double const X)
	{
		if (X < low_x)
		{
			low_x = X;
			low = End;
		}
		if (X > high_x)
		{
			high_x = X;
			high = End;
		}
	}
};

// places the signals of a station
class SignalPlacer
{
  public:
	explicit SignalPlacer(layout const &Layout) : station{Layout}, middle{(Layout.from + Layout.to) * 0.5} {}

	std::vector<signal> place(std::vector<numbered> const &Tracks, std::function<bool(TTrack const &)> const &Inside)
	{
		for (auto const &line : station.lines)
			placeEntry(line, Inside);
		nameEntries();
		for (auto const &track : Tracks)
			placeAlong(track);
		nameShunting();
		return std::move(result);
	}

  private:
	// the entry signal out along the line from where it leaves the circuits of the station
	void placeEntry(std::vector<TTrack *> const &Line, std::function<bool(TTrack const &)> const &Inside)
	{
		auto const outside{std::ranges::find_if(Line, [&Inside](TTrack const *Track) { return false == Inside(*Track); })};
		if (outside == Line.end() || node(**outside))
			return;
		// out from the joint: along the path when the joint is its start
		EntrySignal found;
		auto const joint{end_of(**outside, 0, jointEnd(station, Line, outside))};
		found.offset = project(station, joint).y;
		found.start = project(station, joint).x < middle;
		if (auto const along{walkOut(*outside, joint, found.placed)}; found.placed.track == nullptr && false == found.placed.run.empty() && along > 30.0)
			placeByEdge(found.placed);
		if (found.placed.track != nullptr)
			entries.push_back(std::move(found));
	}

	// the run of the entry signal out from the joint and the signal at its end, unless the line ends sooner; how far out it goes then
	double walkOut(TTrack *Track, glm::dvec3 const &Joint, signal &Placed)
	{
		double along{0.0};
		auto point{Joint};
		auto *next{Track};
		std::unordered_set<TTrack const *> seen;
		while (next != nullptr && rail(*next) && false == node(*next) && seen.insert(next).second)
		{
			int path{0};
			bool end{false};
			if (false == end_at(*next, point, path, end))
				return along;
			auto const outward{false == end};
			auto const length{plan_length(*next, 0)};
			Placed.run.emplace_back(next, outward);
			if (along + length >= kEntry)
			{
				auto const [at, way] = in_from(*next, end, kEntry - along);
				Placed.track = next;
				Placed.point = at;
				Placed.facing = outward ? -1 : 1;
				Placed.side = side_for(station, at, outward ? -way : way, Placed.facing, taken);
				Placed.travel = way;
				return along;
			}
			along += length;
			point = end_of(*next, 0, outward);
			next = neighbour(*next, 0, outward);
		}
		return along;
	}

	// the line ends sooner, by the edge of the scenery: as far out as it goes
	void placeByEdge(signal &Placed)
	{
		auto const &[last, outward] = Placed.run.back();
		auto const length{plan_length(*last, 0)};
		auto const [at, way] = in_from(*last, outward, std::min(10.0, length * 0.5));
		Placed.track = last;
		Placed.point = at;
		Placed.facing = outward ? -1 : 1;
		Placed.side = side_for(station, at, outward ? way : -way, Placed.facing, taken);
		Placed.travel = -way;
	}

	bool entersAt(bool const Start) const
	{
		return std::ranges::any_of(entries, [Start](EntrySignal const &Entry) { return Entry.start == Start; });
	}

	// the names of the entry signals, then the letters of the exit ones, one for the odd tracks and one for the even ones at each end,
	// clear of the entry ones
	void nameEntries()
	{
		std::ranges::sort(entries, [](EntrySignal const &A, EntrySignal const &B) { return A.offset > B.offset; });
		char from_start{'A'};
		char from_end{'Z'};
		char last_start{'@'};
		char first_end{'['};
		for (auto &found : entries)
		{
			auto &letter{found.start ? from_start : from_end};
			found.placed.kind = signal::role::entry;
			found.placed.name = std::string(1, letter);
			(found.start ? last_start : first_end) = letter;
			letter = next_letter(letter, found.start ? 1 : -1);
			result.push_back(std::move(found.placed));
		}
		oddStart = letterAfter('F', last_start, 1);
		evenStart = next_letter(oddStart, 1);
		oddEnd = letterAfter('R', first_end, -1);
		evenEnd = next_letter(oddEnd, -1);
		starts = entersAt(true);
		ends = entersAt(false);
	}

	// the ends of the longest circuit long enough, for the longest useful length of the track both ways (Ie-4 § 13 ust. 8), else
	// the outer ends of the outermost ones; Stopping: long enough
	OuterEnds endsOf(numbered const &Track, bool &Stopping) const
	{
		OuterEnds longest;
		OuterEnds any;
		double best{0.0};
		for (auto const &circuit : Track.circuits)
		{
			double length{0.0};
			for (auto const *part : circuit)
				length += node(*part) ? 0.0 : plan_length(*part, 0);
			auto const chosen{length >= kStopping && length > best};
			if (chosen)
			{
				best = length;
				longest = OuterEnds{};
			}
			for (auto const &end : ends_out(circuit))
			{
				auto const x{project(station, end.point).x};
				any.take(end, x);
				if (chosen)
					longest.take(end, x);
			}
		}
		Stopping = longest.low.track != nullptr;
		return Stopping ? longest : any;
	}

	// the signals at both ends of the station track
	void placeAlong(numbered const &Track)
	{
		auto const digit{std::find_if(Track.number.rbegin(), Track.number.rend(), [](char const Letter) { return std::isdigit(static_cast<unsigned char>(Letter)) != 0; })};
		auto const odd{digit == Track.number.rend() || (*digit - '0') % 2 == 1};
		auto upper{Track.number};
		std::ranges::transform(upper, upper.begin(), [](char const Letter) { return static_cast<char>(std::toupper(static_cast<unsigned char>(Letter))); });
		auto stopping{false};
		auto const chosen{endsOf(Track, stopping)};
		placeAt(chosen.low, stopping && starts, (odd ? oddStart : evenStart) + upper);
		placeAt(chosen.high, stopping && ends, (odd ? oddEnd : evenEnd) + upper);
	}

	// the signal by the end of a station track: an exit one of the name, else a shunting one
	void placeAt(track_end const &End, bool const Exit, std::string_view const Name)
	{
		if (End.track == nullptr || End.free)
			return;
		signal placed;
		auto const [reached, atend, at, way] = back_from(End.track, End.atend, Exit ? signal_drop : kJoint);
		placed.track = reached;
		placed.point = at;
		placed.facing = atend ? 1 : -1;
		placed.side = side_for(station, at, atend ? way : -way, placed.facing, taken);
		placed.travel = way;
		if (Exit)
		{
			placed.kind = signal::role::exit;
			placed.name = Name;
			result.push_back(std::move(placed));
		}
		else
		{
			placed.kind = signal::role::shunting;
			shunting.push_back(std::move(placed));
		}
	}

	void nameShunting()
	{
		std::ranges::sort(shunting, [this](signal const &A, signal const &B) { return project(station, A.point).x < project(station, B.point).x; });
		for (std::size_t index = 0; index < shunting.size(); ++index)
		{
			shunting[index].name = std::format("Tm{}", index + 1);
			result.push_back(std::move(shunting[index]));
		}
	}

	layout const &station;
	double middle; // the chainage of the middle of the station
	std::vector<glm::dvec2> taken; // the spots of the signals placed
	std::vector<EntrySignal> entries;
	std::vector<signal> shunting;
	std::vector<signal> result;
	char oddStart{'\0'};
	char evenStart{'\0'};
	char oddEnd{'\0'};
	char evenEnd{'\0'};
	bool starts{false}; // lines enter at the start of the chainage
	bool ends{false}; // and at its end
};

} // namespace

std::vector<signal> signals(layout const &Layout, std::vector<numbered> const &Tracks, std::function<bool(TTrack const &)> const &Inside)
{
	return SignalPlacer{Layout}.place(Tracks, Inside);
}

namespace
{

// a line followed from the joint of its station out through its entry signal
class LineTracer
{
  public:
	LineTracer(line &Line, signal const &Entry) : found{Line}, entry{Entry} {}

	// in from the signal to the joint of the station first: its trains run on there beyond it
	void addRun()
	{
		for (auto const &[part, out] : entry.run)
		{
			if (part == entry.track)
				break;
			add(part, out, pointsOut(*part, out));
		}
	}

	// out where the trains it faces come from, as far as the limit from the signal. returns: the distance the signal stands at
	double addOut(double const Limit)
	{
		auto *track{entry.track};
		auto outward{entry.facing < 0};
		auto const origin{addFirst(outward)};
		while (found.length() - origin <= Limit)
		{
			track = next(*track, outward);
			if (track == nullptr)
				break;
			add(track, outward, pointsOut(*track, outward));
		}
		return origin;
	}

  private:
	static std::vector<glm::dvec3> pointsOut(TTrack const &Track, bool const Outward)
	{
		double length{0.0};
		auto points{dense_points(Track, 0, length)};
		if (false == Outward)
			std::ranges::reverse(points);
		return points;
	}

	void add(TTrack *Track, bool const Outward, std::vector<glm::dvec3> Points)
	{
		if (false == found.points.empty())
			Points.erase(Points.begin());
		seen.insert(Track);
		found.tracks.push_back(Track);
		found.outward.push_back(Outward);
		for (auto const &point : Points)
		{
			found.distances.push_back(found.points.empty() ? 0.0 : found.distances.back() + plan_distance(found.points.back(), point));
			found.points.push_back(point);
			found.owners.push_back(found.tracks.size() - 1);
		}
	}

	// the track the signal stands on, from the signal on where nothing leads to it. returns: the distance the signal stands at
	double addFirst(bool const Outward)
	{
		auto points{pointsOut(*entry.track, Outward)};
		auto const nearest{std::ranges::min_element(
		    points, [this](glm::dvec3 const &A, glm::dvec3 const &B) { return plan_distance(A, entry.point) < plan_distance(B, entry.point); })};
		*nearest = entry.point;
		auto at{static_cast<std::size_t>(nearest - points.begin())};
		if (found.points.empty())
		{
			points.erase(points.begin(), nearest);
			at = 0;
		}
		else
			at += found.points.size() - 1;
		add(entry.track, Outward, std::move(points));
		return found.distances[at];
	}

	// the track the line goes on along out of the end of the track, none at a switch, at the end of the tracks or where it comes
	// round to itself. Outward: whether the line runs towards the end of the track, then of the next one
	TTrack *next(TTrack const &Track, bool &Outward)
	{
		auto const end{end_of(Track, 0, Outward)};
		auto *following{neighbour(Track, 0, Outward)};
		if (following == nullptr || false == rail(*following) || seen.contains(following))
			return nullptr;
		if (node(*following))
		{
			found.station = true;
			return nullptr;
		}
		int path{0};
		bool atend{false};
		if (false == end_at(*following, end, path, atend))
			return nullptr;
		Outward = false == atend;
		return following;
	}

	line &found;
	signal const &entry;
	std::unordered_set<TTrack const *> seen;
};

// m, how far off 4.5 m from each other the lines run at most, along their first kilometre
double gapBetween(line const &A, line const &B)
{
	auto const reach{std::min({A.length(), B.length(), 1000.0})};
	auto worst{0.0};
	for (auto const fraction : {0.2, 0.6, 1.0})
	{
		double gap{0.0};
		distance_on(B, point_on(A, reach * fraction).point, gap);
		worst = std::max(worst, std::abs(gap - 4.5));
	}
	return reach < 100.0 ? std::numeric_limits<double>::max() : worst;
}

// the lines which are the tracks of a double-track line find each other: two lines out of the same end 3 to 6.5 m apart all along
// their first kilometre
void pairLines(layout const &Layout, std::vector<signal> const &Signals, std::vector<line> &Lines)
{
	auto const middle{(Layout.from + Layout.to) * 0.5};
	auto const start = [&Layout, middle](line const &Line) { return project(Layout, Line.points.front()).x < middle; };
	// the pairs running side by side the longest first: a siding along a main track for a while is no line
	std::vector<std::tuple<double, double, std::size_t, std::size_t>> pairs;
	for (std::size_t i = 0; i < Lines.size(); ++i)
		for (std::size_t j = i + 1; j < Lines.size(); ++j)
		{
			if (start(Lines[i]) != start(Lines[j]))
				continue;
			if (auto const gap{gapBetween(Lines[i], Lines[j])}; gap <= 2.0)
				pairs.emplace_back(-std::min(Lines[i].length(), Lines[j].length()), gap, i, j);
		}
	std::ranges::sort(pairs);
	std::vector<char> paired(Lines.size(), 0);
	for (auto const &[reach_order, gap, i, partner] : pairs)
	{
		if (paired[i] != 0 || paired[partner] != 0)
			continue;
		paired[partner] = 1;
		paired[i] = paired[partner];
		Lines[i].partner = static_cast<int>(partner);
		Lines[partner].partner = static_cast<int>(i);
		// the trains towards the station on the track on their right; along the chainage the right one is track 1
		auto const &travel{Signals[Lines[i].entry].travel};
		glm::dvec2 const right{-travel.z, travel.x};
		auto const reach{std::min({Lines[i].length(), Lines[partner].length(), 200.0})};
		auto const here{point_on(Lines[i], reach).point};
		auto const there{point_on(Lines[partner], reach).point};
		auto const partner_inbound{glm::dot(glm::dvec2{there.x - here.x, there.z - here.z}, right) > 0.0};
		Lines[i].inbound = false == partner_inbound;
		Lines[partner].inbound = partner_inbound;
		for (auto *found : {&Lines[i], &Lines[partner]})
			found->number = found->inbound == start(*found) ? 1 : 2;
	}
}

} // namespace

std::vector<line> lines_out(layout const &Layout, std::vector<signal> const &Signals, double const Limit)
{
	std::vector<line> result;
	for (std::size_t index = 0; index < Signals.size(); ++index)
	{
		auto const &entry{Signals[index]};
		if (entry.kind != signal::role::entry || entry.track == nullptr || node(*entry.track))
			continue;
		line found;
		found.entry = index;
		LineTracer tracer{found, entry};
		tracer.addRun();
		auto const origin{tracer.addOut(Limit)};
		for (auto &distance : found.distances)
			distance -= origin;
		if (found.length() > 1.0)
			result.push_back(std::move(found));
	}
	pairLines(Layout, Signals, result);
	return result;
}

line run_line(signal const &Entry)
{
	line result;
	for (auto const &[track, outward] : Entry.run)
	{
		double length{0.0};
		auto points{dense_points(*track, 0, length)};
		if (false == outward)
			std::ranges::reverse(points);
		if (false == result.points.empty())
			points.erase(points.begin());
		result.tracks.push_back(track);
		result.outward.push_back(outward);
		for (auto const &point : points)
		{
			result.distances.push_back(result.points.empty() ? 0.0 : result.distances.back() + plan_distance(result.points.back(), point));
			result.points.push_back(point);
			result.owners.push_back(result.tracks.size() - 1);
		}
	}
	return result;
}

on_line point_on(line const &Line, double const Distance)
{
	on_line result;
	if (Line.points.empty())
		return result;
	auto const after{std::ranges::lower_bound(Line.distances, Distance)};
	auto const i{std::clamp<std::size_t>(static_cast<std::size_t>(after - Line.distances.begin()), 1, std::max<std::size_t>(1, Line.points.size() - 1))};
	if (Line.points.size() < 2)
	{
		result.track = Line.tracks[Line.owners.front()];
		result.outward = Line.outward[Line.owners.front()];
		result.point = Line.points.front();
		return result;
	}
	auto const step{Line.distances[i] - Line.distances[i - 1]};
	auto const t{step > 1e-9 ? std::clamp((Distance - Line.distances[i - 1]) / step, 0.0, 1.0) : 0.0};
	result.track = Line.tracks[Line.owners[i]];
	result.outward = Line.outward[Line.owners[i]];
	result.point = glm::mix(Line.points[i - 1], Line.points[i], t);
	if (auto const way{Line.points[i] - Line.points[i - 1]}; glm::length(way) > 1e-9)
		result.way = glm::normalize(way);
	return result;
}

double distance_on(line const &Line, glm::dvec3 const &Point, double &Gap)
{
	Gap = std::numeric_limits<double>::max();
	auto result{0.0};
	glm::dvec2 const point{Point.x, Point.z};
	for (std::size_t i = 1; i < Line.points.size(); ++i)
	{
		glm::dvec2 const a{Line.points[i - 1].x, Line.points[i - 1].z};
		glm::dvec2 const b{Line.points[i].x, Line.points[i].z};
		auto const along{b - a};
		auto const length{glm::length(along)};
		if (length < 1e-9)
			continue;
		auto const t{std::clamp(glm::dot(point - a, along) / (length * length), 0.0, 1.0)};
		if (auto const gap{glm::distance(point, a + along * t)}; gap < Gap)
		{
			Gap = gap;
			result = Line.distances[i - 1] + length * t;
		}
	}
	return result;
}

std::string block_number(double const Km, int const Track, bool const Rising)
{
	auto const hectometres{std::max(Km, 0.0) * 10.0};
	auto number{static_cast<long long>(Rising ? std::ceil(hectometres - 1e-6) : std::floor(hectometres + 1e-6))};
	if ((number % 2 == 1) != (Track % 2 == 1))
		number += Rising ? 1 : -1;
	if (number < 1)
		number = Track % 2 == 1 ? 1 : 2;
	return std::to_string(number);
}

namespace
{

double constexpr kBeside{4.5}; // m, from the axis of a station track to a signal of it, at most
double constexpr kFacing{0.5}; // of the cosine between the way of a signal and the track, at least
double constexpr kLevel{1.5}; // m, the most a road crossing a track lies above or below it at a level crossing
double constexpr kSkew{0.2}; // of the sine between a road and a track, the least a level crossing is taken at
int constexpr kSearch{4096}; // of the steps of the way through the switches within a station track, the most tried

// the points of the path from its end, Length: in the plan
std::vector<glm::dvec3> from_end(TTrack const &Track, int const Path, bool const Atend, double &Length)
{
	auto points{dense_points(Track, Path, Length)};
	if (Atend)
		std::ranges::reverse(points);
	return points;
}

// a path of a track along a station track, run along from its end
struct step
{
	TTrack *track{nullptr};
	int path{0};
	bool atend{false};
};

// the search for the shortest way through the tracks of others on to one of Own not taken yet
struct WaySearch
{
	std::unordered_set<TTrack const *> const &own;
	std::unordered_set<TTrack const *> const &taken;
	double shortest; // the limit, then the length of the best way
	std::vector<step> best{};
	std::vector<step> current{};
	int budget{kSearch};

	void search(TTrack const &From, int const Path, bool const End, double const Length)
	{
		auto const point{end_of(From, Path, End)};
		auto *next{neighbour(From, Path, End)};
		if (--budget < 0 || next == nullptr || false == rail(*next) || Length >= shortest || std::ranges::any_of(current, [next](step const &Step) { return Step.track == next; }))
			return;
		if (own.contains(next))
		{
			int path{0};
			if (bool atend{false}; false == taken.contains(next) && end_at(*next, point, path, atend))
			{
				best = current;
				best.push_back({next, 0, atend});
				shortest = Length;
			}
			return;
		}
		for (int path = 0; path < static_cast<int>(next->m_paths.size()); ++path)
			for (auto const atend : {false, true})
				if (glm::distance(end_of(*next, path, atend), point) < same_point)
				{
					current.push_back({next, path, atend});
					search(*next, path, false == atend, Length + plan_length(*next, path));
					current.pop_back();
				}
	}
};

// the shortest way out of the end of the track through the tracks of others, the switches within a station track, on to one of
// its own not taken yet, no longer than the limit; its last step on that one, empty for none
std::vector<step> way_on(TTrack const &Track, bool const Atend, std::unordered_set<TTrack const *> const &Own, std::unordered_set<TTrack const *> const &Taken, double const Limit)
{
	WaySearch way{Own, Taken, Limit};
	way.search(Track, 0, Atend, 0.0);
	return std::move(way.best);
}

// out of an end of a station track to the switch beyond it or to the end of the tracks
struct beyond
{
	TTrack const *node{nullptr}; // the switch, none at the end of the tracks
	bool open{false}; // neither within reach: the circuit of the track ends by another of plain track
	double out{0.0}; // from the end of the track to the end of the switch, or to the end of the tracks
	std::optional<double> fouling; // from the end of the track out to the fouling point of the switch
	std::vector<glm::dvec3> points; // out from the end of the track, into the switch
	std::vector<double> distances;
};

beyond out_of(TTrack const &Track, bool const Atend)
{
	beyond result;
	auto point{end_of(Track, 0, Atend)};
	result.points.push_back(point);
	result.distances.push_back(0.0);
	auto const *next{neighbour(Track, 0, Atend)};
	std::unordered_set<TTrack const *> seen{&Track};
	while (next != nullptr && rail(*next) && seen.insert(next).second)
	{
		int path{0};
		bool atend{false};
		if (false == end_at(*next, point, path, atend) || result.out > kReach)
			break;
		double length{0.0};
		auto const points{from_end(*next, path, atend, length)};
		for (std::size_t i = 1; i < points.size(); ++i)
		{
			result.distances.push_back(result.distances.back() + plan_distance(result.points.back(), points[i]));
			result.points.push_back(points[i]);
		}
		if (node(*next))
		{
			result.node = next;
			if (auto const at{fouling(*next, path, atend)}; at.has_value())
				result.fouling = result.out - *at;
			return result;
		}
		result.out = result.distances.back();
		point = end_of(*next, 0, false == atend);
		next = neighbour(*next, 0, false == atend);
	}
	result.open = next != nullptr && rail(*next);
	return result;
}

glm::dvec3 point_along(std::vector<glm::dvec3> const &Points, std::vector<double> const &Distances, double const Along)
{
	auto const after{std::min<std::size_t>(std::ranges::upper_bound(Distances, Along) - Distances.begin(), Distances.size() - 1)};
	auto const before{after > 0 ? after - 1 : 0};
	auto const span{Distances[after] - Distances[before]};
	return glm::mix(Points[before], Points[after], span > 1e-9 ? std::clamp((Along - Distances[before]) / span, 0.0, 1.0) : 0.0);
}

// an end of a stretch of a station track between the switches: at a switch within the track or at an end of it, the distances along
// the track
struct bound
{
	TTrack const *node{nullptr}; // the switch, none at the end of the tracks
	bool open{false}; // no switch: the circuit ends by another of plain track
	double joint{0.0}; // the end of the circuit of the stretch, the edge of a level crossing
	std::optional<double> fouling; // of the switch
	double start{0.0}; // of the switch, where the stretch meets it at its start; else the end of the tracks
	bool crossing{false}; // a level crossing
};

// the limit of a stretch at its end, Inward: the way into it along the track. Behind the trains stopped by a signal the joint, or the
// fouling point where it lies within; else the fouling point, the start of the switch or the end of the tracks
limit limit_at(bound const &Bound, double const Inward, bool const Signalled)
{
	limit found;
	found.along = Bound.joint;
	if (Bound.crossing)
		found.what = limit::kind::crossing;
	if (Bound.open || Bound.crossing)
		return found;
	if (Bound.node == nullptr)
	{
		found.what = limit::kind::buffer;
		found.along = Bound.start;
		return found;
	}
	found.name = Bound.node->name();
	if (Bound.fouling.has_value())
	{
		if (false == Signalled || (*Bound.fouling - Bound.joint) * Inward > 0.0)
		{
			found.what = limit::kind::fouling;
			found.along = *Bound.fouling;
		}
	}
	else if (false == Signalled)
	{
		found.what = limit::kind::start;
		found.along = Bound.start;
	}
	return found;
}

// the roads by the station, each as points along its axis with its width
struct road
{
	std::vector<glm::dvec3> points;
	double width{0.0};
	glm::dvec2 low{0.0}; // the corners of the plan around it
	glm::dvec2 high{0.0};
};

std::vector<road> roads_by(layout const &Layout)
{
	std::vector<road> result;
	glm::dvec2 low{std::numeric_limits<double>::max()};
	glm::dvec2 high{std::numeric_limits<double>::lowest()};
	for (auto const &path : Layout.paths)
		for (auto const &point : path.points)
		{
			low = glm::min(low, glm::dvec2{point.x, point.z});
			high = glm::max(high, glm::dvec2{point.x, point.z});
		}
	low -= glm::dvec2{50.0};
	high += glm::dvec2{50.0};
	for (auto const *track : simulation::Paths.sequence())
	{
		if (track == nullptr || (track->iCategoryFlag & 2) == 0 || track->m_editorremoved)
			continue;
		for (auto const &segment : track->m_paths)
		{
			bezier const curve{segment};
			auto const length{curve.plan_length(16)};
			if (false == std::isfinite(length))
				continue;
			auto const count{std::clamp(static_cast<int>(length / 2.0), 2, 64)};
			road entry;
			entry.width = std::max(track->fTrackWidth, track->fTrackWidth2);
			entry.low = glm::dvec2{std::numeric_limits<double>::max()};
			entry.high = glm::dvec2{std::numeric_limits<double>::lowest()};
			for (int i = 0; i <= count; ++i)
			{
				entry.points.push_back(curve.point(static_cast<double>(i) / count));
				entry.low = glm::min(entry.low, glm::dvec2{entry.points.back().x, entry.points.back().z});
				entry.high = glm::max(entry.high, glm::dvec2{entry.points.back().x, entry.points.back().z});
			}
			if (entry.low.x <= high.x && entry.high.x >= low.x && entry.low.y <= high.y && entry.high.y >= low.y)
				result.push_back(std::move(entry));
		}
	}
	return result;
}

double cross(glm::dvec2 const &A, glm::dvec2 const &B)
{
	return A.x * B.y - A.y * B.x;
}

// the corners of the plan around the points
std::pair<glm::dvec2, glm::dvec2> plan_corners(std::vector<glm::dvec3> const &Points)
{
	glm::dvec2 low{std::numeric_limits<double>::max()};
	glm::dvec2 high{std::numeric_limits<double>::lowest()};
	for (auto const &point : Points)
	{
		low = glm::min(low, glm::dvec2{point.x, point.z});
		high = glm::max(high, glm::dvec2{point.x, point.z});
	}
	return {low, high};
}

// the stretches the part K of the road takes of the track, put to Result
void crossings_of_part(std::vector<glm::dvec3> const &Points, std::vector<double> const &Distances, road const &Road, std::size_t const K, std::vector<std::pair<double, double>> &Result)
{
	glm::dvec2 const r0{Road.points[K - 1].x, Road.points[K - 1].z};
	glm::dvec2 const across{glm::dvec2{Road.points[K].x, Road.points[K].z} - r0};
	if (glm::dot(across, across) < 1e-9)
		return;
	for (std::size_t i = 1; i < Points.size(); ++i)
	{
		glm::dvec2 const p0{Points[i - 1].x, Points[i - 1].z};
		glm::dvec2 const along{glm::dvec2{Points[i].x, Points[i].z} - p0};
		auto const determinant{cross(along, across)};
		if (std::abs(determinant) < 1e-9)
			continue;
		auto const u{cross(r0 - p0, across) / determinant};
		auto const t{cross(r0 - p0, along) / determinant};
		if (u < 0.0 || u > 1.0 || t < 0.0 || t > 1.0)
			continue;
		if (std::abs(glm::mix(Road.points[K - 1].y, Road.points[K].y, t) - glm::mix(Points[i - 1].y, Points[i].y, u)) > kLevel)
			continue;
		auto const sine{std::abs(determinant) / (glm::length(along) * glm::length(across))};
		auto const half{Road.width * 0.5 / std::max(sine, kSkew)};
		auto const at{Distances[i - 1] + (Distances[i] - Distances[i - 1]) * u};
		Result.emplace_back(at - half, at + half);
	}
}

// the stretches along the track the roads crossing it on its level take, from the edge to the edge of each, in order
std::vector<std::pair<double, double>> crossings_of(std::vector<glm::dvec3> const &Points, std::vector<double> const &Distances, std::vector<road> const &Roads)
{
	std::vector<std::pair<double, double>> result;
	auto const [low, high]{plan_corners(Points)};
	for (auto const &road : Roads)
	{
		if (road.low.x > high.x || road.high.x < low.x || road.low.y > high.y || road.high.y < low.y)
			continue;
		for (std::size_t k = 1; k < road.points.size(); ++k)
			crossings_of_part(Points, Distances, road, k, result);
	}
	std::ranges::sort(result);
	std::vector<std::pair<double, double>> merged;
	for (auto const &part : result)
		if (false == merged.empty() && part.first <= merged.back().second)
			merged.back().second = std::max(merged.back().second, part.second);
		else
			merged.push_back(part);
	return merged;
}

// a signal by a station track
struct StopPlace
{
	double along{0.0};
	int facing{1};
	std::string name;
};

// the place on a line nearest to a point
struct NearestPlace
{
	double gap{std::numeric_limits<double>::max()};
	double along{0.0};
	glm::dvec2 tangent{0.0, 1.0};
};

// a station track followed from its end at the lower chainage along its tracks, through the switches between them: the stretches
// between the switches and the joints, each between the end of one bound and the start of the next
class TrackWalk
{
  public:
	explicit TrackWalk(numbered const &Track)
	{
		for (std::size_t circuit = 0; circuit < Track.circuits.size(); ++circuit)
			for (auto *part : Track.circuits[circuit])
				if (false == node(*part) && circuitOf.emplace(part, circuit).second)
					own.push_back(part);
	}

	std::vector<TTrack *> const &tracks() const
	{
		return own;
	}

	// from the end of the track on to the other one; Low: out of the end
	void walk(track_end const &First, beyond const &Low)
	{
		std::unordered_set<TTrack const *> const members(own.begin(), own.end());
		addLowEnd(Low);
		enter(*First.track, First.atend);
		while (true)
		{
			auto const way{way_on(*at, false == atEnd, members, taken, kReach)};
			if (way.empty())
				return;
			if (way.size() == 1 && circuitOf[way.front().track] == circuitOf[at])
				enter(*way.front().track, way.front().atend);
			else
				pass(way);
		}
	}

	// out of the end reached
	beyond outOfEnd() const
	{
		return out_of(*at, false == atEnd);
	}

	void addHighEnd(beyond const &High)
	{
		auto const length{distances.back()};
		bound before;
		before.node = High.node;
		before.open = High.open;
		before.joint = length;
		if (High.fouling.has_value())
			before.fouling = length + *High.fouling;
		before.start = length + High.out;
		bounds.emplace_back(before, bound{});
	}

	// the level crossings within the stretches part them
	void partByCrossings(std::vector<road> const &Roads)
	{
		for (auto const &[from, to] : crossings_of(points, distances, Roads))
		{
			auto const middle{(from + to) * 0.5};
			std::size_t index{0};
			while (index + 1 < bounds.size() && false == (middle > bounds[index].second.joint && middle < bounds[index + 1].first.joint))
				++index;
			if (index + 1 >= bounds.size())
				continue;
			bound before;
			before.crossing = true;
			before.joint = from;
			bound after;
			after.crossing = true;
			after.joint = to;
			bounds.emplace(bounds.begin() + index + 1, before, after);
		}
	}

	// the construction length and the points from the switch or the end of the tracks beyond one end to the one beyond the other
	void measure(lengths &Entry, beyond const &Low, beyond const &High) const
	{
		auto const length{distances.back()};
		Entry.construction = length + (Low.open ? 0.0 : Low.out) + (High.open ? 0.0 : High.out) - within;
		for (std::size_t i = Low.points.size(); i-- > 1;)
		{
			Entry.points.push_back(Low.points[i]);
			Entry.distances.push_back(-Low.distances[i]);
		}
		Entry.points.insert(Entry.points.end(), points.begin(), points.end());
		Entry.distances.insert(Entry.distances.end(), distances.begin(), distances.end());
		for (std::size_t i = 1; i < High.points.size(); ++i)
		{
			Entry.points.push_back(High.points[i]);
			Entry.distances.push_back(length + High.distances[i]);
		}
	}

	// the signals by it: nearer to it than to any other track, facing along it
	std::vector<StopPlace> stopsBy(layout const &Layout, std::vector<signal> const &Signals) const
	{
		std::vector<StopPlace> stops;
		for (auto const &signal : Signals)
		{
			auto const place{nearestTo(signal.point)};
			if (place.gap > kBeside || nearerElsewhere(Layout, signal.point, place.gap))
				continue;
			auto const cosine{glm::dot(glm::normalize(glm::dvec2{signal.travel.x, signal.travel.z} + glm::dvec2{1e-12, 0.0}), place.tangent)};
			if (std::abs(cosine) >= kFacing)
				stops.emplace_back(place.along, cosine > 0.0 ? 1 : -1, signal.name);
		}
		return stops;
	}

	// the longest part of the track the trains running one way stand on, from a signal facing them back to the end of its stretch
	// behind them; left alone without one
	void standBySignals(stand &Part, std::vector<StopPlace> const &Stops, bool const Forward) const
	{
		auto const inward{Forward ? 1.0 : -1.0};
		for (std::size_t index = 0; index + 1 < bounds.size(); ++index)
		{
			auto const &before{bounds[index].second};
			auto const &after{bounds[index + 1].first};
			auto const rear{limit_at(Forward ? before : after, inward, true)};
			for (auto const &stop : Stops)
			{
				if (stop.facing != (Forward ? 1 : -1) || stop.along < before.joint || stop.along > after.joint)
					continue;
				auto const length{(stop.along - rear.along) * inward};
				if (length > 0.0 && length > Part.length)
				{
					Part.rear = rear;
					Part.head.what = limit::kind::signal;
					Part.head.name = stop.name;
					Part.head.along = stop.along;
					Part.length = length;
				}
			}
		}
	}

	// the longest of the stretches between the fouling points
	void standBetween(stand &Part, bool const Forward) const
	{
		for (std::size_t index = 0; index + 1 < bounds.size(); ++index)
		{
			auto const lower{limit_at(bounds[index].second, 1.0, false)};
			auto const upper{limit_at(bounds[index + 1].first, -1.0, false)};
			if (auto const between{upper.along - lower.along}; between > Part.length)
			{
				Part.rear = Forward ? lower : upper;
				Part.head = Forward ? upper : lower;
				Part.length = between;
			}
		}
	}

  private:
	void addLowEnd(beyond const &Low)
	{
		bound after;
		after.node = Low.node;
		after.open = Low.open;
		if (Low.fouling.has_value())
			after.fouling = -*Low.fouling;
		after.start = -Low.out;
		bounds.emplace_back(bound{}, after);
	}

	void add(TTrack const &Track, int const Path, bool const Atend)
	{
		double length{0.0};
		auto const along{from_end(Track, Path, Atend, length)};
		for (std::size_t i = points.empty() ? 0 : 1; i < along.size(); ++i)
		{
			distances.push_back(points.empty() ? 0.0 : distances.back() + plan_distance(points.back(), along[i]));
			points.push_back(along[i]);
		}
		paths.emplace_back(&Track, Path);
	}

	// on to the track, run along from its end
	void enter(TTrack const &Track, bool const Atend)
	{
		at = &Track;
		atEnd = Atend;
		taken.insert(at);
		add(Track, 0, Atend);
	}

	// on through the tracks of others, the switches within the station track, to the last one of the way
	void pass(std::vector<step> const &Way)
	{
		bound before;
		bound after;
		before.joint = distances.back();
		for (std::size_t i = 0; i < Way.size(); ++i)
		{
			auto const &step{Way[i]};
			auto const from{distances.back()};
			if (i + 1 == Way.size())
				after.joint = from;
			add(*step.track, step.path, step.atend);
			if (node(*step.track))
				passSwitch(step, from, before, after);
		}
		after.open = before.node == nullptr;
		before.open = after.open;
		bounds.emplace_back(before, after);
		at = Way.back().track;
		atEnd = Way.back().atend;
		taken.insert(at);
	}

	// a switch on the way: Before the first one ends the stretch before, After the last one begins the next; From: the distance of it
	void passSwitch(step const &Step, double const From, bound &Before, bound &After)
	{
		within += distances.back() - From;
		if (Before.node == nullptr)
		{
			Before.node = Step.track;
			Before.start = From;
			if (auto const out{fouling(*Step.track, Step.path, Step.atend)}; out.has_value())
				Before.fouling = From - *out;
		}
		After.node = Step.track;
		After.start = distances.back();
		After.fouling.reset();
		if (auto const out{fouling(*Step.track, Step.path, false == Step.atend)}; out.has_value())
			After.fouling = distances.back() + *out;
	}

	NearestPlace nearestTo(glm::dvec3 const &Point) const
	{
		NearestPlace result;
		glm::dvec2 const point{Point.x, Point.z};
		for (std::size_t i = 1; i < points.size(); ++i)
		{
			glm::dvec2 const a{points[i - 1].x, points[i - 1].z};
			glm::dvec2 const segment{glm::dvec2{points[i].x, points[i].z} - a};
			auto const length2{glm::dot(segment, segment)};
			if (length2 < 1e-12)
				continue;
			auto const t{std::clamp(glm::dot(point - a, segment) / length2, 0.0, 1.0)};
			if (auto const distance{glm::distance(point, a + segment * t)}; distance < result.gap)
			{
				result.gap = distance;
				result.along = distances[i - 1] + (distances[i] - distances[i - 1]) * t;
				result.tangent = segment / std::sqrt(length2);
			}
		}
		return result;
	}

	// another track of the station runs nearer to the point than the gap
	bool nearerElsewhere(layout const &Layout, glm::dvec3 const &Point, double const Gap) const
	{
		return std::ranges::any_of(Layout.paths, [this, &Point, Gap](path const &Path) {
			return std::ranges::none_of(paths, [&Path](auto const &Own) { return Own.first == Path.track && Own.second == Path.index; }) && plan_gap(Point, Path.points) < Gap - 0.01;
		});
	}

	std::vector<TTrack *> own;
	std::unordered_map<TTrack const *, std::size_t> circuitOf;
	std::unordered_set<TTrack const *> taken;
	std::vector<glm::dvec3> points;
	std::vector<double> distances; // of the points
	std::vector<std::pair<TTrack const *, int>> paths; // run along
	std::vector<std::pair<bound, bound>> bounds; // of the stretch before, of the one after
	double within{0.0}; // of the length: of the switches
	TTrack const *at{nullptr}; // the track reached
	bool atEnd{false}; // run along from its end
};

} // namespace

std::vector<lengths> track_lengths(layout const &Layout, std::vector<numbered> const &Tracks, std::vector<signal> const &Signals)
{
	std::vector<lengths> result;
	auto const roads{roads_by(Layout)};
	for (auto const &track : Tracks)
	{
		TrackWalk walk{track};
		auto const ends{ends_out(walk.tracks())};
		if (ends.empty())
			continue;
		auto const first{std::ranges::min_element(ends, [&Layout](track_end const &A, track_end const &B) { return project(Layout, A.point).x < project(Layout, B.point).x; })};
		auto const low{out_of(*first->track, first->atend)};
		walk.walk(*first, low);
		auto const high{walk.outOfEnd()};
		walk.addHighEnd(high);
		walk.partByCrossings(roads);
		lengths entry;
		entry.number = track.number;
		walk.measure(entry, low, high);
		auto const stops{walk.stopsBy(Layout, Signals)};
		// each way the longest: from a signal facing the trains back to the end of its stretch behind them, else of the stretches
		// between the fouling points
		for (int way = 0; way < 2; ++way)
		{
			auto const forward{way == 0};
			auto &part{entry.ways[way]};
			part.length = -1.0;
			walk.standBySignals(part, stops, forward);
			if (part.length < 0.0)
				walk.standBetween(part, forward);
			part.length = std::max(0.0, part.length);
			part.head.point = point_along(entry.points, entry.distances, part.head.along);
			part.rear.point = point_along(entry.points, entry.distances, part.rear.along);
		}
		result.push_back(std::move(entry));
	}
	return result;
}

namespace
{

double constexpr kStraight{5000.0}; // m, a path curved less goes for a straight one
int constexpr kPieces{20000}; // of the tracks passed by the routes of a signal, at most

struct reach
{
	TTrack *track{nullptr};
	int path{0};
	int facing{1};
	double from{0.0}; // m, along the path from its start, where the route comes in
	double length{0.0}; // of the route up to there
	double speed{0.0};
	int warning{-1};
	std::vector<TTrack *> turnouts;
	std::vector<std::pair<TTrack const *, int>> passed;
};

} // namespace

double path_speed(TTrack const &Track, int const Path)
{
	bezier const curve{Track.m_paths[Path]};
	int constexpr count{32};
	int constexpr span{4};
	auto least{std::numeric_limits<double>::max()};
	for (int i = 0; i + 2 * span <= count; ++i)
	{
		auto const a{map_of(curve.point(static_cast<double>(i) / count))};
		auto const b{map_of(curve.point(static_cast<double>(i + span) / count))};
		auto const c{map_of(curve.point(static_cast<double>(i + 2 * span) / count))};
		auto const twice{std::abs((b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x))};
		if (twice > 1e-9)
			least = std::min(least, glm::distance(a, b) * glm::distance(b, c) * glm::distance(c, a) / (2.0 * twice));
	}
	return least > kStraight ? 0.0 : std::sqrt(8.424 * least);
}

namespace
{

// searches the routes of the trains from the posts on
class RouteSearch
{
  public:
	RouteSearch(std::vector<post> const &Posts, double const Limit) : posts{Posts}, furthest{Limit}
	{
		for (std::size_t index = 0; index < posts.size(); ++index)
			if (posts[index].track != nullptr)
				byTrack[posts[index].track].push_back(index);
	}

	std::vector<route> from(std::size_t const Start)
	{
		std::vector<route> result;
		std::vector stack{startAt(posts[Start])};
		auto pieces{0};
		while (false == stack.empty() && pieces < kPieces)
		{
			++pieces;
			auto here{std::move(stack.back())};
			stack.pop_back();
			auto const &line{alongOf(*here.track, here.path)};
			here.passed.emplace_back(here.track, here.path * 2 + (here.facing > 0 ? 1 : 0));
			if (node(*here.track))
				passSwitch(here);
			if (reachesPost(here, postsAhead(here, line, Start), result))
				continue;
			auto const length{here.length + (here.facing > 0 ? line.distances.back() - here.from : here.from)};
			if (length > furthest)
				result.emplace_back(-1, here.warning, furthest, here.speed, here.turnouts, false);
			else if (false == goOn(here, length, stack))
				result.emplace_back(-1, here.warning, length, here.speed, here.turnouts, true);
		}
		return result;
	}

  private:
	struct PathLine
	{
		std::vector<glm::dvec3> points;
		std::vector<double> distances;
	};

	PathLine const &alongOf(TTrack const &Track, int const Path)
	{
		auto &found{paths[{&Track, Path}]};
		if (found.points.empty())
		{
			double length{0.0};
			found.points = points_of(Track, Path, length);
			found.distances.assign(1, 0.0);
			for (std::size_t k = 1; k < found.points.size(); ++k)
				found.distances.push_back(found.distances.back() + plan_distance(found.points[k - 1], found.points[k]));
		}
		return found;
	}

	static double projectOn(PathLine const &Path, glm::dvec3 const &Point, double &Gap)
	{
		auto best{std::numeric_limits<double>::max()};
		double at{0.0};
		for (std::size_t k = 0; k + 1 < Path.points.size(); ++k)
		{
			auto const a{map_of(Path.points[k])};
			auto const ab{map_of(Path.points[k + 1]) - a};
			auto const length2{glm::dot(ab, ab)};
			auto const t{length2 > 1e-12 ? std::clamp(glm::dot(map_of(Point) - a, ab) / length2, 0.0, 1.0) : 0.0};
			if (auto const distance{glm::distance(a + ab * t, map_of(Point))}; distance < best)
			{
				best = distance;
				at = Path.distances[k] + (Path.distances[k + 1] - Path.distances[k]) * t;
			}
		}
		Gap = best;
		return at;
	}

	// the post on the path of its track nearest to it
	reach startAt(post const &Start)
	{
		auto path{0};
		auto nearest{std::numeric_limits<double>::max()};
		double from{0.0};
		for (int candidate = 0; candidate < static_cast<int>(Start.track->m_paths.size()); ++candidate)
		{
			double gap{0.0};
			auto const at{projectOn(alongOf(*Start.track, candidate), Start.point, gap)};
			if (gap < nearest - 1e-3)
			{
				nearest = gap;
				path = candidate;
				from = at;
			}
		}
		return {Start.track, path, Start.facing, from, 0.0, 0.0, -1, {}, {}};
	}

	// the speed the switch allows on the path, and whether the route turns off the straight there
	static void passSwitch(reach &Here)
	{
		auto const &track{*Here.track};
		auto const speed{path_speed(track, Here.path)};
		auto allowed{speed};
		if (auto const set{track.SwitchExtension != nullptr ? std::abs(static_cast<double>(track.SwitchExtension->fVelocity)) : Here.track->VelocityGet()}; speed > 0.0 && set >= 2.0)
			allowed = std::min(speed, set);
		if (allowed > 0.0 && (Here.speed <= 0.0 || allowed < Here.speed))
			Here.speed = allowed;
		if (speed > 0.0 && (track.eType != tt_Switch || Here.path != straighter(track)))
			Here.turnouts.push_back(Here.track);
	}

	// the signals ahead on the path, the nearest first
	std::vector<std::pair<double, std::size_t>> postsAhead(reach const &Here, PathLine const &Line, std::size_t const Start) const
	{
		std::vector<std::pair<double, std::size_t>> ahead;
		auto const found{byTrack.find(Here.track)};
		if (found == byTrack.end())
			return ahead;
		for (auto const index : found->second)
		{
			auto const &other{posts[index]};
			if (index == Start || other.facing != Here.facing || other.kind == signal::role::shunting)
				continue;
			double gap{0.0};
			auto const at{projectOn(Line, other.point, gap)};
			auto const distance{(at - Here.from) * Here.facing};
			if (gap < 4.5 && distance > 0.1)
				ahead.emplace_back(distance, index);
		}
		std::ranges::sort(ahead);
		return ahead;
	}

	// whether the route ends at one of the posts ahead within the limit, a warning disc on the way kept
	bool reachesPost(reach &Here, std::vector<std::pair<double, std::size_t>> const &Ahead, std::vector<route> &Result) const
	{
		for (auto const &[distance, index] : Ahead)
		{
			if (Here.length + distance > furthest)
				return false;
			if (posts[index].kind == signal::role::warning)
			{
				if (Here.warning < 0)
					Here.warning = static_cast<int>(index);
				continue;
			}
			Result.emplace_back(static_cast<int>(index), Here.warning, Here.length + distance, Here.speed, Here.turnouts, false);
			return true;
		}
		return false;
	}

	// the paths going on from the end of the path not passed yet; whether there are any
	bool goOn(reach const &Here, double const Length, std::vector<reach> &Stack)
	{
		auto const atend{Here.facing > 0};
		auto const point{end_of(*Here.track, Here.path, atend)};
		auto *next{neighbour(*Here.track, Here.path, atend)};
		if (next == nullptr || false == rail(*next))
			return false;
		auto went{false};
		for (int other = 0; other < static_cast<int>(next->m_paths.size()); ++other)
			for (auto const end : {false, true})
			{
				if (glm::distance(end_of(*next, other, end), point) >= same_point)
					continue;
				auto const facing{end ? -1 : 1};
				if (std::ranges::find(Here.passed, std::make_pair(static_cast<TTrack const *>(next), other * 2 + (facing > 0 ? 1 : 0))) != Here.passed.end())
					continue;
				auto const &entered{alongOf(*next, other)};
				Stack.emplace_back(next, other, facing, end ? entered.distances.back() : 0.0, Length, Here.speed, Here.warning, Here.turnouts, Here.passed);
				went = true;
			}
		return went;
	}

	std::vector<post> const &posts;
	double furthest; // m, no route longer
	std::map<std::pair<TTrack const *, int>, PathLine> paths;
	std::unordered_map<TTrack const *, std::vector<std::size_t>> byTrack; // the posts
};

} // namespace

std::vector<std::vector<route>> routes(std::vector<post> const &Posts, std::vector<std::size_t> const &From, double const Limit)
{
	std::vector<std::vector<route>> all;
	RouteSearch search{Posts, Limit};
	for (auto const from : From)
		all.push_back(from < Posts.size() && Posts[from].track != nullptr && false == Posts[from].track->m_paths.empty() ? search.from(from) : std::vector<route>{});
	return all;
}

namespace
{
// the path of the track and the dense points of it, with the one nearest to the point
struct nearest_dense
{
	int path{0};
	long at{0};
	std::vector<glm::dvec3> points;
};

nearest_dense nearest_dense_point(TTrack const &Track, glm::dvec3 const &Point)
{
	nearest_dense found;
	auto nearest{std::numeric_limits<double>::max()};
	for (int candidate = 0; candidate < static_cast<int>(Track.m_paths.size()); ++candidate)
	{
		double length{0.0};
		auto dense{dense_points(Track, candidate, length)};
		for (std::size_t k = 0; k < dense.size(); ++k)
			if (auto const gap{plan_distance(dense[k], Point)}; gap < nearest - 1e-6)
			{
				nearest = gap;
				found.path = candidate;
				found.at = static_cast<long>(k);
			}
		if (found.path == candidate)
			found.points = std::move(dense);
	}
	return found;
}

// where approach() has got to on its way along the paths
struct approach_walk
{
	TTrack *track;
	int path;
	int facing;
	long at;
	std::vector<glm::dvec3> points;
	glm::dvec3 last;
	double distance{0.0};
};

// the points of the path from the one reached on, into the result; true once the distance asked for is reached
bool approach_along_path(approach_walk &Walk, double const Distance, std::vector<approach_point> &Result)
{
	auto const count{static_cast<long>(Walk.points.size())};
	auto const step{Walk.facing > 0 ? -1L : 1L};
	for (auto k{Walk.at}; k >= 0 && k < count; k += step)
	{
		Walk.distance += plan_distance(Walk.last, Walk.points[k]);
		Walk.last = Walk.points[k];
		auto const ahead{Walk.points[std::clamp(k + 1, 0L, count - 1)] - Walk.points[std::clamp(k - 1, 0L, count - 1)]};
		glm::dvec3 way{ahead.x * Walk.facing, 0.0, ahead.z * Walk.facing};
		way = glm::length(way) > 1e-9 ? glm::normalize(way) : glm::dvec3{0.0, 0.0, 1.0};
		Result.emplace_back(Walk.track, Walk.path, Walk.facing, Walk.points[k], way, Walk.distance);
		if (Walk.distance >= Distance)
			return true;
	}
	return false;
}

// on to the track beyond the end of the path; false where there is none to go on to
bool approach_next_track(approach_walk &Walk, std::unordered_set<TTrack const *> &Seen)
{
	auto const atend{Walk.facing < 0};
	auto const end{end_of(*Walk.track, Walk.path, atend)};
	auto *before{neighbour(*Walk.track, Walk.path, atend)};
	int entered{0};
	bool from_end{false};
	if (before == nullptr || false == rail(*before) || false == Seen.insert(before).second || false == end_at(*before, end, entered, from_end))
		return false;
	if (before->eType == tt_Switch && false == from_end)
		entered = straighter(*before);
	Walk.track = before;
	Walk.path = entered;
	double length{0.0};
	Walk.points = dense_points(*Walk.track, Walk.path, length);
	Walk.facing = from_end ? 1 : -1;
	Walk.at = from_end ? static_cast<long>(Walk.points.size()) - 2 : 1;
	return true;
}
} // namespace

std::vector<approach_point> approach(TTrack &Track, glm::dvec3 const &Point, int const Facing, double const Distance)
{
	std::vector<approach_point> result;
	if (false == rail(Track))
		return result;
	auto nearest{nearest_dense_point(Track, Point)};
	approach_walk walk{&Track, nearest.path, Facing > 0 ? 1 : -1, nearest.at, std::move(nearest.points), {}, 0.0};
	walk.last = walk.points[walk.at];
	std::unordered_set<TTrack const *> seen{&Track};
	while (true)
	{
		if (approach_along_path(walk, Distance, result))
			return result;
		if (false == approach_next_track(walk, seen))
			return result;
	}
}

} // namespace station
