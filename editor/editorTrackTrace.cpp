/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "editor/editorTrackTrace.hpp"
#include "world/Fouling.h"
#include "editor/editorGeometry.hpp"
#include "editor/editorTrack.hpp"

#include "world/Track.h"

#include <algorithm>
#include <functional>
#include <limits>

namespace track_trace
{

namespace
{

using geometry::bezier;
using geometry::plan_distance;
using geometry::plan_of;

int const kRailCategory{1};
// m the track is followed past the farthest switch looked at for one whose fouling point lies nearer: it lies that far before the
// end of the switch at most
double const kFoulingReach{200.0};
// m from the axis of the track a fouling point is taken as lying on it
double const kOnAxis{1.0};
// m the tracks of a switch are followed from its start for its fouling point
double const kFoulingTrace{250.0};

// the track a train runs onto from the end of a path at Exit: entering a switch at its start it takes the main track
struct next_track
{
	TTrack *track{nullptr};
	int path{0};
	bool start{true}; // run onto at its start, along its path
};

next_track next_of(TTrack const &Track, glm::dvec3 const &Exit)
{
	next_track next;
	for (auto const &connection : editor_track::connected_points(Track, Exit))
	{
		auto *other{connection.first};
		if (other == &Track || other->m_editorremoved || (other->iCategoryFlag & 15) != kRailCategory)
			continue;
		bool const start{connection.second.kind == editor_track::point_kind::start};
		if (next.track == nullptr || (other == next.track && start && connection.second.path == 0))
		{
			next.track = other;
			next.path = connection.second.path;
			next.start = start;
		}
	}
	return next;
}

// where a walk collects the points of the axis
struct walk_output
{
	std::vector<glm::dvec3> &points;
	std::vector<double> &along;
	std::vector<std::pair<TTrack *, int>> &paths;
	std::vector<double> *cant;
};

// the raise of one rail over the other from the roll of the path at the parameter T, as the gauge of the editor takes it: a roll
// above 0 lowers the left rail of the path, the cars lean to the left of it; turned to the way it's walked
double cant_at(TTrack &Track, int const Path, double const T, bool const Forward)
{
	auto const &rolls{Track.m_paths[Path].rolls};
	auto const roll{static_cast<double>(rolls[0]) + static_cast<double>(rolls[1] - rolls[0]) * T};
	return 1.5 * std::sin(glm::radians(roll)) * (Forward ? 1.0 : -1.0);
}

// the points of a path from the parameter From to its end the walk goes, Length grows by the distance covered
void walk_path(TTrack &Track, int const Path, double const From, bool const Forward, walk_output &Out, double &Length)
{
	bezier const curve{Track.m_paths[Path]};
	auto const span{Forward ? 1.0 - From : From};
	auto const count{std::clamp(static_cast<int>(curve.plan_length() * span), 2, 400)};
	for (int k = Out.points.empty() ? 0 : 1; k <= count; ++k)
	{
		auto const t{Forward ? From + span * k / count : From - span * k / count};
		auto const point{curve.point(t)};
		if (false == Out.points.empty())
			Length += plan_distance(Out.points.back(), point);
		Out.points.push_back(point);
		Out.along.push_back(Length);
		Out.paths.emplace_back(&Track, Path);
		if (Out.cant != nullptr)
			Out.cant->push_back(cant_at(Track, Path, t, Forward));
	}
}

// the axis from the parameter From of a path on, the way a train runs, for Limit m: each point with the distance to it and the
// path it lies on. Enter is told of each track run onto, with the distance to the end of it run onto; it stops the walk
// returning false
void walk(TTrack &Track, int const Path, double const From, bool const Forward, double const Limit, std::vector<glm::dvec3> &Points, std::vector<double> &Along, std::vector<std::pair<TTrack *, int>> &Paths,
          std::function<bool(TTrack &, int, bool, double)> const &Enter, std::vector<double> *Cant = nullptr)
{
	walk_output out{Points, Along, Paths, Cant};
	auto *track{&Track};
	auto path{Path};
	auto forward{Forward};
	auto from{From};
	double length{0.0};
	for (int guard = 0; guard < 128 && track != nullptr && length < Limit; ++guard)
	{
		walk_path(*track, path, from, forward, out, length);
		auto const next{next_of(*track, Points.back())};
		if (next.track == nullptr || (Enter && false == Enter(*next.track, next.path, next.start, length)))
			return;
		track = next.track;
		path = next.path;
		forward = next.start;
		from = forward ? 0.0 : 1.0;
	}
}

// the distance along the line to the point of it nearest the point given; Off: of the point from it
double along_on(std::vector<glm::dvec3> const &Line, std::vector<double> const &Along, glm::dvec3 const &Point, double &Off)
{
	Off = std::numeric_limits<double>::max();
	double result{0.0};
	auto const point{plan_of(Point)};
	for (std::size_t i = 1; i < Line.size(); ++i)
	{
		auto const a{plan_of(Line[i - 1])};
		auto const ab{plan_of(Line[i]) - a};
		auto const length2{glm::dot(ab, ab)};
		auto const t{length2 > 1e-12 ? std::clamp(glm::dot(point - a, ab) / length2, 0.0, 1.0) : 0.0};
		auto const off{glm::length(point - (a + ab * t))};
		if (off < Off)
		{
			Off = off;
			result = Along[i - 1] + (Along[i] - Along[i - 1]) * t;
		}
	}
	return result;
}

} // namespace

std::vector<glm::dvec3> trace(TTrack &Track, int const Path, bool const Forward, double const Limit)
{
	std::vector<double> cant;
	return trace(Track, Path, Forward, Limit, cant);
}

std::vector<glm::dvec3> trace(TTrack &Track, int const Path, bool const Forward, double const Limit, std::vector<double> &Cant)
{
	std::vector<glm::dvec3> points;
	std::vector<double> along;
	std::vector<std::pair<TTrack *, int>> paths;
	Cant.clear();
	walk(Track, Path, Forward ? 0.0 : 1.0, Forward, Limit, points, along, paths, {}, &Cant);
	return points;
}

double parameter_of(TTrack const &Track, int const Path, glm::dvec3 const &Point)
{
	bezier const curve{Track.m_paths[Path]};
	auto const distance = [&](double const T) { return plan_distance(curve.point(T), Point); };
	auto best{0.0};
	auto nearest{std::numeric_limits<double>::max()};
	for (int k = 0; k <= 256; ++k)
		if (auto const d{distance(k / 256.0)}; d < nearest)
		{
			nearest = d;
			best = k / 256.0;
		}
	// then closer, between the neighbours of the nearest
	auto low{std::max(0.0, best - 1.0 / 256.0)};
	auto high{std::min(1.0, best + 1.0 / 256.0)};
	for (int i = 0; i < 40; ++i)
	{
		auto const a{low + (high - low) / 3.0};
		auto const b{high - (high - low) / 3.0};
		if (distance(a) < distance(b))
			high = b;
		else
			low = a;
	}
	return (low + high) * 0.5;
}

bool fouling_of(TTrack &Switch, double const Spacing, double const Limit, fouling &Point)
{
	if (Switch.m_paths.size() < 2)
		return false;
	std::vector<double> maincant;
	std::vector<double> branchcant;
	auto const main{trace(Switch, 0, true, Limit, maincant)};
	auto const branch{trace(Switch, 1, true, Limit, branchcant)};
	::fouling::place place;
	if (false == ::fouling::find(main, branch, Spacing, place, maincant, branchcant))
		return false;
	Point.main = place.main;
	Point.branch = place.branch;
	Point.back = place.back;
	Point.spacing = place.spacing;
	return true;
}

glm::dvec3 danger::at(double const Distance, std::pair<TTrack *, int> &Path) const
{
	if (line.empty())
		return glm::dvec3{0.0};
	auto const found{std::ranges::lower_bound(along, Distance)};
	if (found == along.begin())
	{
		Path = paths.front();
		return line.front();
	}
	if (found == along.end())
	{
		Path = paths.back();
		return line.back();
	}
	auto const i{static_cast<std::size_t>(found - along.begin())};
	auto const span{along[i] - along[i - 1]};
	// a segment lies on the track of its farther end: ahead the one after it, behind, where the line runs reversed, the one before
	Path = Distance < 0.0 ? paths[i - 1] : paths[i];
	return glm::mix(line[i - 1], line[i], span > 1e-9 ? (Distance - along[i - 1]) / span : 1.0);
}

namespace
{
// what danger_ahead() holds while it walks the track behind the point and ahead of it
struct danger_scan
{
	danger result;
	TTrack &track;
	int path;
	double spacing;
	std::vector<glm::dvec3> back;
	std::vector<double> backalong;
	std::vector<glm::dvec3> ahead;
	std::vector<double> along;
	std::vector<std::pair<TTrack *, int>> paths;
	double best{std::numeric_limits<double>::max()};
	// on a switch the train runs towards its start, its own fouling point, once the track ahead is known
	bool own;
	// a switch run onto from behind: its fouling point once its path is walked too, it may lie on it
	std::pair<TTrack *, int> pending{nullptr, 0};

	danger_scan(TTrack &Track, int const Path, double const Spacing, bool const Forward)
	    : track(Track), path(Path), spacing(Spacing), own(Track.eType == tt_Switch && Track.m_paths.size() >= 2 && false == Forward)
	{
	}

	// the fouling point of a switch run onto from the end of the path given, on that path, where it lies along the track so far
	void trailing(TTrack &Switch, int const SwitchPath)
	{
		fouling found;
		if (false == fouling_of(Switch, spacing, kFoulingTrace, found))
			return;
		auto const point{SwitchPath == 0 ? found.main : found.branch};
		double off;
		double offback;
		auto const onahead{along_on(ahead, along, point, off)};
		auto const onback{along_on(back, backalong, point, offback)};
		auto const distance{offback < off ? onback : onahead};
		if (std::min(off, offback) > kOnAxis || distance >= best)
			return;
		best = distance;
		result.what = danger::kind::fouling;
		result.track = &Switch;
		result.distance = distance;
		result.point = point;
		result.spacing = found.spacing;
	}

	void settle()
	{
		if (pending.first != nullptr)
			trailing(*pending.first, pending.second);
		pending.first = nullptr;
	}

	// the walk ahead runs onto a track; false stops it
	bool enter(TTrack &Next, int const NextPath, bool const Start, double const At)
	{
		if (std::exchange(own, false))
			trailing(track, path);
		settle();
		if (At > best + kFoulingReach)
			return false;
		if (Next.eType != tt_Switch || Next.m_paths.size() < 2)
			return true;
		if (false == Start)
		{
			pending = {&Next, NextPath};
			return true;
		}
		// run onto at its start: nothing farther is nearer
		if (At < best)
		{
			best = At;
			result.what = danger::kind::start;
			result.track = &Next;
			result.distance = At;
			result.point = ahead.back();
		}
		return false;
	}
};
} // namespace

danger danger_ahead(TTrack &Track, int const Path, glm::dvec3 const &Point, bool const Forward, double const Limit, double const Behind, double const Spacing)
{
	if (Track.m_paths.empty())
		return danger{};
	auto const path{std::clamp(Path, 0, static_cast<int>(Track.m_paths.size()) - 1)};
	auto const from{parameter_of(Track, path, Point)};
	danger_scan scan{Track, path, Spacing, Forward};
	auto &result{scan.result};
	// behind the point: a fouling point there puts it in the fouling zone
	std::vector<std::pair<TTrack *, int>> backpaths;
	walk(Track, path, from, false == Forward, Behind, scan.back, scan.backalong, backpaths, {});
	for (auto i{scan.back.size()}; i-- > 1;)
	{
		result.line.push_back(scan.back[i]);
		result.along.push_back(-scan.backalong[i]);
		result.paths.push_back(backpaths[i]);
	}
	for (auto &step : scan.backalong)
		step = -step;
	walk(Track, path, from, Forward, Limit, scan.ahead, scan.along, scan.paths, [&scan](TTrack &Next, int const NextPath, bool const Start, double const At) { return scan.enter(Next, NextPath, Start, At); });
	if (scan.own)
		scan.trailing(Track, path);
	scan.settle();
	result.line.insert(result.line.end(), scan.ahead.begin(), scan.ahead.end());
	result.along.insert(result.along.end(), scan.along.begin(), scan.along.end());
	result.paths.insert(result.paths.end(), scan.paths.begin(), scan.paths.end());
	return result;
}

} // namespace track_trace
