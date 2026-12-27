/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "vehicle/dynamic/flankzones.h"

#include <algorithm>
#include <limits>

#include "world/Fouling.h"
#include "world/Segment.h"
#include "world/Track.h"
#include "world/worldgeometry.h"

namespace
{

// [m] along each way of a switch from its points its fouling point is looked for: past the frogs of the flattest turnouts
constexpr double traceLength{200.0};
// [m] the zone goes on past the fouling point: a vehicle with an axle there reaches back over it with its end
constexpr double zoneMargin{30.0};
// [m] between the points of the axis of a way
constexpr double sampleStep{1.0};

// the axis of a way of a switch from its points on, over the first way of the switches it runs onto from their points. its points
// are in the plan (world_geometry::plan_point), as the footprints of the vehicles are: the world itself on the plane
struct walked
{
	std::vector<glm::dvec3> points;
	std::vector<double> along;
};

// the points of the segment from the end the way runs onto it at (Forward: from its point 1), Done [m] the way had run before it
void sample(TSegment const &Segment, bool const Forward, double const Done, walked &Way)
{
	auto const length{Segment.GetLength()};
	auto at{Way.points.empty() ? 0.0 : sampleStep};
	while (true)
	{
		auto const distance{std::min(at, length)};
		glm::dvec3 point;
		glm::vec3 rotation;
		Segment.RaPositionGet(Forward ? distance : length - distance, point, rotation);
		Way.points.push_back(world_geometry::plan_point(point));
		Way.along.push_back(Done + distance);
		if (distance >= length || Done + distance >= traceLength)
		{
			return;
		}
		at += sampleStep;
	}
}

// the way a walk takes over a switch it runs onto from the track From at the End (0 its points, 1 the frog end): from the points
// the first one, from the frog end the one joined to that track
int way_onto(TTrack const &Switch, TTrack const *From, int const End)
{
	if (End == 1 && Switch.path_neighbour(1, 1) == From)
	{
		return 1;
	}
	return 0;
}

// a way of a track the zone of a switch goes over: the direction it is walked in, as TTrack::Connected() takes it
struct zone_step
{
	TTrack const *track{nullptr};
	int path{0};
	double direction{1.0};
};

// the ways the walk of a zone goes on to past the step: both of a switch run onto from its points
std::vector<zone_step> next_steps(zone_step const &Step)
{
	auto direction{Step.direction};
	auto const *next{Step.track->Connected(direction > 0.0 ? 1 : -1, direction, Step.track->eType == tt_Switch ? Step.path : -1)};
	if (next == nullptr || next->eType == tt_Cross || (next->iCategoryFlag & 1) == 0)
	{
		return {};
	}
	auto const end{direction > 0.0 ? 0 : 1};
	if (next->eType != tt_Switch)
	{
		return {zone_step{next, 0, direction}};
	}
	if (end == 0)
	{
		return {zone_step{next, 0, direction}, zone_step{next, 1, direction}};
	}
	return {zone_step{next, way_onto(*next, Step.track, end), direction}};
}

double step_length(zone_step const &Step)
{
	auto const *segment{Step.track->path_segment(Step.path)};
	return segment != nullptr ? segment->GetLength() : 0.0;
}

walked walk(TTrack const &Switch, int const Path)
{
	walked result;
	auto const *track{&Switch};
	auto path{Path};
	auto direction{1.0};
	auto done{0.0};
	int guard = 0;
	while (guard < 64 && track != nullptr && done < traceLength)
	{
		auto const *segment{track->path_segment(path)};
		if (segment == nullptr || segment->GetLength() <= 0.0)
		{
			break;
		}
		sample(*segment, direction > 0.0, done, result);
		done += segment->GetLength();
		if (auto const *next{track->Connected(direction > 0.0 ? 1 : -1, direction, track->eType == tt_Switch ? path : -1)};
		    next != nullptr && next->eType != tt_Cross && (next->iCategoryFlag & 1) != 0)
		{
			auto const end{direction > 0.0 ? 0 : 1};
			path = next->eType == tt_Switch ? way_onto(*next, track, end) : 0;
			track = next;
		}
		else
		{
			// the way ends here
			track = nullptr;
		}
		++guard;
	}
	return result;
}

// [m] along the way to the point of it nearest to the given one
double along_to(walked const &Way, glm::dvec3 const &Point)
{
	double distance;
	std::size_t segment;
	auto const foot{fouling::nearest_on(Way.points, Point, distance, segment)};
	if (segment >= Way.along.size())
	{
		return Way.along.empty() ? 0.0 : Way.along.back();
	}
	glm::dvec3 const offset{foot.x - Way.points[segment].x, 0.0, foot.z - Way.points[segment].z};
	return Way.along[segment] + glm::length(offset);
}

// the points of the axis up to the fouling point, and the one past it
void keep_axis(walked const &Way, double const Fouling, std::vector<glm::dvec3> &Axis)
{
	for (std::size_t index = 0; index < Way.points.size() && index < Way.along.size(); ++index)
	{
		Axis.push_back(Way.points[index]);
		if (Way.along[index] >= Fouling)
		{
			return;
		}
	}
}

// [m] along a way of a switch to its fouling point: to the place the two ways foul each other at when one was found, else
// the whole of the way walked
double foulingAlong(walked const &trace, bool const found, glm::dvec3 const &place)
{
	if (found)
	{
		return along_to(trace, place);
	}
	return trace.along.empty() ? 0.0 : trace.along.back();
}

// the tracks of the zone of a way of a switch past the switch, up to the given distance from its points: over both ways of
// a switch of a ladder past this one
void addZoneTracks(TTrack const *track, int const path, double const reach, std::vector<TTrack const *> &tracks)
{
	for (auto const *on : flank::ZoneReach(zone_step{track, path, 1.0}, reach, next_steps, step_length))
	{
		if (on != track)
		{
			tracks.push_back(on);
		}
	}
}

} // namespace

bool flank_zones::built_for(path_table const &Paths)
{
	if (false == m_built)
	{
		return false;
	}
	// the table only grows: the tracks added since the zones were made
	auto const &tracks{Paths.sequence()};
	if (tracks.size() < m_trackcount)
	{
		return false;
	}
	for (auto index = m_trackcount; index < tracks.size(); ++index)
	{
		auto const *track{tracks[index]};
		if (track != nullptr && (track->iCategoryFlag & 1) != 0 && (track->iCategoryFlag & 0x80) == 0)
		{
			return false;
		}
	}
	m_trackcount = tracks.size();
	return true;
}

void flank_zones::build(path_table const &Paths)
{
	m_bytrack.clear();
	m_switches.clear();
	m_trackcount = Paths.sequence().size();
	m_built = true;
	for (auto const *track : Paths.sequence())
	{
		if (track == nullptr || track->eType != tt_Switch || track->SwitchExtension == nullptr || (track->iCategoryFlag & 1) == 0)
		{
			continue;
		}
		std::array<walked, 2> const way{walk(*track, 0), walk(*track, 1)};
		auto &entry{m_switches[track]};
		::fouling::place place;
		auto const found{::fouling::find(way[0].points, way[1].points, ::fouling::kNominal, place)};
		for (int path = 0; path < 2; ++path)
		{
			auto const &trace{way[path]};
			entry.fouling[path] = foulingAlong(trace, found, path == 0 ? place.main : place.branch);
			keep_axis(trace, entry.fouling[path], entry.axes[path]);
			addZoneTracks(track, path, entry.fouling[path] + zoneMargin, entry.tracks[path]);
		}
		// a track on both ways (they meet again) is no zone of either: the vehicles on it are in line
		for (int path = 0; path < 2; ++path)
		{
			std::erase_if(entry.tracks[path], [&entry, path](TTrack const *On) { return std::ranges::find(entry.tracks[1 - path], On) != entry.tracks[1 - path].end(); });
		}
		m_bytrack[track].emplace_back(track, -1);
		for (int path = 0; path < 2; ++path)
		{
			for (auto const *on : entry.tracks[path])
			{
				m_bytrack[on].emplace_back(track, path);
			}
		}
	}
}

std::vector<flank_zones::zone> const *flank_zones::zones_of(TTrack const *Track) const
{
	auto const found{m_bytrack.find(Track)};
	return found != m_bytrack.end() ? &found->second : nullptr;
}

std::vector<TTrack const *> const &flank_zones::tracks_of(TTrack const *Switch, int const Path) const
{
	static std::vector<TTrack const *> const none;
	auto const found{m_switches.find(Switch)};
	if (found == m_switches.end() || Path < 0 || Path > 1)
	{
		return none;
	}
	return found->second.tracks[Path];
}

double flank_zones::fouling(TTrack const *Switch, int const Path) const
{
	auto const found{m_switches.find(Switch)};
	if (found == m_switches.end() || Path < 0 || Path > 1)
	{
		return 0.0;
	}
	return found->second.fouling[Path];
}

double flank_zones::clearance(TTrack const *Switch, int const Path, glm::dvec3 const &Point) const
{
	auto const found{m_switches.find(Switch)};
	if (found == m_switches.end() || Path < 0 || Path > 1 || found->second.axes[Path].empty())
	{
		return std::numeric_limits<double>::max();
	}
	auto const &axis{found->second.axes[Path]};
	if (axis.size() == 1)
	{
		return glm::length(glm::dvec2{Point.x - axis.front().x, Point.z - axis.front().z});
	}
	double distance;
	std::size_t segment;
	::fouling::nearest_on(axis, Point, distance, segment);
	return distance;
}
