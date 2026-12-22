/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "vehicle/dynamic/roadzones.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <deque>
#include <limits>
#include <optional>
#include <utility>

#include "world/Segment.h"
#include "world/Track.h"
#include "world/WayCrossing.h"
#include "world/levelgeometry.h"

namespace
{

// [m] between the points of the axis of a way
constexpr double sampleStep{1.0};
// [m] the room of a vehicle on the rails to each side of the axis: half the width of the loading gauge (PN-K-02057 and UIC 505-1,
// 3.15 m, with the swing of a body in a curve)
constexpr double railHalfWidth{1.7};
// [m] of the room of a road vehicle when the track has no width: half of a lane of 3.5 m
constexpr double laneHalfWidth{1.75};
// [m] the zone goes on along the tracks joined to the crossing ones: a vehicle with its axles on them reaches over the crossing
// with its body. the longest rail vehicles are some 27 m over their buffers
constexpr double zoneMargin{30.0};
// [m] the side of a cell of the grid the road tracks are put in, for the search of the tracks near one
constexpr double cellSize{64.0};

bool isRail(TTrack const &track)
{
	return (track.iCategoryFlag & 1) != 0;
}

bool isRoad(TTrack const &track)
{
	return (track.iCategoryFlag & 2) != 0;
}

// a track of the zones: a rail or a road one, not one made on the run at the free end of a track (TTrack::NullCreate())
bool takesPart(TTrack const *track)
{
	return track != nullptr && (track->iCategoryFlag & 0x80) == 0 && (isRail(*track) || isRoad(*track));
}

double halfWidthOf(TTrack const &track)
{
	if (false == isRoad(track))
	{
		return railHalfWidth;
	}
	auto const width{std::max(std::abs(track.fTrackWidth), std::abs(track.fTrackWidth2))};
	return width > 1.0 ? 0.5 * width : laneHalfWidth;
}

// the ways of the track: the two of a switch, the ones of a crossroads, the one of any other
std::vector<TSegment const *> segmentsOf(TTrack const &track)
{
	std::vector<TSegment const *> result;
	if ((track.eType == tt_Switch || track.eType == tt_Cross) && track.SwitchExtension != nullptr)
	{
		for (auto const &segment : track.SwitchExtension->Segments)
		{
			if (segment != nullptr && segment->GetLength() > 0.0)
			{
				result.emplace_back(segment.get());
			}
		}
		return result;
	}
	if (track.Segment != nullptr && track.Segment->GetLength() > 0.0)
	{
		result.emplace_back(track.Segment.get());
	}
	return result;
}

// the axis of the way in the plan of the scenery (world_geometry::plan_point), as world/WayCrossing.h takes it: x and z seen from above,
// y the height. the world itself on the plane; on a curved body the y of the world isn't up
std::vector<glm::dvec3> sample(TSegment const &segment)
{
	std::vector<glm::dvec3> points;
	auto const length{segment.GetLength()};
	auto const steps{std::max(1, static_cast<int>(std::ceil(length / sampleStep)))};
	points.reserve(static_cast<std::size_t>(steps) + 1);
	for (int step = 0; step <= steps; ++step)
	{
		glm::dvec3 point;
		glm::vec3 rotation;
		segment.RaPositionGet(length * step / steps, point, rotation);
		points.emplace_back(world_geometry::plan_point(point));
	}
	return points;
}

// a rectangle in the plan (x, z) of the scenery
struct Box
{
	glm::dvec2 min{0.0};
	glm::dvec2 max{0.0};
	bool Overlaps(Box const &other) const { return min.x <= other.max.x && other.min.x <= max.x && min.y <= other.max.y && other.min.y <= max.y; }
};

// the rectangle the track lies in, widened by Margin [m]: each way of it lies in the ellipse with its ends for the foci and its
// length for the sum of the distances to them, and the rectangle is that of the ellipse
Box boxOf(std::vector<TSegment const *> const &segments, double const margin)
{
	Box box{glm::dvec2{std::numeric_limits<double>::max()}, glm::dvec2{std::numeric_limits<double>::lowest()}};
	for (auto const *segment : segments)
	{
		auto const start{world_geometry::plan_xz(segment->FastGetPoint_0())};
		auto const end{world_geometry::plan_xz(segment->FastGetPoint_1())};
		auto const chord{glm::length(end - start)};
		auto const major{0.5 * std::max(segment->GetLength(), chord)};
		auto const minor{std::sqrt(std::max(0.0, major * major - 0.25 * chord * chord))};
		auto const axis{chord > 1e-6 ? (end - start) / chord : glm::dvec2{1.0, 0.0}};
		glm::dvec2 const extent{std::sqrt(major * major * axis.x * axis.x + minor * minor * axis.y * axis.y), std::sqrt(major * major * axis.y * axis.y + minor * minor * axis.x * axis.x)};
		auto const centre{0.5 * (start + end)};
		box.min = glm::min(box.min, centre - extent);
		box.max = glm::max(box.max, centre + extent);
	}
	box.min -= glm::dvec2{margin};
	box.max += glm::dvec2{margin};
	return box;
}

// the cells of the grid the rectangle reaches into
template <typename Visit> void visitCells(Box const &box, Visit const &visit)
{
	auto const cell = [](double const coordinate) { return static_cast<std::int64_t>(std::floor(coordinate / cellSize)); };
	for (auto x{cell(box.min.x)}; x <= cell(box.max.x); ++x)
	{
		for (auto z{cell(box.min.y)}; z <= cell(box.max.y); ++z)
		{
			visit((static_cast<std::uint64_t>(x) << 32) ^ static_cast<std::uint32_t>(z));
		}
	}
}

// the track and those joined to it within zoneMargin of its ends, over every way of a switch
std::vector<TTrack const *> nearTracks(TTrack const &track)
{
	std::vector result{&track};
	std::vector<std::pair<TTrack const *, double>> open{{&track, 0.0}};
	while (false == open.empty() && result.size() < 64)
	{
		auto const [current, reached]{open.back()};
		open.pop_back();
		auto const onwards{current == &track ? 0.0 : reached + current->Length()};
		if (onwards >= zoneMargin)
		{
			continue;
		}
		// both ends of each way, the way after way
		for (int link = 0; link < 2 * current->path_count(); ++link)
		{
			auto const *next{current->path_neighbour(link / 2, link % 2)};
			if (false == takesPart(next) || std::ranges::find(result, next) != result.end())
			{
				continue;
			}
			result.emplace_back(next);
			open.emplace_back(next, onwards);
		}
	}
	return result;
}

// the search of the crossings over the tracks of a scenery
class Finder
{
public:
	// with Junctions the crossings of two roads too, without them those of a road and the rails only
	Finder(std::deque<TTrack *> const &sceneTracks, bool const withJunctions) : tracks{sceneTracks}, junctions{withJunctions} {}

	// the pairs of the tracks found crossing, in the order of the tracks
	std::vector<std::pair<TTrack const *, TTrack const *>> Find()
	{
		prepare();
		std::vector<std::pair<TTrack const *, TTrack const *>> result;
		for (std::size_t index = 0; index < tracks.size(); ++index)
		{
			if (false == takesPart(tracks[index]))
			{
				continue;
			}
			for (auto const other : candidates(index))
			{
				if (crosses(index, other))
				{
					result.emplace_back(tracks[index], tracks[other]);
				}
			}
		}
		return result;
	}

private:
	struct Entry
	{
		std::vector<TSegment const *> segments;
		Box box;
		std::vector<std::vector<glm::dvec3>> points; // of each of its ways, sampled once it is in a pair
	};

	void prepare()
	{
		entries.resize(tracks.size());
		for (std::size_t index = 0; index < tracks.size(); ++index)
		{
			auto const *track{tracks[index]};
			if (false == takesPart(track))
			{
				continue;
			}
			auto &entry{entries[index]};
			entry.segments = segmentsOf(*track);
			entry.box = boxOf(entry.segments, halfWidthOf(*track));
			if (isRoad(*track) && false == entry.segments.empty())
			{
				visitCells(entry.box, [this, index](std::uint64_t const cell) { grid[cell].emplace_back(index); });
			}
		}
	}

	// the road tracks the track may cross, each pair once: a rail track any of them, a road track with the junctions those after it
	// in the order, and itself where it has more ways than one
	std::vector<std::size_t> candidates(std::size_t const index) const
	{
		std::vector<std::size_t> result;
		auto const &entry{entries[index]};
		auto const road{isRoad(*tracks[index])};
		if (entry.segments.empty() || (road && false == junctions))
		{
			return result;
		}
		visitCells(entry.box, [this, index, road, &entry, &result](std::uint64_t const cell) {
			auto const found{grid.find(cell)};
			if (found == grid.end())
			{
				return;
			}
			for (auto const other : found->second)
			{
				if (auto const self{other == index && entry.segments.size() > 1}; (road && other <= index && false == self) || (false == road && other == index))
				{
					continue;
				}
				if (std::ranges::find(result, other) == result.end() && entry.box.Overlaps(entries[other].box))
				{
					result.emplace_back(other);
				}
			}
		});
		std::ranges::sort(result);
		return result;
	}

	std::vector<std::vector<glm::dvec3>> const &pointsOf(std::size_t const index)
	{
		auto &entry{entries[index]};
		if (entry.points.empty())
		{
			for (auto const *segment : entry.segments)
			{
				entry.points.emplace_back(sample(*segment));
			}
		}
		return entry.points;
	}

	bool crosses(std::size_t const index, std::size_t const other)
	{
		auto const &first{*tracks[index]};
		auto const &second{*tracks[other]};
		waycrossing::Rules rules;
		// two roads may go on from each other; a road and the rails never do
		rules.sharedEnds = false == isRail(first) && false == isRail(second);
		auto const firstWidth{halfWidthOf(first)};
		auto const secondWidth{halfWidthOf(second)};
		auto const &firstPoints{pointsOf(index)};
		auto const &secondPoints{pointsOf(other)};
		for (std::size_t way = 0; way < firstPoints.size(); ++way)
		{
			// the ways of one crossroads with each other, each pair once
			for (auto otherWay{index == other ? way + 1 : 0}; otherWay < secondPoints.size(); ++otherWay)
			{
				if (false == waycrossing::FindOverlaps({firstPoints[way], firstWidth}, {secondPoints[otherWay], secondWidth}, rules).empty())
				{
					return true;
				}
			}
		}
		return false;
	}

	std::deque<TTrack *> const &tracks;
	bool junctions{false};
	std::vector<Entry> entries;
	std::unordered_map<std::uint64_t, std::vector<std::size_t>> grid;
};

void addUnique(std::vector<TTrack const *> &list, TTrack const *track)
{
	if (std::ranges::find(list, track) == list.end())
	{
		list.emplace_back(track);
	}
}

// where the road track goes over the rail track: the first overlap of the way of the road with a way of the rails; none for a road
// track of more ways than one
std::optional<LevelCrossing> levelCrossingOf(TTrack const &rail, TTrack const &road)
{
	auto const roadSegments{segmentsOf(road)};
	if (roadSegments.size() != 1)
	{
		return std::nullopt;
	}
	waycrossing::Way const roadWay{sample(*roadSegments.front()), halfWidthOf(road)};
	waycrossing::Rules const rules;
	for (auto const *railSegment : segmentsOf(rail))
	{
		auto const overlaps{waycrossing::FindOverlaps({sample(*railSegment), halfWidthOf(rail)}, roadWay, rules)};
		if (overlaps.empty())
		{
			continue;
		}
		auto const &overlap{overlaps.front()};
		LevelCrossing crossing;
		crossing.road = &road;
		crossing.rail = &rail;
		crossing.railFrom = overlap.fromFirst;
		crossing.railTo = overlap.toFirst;
		crossing.roadFrom = overlap.fromSecond;
		crossing.roadTo = overlap.toSecond;
		// in the world, where the rail vehicles are
		crossing.point = world_geometry::plan_world_point(overlap.point);
		return crossing;
	}
	return std::nullopt;
}

} // namespace

bool RoadZones::BuiltFor(path_table const &paths)
{
	if (false == built)
	{
		return false;
	}
	// the table only grows: the tracks added since the zones were made
	auto const &tracks{paths.sequence()};
	if (tracks.size() < trackCount)
	{
		return false;
	}
	for (auto index{trackCount}; index < tracks.size(); ++index)
	{
		if (takesPart(tracks[index]))
		{
			return false;
		}
	}
	trackCount = tracks.size();
	return true;
}

void RoadZones::Build(path_table const &paths, bool const junctions)
{
	byTrack.clear();
	lookups.clear();
	crossings.clear();
	crossingsByRoad.clear();
	railCrossings = 0;
	roadCrossings = 0;
	trackCount = paths.sequence().size();
	built = true;
	// the crossings of roads only with physics.collisions.road.junctions
	Finder finder{paths.sequence(), junctions};
	for (auto const &[first, second] : finder.Find())
	{
		if (isRail(*first) || isRail(*second))
		{
			++railCrossings;
			auto const &rail{isRail(*first) ? *first : *second};
			auto const &road{isRail(*first) ? *second : *first};
			if (auto const crossing{levelCrossingOf(rail, road)}; crossing.has_value())
			{
				crossingsByRoad[&road].emplace_back(&crossings.emplace_back(*crossing));
			}
		}
		else
		{
			++roadCrossings;
		}
		auto const firstNear{nearTracks(*first)};
		auto const secondNear{nearTracks(*second)};
		for (auto const *track : firstNear)
		{
			auto &list{byTrack[track]};
			std::ranges::for_each(secondNear, [&list](TTrack const *other) { addUnique(list, other); });
		}
		for (auto const *track : secondNear)
		{
			auto &list{byTrack[track]};
			std::ranges::for_each(firstNear, [&list](TTrack const *other) { addUnique(list, other); });
		}
	}
}

std::vector<TTrack const *> const *RoadZones::ZonesOf(TTrack const *track) const
{
	auto const found{byTrack.find(track)};
	return found != byTrack.end() ? &found->second : nullptr;
}

std::vector<LevelCrossing const *> const *RoadZones::CrossingsOf(TTrack const *road) const
{
	auto const found{crossingsByRoad.find(road)};
	return found != crossingsByRoad.end() ? &found->second : nullptr;
}

void RoadZones::MakeRoom(std::size_t const vehicles)
{
	if (lookups.size() < vehicles)
	{
		lookups.resize(vehicles);
	}
}

RoadZones::Zones const &RoadZones::ZonesOfVehicle(std::size_t const place, Tracks const &tracks)
{
	if (lookups.size() <= place)
	{
		lookups.resize(place + 1);
	}
	auto &lookup{lookups[place]};
	if (lookup.tracks == tracks)
	{
		return lookup.zones;
	}
	lookup.tracks = tracks;
	lookup.zones.clear();
	for (std::size_t index = 0; index < tracks.size(); ++index)
	{
		auto const *track{tracks[index]};
		if (auto const before{tracks.begin() + static_cast<std::ptrdiff_t>(index)}; track == nullptr || std::ranges::find(tracks.begin(), before, track) != before)
		{
			continue;
		}
		if (auto const *zones{ZonesOf(track)}; zones != nullptr)
		{
			lookup.zones.emplace_back(zones);
		}
	}
	return lookup.zones;
}
