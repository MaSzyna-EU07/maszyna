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
#include <iterator>
#include <limits>
#include <utility>

#include "world/Segment.h"
#include "world/Track.h"
#include "world/WayCrossing.h"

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

bool is_rail(TTrack const &track)
{
	return (track.iCategoryFlag & 1) != 0;
}

bool is_road(TTrack const &track)
{
	return (track.iCategoryFlag & 2) != 0;
}

// a track of the zones: a rail or a road one, not one made on the run at the free end of a track (TTrack::NullCreate())
bool takes_part(TTrack const *track)
{
	return track != nullptr && (track->iCategoryFlag & 0x80) == 0 && (is_rail(*track) || is_road(*track));
}

double half_width(TTrack const &track)
{
	if (false == is_road(track))
	{
		return railHalfWidth;
	}
	auto const width{std::max(std::abs(track.fTrackWidth), std::abs(track.fTrackWidth2))};
	return width > 1.0 ? 0.5 * width : laneHalfWidth;
}

// the ways of the track: the two of a switch, the ones of a crossroads, the one of any other
std::vector<TSegment const *> segments_of(TTrack const &track)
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
		points.emplace_back(point);
	}
	return points;
}

// a rectangle in the plan (x, z)
struct Box
{
	glm::dvec2 min{0.0};
	glm::dvec2 max{0.0};
	bool overlaps(Box const &other) const { return min.x <= other.max.x && other.min.x <= max.x && min.y <= other.max.y && other.min.y <= max.y; }
};

// the rectangle the track lies in, widened by Margin [m]: each way of it lies in the ellipse with its ends for the foci and its
// length for the sum of the distances to them, and the rectangle is that of the ellipse
Box box_of(std::vector<TSegment const *> const &segments, double const margin)
{
	Box box{glm::dvec2{std::numeric_limits<double>::max()}, glm::dvec2{std::numeric_limits<double>::lowest()}};
	for (auto const *segment : segments)
	{
		glm::dvec2 const start{segment->FastGetPoint_0().x, segment->FastGetPoint_0().z};
		glm::dvec2 const end{segment->FastGetPoint_1().x, segment->FastGetPoint_1().z};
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
template <typename Visit> void visit_cells(Box const &box, Visit const &visit)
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
std::vector<TTrack const *> near_tracks(TTrack const &track)
{
	std::vector<TTrack const *> result{&track};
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
		for (int path = 0; path < current->path_count(); ++path)
		{
			for (int end = 0; end < 2; ++end)
			{
				auto const *next{current->path_neighbour(path, end)};
				if (false == takes_part(next) || std::ranges::find(result, next) != result.end())
				{
					continue;
				}
				result.emplace_back(next);
				open.emplace_back(next, onwards);
			}
		}
	}
	return result;
}

// the search of the crossings over the tracks of a scenery
class Finder
{
public:
	explicit Finder(std::deque<TTrack *> const &sceneTracks) : tracks{sceneTracks} {}

	// the pairs of the tracks found crossing, in the order of the tracks
	std::vector<std::pair<TTrack const *, TTrack const *>> find()
	{
		prepare();
		std::vector<std::pair<TTrack const *, TTrack const *>> result;
		for (std::size_t index = 0; index < tracks.size(); ++index)
		{
			if (false == takes_part(tracks[index]))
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
			if (false == takes_part(track))
			{
				continue;
			}
			auto &entry{entries[index]};
			entry.segments = segments_of(*track);
			entry.box = box_of(entry.segments, half_width(*track));
			if (is_road(*track) && false == entry.segments.empty())
			{
				visit_cells(entry.box, [this, index](std::uint64_t const cell) { grid[cell].emplace_back(index); });
			}
		}
	}

	// the road tracks the track may cross, each pair once: a rail track any of them, a road track those after it in the order,
	// and itself where it has more ways than one
	std::vector<std::size_t> candidates(std::size_t const index) const
	{
		std::vector<std::size_t> result;
		auto const &entry{entries[index]};
		if (entry.segments.empty())
		{
			return result;
		}
		auto const road{is_road(*tracks[index])};
		visit_cells(entry.box, [this, index, road, &entry, &result](std::uint64_t const cell) {
			auto const found{grid.find(cell)};
			if (found == grid.end())
			{
				return;
			}
			for (auto const other : found->second)
			{
				auto const self{other == index && entry.segments.size() > 1};
				if ((road && other <= index && false == self) || (false == road && other == index))
				{
					continue;
				}
				if (std::ranges::find(result, other) == result.end() && entry.box.overlaps(entries[other].box))
				{
					result.emplace_back(other);
				}
			}
		});
		std::ranges::sort(result);
		return result;
	}

	std::vector<std::vector<glm::dvec3>> const &points_of(std::size_t const index)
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
		rules.sharedEnds = false == is_rail(first) && false == is_rail(second);
		auto const firstWidth{half_width(first)};
		auto const secondWidth{half_width(second)};
		auto const &firstPoints{points_of(index)};
		auto const &secondPoints{points_of(other)};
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
	std::vector<Entry> entries;
	std::unordered_map<std::uint64_t, std::vector<std::size_t>> grid;
};

void add_unique(std::vector<TTrack const *> &list, TTrack const *track)
{
	if (std::ranges::find(list, track) == list.end())
	{
		list.emplace_back(track);
	}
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
		if (takes_part(tracks[index]))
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
	railCrossings = 0;
	roadCrossings = 0;
	trackCount = paths.sequence().size();
	built = true;
	Finder finder{paths.sequence()};
	for (auto const &[first, second] : finder.find())
	{
		if (is_rail(*first) || is_rail(*second))
		{
			++railCrossings;
		}
		else if (junctions)
		{
			++roadCrossings;
		}
		else
		{
			// the crossings of roads are left out (physics.collisions.road.junctions no)
			continue;
		}
		auto const firstNear{near_tracks(*first)};
		auto const secondNear{near_tracks(*second)};
		for (auto const *track : firstNear)
		{
			auto &list{byTrack[track]};
			std::ranges::for_each(secondNear, [&list](TTrack const *other) { add_unique(list, other); });
		}
		for (auto const *track : secondNear)
		{
			auto &list{byTrack[track]};
			std::ranges::for_each(firstNear, [&list](TTrack const *other) { add_unique(list, other); });
		}
	}
}

std::vector<TTrack const *> const *RoadZones::ZonesOf(TTrack const *track) const
{
	auto const found{byTrack.find(track)};
	return found != byTrack.end() ? &found->second : nullptr;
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
		auto const before{tracks.begin() + static_cast<std::ptrdiff_t>(index)};
		if (track == nullptr || std::ranges::find(tracks.begin(), before, track) != before)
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
