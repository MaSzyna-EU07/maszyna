/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

// the paths of the tracks of the scenery as points in buckets, to tell quickly how far a place is from a track or a road: what
// ZIELSKO and TreeGenX sift their trees by

#include "editor/editorGeometry.hpp"
#include "simulation/simulation.h"
#include "world/Track.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <functional>
#include <unordered_map>
#include <unordered_set>
#include <vector>

// points along the paths of the tracks of a kind (1 rail, 2 road), every Step metres, with the half of their width
class track_points
{
  public:
	static constexpr double bucket{50.0};
	static constexpr int blockSide{32}; // buckets along the side of a block: the blocks are what a far search walks over
	struct point
	{
		double x;
		double z;
		float half;
	};

	static std::uint64_t key(std::int64_t const X, std::int64_t const Z) { return (static_cast<std::uint64_t>(static_cast<std::uint32_t>(X)) << 32) | static_cast<std::uint32_t>(Z); }
	static std::int64_t cell(double const Value, double const Size) { return static_cast<std::int64_t>(std::floor(Value / Size)); }
	void add(double const X, double const Z, float const Half)
	{
		auto const bucketKey{key(cell(X, bucket), cell(Z, bucket))};
		auto &points{buckets[bucketKey]};
		if (points.empty())
			blocks[key(cell(X, bucket * blockSide), cell(Z, bucket * blockSide))].push_back(bucketKey);
		points.emplace_back(X, Z, Half);
		widest = std::max(widest, Half);
	}
	// the points along a path, the step apart at most, but for those left out
	void addAlong(segment_data const &Path, double const Step, float const Half, std::function<bool(glm::dvec3 const &)> const &Skip)
	{
		geometry::bezier const curve{Path};
		auto const length{curve.plan_length()};
		auto const steps{std::max(1, static_cast<int>(std::ceil(length / Step)))};
		for (int i = 0; i <= steps; ++i)
		{
			auto const p{curve.point(static_cast<double>(i) / steps)};
			if (false == static_cast<bool>(Skip) || false == Skip(p))
				add(p.x, p.z, Half);
		}
	}
	// Skip: the points left out, none when it isn't given
	void gather(int const Category, double const Step, std::function<bool(glm::dvec3 const &)> const &Skip = {})
	{
		for (auto const *track : simulation::Paths.sequence())
		{
			if (track == nullptr || track->m_editorremoved || track->m_paths.empty() || (track->iCategoryFlag & Category) == 0)
				continue;
			auto const half{0.5f * std::max(track->fTrackWidth, track->fTrackWidth2)};
			for (auto const &path : track->m_paths)
				addAlong(path, Step, Category == 1 ? 0.0f : half, Skip);
		}
	}
	bool empty() const { return buckets.empty(); }
	// the points, by the bucket they are in
	std::unordered_map<std::uint64_t, std::vector<point>> const &all() const { return buckets; }
	// made ready for many questions with a reach up to Reach: the blocks any point can be that near are marked, so a place far
	// from every track is told apart with a single lookup
	void prepare(double const Reach)
	{
		reachable.clear();
		prepared = Reach;
		auto const rings{static_cast<std::int64_t>(std::ceil((Reach + widest) / (bucket * blockSide)))};
		for (auto const &[block, held] : blocks)
		{
			auto const bx{static_cast<std::int64_t>(static_cast<std::int32_t>(block >> 32))};
			auto const bz{static_cast<std::int64_t>(static_cast<std::int32_t>(block & 0xffffffffu))};
			for (auto dx = -rings; dx <= rings; ++dx)
				for (auto dz = -rings; dz <= rings; ++dz)
					reachable.insert(key(bx + dx, bz + dz));
		}
	}
	// the distance in the plan to the nearest point within Reach, less its half width; Reach+1 if none is that near.
	// The blocks are searched in rings round the point and the search ends with the ring past which nothing can be nearer, so a
	// point far from every track costs a ring or two of lookups, not a lookup for each bucket within the reach
	double distance(double const X, double const Z, double const Reach) const
	{
		auto best{Reach + 1.0};
		auto const side{bucket * blockSide};
		auto const bx{cell(X, side)};
		auto const bz{cell(Z, side)};
		if (prepared >= Reach && false == reachable.contains(key(bx, bz)))
			return best;
		auto const rings{static_cast<std::int64_t>(std::ceil((Reach + widest) / side))};
		for (std::int64_t ring = 0; ring <= rings; ++ring)
		{
			// a block of this ring is at least ring - 1 sides away
			if (best + widest <= static_cast<double>(ring - 1) * side)
				return best;
			ring_nearest(bx, bz, ring, {X, Z}, best);
		}
		return best;
	}

  private:
	std::unordered_map<std::uint64_t, std::vector<point>> buckets;
	// the buckets with points in each block of blockSide x blockSide of them, as their keys
	std::unordered_map<std::uint64_t, std::vector<std::uint64_t>> blocks;
	float widest{0.0f};
	std::unordered_set<std::uint64_t> reachable; // the blocks within the prepared reach of a point
	double prepared{-1.0};
	struct target
	{
		double x;
		double z;
	};
	// the blocks at the Chebyshev distance Ring of (BX, BZ)
	void ring_nearest(std::int64_t const BX, std::int64_t const BZ, std::int64_t const Ring, target const &At, double &Best) const
	{
		for (auto dx = -Ring; dx <= Ring; ++dx)
		{
			auto const edge{dx == -Ring || dx == Ring};
			// the whole column on the two edges, the top and the bottom block in between
			auto const stride{edge || Ring == 0 ? 1 : 2 * Ring};
			for (auto dz = -Ring; dz <= Ring; dz += stride)
				block_nearest(key(BX + dx, BZ + dz), At, Best);
		}
	}
	void block_nearest(std::uint64_t const Block, target const &At, double &Best) const
	{
		auto const found{blocks.find(Block)};
		if (found == blocks.end())
			return;
		for (auto const bucketKey : found->second)
			for (auto const &p : buckets.at(bucketKey))
				Best = std::min(Best, std::hypot(p.x - At.x, p.z - At.z) - p.half);
	}
};
