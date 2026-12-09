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
#include <unordered_map>
#include <vector>

// points along the paths of the tracks of a kind (1 rail, 2 road), every Step metres, with the half of their width
struct track_points
{
	static constexpr double bucket{50.0};
	struct point
	{
		double x;
		double z;
		float half;
	};
	std::unordered_map<std::uint64_t, std::vector<point>> buckets;
	float widest{0.0f};

	static std::uint64_t key(std::int64_t const X, std::int64_t const Z) { return (static_cast<std::uint64_t>(static_cast<std::uint32_t>(X)) << 32) | static_cast<std::uint32_t>(Z); }
	void add(double const X, double const Z, float const Half)
	{
		buckets[key(static_cast<std::int64_t>(std::floor(X / bucket)), static_cast<std::int64_t>(std::floor(Z / bucket)))].emplace_back(X, Z, Half);
		widest = std::max(widest, Half);
	}
	void gather(int const Category, double const Step)
	{
		for (auto *track : simulation::Paths.sequence())
		{
			if (track == nullptr || track->m_editorremoved || track->m_paths.empty() || (track->iCategoryFlag & Category) == 0)
				continue;
			auto const half{0.5f * std::max(track->fTrackWidth, track->fTrackWidth2)};
			for (auto const &path : track->m_paths)
			{
				geometry::bezier const curve{path};
				auto const length{curve.plan_length()};
				auto const steps{std::max(1, static_cast<int>(std::ceil(length / Step)))};
				for (int i = 0; i <= steps; ++i)
				{
					auto const p{curve.point(static_cast<double>(i) / steps)};
					add(p.x, p.z, Category == 1 ? 0.0f : half);
				}
			}
		}
	}
	bool empty() const { return buckets.empty(); }
	// the distance in the plan to the nearest point within Reach, less its half width; Reach+1 if none is that near
	double distance(double const X, double const Z, double const Reach) const
	{
		auto best{Reach + 1.0};
		auto const range{static_cast<int>(std::ceil((Reach + widest) / bucket))};
		auto const bx{static_cast<std::int64_t>(std::floor(X / bucket))};
		auto const bz{static_cast<std::int64_t>(std::floor(Z / bucket))};
		for (auto dx = -range; dx <= range; ++dx)
			for (auto dz = -range; dz <= range; ++dz)
			{
				auto const found{buckets.find(key(bx + dx, bz + dz))};
				if (found == buckets.end())
					continue;
				for (auto const &p : found->second)
					best = std::min(best, std::hypot(p.x - X, p.z - Z) - p.half);
			}
		return best;
	}
};
