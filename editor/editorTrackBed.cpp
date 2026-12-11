/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "editor/editorTrackBed.hpp"

#include <algorithm>
#include <cmath>
#include <format>
#include <iterator>
#include <limits>
#include <regex>

namespace
{

double constexpr axisCell{50.0}; // m, the squares the axes of the modifiers are looked up in

std::int64_t cellKey(double const x, double const z, double const cell)
{
	return (static_cast<std::int64_t>(std::floor(x / cell)) << 32) ^ (static_cast<std::int64_t>(std::floor(z / cell)) & 0xffffffff);
}

bool gapBetween(track_bed::SideProfile const &profile, track_bed::Axis const &line, std::size_t const from, std::size_t const to)
{
	if (from == 0 || to >= line.Size() || to - from > 3 || profile.kind[from - 1] != profile.kind[to])
		return false;
	for (auto n = from; n < to; ++n)
		if (profile.edge[n] < line.halfWidth[n] - 1e-6)
			return false;
	return true;
}

// a run of samples of one slope on a side, split every length metres, the pieces next to each other sharing a point
void slopeRun(track_bed::Axis const &line, track_bed::SideProfile const &side, int const index, std::pair<std::size_t, std::size_t> const run, std::string_view const base,
              double const length, std::vector<track_bed::Piece> &out)
{
	auto const fill{side.kind[run.first] > 0};
	auto start{run.first};
	while (start < run.second)
	{
		auto end{start};
		while (end + 1 <= run.second && line.station[end + 1] - line.station[start] <= length + 1e-6)
			++end;
		end = std::max(end, start + 1);
		track_bed::Piece made;
		made.name = std::format("{} {} {} {}", base, fill ? "nasyp" : "przekop", index == 0 ? "L" : "P", track_bed::Span(line, start, end));
		for (auto n = start; n <= end; ++n)
			made.outline.push_back(line.Aside(n, index, side.edge[n]));
		for (auto n = end + 1; n-- > start;)
			made.outline.push_back(line.Aside(n, index, side.outer[n]));
		out.push_back(std::move(made));
		start = end;
	}
}

} // namespace

namespace track_bed
{

glm::dvec2 Axis::Aside(std::size_t const k, int const side, double const offset) const
{
	return points[k] + left[k] * (side == 0 ? offset : -offset);
}

Axis Resampled(std::vector<AxisPoint> const &points, double const step)
{
	Axis result;
	if (points.size() < 2)
		return result; // no segment to resample (the review of #720)
	std::vector<double> along{0.0};
	for (std::size_t i = 1; i < points.size(); ++i)
		along.push_back(along.back() + glm::distance(points[i].position, points[i - 1].position));
	auto const total{along.back()};
	auto const count{std::max<std::size_t>(1, static_cast<std::size_t>(std::ceil(total / step)))};
	std::size_t segment{0};
	for (std::size_t n = 0; n <= count; ++n)
	{
		auto const s{total * static_cast<double>(n) / static_cast<double>(count)};
		while (segment + 2 < points.size() && along[segment + 1] < s)
			++segment;
		auto const span{std::max(1e-9, along[segment + 1] - along[segment])};
		auto const t{std::clamp((s - along[segment]) / span, 0.0, 1.0)};
		auto const &a{points[segment]};
		auto const &b{points[segment + 1]};
		result.points.push_back(glm::mix(a.position, b.position, t));
		result.formation.push_back(std::lerp(a.formation, b.formation, t));
		result.halfWidth.push_back(std::lerp(a.halfWidth, b.halfWidth, t));
		result.station.push_back(s);
	}
	auto const size{result.points.size()};
	for (std::size_t k = 0; k < size; ++k)
	{
		auto const &before{result.points[k > 0 ? k - 1 : k]};
		auto const &after{result.points[k + 1 < size ? k + 1 : k]};
		auto direction{after - before};
		auto const length{glm::length(direction)};
		direction = length > 1e-9 ? direction / length : glm::dvec2{1.0, 0.0};
		result.left.emplace_back(-direction.y, direction.x);
	}
	return result;
}

void FillGaps(SideProfile &profile, Axis const &line, std::vector<double> const &limit)
{
	auto const count{line.Size()};
	std::size_t k{0};
	while (k < count)
	{
		if (profile.kind[k] != 0)
		{
			++k;
			continue;
		}
		auto j{k};
		while (j < count && profile.kind[j] == 0)
			++j;
		if (gapBetween(profile, line, k, j))
			for (auto n = k; n < j; ++n)
			{
				profile.kind[n] = profile.kind[k - 1];
				auto const t{static_cast<double>(n - (k - 1)) / static_cast<double>(j - (k - 1))};
				profile.outer[n] = std::min(std::lerp(profile.outer[k - 1], profile.outer[j], t), limit[n]);
			}
		k = j;
	}
}

void DropShort(SideProfile &profile)
{
	auto const count{profile.kind.size()};
	std::size_t k{0};
	while (k < count)
	{
		if (profile.kind[k] == 0)
		{
			++k;
			continue;
		}
		auto j{k};
		while (j < count && profile.kind[j] == profile.kind[k])
			++j;
		if (j - k < 3)
			for (auto n = k; n < j; ++n)
			{
				profile.kind[n] = 0;
				profile.outer[n] = profile.edge[n];
			}
		k = j;
	}
}

void SmoothEnds(SideProfile &profile, Axis const &line, std::vector<double> const &limit, double const leastSlope)
{
	auto const count{static_cast<std::ptrdiff_t>(line.Size())};
	auto const raw{profile.outer};
	for (std::ptrdiff_t k = 0; k < count; ++k)
	{
		if (profile.kind[k] == 0)
			continue;
		std::array<double, 5> window{};
		for (std::ptrdiff_t d = -2; d <= 2; ++d)
			window[d + 2] = raw[std::clamp<std::ptrdiff_t>(k + d, 0, count - 1)];
		std::ranges::nth_element(window, window.begin() + 2);
		profile.outer[k] = std::max(std::min(window[2], limit[k]), line.halfWidth[k] + leastSlope);
	}
}

std::string Span(Axis const &line, std::size_t const a, std::size_t const b)
{
	if (line.km)
	{
		auto const from{line.km(a)};
		auto const to{line.km(b)};
		if (std::isfinite(from) && std::isfinite(to))
			return std::format("km {:07.3f}-{:07.3f}", from, to);
	}
	auto const metres{std::format("m {:04.0f}-{:04.0f}", line.station[a], line.station[b])};
	if (line.label.empty())
		return metres;
	return std::format("{} {}", line.label, metres);
}

void BedPieces(Axis const &line, std::array<SideProfile, 2> const &sides, std::string_view const base, double const length, std::vector<Piece> &out)
{
	auto const count{line.Size()};
	auto const parts{std::max<std::size_t>(1, static_cast<std::size_t>(std::ceil(line.station.back() / length - 1e-9)))};
	std::vector<std::size_t> bounds{0};
	for (std::size_t p = 1; p < parts; ++p)
	{
		auto const at{std::ranges::lower_bound(line.station, static_cast<double>(p) * length)};
		bounds.push_back(static_cast<std::size_t>(std::distance(line.station.begin(), std::min(at, line.station.end() - 1))));
	}
	bounds.push_back(count - 1);
	std::ranges::sort(bounds);
	auto const repeated{std::ranges::unique(bounds)};
	bounds.erase(repeated.begin(), repeated.end());
	for (std::size_t b = 0; b + 1 < bounds.size(); ++b)
	{
		Piece made;
		made.name = std::format("{} torowisko {}", base, Span(line, bounds[b], bounds[b + 1]));
		made.bed = true;
		for (auto k = bounds[b]; k <= bounds[b + 1]; ++k)
			made.outline.push_back(line.Aside(k, 0, sides[0].edge[k]));
		for (auto k = bounds[b + 1] + 1; k-- > bounds[b];)
			made.outline.push_back(line.Aside(k, 1, sides[1].edge[k]));
		out.push_back(std::move(made));
	}
}

void SlopePieces(Axis const &line, std::array<SideProfile, 2> const &sides, std::string_view const base, double const length, std::vector<Piece> &out)
{
	auto const count{line.Size()};
	for (int side = 0; side < 2; ++side)
	{
		auto const &profile{sides[side]};
		std::size_t k{0};
		while (k < count)
		{
			if (profile.kind[k] == 0)
			{
				++k;
				continue;
			}
			auto j{k};
			while (j + 1 < count && profile.kind[j + 1] == profile.kind[k])
				++j;
			slopeRun(line, profile, side, {k, j}, base, length, out);
			k = j + 1;
		}
	}
}

bool CutAlongTracks(std::string_view const name)
{
	if (name.find(" km ") == std::string_view::npos && name.find(" m ") == std::string_view::npos)
		return false;
	return name.find(" torowisko ") != std::string_view::npos || name.find(" nasyp ") != std::string_view::npos || name.find(" przekop ") != std::string_view::npos;
}

glm::dvec2 PieceMiddle(std::vector<glm::dvec2> const &outline)
{
	if (outline.empty())
		return glm::dvec2{0.0};
	auto const quarter{outline.size() / 4};
	return 0.5 * (outline[quarter] + outline[outline.size() - 1 - quarter]);
}

std::string LineName(std::string name)
{
	static std::regex const number{"_\\d+$"};
	static std::regex const track{"_(t\\d\\w?)$"};
	name = std::regex_replace(name, number, "");
	name = std::regex_replace(name, track, " $1");
	std::ranges::replace(name, '_', ' ');
	return name;
}

void AxisGrid::Add(Axis const &fine, std::size_t const owner)
{
	for (std::size_t k = 0; k < fine.Size(); ++k)
		m_cells[cellKey(fine.points[k].x, fine.points[k].y, axisCell)].emplace_back(fine.points[k], owner, fine.station[k]);
}

std::array<double, 2> AxisGrid::Limits(Axis const &line, std::size_t const k, std::size_t const owner, double const range) const
{
	std::array<double, 2> limit{std::numeric_limits<double>::infinity(), std::numeric_limits<double>::infinity()};
	auto const &p{line.points[k]};
	auto const cells{static_cast<int>(std::ceil(range / axisCell))};
	for (int dz = -cells; dz <= cells; ++dz)
		for (int dx = -cells; dx <= cells; ++dx)
			limitsIn(cellKey(p.x + dx * axisCell, p.y + dz * axisCell, axisCell), {line, k, owner, range}, limit);
	return limit;
}

void AxisGrid::limitsIn(std::int64_t const key, Query const &asked, std::array<double, 2> &limit) const
{
	auto const lookup{m_cells.find(key)};
	if (lookup == m_cells.end())
		return;
	for (auto const &other : lookup->second)
	{
		// the axis itself, nearby along it, isn't a neighbour
		if (other.owner == asked.owner && std::abs(other.station - asked.line.station[asked.k]) <= 3.0 * asked.range)
			continue;
		auto const q{other.position - asked.line.points[asked.k]};
		if (glm::dot(q, q) > asked.range * asked.range)
			continue;
		// the point of the normal as far from both axes
		for (int side = 0; side < 2; ++side)
			if (auto const along{glm::dot(q, asked.line.left[asked.k] * (side == 0 ? 1.0 : -1.0))}; along > 1e-6)
				limit[side] = std::min(limit[side], glm::dot(q, q) / (2.0 * along));
	}
}

std::optional<std::pair<std::size_t, double>> AxisGrid::NearestOwner(glm::dvec2 const &point, double const range) const
{
	std::optional<std::pair<std::size_t, double>> nearest;
	auto best{range};
	auto const cells{static_cast<int>(std::ceil(range / axisCell))};
	for (int dz = -cells; dz <= cells; ++dz)
		for (int dx = -cells; dx <= cells; ++dx)
			nearestIn(cellKey(point.x + dx * axisCell, point.y + dz * axisCell, axisCell), point, best, nearest);
	return nearest;
}

void AxisGrid::nearestIn(std::int64_t const key, glm::dvec2 const &point, double &best, std::optional<std::pair<std::size_t, double>> &nearest) const
{
	auto const lookup{m_cells.find(key)};
	if (lookup == m_cells.end())
		return;
	for (auto const &other : lookup->second)
		if (auto const distance{glm::distance(other.position, point)}; distance <= best)
		{
			best = distance;
			nearest = std::make_pair(other.owner, distance);
		}
}

} // namespace track_bed
