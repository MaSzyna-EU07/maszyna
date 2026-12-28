/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "editor/editorWaterPlan.hpp"
#include "editor/editorGeometry.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <iterator>
#include <limits>
#include <ranges>

namespace water_plan
{

namespace
{

double constexpr freeboard{0.2}; // m from the water of a stream up to the ground of the heightmap beside it
double constexpr overWater{0.05}; // m the ground beside the water is over it at least
double constexpr shallow{0.1}; // m of water at the shore
double constexpr ofBank{0.75}; // of the step of the ground the water of a stream goes into its bank
double constexpr raised{1.5}; // steps of the ground from the shore it's raised within
double constexpr atEnd{1.0}; // m from the end of a stream a place is still of it: where the next stretch of it begins
double constexpr sloped{6.0}; // m from the bank of a stream the ground is sloped within

// the place on the piece of a line nearest to a point, 0 to 1
double alongPiece(glm::dvec2 const &Point, glm::dvec2 const &From, glm::dvec2 const &To)
{
	auto const piece{To - From};
	auto const square{glm::dot(piece, piece)};
	return square > 0.0 ? std::clamp(glm::dot(Point - From, piece) / square, 0.0, 1.0) : 0.0;
}

bool lead(float &Height, double const To)
{
	Height = static_cast<float>(To);
	return true;
}

// whether the place is in the water, or where a stream ends
bool within(heightmap::water_body const &Body, glm::dvec2 const &Place)
{
	if (geometry::point_in_polygon(Body.outline, Place))
		return true;
	auto const count{Body.levels.size()};
	if (count == 0)
		return false;
	auto const &banks{Body.outline};
	return std::min(glm::distance(Place, 0.5 * (banks.front() + banks.back())), glm::distance(Place, 0.5 * (banks[count - 1] + banks[count]))) < atEnd;
}

} // namespace

std::vector<glm::dvec2> Sampled(std::vector<glm::dvec2> const &Line, double const Step)
{
	std::vector<glm::dvec2> places;
	for (std::size_t i = 0; i < Line.size(); ++i)
	{
		if (i > 0)
		{
			auto const pieces{std::max(1, static_cast<int>(std::ceil(glm::distance(Line[i - 1], Line[i]) / Step)))};
			for (int k = 1; k < pieces; ++k)
				places.push_back(glm::mix(Line[i - 1], Line[i], static_cast<double>(k) / pieces));
		}
		if (places.empty() || glm::distance(places.back(), Line[i]) > 0.01)
			places.push_back(Line[i]);
	}
	return places;
}

double PondLevel(std::vector<double> Ground)
{
	if (Ground.empty())
		return 0.0;
	auto const low{Ground.begin() + static_cast<std::ptrdiff_t>(Ground.size() / 5)};
	std::ranges::nth_element(Ground, low);
	return *low;
}

std::vector<double> StreamLevels(std::vector<double> Ground, std::optional<double> const First, std::optional<double> const Last)
{
	if (Ground.empty())
		return Ground;
	for (auto &height : Ground)
		height -= freeboard;
	Ground.front() = First.value_or(Ground.front());
	Ground.back() = Last.value_or(Ground.back());
	auto const uphill{Ground.front() < Ground.back()};
	if (uphill)
		std::ranges::reverse(Ground);
	auto const lowest{Ground.back()};
	for (std::size_t i = 1; i < Ground.size(); ++i)
		Ground[i] = std::max(lowest, std::min(Ground[i], Ground[i - 1]));
	if (uphill)
		std::ranges::reverse(Ground);
	return Ground;
}

std::optional<double> LevelAt(std::vector<heightmap::water_body> const &Water, glm::dvec2 const &Place)
{
	auto const body{std::ranges::find_if(Water, [&Place](heightmap::water_body const &Of) { return within(Of, Place); })};
	return body == Water.end() ? std::nullopt : std::optional{body->level_near(Place)};
}

double Plan::Reach() const
{
	return half + std::max(raised * grid, Stream() ? sloped : 0.0);
}

Plan::Spot Plan::at(glm::dvec2 const &Place) const
{
	Spot spot{.distance = std::numeric_limits<double>::max(), .level = levels.front()};
	auto const pieces{Stream() ? line.size() - 1 : line.size()};
	for (std::size_t i = 0; i < pieces; ++i)
	{
		auto const next{(i + 1) % line.size()};
		auto const along{alongPiece(Place, line[i], line[next])};
		auto const distance{glm::distance(Place, glm::mix(line[i], line[next], along))};
		if (distance >= spot.distance)
			continue;
		spot.distance = distance;
		if (Stream())
			spot.level = glm::mix(levels[i], levels[next], along);
	}
	if (Stream())
	{
		spot.distance -= half;
		return spot;
	}
	for (auto const &island : islands)
		spot.distance = std::min(spot.distance, geometry::distance_to_line(Place, island));
	if (geometry::point_in_polygon(line, Place) && false == OnIsland(Place))
		spot.distance = -spot.distance;
	return spot;
}

bool Plan::OnIsland(glm::dvec2 const &Place) const
{
	return std::ranges::any_of(islands, [&Place](std::vector<glm::dvec2> const &Island) { return geometry::point_in_polygon(Island, Place); });
}

std::vector<glm::dvec2> Plan::Wet() const
{
	auto ring{Body().outline};
	auto const back{ring.front()};
	// there and back along the same line, which so bounds nothing
	for (auto const &island : islands)
	{
		ring.push_back(back);
		std::ranges::copy(island, std::back_inserter(ring));
		ring.push_back(island.front());
	}
	return ring;
}

bool Plan::Raise(glm::dvec2 const &Place, float &Height) const
{
	auto const [distance, level]{at(Place)};
	if (distance <= 0.0 || Height >= level + overWater)
		return false;
	// the surface goes on under an island, so all of it has to be over the water
	if (distance > raised * grid && false == OnIsland(Place))
		return false;
	return lead(Height, level + overWater);
}

bool Plan::Dig(glm::dvec2 const &Place, float &Height) const
{
	auto const [distance, level]{at(Place)};
	if (distance > 0.0)
	{
		// the bank one to one, from the water up to the ground
		if (false == Stream() || distance > sloped || Height <= level + overWater + distance)
			return false;
		return lead(Height, level + overWater + distance);
	}
	// a stream is as deep as it gets half way from the bank to its middle, a pond goes down one to two past the first step of the ground
	auto const share{Stream() ? depth * -distance / (0.5 * half) : shallow + 0.5 * (-distance - 0.5 * grid)};
	auto const bed{level - std::clamp(share, std::min(shallow, depth), depth)};
	if (Height <= bed)
		return false;
	return lead(Height, bed);
}

heightmap::water_body Plan::Body() const
{
	heightmap::water_body body;
	body.level = std::ranges::min(levels);
	if (false == Stream())
	{
		body.outline = line;
		return body;
	}
	body.levels = levels;
	auto const wide{half + ofBank * grid};
	std::vector<glm::dvec2> other;
	for (std::size_t i = 0; i < line.size(); ++i)
	{
		auto const along{line[std::min(i + 1, line.size() - 1)] - line[i > 0 ? i - 1 : 0]};
		auto const length{glm::length(along)};
		auto const across{length > 0.0 ? glm::dvec2{-along.y, along.x} * (wide / length) : glm::dvec2{0.0}};
		body.outline.push_back(line[i] + across);
		other.push_back(line[i] - across);
	}
	std::ranges::copy(other | std::views::reverse, std::back_inserter(body.outline));
	return body;
}

} // namespace water_plan
