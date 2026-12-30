/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "editor/editorGeoLines.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <iterator>
#include <limits>
#include <map>
#include <numbers>
#include <optional>
#include <utility>

namespace geo_data
{

namespace
{

// an end of a line: the line and which of its ends
struct End
{
	std::size_t line{0};
	bool last{false};
};

// the centimetre an end lies in
using Place = std::pair<long long, long long>;

Place placeOf(glm::dvec2 const &Point)
{
	return {std::llround(Point.x * 100.0), std::llround(Point.y * 100.0)};
}

// the lines with what each of their ends goes on with
struct Joints
{
	std::vector<Feature const *> lines;
	std::vector<std::array<std::optional<End>, 2>> next; // of each line, at its first and at its last point
	std::vector<char> used;
	double mostTurn; // rad, between two lines joined

	Joints(std::vector<Feature> const &Lines, double const MostTurn) : mostTurn{MostTurn}
	{
		for (auto const &line : Lines)
			if (line.parts.size() == 1 && line.parts.front().size() >= 2)
				lines.push_back(&line);
		next.resize(lines.size());
		used.assign(lines.size(), 0);
		std::map<Place, std::vector<End>> places;
		for (std::size_t i = 0; i < lines.size(); ++i)
		{
			places[placeOf(points(i).front())].emplace_back(i, false);
			places[placeOf(points(i).back())].emplace_back(i, true);
		}
		for (auto const &[place, ends] : places)
			link(ends);
	}

	std::vector<glm::dvec2> const &points(std::size_t const Line) const { return lines[Line]->parts.front(); }

	// the point of a line next to one of its ends
	glm::dvec2 const &inward(End const &Of) const
	{
		auto const &line{points(Of.line)};
		return Of.last ? line[line.size() - 2] : line[1];
	}

	// whether a line coming in by one end and going on by the other turns by no more than the most allowed
	bool straightEnough(End const &Into, End const &Onto) const
	{
		if (mostTurn >= std::numbers::pi)
			return true;
		auto const &at{Into.last ? points(Into.line).back() : points(Into.line).front()};
		auto const arriving{at - inward(Into)};
		auto const leaving{inward(Onto) - at};
		return glm::dot(arriving, leaving) >= std::cos(mostTurn) * glm::length(arriving) * glm::length(leaving);
	}

	// the two ends of a place made one the next of the other, when they're of two lines alike
	void link(std::vector<End> const &Ends)
	{
		if (Ends.size() != 2 || Ends[0].line == Ends[1].line)
			return;
		auto const &left{*lines[Ends[0].line]};
		if (auto const &right{*lines[Ends[1].line]}; left.kind != right.kind || left.details != right.details)
			return;
		if (false == straightEnough(Ends[0], Ends[1]))
			return;
		next[Ends[0].line][Ends[0].last ? 1 : 0] = Ends[1];
		next[Ends[1].line][Ends[1].last ? 1 : 0] = Ends[0];
	}

	// the line begun with one of the lines, left by its last point (by its first when Reversed), and gone on with what
	// follows until an end with nothing after it or a line taken already
	Feature chainFrom(std::size_t const First, bool const Reversed)
	{
		Feature whole;
		whole.kind = lines[First]->kind;
		whole.details = lines[First]->details;
		auto &made{whole.parts.emplace_back()};
		End at{First, Reversed};
		// 'at' is the end the line is entered by; it's left by the other one
		while (used[at.line] == 0)
		{
			used[at.line] = 1;
			auto part{points(at.line)};
			if (at.last)
				std::ranges::reverse(part);
			auto const from{made.empty() ? std::ptrdiff_t{0} : std::ptrdiff_t{1}};
			made.insert(made.end(), part.begin() + from, part.end());
			auto const following{next[at.line][at.last ? 0 : 1]};
			if (false == following.has_value())
				return whole;
			at = *following;
		}
		// came round to its beginning: closed with the very point it began with
		made.back() = made.front();
		return whole;
	}
};

} // namespace

std::string_view DetailOf(Feature const &Of, std::string_view const Name)
{
	auto const found{std::ranges::find(Of.details, Name, &std::pair<std::string, std::string>::first)};
	return found == Of.details.end() ? std::string_view{} : std::string_view{found->second};
}

std::vector<Feature> JoinLines(std::vector<Feature> const &Lines, double const MostTurn)
{
	Joints joints{Lines, MostTurn};
	std::vector<Feature> joined;
	// the lines with a free end first, each from that end; what's left then are the rings
	for (std::size_t i = 0; i < joints.lines.size(); ++i)
	{
		if (joints.used[i] != 0)
			continue;
		auto const freeStart{false == joints.next[i][0].has_value()};
		auto const freeEnd{false == joints.next[i][1].has_value()};
		if (freeStart || freeEnd)
			joined.push_back(joints.chainFrom(i, false == freeStart));
	}
	for (std::size_t i = 0; i < joints.lines.size(); ++i)
		if (joints.used[i] == 0)
			joined.push_back(joints.chainFrom(i, false));
	return joined;
}

std::vector<glm::dvec2> OneOutline(std::vector<std::vector<std::vector<glm::dvec2>>> const &Areas)
{
	std::vector<glm::dvec2> outline;
	std::vector<glm::dvec2> starts; // the first point of each ring, the way back goes by them
	for (auto const &area : Areas)
	{
		for (std::size_t index = 0; index < area.size(); ++index)
		{
			auto ring{area[index]};
			if (ring.size() < 3)
				continue;
			if (ring.front() != ring.back())
				ring.push_back(ring.front());
			double twice{0.0};
			for (std::size_t i = 1; i < ring.size(); ++i)
				twice += ring[i - 1].x * ring[i].y - ring[i].x * ring[i - 1].y;
			if ((twice > 0.0) != (index == 0))
				std::ranges::reverse(ring);
			starts.push_back(ring.front());
			outline.insert(outline.end(), ring.begin(), ring.end());
		}
	}
	for (auto i{starts.size()}; i > 1; --i)
		outline.push_back(starts[i - 2]);
	return outline;
}

std::vector<glm::dvec2> PlacesAlong(std::vector<glm::dvec2> const &Line, double const Step)
{
	double length{0.0};
	for (std::size_t i = 1; i < Line.size(); ++i)
		length += glm::distance(Line[i - 1], Line[i]);
	std::vector<glm::dvec2> places;
	auto const count{Step > 0.0 ? static_cast<std::size_t>(std::round(length / Step)) : 0};
	if (count == 0)
		return places;
	places.reserve(count);
	auto const even{length / static_cast<double>(count)};
	double passed{0.0};
	for (std::size_t i = 1; i < Line.size(); ++i)
	{
		if (places.size() == count)
			break;
		auto const piece{glm::distance(Line[i - 1], Line[i])};
		auto next{(static_cast<double>(places.size()) + 0.5) * even};
		while (places.size() < count && next <= passed + piece)
		{
			places.push_back(glm::mix(Line[i - 1], Line[i], piece > 0.0 ? (next - passed) / piece : 0.0));
			next += even;
		}
		passed += piece;
	}
	return places;
}

double RowTurn(std::vector<glm::dvec2> const &Ring)
{
	auto smallest{std::numeric_limits<double>::max()};
	double turn{0.0};
	for (std::size_t i = 1; i < Ring.size(); ++i)
	{
		auto const side{Ring[i] - Ring[i - 1]};
		auto const length{glm::length(side)};
		if (length <= 0.0)
			continue;
		// the smallest rectangle has a side along one of the ring
		auto const along{side / length};
		glm::dvec2 low{std::numeric_limits<double>::max()};
		glm::dvec2 high{std::numeric_limits<double>::lowest()};
		for (auto const &point : Ring)
		{
			auto const from{point - Ring.front()};
			glm::dvec2 const turned{glm::dot(from, along), from.y * along.x - from.x * along.y};
			low = glm::min(low, turned);
			high = glm::max(high, turned);
		}
		auto const extent{high - low};
		if (extent.x * extent.y >= smallest)
			continue;
		smallest = extent.x * extent.y;
		turn = std::atan2(along.y, along.x) + (extent.x < extent.y ? 0.5 * std::numbers::pi : 0.0);
	}
	return turn;
}

std::vector<std::vector<glm::dvec2>> RowsWithin(std::vector<std::vector<glm::dvec2>> const &Rings, double const Turn, double const Between)
{
	std::vector<std::vector<glm::dvec2>> rows;
	if (Between <= 0.0)
		return rows;
	glm::dvec2 const along{std::cos(Turn), std::sin(Turn)};
	glm::dvec2 const across{-along.y, along.x};
	// where each row crosses the sides of the rings, by the number of the row
	std::map<std::int64_t, std::vector<double>> crossings;
	for (auto const &ring : Rings)
		for (std::size_t i = 1; i < ring.size(); ++i)
		{
			auto const from{glm::dot(ring[i - 1], across) / Between};
			auto const to{glm::dot(ring[i], across) / Between};
			auto const last{static_cast<std::int64_t>(std::ceil(std::max(from, to)))};
			for (auto row{static_cast<std::int64_t>(std::ceil(std::min(from, to)))}; row < last; ++row)
				crossings[row].push_back(glm::dot(glm::mix(ring[i - 1], ring[i], (static_cast<double>(row) - from) / (to - from)), along));
		}
	for (auto &[row, places] : crossings)
	{
		std::ranges::sort(places);
		auto const base{across * (static_cast<double>(row) * Between)};
		for (std::size_t i = 1; i < places.size(); i += 2)
			if (places[i] > places[i - 1])
				rows.push_back({base + along * places[i - 1], base + along * places[i]});
	}
	return rows;
}

std::vector<glm::dvec2> PlacesRound(glm::dvec2 const &Point, std::size_t const Count, double const Step, double const Turn)
{
	if (Count == 1)
		return {Point};
	// a spiral by the golden angle: every place has about the same room, however many of them there are
	auto const golden{std::numbers::pi * (3.0 - std::sqrt(5.0))};
	double constexpr reach{0.6}; // of the step: the nearest places of the spiral come out about the step apart
	std::vector<glm::dvec2> places;
	places.reserve(Count);
	for (std::size_t i = 0; i < Count; ++i)
	{
		auto const along{static_cast<double>(i)};
		auto const angle{Turn + along * golden};
		places.push_back(Point + reach * Step * std::sqrt(along + 0.5) * glm::dvec2{std::cos(angle), std::sin(angle)});
	}
	return places;
}

} // namespace geo_data
