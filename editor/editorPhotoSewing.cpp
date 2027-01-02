/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "editor/editorPhotoSewing.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <ranges>

namespace photo_line_search
{

namespace
{

double constexpr kGap{24.0}; // m between the ends of two parts of one track: the points of the axis lie up to some 10 m apart, and each part ends at its last one
double constexpr kAside{0.8}; // m, the one off the line of the other
double constexpr kTurn{0.03}; // rad between them
double constexpr kShortest{4.0}; // m, a part shorter than that tells nothing
double constexpr kOnPart{12.0}; // m from a turnout to the part of the track it lies on
double constexpr kSame{3.0}; // m: found in two squares, by the border of them

double cross(glm::dvec2 const &A, glm::dvec2 const &B)
{
	return A.x * B.y - A.y * B.x;
}

// the points the other way about
std::vector<photo_follow::point> reversed(std::vector<photo_follow::point> Axis)
{
	std::ranges::reverse(Axis);
	for (auto &point : Axis)
		point.direction = -point.direction;
	return Axis;
}

void measure(photo_auto::track &Track)
{
	auto along{0.0};
	for (std::size_t i = 0; i < Track.axis.size(); ++i)
	{
		if (i > 0)
			along += glm::distance(Track.axis[i - 1].position, Track.axis[i].position);
		Track.axis[i].along = along;
	}
}

// how far along the track the point of it nearest to the one given is
double along_at(photo_auto::track const &Track, glm::dvec2 const &Point)
{
	auto const nearest{std::ranges::min_element(Track.axis, {}, [&Point](photo_follow::point const &Each) { return glm::distance(Each.position, Point); })};
	return nearest == Track.axis.end() ? 0.0 : nearest->along + glm::dot(Point - nearest->position, nearest->direction);
}

} // namespace

square grid::at(glm::dvec2 const &Point) const
{
	return {static_cast<int>(std::floor(Point.x / side)), static_cast<int>(std::floor(Point.y / side))};
}

photo_search::area grid::core(square const &Square) const
{
	glm::dvec2 const low{Square.first * side, Square.second * side};
	return {low, low + glm::dvec2{side}};
}

photo_search::area grid::searched(square const &Square) const
{
	auto const own{core(Square)};
	return {own.low - glm::dvec2{margin}, own.high + glm::dvec2{margin}};
}

// the stretches of the track within the square kept as parts: their numbers
std::vector<int> sewing::keep(square const &Square, photo_auto::track const &Track)
{
	std::vector<int> result;
	auto const &axis{Track.axis};
	for (std::size_t from = 0; from < axis.size();)
	{
		if (m_grid.at(axis[from].position) != Square)
		{
			++from;
			continue;
		}
		auto to{from};
		while (to + 1 < axis.size() && m_grid.at(axis[to + 1].position) == Square)
			++to;
		part one;
		one.home = Square;
		one.track.shape = Track.shape;
		one.track.axis.assign(axis.begin() + static_cast<std::ptrdiff_t>(from), axis.begin() + static_cast<std::ptrdiff_t>(to + 1));
		one.cut_first = from > 0;
		one.cut_last = to + 1 < axis.size();
		from = to + 1;
		measure(one.track);
		if (one.track.length() < kShortest && false == (one.cut_first && one.cut_last))
			continue;
		result.push_back(static_cast<int>(m_parts.size()));
		m_parts.push_back(std::move(one));
	}
	return result;
}

photo_follow::point const &sewing::end_of(int const Part, bool const Last) const
{
	auto const &axis{m_parts[Part].track.axis};
	return Last ? axis.back() : axis.front();
}

// the end at the border sewn to the end of a part of a square beside, which goes on there the same way: the nearest one
void sewing::sew(int const Part, bool const Last)
{
	auto const &own{end_of(Part, Last)};
	auto const way{Last ? own.direction : -own.direction};
	auto nearest{std::numeric_limits<double>::max()};
	std::optional<std::pair<int, bool>> found;
	for (int i = 0; i < static_cast<int>(m_parts.size()); ++i)
		for (auto const last : {false, true})
		{
			if (auto const &other{m_parts[i]}; other.home == m_parts[Part].home || false == (last ? other.cut_last : other.cut_first) || (last ? other.after : other.before).has_value())
				continue;
			auto const &end{end_of(i, last)};
			auto const on{end.position - own.position};
			auto const onward{last ? -end.direction : end.direction};
			auto const ahead{glm::dot(on, way)};
			auto const aside{std::abs(cross(way, on))};
			if (ahead < -1.0 || ahead > kGap || aside > kAside || glm::dot(way, onward) < std::cos(kTurn) || ahead + 10.0 * aside >= nearest)
				continue;
			nearest = ahead + 10.0 * aside;
			found = {i, last};
		}
	if (false == found.has_value())
		return;
	sewn(Part, Last) = found;
	sewn(found->first, found->second) = {Part, Last};
}

void sewing::sew_ends(int const Part)
{
	for (auto const last : {false, true})
		if (last ? m_parts[Part].cut_last : m_parts[Part].cut_first)
			sew(Part, last);
}

int sewing::part_at(std::vector<std::vector<int>> const &Parts, int const Track, glm::dvec2 const &Point) const
{
	if (Track < 0)
		return -1;
	auto nearest{kOnPart};
	auto result{-1};
	for (auto const one : Parts[Track])
		for (auto const &point : m_parts[one].track.axis)
			if (auto const off{glm::distance(point.position, Point)}; off < nearest)
			{
				nearest = off;
				result = one;
			}
	return result;
}

void sewing::add_turnout(square const &Square, photo_auto::turnout Turnout, std::vector<std::vector<int>> const &Parts)
{
	// told by the end of its diverging track: the branch goes on from there, the main track runs beside
	if (m_grid.at(Turnout.end) != Square || std::ranges::any_of(m_turnouts, [&Turnout](photo_auto::turnout const &Other) { return glm::distance(Other.end, Turnout.end) < kSame; }))
		return;
	// a main track ending within the turnout lies by its tip alone
	auto const main{part_at(Parts, Turnout.main, Turnout.end)};
	Turnout.main = main >= 0 ? main : part_at(Parts, Turnout.main, Turnout.tip);
	Turnout.branch = part_at(Parts, Turnout.branch, Turnout.end);
	if (Turnout.main >= 0 && Turnout.branch >= 0)
		m_turnouts.push_back(Turnout);
}

void sewing::add_slip(square const &Square, photo_auto::slip Slip, std::vector<std::vector<int>> const &Parts)
{
	if (m_grid.at(Slip.middle) != Square)
		return;
	Slip.main = part_at(Parts, Slip.main, Slip.middle);
	Slip.before = part_at(Parts, Slip.before, Slip.middle);
	Slip.after = part_at(Parts, Slip.after, Slip.middle);
	if (Slip.main >= 0)
		m_slips.push_back(Slip);
}

void sewing::add(square const &Square, photo_lay::found const &Found)
{
	if (false == m_done.insert(Square).second)
		return;
	std::vector<std::vector<int>> parts;
	parts.reserve(Found.tracks.size());
	for (auto const &track : Found.tracks)
		parts.push_back(keep(Square, track));
	for (auto const &turnout : Found.turnouts)
		add_turnout(Square, turnout, parts);
	for (auto const &slip : Found.slips)
		add_slip(Square, slip, parts);
	for (auto const &own : parts)
		for (auto const one : own)
			sew_ends(one);
}

std::optional<square> sewing::beyond(int const Part, bool const Last) const
{
	auto const &one{m_parts[Part]};
	if (false == (Last ? one.cut_last : one.cut_first))
		return std::nullopt;
	auto const &end{end_of(Part, Last)};
	// a step of the axis on, over the border, never back into the square itself
	for (auto const step : {0.5 * kGap, kGap, 2.0 * kGap})
		if (auto const there{m_grid.at(end.position + (Last ? end.direction : -end.direction) * step)}; there != one.home)
			return there;
	return std::nullopt;
}

std::vector<square> sewing::next() const
{
	std::set<square> result;
	for (int i = 0; i < static_cast<int>(m_parts.size()); ++i)
		for (auto const last : {false, true})
			if (auto const there{beyond(i, last)}; there.has_value() && false == m_done.contains(*there))
				result.insert(*there);
	return {result.begin(), result.end()};
}

std::vector<photo_auto::seed> sewing::seeds(square const &Square) const
{
	std::vector<photo_auto::seed> result;
	for (int i = 0; i < static_cast<int>(m_parts.size()); ++i)
		for (auto const last : {false, true})
			if (beyond(i, last) == Square)
			{
				auto const &end{end_of(i, last)};
				result.emplace_back(end.position, last ? end.direction : -end.direction, 1.0);
			}
	return result;
}

std::pair<int, bool> sewing::first_of(int const Part) const
{
	// back to the first part of the track; round a ring, back to this one
	auto first{Part};
	auto entered{false}; // by the last point of the part
	for (auto before{m_parts[Part].before}; before.has_value() && before->first != Part;)
	{
		first = before->first;
		entered = false == before->second;
		before = entered ? m_parts[first].after : m_parts[first].before;
	}
	return {first, entered};
}

photo_auto::track sewing::sewn_from(std::pair<int, bool> const &First, int const Number, std::vector<std::pair<int, bool>> &Places) const
{
	photo_auto::track track;
	std::optional now{First};
	while (now.has_value() && Places[now->first].first < 0)
	{
		auto const [one, back]{*now};
		Places[one] = {Number, back};
		auto const &own{m_parts[one].track};
		auto const axis{back ? reversed(own.axis) : own.axis};
		// the points of the two ends a step apart, not one on the other
		auto from{axis.begin()};
		while (false == track.axis.empty() && from != axis.end() && glm::dot(from->position - track.axis.back().position, track.axis.back().direction) < 1.0)
			++from;
		track.axis.insert(track.axis.end(), from, axis.end());
		if (track.shape < 0)
			track.shape = own.shape;
		now = back ? m_parts[one].before : m_parts[one].after;
	}
	measure(track);
	return track;
}

photo_lay::found sewing::result() const
{
	photo_lay::found result;
	// of each part: the track it's in now, and whether it runs in it the other way about
	std::vector<std::pair<int, bool>> places(m_parts.size(), {-1, false});
	for (int i = 0; i < static_cast<int>(m_parts.size()); ++i)
		if (places[i].first < 0)
			result.tracks.push_back(sewn_from(first_of(i), static_cast<int>(result.tracks.size()), places));
	for (auto turnout : m_turnouts)
	{
		auto const [main, main_back]{places[turnout.main]};
		auto const [branch, branch_back]{places[turnout.branch]};
		turnout.main = main;
		turnout.branch = branch;
		if (main_back)
			turnout.direction = -turnout.direction;
		if (branch_back)
			turnout.branch_start = false == turnout.branch_start;
		turnout.start = along_at(result.tracks[main], turnout.tip);
		result.turnouts.push_back(turnout);
		// what the branch ends at is told by its turnouts
		(turnout.branch_start ? result.tracks[branch].from : result.tracks[branch].into) = main;
	}
	for (auto slip : m_slips)
	{
		slip.main = places[slip.main].first;
		for (auto *arm : {&slip.before, &slip.after})
			*arm = *arm < 0 ? -1 : places[*arm].first;
		result.slips.push_back(slip);
	}
	return result;
}

void tell_once(std::vector<photo_lay::left_out> &Told, std::vector<photo_lay::left_out> const &Found)
{
	auto const before{Told.size()};
	for (auto const &one : Found)
	{
		auto const same = [&one](photo_lay::left_out const &Other) { return (Other.branch < 0) == (one.branch < 0) && glm::distance(Other.place, one.place) < kSame; };
		if (std::ranges::none_of(std::views::take(Told, static_cast<std::ptrdiff_t>(before)), same))
			Told.push_back(one);
	}
}

} // namespace photo_line_search
