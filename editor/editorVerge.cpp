/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "editor/editorVerge.hpp"

#include "scene/heightmapterrain.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <numbers>
#include <utility>

namespace
{

double constexpr lookupCell{25.0}; // m, the squares the segments of the axes are looked up in
// the places tried in a square as wide as the spacing: enough for the thickest zone, few enough to look through the neighbours
int constexpr candidatesPerCell{4};
double constexpr leastSpacing{0.25}; // m
double constexpr mostMetres{1000.0}; // of a width, a noise or a spacing

// the channels of the noise (heightmap::natural_noise), apart from those of the slopes (1 to 3)
int constexpr borderChannel{30}; // and on, one for each border
int constexpr clumpChannel{130}; // and on, one for each zone

// a setting typed into a field may be "inf" or "nan": such a one is the least
double bounded(double const value, double const least, double const most)
{
	return std::isfinite(value) ? std::clamp(value, least, most) : least;
}

verge::Zone sane(verge::Zone zone)
{
	zone.width = bounded(zone.width, 0.0, mostMetres);
	zone.feather = bounded(zone.feather, 0.0, mostMetres);
	zone.noise = bounded(zone.noise, 0.0, mostMetres);
	zone.noiseScale = bounded(zone.noiseScale, 0.5, mostMetres);
	zone.clumps = bounded(zone.clumps, 0.0, 1.0);
	zone.clumpScale = bounded(zone.clumpScale, 0.5, mostMetres);
	zone.density = bounded(zone.density, 0.0, 1.0e6);
	zone.spacing = bounded(zone.spacing, leastSpacing, mostMetres);
	return zone;
}

std::uint64_t cellKey(std::int64_t const x, std::int64_t const z)
{
	return (static_cast<std::uint64_t>(x) << 32) ^ (static_cast<std::uint64_t>(z) & 0xffffffffU);
}

std::int64_t cellOf(double const value, double const size)
{
	return static_cast<std::int64_t>(std::floor(value / size));
}

// splitmix64: the bits of a number mixed up
std::uint64_t mixed(std::uint64_t value)
{
	value += 0x9E3779B97F4A7C15ULL;
	value = (value ^ (value >> 30)) * 0xBF58476D1CE4E5B9ULL;
	value = (value ^ (value >> 27)) * 0x94D049BB133111EBULL;
	return value ^ (value >> 31);
}

// the next number of 0 to 1 (1 left out) out of the state
double unit(std::uint64_t &state)
{
	state = mixed(state);
	return static_cast<double>(state >> 11) * 0x1.0p-53;
}

double smooth(double const share)
{
	auto const t{std::clamp(share, 0.0, 1.0)};
	return t * t * (3.0 - 2.0 * t);
}

// The share of the candidates of a zone to be let stand for its density to come out. Of places drawn at random L a m², each giving
// way to a lower one within the spacing s, (1 - exp(-L pi s²)) / (pi s²) are left; this is that turned round
double shareTaken(verge::Zone const &zone)
{
	if (zone.density <= 0.0)
		return 0.0;
	auto const circle{std::numbers::pi * zone.spacing * zone.spacing};
	auto const wanted{zone.density / 100.0 * circle};
	if (wanted >= 1.0)
		return 1.0;
	auto const drawn{-std::log(1.0 - wanted) / circle};
	return std::min(1.0, drawn * zone.spacing * zone.spacing / candidatesPerCell);
}

} // namespace

namespace verge
{

double PaintAmount(std::vector<double> const &shares, std::vector<bool> const &painted, std::size_t const zone)
{
	if (zone >= shares.size() || false == painted[zone])
		return 0.0;
	double over{0.0}; // what the ones painted later take
	for (auto later{zone + 1}; later < shares.size(); ++later)
		if (painted[later])
			over += shares[later];
	return over < 1.0 ? std::min(1.0, shares[zone] / (1.0 - over)) : 0.0;
}

double MostDensity(double const spacing)
{
	auto const least{bounded(spacing, leastSpacing, mostMetres)};
	auto const circle{std::numbers::pi * least * least};
	return 100.0 * (1.0 - std::exp(-candidatesPerCell * std::numbers::pi)) / circle;
}

glm::dvec2 PointAt(track_bed::Axis const &axis, double const station)
{
	if (axis.Size() < 2)
		return axis.Size() == 1 ? axis.points.front() : glm::dvec2{0.0};
	auto const after{std::clamp<std::ptrdiff_t>(std::ranges::upper_bound(axis.station, station) - axis.station.begin(), 1, std::ssize(axis.points) - 1)};
	auto const next{static_cast<std::size_t>(after)};
	auto const length{axis.station[next] - axis.station[next - 1]};
	auto const share{length > 0.0 ? std::clamp((station - axis.station[next - 1]) / length, 0.0, 1.0) : 0.0};
	return axis.points[next - 1] + share * (axis.points[next] - axis.points[next - 1]);
}

double StationOf(track_bed::Axis const &axis, glm::dvec2 const &place)
{
	auto nearest{std::numeric_limits<double>::max()};
	double station{0.0};
	for (std::size_t k = 0; k + 1 < axis.Size(); ++k)
	{
		auto const way{axis.points[k + 1] - axis.points[k]};
		auto const length2{glm::dot(way, way)};
		auto const share{length2 > 0.0 ? std::clamp(glm::dot(place - axis.points[k], way) / length2, 0.0, 1.0) : 0.0};
		if (auto const distance{glm::distance(place, axis.points[k] + share * way)}; distance < nearest)
		{
			nearest = distance;
			station = std::lerp(axis.station[k], axis.station[k + 1], share);
		}
	}
	return station;
}

double SightWanted(std::string_view const kind)
{
	if (kind == "main")
		return 400.0; // it may be an entry signal
	if (kind == "shunt" || kind == "stop")
		return 50.0;
	return 200.0;
}

bool InSight(std::vector<Sight> const &sights, glm::dvec2 const &place, double const room)
{
	auto const between = [&place, room](glm::dvec2 const &eye, glm::dvec2 const &signal) {
		auto const way{signal - eye};
		auto const length2{glm::dot(way, way)};
		auto const share{length2 > 0.0 ? std::clamp(glm::dot(place - eye, way) / length2, 0.0, 1.0) : 0.0};
		return glm::distance(place, eye + share * way) < room;
	};
	return std::ranges::any_of(sights, [&between](Sight const &sight) { return std::ranges::any_of(sight.eyes, [&between, &sight](glm::dvec2 const &eye) { return between(eye, sight.signal); }); });
}

Strip::Strip(track_bed::Axis const &line, std::vector<track_bed::Axis> const &beds, Section const &section, std::vector<Zone> zones, std::uint32_t const seed)
    : m_section{section}, m_zones{std::move(zones)}, m_seed{seed}
{
	m_section.across = bounded(m_section.across, 0.0, mostMetres);
	double border{0.0};
	for (auto &zone : m_zones)
	{
		zone = sane(zone);
		border += zone.width;
		m_borders.push_back(border);
		m_taken.push_back(shareTaken(zone));
		m_reach = std::max(m_reach, border + zone.noise + 0.5 * zone.feather);
	}
	if (line.Size() < 2)
		return;
	m_length = line.station.back();
	findBounds(line);
	add(line, true);
	for (auto const &axis : beds)
		add(axis, false);
}

void Strip::findBounds(track_bed::Axis const &line)
{
	m_low = glm::dvec2{std::numeric_limits<double>::max()};
	m_high = -m_low;
	for (std::size_t k = 0; k + 1 < line.Size(); ++k)
	{
		if (line.station[k + 1] < m_section.from || line.station[k] > m_section.to)
			continue;
		m_low = glm::min(m_low, glm::min(line.points[k], line.points[k + 1]) - m_section.across);
		m_high = glm::max(m_high, glm::max(line.points[k], line.points[k + 1]) + m_section.across);
	}
}

void Strip::add(track_bed::Axis const &axis, bool const measure)
{
	for (std::size_t k = 0; k + 1 < axis.Size(); ++k)
	{
		Segment segment;
		segment.from = axis.points[k];
		segment.to = axis.points[k + 1];
		segment.length = glm::distance(segment.from, segment.to);
		segment.halfFrom = axis.halfWidth[k];
		segment.halfTo = axis.halfWidth[k + 1];
		segment.station = axis.station[k];
		segment.measure = measure;
		segment.first = k == 0;
		segment.last = k + 2 == axis.Size();
		// into every square it may be the nearest in, so a place looks through one square alone
		auto const reach{measure ? m_section.across : m_reach + std::max(segment.halfFrom, segment.halfTo)};
		auto const low{glm::min(segment.from, segment.to) - reach};
		auto const high{glm::max(segment.from, segment.to) + reach};
		// no place of the strip lies outside its rectangle, so nothing is the nearest to one there
		if (low.x > m_high.x || low.y > m_high.y || high.x < m_low.x || high.y < m_low.y)
			continue;
		for (auto z = cellOf(low.y, lookupCell); z <= cellOf(high.y, lookupCell); ++z)
			for (auto x = cellOf(low.x, lookupCell); x <= cellOf(high.x, lookupCell); ++x)
				m_cells[cellKey(x, z)].push_back(m_segments.size());
		m_segments.push_back(segment);
	}
}

std::optional<Spot> Strip::At(glm::dvec2 const &place) const
{
	auto const lookup{m_cells.find(cellKey(cellOf(place.x, lookupCell), cellOf(place.y, lookupCell)))};
	if (lookup == m_cells.end())
		return std::nullopt;
	Spot spot;
	spot.outside = std::numeric_limits<double>::max();
	auto nearest{std::numeric_limits<double>::max()};
	bool beyond{true}; // past an end of the axis, or away from it
	for (auto const index : lookup->second)
	{
		auto const &segment{m_segments[index]};
		if (segment.length < 1e-9)
			continue;
		auto const way{(segment.to - segment.from) / segment.length};
		auto const along{glm::dot(place - segment.from, way)};
		auto const foot{std::clamp(along, 0.0, segment.length)};
		auto const aside{place - (segment.from + way * foot)};
		auto const distance{glm::length(aside)};
		if (false == segment.measure)
			spot.outside = std::min(spot.outside, distance - std::lerp(segment.halfFrom, segment.halfTo, foot / segment.length));
		if (false == segment.measure || distance >= nearest)
			continue;
		nearest = distance;
		beyond = (segment.first && along < 0.0) || (segment.last && along > segment.length);
		spot.station = segment.station + foot;
		spot.side = glm::dot(aside, glm::dvec2{-way.y, way.x}) >= 0.0 ? 0 : 1;
	}
	if (beyond || nearest > m_section.across || spot.outside <= 0.0 || spot.outside > m_reach || false == m_section.sides[spot.side])
		return std::nullopt;
	if ((m_section.from > 0.0 && spot.station < m_section.from) || (m_section.to < m_length && spot.station >= m_section.to))
		return std::nullopt;
	return spot;
}

std::vector<double> Strip::Shares(glm::dvec2 const &place) const
{
	auto const spot{At(place)};
	if (false == spot.has_value())
		return {};
	std::vector<double> shares;
	shares.reserve(m_zones.size());
	// how much of the place lies within the border before; it only grows outwards, also where two borders wander over each other
	double before{0.0};
	for (std::size_t i = 0; i < m_zones.size(); ++i)
	{
		auto const &zone{m_zones[i]};
		auto const wander{zone.noise > 0.0 ? zone.noise * heightmap::natural_noise(place.x, place.y, zone.noiseScale, borderChannel + static_cast<int>(i)) : 0.0};
		auto const past{spot->outside + wander - m_borders[i]};
		auto within{past < 0.0 ? 1.0 : 0.0};
		if (zone.feather > 0.0)
			within = 1.0 - smooth(past / zone.feather + 0.5);
		within = std::max(within, before);
		shares.push_back(within - before);
		before = within;
	}
	return shares;
}

double Strip::Growth(std::size_t const zone, glm::dvec2 const &place) const
{
	return Growth(zone, place, Shares(place));
}

double Strip::Growth(std::size_t const zone, glm::dvec2 const &place, std::vector<double> const &shares) const
{
	if (zone >= shares.size() || shares[zone] <= 0.0)
		return 0.0;
	auto const &about{m_zones[zone]};
	if (about.clumps <= 0.0)
		return shares[zone];
	auto const thick{smooth(0.5 + heightmap::natural_noise(place.x, place.y, about.clumpScale, clumpChannel + static_cast<int>(zone)))};
	return shares[zone] * (1.0 - about.clumps * (1.0 - thick));
}

std::uint64_t Strip::draw(std::size_t const zone, std::int64_t const x, std::int64_t const z, int const number) const
{
	auto state{mixed((static_cast<std::uint64_t>(m_seed) << 32) ^ (static_cast<std::uint64_t>(zone) << 8) ^ static_cast<std::uint64_t>(number))};
	state = mixed(state ^ static_cast<std::uint64_t>(x));
	return mixed(state ^ static_cast<std::uint64_t>(z));
}

Strip::Candidate Strip::candidateOf(std::size_t const zone, std::int64_t const x, std::int64_t const z, int const number) const
{
	auto state{draw(zone, x, z, number)};
	auto const spacing{m_zones[zone].spacing};
	Candidate candidate;
	candidate.at.x = (static_cast<double>(x) + unit(state)) * spacing;
	candidate.at.y = (static_cast<double>(z) + unit(state)) * spacing;
	candidate.rank = unit(state);
	return candidate;
}

bool Strip::grows(std::size_t const zone, Candidate const &candidate) const
{
	// the cheap test first: the share is 1 at most
	return candidate.rank < m_taken[zone] && candidate.rank < m_taken[zone] * Growth(zone, candidate.at);
}

bool Strip::crowded(std::size_t const zone, std::int64_t const x, std::int64_t const z, int const number, Candidate const &candidate) const
{
	auto const spacing{m_zones[zone].spacing};
	// the squares are as wide as the spacing, so what's nearer than it lies in the ones around
	for (int place = 0; place < 9 * candidatesPerCell; ++place)
	{
		auto const cell{place / candidatesPerCell};
		auto const other{place % candidatesPerCell};
		if (cell == 4 && other == number)
			continue; // itself
		auto const rival{candidateOf(zone, x + cell % 3 - 1, z + cell / 3 - 1, other)};
		if (rival.rank < candidate.rank && glm::distance(rival.at, candidate.at) < spacing && grows(zone, rival))
			return true;
	}
	return false;
}

void Strip::plantCell(std::size_t const zone, std::int64_t const x, std::int64_t const z, std::vector<Plant> &out) const
{
	for (int number = 0; number < candidatesPerCell; ++number)
	{
		auto const candidate{candidateOf(zone, x, z, number)};
		if (false == grows(zone, candidate) || crowded(zone, x, z, number, candidate))
			continue;
		Plant plant;
		plant.cellX = x;
		plant.cellZ = z;
		plant.candidate = number;
		plant.zone = zone;
		plant.at = candidate.at;
		auto state{~draw(zone, x, z, number)};
		plant.pick = unit(state);
		plant.turn = unit(state);
		plant.size = unit(state);
		out.push_back(plant);
	}
}

std::vector<Plant> Strip::Plants(glm::dvec2 const &low, glm::dvec2 const &high) const
{
	std::vector<Plant> plants;
	for (std::size_t zone = 0; zone < m_zones.size(); ++zone)
	{
		if (m_taken[zone] <= 0.0)
			continue;
		auto const spacing{m_zones[zone].spacing};
		for (auto z = cellOf(low.y, spacing); z <= cellOf(high.y, spacing); ++z)
			for (auto x = cellOf(low.x, spacing); x <= cellOf(high.x, spacing); ++x)
				plantCell(zone, x, z, plants);
	}
	std::erase_if(plants, [&low, &high](Plant const &plant) { return plant.at.x < low.x || plant.at.y < low.y || plant.at.x >= high.x || plant.at.y >= high.y; });
	return plants;
}

} // namespace verge
