/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "editor/editorPhotoSearch.hpp"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <functional>
#include <iterator>
#include <limits>
#include <mutex>
#include <optional>
#include <thread>
#include <utility>

namespace photo_search
{

namespace
{

constexpr double kAcross{128.0}; // m between the lines laid across the area to begin with
constexpr double kPart{240.0}; // m of a track a thread looks along at a time
constexpr int kFirstLines{24}; // of so many lines one goes first, for the tracks which run through
constexpr int kRoundsAround{8};
constexpr int kRoundsAlong{4};
constexpr int kRoundsStraight{4};
constexpr std::size_t kOpenLine{4}; // tracks at most in an area with no station: the two of the line and what lies between and beside
constexpr int kUsualShape{1}; // of photo_lay::shapes()
std::vector const kLikelyShapes{0, 1, 4, 6, 8};
std::vector const kCrossoverRatios{8.8, 9.2, 11.7, 12.4};
std::vector<photo_auto::slip_pattern> const kSlips{{9.0, 190.0, 17.0}, {6.6, 190.0, 17.0}, {4.444, 0.0, 11.0}};

struct part
{
	int track{0};
	double from{0.0};
};

class search
{
  public:
	search(photo_follow::photo_source const &Photo, area const &Area, settings const &Settings, progress const &Progress);
	photo_lay::found run();

  private:
	bool stopped() const { return m_settings.stopped && m_settings.stopped(); }
	bool going_on(double const Done)
	{
		if (stopped())
			m_stopped = true;
		// a station gone through once more: never back
		m_done = std::max(m_done, Done);
		if (m_progress && false == m_progress(m_done))
			m_stopped = true;
		return false == m_stopped;
	}
	void on_threads(std::size_t Count, std::function<void(std::size_t)> const &Work) const;
	template <typename Found> std::vector<Found> gathered(std::size_t Count, std::function<std::vector<Found>(std::size_t)> const &Work) const;
	std::vector<part> parts(std::size_t First) const;
	bool follow(std::vector<photo_auto::seed> const &Seeds);
	void across();
	void around(std::size_t First = 0);
	void beside();
	bool along_vehicles();
	void clean();
	std::vector<photo_auto::slip> free_slips();
	void main_of(photo_auto::slip &Slip) const;
	std::vector<photo_auto::slip> slips();
	void crossovers();
	std::vector<photo_auto::turnout> turnouts(std::vector<photo_auto::slip> const &Slips) const;

	area m_area;
	settings m_settings;
	progress const &m_progress;
	bool m_stopped{false};
	double m_done{0.0};
	photo_auto::finder m_finder;
	std::vector<trace_station::turnout_shape> m_shapes{photo_lay::shapes()};
};

search::search(photo_follow::photo_source const &Photo, area const &Area, settings const &Settings, progress const &Progress)
    : m_area{Area}, m_settings{Settings}, m_progress{Progress},
      // with no photo once it's stopped a track being followed ends there
      m_finder{[this, Photo, Area](glm::dvec2 const &Centre, double const Half) { return Area.holds(Centre) && false == stopped() ? Photo(Centre, Half) : photo_snap::raster{}; }, Settings.rails}
{
}

void search::on_threads(std::size_t const Count, std::function<void(std::size_t)> const &Work) const
{
	std::atomic<std::size_t> next{0};
	std::vector<std::jthread> threads;
	for (int i = 0; i < std::max(1, m_settings.threads); ++i)
		threads.emplace_back([this, &next, &Work, Count] {
			for (auto k{next++}; k < Count && false == stopped(); k = next++)
				Work(k);
		});
}

// what the threads found, in the order of the work, whichever was done first
template <typename Found> std::vector<Found> search::gathered(std::size_t const Count, std::function<std::vector<Found>(std::size_t)> const &Work) const
{
	std::vector<std::vector<Found>> each(Count);
	on_threads(Count, [&each, &Work](std::size_t const Index) { each[Index] = Work(Index); });
	std::vector<Found> result;
	for (auto &one : each)
		result.insert(result.end(), one.begin(), one.end());
	std::ranges::stable_sort(result, std::ranges::greater{}, &Found::strength);
	return result;
}

std::vector<part> search::parts(std::size_t const First) const
{
	std::vector<part> result;
	auto const &tracks{m_finder.tracks()};
	for (auto i{First}; i < tracks.size(); ++i)
		for (int k = 0; k * kPart < tracks[i].length(); ++k)
			result.push_back({static_cast<int>(i), k * kPart});
	return result;
}

bool search::follow(std::vector<photo_auto::seed> const &Seeds)
{
	auto any{false};
	for (auto const &seed : Seeds)
		any = (false == stopped() && m_finder.follow(seed)) || any;
	return any;
}

// lines across the area both ways, as tracks may run either; a few first for the tracks which run through, then the rest by them
void search::across()
{
	std::vector<std::pair<glm::dvec2, glm::dvec2>> lines;
	auto const size{m_area.high - m_area.low};
	auto const lay = [this, &lines, &size](int const Across, int const Along) {
		auto const columns{std::max(1, static_cast<int>(std::ceil(size[Across] / kAcross)))};
		auto const rows{std::max(1, static_cast<int>(std::ceil(size[Along] / (2.0 * kAcross))))};
		for (int i = 0; i < columns; ++i)
			for (int j = 0; j < rows; ++j)
			{
				auto from{m_area.low};
				from[Across] += (i + 0.5) * size[Across] / columns;
				from[Along] += j * size[Along] / rows;
				auto to{from};
				to[Along] += size[Along] / rows;
				lines.emplace_back(from, to);
			}
	};
	lay(0, 1);
	lay(1, 0);
	for (auto const first : {true, false})
	{
		follow(gathered<photo_auto::seed>(lines.size(), [this, &lines, first](std::size_t const Index) { return (Index % kFirstLines == 0) == first ? m_finder.seeds_along(lines[Index].first, lines[Index].second) : std::vector<photo_auto::seed>{}; }));
		if (false == going_on(first ? 0.03 : 0.2))
			return;
	}
}

// beyond the open ends of the tracks and around them, as long as that finds more
void search::around(std::size_t const First)
{
	auto first{First};
	for (auto round = 0; round < kRoundsAround; ++round)
	{
		auto const count{m_finder.tracks().size()};
		if (first >= count || false == going_on(0.2 + 0.03 * round))
			break;
		auto const own_parts{parts(first)};
		auto const ends{count - first};
		auto const from{first};
		first = count;
		follow(gathered<photo_auto::seed>(ends + own_parts.size(), [this, &own_parts, ends, from](std::size_t const Index) {
			if (Index < ends)
				return m_finder.seeds_beyond(static_cast<int>(from + Index));
			auto const &one{own_parts[Index - ends]};
			return m_finder.seeds_around(one.track, one.from, one.from + kPart);
		}));
	}
	m_finder.cut_led();
}

void search::beside()
{
	auto const own_parts{parts(0)};
	follow(gathered<photo_auto::seed>(own_parts.size(), [this, &own_parts](std::size_t const Index) {
		auto const &one{own_parts[Index]};
		return m_finder.seeds_beside(one.track, one.from, one.from + kPart);
	}));
}

// beyond the open ends along the vehicles standing there, in rounds; then by the rails beyond those. true: more tracks were found there
bool search::along_vehicles()
{
	auto ends{m_finder.open_ends()};
	for (auto round = 0; round < kRoundsAlong; ++round)
	{
		if (ends.empty())
			break;
		std::vector<std::vector<photo_follow::point>> rows(ends.size());
		on_threads(ends.size(), [this, &rows, &ends](std::size_t const Index) { rows[Index] = m_finder.vehicles_beyond(ends[Index].first, ends[Index].second); });
		std::vector<std::pair<int, bool>> further;
		for (std::size_t i = 0; i < ends.size(); ++i)
			if (m_finder.go_along(ends[i].first, ends[i].second, rows[i]))
				further.push_back(ends[i]);
		ends = further;
	}
	std::vector<photo_auto::seed> seeds;
	for (int i = 0; i < static_cast<int>(m_finder.tracks().size()); ++i)
		if (auto const &axis{m_finder.tracks()[i].axis}; axis.front().vehicle || axis.back().vehicle)
			std::ranges::copy(m_finder.seeds_beyond(i), std::back_inserter(seeds));
	std::ranges::stable_sort(seeds, std::ranges::greater{}, &photo_auto::seed::strength);
	return follow(seeds);
}

// what's no track taken out, the pieces of one track put together, the tracks led straight on over their turnouts
void search::clean()
{
	m_finder.cut_led();
	m_finder.forget_unseen();
	m_finder.forget_fields();
	m_finder.cut_crossing();
	m_finder.cut_blind();
	for (auto round = 0; round < kRoundsStraight; ++round)
	{
		auto const connected{m_finder.connect()};
		auto const exchanged{m_finder.straighten(m_shapes, kUsualShape)};
		auto const trimmed{m_finder.trim_beside()};
		if (connected == 0 && exchanged == 0 && trimmed == 0)
			break;
	}
	if (m_finder.part_merged() > 0)
		m_finder.straighten(m_shapes, kUsualShape);
	m_finder.judge_crossovers(m_shapes);
}

// the track a slip lies on: the nearest one running its way
void search::main_of(photo_auto::slip &Slip) const
{
	auto nearest{std::numeric_limits<double>::max()};
	auto const &tracks{m_finder.tracks()};
	for (int i = 0; i < static_cast<int>(tracks.size()); ++i)
		for (auto const &point : tracks[i].axis)
			if (auto const off{glm::distance(point.position, Slip.middle)}; off < nearest && std::abs(glm::dot(point.direction, Slip.way)) > 0.9985)
			{
				nearest = off;
				Slip.main = i;
			}
}

// the slips where two tracks meet at an angle, the tracks led through them
std::vector<photo_auto::slip> search::free_slips()
{
	auto const places{m_finder.meeting_places()};
	auto const seen{gathered<photo_auto::slip>(places.size(), [this, &places](std::size_t const Index) {
		auto const slip{m_finder.slip_near(places[Index], kSlips)};
		return slip.has_value() ? std::vector{*slip} : std::vector<photo_auto::slip>{};
	})};
	std::vector<photo_auto::slip> result;
	for (auto slip : seen)
		if (std::ranges::none_of(result, [&slip](photo_auto::slip const &Other) { return glm::distance(Other.middle, slip.middle) < 20.0; }) && m_finder.lead_through(slip))
			result.push_back(slip);
	for (auto &slip : result)
		main_of(slip);
	return result;
}

std::vector<photo_auto::slip> search::slips()
{
	auto const led{m_settings.slips ? free_slips() : std::vector<photo_auto::slip>{}};
	auto result{gathered<photo_auto::slip>(m_finder.tracks().size(), [this](std::size_t const Index) { return m_finder.slips(static_cast<int>(Index), kSlips); })};
	result.insert(result.end(), led.begin(), led.end());
	return m_finder.cut_at(result);
}

void search::crossovers()
{
	auto const own_parts{parts(0)};
	auto const seen{gathered<photo_auto::crossover>(own_parts.size(), [this, &own_parts](std::size_t const Index) {
		auto const &one{own_parts[Index]};
		return m_finder.crossovers(one.track, one.from, one.from + kPart, kCrossoverRatios);
	})};
	std::vector<photo_auto::crossover> once;
	for (auto const &one : seen)
		if (std::ranges::none_of(once, [&one](photo_auto::crossover const &Other) { return glm::distance(Other.middle, one.middle) < 25.0; }))
			once.push_back(one);
	std::vector<std::optional<photo_auto::crossover>> sure(once.size());
	on_threads(once.size(), [this, &sure, &once](std::size_t const Index) { sure[Index] = m_finder.judged(once[Index], m_shapes); });
	for (auto const &one : sure)
		if (one.has_value())
			m_finder.add(*one);
}

std::vector<photo_auto::turnout> search::turnouts(std::vector<photo_auto::slip> const &Slips) const
{
	auto result{photo_auto::finder::off_slips(m_finder.turnouts(m_shapes, kUsualShape), Slips)};
	on_threads(result.size(), [this, &result](std::size_t const Index) { result[Index] = m_finder.by_blades(result[Index], m_shapes, kLikelyShapes); });
	std::erase_if(result, [](photo_auto::turnout const &Turnout) { return Turnout.doubtful; });
	m_finder.part_turnouts(result, m_shapes, kLikelyShapes);
	return result;
}

photo_lay::found search::run()
{
	// so many tracks run into a station alone: it's gone through at once
	auto const open_line{false == m_settings.seeds.empty() && m_settings.seeds.size() <= kOpenLine};
	if (open_line)
		follow(m_settings.seeds);
	else
		across();
	if (going_on(0.2))
		around();
	// a station may have tracks far from the ones which run through it
	if (auto const known{m_finder.tracks().size()}; open_line && known > kOpenLine && going_on(0.3))
	{
		across();
		around(known);
	}
	if (going_on(0.45))
		beside();
	for (auto round = 0; round < 2; ++round)
		if (false == going_on(0.55 + 0.1 * round) || false == along_vehicles())
			break;
	if (false == going_on(0.7))
		return {};
	m_finder.lean_back();
	clean();
	if (false == going_on(0.75))
		return {};
	photo_lay::found result;
	result.slips = slips();
	if (false == going_on(0.9))
		return {};
	crossovers();
	result.turnouts = turnouts(result.slips);
	result.tracks = m_finder.tracks();
	return going_on(1.0) ? result : photo_lay::found{};
}

} // namespace

photo_lay::found find(photo_follow::photo_source const &Photo, area const &Area, settings const &Settings, progress const &Progress)
{
	return search{Photo, Area, Settings, Progress}.run();
}

} // namespace photo_search
