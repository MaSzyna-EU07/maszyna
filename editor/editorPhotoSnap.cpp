/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "editor/editorPhotoSnap.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <numbers>
#include <ranges>

#include "utilities/stepped.h"

namespace photo_snap
{

namespace
{

constexpr double pi{std::numbers::pi};
constexpr double missing{std::numeric_limits<double>::quiet_NaN()};

// the rails are seen a little further apart than their axes: the shadow beside each, the edge of the sleepers. Looked for from this
// share of the rail spacing to that one
constexpr double kRailsLeast{0.92};
constexpr double kRailsMost{1.2};
constexpr int kRailsSteps{6};
// the two rails alike: the stronger one standing more than three times above the weaker takes the rest off the response, so that a
// strong line on one side, the edge of a platform or a road, beside anything faint on the other doesn't pass for a track; within that
// the pixels a rail falls into make one of them fainter
constexpr double kAlike{3.0};
// the response a clear axis has: no other peak beside it, within the reach of its rails, more than this share of it. A strip with a
// platform, a shadow or ballast of many hues along it answers with peaks all over, none of them the axis
constexpr double kClear{0.7};
// the axis at the cursor and a few metres either way agrees within this, metres, or it isn't one
constexpr double kAgree{0.2};
// m a pixel the heads of the rails show on a photo of, light where they shine
constexpr double kShownHeads{0.12};
// the response to the rails at least this many grey levels: a smooth field shows its noise only, however little that is
constexpr double kLeastResponse{2.0};
// the spread of the response along a strip at least this, in grey levels: a field of one grey doesn't make a track of a speck
constexpr double kLeastSpread{0.75};
// metres the strip is averaged along either side of the cursor, and the parts of it either side the way it runs is checked with
constexpr double kAlong{5.0};
constexpr double kCheckAt{3.0};
constexpr double kCheckAlong{2.5};
// two tracks stand this far apart at least: the response within this of a stronger one is a part of it
constexpr double kApart{1.0};
// of the tracks standing out near the cursor, one less than half as strong as the strongest is a speck beside it
constexpr double kWeaker{0.5};
// two tracks either side of the cursor, one no more than this further than the other: which the cursor is at is a guess
constexpr double kAsNear{0.6};
// the axis is known no better than this, metres: the photo is laid onto the world within a few centimetres at best
constexpr double kLeastSigma{0.03};
constexpr double kBlurredSigma{0.06}; // on the standard photo, the head and its shadow in one

glm::dvec2 turned(double const Angle)
{
	return {std::sin(Angle), std::cos(Angle)};
}

// square to the way, to its right as the plan is looked at from above with z up: (z, -x)
glm::dvec2 across_of(glm::dvec2 const &Way)
{
	return {Way.y, -Way.x};
}

struct statistics
{
	double middle{0.0};
	double spread{1.0};
};

// the median and the spread about it (the median of the departures, as a sigma) of the values which are numbers
statistics statistics_of(std::vector<double> const &Values)
{
	std::vector<double> numbers;
	numbers.reserve(Values.size());
	for (auto const value : Values)
		if (false == std::isnan(value))
			numbers.push_back(value);
	statistics result;
	if (numbers.empty())
		return result;
	auto const median = [](std::vector<double> &Of) {
		auto const middle{Of.begin() + static_cast<std::ptrdiff_t>(Of.size() / 2)};
		std::ranges::nth_element(Of, middle);
		return *middle;
	};
	result.middle = median(numbers);
	for (auto &value : numbers)
		value = std::abs(value - result.middle);
	result.spread = std::max(kLeastSpread, 1.4826 * median(numbers));
	return result;
}

struct strip
{
	std::vector<double> response;
	statistics stats;
	double across{0.05};
	double half{4.5};
	// the offset of the point at the index
	double offset(std::size_t const Index) const { return -half + static_cast<double>(Index) * across; }
	double strength(std::size_t const Index) const { return (response[Index] - stats.middle) / stats.spread; }
};

struct sampling
{
	double across{0.05};
	double half{4.5};
	double along{0.2};
	double smooth{0.1};
	double rails{1.5};
	int lines{0}; // the rails lighter (1), darker (-1) than beside them, or either (0)
};

strip read_strip(raster const &Photo, glm::dvec2 const &Through, glm::dvec2 const &Way, double const Length, sampling const &Sampling)
{
	strip result;
	result.across = Sampling.across;
	// the profile is read at whole steps either side of the middle
	result.half = static_cast<double>(std::lround(Sampling.half / Sampling.across)) * Sampling.across;
	result.response = response(profile(Photo, Through, Way, Sampling.half, Sampling.across, Length, Sampling.along), Sampling.across, Sampling.rails, Sampling.smooth, Sampling.lines);
	result.stats = statistics_of(result.response);
	return result;
}

// the strongest response within the reach of the middle of the strip, in the spread of the strip
double best_within(strip const &Strip, double const Reach)
{
	auto best{-std::numeric_limits<double>::infinity()};
	for (std::size_t i = 0; i < Strip.response.size(); ++i)
		if (std::abs(Strip.offset(i)) <= Reach && false == std::isnan(Strip.response[i]) && Strip.response[i] >= kLeastResponse)
			best = std::max(best, Strip.strength(i));
	return best;
}

// the offset of the peak at the index, between the samples: the vertex of the parabola through it and the two beside
double peak_offset(strip const &Strip, std::size_t const Index)
{
	auto const offset{Strip.offset(Index)};
	if (Index == 0 || Index + 1 >= Strip.response.size())
		return offset;
	auto const before{Strip.response[Index - 1]};
	auto const at{Strip.response[Index]};
	auto const after{Strip.response[Index + 1]};
	if (std::isnan(before) || std::isnan(after))
		return offset;
	auto const curvature{before - 2.0 * at + after};
	if (curvature >= -1e-12)
		return offset;
	return offset + std::clamp(0.5 * (before - after) / curvature, -0.5, 0.5) * Strip.across;
}

// no stronger response within so many points of the one at the index; of two alike the first one is taken
bool highest_about(std::vector<double> const &Response, std::ptrdiff_t const Index, std::ptrdiff_t const Apart)
{
	auto const last{std::min(static_cast<std::ptrdiff_t>(Response.size()) - 1, Index + Apart)};
	for (auto j = std::max<std::ptrdiff_t>(0, Index - Apart); j <= last; ++j)
		if (Response[j] > Response[Index] || (Response[j] == Response[Index] && j < Index))
			return false;
	return true;
}

// the peaks of the response standing out of the strip as much as asked: their index, the strongest within kApart of each alone
std::vector<std::size_t> peaks_of(strip const &Strip, double const Reach, double const Strength)
{
	std::vector<std::size_t> result;
	auto const apart{static_cast<std::ptrdiff_t>(std::lround(kApart / Strip.across))};
	auto const count{static_cast<std::ptrdiff_t>(Strip.response.size())};
	for (std::ptrdiff_t i = 0; i < count; ++i)
	{
		auto const value{Strip.response[i]};
		if (std::isnan(value) || value < kLeastResponse || std::abs(Strip.offset(i)) > Reach || Strip.strength(i) < Strength)
			continue;
		if (highest_about(Strip.response, i, apart))
			result.push_back(static_cast<std::size_t>(i));
	}
	return result;
}

// the peak of the strip nearest to the offset, within the reach of it, standing out as much as asked; none: NaN
double peak_near(strip const &Strip, double const Offset, double const Reach, double const Strength)
{
	auto best{missing};
	auto value{-std::numeric_limits<double>::infinity()};
	for (std::size_t i = 0; i < Strip.response.size(); ++i)
	{
		auto const at{Strip.response[i]};
		if (std::isnan(at) || at < kLeastResponse || std::abs(Strip.offset(i) - Offset) > Reach || Strip.strength(i) < Strength || at <= value)
			continue;
		value = at;
		best = peak_offset(Strip, i);
	}
	return best;
}


} // namespace

bool raster::sample(glm::dvec2 const &Point, float &Grey) const
{
	if (width < 2 || height < 2 || step <= 0.0)
		return false;
	auto const u{(Point.x - origin.x) / step};
	auto const v{(Point.y - origin.y) / step};
	if (u < 0.0 || v < 0.0 || u > width - 1 || v > height - 1)
		return false;
	auto const column{std::min(static_cast<int>(u), width - 2)};
	auto const row{std::min(static_cast<int>(v), height - 2)};
	auto const fu{static_cast<float>(u - column)};
	auto const fv{static_cast<float>(v - row)};
	auto const *line{values.data() + static_cast<std::size_t>(row) * width + column};
	auto const a{line[0]};
	auto const b{line[1]};
	auto const c{line[width]};
	auto const d{line[width + 1]};
	if (std::isnan(a) || std::isnan(b) || std::isnan(c) || std::isnan(d))
		return false;
	Grey = (a * (1.0f - fu) + b * fu) * (1.0f - fv) + (c * (1.0f - fu) + d * fu) * fv;
	return true;
}

std::vector<double> profile(raster const &Photo, glm::dvec2 const &Through, glm::dvec2 const &Direction, double const Half, double const Across, double const Length, double const Along)
{
	auto const way{glm::normalize(Direction)};
	auto const side{across_of(way)};
	auto const count{static_cast<int>(std::lround(Half / Across))};
	auto const steps{std::max(1, static_cast<int>(std::lround(Length / Along)))};
	std::vector<double> result;
	result.reserve(2 * count + 1);
	for (int i = -count; i <= count; ++i)
	{
		auto const base{Through + side * (i * Across)};
		double sum{0.0};
		int taken{0};
		for (int j = -steps; j <= steps; ++j)
		{
			float grey;
			if (Photo.sample(base + way * (j * Along), grey))
			{
				sum += grey;
				++taken;
			}
		}
		// most of the strip there: what's missing at its ends doesn't move the average much
		result.push_back(taken * 5 >= (2 * steps + 1) * 3 ? sum / taken : missing);
	}
	return result;
}

namespace
{

// the values about the index weighed, the weights as many either side of it; NaN where one of them is missing
double weighed_about(std::vector<double> const &Values, std::vector<double> const &Weights, std::ptrdiff_t const Index)
{
	auto const count{static_cast<std::ptrdiff_t>(Weights.size())};
	auto const first{Index - count / 2};
	if (first < 0 || first + count > static_cast<std::ptrdiff_t>(Values.size()))
		return missing;
	double sum{0.0};
	double weight{0.0};
	for (std::ptrdiff_t k = 0; k < count; ++k)
	{
		if (std::isnan(Values[first + k]))
			return missing;
		sum += Weights[k] * Values[first + k];
		weight += Weights[k];
	}
	return sum / weight;
}

// a profile smoothed, and its ridges (above 0) and furrows
struct relief
{
	std::vector<double> smoothed;
	std::vector<double> ridge;
};

// smoothed over the width of a rail and the pixels it's drawn in
relief relief_of(std::vector<double> const &Profile, double const Across, double const Smooth)
{
	auto const count{static_cast<std::ptrdiff_t>(Profile.size())};
	auto const radius{std::max<std::ptrdiff_t>(1, static_cast<std::ptrdiff_t>(std::ceil(3.0 * Smooth / Across)))};
	std::vector<double> weights;
	for (auto k = -radius; k <= radius; ++k)
		weights.push_back(std::exp(-0.5 * std::pow(static_cast<double>(k) * Across / Smooth, 2.0)));
	std::vector smoothed(Profile.size(), missing);
	for (std::ptrdiff_t i = 0; i < count; ++i)
		smoothed[i] = weighed_about(Profile, weights, i);
	// the ridge, or the furrow, at each point: minus the second derivative, in grey levels over the width smoothed
	std::vector ridge(Profile.size(), missing);
	for (std::ptrdiff_t i = 1; i + 1 < count; ++i)
		if (false == std::isnan(smoothed[i - 1]) && false == std::isnan(smoothed[i]) && false == std::isnan(smoothed[i + 1]))
			ridge[i] = -(smoothed[i - 1] - 2.0 * smoothed[i] + smoothed[i + 1]) / (Across * Across) * Smooth * Smooth;
	return {std::move(smoothed), std::move(ridge)};
}

// how two rails so many points either side of the index answer: ridges, or furrows, alike; NaN where one of them isn't there
double pair_at(relief const &Relief, std::ptrdiff_t const Index, std::ptrdiff_t const Off, int const Lines)
{
	auto const &smoothed{Relief.smoothed};
	if (Index - Off < 0 || Index + Off >= static_cast<std::ptrdiff_t>(smoothed.size()))
		return missing;
	auto const left{Relief.ridge[Index - Off]};
	auto const right{Relief.ridge[Index + Off]};
	if (std::isnan(left) || std::isnan(right))
		return missing;
	// the weaker of the two where they're alike, less by how much the stronger stands above it: an edge beside a field of one grey, a
	// road, has a line on its side alone
	auto const weak{std::min(std::abs(left), std::abs(right))};
	auto const strong{std::max(std::abs(left), std::abs(right))};
	// dark rails on the standard photo have the sleepers lighter between them: a dark band, the ballast between two tracks along the beds
	// of their sleepers, has its edges darker too, but nothing lighter between them
	auto const between{Lines >= 0 || (false == std::isnan(smoothed[Index]) && false == std::isnan(smoothed[Index - Off]) && false == std::isnan(smoothed[Index + Off]) &&
	                                  smoothed[Index] > 0.5 * (smoothed[Index - Off] + smoothed[Index + Off]))};
	auto const alike{left * right > 0.0 && (Lines == 0 || (Lines > 0) == (left > 0.0)) && between};
	return alike ? 2.0 * weak - std::max(0.0, strong - kAlike * weak) : -2.0 * weak;
}

} // namespace

std::vector<double> response(std::vector<double> const &Profile, double const Across, double const Rails, double const Smooth, int const Lines)
{
	auto const relief{relief_of(Profile, Across, Smooth)};
	// two rails: ridges, or furrows, alike on either side, half the rail spacing off
	std::array<std::ptrdiff_t, kRailsSteps> offs{};
	for (int k = 0; k < kRailsSteps; ++k)
		offs[k] = std::lround(0.5 * Rails * (kRailsLeast + (kRailsMost - kRailsLeast) * k / (kRailsSteps - 1)) / Across);
	std::vector result(Profile.size(), missing);
	for (std::size_t i = 0; i < result.size(); ++i)
		for (auto const off : offs)
			if (auto const value{pair_at(relief, static_cast<std::ptrdiff_t>(i), off, Lines)}; std::isnan(result[i]) || value > result[i])
				result[i] = value;
	return result;
}

namespace
{

// --- the heads of the rails and the sleepers, on the 4K photo ---

// the dark line of a rail is the shadow it throws and its shaded side: the head lies this far from the middle of it, on the sunny side
constexpr double kHeadFrom{0.07};
constexpr double kHeadTo{0.23};
constexpr double kHeadUsual{0.14};
constexpr double kBlurredOff{0.06};
// the sleepers: the spacing looked for, their length seen
constexpr double kSleepersLeast{0.50};
constexpr double kSleepersMost{0.72};
constexpr double kSleeperShort{2.3};
constexpr double kSleeperLong{2.8};
// the rhythm of the sleepers in grey levels at least, to tell anything by it
constexpr double kRhythm{4.0};
constexpr double kRhythmBlurred{1.5}; // on the standard photo
// m the middle of the sleepers may lie off the one between the rails, or their shadows
constexpr double kOffSleepers{0.32};
// rails with no sleepers seen under them, as in concrete, stand out this much at least
constexpr double kAlone{8.0};

// the photo turned so that the track runs up it: rows along the way, columns across it, around the point
struct turned_patch
{
	double half{0.0};
	double across{0.02};
	double along{0.06};
	int columns{0};
	int rows{0};
	std::vector<float> grey; // NaN where the photo has nothing
	float at(int const Column, int const Row) const { return grey[static_cast<std::size_t>(Row) * columns + Column]; }
	double offset(int const Column) const { return -half + Column * across; }
	int column(double const Offset) const { return std::clamp(static_cast<int>(std::lround((Offset + half) / across)), 0, columns - 1); }
};

turned_patch turned_around(raster const &Photo, glm::dvec2 const &Through, glm::dvec2 const &Way, double const Half, double const Across, double const Length, double const Along)
{
	turned_patch patch;
	auto const count{static_cast<int>(std::lround(Half / Across))};
	auto const steps{static_cast<int>(std::lround(Length / Along))};
	patch.half = count * Across;
	patch.across = Across;
	patch.along = Along;
	patch.columns = 2 * count + 1;
	patch.rows = 2 * steps + 1;
	patch.grey.assign(static_cast<std::size_t>(patch.columns) * patch.rows, std::numeric_limits<float>::quiet_NaN());
	auto const side{across_of(Way)};
	for (int row = 0; row < patch.rows; ++row)
		for (int column = 0; column < patch.columns; ++column)
			if (float grey; Photo.sample(Through + Way * ((row - steps) * Along) + side * ((column - count) * Across), grey))
				patch.grey[static_cast<std::size_t>(row) * patch.columns + column] = grey;
	return patch;
}

// the sleepers under the track: how strong their rhythm is left and right of its middle, in grey levels, and where the middle of them is
struct sleepers
{
	double left{0.0};
	double right{0.0};
	std::optional<double> middle; // m from the axis given, where both their ends are seen, a sleeper long
};

// the photo half as large, each pixel the mean of four
raster halved(raster const &Photo)
{
	raster result;
	result.width = Photo.width / 2;
	result.height = Photo.height / 2;
	result.step = 2.0 * Photo.step;
	result.origin = Photo.origin + glm::dvec2{0.5 * Photo.step};
	result.values.resize(static_cast<std::size_t>(result.width) * result.height);
	for (int row = 0; row < result.height; ++row)
	{
		auto const *upper{Photo.values.data() + static_cast<std::size_t>(2 * row) * Photo.width};
		auto const *lower{upper + Photo.width};
		auto *out{result.values.data() + static_cast<std::size_t>(row) * result.width};
		for (int column = 0; column < result.width; ++column)
			out[column] = 0.25f * (upper[2 * column] + upper[2 * column + 1] + lower[2 * column] + lower[2 * column + 1]);
	}
	return result;
}

// the end of the sleepers on a side: where their rhythm falls to a half of what it is outside of the rail; none where it goes on
std::optional<double> sleeper_end(turned_patch const &Patch, std::vector<double> const &Rhythm, int const Side, double const Inside)
{
	auto const at = [&](double const Off) { return Rhythm[Patch.column(Side * Off)]; };
	double top{0.0};
	for (auto const off : stepped(0.95, 1.25, Patch.across))
		top = std::max(top, at(off));
	auto const level{0.5 * top};
	if (level < 0.25 * Inside)
		return std::nullopt;
	for (auto const off : stepped(1.0, Patch.half - 0.35 - 1e-9, Patch.across))
	{
		auto const here{at(off)};
		auto const next{at(off + Patch.across)};
		if (here < level || next >= level)
			continue;
		for (auto const beyond : stepped(off + Patch.across, off + 0.3 - 1e-9, Patch.across))
			if (at(beyond) > 1.2 * level)
				return std::nullopt;
		return off + (here - level) / std::max(here - next, 1e-9) * Patch.across;
	}
	return std::nullopt;
}

// the mean grey of each column; none where the photo leaves out too much of one
std::vector<double> column_means(turned_patch const &Patch)
{
	std::vector means(Patch.columns, 0.0);
	for (int column = 0; column < Patch.columns; ++column)
	{
		int taken{0};
		for (int row = 0; row < Patch.rows; ++row)
			if (auto const grey{Patch.at(column, row)}; false == std::isnan(grey))
			{
				means[column] += grey;
				++taken;
			}
		if (taken * 5 < Patch.rows * 4)
			return {};
		means[column] /= taken;
	}
	return means;
}

// how much each row counts, the middle ones the most, and all of them together
struct row_weights
{
	std::vector<double> each;
	double sum{0.0};
	explicit row_weights(int const Rows) : each(Rows)
	{
		for (int row = 0; row < Rows; ++row)
		{
			each[row] = 0.5 - 0.5 * std::cos(2.0 * pi * (row + 1) / (Rows + 1));
			sum += each[row];
		}
	}
};

// the grey between the rails along the track, off the mean of each column
std::vector<double> between_rails(turned_patch const &Patch, std::vector<double> const &Means, row_weights const &Weights)
{
	auto const from{Patch.column(-0.5)};
	auto const to{Patch.column(0.5)};
	std::vector result(Patch.rows, 0.0);
	for (int row = 0; row < Patch.rows; ++row)
	{
		for (int column = from; column <= to; ++column)
			if (auto const grey{Patch.at(column, row)}; false == std::isnan(grey))
				result[row] += grey - Means[column];
		result[row] *= 2.0 * Weights.each[row] / (Weights.sum * (to - from + 1));
	}
	return result;
}

struct wave
{
	double strength{0.0};
	double spacing{0.6}; // m
	double phase{0.0};
};

// the strongest rhythm of a sleeper spacing in the grey along the track
wave strongest_wave(std::vector<double> const &Grey, double const Along)
{
	wave result;
	for (auto const d : stepped(kSleepersLeast, kSleepersMost, 0.005))
	{
		double c{0.0};
		double s{0.0};
		for (std::size_t row = 0; row < Grey.size(); ++row)
		{
			auto const angle{2.0 * pi * static_cast<double>(row) * Along / d};
			c += Grey[row] * std::cos(angle);
			s += Grey[row] * std::sin(angle);
		}
		if (auto const amplitude{std::hypot(c, s)}; amplitude > result.strength)
			result = {amplitude, d, std::atan2(s, c)};
	}
	return result;
}

// that rhythm at each offset across the track, in the phase of the middle
std::vector<double> rhythm_across(turned_patch const &Patch, std::vector<double> const &Means, row_weights const &Weights, wave const &Wave)
{
	std::vector raw(Patch.columns, 0.0);
	for (int row = 0; row < Patch.rows; ++row)
	{
		auto const here{2.0 * Weights.each[row] / Weights.sum * std::cos(2.0 * pi * row * Patch.along / Wave.spacing - Wave.phase)};
		for (int column = 0; column < Patch.columns; ++column)
			if (auto const grey{Patch.at(column, row)}; false == std::isnan(grey))
				raw[column] += (grey - Means[column]) * here;
	}
	auto result{raw};
	auto const wide{std::max(1, static_cast<int>(std::lround(0.05 / Patch.across)))};
	for (int column = wide; column + wide < Patch.columns; ++column)
	{
		double sum{0.0};
		for (int k = -wide; k <= wide; ++k)
			sum += raw[column + k];
		result[column] = sum / (2 * wide + 1);
	}
	return result;
}

// the middle of the sleepers, m from the axis given, where both their ends are seen, a sleeper long
std::optional<double> sleepers_middle(turned_patch const &Patch, std::vector<double> const &Rhythm, double const Inside)
{
	auto const right{sleeper_end(Patch, Rhythm, 1, Inside)};
	auto const left{sleeper_end(Patch, Rhythm, -1, Inside)};
	if (false == left.has_value() || false == right.has_value())
		return std::nullopt;
	auto const length{*left + *right};
	return length >= kSleeperShort && length <= kSleeperLong ? std::optional{0.5 * (*right - *left)} : std::nullopt;
}

sleepers sleepers_of(turned_patch const &Patch, double const Least)
{
	sleepers result;
	auto const means{column_means(Patch)};
	if (means.empty())
		return result;
	row_weights const weights{Patch.rows};
	auto const found{strongest_wave(between_rails(Patch, means, weights), Patch.along)};
	if (found.strength < Least)
		return result;
	auto const rhythm{rhythm_across(Patch, means, weights, found)};
	auto const mean = [&](double const From, double const To) {
		double sum{0.0};
		auto const last{Patch.column(To)};
		auto const first{Patch.column(From)};
		for (auto column = first; column <= last; ++column)
			sum += rhythm[column];
		return sum / (last - first + 1);
	};
	result.left = mean(-0.55, -0.15);
	result.right = mean(0.15, 0.55);
	result.middle = sleepers_middle(Patch, rhythm, found.strength);
	return result;
}

// how light the photo is in a thin line at each column: minus the second derivative of the grey below which two fifths of the column is,
// so that the sleepers, lighter than the ballast between them, don't tell
std::vector<double> light_lines(turned_patch const &Patch)
{
	constexpr double wide{0.045};
	std::vector level(Patch.columns, 0.0);
	std::vector<float> column_grey;
	for (int column = 0; column < Patch.columns; ++column)
	{
		column_grey.clear();
		for (int row = 0; row < Patch.rows; ++row)
			if (auto const grey{Patch.at(column, row)}; false == std::isnan(grey))
				column_grey.push_back(grey);
		if (column_grey.empty())
			return {};
		auto const middle{column_grey.begin() + static_cast<std::ptrdiff_t>(column_grey.size() * 2 / 5)};
		std::ranges::nth_element(column_grey, middle);
		level[column] = *middle;
	}
	auto const radius{static_cast<int>(std::ceil(4.0 * wide / Patch.across))};
	std::vector<double> kernel;
	double sum{0.0};
	double area{0.0};
	for (int k = -radius; k <= radius; ++k)
	{
		auto const x{k * Patch.across / wide};
		auto const bell{std::exp(-0.5 * x * x)};
		area += bell;
		kernel.push_back(bell * (1.0 - x * x));
		sum += kernel.back();
	}
	for (auto &value : kernel)
		value = (value - sum / static_cast<double>(kernel.size())) / area;
	std::vector result(Patch.columns, 0.0);
	for (int column = radius; column + radius < Patch.columns; ++column)
		for (int k = -radius; k <= radius; ++k)
			result[column] += kernel[k + radius] * level[column + k];
	return result;
}

// the axis between the heads of the two rails, m across from the one between their shadows, 0: the light line of the head lies along
// the dark one of its shadow, on the side of the sun. That side is told by the middle of the sleepers, by which side shows the lighter
// lines, and by the sun shining from the south, the more the more the track runs from west to east (the world's z is the north)
double heads_from_shadows(turned_patch const &Patch, glm::dvec2 const &Way, double const Rails, std::optional<double> const &Sleepers)
{
	auto const lines{light_lines(Patch)};
	if (lines.empty())
		return 0.0;
	auto const at = [&](double const Off) { return lines[Patch.column(Off)]; };
	// the shadows once more: the middle of the darkest pair within a few centimetres
	double shadows{0.0};
	double darkest{-1.0};
	for (auto const off : stepped(-0.12, 0.1201, 0.01))
		if (auto const dark{std::min(-at(off - 0.5 * Rails), -at(off + 0.5 * Rails))}; dark > darkest)
		{
			darkest = dark;
			shadows = off;
		}
	struct side
	{
		double light{0.0};
		double off{kHeadUsual};
	};
	std::array<side, 2> sides;
	for (int k = 0; k < 2; ++k)
		for (auto const off : stepped(kHeadFrom, kHeadTo, 0.005))
		{
			auto const there{shadows + (k == 0 ? -off : off)};
			if (auto const light{std::max(0.0, at(there - 0.5 * Rails)) + std::max(0.0, at(there + 0.5 * Rails))}; light > sides[k].light)
				sides[k] = {light, off};
		}
	auto const north{across_of(Way).y};
	auto lean{-1.5 * north};
	if (Sleepers.has_value())
		lean += std::clamp((*Sleepers - shadows) / 0.05, -3.0, 3.0);
	lean += 0.5 * std::clamp(std::log2((sides[1].light + 0.5) / (sides[0].light + 0.5)), -2.0, 2.0);
	auto const &chosen{sides[lean > 0.0 ? 1 : 0]};
	// the lighter line at the very end of what's looked through is something else beside the rail
	auto const off{chosen.light < 0.5 || chosen.off <= kHeadFrom || chosen.off >= kHeadTo - 0.005 ? kHeadUsual : chosen.off};
	return shadows + (lean > 0.0 ? off : -off);
}

// two more rails between the two of the track, as the guard rails of a bridge lie: a dark line inside of each, as far from it on
// either side
bool guard_rails_in(turned_patch const &Patch, double const Rails)
{
	auto const lines{light_lines(Patch)};
	if (lines.empty())
		return false;
	auto const dark_at = [&](double const Off) { return -lines[Patch.column(Off)]; };
	auto const beside{stepped(-0.12, 0.1201, 0.02)};
	auto rails{0.0};
	for (auto const off : beside)
		rails = std::max(rails, std::min(dark_at(off - 0.5 * Rails), dark_at(off + 0.5 * Rails)));
	auto inner{0.0};
	for (auto const in : stepped(0.24, 0.46, 0.02))
		for (auto const off : beside)
			inner = std::max(inner, std::min(dark_at(off - 0.5 * Rails + in), dark_at(off + 0.5 * Rails - in)));
	return inner > 0.45 * rails && inner > 1.0;
}

// an axis standing out of the photo at a way looked along
struct candidate
{
	double angle{0.0};
	double offset{0.0}; // m across from the cursor
	double strength{0.0};
	double score{0.0};  // the strength counted up to a clear one, less the farther from the cursor
};

double wrapped_apart(double const A, double const B)
{
	auto const apart{std::fmod(std::abs(A - B), pi)};
	return std::min(apart, pi - apart);
}

double score_of(double const Strength, double const Offset, double const Near)
{
	return std::min(Strength, 12.0) * (0.25 + 0.75 * std::exp(-0.5 * std::pow(Offset / Near, 2.0)));
}

// the axes the photo shows about the cursor at the angles given, each once: the best way of those about the same place
std::vector<candidate> axes_at(raster const &Photo, glm::dvec2 const &Cursor, std::vector<double> const &Angles, sampling const &Sampling, double const Length, settings const &Settings, double const Strength)
{
	std::vector<candidate> all;
	for (auto const angle : Angles)
	{
		auto const read{read_strip(Photo, Cursor, turned(angle), Length, Sampling)};
		for (auto const peak : peaks_of(read, Settings.reach + Settings.rails + 0.2, Strength))
		{
			auto const strength{read.strength(peak)};
			auto const offset{read.offset(peak)};
			auto &one{all.emplace_back()};
			one.angle = angle;
			one.offset = offset;
			one.strength = strength;
			one.score = score_of(strength, offset, Settings.near_by);
		}
	}
	std::ranges::sort(all, std::ranges::greater{}, &candidate::strength);
	std::vector<candidate> kept;
	for (auto const &one : all)
		if (std::ranges::none_of(kept, [&one](candidate const &Other) {
			    // the offset turns its sign with the way turned by half a turn
			    auto const turned_round{std::abs(one.angle - Other.angle) > 0.5 * pi};
			    return wrapped_apart(one.angle, Other.angle) < 4.5 * pi / 180.0 && std::abs(one.offset - (turned_round ? -Other.offset : Other.offset)) < 0.6;
		    }))
			kept.push_back(one);
	std::ranges::sort(kept, std::ranges::greater{}, &candidate::score);
	return kept;
}

struct looked_at
{
	bool found{false};
	glm::dvec2 through{0.0};
	glm::dvec2 way{0.0, 1.0};
	double strength{0.0};
	bool guard_rails{false};
	bool sleepers{false}; // their rhythm seen under it
	double evidence{0.0}; // the response in grey levels, less where the sleepers lie under one rail alone: told against the axes beside
};

// the candidate read closer: its way and its place, its axis on a line with the ones a few metres either way
looked_at look_closer(raster const &Photo, glm::dvec2 const &Cursor, candidate const &Candidate, sampling const &Sampling, double const Length, double const Step, double const Strength)
{
	looked_at result;
	auto const about{Cursor + across_of(turned(Candidate.angle)) * Candidate.offset};
	auto close{Sampling};
	close.half = std::max(2.0, Sampling.rails + 0.5) + 0.75 * Sampling.rails;
	auto best{-std::numeric_limits<double>::infinity()};
	double angle{Candidate.angle};
	double offset{0.0};
	for (auto const share : {-0.75, -0.5, -0.25, 0.0, 0.25, 0.5, 0.75})
	{
		auto const read{read_strip(Photo, about, turned(Candidate.angle + share * Step), Length, close)};
		for (std::size_t i = 0; i < read.response.size(); ++i)
			if (std::abs(read.offset(i)) <= 0.35 && false == std::isnan(read.response[i]) && read.response[i] >= kLeastResponse && read.response[i] > best)
			{
				best = read.response[i];
				angle = Candidate.angle + share * Step;
				offset = peak_offset(read, i);
				result.strength = read.strength(i);
				result.evidence = read.response[i];
			}
	}
	if (std::isinf(best) || result.strength < Strength)
		return result;
	auto const way{turned(angle)};
	auto const side{across_of(way)};
	auto const at{about + side * offset};
	auto const behind{peak_near(read_strip(Photo, at - way * (0.6 * Length), way, 0.5 * Length, close), 0.0, 0.35, 0.5 * Strength)};
	auto const ahead{peak_near(read_strip(Photo, at + way * (0.6 * Length), way, 0.5 * Length, close), 0.0, 0.35, 0.5 * Strength)};
	// seen a few metres either way too, on a line with it: else what stood out was no track running on
	if (std::isnan(behind) || std::isnan(ahead) || std::abs(0.5 * (behind + ahead)) > kAgree)
		return result;
	result.found = true;
	result.way = glm::normalize(way * (1.2 * Length) + side * (ahead - behind));
	result.through = at + side * ((behind + ahead) / 6.0);
	return result;
}

// how the photo is read for the way and the place of an axis
sampling fine_for(double const Pixel, settings const &Settings)
{
	sampling result;
	result.across = std::clamp(Pixel / 3.0, 0.04, 0.06);
	result.smooth = std::max(0.6 * Pixel, 0.05);
	result.lines = -1;
	result.rails = Settings.rails;
	// the strip wider than the reach: the rest of it tells how much the response stands out, as much of it for a narrow reach too
	result.half = std::max(Settings.reach, 1.8) + 2.0 * Settings.rails + 0.5;
	result.along = std::clamp(1.3 * Pixel, 0.15, 0.25);
	return result;
}

// and to find the ones there may be
sampling coarse_for(sampling const &Fine)
{
	auto result{Fine};
	result.across = std::max(Fine.across, 0.07);
	result.along = 0.4;
	result.smooth = std::max(Fine.smooth, 0.08);
	return result;
}

// the ways an axis is looked for along: about the heading where one is told, all round otherwise
std::vector<double> angles_for(settings const &Settings, double const Step)
{
	if (false == Settings.heading.has_value() || glm::length(*Settings.heading) <= 1e-9)
		return stepped(0.0, pi - 2e-9, Step);
	auto const base{std::atan2(Settings.heading->x, Settings.heading->y)};
	auto const spread{Settings.spread * pi / 180.0};
	auto result{stepped(-spread, spread + 1e-9, 0.5 * Step)};
	for (auto &angle : result)
		angle = base + angle;
	return result;
}

// an axis seen on the photo, and how it does against the others about the cursor
struct seen_axis
{
	looked_at axis;
	double offset{0.0};
	double score{0.0};
};

// what lies under the axis: its sleepers, its rails, and by these its place. False: no track, the sleepers lie off it
bool look_under(raster const &Photo, settings const &Settings, looked_at &Axis)
{
	// under a track the sleepers run from rail to rail: a pair of lines with them on the one side alone is a rail with the edge of
	// something beside the track
	auto const shown{Photo.step <= kShownHeads};
	auto const rhythm{shown ? kRhythm : kRhythmBlurred};
	auto const patch{turned_around(Photo, Axis.through, Axis.way, 1.9, shown ? 0.02 : 0.05, 4.8, 0.08)};
	auto const under{sleepers_of(patch, rhythm)};
	if (auto const more{std::max(under.left, under.right)}; more >= rhythm)
		Axis.evidence *= 0.3 + 0.7 * std::clamp(std::min(under.left, under.right) / more, 0.0, 1.0);
	Axis.sleepers = std::min(under.left, under.right) >= 0.5 * rhythm;
	// the sleepers lie evenly under both rails
	if (under.middle.has_value() && std::abs(*under.middle) > kOffSleepers)
		return false;
	auto const side{across_of(Axis.way)};
	if (shown)
	{
		Axis.guard_rails = guard_rails_in(patch, Settings.rails);
		Axis.through += side * heads_from_shadows(patch, Axis.way, Settings.rails, under.middle);
	}
	else
		// too small to be told apart there: the two seen as one line, whose middle lies off the head by less than the shadow does
		Axis.through -= side * (kBlurredOff * side.y);
	return true;
}

// One is weaker than the other, a track beside it, and lies a rail spacing off it along it: they share a rail
bool shares_rail(seen_axis const &One, seen_axis const &Other, double const Rails)
{
	auto const &one{One.axis};
	auto const &other{Other.axis};
	if (auto const stronger{other.sleepers == one.sleepers ? other.evidence > one.evidence : other.sleepers}; false == stronger)
		return false;
	if (std::abs(glm::dot(across_of(other.way), one.way)) > std::sin(3.5 * pi / 180.0))
		return false;
	auto const apart{std::abs(glm::dot(one.through - other.through, across_of(other.way)))};
	return apart > Rails - 0.5 && apart < Rails + 0.45;
}

// a pair of lines weaker than a track beside it isn't one: a rail of that track with the edge of its ballast, of a platform or a wagon, the
// pair lying a rail spacing off the track along it; or, with no sleepers seen under it, the edges of a platform alone. The tracks left, the
// one which does best first
std::vector<seen_axis> tracks_of(std::vector<seen_axis> const &Axes, settings const &Settings, bool const Shown)
{
	double strongest{0.0};
	for (auto const &one : Axes)
		strongest = std::max(strongest, one.axis.evidence);
	std::vector<seen_axis> tracks;
	for (auto const &one : Axes)
	{
		if (std::abs(one.offset) > Settings.reach + 0.2 || one.axis.evidence < 0.3 * strongest || (false == one.axis.sleepers && Shown && one.axis.strength < kAlone))
			continue;
		if (std::ranges::none_of(Axes, [&one, &Settings](seen_axis const &Other) { return shares_rail(one, Other, Settings.rails); }))
			tracks.push_back(one);
	}
	std::ranges::sort(tracks, std::ranges::greater{}, &seen_axis::score);
	return tracks;
}

// half way between two tracks: which one the cursor is at is a guess
bool between_two(std::vector<seen_axis> const &Tracks)
{
	auto const &chosen{Tracks.front()};
	return std::abs(chosen.offset) > 1.2 && std::ranges::any_of(Tracks | std::views::drop(1), [&chosen](seen_axis const &One) {
		       return glm::distance(One.axis.through, chosen.axis.through) > 2.0 && std::abs(std::abs(One.offset) - std::abs(chosen.offset)) < 0.5 * kAsNear;
	       });
}

// the axis chosen, as the point nearest to the cursor and the way the track runs there: the one asked for where there's one
void tell_axis(result &Found, looked_at const &Chosen, glm::dvec2 const &Cursor, std::optional<glm::dvec2> const &Heading)
{
	Found.found = true;
	Found.direction = Chosen.way;
	Found.point = Chosen.through + Found.direction * glm::dot(Cursor - Chosen.through, Found.direction);
	if (Heading.has_value() && glm::dot(Found.direction, *Heading) < 0.0)
		Found.direction = -Found.direction;
	Found.offset = glm::length(Found.point - Cursor);
	Found.strength = Chosen.strength;
	Found.guard_rails = Chosen.guard_rails;
	Found.sleepers = Chosen.sleepers;
}

} // namespace

result find_axis(raster const &Photo, glm::dvec2 const &Cursor, settings const &Settings)
{
	result found;
	if (float grey; false == Photo.sample(Cursor, grey))
	{
		found.why = result::miss::no_photo;
		return found;
	}
	auto const pixel{Photo.step};
	auto const fine{fine_for(pixel, Settings)};
	auto const coarse{coarse_for(fine)};
	auto const smaller{pixel <= kShownHeads};
	auto const blurred{smaller ? halved(Photo) : raster{}};
	auto const &rough{smaller ? blurred : Photo};

	// a strip of ten metres first; where it shows nothing one twice as long, for rails hardly standing out of what's between them
	for (auto const length : {kAlong, 2.0 * kAlong})
	{
		if (length > kAlong && Settings.quick)
			break;
		auto const step{(length > kAlong ? 1.5 : 3.0) * pi / 180.0};
		auto candidates{axes_at(rough, Cursor, angles_for(Settings, step), coarse, length - 1.0, Settings, 0.7 * Settings.strength)};
		if (candidates.size() > 7)
			candidates.resize(7);
		std::vector<seen_axis> axes;
		for (auto const &one : candidates)
		{
			found.strength = std::max(found.strength, one.strength);
			auto axis{look_closer(Photo, Cursor, one, fine, length, step, Settings.strength)};
			if (false == axis.found || false == look_under(Photo, Settings, axis))
				continue;
			auto &own{axes.emplace_back()};
			own.axis = axis;
			own.offset = glm::dot(axis.through - Cursor, across_of(axis.way));
			own.score = score_of(axis.strength, own.offset, Settings.near_by);
		}
		auto const tracks{tracks_of(axes, Settings, smaller)};
		if (tracks.empty())
			continue;
		if (between_two(tracks))
		{
			found.why = result::miss::ambiguous;
			return found;
		}
		tell_axis(found, tracks.front().axis, Cursor, Settings.heading);
		// the peak is found within about its width over how far it stands out of the strip
		found.sigma = std::max({smaller ? kLeastSigma : kBlurredSigma, pixel / 8.0, 2.0 * fine.smooth / std::max(found.strength, 1.0)});
		return found;
	}
	found.why = result::miss::nothing;
	return found;
}

} // namespace photo_snap
