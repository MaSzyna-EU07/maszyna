/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "editor/layout/layoutHeights.hpp"
#include "editor/editorProfile.hpp"

#include <algorithm>
#include <cmath>

namespace layout
{

namespace
{

double constexpr kApart{0.01}; // m: samples nearer than this along the line are one
double constexpr kFollows{0.03}; // m, how closely the line lies on the samples
double constexpr kSteepest{50.0}; // per mille, as steep as the tracks go onto the terrain
double constexpr kGradeKept{0.0009}; // the grade of an end kept within this: the two lines at a node together under the 2 per mille it needs no vertical curve for
double constexpr kStraight{1e-6}; // a change of the grade which is none

// the samples in their order, one at a place
std::vector<height_sample> ordered(std::vector<height_sample> Samples, double const Length)
{
	std::erase_if(Samples, [Length](height_sample const &Each) { return Each.chainage < -kApart || Each.chainage > Length + kApart; });
	std::ranges::sort(Samples, {}, &height_sample::chainage);
	auto const doubled{std::ranges::unique(Samples, [](height_sample const &A, height_sample const &B) { return B.chainage - A.chainage < kApart; })};
	Samples.erase(doubled.begin(), doubled.end());
	return Samples;
}

// an end which has to keep a grade and doesn't
bool loses(std::optional<double> const &Kept, double const Grade)
{
	return Kept.has_value() && std::abs(Grade - *Kept) > kGradeKept;
}

// the breaks of the line fitted, their vertical curves of the radius they need; none where the curves overlap or an end loses its grade
std::optional<std::vector<grade_break>> breaks_of(profile::line const &Line, double const Length, height_end const &Start, height_end const &End)
{
	std::vector<grade_break> result;
	std::vector<char> bare; // the ones the norms need no vertical curve at
	auto const needed{std::max(1.0, profile::required_radius(Line))};
	for (std::size_t i = 1; i + 1 < Line.points.size(); ++i)
		if (auto const &point{Line.points[i]}; point.chainage > kApart && point.chainage < Length - kApart && (result.empty() || point.chainage > result.back().chainage + kApart))
		{
			result.emplace_back(point.chainage, point.elevation, point.radius > 0.0 ? point.radius : needed);
			bare.push_back(point.radius > 0.0 ? 0 : 1);
		}
	// between the heights of the nodes, whatever the ends of the line fitted are off them
	std::vector<glm::dvec2> points{{0.0, Start.elevation}};
	for (auto const &each : result)
		points.emplace_back(each.chainage, each.elevation);
	points.emplace_back(Length, End.elevation);
	std::vector<double> grades;
	for (std::size_t i = 1; i < points.size(); ++i)
		grades.push_back((points[i].y - points[i - 1].y) / (points[i].x - points[i - 1].x));
	if (loses(Start.grade, grades.front()) || loses(End.grade, grades.back()))
		return std::nullopt;
	double taken{0.0}; // m along the line, up to the end of the vertical curve before
	for (std::size_t i = 0; i < result.size(); ++i)
	{
		auto const change{std::abs(grades[i + 1] - grades[i])};
		// a break which needs no curve gets one within a third of the way to the next points, so it takes no room of theirs
		if (auto const room{std::min(points[i + 1].x - points[i].x, points[i + 2].x - points[i + 1].x) / 3.0}; bare[i] != 0 && change > kStraight)
			result[i].vertical_radius = std::min(result[i].vertical_radius, 2.0 * room / change);
		auto const tangent{0.5 * result[i].vertical_radius * change};
		if (result[i].chainage - tangent < taken - 1e-9)
			return std::nullopt;
		taken = result[i].chainage + tangent;
	}
	if (taken > Length + 1e-9)
		return std::nullopt;
	// a break which breaks nothing is none
	for (auto i{result.size()}; i > 0; --i)
		if (std::abs(grades[i] - grades[i - 1]) < kStraight)
			result.erase(result.begin() + static_cast<std::ptrdiff_t>(i - 1));
	return result;
}

// the breaks with the vertical curves of the radius, laid between the ends; none where the line has no room for them
std::optional<std::vector<grade_break>> with_room(std::vector<grade_break> Breaks, double const Length, height_end const &Start, height_end const &End, double const Radius)
{
	std::vector<glm::dvec2> points{{0.0, Start.elevation}};
	for (auto &each : Breaks)
	{
		each.vertical_radius = Radius;
		points.emplace_back(each.chainage, each.elevation);
	}
	points.emplace_back(Length, End.elevation);
	double taken{0.0};
	for (std::size_t i = 1; i + 1 < points.size(); ++i)
	{
		if (points[i].x <= points[i - 1].x + kApart || points[i + 1].x <= points[i].x + kApart)
			return std::nullopt;
		auto const before{(points[i].y - points[i - 1].y) / (points[i].x - points[i - 1].x)};
		auto const after{(points[i + 1].y - points[i].y) / (points[i + 1].x - points[i].x)};
		auto const tangent{0.5 * Radius * std::abs(after - before)};
		if (points[i].x - tangent < taken)
			return std::nullopt;
		taken = points[i].x + tangent;
	}
	return taken <= Length ? std::optional{std::move(Breaks)} : std::nullopt;
}

} // namespace

std::optional<double> grade_near(std::vector<height_sample> const &Samples, double const Chainage, double const Reach)
{
	glm::dvec2 mean{0.0};
	double count{0.0};
	auto const near_by = [Chainage, Reach](height_sample const &Each) { return std::abs(Each.chainage - Chainage) <= Reach; };
	for (auto const &each : Samples)
		if (near_by(each))
		{
			mean += glm::dvec2{each.chainage, each.elevation};
			count += 1.0;
		}
	if (count < 2.0)
		return std::nullopt;
	mean /= count;
	double along{0.0};
	double rise{0.0};
	for (auto const &each : Samples)
		if (near_by(each))
		{
			along += (each.chainage - mean.x) * (each.chainage - mean.x);
			rise += (each.chainage - mean.x) * (each.elevation - mean.y);
		}
	if (along < kApart)
		return std::nullopt;
	return rise / along;
}

std::optional<std::vector<grade_break>> follow_samples(std::vector<height_sample> const &Samples, double const Length, height_end const &Start, height_end const &End, norms::line_class const &Class)
{
	auto const samples{ordered(Samples, Length)};
	if (samples.size() < 3)
		return std::nullopt;
	std::vector<double> chainages;
	std::vector<double> heights;
	for (auto const &each : samples)
	{
		chainages.push_back(std::clamp(each.chainage, 0.0, Length));
		heights.push_back(each.elevation);
	}
	profile::context context;
	context.length = Length;
	context.start_elevation = Start.elevation;
	context.end_elevation = End.elevation;
	context.start_grade = Start.grade.value_or(0.0);
	context.end_grade = End.grade.value_or(0.0);
	context.start_joined = Start.grade.has_value();
	context.end_joined = End.grade.has_value();
	profile::line settings;
	settings.speed = Class.vmax;
	profile::ground_fit options;
	options.tolerance = kFollows;
	options.grade_max = kSteepest;
	// the tracks lie on their own heights everywhere: nothing the line should go past
	options.follow_length = 1.0;
	options.follow_height = 1000.0;
	options.follow_steepest = 1000.0;
	options.follow_tolerance = kFollows;
	return breaks_of(profile::fit_ground(chainages, heights, context, settings, options), Length, Start, End);
}

std::optional<std::vector<grade_break>> between_ends(double const Length, height_end const &Start, height_end const &End, norms::line_class const &Class)
{
	auto const even{(End.elevation - Start.elevation) / Length};
	// as far toward the even grade as the nodes need no vertical curve for
	auto const eased = [even](std::optional<double> const &Grade) { return Grade.has_value() ? *Grade + std::clamp(even - *Grade, -kGradeKept, kGradeKept) : even; };
	auto const first{eased(Start.grade)};
	auto const last{eased(End.grade)};
	if (std::abs(first - even) < kStraight && std::abs(last - even) < kStraight)
		return std::vector<grade_break>{};
	profile::line needs;
	needs.speed = Class.vmax;
	for (auto const share : {1.0, 0.5, 0.2, 0.1, 0.05, 0.02, 0.01})
	{
		auto const radius{share * std::max(2000.0, profile::required_radius(needs))};
		// one curve where the grades of the ends meet
		if (std::abs(first - last) > kStraight)
		{
			auto const at{(End.elevation - Start.elevation - last * Length) / (first - last)};
			if (auto const one{with_room({{at, Start.elevation + first * at, radius}}, Length, Start, End, radius)}; one.has_value())
				return one;
		}
		// or two, a grade of its own between them
		auto const reach{0.25 * Length};
		if (auto const two{with_room({{reach, Start.elevation + first * reach, radius}, {Length - reach, End.elevation - last * reach, radius}}, Length, Start, End, radius)}; two.has_value())
			return two;
	}
	return std::nullopt;
}

} // namespace layout
