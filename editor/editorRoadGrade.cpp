/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"

#include "editor/editorRoadGrade.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>

namespace road_grade
{

allowed allow(double const Grade, double const Rise, double const Length)
{
	if (false == (Length > 0.0) || false == std::isfinite(Rise))
		return {Grade, false};
	auto const needed{std::abs(Rise) / Length};
	if (needed > Grade)
		return {needed, true};
	return {Grade, false};
}

std::vector<double> even_out(std::vector<double> const &Sampled, double const Step, limits const &Limits)
{
	auto design{Sampled};
	auto const count{design.size()};
	if (count < 3)
		return design;
	auto const original{design};
	auto const step{Limits.grade * Step};
	for (int pass = 0; pass < 4000; ++pass)
	{
		auto const pull{pass < 2000 ? 0.02 : 0.0};
		double moved{0.0};
		for (std::size_t i = 1; i + 1 < count; ++i)
		{
			design[i] += (original[i] - design[i]) * pull;
			auto const bend{design[i - 1] - 2.0 * design[i] + design[i + 1]}; // > 0: a dip
			auto const limit{Step * Step / (bend > 0.0 ? Limits.sag : Limits.crest)};
			if (std::abs(bend) > limit)
			{
				auto const excess{(std::abs(bend) - limit) * (bend > 0.0 ? 1.0 : -1.0)};
				design[i] += excess * 0.5;
				moved = std::max(moved, std::abs(excess));
			}
		}
		// from the first sample on, then back from the last: with the grade allow() gives both hold at once
		for (std::size_t i = 1; i + 1 < count; ++i)
			design[i] = std::clamp(design[i], design[i - 1] - step, design[i - 1] + step);
		for (std::size_t i = count - 2; i > 0; --i)
			design[i] = std::clamp(design[i], design[i + 1] - step, design[i + 1] + step);
		if (pass > 2200 && moved < 1e-5)
			break;
	}
	return design;
}

vertical_curve curve_between(grade_point const &First, grade_point const &Last, double const Radius)
{
	vertical_curve curve;
	curve.first = First;
	curve.last = Last;
	auto const g1{First.grade};
	auto const g2{Last.grade};
	// where the two grades meet
	curve.meet = (Last.height - First.height + g1 * First.run - g2 * Last.run) / (g1 - g2);
	curve.fits = curve.meet > First.run && curve.meet < Last.run;
	if (false == curve.fits)
		return curve;
	auto const change{std::abs(g2 - g1)};
	curve.length = std::min(Radius * change, 2.0 * std::min(curve.meet - First.run, Last.run - curve.meet));
	curve.start = curve.meet - curve.length * 0.5;
	return curve;
}

grade_point vertical_curve::at(double const Run) const
{
	auto const g1{first.grade};
	auto const g2{last.grade};
	auto const on_first{first.height + g1 * (Run - first.run)};
	if (Run <= start)
		return {Run, on_first, g1};
	if (Run >= start + length)
		return {Run, last.height + g2 * (Run - last.run), g2};
	auto const x{Run - start};
	return {Run, on_first + (g2 - g1) / (2.0 * length) * x * x, g1 + (g2 - g1) * x / length};
}

double vertical_curve::radius() const
{
	return length / std::abs(last.grade - first.grade);
}

} // namespace road_grade
