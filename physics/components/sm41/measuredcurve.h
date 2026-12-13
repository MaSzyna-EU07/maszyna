/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// a curve of the SM41's machines measured point by point, as its .fiz gives them (GeneratorMagnetisation:,
// GeneratorIronLoss:, ExciterMagnetisation:, TachoGenerator:): linear between its points and past its ends. the readers
// keep its points in the order of x, at two of them at least

#pragma once

#include <cstddef>
#include <vector>

namespace physics::sm41
{

struct CurvePoint
{
	double x{0.0};
	double y{0.0};
};

// the value of the curve at x
inline double CurveValue(std::vector<CurvePoint> const &points, double const x)
{
	auto upper{std::size_t{1}};
	while (upper + 1 < points.size() && points[upper].x < x)
	{
		++upper;
	}
	auto const &from{points[upper - 1]};
	auto const &to{points[upper]};
	auto const slope{(to.y - from.y) / (to.x - from.x)};
	return from.y + slope * (x - from.x);
}

// its slope at x
inline double CurveSlope(std::vector<CurvePoint> const &points, double const x)
{
	auto upper{std::size_t{1}};
	while (upper + 1 < points.size() && points[upper].x < x)
	{
		++upper;
	}
	auto const &from{points[upper - 1]};
	auto const &to{points[upper]};
	return (to.y - from.y) / (to.x - from.x);
}

} // namespace physics::sm41
