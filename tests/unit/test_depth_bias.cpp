/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "doctest.h"
#include "rendering/common/depthbias.h"

#include <cmath>
#include <numbers>

namespace
{

constexpr auto nearPlane{0.1};
// pixels of the height of the view per unit of the tangent: 1080 of them, 45 degrees
double const focal{540.0 / std::tan(std::numbers::pi / 8.0)};

struct Surface
{
	double depth; // reversed, near / w
	double slope; // of the depth, in a pixel
};

// a plane seen Distance ahead, the camera Offset off the plane: the depth is linear in the image, its slope near / offset a unit of the
// tangent
Surface planeAt(double const Distance, double const Offset)
{
	return {nearPlane / Distance, nearPlane / Offset / focal};
}

double biased(Surface const &Point, gfx::DepthBias const &Bias)
{
	return Point.depth + Bias.slope * Point.slope + Bias.constant * std::ldexp(1.0, std::ilogb(Point.depth) - 23);
}

// whether the colour of the surface behind, tested at its true depth, passes over the one in front which only the prepass drew
bool covers(Surface const &Behind, Surface const &Front)
{
	return Behind.depth >= biased(Front, gfx::prepassBias);
}

} // namespace

TEST_CASE("depth bias: the colour pass passes on the surface the prepass drew")
{
	for (auto const distance : {1.0, 10.0, 100.0, 1000.0})
	{
		CAPTURE(distance);
		CHECK(covers(planeAt(distance, 3.0), planeAt(distance, 3.0)));
	}
}

TEST_CASE("depth bias: the body of a vehicle doesn't cover a sticker a millimetre off it")
{
	// seen along the body, 10 degrees off it
	auto const angle{std::sin(std::numbers::pi / 18.0)};
	for (auto const distance : {2.0, 5.0, 10.0, 20.0})
	{
		CAPTURE(distance);
		auto const offset{distance * angle};
		CHECK_FALSE(covers(planeAt(distance, offset), planeAt(distance * (offset - 0.001) / offset, offset - 0.001)));
	}
}

TEST_CASE("depth bias: the ground doesn't cover a road five centimetres over it")
{
	// from three metres up, the ground behind the road on the same ray
	for (auto const distance : {50.0, 100.0, 200.0, 400.0})
	{
		CAPTURE(distance);
		CHECK_FALSE(covers(planeAt(distance, 3.0), planeAt(distance * 2.95 / 3.0, 2.95)));
	}
}
