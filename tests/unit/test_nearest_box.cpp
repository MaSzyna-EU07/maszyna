/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the lamp a light added in the editor hangs on: the one clicked, by where its geometry is

#include "stdafx.h"
#include "doctest.h"

#include "model/nearestbox.h"

#include <array>

namespace
{
// the lamps of the front of an EMU: their transforms are the identity, only their vertices tell them apart
BoxedPoint const endsignal13{{-1.05, 1.30, 10.2}, {-0.85, 1.40, 10.3}};
BoxedPoint const headlamp12{{1.05, 1.45, 10.1}, {1.25, 1.60, 10.3}};
BoxedPoint const headlamp11{{-0.10, 3.55, 9.7}, {0.10, 3.75, 9.8}};

std::array<BoxedPoint, 3> clickedAt(glm::dvec3 const &Point)
{
	std::array boxes{endsignal13, headlamp12, headlamp11};
	for (auto &box : boxes)
		box.point = Point;
	return boxes;
}
} // namespace

TEST_CASE("a light hangs on the lamp clicked though the origins of all the lamps are the same")
{
	CHECK(NearestBox(clickedAt({1.15, 1.52, 10.3})) == 1);
	CHECK(NearestBox(clickedAt({0.0, 3.65, 9.85})) == 2);
	CHECK(NearestBox(clickedAt({-0.95, 1.35, 10.32})) == 0);
}

TEST_CASE("of the lamps holding the point the one with the nearer middle is taken, then the first one")
{
	std::array const nested{BoxedPoint{{-2.0, -2.0, -2.0}, {4.0, 4.0, 4.0}, {0.1, 0.0, 0.0}}, BoxedPoint{{-1.0, -1.0, -1.0}, {1.0, 1.0, 1.0}, {0.1, 0.0, 0.0}}};
	CHECK(NearestBox(nested) == 1);
	std::array const same{nested[1], nested[1]};
	CHECK(NearestBox(same) == 0);
}

TEST_CASE("a lamp without geometry counts by its origin")
{
	std::array const lamps{BoxedPoint{{5.0, 0.0, 0.0}, {6.0, 1.0, 1.0}, {0.5, 0.0, 0.0}}, BoxedPoint{.point = {0.5, 0.0, 0.0}}};
	CHECK(NearestBox(lamps) == 1);
}
