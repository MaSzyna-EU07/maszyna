/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <glm/common.hpp>
#include <glm/geometric.hpp>
#include <glm/vec3.hpp>

#include <algorithm>
#include <cstddef>
#include <iterator>
#include <span>
#include <utility>

// a point beside a box, both in the space of the box
struct BoxedPoint
{
	glm::dvec3 low{0.0};
	glm::dvec3 high{0.0};
	glm::dvec3 point{0.0};
};

// the box nearest to its point, by its surface (0 inside it); of those as near the one whose middle is nearer, then the first one.
// Boxes isn't empty
inline std::size_t NearestBox(std::span<BoxedPoint const> const Boxes)
{
	auto const nearness = [](BoxedPoint const &Box) {
		return std::pair{glm::distance(Box.point, glm::clamp(Box.point, Box.low, Box.high)), glm::distance(Box.point, 0.5 * (Box.low + Box.high))};
	};
	return static_cast<std::size_t>(std::distance(Boxes.begin(), std::ranges::min_element(Boxes, {}, nearness)));
}
