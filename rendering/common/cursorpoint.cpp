/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "rendering/common/cursorpoint.h"

#include "utilities/Globals.h"

#include <algorithm>
#include <cmath>

glm::ivec2 gfx::CursorPixel(glm::ivec2 const &Size)
{
	glm::vec2 cursor{Global.cursor_pos};
	// cursor coordinates are flipped compared to opengl
	cursor.y = static_cast<float>(Global.window_size.y) - cursor.y;
	return glm::clamp(glm::ivec2(cursor * glm::vec2(Size) / glm::max(glm::vec2(Global.window_size), glm::vec2(1.f))), glm::ivec2(0), Size - 1);
}

gfx::CursorBlock gfx::CursorBlock::Around(glm::ivec2 const &Extent)
{
	CursorBlock block;
	block.position = CursorPixel(Extent);
	block.size = glm::clamp(Extent, glm::ivec2(1), glm::ivec2(3));
	block.corner = glm::clamp(block.position - 1, glm::ivec2(0), Extent - block.size);
	block.viewport = glm::vec4(0, 0, Extent.x, Extent.y);
	return block;
}

std::optional<glm::dvec3> gfx::CursorBlock::Point(CursorDepths const &Depths) const
{
	auto const centre{position - corner};
	auto depth{Depths.at(centre)};
	if (depth > 0.f)
	{
		// the depth pass of the scene draws everything a little farther than it lies, each renderer with a bias of its own, so the
		// colour pass passes on the same surface. the slope of the depth grows towards the horizon, and the ground seen at a grazing
		// angle came out up to a pixel's worth of ground farther than it lies, metres off some way from the camera. the bias is taken
		// back: the pixels next to it on the same triangle are moved by the same one, so their difference is the slope; of the two
		// sides the smaller, which is less likely to lie on another surface, and the larger of the two axes, the one implementations
		// use for m. then the units, r
		auto const slope{std::max(Depths.slope(centre, depth, {1, 0}), Depths.slope(centre, depth, {0, 1}))};
		depth -= bias.slope * slope + bias.constant * std::ldexp(1.f, std::ilogb(depth) - 23);
	}
	if (false == (depth > 0.0f))
	{
		return std::nullopt;
	}
	return camera + glm::dvec3{glm::unProjectZO(glm::vec3(position, depth), view, projection, viewport)};
}
