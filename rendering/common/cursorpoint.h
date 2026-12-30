/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include "rendering/common/cursordepths.h"
#include "rendering/common/depthbias.h"

#include <glm/glm.hpp>

#include <optional>

// the points of the image under the cursor, in the rows of opengl, from the bottom up
namespace gfx
{

// the place of the cursor (Global.cursor_pos) in an image of the window of Size pixels
glm::ivec2 CursorPixel(glm::ivec2 const &Size);

// the depths around the cursor of the editor asked of the gpu, and the view they're drawn in: the camera may have moved on by the time
// they come back
struct CursorBlock
{
	glm::ivec2 position{0}; // the pixel under the cursor
	glm::ivec2 corner{0};   // of the block of pixels around it, for the slope of the depth there
	glm::ivec2 size{0};
	DepthBias bias; // the depths are drawn with: the one of the depth pass of the scene, none in the colour pass
	glm::mat4 view{1.f};
	glm::mat4 projection{1.f};
	glm::vec4 viewport{0.f};
	glm::dvec3 camera{0.0};

	// the block in an image of the window of Extent pixels
	static CursorBlock Around(glm::ivec2 const &Extent);
	// the point of the world under the cursor, from the depths read back; none where nothing was drawn
	std::optional<glm::dvec3> Point(CursorDepths const &Depths) const;
};

} // namespace gfx
