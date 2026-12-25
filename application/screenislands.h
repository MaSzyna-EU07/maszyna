/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include "application/phoneserver.h"

#include <glm/glm.hpp>

#include <array>
#include <vector>

// the displays on the texture of a screen: one script may draw several monitors of a cab side by side, and the meshes
// which show the texture say where each of them is
namespace screen_islands
{

// a part of a texture, 0 to 1 from its top left corner
struct Part
{
	float left{0.f};
	float top{0.f};
	float right{1.f};
	float bottom{1.f};
};

// the texture coordinates of the corners of a triangle, with v from the bottom of the image up
using Triangle = std::array<glm::vec2, 3>;

// the parts the triangles cover, overlapping and touching ones taken as one, specks left out; from the top down, then from
// the left
std::vector<Part> Find(std::vector<Triangle> const &triangles);

// the image cut to the part
ScreenImage Crop(ScreenImage const &image, Part const &part);

} // namespace screen_islands
