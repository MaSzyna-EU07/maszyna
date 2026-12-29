/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <glm/glm.hpp>

#include <array>
#include <cstdint>
#include <optional>
#include <vector>

// the displays on the texture of a screen: one script may draw several monitors of a cab side by side, and the meshes
// which show the texture say where each of them is
namespace screen_islands
{

// an image of a screen, RGBA, 4 bytes a pixel, from the top row down
struct Image
{
	int width{0};
	int height{0};
	std::vector<std::uint8_t> pixels;
};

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

// the pixels of a part of an image
struct Cut
{
	int left{0};
	int top{0};
	int width{0};
	int height{0};
};
// the whole image when the part is less than a pixel
Cut CutOf(Part const &part, int width, int height);

// the image cut to the part
Image Crop(Image const &image, Part const &part);

// the texture coordinates (v from the bottom up) of a place on the part, 0 to 1 from its top left corner
glm::vec2 Place(Part const &part, float x, float y);

// the corners of a triangle of a mesh
using Corners = std::array<glm::vec3, 3>;

// a place on the glass of a display, with the way out of it, towards who looks at it
struct Spot
{
	glm::vec3 place{0.f};
	glm::vec3 outwards{0.f};
};

// where the triangle, with its texture coordinates in uvs, shows the place of the texture, 0 to 1. nothing when it doesn't
std::optional<Spot> SpotOf(Corners const &corners, Triangle const &uvs, glm::vec2 const &texture);

// how far over the spot the triangle is, when it's within reach and faces the way the display does
std::optional<float> Over(Spot const &spot, Corners const &corners, float reach);

} // namespace screen_islands
