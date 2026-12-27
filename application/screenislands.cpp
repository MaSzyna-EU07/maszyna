/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "application/screenislands.h"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <tuple>

namespace
{

using screen_islands::Part;
using screen_islands::Triangle;

// parts closer than this are one display made of several meshes
float constexpr touching{0.002f};
// anything smaller than this much of the texture is a lamp or a button, not a display
float constexpr smallest{0.01f};

bool meet(Part const &a, Part const &b)
{
	return a.left <= b.right + touching && b.left <= a.right + touching && a.top <= b.bottom + touching && b.top <= a.bottom + touching;
}

Part joined(Part const &a, Part const &b)
{
	return {std::min(a.left, b.left), std::min(a.top, b.top), std::max(a.right, b.right), std::max(a.bottom, b.bottom)};
}

// the box of a triangle, moved into the first repeat of the texture
Part boxOf(Triangle const &triangle)
{
	auto const low{glm::min(triangle[0], glm::min(triangle[1], triangle[2]))};
	auto const high{glm::max(triangle[0], glm::max(triangle[1], triangle[2]))};
	glm::vec2 const repeat{std::floor(low.x + touching), std::floor(low.y + touching)};
	auto const from{glm::clamp(low - repeat, 0.f, 1.f)};
	auto const to{glm::clamp(high - repeat, 0.f, 1.f)};
	return {from.x, 1.f - to.y, to.x, 1.f - from.y};
}

// adds the part, taking in every one it meets, and those met after growing
void add(std::vector<Part> &parts, Part part)
{
	for (auto found{std::ranges::find_if(parts, [&part](Part const &other) { return meet(part, other); })}; found != parts.end();
	     found = std::ranges::find_if(parts, [&part](Part const &other) { return meet(part, other); }))
	{
		part = joined(part, *found);
		parts.erase(found);
	}
	parts.push_back(part);
}

} // namespace

namespace screen_islands
{

std::vector<Part> Find(std::vector<Triangle> const &triangles)
{
	std::vector<Part> parts;
	for (auto const &triangle : triangles)
		add(parts, boxOf(triangle));
	std::erase_if(parts, [](Part const &part) { return (part.right - part.left) * (part.bottom - part.top) < smallest; });
	std::ranges::sort(parts, [](Part const &a, Part const &b) { return std::tie(a.top, a.left) < std::tie(b.top, b.left); });
	return parts;
}

Cut CutOf(Part const &part, int const width, int const height)
{
	auto const edge = [](float const at, int const size) { return std::clamp(static_cast<int>(std::lround(at * static_cast<float>(size))), 0, size); };
	auto const left{edge(part.left, width)};
	auto const top{edge(part.top, height)};
	Cut const cut{left, top, edge(part.right, width) - left, edge(part.bottom, height) - top};
	return cut.width > 0 && cut.height > 0 ? cut : Cut{0, 0, width, height};
}

Image Crop(Image const &image, Part const &part)
{
	auto const cut{CutOf(part, image.width, image.height)};
	Image result;
	result.width = cut.width;
	result.height = cut.height;
	auto const row{static_cast<std::size_t>(result.width) * 4};
	result.pixels.resize(row * result.height);
	for (auto y{0}; y < result.height; ++y)
		std::memcpy(result.pixels.data() + y * row, image.pixels.data() + (static_cast<std::size_t>(cut.top + y) * image.width + cut.left) * 4, row);
	return result;
}

glm::vec2 Place(Part const &part, float const x, float const y)
{
	return {std::lerp(part.left, part.right, x), 1.f - std::lerp(part.top, part.bottom, y)};
}

} // namespace screen_islands
