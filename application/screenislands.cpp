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
// but two of the same size with a gap wider than this between them are two displays side by side, as in the Vectron
float constexpr seam{0.0005f};
// anything smaller than this much of the texture is a lamp or a button, not a display
float constexpr smallest{0.01f};

bool within(Part const &a, Part const &b, float const gap)
{
	return a.left <= b.right + gap && b.left <= a.right + gap && a.top <= b.bottom + gap && b.top <= a.bottom + gap;
}

bool sameSize(Part const &a, Part const &b)
{
	return std::abs((a.right - a.left) - (b.right - b.left)) <= touching && std::abs((a.bottom - a.top) - (b.bottom - b.top)) <= touching;
}

// parts of one mesh, or of meshes laid edge to edge
bool adjoin(Part const &a, Part const &b)
{
	return within(a, b, seam);
}

// whole meshes of one display
bool belong(Part const &a, Part const &b)
{
	return within(a, b, touching) && false == sameSize(a, b);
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

// how much of the two sides of a triangle leads from their corner to the place; nothing when it's outside
std::optional<glm::vec2> sharesOf(glm::vec2 const &first, glm::vec2 const &second, glm::vec2 const &place)
{
	auto const area{first.x * second.y - first.y * second.x};
	if (area == 0.f)
		return std::nullopt;
	glm::vec2 const shares{(place.x * second.y - place.y * second.x) / area, (first.x * place.y - first.y * place.x) / area};
	// one between two triangles belongs to both
	if (float constexpr edge{1e-4f}; shares.x < -edge || shares.y < -edge || shares.x + shares.y > 1.f + edge)
		return std::nullopt;
	return shares;
}

// adds the part, taking in every one it meets, and those met after growing
template <typename Meet> void add(std::vector<Part> &parts, Part part, Meet const &meet)
{
	for (auto found{std::ranges::find_if(parts, [&part, &meet](Part const &other) { return meet(part, other); })}; found != parts.end();
	     found = std::ranges::find_if(parts, [&part, &meet](Part const &other) { return meet(part, other); }))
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
	std::vector<Part> meshes;
	for (auto const &triangle : triangles)
		add(meshes, boxOf(triangle), adjoin);
	std::vector<Part> parts;
	for (auto const &mesh : meshes)
		add(parts, mesh, belong);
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

std::optional<Spot> SpotOf(Corners const &corners, Triangle const &uvs, glm::vec2 const &texture)
{
	// in the repeat of the texture the triangle is in, as boxOf()
	auto const low{glm::min(uvs[0], glm::min(uvs[1], uvs[2]))};
	auto const at{texture + glm::vec2{std::floor(low.x + touching), std::floor(low.y + touching)} - uvs[0]};
	auto const shares{sharesOf(uvs[1] - uvs[0], uvs[2] - uvs[0], at)};
	auto const first{corners[1] - corners[0]};
	auto const second{corners[2] - corners[0]};
	auto const outwards{glm::cross(first, second)};
	auto const size{glm::length(outwards)};
	if (false == shares.has_value() || size <= 0.f)
		return std::nullopt;
	return Spot{corners[0] + first * shares->x + second * shares->y, outwards / size};
}

std::optional<float> Over(Spot const &spot, Corners const &corners, float const reach)
{
	auto const first{corners[1] - corners[0]};
	auto const second{corners[2] - corners[0]};
	auto const facing{glm::dot(glm::cross(first, second), spot.outwards)};
	if (facing <= 0.f)
		return std::nullopt;
	auto const distance{glm::dot(glm::cross(first, second), corners[0] - spot.place) / facing};
	if (distance <= 0.f || distance > reach)
		return std::nullopt;
	// seen along the way out of the display
	auto const across{glm::normalize(glm::cross(spot.outwards, std::abs(spot.outwards.y) < 0.9f ? glm::vec3{0.f, 1.f, 0.f} : glm::vec3{1.f, 0.f, 0.f}))};
	auto const along{glm::cross(spot.outwards, across)};
	if (auto const seen = [&across, &along](glm::vec3 const &way) { return glm::vec2{glm::dot(way, across), glm::dot(way, along)}; };
		false == sharesOf(seen(first), seen(second), seen(spot.place - corners[0])).has_value())
		return std::nullopt;
	return distance;
}

} // namespace screen_islands
