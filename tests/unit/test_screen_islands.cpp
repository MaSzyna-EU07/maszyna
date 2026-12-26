#include "stdafx.h"
#include "doctest.h"

#include "application/screenislands.h"

namespace
{

// the two triangles of a rectangle of texture coordinates
void addQuad(std::vector<screen_islands::Triangle> &triangles, glm::vec2 const low, glm::vec2 const high)
{
	triangles.push_back({low, glm::vec2{high.x, low.y}, high});
	triangles.push_back({low, high, glm::vec2{low.x, high.y}});
}

} // namespace

TEST_CASE("screen islands: separate monitors are told apart, from the top down, specks left out")
{
	std::vector<screen_islands::Triangle> triangles;
	addQuad(triangles, {0.f, 0.1f}, {0.5f, 0.4f});
	// one monitor in two halves, in the second repeat of the texture
	addQuad(triangles, {1.0f, 0.6f}, {1.25f, 0.9f});
	addQuad(triangles, {1.25f, 0.6f}, {1.5f, 0.9f});
	addQuad(triangles, {0.9f, 0.9f}, {0.92f, 0.92f});
	auto const parts{screen_islands::Find(triangles)};
	REQUIRE(parts.size() == 2);
	CHECK(parts[0].top == doctest::Approx(0.1f));
	CHECK(parts[0].bottom == doctest::Approx(0.4f));
	CHECK(parts[0].right == doctest::Approx(0.5f));
	CHECK(parts[1].top == doctest::Approx(0.6f));
}

TEST_CASE("screen islands: an image is cut to its part")
{
	screen_islands::Image image{4, 2, std::vector<std::uint8_t>(32, 0)};
	image.pixels[(1 * 4 + 2) * 4] = 7;
	auto const cut{screen_islands::Crop(image, {0.5f, 0.5f, 1.f, 1.f})};
	CHECK(cut.width == 2);
	CHECK(cut.height == 1);
	CHECK(cut.pixels[0] == 7);
}

TEST_CASE("screen islands: a place on a monitor is a place on the texture, v from the bottom")
{
	screen_islands::Part const part{0.5f, 0.25f, 1.f, 0.75f};
	auto const corner{screen_islands::Place(part, 0.f, 0.f)};
	CHECK(corner.x == doctest::Approx(0.5f));
	CHECK(corner.y == doctest::Approx(0.75f));
	auto const inside{screen_islands::Place(part, 0.5f, 1.f)};
	CHECK(inside.x == doctest::Approx(0.75f));
	CHECK(inside.y == doctest::Approx(0.25f));
}
