#include "stdafx.h"
#include "doctest.h"

#include "application/screenislands.h"

#include <array>
#include <utility>

namespace
{

// the two triangles of a rectangle of texture coordinates
void addQuad(std::vector<screen_islands::Triangle> &triangles, glm::vec2 const low, glm::vec2 const high)
{
	screen_islands::Triangle const upper{low, glm::vec2{high.x, low.y}, high};
	screen_islands::Triangle const lower{low, high, glm::vec2{low.x, high.y}};
	triangles.push_back(upper);
	triangles.push_back(lower);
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

TEST_CASE("screen islands: two displays of the same size close to each other are told apart")
{
	// the texture coordinates of the Vectron (pyrenderer): two displays with a gap of 2 pixels of 2048
	std::vector<screen_islands::Triangle> triangles;
	addQuad(triangles, {0.0005f, 0.4132f}, {0.391f, 0.999f});
	addQuad(triangles, {0.3922f, 0.4134f}, {0.7825f, 0.9988f});
	auto const parts{screen_islands::Find(triangles)};
	REQUIRE(parts.size() == 2);
	CHECK(parts[0].right == doctest::Approx(0.391f));
	CHECK(parts[1].left == doctest::Approx(0.3922f));
	CHECK(parts[1].right == doctest::Approx(0.7825f));
}

TEST_CASE("screen islands: parts of different sizes with such a gap are one display")
{
	// the log book of the vehicles (okladka)
	std::vector<screen_islands::Triangle> triangles;
	addQuad(triangles, {0.f, 0.3074f}, {1.f, 1.f});
	addQuad(triangles, {0.f, 0.f}, {1.f, 0.3055f});
	auto const parts{screen_islands::Find(triangles)};
	REQUIRE(parts.size() == 1);
	CHECK(parts[0].top == doctest::Approx(0.f));
	CHECK(parts[0].bottom == doctest::Approx(1.f));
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

namespace
{

// a display 0.4 m wide and 0.2 m high in the plane z = 1, seen from the larger z, in its two triangles
std::array<screen_islands::Corners, 2> const glass{{{{{0.f, 0.f, 1.f}, {0.4f, 0.f, 1.f}, {0.4f, 0.2f, 1.f}}}, {{{0.f, 0.f, 1.f}, {0.4f, 0.2f, 1.f}, {0.f, 0.2f, 1.f}}}}};
std::array<screen_islands::Triangle, 2> const image{{{glm::vec2{0.f, 0.f}, glm::vec2{1.f, 0.f}, glm::vec2{1.f, 1.f}}, {glm::vec2{0.f, 0.f}, glm::vec2{1.f, 1.f}, glm::vec2{0.f, 1.f}}}};

// a triangle of a button around the place (0.3, 0.05), at the height z
screen_islands::Corners buttonAt(float const z)
{
	return {glm::vec3{0.28f, 0.04f, z}, glm::vec3{0.32f, 0.04f, z}, glm::vec3{0.3f, 0.08f, z}};
}

} // namespace

TEST_CASE("screen islands: a place of the image is found on the glass, with the way out of it")
{
	auto const spot{screen_islands::SpotOf(glass[0], image[0], {0.75f, 0.25f})};
	REQUIRE(spot.has_value());
	CHECK(spot->place.x == doctest::Approx(0.3f));
	CHECK(spot->place.y == doctest::Approx(0.05f));
	CHECK(spot->place.z == doctest::Approx(1.f));
	CHECK(spot->outwards.z == doctest::Approx(1.f));
	CHECK_FALSE(screen_islands::SpotOf(glass[1], image[1], {0.75f, 0.25f}).has_value());

	// a mesh in another repeat of the texture, below 0 too
	for (auto const &repeat : {glm::vec2{2.f, 1.f}, glm::vec2{-1.f, -3.f}})
	{
		auto moved{image[0]};
		for (auto &corner : moved)
			corner += repeat;
		auto const same{screen_islands::SpotOf(glass[0], moved, {0.75f, 0.25f})};
		REQUIRE(same.has_value());
		CHECK(same->place.x == doctest::Approx(0.3f));
	}

	// a triangle with no size, in the texture or in the cab, shows nothing
	screen_islands::Triangle const point{glm::vec2{0.5f}, glm::vec2{0.5f}, glm::vec2{0.5f}};
	CHECK_FALSE(screen_islands::SpotOf(glass[0], point, {0.5f, 0.5f}).has_value());
	screen_islands::Corners const nowhere{glm::vec3{1.f}, glm::vec3{1.f}, glm::vec3{1.f}};
	CHECK_FALSE(screen_islands::SpotOf(nowhere, image[0], {0.75f, 0.25f}).has_value());
}

TEST_CASE("screen islands: only what lies over the spot, close and facing out, is over it")
{
	float constexpr reach{0.02f};
	auto const spot{*screen_islands::SpotOf(glass[0], image[0], {0.75f, 0.25f})};
	auto const over{screen_islands::Over(spot, buttonAt(1.0003f), reach)};
	REQUIRE(over.has_value());
	CHECK(*over == doctest::Approx(0.0003f).epsilon(0.01));

	// behind the glass, as the keypad of a page not turned over, and a lever far in front
	CHECK_FALSE(screen_islands::Over(spot, buttonAt(0.9997f), reach).has_value());
	CHECK_FALSE(screen_islands::Over(spot, buttonAt(1.05f), reach).has_value());
	// beside the spot
	auto const beside{*screen_islands::SpotOf(glass[0], image[0], {0.9f, 0.25f})};
	CHECK_FALSE(screen_islands::Over(beside, buttonAt(1.0003f), reach).has_value());
	// seen from its back, and from its edge
	auto turned{buttonAt(1.0003f)};
	std::swap(turned[0], turned[1]);
	CHECK_FALSE(screen_islands::Over(spot, turned, reach).has_value());
	screen_islands::Corners const edge{glm::vec3{0.3f, 0.f, 1.f}, glm::vec3{0.3f, 0.1f, 1.f}, glm::vec3{0.3f, 0.05f, 1.1f}};
	CHECK_FALSE(screen_islands::Over(spot, edge, reach).has_value());
}
