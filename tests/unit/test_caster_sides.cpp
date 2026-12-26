#include "stdafx.h"
#include "doctest.h"
#include "rendering/common/castersides.h"

#include <algorithm>
#include <vector>

namespace {

// the light from above and a little to the side: x and z across it
glm::mat3 const lightRotation{glm::transpose(glm::mat3{glm::vec3{1.f, 0.f, 0.f}, glm::vec3{0.f, 0.f, 1.f}, glm::vec3{0.f, -1.f, 0.f}})};

// the corners of a view along +x from the camera, 20 m deep, 24 m wide at its far end
std::vector<glm::vec4> view() {
	return {{0.1f, -0.05f, -0.03f, 1.f}, {0.1f, -0.05f, 0.03f, 1.f}, {0.1f, 0.05f, 0.03f, 1.f}, {0.1f, 0.05f, -0.03f, 1.f},
	        {20.f, -10.f, -12.f, 1.f},   {20.f, -10.f, 12.f, 1.f},   {20.f, 10.f, 12.f, 1.f},   {20.f, 10.f, -12.f, 1.f}};
}

// whether a sphere of the world is kept by the sides, as cFrustum::sphere_inside() tests them
bool keeps(std::vector<glm::vec4> const &Sides, glm::dvec3 const &Centre, double const Radius) {
	return std::ranges::all_of(Sides, [&](glm::vec4 const &Side) { return glm::dot(glm::dvec3{Side}, Centre) + Side.w > -Radius; });
}

} // namespace

TEST_CASE("caster sides: the outline of the view across the light") {
	auto const sides{gfx::CasterSides(view(), glm::dvec3{0.0}, lightRotation, 0.f, 8)};
	// the near end of the view and its far corners
	CHECK(sides.size() == 4);
	CHECK(keeps(sides, {10.0, 0.0, 0.0}, 1.0));
	// along the light from a point of the view, however high: its shadow falls on the view
	CHECK(keeps(sides, {10.0, 80.0, 2.0}, 0.5));
	// behind the camera, beside the view
	CHECK_FALSE(keeps(sides, {-10.0, 0.0, 0.0}, 1.0));
	CHECK_FALSE(keeps(sides, {5.0, 0.0, 15.0}, 1.0));
	CHECK_FALSE(keeps(sides, {25.0, 0.0, 0.0}, 1.0));
	// a large caster beside the view reaches into it
	CHECK(keeps(sides, {5.0, 0.0, 15.0}, 15.0));
}

TEST_CASE("caster sides: the margin and the camera") {
	// a point a metre past the far end of the view
	CHECK(keeps(gfx::CasterSides(view(), glm::dvec3{0.0}, lightRotation, 2.f, 8), {21.0, 0.0, 0.0}, 0.0));
	CHECK_FALSE(keeps(gfx::CasterSides(view(), glm::dvec3{0.0}, lightRotation, 0.5f, 8), {21.0, 0.0, 0.0}, 0.0));
	// the corners are around the camera, the sides in the world
	glm::dvec3 const camera{1000.0, 40.0, -2000.0};
	auto const sides{gfx::CasterSides(view(), camera, lightRotation, 0.f, 8)};
	CHECK(keeps(sides, camera + glm::dvec3{10.0, 0.0, 0.0}, 1.0));
	CHECK_FALSE(keeps(sides, camera + glm::dvec3{-10.0, 0.0, 0.0}, 1.0));
	// an outline of more sides than allowed gives none
	CHECK(gfx::CasterSides(view(), glm::dvec3{0.0}, lightRotation, 0.f, 3).empty());
}

TEST_CASE("caster sides: a map drawn with them holds the view while it stays within them") {
	glm::dvec3 const camera{100.0, 0.0, 100.0};
	auto const sides{gfx::CasterSides(view(), camera, lightRotation, 2.f, 8)};
	CHECK(gfx::SidesHold(sides, view(), camera, 1.f));
	// the camera moved half a metre: still within the margin
	CHECK(gfx::SidesHold(sides, view(), camera + glm::dvec3{0.5, 0.0, 0.0}, 1.f));
	// moved sideways by five metres, or turned away
	CHECK_FALSE(gfx::SidesHold(sides, view(), camera + glm::dvec3{0.0, 0.0, 5.0}, 1.f));
	auto turned{view()};
	for (auto &point : turned)
		point = glm::vec4{-point.x, point.y, point.z, 1.f};
	CHECK_FALSE(gfx::SidesHold(sides, turned, camera, 1.f));
	// no sides hold everything
	CHECK(gfx::SidesHold({}, turned, camera, 1.f));
}
