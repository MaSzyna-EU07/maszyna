// the turn, the scale and the origin of an include applied to the points read in it (scene/scene.cpp)

#include "stdafx.h"
#include "doctest.h"

#include "scene/scene.h"

namespace {

void check_point(glm::dvec3 const &Point, glm::dvec3 const &Expected)
{
	CHECK(Point.x == doctest::Approx(Expected.x));
	CHECK(Point.y == doctest::Approx(Expected.y));
	CHECK(Point.z == doctest::Approx(Expected.z));
}

} // namespace

TEST_CASE("origin: a point is turned, then scaled, then moved")
{
	scene::scratch_data scratchpad;
	scratchpad.location.rotation = glm::vec3{0.f};
	check_point(scene::origin_transform({1.0, 2.0, -80.0}, scratchpad), {1.0, 2.0, -80.0});

	scratchpad.location.offset.emplace(100.0, 5.0, 200.0);
	check_point(scene::origin_transform({0.0, 0.0, -80.0}, scratchpad), {100.0, 5.0, 120.0});

	// the point 80 m along the track of an include turned by a quarter goes to its side, by a half to its other end
	scratchpad.location.rotation = {0.f, 90.f, 0.f};
	check_point(scene::origin_transform({0.0, 0.0, -80.0}, scratchpad), {20.0, 5.0, 200.0});
	scratchpad.location.rotation = {0.f, 180.f, 0.f};
	check_point(scene::origin_transform({0.0, 0.0, -80.0}, scratchpad), {100.0, 5.0, 280.0});

	scratchpad.location.scale.push({1.f, 1.f, 2.f});
	check_point(scene::origin_transform({0.0, 0.0, -80.0}, scratchpad), {100.0, 5.0, 360.0});
}

TEST_CASE("origin: the place of an include given once more within it is told from one relative to it")
{
	scene::scratch_data scratchpad;
	CHECK_FALSE(scene::gives_origin_again({100.0, 5.0, 200.0}, scratchpad));

	scratchpad.location.offset.emplace(100.0, 5.0, 200.0);
	CHECK(scene::gives_origin_again({100.0, 5.0, 200.0}, scratchpad));
	CHECK_FALSE(scene::gives_origin_again({0.0, 0.0, 0.0}, scratchpad));
	CHECK_FALSE(scene::gives_origin_again({0.0, 0.0, -80.0}, scratchpad));

	// an include within the origin of another: its own place, added to the other's
	scratchpad.location.offset.emplace(110.0, 5.0, 230.0);
	CHECK(scene::gives_origin_again({10.0, 0.0, 30.0}, scratchpad));
	CHECK_FALSE(scene::gives_origin_again({110.0, 5.0, 230.0}, scratchpad));
	scratchpad.location.offset.pop();
	scratchpad.location.offset.pop();

	// at the origin of the scenery there's nothing to tell them by, and nothing wrong
	scratchpad.location.offset.emplace(0.0, 0.0, 0.0);
	CHECK_FALSE(scene::gives_origin_again({0.0, 0.0, 0.0}, scratchpad));
}
