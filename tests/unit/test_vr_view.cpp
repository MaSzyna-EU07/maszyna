#include "stdafx.h"
#include "doctest.h"
#include "rendering/common/vrview.h"

#include <glm/gtc/matrix_transform.hpp>

#include <array>
#include <cmath>

// the view the controls are picked along with a vr headset, the same in both renderers: the camera moved and turned to the
// controller, a frustum of 3 degrees from 1 cm to 10 m
TEST_CASE("vr pick view: a narrow frustum a short way ahead")
{
	glm::dvec3 position{10.0, 2.0, -5.0};
	glm::dmat4 view{1.0};
	auto const pick{gfx::VrPickView(glm::mat4{1.f}, position, view)};
	CHECK(pick.znear == doctest::Approx(0.01f));
	CHECK(pick.zfar == doctest::Approx(10.f));
	// the half width of the screen over its distance is the tangent of half the angle of the view
	CHECK(pick.projection.pb.x / -pick.projection.pb.z == doctest::Approx(std::tan(glm::radians(1.5f))));
	CHECK(pick.projection.pa == glm::vec3{-pick.projection.pb.x, pick.projection.pb.y, pick.projection.pb.z});
	CHECK(pick.projection.pc == glm::vec3{pick.projection.pa.x, -pick.projection.pa.y, pick.projection.pa.z});
	CHECK(pick.projection.pe == glm::vec3{0.f});
	// the controller at the head: the camera as it was
	CHECK(position == glm::dvec3{10.0, 2.0, -5.0});
	CHECK(view == glm::dmat4{1.0});
}

TEST_CASE("vr pick view: the camera goes to the controller and turns with it")
{
	glm::dvec3 position{0.0};
	glm::dmat4 view{1.0};
	auto const controller{glm::rotate(glm::translate(glm::mat4{1.f}, glm::vec3{0.2f, -0.3f, -0.4f}), glm::radians(90.f), glm::vec3{0.f, 1.f, 0.f})};
	gfx::VrPickView(controller, position, view);
	CHECK(position.x == doctest::Approx(0.2));
	CHECK(position.y == doctest::Approx(-0.3));
	CHECK(position.z == doctest::Approx(-0.4));
	// the view looks along the controller: its forward axis (-z) is turned to -x
	auto const forward{glm::dvec3{glm::inverse(view) * glm::dvec4{0.0, 0.0, -1.0, 0.0}}};
	CHECK(forward.x == doctest::Approx(-1.0));
	CHECK(forward.z == doctest::Approx(0.0).epsilon(1e-6));
}

TEST_CASE("vr window part: the picture isn't stretched, whatever the proportions of the window")
{
	// the left eye of a headset sees farther to the left, and down
	glm::vec4 const fov{-1.4f, -1.3f, 1.0f, 1.1f};
	for (auto const aspect : {0.5f, 1.f, 16.f / 9.f, 4.f})
	{
		auto const part{gfx::VrWindowPart(fov, aspect, {})};
		glm::vec2 const low{fov.x + part.x * 2.4f, fov.y + part.y * 2.4f};
		glm::vec2 const high{fov.x + part.z * 2.4f, fov.y + part.w * 2.4f};
		CHECK((high.x - low.x) / (high.y - low.y) == doctest::Approx(aspect));
		// straight ahead is in the middle
		CHECK(low.x + high.x == doctest::Approx(0.f).epsilon(1e-5));
		CHECK(low.y + high.y == doctest::Approx(0.f).epsilon(1e-5));
		CHECK(part.x >= -1e-5f);
		CHECK(part.y >= -1e-5f);
		CHECK(part.z <= 1.f + 1e-5f);
		CHECK(part.w <= 1.f + 1e-5f);
	}
	CHECK(gfx::VrWindowPart(fov, 1.f, {}).z == doctest::Approx(1.f));
}

TEST_CASE("vr window part: what the headset hides isn't in it")
{
	glm::vec4 const fov{-1.f, -1.f, 1.f, 1.f};
	// a corner cut off by the line x + y = 0.4
	std::array const corner{glm::vec2{0.f, 0.f}, glm::vec2{0.4f, 0.f}, glm::vec2{0.f, 0.4f}};
	auto const part{gfx::VrWindowPart(fov, 1.f, corner)};
	CHECK(part.x == doctest::Approx(0.2f).epsilon(0.01));
	CHECK(part.y == doctest::Approx(0.2f).epsilon(0.01));
	CHECK(part.z == doctest::Approx(0.8f).epsilon(0.01));
	// one which hides everything is left out of account
	std::array const everything{glm::vec2{-3.f, -3.f}, glm::vec2{5.f, -3.f}, glm::vec2{0.f, 5.f}};
	CHECK(gfx::VrWindowPart(fov, 1.f, everything).z == doctest::Approx(0.65f).epsilon(0.01));
}
