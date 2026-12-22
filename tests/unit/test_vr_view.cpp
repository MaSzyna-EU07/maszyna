#include "stdafx.h"
#include "doctest.h"
#include "rendering/common/vrview.h"

#include <glm/gtc/matrix_transform.hpp>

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
