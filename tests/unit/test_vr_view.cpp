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

namespace
{

glm::vec2 at(glm::mat3 const &View, glm::vec2 const &Place)
{
	auto const place{View * glm::vec3{Place, 1.f}};
	return {place.x / place.z, place.y / place.z};
}

// a head turned to the left by Degrees
glm::quat looking(float const Degrees)
{
	return glm::angleAxis(glm::radians(Degrees), glm::vec3{0.f, 1.f, 0.f});
}

} // namespace

TEST_CASE("vr window: without smoothing it's the part of the eye which fits")
{
	glm::vec4 const fov{-1.4f, -1.3f, 1.0f, 1.1f};
	gfx::vr_window window;
	window.Eye(fov, {});
	auto const part{gfx::VrWindowPart(fov, 1.5f, {})};
	for (auto const degrees : {0.f, 70.f})
	{
		auto const view{window.View(1.5f, looking(degrees), 0.01f, 0.f)};
		CHECK(glm::distance(at(view, {0.f, 0.f}), glm::vec2{part.x, part.y}) < 1e-5f);
		CHECK(glm::distance(at(view, {1.f, 1.f}), glm::vec2{part.z, part.w}) < 1e-5f);
	}
}

TEST_CASE("vr window: the view follows the head later, and stays in what the eye sees")
{
	gfx::vr_window window;
	window.Eye({-1.f, -1.f, 1.f, 1.f}, {});
	window.View(1.f, looking(0.f), 0.f, 0.2f);
	// the head turned a little to the left at once: the view is still where it was, which is to the right in the picture
	auto view{window.View(1.f, looking(5.f), 0.f, 0.2f)};
	CHECK(at(view, {0.5f, 0.5f}).x == doctest::Approx(0.5f + 0.5f * std::tan(glm::radians(5.f))).epsilon(1e-3));
	// it's there after a while
	view = window.View(1.f, looking(5.f), 2.f, 0.2f);
	CHECK(at(view, {0.5f, 0.5f}).x == doctest::Approx(0.5f).epsilon(1e-3));
	// a tremble hardly shows
	view = window.View(1.f, looking(5.5f), 0.011f, 0.2f);
	CHECK(at(view, {0.5f, 0.5f}).x - 0.5f > 0.004f);
	// a quick turn takes it along, nothing past the edges is shown
	view = window.View(1.f, looking(80.f), 0.011f, 0.2f);
	for (auto const &corner : {glm::vec2{0.f, 0.f}, glm::vec2{1.f, 0.f}, glm::vec2{0.f, 1.f}, glm::vec2{1.f, 1.f}})
	{
		auto const place{at(view, corner)};
		CHECK(std::min(place.x, place.y) >= 0.f);
		CHECK(std::max(place.x, place.y) <= 1.f);
	}
}

TEST_CASE("vr sky: both eyes see a far thing in the same direction")
{
	// an infinite projection with a reversed depth, as the renderers make it, for an eye beside the middle of the head and turned a
	// little; the near plane is at 10 cm
	auto const projection = [](glm::vec3 const &Eye, float const Turned) {
		glm::mat4 const lens{glm::vec4{0.9f, 0.f, 0.f, 0.f}, glm::vec4{0.f, 0.8f, 0.f, 0.f}, glm::vec4{0.15f, -0.1f, 0.f, -1.f}, glm::vec4{0.f, 0.f, 0.1f, 0.f}};
		return glm::translate(glm::rotate(lens, glm::radians(Turned), glm::vec3{0.f, 1.f, 0.f}), -Eye);
	};
	// the direction the sky is looked up along, through the near plane (sky_weather.frag)
	auto const direction = [](glm::mat4 const &Projection, glm::vec2 const &Place) {
		auto const near4{glm::inverse(Projection) * glm::vec4{Place, 1.f, 1.f}};
		return glm::normalize(glm::vec3{near4} / near4.w);
	};
	for (auto const side : {-1.f, 1.f})
	{
		auto const eye{projection({0.032f * side, 0.01f, -0.02f}, 4.f * side)};
		auto const fromEye{gfx::ProjectionFromEye(eye)};
		// where a thing 100 km away is in the picture of the eye
		auto const far4{eye * glm::vec4{glm::normalize(glm::vec3{0.2f, 0.3f, -1.f}) * 100000.f, 1.f}};
		auto const place{glm::vec2{far4} / far4.w};
		auto const wanted{glm::normalize(glm::vec3{0.2f, 0.3f, -1.f})};
		CHECK(glm::distance(direction(fromEye, place), wanted) < 1e-4f);
		// it isn't without this: some 18 degrees off
		CHECK(glm::distance(direction(eye, place), wanted) > 0.2f);
		// a star drawn a metre away is there too
		auto const star{fromEye * glm::vec4{wanted, 1.f}};
		CHECK(glm::distance(glm::vec2{star} / star.w, place) < 1e-4f);
	}
	// the view in a window and that of the editor without perspective stay as they are
	auto const window{projection(glm::vec3{0.f}, 0.f)};
	CHECK(gfx::ProjectionFromEye(window) == window);
	auto const flat{glm::ortho(-10.f, 20.f, -5.f, 8.f, 0.1f, 100.f)};
	CHECK(gfx::ProjectionFromEye(flat) == flat);
}
