#include "stdafx.h"
#include "doctest.h"
#include "light_stubs.h"

#include "rendering/common/sceneblock.h"
#include "rendering/openglcamera.h"
#include "utilities/Globals.h"

#include <glm/gtc/matrix_transform.hpp>

// what both renderers put in the block of the scene, and what they ask about the movement of the view (rendering/common/sceneblock.cpp)

TEST_CASE("scene block: the wind of the last frame gives the sway a velocity, only with a history of the view") {
	test::setting const gusts{Global.gfxWindGusts, true};
	gl::scene_ubs scene{};
	scene.tree_wind = glm::vec4{1.f, 0.f, 2.f, 10.f};
	scene.wind_gust = gl::WindGust(true, {5.0, 6.0});
	gfx::WindHistory history;
	auto now{scene};
	// the first frame: no velocity, though the view has the temporal anti-aliasing
	history.Keep(scene);
	now.tree_wind = glm::vec4{1.5f, 0.f, 2.5f, 10.02f};
	now.wind_gust = gl::WindGust(true, {5.5, 6.5});
	auto still{now};
	history.SetPast(still, false);
	CHECK(still.tree_wind_past == still.tree_wind);
	CHECK(still.wind_gust == glm::vec4{5.5f, 6.5f, 5.5f, 6.5f});
	auto moving{now};
	history.SetPast(moving, true);
	CHECK(moving.tree_wind_past == scene.tree_wind);
	CHECK(moving.tree_wind == now.tree_wind);
	CHECK(moving.wind_gust == glm::vec4{5.5f, 6.5f, 5.f, 6.f});
	// the next frame points to this one
	history.Keep(now);
	auto next{now};
	history.SetPast(next, true);
	CHECK(next.tree_wind_past == now.tree_wind);
	CHECK(next.wind_gust == glm::vec4{5.5f, 6.5f, 5.5f, 6.5f});
}

TEST_CASE("scene block: without the wind of the trees they stand still, and the time goes on") {
	test::setting const wind{Global.treegenx_wind, false};
	test::setting const time{test::simulation_time(), 12.5};
	gl::scene_ubs scene{};
	gfx::SetSceneWind(scene);
	CHECK(scene.tree_wind == glm::vec4{0.f, 0.f, 0.f, 12.5f});
	// no velocity until a view with a history says so
	CHECK(scene.tree_wind_past == scene.tree_wind);
}

TEST_CASE("scene block: the gusts switched on give no velocity in their first frame") {
	gfx::WindHistory history;
	gl::scene_ubs before{};
	before.wind_gust = gl::WindGust(false, {});
	history.Keep(before);
	gl::scene_ubs scene{};
	scene.wind_gust = gl::WindGust(true, {3.0, 4.0});
	history.SetPast(scene, true);
	CHECK(scene.wind_gust == glm::vec4{3.f, 4.f, 3.f, 4.f});
}

TEST_CASE("scene block: the place and the rotation of the camera") {
	opengl_camera camera;
	glm::dvec3 const place{123456.5, 210.25, -98765.75};
	camera.position() = place;
	camera.modelview() = glm::rotate(glm::mat4{1.f}, 0.5f, glm::vec3{0.f, 1.f, 0.f});
	gl::scene_ubs scene{};
	gfx::SetSceneCamera(scene, camera);
	CHECK(glm::dvec3{scene.camera_hi} + glm::dvec3{scene.camera_lo} == place);
	auto const seen{glm::mat4{camera.modelview()} * glm::vec4{1.f, 2.f, 3.f, 0.f}};
	CHECK(glm::distance(glm::vec3{scene.inv_view * seen}, glm::vec3{1.f, 2.f, 3.f}) < 1e-5f);
}

TEST_CASE("scene block: the contact shadows take more steps and lamps with the level, one out of range is the nearest") {
	test::setting const length{Global.gfx_contactshadows_length, 0.5f};
	test::setting const range{Global.gfx_contactshadows_range, 40.f};
	auto const with{[](int const Level) {
		test::setting const level{Global.gfx_contactshadows, Level};
		gl::scene_ubs scene{};
		gfx::SetContactShadows(scene);
		return scene;
	}};
	CHECK(with(1).contact_shadow_params == glm::vec4{0.5f, 40.f, 8.f, 0.f});
	CHECK(with(1).contact_shadow_lamps.x == 0.f);
	CHECK(with(3).contact_shadow_params == glm::vec4{0.5f, 40.f, 16.f, 12.f});
	CHECK(with(3).contact_shadow_lamps.x == 4.f);
	CHECK(with(7).contact_shadow_params == with(3).contact_shadow_params);
}

TEST_CASE("scene block: the view moves with a vehicle drawn moved, or with its free camera") {
	REQUIRE(Global.pCamera.m_owner == nullptr);
	CHECK_FALSE(gfx::ViewMoves(false, glm::vec3{0.f}));
	CHECK(gfx::ViewMoves(true, glm::vec3{0.f}));
	CHECK(gfx::ViewMoves(false, glm::vec3{0.f, 0.f, 0.1f}));
}

TEST_CASE("scene block: the world goes back by the movement of the free camera") {
	REQUIRE(Global.pCamera.m_owner == nullptr);
	auto const view{glm::rotate(glm::mat4{1.f}, 0.7f, glm::vec3{0.f, 1.f, 0.f})};
	CHECK(gfx::WorldFuture(view, glm::vec3{0.f}) == glm::mat4{1.f});
	glm::vec3 const movement{0.5f, 0.f, -2.f};
	glm::vec4 const point{3.f, 1.f, -20.f, 1.f};
	auto const future{gfx::WorldFuture(view, movement) * (view * point)};
	CHECK(glm::distance(glm::vec3{future}, glm::vec3{view * (point - glm::vec4{movement, 0.f})}) < 1e-4f);
}
