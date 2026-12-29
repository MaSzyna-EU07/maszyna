#include "stdafx.h"
#include "doctest.h"
#include "light_stubs.h"

#include "rendering/common/celestial.h"
#include "utilities/color.h"
#include "utilities/Globals.h"
#include "world/worldgeometry.h"

#include <algorithm>

// the sun, the moon and the colour of the shadows as both renderers draw them (rendering/common/celestial.cpp)

namespace {

glm::mat4 const upright{1.f};

} // namespace

TEST_CASE("celestial: a disc on the horizon is flattened, one high in the sky is round") {
	auto const radius{glm::radians(0.2666f)};
	auto const horizon{gfx::DiscFlattening(0.f, radius)};
	CHECK(horizon < 0.9f);
	CHECK(horizon >= 0.5f);
	CHECK(gfx::DiscFlattening(5.f, radius) > horizon);
	CHECK(gfx::DiscFlattening(60.f, radius) == doctest::Approx(1.f).epsilon(0.001));
}

TEST_CASE("celestial: the shadows are of the sun by day, of the moon after the twilight, and soft under the clouds") {
	test::setting const overcast{Global.Overcast, 0.f};
	test::setting const moonlight{Global.gfx_moonlight, 1.f};
	auto const shadows{[](float const Sun, float const Moon, float const Brightness, bool const Clouds) {
		return gfx::ShadowColour({.elevation = Sun}, {.elevation = Moon, .brightness = Brightness}, Clouds);
	}};
	CHECK(shadows(30.f, 0.f, 0.f, false) == colors::shadow);
	CHECK(shadows(-6.f, 40.f, 1.f, false) == colors::white);
	// the moon up in the night, and down
	CHECK(shadows(-30.f, 40.f, 1.f, false) == colors::shadow);
	CHECK(shadows(-30.f, -5.f, 1.f, false) == colors::white);
	// a crescent
	auto const faint{shadows(-30.f, 40.f, 0.1f, false)};
	CHECK(faint.r > colors::shadow.r);
	CHECK(faint.r < 1.f);
	Global.Overcast = 1.f;
	CHECK(shadows(30.f, 0.f, 0.f, false) == colors::white);
	CHECK(shadows(30.f, 0.f, 0.f, true) == colors::shadow);
}

TEST_CASE("celestial: the main view gets the sun as bright as it is, within the range of the image") {
	test::setting const overcast{Global.Overcast, 0.f};
	test::setting const disc{Global.gfx_sun_disc, 1.f};
	gfx::SunPlace const sun{.direction = glm::normalize(glm::vec3{0.f, 1.f, 1.f}), .elevation = 45.f};
	auto const colour{gfx::CelestialBodies::SunColour(sun.elevation)};
	gl::model_ubs dim{};
	gfx::CelestialBodies{upright, false, false}.SetSun(sun, colour, glm::vec3{1.f}, dim);
	CHECK(glm::vec3{dim.param[0]} == colour);
	gl::model_ubs bright{};
	gfx::CelestialBodies{upright, false, true}.SetSun(sun, colour, glm::vec3{1.f}, bright);
	CHECK(bright.param[0].g > 1000.f);
	CHECK(bright.param[0].g <= 60000.f);
	CHECK(glm::vec3{bright.param[1]} == sun.direction);
	// hidden by the overcast, unless the clouds drawn hide it
	Global.Overcast = 1.5f;
	gl::model_ubs hidden{};
	gfx::CelestialBodies{upright, false, true}.SetSun(sun, colour, glm::vec3{1.f}, hidden);
	CHECK(hidden.param[0].g == 0.f);
	gl::model_ubs clouded{};
	gfx::CelestialBodies{upright, true, true}.SetSun(sun, colour, glm::vec3{1.f}, clouded);
	CHECK(clouded.param[0].g > 1000.f);
}

TEST_CASE("celestial: the moon is dimmed low over the horizon, its photographed disc goes with the body of the sun") {
	test::setting const overcast{Global.Overcast, 0.f};
	test::setting const disc{Global.gfx_moon_disc, 1.f};
	gfx::SunPlace const sun{.direction = {0.f, -1.f, 0.f}, .elevation = -40.f};
	gfx::MoonPlace moon{.direction = {0.f, 1.f, 0.f}, .elevation = 60.f, .radius = 0.0045f, .phase = 14.f, .phaseangle = 0.f, .brightness = 1.f};
	gfx::CelestialBodies bodies{upright, false, true};
	gl::model_ubs model{};
	bodies.SetSun(sun, glm::vec3{1.f}, glm::vec3{0.f}, model);
	auto const sunbody{bodies.Body()};
	bodies.SetMoon(sun, moon, true, model);
	auto const high{model.param[0]};
	CHECK(bodies.Body() != sunbody);
	CHECK(high.a == 1.f); // the stars behind it hidden in the night
	moon.elevation = 2.f;
	bodies.SetMoon(sun, moon, true, model);
	CHECK(model.param[0].b < high.b);
	CHECK(model.param[0].b / high.b < model.param[0].r / high.r); // and reddened
	bodies.SetSun(sun, glm::vec3{1.f}, glm::vec3{0.f}, model);
	moon.phase = 50.f;
	bodies.SetMoon(sun, moon, true, model);
	CHECK(bodies.Body() == sunbody);
	CHECK(model.param[2].w == 0.f);
}

TEST_CASE("celestial: the direction of the sun goes in steps, and to the axes of the world on a curved body") {
	auto const direction{glm::normalize(glm::vec3{0.3f, -0.8f, 0.5f})};
	auto const stepped{gfx::SteppedSunlight(direction)};
	CHECK(glm::length(stepped) == doctest::Approx(1.f));
	CHECK(glm::distance(stepped, direction) < 0.004f);
	CHECK(gfx::SteppedSunlight(direction + glm::vec3{1e-5f, 0.f, 0.f}) == stepped);
	CHECK(gfx::SunlightInWorld(direction, glm::dvec3{1000.0, 0.0, 0.0}) == direction);

	// on a body the light from straight above falls along its vertical, wherever the camera is
	auto const body{world_geometry::body::fictional_planet(6371000.0)};
	world_geometry::set_current_body(body);
	for (auto const &place : {glm::dvec3{6371000.0, 0.0, 0.0}, glm::dvec3{0.0, 4000000.0, 4958000.0}})
	{
		auto const down{gfx::SunlightInWorld(glm::vec3{0.f, -1.f, 0.f}, place)};
		CHECK(glm::distance(glm::dvec3{down}, -body.up(place)) < 1e-6);
		CHECK(glm::length(gfx::SunlightInWorld(direction, place)) == doctest::Approx(1.f));
	}
	world_geometry::set_current_body(world_geometry::body::plane());
}
