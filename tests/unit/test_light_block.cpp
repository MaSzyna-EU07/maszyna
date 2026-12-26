#include "stdafx.h"
#include "doctest.h"
#include "light_stubs.h"

#include "rendering/common/lightblock.h"
#include "utilities/Globals.h"
#include "vehicle/DynObj.h"

#include <memory>

// what both renderers write to the light buffer (rendering/common/lightblock.cpp)

// for the projectors of the headlights, which no vehicle of the tests has
TDimension const &TDynamicObject::Dimensions() const { // NOSONAR(cpp:S5817) signature from vehicle/DynObj.h
	static TDimension const dimensions;
	return dimensions;
}

TEST_CASE("light block: a lamp goes to the view of the pass, all around without a cone") {
	gfx::local_lights::light lamp{};
	lamp.position = {600010.0, 5.0, -300000.0};
	lamp.direction = {0.f, -1.f, 0.f};
	lamp.color = glm::vec3{2.f, 1.f, 0.5f};
	lamp.range = 10.f;
	lamp.radius = 0.2f;
	lamp.cos_inner = 0.9f;
	lamp.cos_outer = 0.8f;
	lamp.soft_falloff = false;
	lamp.cast_shadows = true;
	auto const view{glm::rotate(glm::mat4{1.f}, glm::radians(90.f), glm::vec3{0.f, 1.f, 0.f})};
	gl::light_element light{};
	gfx::WriteLocalLight(light, lamp, {600000.0, 0.0, -300000.0}, view);
	CHECK(light.type == gl::light_element::type_e::SPOT);
	CHECK(light.pos.y == doctest::Approx(5.f));
	CHECK(light.pos.z == doctest::Approx(-10.f));
	CHECK(light.quadratic == doctest::Approx(0.01f));
	CHECK(light.ambient == doctest::Approx(0.2f));
	CHECK(light.headlight_weights == glm::vec4{-1.f, 0.f, 0.f, 0.f});
	lamp.cos_outer = -1.f;
	lamp.soft_falloff = true;
	lamp.cast_shadows = false;
	gfx::WriteLocalLight(light, lamp, {600000.0, 0.0, -300000.0}, view);
	CHECK(light.type == gl::light_element::type_e::POINT);
	CHECK(light.ambient == doctest::Approx(-0.2f));
	CHECK(light.headlight_weights.y == 1.f);
}

TEST_CASE("light block: the headlights go from the most important one, those which are off at the end") {
	light_array lights;
	auto const add{[&lights](double const Distance, float const Intensity) {
		light_array::light_record light{nullptr, static_cast<int>(lights.data.size())};
		light.position = {Distance, 0.0, 0.0};
		light.intensity = Intensity;
		lights.data.push_back(light);
	}};
	add(5.0, 0.f);
	add(300.0, 1.f);
	add(100.0, 1.f);
	add(110.0, 4.f);
	add(1.0, 0.f);
	gfx::SortHeadlights(lights, glm::dvec3{0.0});
	CHECK(lights.data[0].index == 3);
	CHECK(lights.data[1].index == 2);
	CHECK(lights.data[2].index == 1);
	CHECK(lights.data[3].intensity == 0.f);
	CHECK(lights.data[4].intensity == 0.f);
}

TEST_CASE("light block: the sun is dimmed in the canyons and the tunnels, other surroundings leave it") {
	CHECK(gfx::EnvironmentSunlight(e_flat) == 1.f);
	CHECK(gfx::EnvironmentSunlight(e_canyon) == 0.4f);
	CHECK(gfx::EnvironmentSunlight(e_tunnel) == 0.2f);
	CHECK_FALSE(gfx::EnvironmentSunlight(e_bridge).has_value());
	test::setting const overcast{Global.Overcast, 1.f};
	test::setting const harmonics{Global.gfx_ambient_sh, true};
	auto const data{std::make_unique<gl::light_data>()};
	basic_light sun;
	sun.ambient = glm::vec4{0.5f, 0.4f, 0.3f, 1.f};
	gfx::SetSunlight(*data, sun, 0.5f);
	CHECK(data->lights[0].intensity == doctest::Approx(0.5f * 0.67f));
	CHECK(data->ambient.x == doctest::Approx(0.25f));
	CHECK(data->sky_ambient_factor == 0.5f);
	Global.gfx_ambient_sh = false;
	gfx::SetSunlight(*data, sun, 0.5f);
	CHECK(data->sky_ambient_factor == 0.f);
}
