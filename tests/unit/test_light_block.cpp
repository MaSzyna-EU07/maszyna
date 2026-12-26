#include "stdafx.h"
#include "doctest.h"
#include "light_stubs.h"

#include "rendering/common/lightblock.h"
#include "rendering/common/localshadows.h"
#include "rendering/openglcamera.h"
#include "simulation/simulationenvironment.h"
#include "simulation/simulation.h"
#include "utilities/Globals.h"
#include "vehicle/DynObj.h"

#include <algorithm>
#include <bit>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>
#include <utility>
#include <vector>

// what both renderers write to the light buffer (rendering/common/lightblock.cpp)

// for the projectors of the headlights: every vehicle of the tests is a locomotive
TDimension const &TDynamicObject::Dimensions() const { // NOSONAR(cpp:S5817) signature from vehicle/DynObj.h
	static TDimension const dimensions{.W = 3.0, .L = 20.0, .H = 4.0};
	return dimensions;
}

// the lights gathered for a frame, which only gather() fills in the game
template <auto Lights_, auto Cablights_, auto Vehicle_, auto Lit_> struct gathered_lights {
	friend std::vector<gfx::local_lights::light> &lights_of(gfx::local_lights &Lights) { return Lights.*Lights_; } // NOSONAR(cpp:S995) the member is given out to be changed
	friend std::vector<gfx::local_lights::cab_light> &cab_lights_of(gfx::local_lights &Lights) { return Lights.*Cablights_; } // NOSONAR(cpp:S995) the member is given out to be changed
	friend TDynamicObject const *&cab_vehicle_of(gfx::local_lights &Lights) { return Lights.*Vehicle_; } // NOSONAR(cpp:S995) the member is given out to be changed
	friend bool &cab_lit_of(gfx::local_lights &Lights) { return Lights.*Lit_; } // NOSONAR(cpp:S995) the member is given out to be changed
};
std::vector<gfx::local_lights::light> &lights_of(gfx::local_lights &Lights);
std::vector<gfx::local_lights::cab_light> &cab_lights_of(gfx::local_lights &Lights);
TDynamicObject const *&cab_vehicle_of(gfx::local_lights &Lights);
bool &cab_lit_of(gfx::local_lights &Lights);
template struct gathered_lights<&gfx::local_lights::m_lights, &gfx::local_lights::m_cablights, &gfx::local_lights::m_cablampvehicle, &gfx::local_lights::m_cablampon>;

namespace {

// the vehicles of a pass: zeroed blocks of the size of one, of which only what the tests set is read
class vehicle {
  public:
	explicit vehicle(glm::dvec3 const &At) {
		object().vPosition = At;
		object().vUp = {0.0, 1.0, 0.0};
		object().mMatrix = glm::rotate(glm::dmat4{1.0}, 0.5, glm::dvec3{0.0, 1.0, 0.0});
	}
	TDynamicObject &object() { return *std::bit_cast<TDynamicObject *>(m_bytes.data()); }

  private:
	std::vector<std::byte> m_bytes{std::vector<std::byte>(sizeof(TDynamicObject))};
};

// shadow maps nothing draws
class shadow_maps final : public gfx::local_shadows {
	bool gpu_allocate(int const, int const) override { return true; }
	void gpu_release() override { /* nothing to release */ }
	bool gpu_allocate_lamps(int const, int const) override { return true; }
	void gpu_release_lamps() override { /* nothing to release */ }
	bool gpu_allocate_headlights(int const, int const) override { return true; }
	void gpu_release_headlights() override { /* nothing to release */ }
	void gpu_begin_cab(std::size_t const) override { /* nothing to draw to */ }
	void gpu_end_cab() override { /* nothing to draw to */ }
	void gpu_begin_lamp(int const, int const, bool const) override { /* nothing to draw to */ }
	void gpu_end_lamp() override { /* nothing to draw to */ }
	void gpu_begin_headlight(std::size_t const) override { /* nothing to draw to */ }
	void gpu_end_headlight() override { /* nothing to draw to */ }
	void gpu_lamps_timer(bool const) override { /* nothing to time */ }
	void gpu_headlights_timer(bool const) override { /* nothing to time */ }
};

gfx::local_lights::light lamp_at(glm::dvec3 const &Position, void const *Owner = nullptr) {
	gfx::local_lights::light lamp{};
	lamp.position = Position;
	lamp.color = glm::vec3{2.f, 1.f, 0.5f};
	lamp.range = 10.f;
	lamp.owner = Owner;
	lamp.part = Owner;
	return lamp;
}

light_array::light_record headlights_of(TDynamicObject const &Owner, int const Index, float const Intensity = 1.f) {
	light_array::light_record light{&Owner, Index};
	light.position = Owner.GetPosition() + glm::dvec3{0.0, 1.0, -10.0};
	light.direction = glm::normalize(glm::vec3{0.1f, -0.05f, -1.f});
	light.color = {1.f, 0.9f, 0.8f};
	light.intensity = Intensity;
	light.count = 3;
	light.state = {1.f, 0.5f, 0.25f};
	return light;
}

// a colour pass in the evening, far from the zero of the world, its camera looking along -z turned a little, and the lights around it
struct light_pass {
	test::setting<double> const evening{Global.fLuminance, 0.25};
	glm::dvec3 const place{600000.0, 20.0, -300000.0};
	glm::mat4 const view{glm::rotate(glm::mat4{1.f}, 0.3f, glm::normalize(glm::vec3{0.2f, 1.f, 0.f}))};
	opengl_camera camera;
	gfx::local_lights lamps;
	shadow_maps shadows;
	light_array headlights;
	std::unique_ptr<gl::light_data> const data{std::make_unique<gl::light_data>()};
	std::unique_ptr<gl::scene_ubs> const scene{std::make_unique<gl::scene_ubs>()};
	gfx::LightBlock block{*data, *scene, camera, view, place};

	light_pass() {
		camera.position() = place;
		camera.modelview() = view;
		camera.projection() = glm::perspective(glm::radians(60.f), 1.5f, 0.1f, 500.f);
		camera.update_frustum(camera.projection(), glm::dmat4{view} * glm::translate(glm::dmat4{1.0}, -place));
	}
	void cab_lamps(TDynamicObject const &Vehicle, std::vector<gfx::local_lights::cab_light> Lights) {
		cab_lights_of(lamps) = std::move(Lights);
		cab_vehicle_of(lamps) = &Vehicle;
		cab_lit_of(lamps) = true;
	}
};

// Ahead metres in front of the camera of the pass
glm::dvec3 ahead(light_pass const &Pass, double const Ahead) {
	return Pass.place + glm::dvec3{glm::transpose(glm::mat3{Pass.view}) * glm::vec3{0.f, 0.f, -1.f}} * Ahead;
}

void check_vector(glm::vec3 const &Vector, glm::vec3 const &Expected) {
	for (int part = 0; part < 3; ++part) {
		CAPTURE(part);
		CHECK(Vector[part] == doctest::Approx(Expected[part]).epsilon(1e-4));
	}
}
void check_vector(glm::vec4 const &Vector, glm::vec4 const &Expected) {
	check_vector(glm::vec3{Vector}, glm::vec3{Expected});
	CHECK(Vector.w == doctest::Approx(Expected.w).epsilon(1e-4));
}
void check_matrix(glm::mat4 const &Matrix, glm::mat4 const &Expected) {
	for (int column = 0; column < 4; ++column) {
		CAPTURE(column);
		check_vector(Matrix[column], Expected[column]);
	}
}

// the pass the values of the tests are of: a cab with a lamp with a map and one without, two sets of headlights on (one with a map), one
// off and one too far, and the lamps of the scenery: one with a map, one behind the camera and one without
struct whole_scene : light_pass {
	vehicle own{place + glm::dvec3{2.0, 0.0, 5.0}};
	vehicle other{ahead(*this, 200.0)};
	vehicle distant{ahead(*this, 1100.0)};
	int first{0}; // two things for the lamps to be of
	int second{0};

	whole_scene() {
		gfx::local_lights::cab_light desk{.source = lamp_at(place + glm::dvec3{0.5, 0.2, 0.1}, &first), .local = {0.5f, 2.f, 7.f}};
		gfx::local_lights::cab_light dark{.source = lamp_at(place + glm::dvec3{-0.5, 0.2, 0.1}, &second), .local = {-3.f, 2.f, 7.f}};
		dark.source.cast_shadows = false;
		cab_lamps(own.object(), {desk, dark});
		shadows.update_cab(&own.object(), std::bit_cast<TModel3d const *>(&first), lamps.cab_lights(), 1);
		for (auto const slot : std::vector{shadows.cab_draws()}) {
			shadows.begin(slot);
			shadows.end(1);
		}
		lights_of(lamps) = {lamp_at(ahead(*this, 30.0), &first), lamp_at(ahead(*this, -50.0), &second), lamp_at(ahead(*this, 60.0))};
		shadows.update_lamps(lamps.lights(), place, 1, 1);
		for (auto const slot : std::vector{shadows.lamps()}) {
			shadows.begin_lamp(slot, false, 1, 1);
			shadows.end_lamp(1);
		}
		headlights.data = {headlights_of(own.object(), 1, 0.f), headlights_of(distant.object(), 0, 1000.f), headlights_of(other.object(), 0), headlights_of(own.object(), 0)};
		shadows.update_headlights({&headlights.data[2]}, 1);
		gfx::HeadlightProjector const projector{headlights.data[2]};
		// drawn a metre back, a frame ago
		shadows.begin_headlight(shadows.headlights().front(), projector.position + glm::dvec3{0.0, 0.0, 1.0}, projector.rotation, projector.projection, headlights.data[2].direction, 0);
		shadows.end_headlight(1);
	}
};

} // namespace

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

// the numbers below are those the code of both renderers gave for these lights before it became this one

TEST_CASE("light block: the sun first, then the cab, the headlights by their importance and the lamps seen") {
	whole_scene pass;
	gfx::SortHeadlights(pass.headlights, pass.place);
	pass.block.AddCabLamps(pass.lamps, pass.shadows);
	pass.block.AddHeadlights(pass.headlights, gfx::HeadlightConfig{}, pass.shadows);
	pass.block.AddLocalLights(pass.lamps, pass.shadows);
	CHECK(pass.block.Count() == 7);
	CHECK(pass.block.CabLamps() == 2);
	CHECK(pass.block.Headlights() == 2);
	CHECK(pass.block.Dropped() == 0);
	CHECK(pass.lamps.info().find(", placed 2, over capacity 0") != std::string::npos);
	auto const &lights{pass.data->lights};
	using enum gl::light_element::type_e;
	// the lamps of the cab: the one with a map, then the one which casts no shadows
	CHECK(lights[1].type == POINT);
	check_vector(lights[1].pos, {0.509223f, 0.198155f, -0.0377658f});
	check_vector(lights[1].headlight_weights, {0.f, 0.03f, 0.00195313f, 1.f});
	CHECK(lights[2].type == POINT);
	check_vector(lights[2].pos, {-0.447831f, 0.189566f, 0.252016f});
	check_vector(lights[2].headlight_weights, {-1.f, 1.f, 0.f, 0.f});
	// the headlights of the vehicle of the cab, then of the one 200 m away, with its map; not the brightest ones, over 1 km away
	CHECK(lights[3].type == HEADLIGHTS);
	check_vector(lights[3].pos, {0.473791f, 1.30524f, -5.29829f});
	check_vector(lights[3].dir, {-0.193301f, 0.00884597f, -0.9811f});
	check_vector(lights[3].color, {1.125f, 0.975f, 0.825f});
	CHECK(lights[3].in_cutoff == doctest::Approx(1.005f));
	CHECK(lights[3].out_cutoff == doctest::Approx(0.993f));
	CHECK(lights[3].linear == doctest::Approx(0.015f));
	CHECK(lights[3].quadratic == doctest::Approx(0.0015f));
	CHECK(lights[3].intensity == 1.f);
	CHECK(lights[3].ambient == 0.f);
	check_vector(lights[3].headlight_weights, {1.f, 0.5f, 0.25f, 0.f});
	CHECK(lights[4].type == HEADLIGHTS);
	check_vector(lights[4].pos, {-2.88923f, 1.57785f, -209.495f});
	check_vector(lights[4].headlight_weights, {1.f, 0.5f, 0.25f, 1.f});
	// the lamps of the scenery: the one with a map in the array of the lamps, and the farther one; not the one behind the camera
	CHECK(lights[5].type == POINT);
	check_vector(lights[5].pos, {0.f, 0.f, -30.f});
	CHECK(lights[5].linear == 1.f);
	check_vector(lights[5].headlight_weights, {0.f, 0.15f, 0.00390625f, 1.f});
	check_vector(lights[6].pos, {0.f, 0.f, -60.f});
	CHECK(lights[6].linear == 0.f);
	check_vector(lights[6].headlight_weights, {-1.f, 0.f, 0.f, 0.f});
}

TEST_CASE("light block: the matrices from the view to the beams and the shadow maps") {
	whole_scene pass;
	gfx::SortHeadlights(pass.headlights, pass.place);
	pass.block.AddCabLamps(pass.lamps, pass.shadows);
	pass.block.AddHeadlights(pass.headlights, gfx::HeadlightConfig{}, pass.shadows);
	pass.block.AddLocalLights(pass.lamps, pass.shadows);
	auto const &lights{pass.data->lights};
	check_matrix(lights[1].headlight_projection, {0.700966f, 0.00858913f, 0.713143f, 0.f, 0.0353234f, 0.998282f, -0.0467436f, 0.f, -0.71232f, 0.0579563f, 0.699458f, 0.f, 0.141963f, -2.f, -12.3468f, 1.f});
	check_matrix(lights[2].headlight_projection, glm::mat4{1.f});
	check_matrix(lights[3].headlight_projection, {11.1392f, -0.110511f, 0.f, -0.1933f, 0.0357559f, 11.4554f, 0.f, 0.00784729f, -2.70402f, -0.39623f, 0.f, -0.981108f, 11.4481f, 20.6916f, 84.75f, 79.8714f});
	check_matrix(lights[4].headlight_projection, {11.1392f, -0.110511f, 0.f, -0.1933f, 0.0357559f, 11.4554f, 0.f, 0.00784729f, -2.70402f, -0.39623f, 0.f, -0.981108f, -503.253f, -63.7118f, 84.75f, -121.12f});
	check_matrix(lights[5].headlight_projection, {0.957054f, 0.00858913f, 0.289781f, 0.f, 0.00858913f, 0.998282f, -0.0579563f, 0.f, -0.289781f, 0.0579563f, 0.955337f, 0.f, -8.69344f, 1.73869f, 28.6601f, 1.f});
	// from where the projector was when the map was drawn, a metre back
	check_matrix(pass.scene->headlight_shadow[0], {11.1392f, -0.110511f, 0.f, -0.1933f, 0.0357559f, 11.4554f, 0.f, 0.00784729f, -2.70402f, -0.39623f, 0.f, -0.981108f, -503.895f, -62.6373f, 84.75f, -120.127f});
	CHECK(pass.scene->headlight_shadow_params[0].x == doctest::Approx(8.52753e-05f));
	CHECK(pass.scene->headlight_shadow_params[0].y == 1.f);
}

TEST_CASE("light block: the dimmed headlights shine by half") {
	light_pass pass;
	vehicle owner{pass.place};
	owner.object().DimHeadlights = true;
	pass.headlights.data = {headlights_of(owner.object(), 0)};
	pass.block.AddHeadlights(pass.headlights, gfx::HeadlightConfig{}, pass.shadows);
	check_vector(pass.data->lights[1].color, {0.5625f, 0.4875f, 0.4125f});
}

TEST_CASE("light block: the headlights are taken up to 1 km, past one farther away, and none after one which is off") {
	auto const taken{[](std::vector<double> const &Distances, double const Off = -1.0) {
		light_pass pass;
		vehicle owner{pass.place};
		for (auto const distance : Distances) {
			auto light{headlights_of(owner.object(), 0, distance == Off ? 0.f : 1.f)};
			light.position = pass.place + glm::dvec3{distance, 0.0, 0.0};
			pass.headlights.data.push_back(light);
		}
		pass.block.AddHeadlights(pass.headlights, gfx::HeadlightConfig{}, pass.shadows);
		CHECK(pass.block.Dropped() == 0);
		return pass.block.Headlights();
	}};
	CHECK(taken({999.9}) == 1);
	CHECK(taken({1000.0}) == 1);
	CHECK(taken({1000.1}) == 0);
	CHECK(taken({1000.1, 10.0}) == 1);
	CHECK(taken({10.0, 20.0, 30.0}, 20.0) == 1);
}

TEST_CASE("light block: a full buffer keeps the cab, then the headlights, and counts what it left out") {
	light_pass pass;
	vehicle owner{pass.place};
	int cablamps{0};
	int headlights{0};
	std::uint32_t lit{0};
	std::uint32_t dropped{0};
	std::string placed;
	SUBCASE("the cab alone fills it") {
		cablamps = 1030;
		headlights = 3;
		lit = 0;
		dropped = 3;
		placed = ", placed 0, over capacity 7";
	}
	SUBCASE("the headlights fill it") {
		headlights = 1100;
		lit = 1023;
		dropped = 77;
		placed = ", placed 0, over capacity 7";
	}
	SUBCASE("some of the lamps have room") {
		headlights = 1020;
		lit = 1020;
		placed = ", placed 3, over capacity 4";
	}
	pass.cab_lamps(owner.object(), std::vector<gfx::local_lights::cab_light>(static_cast<std::size_t>(cablamps), {.source = lamp_at(pass.place)}));
	for (int index = 0; index < headlights; ++index) {
		pass.headlights.data.push_back(headlights_of(owner.object(), index));
	}
	// eight lamps, the second one behind the camera: neither placed nor left out
	lights_of(pass.lamps).assign(8, lamp_at(ahead(pass, 10.0)));
	lights_of(pass.lamps)[1] = lamp_at(ahead(pass, -100.0));
	pass.block.AddCabLamps(pass.lamps, pass.shadows);
	pass.block.AddHeadlights(pass.headlights, gfx::HeadlightConfig{}, pass.shadows);
	pass.block.AddLocalLights(pass.lamps, pass.shadows);
	CHECK(pass.block.Count() == gl::MAX_LIGHTS);
	CHECK(pass.block.CabLamps() == std::min(cablamps, 1023));
	CHECK(pass.block.Headlights() == lit);
	CHECK(pass.block.Dropped() == dropped);
	CHECK(pass.lamps.info().find(placed) != std::string::npos);
}

TEST_CASE("light block: the sun and the header") {
	whole_scene pass;
	test::setting const dynamiclights{Global.DynamicLightCount, 7};
	test::setting const harmonics{Global.gfx_ambient_sh, true};
	test::setting const prefiltered{Global.gfx_envmap_ggx, true};
	basic_light sun;
	sun.ambient = {0.2f, 0.3f, 0.4f, 1.f};
	sun.diffuse = {1.f, 0.9f, 0.7f, 1.f};
	sun.direction = {0.f, -1.f, 0.f};
	gfx::SortHeadlights(pass.headlights, pass.place);
	pass.block.AddHeadlights(pass.headlights, gfx::HeadlightConfig{}, pass.shadows);
	pass.block.Finish(sun, 0.4f, {0.3f, 0.4f, 0.5f}, true, true);
	auto const &data{*pass.data};
	CHECK(data.lights_total == 3);
	CHECK(data.lights_count == 3);
	CHECK(data.lights_clustered == 1);
	CHECK(data.env_ggx == 1);
	CHECK(data.sky_ambient_factor == 0.4f);
	check_vector(data.ambient, {0.08f, 0.12f, 0.16f});
	check_vector(data.fog_color, {0.3f, 0.4f, 0.5f});
	CHECK(data.lights[0].type == gl::light_element::type_e::DIR);
	check_vector(data.lights[0].dir, {-0.00858913f, -0.998282f, -0.0579563f});
	check_vector(data.lights[0].color, glm::vec3{0.4f, 0.36f, 0.28f} * simulation::Environment.light_intensity());
	CHECK(data.lights[0].intensity == 1.f);
	CHECK(data.lights[0].ambient == 0.f);
	// without the clusters the shading goes through no more headlights than dynamiclights
	Global.DynamicLightCount = 1;
	Global.gfx_ambient_sh = false;
	pass.block.Finish(sun, 0.4f, {}, false, false);
	CHECK(data.lights_total == 3);
	CHECK(data.lights_count == 2);
	CHECK(data.lights_clustered == 0);
	CHECK(data.env_ggx == 0);
	CHECK(data.sky_ambient_factor == 0.f);
	Global.DynamicLightCount = -1;
	pass.block.Finish(sun, 0.4f, {}, false, false);
	CHECK(data.lights_count == 1);
}
