// characterisation of the cascades of the sun shadows fitted to the depth of the view (rendering/common/shadowfit.h) and of the camera
// of the renderers they're made with (rendering/openglcamera.h)

#include "stdafx.h"
#include "doctest.h"

#include "light_stubs.h"

#include "rendering/common/shadowfit.h"
#include "rendering/openglcamera.h"
#include "utilities/Globals.h"
#include "utilities/utilities.h"
#include "world/worldgeometry.h"

#include <array>
#include <bit>
#include <cmath>
#include <cstdint>
#include <limits>
#include <numbers>
#include <optional>
#include <string>
#include <vector>

namespace {

constexpr std::size_t cascades{gl::MAX_CASCADES};

// the settings the fit reads, as the tests take them
struct shadow_settings {
	test::setting<bool> sdsm{Global.gfx_shadow_sdsm, true};
	test::setting<float> split{Global.gfx_shadow_sdsm_split, 0.9f};
	test::setting<unsigned int> size{Global.shadowtune.map_size, 2048u};
	test::setting<float> range{Global.shadowtune.range, 256.f};
	test::setting<float> angle{Global.gfx_shadow_angle_min, -0.2f};
	test::setting<int> interval{Global.gfx_shadow_cascade_interval, 4};
};

glm::mat4 const projection{glm::perspective(std::numbers::pi_v<float> * 0.5f, 1.f, 1.f, 1000.f)};

// a camera at Position, turned by Degrees around the vertical
opengl_camera camera(glm::dvec3 const &Position, float const Degrees = 0.f, glm::mat4 const &Projection = projection) {
	opengl_camera made;
	made.position() = Position;
	made.projection() = Projection;
	made.modelview() = glm::mat4{glm::rotate(glm::dmat4{1.0}, glm::radians(static_cast<double>(Degrees)), glm::dvec3{0.0, 1.0, 0.0}) * glm::translate(glm::dmat4{1.0}, -Position)};
	return made;
}

gfx::shadow_fit::view view(opengl_camera const &Camera) {
	gfx::shadow_fit::view made;
	made.camera = Camera.position();
	made.projection = Camera.projection();
	made.rotation = glm::mat3{Camera.modelview()};
	made.light = glm::mat3{1.f};
	made.range = 256.f;
	return made;
}

// a float as the passes on the graphics card store it, so that the lower number is the lower float (shadow_fit::unorder())
std::uint32_t ordered(float const Value) {
	auto const bits{std::bit_cast<std::uint32_t>(Value)};
	return (bits & 0x80000000u) != 0u ? ~bits : (bits | 0x80000000u);
}

// a measurement as it comes back: pixels from Low to High in the first cascade and none in the others
gl::shadow_fit_data measured(gl::shadow_fit_data Data, glm::vec3 const &Low, glm::vec3 const &High) {
	Data.samples = 100;
	Data.depthmin = 2.f;
	Data.depthmax = 120.f;
	Data.splits = {2.f, 10.f, 40.f, 120.f};
	Data.counts = {100, 0, 0, 0};
	for (int axis = 0; axis < 3; ++axis) {
		Data.bounds[axis] = ordered(Low[axis]);
		Data.bounds[4 + axis] = ordered(High[axis]);
	}
	return Data;
}

struct outcome {
	bool fitted{false};
	std::array<float, cascades + 1> splits{};
	gfx::shadow_fit::areas areas;
	gfx::shadow_fit::fit_state state;
	std::string reason() const { return state.reason != nullptr ? state.reason : ""; }
};

outcome fit(gfx::shadow_fit const &Fit, unsigned int const Frame, opengl_camera const &Camera, char const *Unavailable = nullptr) {
	outcome result;
	result.fitted = Fit.fit(Frame, Camera, Unavailable, result.splits, result.areas, result.state);
	return result;
}

// a fit with one measurement made at Camera in frame 10
gfx::shadow_fit fit_of(opengl_camera const &Camera, glm::vec3 const &Low = {-4.f, -2.f, -10.f}, glm::vec3 const &High = {4.f, 2.f, -2.f}) {
	gfx::shadow_fit made;
	made.arrived(measured(made.begin_measurement(view(Camera), 10), Low, High));
	return made;
}

// the eight corners of a box, the way the slices of the view are given
std::vector<glm::vec4> box(glm::vec3 const &Low, glm::vec3 const &High) {
	std::vector<glm::vec4> points;
	for (int corner = 0; corner < 8; ++corner)
		points.emplace_back((corner & 1) != 0 ? High.x : Low.x, (corner & 2) != 0 ? High.y : Low.y, (corner & 4) != 0 ? High.z : Low.z, 1.f);
	return points;
}

std::array<glm::vec3, 8> area(glm::vec3 const &Low, glm::vec3 const &High) {
	std::array<glm::vec3, 8> corners;
	auto const points{box(Low, High)};
	for (std::size_t corner = 0; corner < corners.size(); ++corner)
		corners[corner] = glm::vec3{points[corner]};
	return corners;
}

bool alike(glm::vec3 const &Left, glm::vec3 const &Right, float const Tolerance = 1e-4f) { return glm::length(Left - Right) < Tolerance; }

} // namespace

TEST_CASE("shadow fit: a measurement starts empty and is numbered, the newest which came back is taken") {
	shadow_settings const settings;
	gfx::shadow_fit made;
	CHECK(made.latest() == nullptr);
	auto const seen{view(camera({1.0, 2.0, 3.0}))};
	auto const first{made.begin_measurement(seen, 5)};
	CHECK(first.measurement == 1);
	CHECK(first.samples == 0);
	CHECK(first.depthmin == std::numeric_limits<float>::infinity());
	CHECK(first.depthmax == 0.f);
	for (std::size_t cascade = 0; cascade < cascades; ++cascade) {
		CHECK(first.counts[cascade] == 0);
		CHECK(first.bounds[cascade * 8] == 0xFFFFFFFFu);
		CHECK(first.bounds[cascade * 8 + 4] == 0u);
	}
	auto const second{made.begin_measurement(seen, 6)};
	CHECK(second.measurement == 2);

	made.arrived(gl::shadow_fit_data{}); // no measurement
	CHECK(made.latest() == nullptr);
	made.arrived(first);
	REQUIRE(made.latest() != nullptr);
	CHECK(made.latest()->frame == 5);
	CHECK(made.latest()->source.camera == glm::dvec3{1.0, 2.0, 3.0});
	made.arrived(second);
	CHECK(made.latest()->frame == 6);

	// one on its way for so long that eight more were made since is forgotten
	auto const late{made.begin_measurement(seen, 7)};
	for (unsigned int frame = 8; frame < 16; ++frame)
		made.begin_measurement(seen, frame);
	made.arrived(late);
	CHECK(made.latest()->frame == 6);
}

TEST_CASE("shadow fit: the bounds of the passes read back, the parameters given to them") {
	for (float const value : {-1000.5f, -1.f, 0.f, 0.25f, 7.f, 1e6f})
		CHECK(gfx::shadow_fit::unorder(ordered(value)) == value);
	CHECK(ordered(-2.f) < ordered(-1.f));
	CHECK(ordered(-1.f) < ordered(1.f));

	shadow_settings const settings;
	gfx::shadow_fit::view seen;
	seen.range = 256.f;
	CHECK(gfx::shadow_fit::bounds_params(seen) == glm::vec4{256.f, 0.5f, 16.f, 0.9f});
	seen.range = 1.f; // the nearest end stays before the farthest one
	CHECK(gfx::shadow_fit::bounds_params(seen) == glm::vec4{1.f, 0.25f, 1.f, 0.9f});
	test::setting const split{Global.gfx_shadow_sdsm_split, 3.f};
	CHECK(gfx::shadow_fit::bounds_params(seen).w == 1.f);
	CHECK(gfx::shadow_fit::margin_params() == glm::vec4{1.f, 0.05f, 0.f, 0.f});
}

TEST_CASE("shadow fit: the fixed cascades reach farther with a map larger than 2048") {
	shadow_settings const settings;
	CHECK(gfx::shadow_fit::fixed_splits() == std::array{0.f, 8.f, 32.f, 256.f});
	struct reach {
		unsigned int size; // of the map
		float factor; // how many times farther
	};
	for (auto const &map : {reach{1024, 1.f}, reach{4096, 2.f}, reach{8192, 4.f}}) {
		CAPTURE(map.size);
		auto const factor{map.factor};
		test::setting const size{Global.shadowtune.map_size, map.size};
		CHECK(gfx::shadow_fit::fixed_splits() == std::array{0.f, 8.f * factor, 32.f * factor, 256.f * factor});
	}
}

TEST_CASE("shadow fit: a low sun is taken for a higher one, on the plane and on a curved body") {
	shadow_settings const settings;
	// Sun: the direction of the light, down from the sun
	auto const high{glm::normalize(glm::vec3{0.3f, -0.9f, 0.1f})};
	CHECK(alike(gfx::shadow_fit::light_vector(high), high));
	CHECK(alike(gfx::shadow_fit::light_vector({1.f, -0.01f, 0.f}), glm::normalize(glm::vec3{1.f, -0.2f, 0.f})));
	CHECK(gfx::shadow_fit::light_up() == glm::vec3{0.f, 1.f, 0.f});
	// the light runs along -z of its own space
	CHECK(alike(gfx::shadow_fit::light_rotation(high) * high, {0.f, 0.f, -1.f}));

	struct body_restore {
		body_restore() = default;
		~body_restore() {
			world_geometry::set_current_body(world_geometry::body::plane());
			Global.pCamera.Pos = before;
		}
		body_restore(body_restore const &) = delete;
		body_restore &operator=(body_restore const &) = delete;
		glm::dvec3 before{Global.pCamera.Pos};
	};
	body_restore const restore;
	auto const planet{world_geometry::body::fictional_planet()};
	world_geometry::set_current_body(planet);
	Global.pCamera.Pos = planet.surface_along({0.6, 0.5, 0.62});
	auto const up{glm::vec3{planet.up(Global.pCamera.Pos)}};
	CHECK(alike(gfx::shadow_fit::light_up(), up));
	auto const level{glm::normalize(glm::cross(up, glm::vec3{0.f, 1.f, 0.f}))};
	auto const capped{gfx::shadow_fit::light_vector(level)};
	CHECK(alike(capped, glm::normalize(level - 0.2f * up)));
	auto const steep{glm::normalize(level - 2.f * up)};
	CHECK(alike(gfx::shadow_fit::light_vector(steep), steep));
	CHECK(alike(gfx::shadow_fit::light_rotation(steep) * steep, {0.f, 0.f, -1.f}));
}

TEST_CASE("shadow fit: when the cascades can't follow the depth of the view") {
	test::setting const maps{Global.gfx_shadowmap_enabled, true};
	test::setting const wireframe{Global.bWireFrame, false};
	test::setting const debug{DebugCameraFlag, false};
	test::setting const editor{EditorModeFlag, false};
	test::setting const flat{Global.EditorOrtho, false};
	auto const why = [](bool const Postprocessing = true, bool const Shadow = true, std::size_t const Views = 1) {
		auto const *reason{gfx::shadow_fit::unavailable(Postprocessing, Shadow, Views)};
		return std::string{reason != nullptr ? reason : ""};
	};
	CHECK(why().empty());
	CHECK(why(false) == "no post processing");
	CHECK(why(true, false) == "the shadows cover more than one view");
	CHECK(why(true, true, 2) == "the shadows cover more than one view");
	{
		test::setting const off{Global.gfx_shadowmap_enabled, false};
		CHECK(why() == "no shadow maps");
	}
	{
		test::setting const on{Global.bWireFrame, true};
		CHECK(why() == "wireframe");
	}
	{
		test::setting const on{DebugCameraFlag, true};
		CHECK(why() == "debug camera");
	}
	test::setting const top{Global.EditorOrtho, true};
	CHECK(why().empty()); // the view from above is only the editor's
	test::setting const edited{EditorModeFlag, true};
	CHECK(why() == "orthographic view");
}

TEST_CASE("shadow fit: the area of a cascade covers its pixels with a margin, a cascade without any the whole slice") {
	shadow_settings const settings;
	auto const eye{camera({100.0, 5.0, -50.0})};
	auto const result{fit(fit_of(eye), 12, eye)};
	CHECK(result.fitted);
	CHECK(result.state.fitted);
	CHECK(result.reason().empty());
	CHECK(result.state.age == 2);
	CHECK(result.state.depthmin == 2.f);
	CHECK(result.state.depthmax == 120.f);
	CHECK(result.splits == std::array{0.f, 10.f, 40.f, 120.f}); // the first one from the camera on
	REQUIRE(result.areas[0].has_value());
	// a quarter of a metre and a hundredth of the size: 8 m across
	CHECK(alike((*result.areas[0])[0], {-4.33f, -2.33f, -10.33f}, 0.01f));
	CHECK(alike((*result.areas[0])[7], {4.33f, 2.33f, -1.67f}, 0.01f));
	CHECK_FALSE(result.areas[1].has_value());
	CHECK_FALSE(result.areas[2].has_value());
}

TEST_CASE("shadow fit: the area covers where the camera went since and what it turned to") {
	shadow_settings const settings;
	auto const fitted{fit_of(camera({100.0, 5.0, -50.0}))};
	// 3 m along x: the scenery is 3 m back from the camera now, the cab moved along with it
	auto const moved{fit(fitted, 11, camera({103.0, 5.0, -50.0}))};
	REQUIRE(moved.areas[0].has_value());
	CHECK(alike((*moved.areas[0])[0], {-7.36f, -2.36f, -10.36f}, 0.01f));
	CHECK(alike((*moved.areas[0])[7], {4.36f, 2.36f, -1.64f}, 0.01f));

	auto const turned{fit(fitted, 11, camera({100.0, 5.0, -50.0}, 10.f))};
	REQUIRE(turned.areas[0].has_value());
	CHECK(turned.state.turn == doctest::Approx(10.f).epsilon(1e-3));
	// the reach of the cascade, 10 m and 3 more, times the chord of the turn
	auto const wider{13.f * 2.f * std::sin(glm::radians(5.f))};
	CHECK(alike((*turned.areas[0])[7], glm::vec3{4.33f, 2.33f, -1.67f} + wider, 0.01f));
}

TEST_CASE("shadow fit: a measurement which doesn't hold any more leaves the fixed cascades, with the reason") {
	shadow_settings const settings;
	auto const eye{camera({0.0, 0.0, 0.0})};
	auto const fitted{fit_of(eye)};
	CHECK(fit(fitted, 16, eye).fitted);
	auto const why = [&](gfx::shadow_fit const &Fit, unsigned int const Frame, opengl_camera const &Camera, char const *Unavailable = nullptr) {
		auto const result{fit(Fit, Frame, Camera, Unavailable)};
		CHECK_FALSE(result.fitted);
		CHECK_FALSE(result.state.fitted);
		return result.reason();
	};
	CHECK(why(gfx::shadow_fit{}, 1, eye) == "no measurement yet");
	CHECK(why(fitted, 11, eye, "wireframe") == "wireframe");
	CHECK(why(fitted, 17, eye) == "the measurement is too old");
	CHECK(fit(fitted, 11, camera({0.0, 0.0, 24.0})).fitted);
	CHECK(why(fitted, 11, camera({0.0, 0.0, 26.0})) == "the camera jumped");
	CHECK(fit(fitted, 11, camera({0.0, 0.0, 0.0}, 19.f)).fitted);
	CHECK(why(fitted, 11, camera({0.0, 0.0, 0.0}, 21.f)) == "the view turned too fast");
	CHECK(why(fitted, 11, camera({0.0, 0.0, 0.0}, 0.f, glm::perspective(1.4f, 1.f, 1.f, 1000.f))) == "the field of view changed");
	{
		test::setting const range{Global.shadowtune.range, 512.f};
		CHECK(why(fitted, 11, eye) == "the range of the shadows changed");
	}
	{
		test::setting const off{Global.gfx_shadow_sdsm, false};
		CHECK(why(fitted, 11, eye, "wireframe").empty()); // not asked for, so nothing to explain
	}
	gfx::shadow_fit sky;
	sky.arrived(sky.begin_measurement(view(eye), 10));
	CHECK(why(sky, 11, eye) == "only the sky in the view");
	gfx::shadow_fit broken;
	auto data{measured(broken.begin_measurement(view(eye), 10), {}, {})};
	data.splits[3] = std::numeric_limits<float>::infinity();
	broken.arrived(data);
	CHECK(why(broken, 11, eye) == "invalid measurement");
}

TEST_CASE("shadow fit: cascades too close to each other are put apart, bounds which make no box are left out") {
	shadow_settings const settings;
	auto const eye{camera({0.0, 0.0, 0.0})};
	gfx::shadow_fit made;
	auto data{measured(made.begin_measurement(view(eye), 10), {1.f, 0.f, 0.f}, {-1.f, 1.f, 1.f})};
	data.splits = {0.5f, 0.6f, 0.7f, 20.f};
	made.arrived(data);
	auto const result{fit(made, 10, eye)};
	CHECK(result.fitted);
	CHECK(result.splits == std::array{0.f, 1.5f, 3.f, 20.f});
	CHECK_FALSE(result.areas[0].has_value());
}

TEST_CASE("shadow fit: the slice of the view cut down to the area across the light, not along it") {
	glm::mat3 const light{1.f};
	auto points{box({-50.f, -20.f, -100.f}, {50.f, 20.f, 0.f})};
	auto size{0.f};
	CHECK(gfx::shadow_fit::fit_slice(points, nullptr, light, size) == 0.f);
	CHECK(size == 100.f);
	CHECK(points.size() == 8);

	auto const inside{area({-10.f, -5.f, -30.f}, {30.f, 40.f, -10.f})}; // past the slice at the top
	CHECK(gfx::shadow_fit::fit_slice(points, &inside, light, size) == 4.f); // 40 m across: the next power of two of its 1/16
	CHECK(size == 100.f);
	REQUIRE(points.size() == 8);
	CHECK(points[0] == glm::vec4{-10.f, -5.f, -100.f, 1.f});
	CHECK(points[7] == glm::vec4{30.f, 20.f, 0.f, 1.f});

	// an area beside the slice isn't used
	points = box({-50.f, -20.f, -100.f}, {50.f, 20.f, 0.f});
	auto const beside{area({60.f, 0.f, 0.f}, {70.f, 10.f, 10.f})};
	CHECK(gfx::shadow_fit::fit_slice(points, &beside, light, size) == 0.f);
	CHECK(points[0] == glm::vec4{-50.f, -20.f, -100.f, 1.f});

	// across the light: with the light along x that is z and y
	auto const sideways{glm::mat3{glm::rotate(glm::mat4{1.f}, glm::radians(90.f), glm::vec3{0.f, 1.f, 0.f})}};
	points = box({-50.f, -20.f, -10.f}, {50.f, 20.f, 0.f});
	CHECK(gfx::shadow_fit::fit_slice(points, nullptr, sideways, size) == 0.f);
	CHECK(size == doctest::Approx(40.f));
}

TEST_CASE("shadow fit: a far cascade keeps its map between its turns, while it holds the view") {
	shadow_settings const settings;
	glm::dvec3 const eye{10.0, 0.0, 0.0};
	opengl_camera drawn;
	drawn.position() = eye;
	drawn.projection() = glm::ortho(-20.f, 20.f, -20.f, 20.f, -100.f, 100.f);
	drawn.modelview() = glm::mat4{1.f};
	auto const slice{box({-10.f, -10.f, -500.f}, {10.f, 10.f, 500.f})}; // along the light the map needn't hold it
	auto const kept = [&](std::size_t const Cascade, unsigned int const Frame, std::optional<unsigned int> const Drawnframe) {
		return gfx::shadow_fit::keep_cascade(Cascade, Frame, Drawnframe, drawn, slice, eye);
	};
	CHECK(kept(1, 101, 100));
	CHECK_FALSE(kept(0, 101, 100)); // the nearest one is drawn every frame
	CHECK_FALSE(kept(1, 101, std::nullopt));
	CHECK_FALSE(kept(1, 105, 101)); // as many frames ago as the interval
	CHECK_FALSE(kept(1, 103, 101)); // its turn
	CHECK(kept(2, 103, 101));
	CHECK_FALSE(kept(2, 102, 101)); // and that of the other one
	{
		test::setting const always{Global.gfx_shadow_cascade_interval, 1};
		CHECK_FALSE(kept(1, 101, 100));
	}
	CHECK(gfx::shadow_fit::keep_cascade(1, 101, 100, drawn, slice, eye + glm::dvec3{9.0, 0.0, 0.0})); // the view moved, within the map
	CHECK_FALSE(gfx::shadow_fit::keep_cascade(1, 101, 100, drawn, slice, eye + glm::dvec3{11.0, 0.0, 0.0})); // and out of it
	CHECK_FALSE(gfx::shadow_fit::keep_cascade(1, 101, 100, drawn, box({-10.f, -10.f, 0.f}, {21.f, 10.f, 1.f}), eye)); // past the map
	// the map drawn around another place
	drawn.position() = eye - glm::dvec3{11.0, 0.0, 0.0};
	CHECK_FALSE(kept(1, 101, 100));
	drawn.position() = eye - glm::dvec3{9.0, 0.0, 0.0};
	CHECK(kept(1, 101, 100));
}

TEST_CASE("renderer camera: the corners of the view around the camera, and what is in it") {
	auto made{camera({1000.0, 0.0, 0.0})};
	made.update_frustum();
	auto const &corners{made.frustum_points()};
	REQUIRE(corners.size() == 8);
	CHECK(alike(glm::vec3{corners[0]}, {-1.f, -1.f, -1.f}));
	CHECK(alike(glm::vec3{corners[2]}, {1.f, 1.f, -1.f}));
	CHECK(alike(glm::vec3{corners[6]}, {1000.f, 1000.f, -1000.f}, 5.f));
	CHECK(made.visible(scene::bounding_area{{1000.0, 0.0, -100.0}, 1.f}));
	CHECK_FALSE(made.visible(scene::bounding_area{{1000.0, 0.0, 100.0}, 1.f}));
	CHECK(made.visible(scene::bounding_area{{1000.0, 0.0, 100.0}, 200.f}));

	// the planes of another projection, the camera keeps its own
	made.update_frustum(glm::perspective(std::numbers::pi_v<float> * 0.5f, 1.f, 1.f, 50.f));
	CHECK_FALSE(made.visible(scene::bounding_area{{1000.0, 0.0, -100.0}, 1.f}));
	CHECK(made.projection() == projection);
}

TEST_CASE("renderer camera: the view of a lamp is the box of its reach, also far from the zero of the world") {
	for (auto const &lamp : {glm::dvec3{5.0, 6.0, 7.0}, glm::dvec3{6'400'000.0, 100.0, -3'000'000.0}}) {
		CAPTURE(lamp.x);
		opengl_camera made;
		made.SetLampView(lamp, 10.f);
		CHECK(made.position() == lamp);
		CHECK(made.visible(scene::bounding_area{lamp + glm::dvec3{10.4, 0.0, 0.0}, 0.5f}));
		CHECK_FALSE(made.visible(scene::bounding_area{lamp + glm::dvec3{10.6, 0.0, 0.0}, 0.5f}));
		CHECK(made.visible(scene::bounding_area{lamp - glm::dvec3{0.0, 0.0, 10.4}, 0.5f}));
		CHECK_FALSE(made.visible(scene::bounding_area{lamp - glm::dvec3{0.0, 0.0, 10.6}, 0.5f}));
	}
}

TEST_CASE("renderer camera: the view of a headlight looks where the headlight is turned, to the reach of its shadows") {
	glm::dvec3 const lamp{100.0, 2.0, 300.0};
	// turned to +x: what is at +x of the lamp is at -z of its view
	auto const rotation{glm::mat3{glm::rotate(glm::mat4{1.f}, glm::radians(90.f), glm::vec3{0.f, 1.f, 0.f})}};
	REQUIRE(alike(rotation * glm::vec3{1.f, 0.f, 0.f}, {0.f, 0.f, -1.f}));
	opengl_camera made;
	made.SetProjectorView(lamp, rotation, projection, glm::perspective(std::numbers::pi_v<float> * 0.5f, 1.f, 1.f, 50.f));
	CHECK(made.position() == lamp);
	CHECK(made.projection() == projection);
	CHECK(made.visible(scene::bounding_area{lamp + glm::dvec3{40.0, 0.0, 0.0}, 1.f}));
	CHECK_FALSE(made.visible(scene::bounding_area{lamp + glm::dvec3{60.0, 0.0, 0.0}, 1.f}));
	CHECK_FALSE(made.visible(scene::bounding_area{lamp - glm::dvec3{40.0, 0.0, 0.0}, 1.f}));
}
