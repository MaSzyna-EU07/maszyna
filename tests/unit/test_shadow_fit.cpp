#include "stdafx.h"
#include "doctest.h"
#include "light_stubs.h"

#include "rendering/common/shadowfit.h"
#include "rendering/openglcamera.h"
#include "simulation/simulation.h"
#include "utilities/Globals.h"
#include "vehicle/DynObj.h"
#include "vehicle/Train.h"

#include <array>
#include <bit>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

// the cascades of the sun shadows on the cpu side (rendering/common/shadowfit.cpp): what they cover and when a map of an earlier frame
// is kept, as it was when these tests were written

// the vehicle of a train, which only the game sets
template <auto Member_> struct shadow_train_vehicle {
	friend TDynamicObject *&shadow_vehicle_of(TTrain &Train) { return Train.*Member_; } // NOSONAR(cpp:S995) the member is given out to be changed
};
TDynamicObject *&shadow_vehicle_of(TTrain &Train);
template struct shadow_train_vehicle<&TTrain::DynamicObject>;

namespace {

using gfx::shadow_fit;

// a coordinate the way shadow_fit_bounds.comp stores it, so that the integers go in the order of the numbers
std::uint32_t ordered(float const Value) {
	auto const bits{std::bit_cast<std::uint32_t>(Value)};
	return (bits & 0x80000000u) != 0u ? ~bits : bits | 0x80000000u;
}

opengl_camera cameraAt(glm::dvec3 const &Position, glm::mat4 const &Modelview, glm::mat4 const &Projection) {
	opengl_camera camera;
	camera.position() = Position;
	camera.modelview() = Modelview;
	camera.projection() = Projection;
	return camera;
}

glm::mat4 const viewProjection{glm::perspective(glm::radians(45.f), 16.f / 9.f, 0.1f, 2000.f)};

// a measurement of a view from the origin along -z: pixels from 2 m to 150 m, in the first two cascades
struct measured {
	shadow_fit fit;
	shadow_fit::view view{.camera = glm::dvec3{0.0}, .projection = viewProjection, .rotation = glm::mat3{1.f}, .light = glm::mat3{1.f}, .range = shadow_fit::fixed_splits().back()};
	gl::shadow_fit_data data{fit.begin_measurement(view, 10)};

	measured() {
		data.samples = 100;
		data.depthmin = 2.f;
		data.depthmax = 150.f;
		data.splits = {2.f, 12.f, 60.f, 150.f};
		data.counts = {60, 40, 0, 0};
		bounds(0, {-4.f, -1.f, -12.f}, {4.f, 3.f, -2.f});
		bounds(1, {-20.f, -2.f, -60.f}, {20.f, 8.f, -12.f});
	}
	void bounds(std::size_t const Cascade, glm::vec3 const &Low, glm::vec3 const &High) {
		for (int axis = 0; axis < 3; ++axis) {
			data.bounds[Cascade * 8 + axis] = ordered(Low[axis]);
			data.bounds[Cascade * 8 + 4 + axis] = ordered(High[axis]);
		}
	}
};

// what came of fitting the cascades of a frame
struct fitted {
	bool done{false};
	std::string reason;
	std::array<float, gl::MAX_CASCADES + 1> splits{};
	shadow_fit::areas areas;
};

fitted fit(shadow_fit const &Fit, unsigned int const Frame, opengl_camera const &Camera, char const *Unavailable = nullptr) {
	fitted result;
	shadow_fit::fit_state state;
	result.done = Fit.fit(Frame, Camera, Unavailable, result.splits, result.areas, state);
	result.reason = state.reason != nullptr ? state.reason : "";
	return result;
}

// the corners of a slice of the view: a square across the light, which shines along -z
std::vector<glm::vec4> sliceOf(float const Half) {
	std::vector<glm::vec4> points;
	for (int corner = 0; corner < 8; ++corner) {
		points.emplace_back((corner & 1) ? Half : -Half, (corner & 2) ? Half : -Half, (corner & 4) ? 10.f : -10.f, 1.f);
	}
	return points;
}

} // namespace

TEST_CASE("shadow fit: the light is capped at the least angle over the ground") {
	test::setting<float> const angle{Global.gfx_shadow_angle_min, -0.2f};
	auto const high{shadow_fit::light_vector({0.6f, -0.8f, 0.f})};
	CHECK(high.x == doctest::Approx(0.6f));
	CHECK(high.y == doctest::Approx(-0.8f));
	auto const low{shadow_fit::light_vector({1.f, -0.05f, 0.f})};
	CHECK(low.y / low.x == doctest::Approx(-0.2f));
	CHECK(glm::length(low) == doctest::Approx(1.f));
	// the rotation takes the light to -z
	auto const along{shadow_fit::light_rotation({0.6f, -0.8f, 0.f}) * high};
	CHECK(along.x == doctest::Approx(0.f));
	CHECK(along.y == doctest::Approx(0.f));
	CHECK(along.z == doctest::Approx(-1.f));
}

TEST_CASE("shadow fit: the fixed cascades by the range and the size of the map") {
	test::setting<float> const range{Global.shadowtune.range, 320.f};
	{
		test::setting<unsigned int> const size{Global.shadowtune.map_size, 2048u};
		CHECK(shadow_fit::fixed_splits() == std::array{0.f, 10.f, 40.f, 320.f});
	}
	test::setting<unsigned int> const size{Global.shadowtune.map_size, 8192u};
	CHECK(shadow_fit::fixed_splits() == std::array{0.f, 40.f, 160.f, 1280.f});
}

TEST_CASE("shadow fit: the coordinates come back as they were stored") {
	for (auto const value : {0.f, 1.5f, -1.5f, 1.0e6f, -3.25e-4f}) {
		CHECK(shadow_fit::unorder(ordered(value)) == value);
	}
	CHECK(ordered(-2.f) < ordered(-1.f));
	CHECK(ordered(-1.f) < ordered(1.f));
}

TEST_CASE("shadow fit: the cascades cover the pixels measured") {
	test::setting<bool> const on{Global.gfx_shadow_sdsm, true};
	measured source;
	auto const here{cameraAt({0.0, 0.0, 0.0}, glm::mat4{1.f}, viewProjection)};
	CHECK(fit(source.fit, 11, here).reason == "no measurement yet");
	source.fit.arrived(source.data);

	auto const result{fit(source.fit, 11, here)};
	REQUIRE(result.done);
	CHECK(result.splits == std::array{0.f, 12.f, 60.f, 150.f});
	REQUIRE(result.areas[0].has_value());
	REQUIRE(result.areas[1].has_value());
	// nothing of the view in the last one: the whole slice
	CHECK_FALSE(result.areas[2].has_value());
	auto const &area{*result.areas[0]};
	CHECK(area.front().x < -4.f);
	CHECK(area.front().x > -5.f);
	CHECK(area.back().x > 4.f);
	CHECK(area.back().x < 5.f);

	// the camera moved since: where the scenery stayed and where the cab went along
	auto const moved{fit(source.fit, 11, cameraAt({3.0, 0.0, 0.0}, glm::mat4{1.f}, viewProjection))};
	REQUIRE(moved.done);
	CHECK(moved.areas[0]->front().x < -7.f);
	CHECK(moved.areas[0]->back().x > 4.f);
	CHECK(moved.areas[0]->back().x < 5.f);
}

TEST_CASE("shadow fit: a measurement which no longer holds isn't used") {
	measured source;
	source.fit.arrived(source.data);
	auto const here{cameraAt({0.0, 0.0, 0.0}, glm::mat4{1.f}, viewProjection)};
	CHECK_FALSE(fit(source.fit, 11, here).done);
	test::setting<bool> const on{Global.gfx_shadow_sdsm, true};
	CHECK(fit(source.fit, 16, here).done);
	CHECK(fit(source.fit, 17, here).reason == "the measurement is too old");
	CHECK(fit(source.fit, 11, here, "wireframe").reason == "wireframe");
	CHECK(fit(source.fit, 11, cameraAt({26.0, 0.0, 0.0}, glm::mat4{1.f}, viewProjection)).reason == "the camera jumped");
	auto const turned{glm::rotate(glm::mat4{1.f}, glm::radians(21.f), glm::vec3{0.f, 1.f, 0.f})};
	CHECK(fit(source.fit, 11, cameraAt({0.0, 0.0, 0.0}, turned, viewProjection)).reason == "the view turned too fast");
	auto const zoomed{glm::perspective(glm::radians(20.f), 16.f / 9.f, 0.1f, 2000.f)};
	CHECK(fit(source.fit, 11, cameraAt({0.0, 0.0, 0.0}, glm::mat4{1.f}, zoomed)).reason == "the field of view changed");
	{
		test::setting<float> const range{Global.shadowtune.range, Global.shadowtune.range + 10.f};
		CHECK(fit(source.fit, 11, here).reason == "the range of the shadows changed");
	}
	// one of another number is not the one waited for
	auto sky{source.fit.begin_measurement(source.view, 11)};
	sky.samples = 0;
	auto stranger{sky};
	stranger.measurement += 8;
	source.fit.arrived(stranger);
	CHECK(fit(source.fit, 12, here).done);
	source.fit.arrived(sky);
	CHECK(fit(source.fit, 12, here).reason == "only the sky in the view");
}

TEST_CASE("shadow fit: a slice of the view cut to the area of the pixels") {
	auto points{sliceOf(100.f)};
	auto size{0.f};
	CHECK(shadow_fit::fit_slice(points, nullptr, glm::mat3{1.f}, size) == 0.f);
	CHECK(size == 200.f);
	CHECK(points == sliceOf(100.f));

	std::array<glm::vec3, 8> area{};
	for (std::size_t corner = 0; corner < area.size(); ++corner) {
		area[corner] = {(corner & 1) ? 30.f : -10.f, (corner & 2) ? 300.f : 90.f, (corner & 4) ? 5.f : -5.f};
	}
	// 40 m across and 10 m the other way: steps of 4 m, a power of two from a sixteenth of the size up
	CHECK(shadow_fit::fit_slice(points, &area, glm::mat3{1.f}, size) == 4.f);
	CHECK(size == 200.f);
	REQUIRE(points.size() == 8);
	// the depth along the light stays the one of the slice
	CHECK(points.front() == glm::vec4{-10.f, 90.f, -10.f, 1.f});
	CHECK(points.back() == glm::vec4{30.f, 100.f, 10.f, 1.f});

	// an area beside the slice changes nothing
	for (auto &corner : area) {
		corner.x += 500.f;
	}
	points = sliceOf(100.f);
	CHECK(shadow_fit::fit_slice(points, &area, glm::mat3{1.f}, size) == 0.f);
	CHECK(points == sliceOf(100.f));
}

TEST_CASE("shadow fit: the far cascades keep the map of the frame before while nothing moves") {
	test::setting<int> const interval{Global.gfx_shadow_cascade_interval, 2};
	glm::dvec3 const place{5000.0, 20.0, -7000.0};
	// a map 100 m either way
	auto const drawn{cameraAt(place, glm::translate(glm::mat4{1.f}, glm::vec3{-place}), glm::ortho(-100.f, 100.f, -100.f, 100.f, -500.f, 500.f))};
	auto const kept{[&drawn, &place](std::size_t const Cascade, unsigned int const Frame, std::optional<unsigned int> const Drawnframe, float const Half = 90.f, glm::dvec3 const &Moved = {}) {
		return shadow_fit::keep_cascade(Cascade, Frame, Drawnframe, drawn, sliceOf(Half), place + Moved, place);
	}};
	CHECK(kept(1, 10, 9));
	CHECK(kept(2, 11, 10));
	// its turn to be drawn; the nearest one is drawn always, and one with nothing in its map
	CHECK_FALSE(kept(1, 11, 10));
	CHECK_FALSE(kept(2, 10, 9));
	CHECK_FALSE(kept(0, 11, 10));
	CHECK_FALSE(kept(1, 10, std::nullopt));
	CHECK_FALSE(kept(1, 10, 8));
	// the view out of the map, or the camera moved by however little
	CHECK_FALSE(kept(1, 10, 9, 101.f));
	CHECK_FALSE(kept(1, 10, 9, 90.f, {0.001, 0.0, 0.0}));
	{
		test::setting<int> const every{Global.gfx_shadow_cascade_interval, 1};
		CHECK_FALSE(kept(1, 10, 9));
	}

	// the vehicle of the player on the move: the shadow of its train would lag behind it in every other frame
	std::vector<std::byte> trainbytes(sizeof(TTrain));
	std::vector<std::byte> vehiclebytes(sizeof(TDynamicObject));
	auto *train{std::bit_cast<TTrain *>(trainbytes.data())};
	shadow_vehicle_of(*train) = std::bit_cast<TDynamicObject *>(vehiclebytes.data());
	test::setting<TTrain *> const driven{simulation::Train, train};
	CHECK(kept(1, 10, 9));
	test::setting<double> const speed{test::vehicle_speed(), -0.5};
	CHECK_FALSE(kept(1, 10, 9));
}
