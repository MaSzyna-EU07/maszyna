// characterisation of the temporal anti-aliasing shared by the renderers (rendering/common/temporalaa.h): the offsets of the frames and
// the matrices which take the pixels of a frame to the place they had in the last one. without a cab, whose vehicle these tests don't have

#include "stdafx.h"
#include "doctest.h"

#include "rendering/common/temporalaa.h"

#include <array>
#include <cmath>
#include <numbers>
#include <vector>

namespace {

glm::ivec2 const size{1920, 1080};
glm::mat4 const projection{glm::perspective(std::numbers::pi_v<float> / 3.f, 16.f / 9.f, 0.5f, 500.f)};

glm::dmat3 turned(double const Degrees) { return glm::dmat3{glm::rotate(glm::dmat4{1.0}, glm::radians(Degrees), glm::dvec3{0.0, 1.0, 0.0})}; }

// where a point of the world falls in the image, -1 to 1 across it, and its depth
glm::dvec3 seen(glm::mat4 const &Projection, glm::dmat3 const &View, glm::dvec3 const &Camera, glm::dvec3 const &Point) {
	auto const clip{glm::dmat4{Projection} * glm::dvec4{View * (Point - Camera), 1.0}};
	return glm::dvec3{clip} / clip.w;
}

glm::dvec3 taken(glm::mat4 const &Matrix, glm::dvec3 const &Place) {
	auto const clip{glm::dmat4{Matrix} * glm::dvec4{Place, 1.0}};
	return glm::dvec3{clip} / clip.w;
}

bool alike(glm::dvec3 const &Left, glm::dvec3 const &Right) { return glm::length(Left - Right) < 1e-4; }

bool identity(glm::mat4 const &Matrix) {
	for (int column = 0; column < 4; ++column)
		if (glm::length(Matrix[column] - glm::mat4{1.f}[column]) > 1e-4f)
			return false;
	return true;
}

} // namespace

TEST_CASE("temporal anti-aliasing: the offsets stay within a pixel and go round, each frame of a round has its own") {
	gfx::temporal_aa made;
	auto const next = [&made] {
		made.begin_frame(projection, turned(0.0), {}, nullptr, size);
		return made.jitter();
	};
	std::vector<glm::vec2> round;
	for (int frame = 0; frame < 8; ++frame) {
		auto const offset{next()};
		CHECK(glm::all(glm::lessThan(glm::abs(offset), glm::vec2{0.5f})));
		for (auto const &other : round)
			CHECK(glm::length(offset - other) > 0.05f);
		round.push_back(offset);
	}
	CHECK(glm::length(round[0] - glm::vec2{-0.25f, 1.f / 6.f}) < 1e-5f); // the second element of the halton sequence of 2 and 3
	for (auto const &offset : round)
		CHECK(next() == offset);
	made.set_phases(0); // at least one
	auto const only{next()};
	CHECK(next() == only);
}

TEST_CASE("temporal anti-aliasing: the image is moved by the offset, in pixels") {
	gfx::temporal_aa made;
	auto const moved{made.begin_frame(projection, turned(0.0), {}, nullptr, size)};
	glm::dvec3 const point{1.0, 0.5, -20.0};
	auto const shift{seen(moved, turned(0.0), {}, point) - seen(projection, turned(0.0), {}, point)};
	CHECK(shift.x * size.x * 0.5 == doctest::Approx(made.jitter().x).epsilon(1e-2));
	CHECK(shift.y * size.y * 0.5 == doctest::Approx(made.jitter().y).epsilon(1e-2));
	CHECK(std::abs(shift.z) < 1e-6);
}

TEST_CASE("temporal anti-aliasing: a frame like the last one has a history and moves nothing") {
	gfx::temporal_aa made;
	glm::dvec3 const camera{6'000'000.0, 100.0, -2'000'000.0};
	made.begin_frame(projection, turned(30.0), camera, nullptr, size);
	CHECK_FALSE(made.history_valid());
	CHECK(identity(made.reprojection()));
	auto const target{made.target()};
	made.begin_frame(projection, turned(30.0), camera, nullptr, size);
	CHECK(made.history_valid());
	CHECK(identity(made.world_future()));
	CHECK(identity(made.cab_future()));
	CHECK(identity(made.reprojection_without_offset()));
	CHECK(made.target() == 1 - target); // the images of the history take turns
	made.begin_frame(projection, turned(30.0), camera, nullptr, size);
	CHECK(made.target() == target);
}

TEST_CASE("temporal anti-aliasing: a point standing still is taken to where the last frame had it") {
	gfx::temporal_aa made;
	glm::dvec3 const origin{6'000'000.0, 100.0, -2'000'000.0}; // far from the zero of the world, as on a planet
	glm::dvec3 const before{origin};
	glm::dvec3 const now{origin + glm::dvec3{0.5, 0.0, -2.0}};
	auto const narrower{glm::perspective(std::numbers::pi_v<float> / 4.f, 16.f / 9.f, 0.5f, 500.f)};
	made.begin_frame(projection, turned(0.0), before, nullptr, size);
	auto const moved{made.begin_frame(narrower, turned(3.0), now, nullptr, size)};
	REQUIRE(made.history_valid());
	glm::dvec3 const offset{2.0 * made.jitter().x / size.x, 2.0 * made.jitter().y / size.y, 0.0};
	for (auto const &place : std::array<glm::dvec3, 3>{{{0.0, 0.0, -10.0}, {4.0, 1.0, -30.0}, {-20.0, -3.0, -100.0}}}) {
		CAPTURE(place.z);
		auto const point{origin + place};
		auto const last{seen(projection, turned(0.0), before, point)};
		// with the offset of this frame in both
		CHECK(alike(taken(made.reprojection(), seen(moved, turned(3.0), now, point)), last + offset));
		CHECK(alike(taken(made.reprojection_without_offset(), seen(narrower, turned(3.0), now, point)), last));
		// the shaders put the matrix of the future between the projection of this frame and the view
		CHECK(alike(taken(moved * made.world_future(), turned(3.0) * (point - now)), last + offset));
	}
}

TEST_CASE("temporal anti-aliasing: the history is dropped by a reset, an image of another size and a jump of the camera") {
	gfx::temporal_aa made;
	auto const history = [&made](glm::dvec3 const &Camera, glm::ivec2 const &Size) {
		made.begin_frame(projection, turned(0.0), Camera, nullptr, Size);
		return made.history_valid();
	};
	CHECK_FALSE(history({}, size));
	CHECK(history({49.0, 0.0, 0.0}, size));
	CHECK_FALSE(history({99.5, 0.0, 0.0}, size));
	CHECK(identity(made.world_future()));
	CHECK(history({99.5, 0.0, 0.0}, size));
	CHECK_FALSE(history({99.5, 0.0, 0.0}, {1280, 720}));
	CHECK(history({99.5, 0.0, 0.0}, {1280, 720}));
	made.reset();
	CHECK_FALSE(history({99.5, 0.0, 0.0}, {1280, 720}));
}
