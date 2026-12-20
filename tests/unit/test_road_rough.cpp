// the markings of an uneven road follow its waves as its surface does (the review of #715, #810)

#include "stdafx.h"
#include "doctest.h"

#include <array>
#include <vector>

#include "world/RoadRough.h"

namespace {

// the two corners of an end of a stripe 0.5 m wide at X along the median, U across the texture
std::array<world_vertex, 2> end(double const X, float const U) {
	glm::vec3 const up{0.f, 1.f, 0.f};
	return {world_vertex{{X, 0.0, 0.0}, up, {U, 0.f}}, world_vertex{{X, 0.0, 0.5}, up, {U, 1.f}}};
}

} // namespace

TEST_CASE("road rough: with markings the step is an eighth of the wave and none under 0.125 m, without them none under 0.25 m") {
	CHECK(RoadRoughStep(0.15, 6.0, true) == doctest::Approx(0.75));
	// a 1 m wave was made in steps of 0.25 m, a quarter of it, and the markings dipped into the surface from rough 10 cm
	CHECK(RoadRoughStep(0.15, 1.0, true) == doctest::Approx(0.125));
	// a very short wave doesn't go under 12.5 cm
	CHECK(RoadRoughStep(0.15, 0.5, true) == doctest::Approx(0.125));
	CHECK(RoadRoughStep(0.15, 1.0, false) == doctest::Approx(0.25));
	CHECK(RoadRoughStep(0.15, 6.0, false) == doctest::Approx(1.5));
	CHECK(RoadRoughStep(0.0, 6.0, true) == 0.0);
}

TEST_CASE("road rough: a stripe of a painted median is put down in pieces no longer than the step, across the whole median") {
	std::vector<world_vertex> lines;
	RoadHatchStripe(lines, end(0.0, 0.f), end(3.0, 1.f), 0.75);
	REQUIRE(lines.size() == 4 * 6);
	for (std::size_t piece = 0; piece < 4; ++piece) {
		CAPTURE(piece);
		auto const *const first{&lines[6 * piece]};
		CHECK(first[0].position.x == doctest::Approx(0.75 * piece));
		CHECK(first[1].position.x == doctest::Approx(0.75 * (piece + 1)));
		CHECK(first[0].texture.x == doctest::Approx(0.25 * piece));
		CHECK(first[2].position.z == doctest::Approx(0.5));
	}
	// on an even road in one piece, the corners as they were
	lines.clear();
	RoadHatchStripe(lines, end(0.0, 0.f), end(3.0, 1.f), 0.0);
	REQUIRE(lines.size() == 6);
	CHECK(lines[0].position == glm::dvec3{0.0, 0.0, 0.0});
	CHECK(lines[1].position == glm::dvec3{3.0, 0.0, 0.0});
	CHECK(lines[2].position == glm::dvec3{0.0, 0.0, 0.5});
	CHECK(lines[4].position == glm::dvec3{3.0, 0.0, 0.5});
	CHECK(lines[4].texture == glm::vec2{1.f, 1.f});
}

TEST_CASE("road rough: a stripe is also split across its width when the step is shorter than that") {
	std::vector<world_vertex> lines;
	// 0.5 m wide, a step of 0.25 m: two rows, and 3 m long: twelve pieces
	RoadHatchStripe(lines, end(0.0, 0.f), end(3.0, 1.f), 0.25);
	REQUIRE(lines.size() == 12 * 2 * 6);
	// the first piece: its first row ends at half the width, the second one starts there
	CHECK(lines[2].position.z == doctest::Approx(0.25));
	CHECK(lines[6 + 0].position.z == doctest::Approx(0.25));
	CHECK(lines[6 + 2].position.z == doctest::Approx(0.5));
	CHECK(lines[6 + 2].texture.y == doctest::Approx(1.f));
}
