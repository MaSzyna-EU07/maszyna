#include "stdafx.h"
#include "doctest.h"

#include "rendering/common/precipitationcone.h"

#include <algorithm>

// the shells the rain and the snow of the cpu are drawn on (gfx::PrecipitationCone)

TEST_CASE("precipitation cone: four shells around the camera, closed at the ends, without a vertex which isn't there") {
	gfx::PrecipitationCone const cone{18};
	std::size_t const vertices{std::size_t{4} * 4 * 19};
	CHECK(cone.vertices.size() == vertices);
	CHECK(cone.uvs.size() == vertices);
	// a triangle of each quad at the ends, both in the middle row
	CHECK(cone.indices.size() == std::size_t{4} * 18 * (1 + 2 + 1) * 3);
	CHECK(std::ranges::max(cone.indices) < vertices);
	// the outer one 25 m wide and 250 m high
	CHECK(cone.vertices.front().y == doctest::Approx(250.f));
	auto const widest{std::ranges::max(cone.vertices, {}, [](glm::vec3 const &Vertex) { return Vertex.x; })};
	CHECK(widest.x < 25.f);
	CHECK(widest.x > 20.f);
}
