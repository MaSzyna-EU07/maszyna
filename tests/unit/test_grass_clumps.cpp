#include "stdafx.h"
#include "doctest.h"

// the clumps of grass of the classic sceneries (scene/grassclumps.h): the crossed planes of grass.inc told from the rest of the
// shapes, and the places of the clumps made into chunks of the shader grass

#include "scene/grassclumps.h"

#include <cmath>
#include <numbers>
#include <vector>

namespace {

world_vertex vertex(glm::dvec3 const &position) {
	world_vertex result;
	result.position = position;
	result.normal = glm::vec3{0.f, 1.f, 0.f};
	return result;
}

// the triangles of grass.inc placed at foot: four planes 3 m across and 1.5 m tall through the middle, 45 degrees apart, each
// seen from both sides
void addClump(std::vector<world_vertex> &vertices, glm::dvec3 const &foot) {
	for (int turn = 0; turn < 4; ++turn) {
		auto const angle{turn * std::numbers::pi / 4.0};
		glm::dvec3 const side{1.5 * std::cos(angle), 0.0, 1.5 * std::sin(angle)};
		glm::dvec3 const up{0.0, 1.5, 0.0};
		for (auto const &[a, b] : {std::pair{-side, side}, std::pair{side, -side}}) {
			vertices.push_back(vertex(foot + a + up));
			vertices.push_back(vertex(foot + a));
			vertices.push_back(vertex(foot + b + up));
			vertices.push_back(vertex(foot + b));
			vertices.push_back(vertex(foot + b + up));
			vertices.push_back(vertex(foot + a));
		}
	}
}

// a flat triangle of the ground there
void addGround(std::vector<world_vertex> &vertices, glm::dvec3 const &corner) {
	vertices.push_back(vertex(corner));
	vertices.push_back(vertex(corner + glm::dvec3{10.0, 0.0, 0.0}));
	vertices.push_back(vertex(corner + glm::dvec3{0.0, 0.0, 10.0}));
}

// the density of the kind at the point of a chunk published
std::uint8_t densityAt(gfx::grass_chunk const &chunk, int const kind, glm::dvec2 const &point) {
	auto const step{static_cast<double>(chunk.size) / chunk.samples};
	auto const x{static_cast<int>(std::lround((point.x - chunk.corner.x) / step))};
	auto const z{static_cast<int>(std::lround((point.y - chunk.corner.y) / step))};
	auto const side{static_cast<std::size_t>(chunk.samples + 1)};
	return chunk.density[static_cast<std::size_t>(kind) * side * side + static_cast<std::size_t>(z) * side + x];
}

} // namespace

TEST_CASE("grass clumps: a plane of grass.inc is a clump, the ground and a wall are not") {
	std::vector<world_vertex> clump;
	addClump(clump, {100.0, 7.0, 200.0});
	for (std::size_t first = 0; first < clump.size(); first += 3) {
		auto const plane{scene::ClassicGrassClumps::PlaneOf(&clump[first])};
		REQUIRE(plane.has_value());
		CHECK(plane->foot.x == doctest::Approx(100.0));
		CHECK(plane->foot.y == doctest::Approx(7.0));
		CHECK(plane->foot.z == doctest::Approx(200.0));
		CHECK(plane->height == doctest::Approx(1.5f));
	}
	std::vector<world_vertex> ground;
	addGround(ground, {0.0, 0.0, 0.0});
	CHECK_FALSE(scene::ClassicGrassClumps::PlaneOf(ground.data()).has_value());
	// a plane of treesmall.inc with the grass (grass_l61), 3 m tall and across, high above the zero
	std::vector const smallPlane{vertex({1.5, 123.45, 0.0}), vertex({1.5, 126.45, 0.0}), vertex({-1.5, 126.45, 0.0})};
	REQUIRE(scene::ClassicGrassClumps::PlaneOf(smallPlane.data()).has_value());
	CHECK(scene::ClassicGrassClumps::PlaneOf(smallPlane.data())->height == doctest::Approx(3.f));
	// a wall 10 m tall
	std::vector const wall{vertex({0.0, 0.0, 0.0}), vertex({0.0, 10.0, 0.0}), vertex({3.0, 0.0, 0.0})};
	CHECK_FALSE(scene::ClassicGrassClumps::PlaneOf(wall.data()).has_value());
}

TEST_CASE("grass clumps: a clump met again is one, the planes of the clumps go into squares of 16 m") {
	scene::GrassClumps().Clear();
	std::vector<world_vertex> vertices;
	addClump(vertices, {100.0, 7.0, 200.0});
	// its triangles all found at one place, kept once
	for (std::size_t first = 0; first < vertices.size(); first += 3)
		scene::GrassClumps().Add(scene::ClassicGrassClumps::PlaneOf(&vertices[first])->foot, 0);
	CHECK(scene::GrassClumps().Count() == 1);
	scene::GrassClumps().Add({100.1, 7.0, 200.0}, 0); // the same clump twice in the scenery, as Calkowo has a few
	CHECK(scene::GrassClumps().Count() == 1);
	scene::GrassClumps().Add({100.5, 7.0, 200.0}, 0);
	CHECK(scene::GrassClumps().Count() == 2);
	CHECK(scene::ClassicGrassClumps::Square({100.0, 7.0, 200.0}) == scene::ClassicGrassClumps::Square({111.0, 0.0, 207.0}));
	CHECK(scene::ClassicGrassClumps::Square({100.0, 7.0, 200.0}) != scene::ClassicGrassClumps::Square({113.0, 7.0, 200.0}));
	CHECK(scene::ClassicGrassClumps::Square({-1.0, 0.0, 5.0}) != scene::ClassicGrassClumps::Square({1.0, 0.0, 5.0}));
	scene::GrassClumps().Clear();
	CHECK(scene::GrassClumps().Count() == 0);
}

TEST_CASE("grass clumps: the clumps near the camera make chunks of grass, dense at a clump, none away from it") {
	scene::GrassClumps().Clear();
	scene::GrassClumps().Add({100.0, 7.0, 100.0}, 0);
	scene::GrassClumps().Add({1000.0, 3.0, 1000.0}, 0); // far away

	std::vector<gfx::grass_kind> kinds(3); // of the heightmap terrain
	std::vector<gfx::grass_chunk> chunks;
	scene::GrassClumps().Publish({90.0, 8.0, 90.0}, 70.0, kinds, chunks);
	CHECK(kinds.size() == 5);
	REQUIRE(chunks.size() == 1);
	auto const &chunk{chunks.front()};
	CHECK(chunk.corner.x == doctest::Approx(64.0));
	CHECK(chunk.corner.y == doctest::Approx(64.0));
	CHECK(chunk.kinds[0] == 3);
	CHECK(chunk.kinds[1] == 4);
	CHECK(chunk.kinds[2] == -1);
	CHECK((chunk.id >> 63) == 1u);
	CHECK(chunk.low == doctest::Approx(7.f));
	CHECK(chunk.high == doctest::Approx(7.f));
	CHECK(densityAt(chunk, 0, {100.0, 100.0}) == 255);
	CHECK(densityAt(chunk, 0, {100.0, 101.0}) > 0);
	CHECK(densityAt(chunk, 0, {100.0, 102.0}) == 0);
	CHECK(densityAt(chunk, 1, {100.0, 100.0}) == 0);

	// the same version again, so the renderer doesn't make its textures anew
	std::vector<gfx::grass_kind> again(3);
	std::vector<gfx::grass_chunk> repeated;
	scene::GrassClumps().Publish({90.0, 8.0, 90.0}, 70.0, again, repeated);
	REQUIRE(repeated.size() == 1);
	CHECK(repeated.front().version == chunk.version);

	// a kind of grass added to the heightmap terrain moves the kinds of the clumps: a new version, so the renderer takes them anew
	std::vector<gfx::grass_kind> more(4);
	std::vector<gfx::grass_chunk> moved;
	scene::GrassClumps().Publish({90.0, 8.0, 90.0}, 70.0, more, moved);
	REQUIRE(moved.size() == 1);
	CHECK(moved.front().version != chunk.version);
	CHECK(moved.front().kinds[0] == 4);
	CHECK(densityAt(moved.front(), 0, {100.0, 100.0}) == 255);
	scene::GrassClumps().Clear();
}
