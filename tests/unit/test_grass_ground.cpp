#include "stdafx.h"
#include "doctest.h"

// the grass of the ground of the classic sceneries (scene/grassground.h): the materials of the ground told apart by their names,
// and the triangles and the tracks about a chunk made into the grids of the shader grass

#include "scene/grassground.h"
#include "utilities/Globals.h"

#include <cmath>
#include <tuple>
#include <vector>

namespace {

using Ground = scene::ClassicGrassGround;

glm::dvec2 const corner{1024.0, -512.0};

// two triangles of the kind covering the chunk from x0 to x1 metres off its corner, all its depth and a metre beyond, at the height
void addRect(std::vector<Ground::Triangle> &triangles, int const kind, double const height, double const x0 = -1.0, double const x1 = Ground::chunkSize + 1.0) {
	glm::dvec3 const a{corner.x + x0, height, corner.y - 1.0};
	glm::dvec3 const b{corner.x + x1, height, corner.y - 1.0};
	glm::dvec3 const c{corner.x + x1, height, corner.y + Ground::chunkSize + 1.0};
	glm::dvec3 const d{corner.x + x0, height, corner.y + Ground::chunkSize + 1.0};
	triangles.emplace_back(std::array{a, b, c}, kind);
	triangles.emplace_back(std::array{a, c, d}, kind);
}

// the density of the kind at the point (metres from the corner)
int densityAt(Ground::Grids const &grids, int const kind, double const x, double const z) {
	auto const step{Ground::chunkSize / Ground::chunkSamples};
	auto const side{static_cast<std::size_t>(Ground::chunkSamples + 1)};
	auto const index{static_cast<std::size_t>(std::lround(z / step)) * side + static_cast<std::size_t>(std::lround(x / step))};
	return grids.density[static_cast<std::size_t>(kind) * side * side + index];
}

float heightAt(Ground::Grids const &grids, double const x, double const z) {
	auto const step{Ground::chunkSize / Ground::chunkCells};
	auto const side{static_cast<std::size_t>(Ground::chunkCells + 1)};
	return grids.heights[static_cast<std::size_t>(std::lround(z / step)) * side + static_cast<std::size_t>(std::lround(x / step))];
}

} // namespace

TEST_CASE("grass ground: the materials of the ground by their names") {
	CHECK(Ground::KindOf("grass_new") == 0);
	CHECK(Ground::KindOf("grassdarkgreen4") == 0);
	CHECK(Ground::KindOf("grassdarkgreen4_stonesfinedarkgray1_tp") == 0);
	CHECK(Ground::KindOf("textures\\grass2") == 0);
	CHECK(Ground::KindOf("trawa_4") == 0);
	CHECK(Ground::KindOf("grassdead3") == 1);
	CHECK(Ground::KindOf("grasbrown2") == 1);
	// no blades on a platform, on paving, on a field of crops, in the snow, nor on what isn't grass
	CHECK(Ground::KindOf("plateplatform_grass") == -1);
	CHECK(Ground::KindOf("peronowe\\trainz_kostkagrass1") == -1);
	CHECK(Ground::KindOf("field") == -1);
	CHECK(Ground::KindOf("zima/pole") == -1);
	CHECK(Ground::KindOf("zima/grass_new") == -1);
	CHECK(Ground::KindOf("asphalt1") == -1);
	CHECK(Ground::KindOf("graphite") == -1);
}

TEST_CASE("grass ground: level grass grows blades of its kind at its height") {
	std::vector<Ground::Triangle> triangles;
	addRect(triangles, 1, 7.5);
	auto const grids{Ground::Build(corner, triangles, {})};
	CHECK(grids.any);
	CHECK(densityAt(grids, 1, 10.0, 10.0) == 255);
	CHECK(densityAt(grids, 0, 10.0, 10.0) == 0);
	CHECK(heightAt(grids, 32.0, 32.0) == doctest::Approx(7.5));
	CHECK(grids.heights.size() == static_cast<std::size_t>((Ground::chunkCells + 1) * (Ground::chunkCells + 1)));
	CHECK(grids.density.size() == static_cast<std::size_t>(Ground::kindCount * (Ground::chunkSamples + 1) * (Ground::chunkSamples + 1)));
}

TEST_CASE("grass ground: a steep slope and the triangles of no grass grow nothing") {
	std::vector<Ground::Triangle> triangles;
	glm::dvec3 const a{corner.x, 0.0, corner.y};
	glm::dvec3 const b{corner.x + 64.0, 0.0, corner.y};
	glm::dvec3 const c{corner.x + 64.0, 100.0, corner.y + 64.0};
	triangles.emplace_back(std::array{a, b, c}, 0);
	addRect(triangles, -1, 0.0);
	CHECK_FALSE(Ground::Build(corner, triangles, {}).any);
}

TEST_CASE("grass ground: the blades stand on the topmost grass, not under a road laid on it, but under a roof") {
	std::vector<Ground::Triangle> triangles;
	addRect(triangles, 0, 0.0);
	addRect(triangles, 0, 2.0, -1.0, 20.0); // a terrace of grass over the first 20 m
	auto const grids{Ground::Build(corner, triangles, {})};
	CHECK(heightAt(grids, 10.0, 32.0) == doctest::Approx(2.0));
	CHECK(heightAt(grids, 40.0, 32.0) == doctest::Approx(0.0));

	std::vector<Ground::Triangle> covered;
	addRect(covered, 0, 0.0);
	addRect(covered, -1, 0.1, -1.0, 20.0); // a yard just over it
	addRect(covered, -1, 5.0, 30.0); // a roof from 30 m on
	auto const yard{Ground::Build(corner, covered, {})};
	CHECK(densityAt(yard, 0, 10.0, 32.0) == 0);
	CHECK(densityAt(yard, 0, 50.0, 32.0) == 255);
}

TEST_CASE("grass ground: no blades by a track, nor fading out by it, but under a bridge") {
	std::vector<Ground::Triangle> triangles;
	addRect(triangles, 0, 0.0);
	std::vector<Ground::Strip> strips;
	strips.emplace_back(glm::dvec3{corner.x + 32.0, 0.5, corner.y - 10.0}, glm::dvec3{corner.x + 32.0, 0.5, corner.y + 74.0}, 2.5);
	auto const grids{Ground::Build(corner, triangles, strips)};
	CHECK(densityAt(grids, 0, 32.0, 32.0) == 0);
	CHECK(densityAt(grids, 0, 34.0, 32.0) == 0);
	CHECK(densityAt(grids, 0, 30.0, 10.0) == 0);
	auto const edge{densityAt(grids, 0, 35.0, 32.0)};
	CHECK(edge > 0);
	CHECK(edge < 255);
	CHECK(densityAt(grids, 0, 40.0, 32.0) == 255);

	std::vector<Ground::Strip> bridge;
	bridge.emplace_back(glm::dvec3{corner.x + 32.0, 8.0, corner.y - 10.0}, glm::dvec3{corner.x + 32.0, 8.0, corner.y + 74.0}, 2.5);
	CHECK(densityAt(Ground::Build(corner, triangles, bridge), 0, 32.0, 32.0) == 255);
}

TEST_CASE("grass ground: the ground beyond the edge of the grass is as high as the grass by it") {
	std::vector<Ground::Triangle> triangles;
	addRect(triangles, 0, 3.0, -1.0, 20.0); // the grass on the first 20 m only
	auto const grids{Ground::Build(corner, triangles, {})};
	CHECK(heightAt(grids, 30.0, 32.0) == doctest::Approx(3.0));
	CHECK(heightAt(grids, 64.0, 64.0) == doctest::Approx(3.0));
	CHECK(densityAt(grids, 0, 30.0, 32.0) == 0);
}

TEST_CASE("grass ground: no blades while the ground shows its snow") {
	auto const saved{std::tuple{Global.gfx_grass, Global.grassGround, Global.Season, Global.Weather, Global.WinterTextures}};
	Global.gfx_grass = true;
	Global.grassGround = true;
	Global.WinterTextures = true;
	Global.Season = "summer:";
	Global.Weather = "clear:";
	CHECK(Ground::Wanted());
	Global.Season = "winter:";
	CHECK_FALSE(Ground::Wanted());
	Global.Season = "autumn:";
	Global.Weather = "snow:";
	CHECK_FALSE(Ground::Wanted());
	// without the winter textures the snowfall leaves the ground as it is
	Global.WinterTextures = false;
	CHECK(Ground::Wanted());
	std::tie(Global.gfx_grass, Global.grassGround, Global.Season, Global.Weather, Global.WinterTextures) = saved;
}
