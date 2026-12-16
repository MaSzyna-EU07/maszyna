#include "stdafx.h"
#include "doctest.h"

// the grass of the heightmap terrain seen from afar (gfx.grass.far, rendering/common/fargrass.h): the colour of a field through
// the year, and the table of a chunk mat_terrain.glsl reads it from

#include "rendering/common/fargrass.h"

#include <array>
#include <cstdint>
#include <vector>

namespace {

gfx::grass_kind meadow() {
	gfx::grass_kind kind;
	kind.base = glm::vec3{0.05f, 0.12f, 0.03f};
	kind.tip = glm::vec3{0.20f, 0.40f, 0.08f};
	kind.dry = glm::vec3{0.45f, 0.38f, 0.20f};
	kind.seasonal = 1.f;
	return kind;
}

// the texel of a table Width wide, as rgba
glm::vec4 texel(std::vector<float> const &table, int const width, int const column, int const row) {
	auto const at{static_cast<std::size_t>((row * width + column) * 4)};
	return glm::vec4{table[at], table[at + 1], table[at + 2], table[at + 3]};
}

} // namespace

TEST_CASE("far grass: a meadow is green in summer and turns to its dry colour in winter") {
	auto const kind{meadow()};
	auto const summer{gfx::FarGrassColour(kind, gfx::GrassSeason(180))};
	auto const winter{gfx::FarGrassColour(kind, gfx::GrassSeason(20))};
	CHECK(summer.g > summer.r);
	CHECK(winter.r > winter.g * 0.9f);
	// between the roots and the tips, nearer the tips
	CHECK(summer.g > glm::mix(kind.base.g, kind.tip.g, 0.5f));
	CHECK(summer.g < kind.tip.g * 1.3f);
	// a kind which doesn't follow the seasons keeps its colour
	auto evergreen{kind};
	evergreen.seasonal = 0.f;
	auto const kept{gfx::FarGrassColour(evergreen, gfx::GrassSeason(20))};
	CHECK(kept.g == doctest::Approx(gfx::FarGrassColour(evergreen, gfx::GrassSeason(200)).g));
}

TEST_CASE("far grass: the table keeps the layers and adds the kinds, their distances and the densities") {
	int constexpr columns{8};
	std::vector<float> layers(columns * 2 * 4);
	for (std::size_t i = 0; i < layers.size(); ++i)
		layers[i] = static_cast<float>(i);
	// a chunk of 2 x 2 grass samples (3 x 3 points) with a meadow and a crop
	auto crop{meadow()};
	crop.archetype = 1;
	crop.reach = 200.f;
	std::vector const palette{meadow(), crop};
	std::vector<std::uint8_t> density(9 * 2, 0);
	density[4] = 255; // the meadow in the middle
	density[9 + 8] = 51; // the crop at the far corner
	gfx::far_grass_frame frame;
	frame.season = gfx::GrassSeason(180);
	frame.lod = gfx::GrassFrameLod(60.f, 70.f);
	frame.crops = 1.f;
	auto const paint{gfx::FarGrassPaint(2, density.data(), {0, 1, -1, -1}, palette)};
	REQUIRE(paint.side == 3);

	int width{0};
	int height{0};
	auto const table{gfx::FarGrassTable(layers, columns, paint, frame, width, height)};
	CHECK(width == columns);
	CHECK(height == 4 + 3);
	// the layers where they were
	CHECK(texel(table, width, 7, 1).w == doctest::Approx(layers.back()));
	CHECK(texel(table, width, 0, 0).x == doctest::Approx(0.f));
	// the kinds: drawn, the meadow taken over where its blades fade, the crop by its own reach
	CHECK(texel(table, width, 0, 2).w == doctest::Approx(1.f));
	CHECK(texel(table, width, 1, 2).w == doctest::Approx(1.f));
	CHECK(texel(table, width, 2, 2).w == doctest::Approx(0.f));
	CHECK(texel(table, width, 0, 3).x == doctest::Approx(60.f));
	CHECK(texel(table, width, 0, 3).y == doctest::Approx(70.f));
	CHECK(texel(table, width, 1, 3).y == doctest::Approx(200.f));
	CHECK(texel(table, width, 4, 3).x == doctest::Approx(3.f));
	// the densities, a kind to a channel
	CHECK(texel(table, width, 1, 4 + 1).x == doctest::Approx(1.f));
	CHECK(texel(table, width, 2, 4 + 2).y == doctest::Approx(0.2f));
	CHECK(texel(table, width, 0, 4).x == doctest::Approx(0.f));

	// without the crops (gfx.grass.crops 0) the crop isn't drawn, so the ground doesn't take its colour either
	frame.crops = 0.f;
	auto const nocrops{gfx::FarGrassTable(layers, columns, paint, frame, width, height)};
	CHECK(texel(nocrops, width, 1, 2).w == doctest::Approx(0.f));
	CHECK(texel(nocrops, width, 0, 2).w == doctest::Approx(1.f));
}

TEST_CASE("far grass: a chunk without grass keeps the table of its layers as it was") {
	std::vector<float> const layers(8 * 2 * 4, 1.f);
	int width{0};
	int height{0};
	auto const table{gfx::FarGrassTable(layers, 8, gfx::far_grass_paint{}, gfx::far_grass_frame{}, width, height)};
	CHECK(width == 8);
	CHECK(height == 2);
	CHECK(table == layers);
	CHECK(gfx::FarGrassPaint(0, nullptr, {0, -1, -1, -1}, {}).side == 0);
}
