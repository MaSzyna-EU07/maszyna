#include "stdafx.h"
#include "doctest.h"

// the grass of the heightmap terrain seen from afar (gfx.grass.far, rendering/common/fargrass.h): the colour of a field through
// the year, and the table of a chunk mat_terrain.glsl reads it from

#include "rendering/common/fargrass.h"

#include <array>
#include <cstdint>
#include <filesystem>
#include <format>
#include <fstream>
#include <sstream>
#include <string>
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

// the colour of a field of the kind on a day of the year, with gfx.grass.winter
glm::vec3 coloured(gfx::grass_kind const &kind, int const day) {
	auto const season{gfx::GrassSeason(day)};
	return gfx::FarGrassColour(kind, season, gfx::GrassDormancy(season));
}

// a chunk of 2 x 2 grass samples painted full with a meadow and a crop, on a summer day
struct meadow_and_crop {
	gfx::far_grass_paint paint;
	gfx::far_grass_frame frame;
	int width{0};

	meadow_and_crop() {
		std::vector<std::uint8_t> const density(9 * 2, 255);
		auto crop{meadow()};
		crop.archetype = 1;
		paint = gfx::FarGrassPaint(2, density.data(), {0, 1, -1, -1}, {meadow(), crop});
		frame.season = gfx::GrassSeason(180);
		frame.lod = gfx::GrassFrameLod(60.f, 70.f);
	}
	// the table of the chunk as the frame stands
	std::vector<float> table() {
		int height{0};
		std::vector const layers(8 * 2 * 4, 0.f);
		return gfx::FarGrassTable(layers, 8, paint, frame, width, height);
	}
};

} // namespace

TEST_CASE("far grass: a meadow is green in summer and browner in winter") {
	auto const kind{meadow()};
	auto const summer{coloured(kind, 180)};
	auto const winter{coloured(kind, 20)};
	CHECK(summer.g > summer.r);
	CHECK(winter.r > winter.g * 0.9f);
	// between the roots and the tips, nearer the tips
	CHECK(summer.g > glm::mix(kind.base.g, kind.tip.g, 0.5f));
	CHECK(summer.g < kind.tip.g * 1.3f);
	// a kind which doesn't follow the seasons keeps its colour
	auto evergreen{kind};
	evergreen.seasonal = 0.f;
	auto const kept{coloured(evergreen, 20)};
	CHECK(kept.g == doctest::Approx(coloured(evergreen, 200).g));
}

TEST_CASE("far grass: dormant from the late autumn till the early spring") {
	for (int const day : {1, 20, 65, 330, 345, 366}) {
		CAPTURE(day);
		CHECK(gfx::GrassDormancy(gfx::GrassSeason(day)) == doctest::Approx(1.f));
	}
	for (int const day : {110, 135, 180, 240, 275}) {
		CAPTURE(day);
		CHECK(gfx::GrassDormancy(gfx::GrassSeason(day)) == doctest::Approx(0.f));
	}
	auto const kind{meadow()};
	auto const winter{coloured(kind, 20)};
	// without gfx.grass.winter it only dries out, as before
	CHECK(gfx::FarGrassColour(kind, gfx::GrassSeason(20), 0.f).r > winter.r);
	// a muddy green, darker than straw: four brown blades and a lush green one
	auto const summer{coloured(kind, 180)};
	CHECK(winter.r / winter.g > 1.5f * summer.r / summer.g);
	auto const lush{glm::mix(kind.base, kind.tip * glm::mix(glm::vec3{1.f}, gfx::grassSpring, gfx::grassLushFresh), 0.7f)};
	auto const muddy{(winter - lush * gfx::grassLush) / (1.f - gfx::grassLush)};
	CHECK(muddy.r > muddy.g * 1.15f);
	CHECK(winter.g > winter.b);
	CHECK(winter.r < kind.dry.r * 0.8f);
	auto straw{kind};
	straw.base = kind.dry * 0.45f;
	straw.tip = kind.dry;
	auto const dead{coloured(straw, 20)};
	CHECK(winter.g / winter.r > dead.g / dead.r);
}

TEST_CASE("far grass: the crops and the fields green all winter don't go dormant") {
	CHECK(gfx::GrassKindDormancy(meadow(), 0.5f) == doctest::Approx(0.5f));
	auto lawn{meadow()};
	lawn.seasonal = 0.6f;
	CHECK(gfx::GrassKindDormancy(lawn, 1.f) == doctest::Approx(0.6f));
	auto cereal{meadow()};
	cereal.archetype = 1;
	// the young winter crop of the editor is of blades of grass, with a distance of its own
	auto young{meadow()};
	young.reach = 150.f;
	// that of the older palettes has none
	auto old{meadow()};
	old.seasonal = 0.3f;
	auto const season{gfx::GrassSeason(20)};
	for (auto const &kind : {cereal, young, old}) {
		CHECK(gfx::GrassKindDormancy(kind, 1.f) == 0.f);
		CHECK(gfx::FarGrassColour(kind, season, 1.f) == gfx::FarGrassColour(kind, season, 0.f));
	}
}

TEST_CASE("far grass: the dormant grass of the shader is the one seen from afar") {
	std::ifstream const file{std::filesystem::path{EU07_GAME_DATA} / ".." / "shaders" / "common" / "grass_plant.glsl"};
	std::stringstream read;
	read << file.rdbuf();
	auto const text{read.str()};
	auto const colour{[](glm::vec3 const &value) { return std::format("vec3({:.2f}, {:.2f}, {:.2f});", value.r, value.g, value.b); }};
	CHECK(text.find(std::format("GRASS_LUSH = {:.1f};", gfx::grassLush)) != std::string::npos);
	CHECK(text.find(std::format("GRASS_LUSH_FRESH = {:.1f};", gfx::grassLushFresh)) != std::string::npos);
	CHECK(text.find("GRASS_MUD = " + colour(gfx::grassMud)) != std::string::npos);
	CHECK(text.find("GRASS_SPRING = " + colour(gfx::grassSpring)) != std::string::npos);
}

TEST_CASE("far grass: the sward of the shader is the one seen from afar and counted on the cpu") {
	std::ifstream const file{std::filesystem::path{EU07_GAME_DATA} / ".." / "shaders" / "common" / "grass_natural.glsl"};
	std::stringstream read;
	read << file.rdbuf();
	auto const text{read.str()};
	CHECK(text.find(std::format("NATURAL_ALBEDO = {:.2f};", gfx::grassNaturalAlbedo)) != std::string::npos);
	CHECK(text.find(std::format("NATURAL_WHOLE = {:.1f};", gfx::grassNaturalWhole)) != std::string::npos);
	CHECK(text.find(std::format("WINTER_LOW = {:.2f};", gfx::grassWinterLow)) != std::string::npos);
	CHECK(text.find(std::format("WINTER_TALL = {:.1f};", gfx::grassWinterTall)) != std::string::npos);
	CHECK(text.find(std::format("WINTER_BLEACH = {:.2f};", gfx::grassWinterBleach)) != std::string::npos);
	auto const &straw{gfx::grassWinterStraw};
	CHECK(text.find(std::format("WINTER_STRAW = vec3({:.2f}, {:.2f}, {:.2f});", straw.r, straw.g, straw.b)) != std::string::npos);
}

TEST_CASE("far grass: the ground is told of the sward (gfx.grass.natural) and takes its darker colour") {
	meadow_and_crop field;
	auto const plain{field.table()};
	field.frame.natural = true;
	auto const sward{field.table()};
	CHECK(texel(plain, field.width, 4, 3).y == 0.f);
	CHECK(texel(sward, field.width, 4, 3).y == 1.f);
	CHECK(texel(sward, field.width, 4, 3).x == texel(plain, field.width, 4, 3).x);
	CHECK(texel(sward, field.width, 0, 2).g < texel(plain, field.width, 0, 2).g);
	// the crop is no part of it, and the shader is told so: the ground under it and beyond it stays as it was
	CHECK(texel(sward, field.width, 1, 2) == texel(plain, field.width, 1, 2));
	CHECK(texel(sward, field.width, 0, 3).w >= 0.f);
	CHECK(texel(sward, field.width, 1, 3).w < 0.f);
	CHECK(texel(plain, field.width, 0, 3).w == 0.f);
	CHECK(texel(plain, field.width, 1, 3).w == 0.f);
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
	// a kind of the default density covers the ground as the cover was fitted to
	CHECK(texel(table, width, 0, 3).z == doctest::Approx(1.f));
	// the densities, a kind to a channel
	CHECK(texel(table, width, 1, 4 + 1).x == doctest::Approx(1.f));
	CHECK(texel(table, width, 2, 4 + 2).y == doctest::Approx(0.2f));
	CHECK(texel(table, width, 0, 4).x == doctest::Approx(0.f));

	// dormant (gfx.grass.winter) the meadow has another colour, the crop its own
	frame.dormant = 1.f;
	auto const dormant{gfx::FarGrassTable(layers, columns, paint, frame, width, height)};
	CHECK(texel(dormant, width, 0, 2).g < texel(table, width, 0, 2).g);
	CHECK(texel(dormant, width, 1, 2) == texel(table, width, 1, 2));
	// without the crops (gfx.grass.crops 0) the crop isn't drawn, so the ground doesn't take its colour either
	frame.crops = 0.f;
	auto const nocrops{gfx::FarGrassTable(layers, columns, paint, frame, width, height)};
	CHECK(texel(nocrops, width, 1, 2).w == doctest::Approx(0.f));
	CHECK(texel(nocrops, width, 0, 2).w == doctest::Approx(1.f));
}

TEST_CASE("far grass: a chunk without grass keeps the table of its layers as it was") {
	std::vector const layers(8 * 2 * 4, 1.f);
	int width{0};
	int height{0};
	auto const table{gfx::FarGrassTable(layers, 8, gfx::far_grass_paint{}, gfx::far_grass_frame{}, width, height)};
	CHECK(width == 8);
	CHECK(height == 2);
	CHECK(table == layers);
	CHECK(gfx::FarGrassPaint(0, nullptr, {0, -1, -1, -1}, {}).side == 0);
}

TEST_CASE("far grass: a paint of a sample per metre is kept every 4 m, each density the average around it") {
	// a chunk of 250 m painted a sample per metre: a meadow on the west half, full
	int constexpr samples{250};
	int constexpr side{samples + 1};
	std::vector<std::uint8_t> density(static_cast<std::size_t>(side) * side, 0);
	for (int row = 0; row < side; ++row)
		for (int column = 0; column < 125; ++column)
			density[static_cast<std::size_t>(row) * side + column] = 255;
	auto const paint{gfx::FarGrassPaint(samples, density.data(), {0, -1, -1, -1}, {meadow()})};
	REQUIRE(paint.side == 64);
	REQUIRE(paint.density.size() == 64u * 64u * 4u);
	auto const at = [&paint](int const Column, int const Row) { return paint.density[(static_cast<std::size_t>(Row) * 64 + Column) * 4]; };
	CHECK(at(0, 0) == 255);
	CHECK(at(63, 63) == 0);
	// the point at the edge of the meadow (31 of 63, 123 m) takes part of it, those 4 m either side are in it and out of it
	CHECK(at(30, 10) == 255);
	CHECK(at(33, 10) == 0);
	CHECK(at(31, 10) > 0);
	CHECK(at(32, 10) < 255);
	// a smaller table: 64 x 68 texels
	int width{0};
	int height{0};
	gfx::far_grass_frame frame;
	frame.season = gfx::GrassSeason(180);
	frame.lod = gfx::GrassFrameLod(60.f, 70.f);
	std::vector const layers(8 * 2 * 4, 0.f);
	auto const table{gfx::FarGrassTable(layers, 8, paint, frame, width, height)};
	CHECK(width == 64);
	CHECK(height == 68);
}

TEST_CASE("far grass: a sparse kind, or fewer blades drawn, cover less of the ground") {
	auto sparse{meadow()};
	sparse.density = 15.f;
	std::vector<std::uint8_t> const density(9 * 2, 255);
	auto const paint{gfx::FarGrassPaint(2, density.data(), {0, 1, -1, -1}, {meadow(), sparse})};
	gfx::far_grass_frame frame;
	frame.season = gfx::GrassSeason(180);
	frame.lod = gfx::GrassFrameLod(60.f, 70.f);
	frame.density = 0.5f;
	int width{0};
	int height{0};
	std::vector const layers(8 * 2 * 4, 0.f);
	auto const table{gfx::FarGrassTable(layers, 8, paint, frame, width, height)};
	CHECK(texel(table, width, 0, 3).z == doctest::Approx(0.5f));
	CHECK(texel(table, width, 1, 3).z == doctest::Approx(0.125f));
	// none drawn (gfx.grass.density 0), none of the ground covered
	frame.density = 0.f;
	auto const none{gfx::FarGrassTable(layers, 8, paint, frame, width, height)};
	CHECK(texel(none, width, 0, 3).z == doctest::Approx(0.f));
}

TEST_CASE("far grass: with more blades of the grasses (gfx.grass.light) a grass covers more of the ground, a crop doesn't") {
	meadow_and_crop field;
	auto const plain{field.table()};
	field.frame.light = true;
	auto const lit{field.table()};
	auto const width{field.width};
	CHECK(texel(lit, width, 0, 3).z == doctest::Approx(texel(plain, width, 0, 3).z * gfx::grassLightDensity));
	CHECK(texel(lit, width, 1, 3).z == doctest::Approx(texel(plain, width, 1, 3).z));
	CHECK(texel(lit, width, 4, 3).x == doctest::Approx(texel(plain, width, 4, 3).x));
}

TEST_CASE("far grass: the blades shaded by the sward (gfx.grass.shade) make a darker field, a crop and the blades of gfx.grass.light don't") {
	meadow_and_crop field;
	auto const plain{field.table()};
	field.frame.shade = true;
	auto const shaded{field.table()};
	auto const width{field.width};
	// darker, never black, and never brighter than the colour of the kind
	CHECK(gfx::GrassShade() > 0.2f);
	CHECK(gfx::GrassShade() < 0.7f);
	CHECK(texel(shaded, width, 0, 2).y == doctest::Approx(texel(plain, width, 0, 2).y * gfx::GrassShade()));
	CHECK(texel(shaded, width, 0, 2).w == doctest::Approx(1.f));
	CHECK(texel(shaded, width, 1, 2).y == doctest::Approx(texel(plain, width, 1, 2).y));
	// the cover of the ground stays
	CHECK(texel(shaded, width, 0, 3).z == doctest::Approx(texel(plain, width, 0, 3).z));
	field.frame.light = true;
	auto const lit{field.table()};
	CHECK(texel(lit, width, 0, 2).y == doctest::Approx(texel(plain, width, 0, 2).y));
}

TEST_CASE("far grass: the tall kinds of the sward (gfx.grass.natural) are bleached straw in the winter, a lawn and the grass without it aren't") {
	auto const season{gfx::GrassSeason(20)};
	auto const dormant{gfx::GrassDormancy(season)};
	auto tall{meadow()};
	tall.height = 0.5f;
	auto const muddy{gfx::FarGrassColour(tall, season, dormant)};
	auto const straw{gfx::FarGrassColour(tall, season, dormant, true)};
	// paler and greyer than the mud of the dormant grass
	CHECK(straw.g > muddy.g * 1.15f);
	CHECK(straw.r / straw.b < muddy.r / muddy.b);
	CHECK(straw.r > straw.g);
	// in the summer, and without gfx.grass.winter, the sward is the colour the grass is
	CHECK(gfx::FarGrassColour(tall, gfx::GrassSeason(180), 0.f, true) == gfx::FarGrassColour(tall, gfx::GrassSeason(180), 0.f));
	CHECK(gfx::FarGrassColour(tall, season, 0.f, true) == gfx::FarGrassColour(tall, season, 0.f));
	auto lawn{meadow()};
	lawn.height = 0.07f;
	CHECK(gfx::FarGrassColour(lawn, season, dormant, true) == gfx::FarGrassColour(lawn, season, dormant));
	// a kind which doesn't follow the winter stays as it was
	auto evergreen{tall};
	evergreen.seasonal = 0.3f;
	CHECK(gfx::FarGrassColour(evergreen, season, dormant, true) == gfx::FarGrassColour(evergreen, season, dormant));
}
