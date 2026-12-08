#include "stdafx.h"
#include "doctest.h"

#include "scene/heightlayer.h"

#include <cmath>
#include <cstring>
#include <limits>
#include <map>
#include <sstream>
#include <string>
#include <vector>

// the height layer of the terrain (scene/heightlayer.h): the grids of heights made of the triangles of the terrain files and of the
// heightmap, the highest surface at each node, holes where nothing is, the heights in steps of 5 mm or as floats, each level up half
// the resolution, the edges shared with the neighbours
namespace {

using scene::height_layer::Tile;
using world_geometry::tile_id;

// the tests lie at 512 km from the zero of the plane: a corner of the tiles of 1024 m, of 2048 m and of 4096 m, and of the chunks of the
// heightmap, the tiles 1024 m around it within one tile of level 7
constexpr double origin{512'000.0};

// the finest tile whose corner of the lowest x and z is the point (multiples of 1024 m from the origin)
tile_id finest(double const X, double const Z) {
	return world_geometry::plane_tile_at(world_geometry::from_metres({origin + X + 1.0, 0.0, origin + Z + 1.0}), scene::height_layer::finestLevel);
}

// the two triangles of a rectangle of the plane y = Base + Slope x · x + Slope z · z, x and z from the origin
std::vector<world_vertex> rectangle(glm::dvec2 const Low, glm::dvec2 const High, double const Base, double const SlopeX, double const SlopeZ) {
	auto const vertex = [Base, SlopeX, SlopeZ](double const X, double const Z) {
		return world_vertex{{origin + X, Base + SlopeX * X + SlopeZ * Z, origin + Z}, {0.f, 1.f, 0.f}, {0.f, 0.f}};
	};
	return {vertex(Low.x, Low.y), vertex(High.x, Low.y), vertex(High.x, High.y), vertex(Low.x, Low.y), vertex(High.x, High.y), vertex(Low.x, High.y)};
}

// the tiles built, by their ids
std::map<std::uint64_t, Tile> build(std::vector<scene::height_layer::Surface> const &Surfaces, scene::height_layer::Heightmap const &Terrain, std::vector<std::string> &Names) {
	std::map<std::uint64_t, Tile> tiles;
	scene::height_layer::Build(Surfaces, Terrain, scene::height_layer::triangleSpacing, Names, [&tiles](Tile &&Built) {
		auto const raw{Built.tile.raw()};
		CHECK(tiles.emplace(raw, std::move(Built)).second);
	});
	return tiles;
}

Tile const &tile(std::map<std::uint64_t, Tile> const &Tiles, tile_id const Id) {
	auto const found{Tiles.find(Id.raw())};
	REQUIRE(found != Tiles.end());
	return found->second;
}

float node(Tile const &Tile, int const Ix, int const Iz) {
	return Tile.heights[static_cast<std::size_t>(Iz) * Tile.samples + Ix];
}

Tile roundTrip(Tile const &Original) {
	Tile read;
	read.tile = Original.tile;
	REQUIRE(scene::height_layer::Decode(scene::height_layer::Encode(Original), read));
	return read;
}

} // namespace

TEST_SUITE("height layer") {

TEST_CASE("the heights of a slope at the nodes of a tile of 4 m, read back in steps of 5 mm, and between the nodes") {
	// the slope over two tiles of 1024 m, from x 0 to 2048 and z 0 to 1024
	auto const vertices{rectangle({0.0, 0.0}, {2048.0, 1024.0}, 250.0, 0.013, -0.021)};
	std::vector<std::string> names{"grass"};
	auto const tiles{build({{vertices, 0}}, {}, names)};
	auto const &first{tile(tiles, finest(0.0, 0.0))};
	REQUIRE(first.samples == 257);
	CHECK(first.spacing == 4.f);
	CHECK(first.holes.empty());
	REQUIRE(first.palette == std::vector<std::uint32_t>{0});
	auto const read{roundTrip(first)};
	for (int iz = 0; iz < 257; iz += 16) {
		for (int ix = 0; ix < 257; ix += 16) {
			auto const expected{250.0 + 0.013 * ix * 4.0 - 0.021 * iz * 4.0};
			CHECK(std::abs(node(first, ix, iz) - expected) < 1e-4);
			CHECK(std::abs(node(read, ix, iz) - expected) <= 0.0026);
		}
	}
	// between the nodes, as chunk_data::height_at() leads it, the slope itself
	double height{0.0};
	REQUIRE(first.HeightAt(origin + 517.3, origin + 123.9, height));
	CHECK(height == doctest::Approx(250.0 + 0.013 * 517.3 - 0.021 * 123.9).epsilon(1e-6));
	CHECK_FALSE(first.HeightAt(origin - 0.5, origin + 10.0, height));
	// the 5 mm steps: the heights span 70 m
	CHECK(scene::height_layer::Encode(first).data[6] == std::byte{0});
	CHECK(read.yMin == doctest::Approx(first.yMin));
	CHECK(read.yMax == doctest::Approx(first.yMax));
}

TEST_CASE("the edge between two tiles is shared: the same nodes, the same heights") {
	auto const vertices{rectangle({0.0, 0.0}, {2048.0, 1024.0}, 250.0, 0.013, -0.021)};
	std::vector<std::string> names{"grass"};
	auto const tiles{build({{vertices, 0}}, {}, names)};
	auto const &left{tile(tiles, finest(0.0, 0.0))};
	auto const &right{tile(tiles, finest(1024.0, 0.0))};
	for (int iz = 0; iz < 257; ++iz)
		CHECK(node(left, 256, iz) == node(right, 0, iz));
	// the tile beyond the far edge of the slope has only that edge, the rest of it holes
	auto const &beyond{tile(tiles, finest(2048.0, 0.0))};
	REQUIRE(false == beyond.holes.empty());
	for (int iz = 0; iz < 257; ++iz) {
		CHECK_FALSE(beyond.Hole(static_cast<std::size_t>(iz) * 257));
		CHECK(node(beyond, 0, iz) == node(right, 256, iz));
		CHECK(beyond.Hole(static_cast<std::size_t>(iz) * 257 + 1));
	}
}

TEST_CASE("where triangles lie over each other, the highest makes the node and its colour; a node no triangle covers is a hole") {
	// the ground over half the tile, water 2 m over it on a square of it
	auto const ground{rectangle({0.0, 0.0}, {512.0, 1024.0}, 100.0, 0.0, 0.0)};
	auto const water{rectangle({100.0, 100.0}, {200.0, 200.0}, 102.0, 0.0, 0.0)};
	std::vector<std::string> names{"grass", "@water06"};
	auto const tiles{build({{ground, 0}, {water, 1}}, {}, names)};
	auto const read{roundTrip(tile(tiles, finest(0.0, 0.0)))};
	REQUIRE(read.palette.size() == 2);
	auto const at = [&read](int const Ix, int const Iz) { return static_cast<std::size_t>(Iz) * read.samples + Ix; };
	CHECK(node(read, 10, 10) == doctest::Approx(100.0));
	CHECK(read.palette[read.colour[at(10, 10)]] == 0);
	CHECK(node(read, 37, 37) == doctest::Approx(102.0)); // 148 m
	CHECK(read.palette[read.colour[at(37, 37)]] == 1);
	CHECK(node(read, 25, 25) == doctest::Approx(102.0)); // on the edge of the water
	// past the half: holes, and no height led into them
	CHECK_FALSE(read.Hole(at(128, 10)));
	CHECK(read.Hole(at(129, 10)));
	double height{0.0};
	CHECK(read.HeightAt(origin + 500.0, origin + 40.0, height));
	CHECK_FALSE(read.HeightAt(origin + 514.0, origin + 40.0, height));
	CHECK(read.yMin == 100.f);
	CHECK(read.yMax == 102.f);
}

TEST_CASE("a tile whose heights span more than 327 m keeps them as floats") {
	auto const vertices{rectangle({0.0, 0.0}, {1024.0, 1024.0}, 10.0, 0.4, 0.0)};
	std::vector<std::string> names{"rock"};
	auto const tiles{build({{vertices, 0}}, {}, names)};
	auto const &steep{tile(tiles, finest(0.0, 0.0))};
	auto const chunk{scene::height_layer::Encode(steep)};
	CHECK(chunk.data[6] == std::byte{1});
	CHECK(roundTrip(steep).heights == steep.heights);
}

TEST_CASE("each level up halves the resolution, up to level 7, the nodes those of the level below") {
	auto const vertices{rectangle({0.0, 0.0}, {2048.0, 2048.0}, 250.0, 0.013, -0.021)};
	std::vector<std::string> names{"grass"};
	auto const tiles{build({{vertices, 0}}, {}, names)};
	std::map<int, int> levels;
	for (auto const &[raw, built] : tiles)
		++levels[built.tile.level()];
	// the 2 x 2 tiles of the slope and the 12 around them its edges reach; above, those holding them
	CHECK(levels[13] == 16);
	CHECK(levels[12] == 9);
	CHECK(levels[11] == 4);
	for (int level = 7; level <= 10; ++level)
		CHECK(levels[level] == 1);
	auto const &fine{tile(tiles, finest(1024.0, 1024.0))};
	auto const &coarse{tile(tiles, finest(1024.0, 1024.0).parent(12))};
	CHECK(coarse.samples == 257);
	CHECK(coarse.spacing == 8.f);
	// the tile of 2048 m from the origin: the finest one at 1024, 1024 is its upper quarter
	for (int iz = 0; iz <= 128; iz += 8)
		for (int ix = 0; ix <= 128; ix += 8)
			CHECK(node(coarse, 128 + ix, 128 + iz) == node(fine, 2 * ix, 2 * iz));
	auto const &top{tile(tiles, finest(0.0, 0.0).parent(7))};
	CHECK(top.spacing == 256.f);
	CHECK(false == top.holes.empty());
	double height{0.0};
	REQUIRE(top.HeightAt(origin + 1024.0, origin + 1024.0, height));
	CHECK(height == doctest::Approx(250.0 + 0.013 * 1024.0 - 0.021 * 1024.0).epsilon(1e-6));
}

TEST_CASE("the heightmap makes its tiles at 2 m, before the triangles, its paint the colour; the triangles cover the rest") {
	// the chunk from 250 to 500 m from the origin
	heightmap::chunk_key const key{2049, 2049};
	auto chunk{heightmap::chunk_data::make_flat(key, 2.f, 7.f)};
	chunk->layers[0] = 1;
	scene::height_layer::Heightmap terrain;
	terrain.chunks = {key};
	terrain.read = [chunk, key](heightmap::chunk_key const &Key) -> std::shared_ptr<heightmap::chunk_data const> {
		return Key == key ? chunk : nullptr;
	};
	terrain.layers = {"grass", "farm06"};
	// a triangle surface over the whole tile, over the heightmap
	auto const vertices{rectangle({0.0, 0.0}, {1024.0, 1024.0}, 9.0, 0.0, 0.0)};
	std::vector<std::string> names{"ground02"};
	auto const tiles{build({{vertices, 0}}, terrain, names)};
	CHECK(names == std::vector<std::string>{"ground02", "grass", "farm06"});
	auto const read{roundTrip(tile(tiles, finest(0.0, 0.0)))};
	REQUIRE(read.samples == 513);
	CHECK(read.spacing == 2.f);
	CHECK(read.holes.empty());
	auto const at = [&read](int const Ix, int const Iz) { return static_cast<std::size_t>(Iz) * read.samples + Ix; };
	CHECK(node(read, 200, 200) == doctest::Approx(7.0));
	CHECK(names[read.palette[read.colour[at(200, 200)]]] == "farm06");
	CHECK(node(read, 125, 250) == doctest::Approx(7.0));
	CHECK(node(read, 124, 250) == doctest::Approx(9.0));
	CHECK(names[read.palette[read.colour[at(124, 250)]]] == "ground02");
	// a tile of the triangles alone stays at 4 m
	auto const triangles{build({{vertices, 0}}, {}, names)};
	CHECK(tile(triangles, finest(0.0, 0.0)).samples == 257);
}

TEST_CASE("a chunk of a tile that isn't whole is refused") {
	auto const vertices{rectangle({0.0, 0.0}, {512.0, 1024.0}, 100.0, 0.01, 0.0)};
	std::vector<std::string> names{"grass"};
	auto const tiles{build({{vertices, 0}}, {}, names)};
	auto const chunk{scene::height_layer::Encode(tile(tiles, finest(0.0, 0.0)))};
	Tile read;
	REQUIRE(scene::height_layer::Decode(chunk, read));
	auto cut{chunk};
	cut.data.pop_back();
	CHECK_FALSE(scene::height_layer::Decode(cut, read));
	CHECK(read.heights.empty());
	auto longer{chunk};
	longer.data.push_back(std::byte{0});
	CHECK_FALSE(scene::height_layer::Decode(longer, read));
	// without the flag of the holes their bytes are too many
	auto noholes{chunk};
	noholes.flags = 0;
	CHECK_FALSE(scene::height_layer::Decode(noholes, read));
	// a colour outside the palette of one material: the first colour follows the 2 + 4 + 1 + 4 + 2 · 257² bytes of the heights and
	// the 2 + 4 of the palette
	auto colour{chunk};
	colour.data[2 + 4 + 1 + 4 + 2 * 257 * 257 + 2 + 4] = std::byte{1};
	CHECK_FALSE(scene::height_layer::Decode(colour, read));
	auto nan{chunk};
	auto const quiet{std::numeric_limits<float>::quiet_NaN()};
	std::memcpy(nan.data.data() + nan.data.size() - 4, &quiet, 4);
	CHECK_FALSE(scene::height_layer::Decode(nan, read));
}

TEST_CASE("the terrain files are _ter.scm and .txtf, in any case") {
	CHECK(scene::height_layer::TerrainFile("scenery/l107/teren/lup_ter.scm"));
	CHECK(scene::height_layer::TerrainFile("Scenery/NMT/NMT100_Podkarpackie_TER.TXTF"));
	CHECK_FALSE(scene::height_layer::TerrainFile("scenery/l107/teren/lup.scm"));
	CHECK_FALSE(scene::height_layer::TerrainFile("scenery/templates/grass.inc"));
	CHECK_FALSE(scene::height_layer::TerrainFile("scenery/l107/l107_teren.sbt"));
}

TEST_CASE("the file holds the pyramid, a level of detail for each level, and is read back") {
	auto const vertices{rectangle({0.0, 0.0}, {1024.0, 1024.0}, 100.0, 0.01, 0.0)};
	std::ostringstream output;
	scene::height_layer::Summary summary;
	REQUIRE(scene::height_layer::Write(output, {{vertices, 0}}, {}, {"grass"}, 11, 22, summary).empty());
	REQUIRE(summary.tiles.size() == 7);
	CHECK(summary.tiles[0] == 9); // the tile and the eight whose edges and corners it reaches
	CHECK(summary.tiles[6] == 1);
	CHECK(summary.holes == 8);
	CHECK(summary.area == doctest::Approx((257.0 * 257.0 + 4 * 257.0 + 4.0) * 16.0 / 1e6));
	std::istringstream input{output.str()};
	world_cache::reader cache;
	REQUIRE(cache.open(input).empty());
	CHECK(cache.header().layer == world_cache::layer_kind::terrain_heights);
	CHECK(cache.header().tile_level == 13);
	CHECK(cache.header().lod_count == 7);
	CHECK(cache.current(11, 22));
	CHECK(cache.names() == std::vector<std::string>{"grass"});
	auto const id{finest(0.0, 0.0).parent(10)};
	auto const entry{cache.find(id, 3)};
	REQUIRE(entry.has_value());
	std::vector<world_cache::chunk> chunks;
	REQUIRE(cache.read_block(input, *entry, chunks).empty());
	REQUIRE(chunks.size() == 1);
	Tile read;
	read.tile = id;
	REQUIRE(scene::height_layer::Decode(chunks[0], read));
	CHECK(read.spacing == 32.f);
	CHECK(entry->y_min == read.yMin);
	CHECK(entry->y_max == read.yMax);
}

} // TEST_SUITE
