#include "stdafx.h"
#include "doctest.h"
#include "scratch.h"

#include "scene/heightlayer.h"
#include "utilities/Globals.h"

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

// a tile of level 13 of 4 m at the corner (multiples of 1024 m from the origin), flat at the height, every node of the entry 0 of a
// palette of the materials 7, 8 and 9
Tile flat(double const X, double const Z, float const Height) {
	Tile made;
	made.tile = finest(X, Z);
	made.samples = 257;
	made.spacing = 4.f;
	made.heights.assign(257 * 257, Height);
	made.palette = {7, 8, 9};
	made.colour.assign(made.heights.size(), 0);
	made.yMin = Height;
	made.yMax = Height;
	return made;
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

TEST_CASE("the file is the same made on the threads of the pool as made on one, tile by tile, in the same order") {
	// rectangles of other heights and slopes over 12 x 12 km, some apart, so that the finest tiles come in several batches and the
	// levels up have holes
	std::vector<std::vector<world_vertex>> rectangles;
	for (int row = 0; row < 6; ++row) {
		for (int column = 0; column < 6; ++column) {
			if ((row + column) % 5 == 4)
				continue;
			auto const x{column * 2048.0};
			auto const z{row * 2048.0};
			rectangles.push_back(rectangle({x + 100.0, z + 50.0}, {x + 1900.0, z + 2000.0}, 100.0 + row * 7.0, 0.002 * column, -0.003 * row));
		}
	}
	std::vector<scene::height_layer::Surface> surfaces;
	for (std::size_t index = 0; index < rectangles.size(); ++index)
		surfaces.emplace_back(rectangles[index], static_cast<std::uint32_t>(index % 3));
	auto const write = [&surfaces](bool const Threads, scene::height_layer::Summary &Summary) {
		bool const was{Global.performance_multithreading};
		Global.performance_multithreading = Threads;
		std::ostringstream output;
		auto const failure{scene::height_layer::Write(output, surfaces, {}, {"a", "b", "c"}, 11, 22, Summary)};
		Global.performance_multithreading = was;
		REQUIRE(failure.empty());
		return output.str();
	};
	scene::height_layer::Summary one;
	scene::height_layer::Summary pool;
	auto const alone{write(false, one)};
	CHECK(one.tiles[0] > 100);
	CHECK(write(true, pool) == alone);
	CHECK(pool.tiles == one.tiles);
	CHECK(pool.holes == one.holes);
	CHECK(pool.bytes == one.bytes);
	CHECK(pool.area == one.area);
}

TEST_CASE("the heightmap read from its packs makes the same file on the threads of the pool as on one") {
	// a chunk in each finest tile of 14 x 14 but a few, of other heights, spacings and paint, kept in .tch packs, so that the finest
	// tiles come in several batches (of 4 a thread) and each reads its chunks from the files on its own thread, as Glinojeck's do
	test::scratch_folder folder{"height_layer_heightmap_threads"};
	std::map<heightmap::pack_key, std::vector<heightmap::chunk_ptr>> packs;
	std::vector<heightmap::chunk_key> keys;
	for (int row = 0; row < 14; ++row) {
		for (int column = 0; column < 14; ++column) {
			if ((row * 14 + column) % 7 == 3)
				continue;
			// the chunk that starts 50 to 300 m into the tile: inside it whole
			auto const key{heightmap::chunk_at(column * 1024.0 + 300.0, row * 1024.0 + 300.0)};
			auto chunk{heightmap::chunk_data::make_flat(key, (row % 2 == 0) ? 2.f : 5.f, 100.f + static_cast<float>(row * 14 + column))};
			chunk->layers[0] = static_cast<std::uint16_t>(column % 2);
			packs[heightmap::pack_of(key)].push_back(chunk);
			keys.push_back(key);
		}
	}
	std::map<heightmap::pack_key, heightmap::pack_file> files;
	for (auto const &[pack, chunks] : packs) {
		auto const path{folder.path() + heightmap::pack_file_name(pack)};
		REQUIRE(heightmap::write_pack(path, pack, chunks, true));
		REQUIRE(files[pack].open(path));
	}
	REQUIRE(files.size() > 1);
	scene::height_layer::Heightmap terrain;
	terrain.chunks = keys;
	terrain.read = [&files](heightmap::chunk_key const &Key) -> std::shared_ptr<heightmap::chunk_data const> {
		auto const file{files.find(heightmap::pack_of(Key))};
		return file != files.end() ? file->second.read(Key) : nullptr;
	};
	terrain.layers = {"grass", "farm06"};
	auto const write = [&terrain](bool const Threads, scene::height_layer::Summary &Summary) {
		bool const was{Global.performance_multithreading};
		Global.performance_multithreading = Threads;
		std::ostringstream output;
		auto const failure{scene::height_layer::Write(output, {}, terrain, {"ground02"}, 11, 22, Summary)};
		Global.performance_multithreading = was;
		REQUIRE(failure.empty());
		return output.str();
	};
	scene::height_layer::Summary one;
	scene::height_layer::Summary pool;
	auto const alone{write(false, one)};
	CHECK(one.tiles[0] == keys.size());
	CHECK(write(true, pool) == alone);
	CHECK(pool.tiles == one.tiles);
	CHECK(pool.holes == one.holes);
	CHECK(pool.bytes == one.bytes);
	CHECK(pool.area == one.area);
}

TEST_CASE("a tile drawn far off is split into pieces at the lines of the sections that fall on its nodes") {
	using scene::height_layer::Pieces;
	// the corner lies at 512 km, on the line of a section of 1000 m; the next line, 1000 m on, is the node 250 of 256
	auto const tile{flat(0.0, 0.0, 100.f)};
	auto const pieces{Pieces(tile, 1000.0)};
	REQUIRE(pieces.size() == 4);
	CHECK(pieces[0].low == glm::ivec2{0, 0});
	CHECK(pieces[0].high == glm::ivec2{250, 250});
	CHECK(pieces[1].low == glm::ivec2{250, 0});
	CHECK(pieces[1].high == glm::ivec2{256, 250});
	CHECK(pieces[3].low == glm::ivec2{250, 250});
	CHECK(pieces[3].high == glm::ivec2{256, 256});
	auto const [low, high]{scene::height_layer::Bounds(tile, pieces[1])};
	CHECK(low == glm::dvec2{origin + 1000.0, origin});
	CHECK(high == glm::dvec2{origin + 1024.0, origin + 1000.0});
	// a line falling between the nodes doesn't split the tile: 512 022 m is 5.5 nodes from the corner
	CHECK(Pieces(tile, 1002.0).size() == 1);
	// without the sections, the whole tile
	auto const whole{Pieces(tile, 0.0)};
	REQUIRE(whole.size() == 1);
	CHECK(whole[0].high == glm::ivec2{256, 256});
}

TEST_CASE("the mesh of a piece: its grid, a skirt along each edge, the cells at a hole left out with the skirts along them") {
	using scene::height_layer::BuildMesh;
	auto tile{flat(0.0, 0.0, 100.f)};
	scene::height_layer::Piece const piece{{0, 0}, {16, 8}};
	glm::dvec3 const centre{origin + 512.0, 50.0, origin + 512.0};
	scene::height_layer::Mesh mesh;
	BuildMesh(tile, 2, piece, 1.5f, centre, {origin - 1000.0, origin - 1000.0}, mesh);
	// 8 x 4 cells of 8 m: 9 x 5 nodes, the skirts of 9, 9, 5 and 5 nodes
	REQUIRE(mesh.vertices.size() == 45 + 28);
	CHECK(mesh.indices.size() == (8 * 4 + 2 * 8 + 2 * 4) * 6);
	auto const &corner{mesh.vertices[0]};
	CHECK(corner.position == glm::vec3{-512.f, 50.f, -512.f});
	CHECK(corner.normal == glm::vec3{0.f, 1.f, 0.f});
	// metres from the base along x and -z
	CHECK(corner.texture == glm::vec2{1000.f, -1000.f});
	auto const &last{mesh.vertices[44]};
	CHECK(last.position == glm::vec3{-512.f + 64.f, 50.f, -512.f + 32.f});
	CHECK(last.texture == glm::vec2{1064.f, -1032.f});
	// the first vertex of the skirt of the lowest z hangs under the corner
	CHECK(mesh.vertices[45].position == glm::vec3{-512.f, 48.5f, -512.f});
	CHECK(mesh.low == glm::dvec3{origin, 98.5, origin});
	CHECK(mesh.high == glm::dvec3{origin + 64.0, 100.0, origin + 32.0});
	for (auto const index : mesh.indices)
		CHECK(index < mesh.vertices.size());

	// a hole at the node (4, 0) of the tile, the third node drawn along the lowest z: the two cells at it go, and the two pieces of the
	// skirt along them
	tile.holes.assign(tile.heights.size(), 0);
	tile.holes[4] = scene::height_layer::hole;
	BuildMesh(tile, 2, piece, 1.5f, centre, {origin, origin}, mesh);
	CHECK(mesh.vertices.size() == 45 + 28);
	CHECK(mesh.indices.size() == (8 * 4 - 2 + 2 * 8 - 2 + 2 * 4) * 6);
	// a piece starting between the nodes of the stride: drawn from its corner, the last nodes at its edge
	tile.holes.clear();
	BuildMesh(tile, 4, {{250, 0}, {256, 8}}, 1.5f, centre, {origin, origin}, mesh);
	REQUIRE(mesh.vertices.size() == 9 + 12);
	CHECK(mesh.vertices[0].position.x == -512.f + 1000.f);
	CHECK(mesh.vertices[1].position.x == -512.f + 1016.f);
	CHECK(mesh.vertices[2].position.x == -512.f + 1024.f);
	CHECK(mesh.vertices[8].position.z == -512.f + 32.f);
	CHECK(mesh.indices.size() == (2 * 2 + 4 * 2) * 6);
	// a piece wholly of holes has no triangles
	tile.holes.assign(tile.heights.size(), scene::height_layer::hole);
	BuildMesh(tile, 2, piece, 1.5f, centre, {origin, origin}, mesh);
	CHECK(mesh.indices.empty());
}

TEST_CASE("the normals of the mesh follow the slope, over the stride drawn and one-sided at the edges of the tile") {
	auto tile{flat(0.0, 0.0, 0.f)};
	// a slope rising 1 m in 8 m along x
	for (int iz = 0; iz < 257; ++iz)
		for (int ix = 0; ix < 257; ++ix)
			tile.heights[static_cast<std::size_t>(iz) * 257 + ix] = static_cast<float>(ix * 0.5);
	scene::height_layer::Mesh mesh;
	scene::height_layer::BuildMesh(tile, 2, {{0, 0}, {256, 256}}, 1.f, {origin, 0.0, origin}, {origin, origin}, mesh);
	auto const expected{glm::normalize(glm::vec3{-0.125f, 1.f, 0.f})};
	for (auto const vertex : {std::size_t{0}, std::size_t{64}, std::size_t{128}}) {
		CHECK(mesh.vertices[vertex].normal.x == doctest::Approx(expected.x));
		CHECK(mesh.vertices[vertex].normal.y == doctest::Approx(expected.y));
		CHECK(mesh.vertices[vertex].normal.z == doctest::Approx(0.0));
	}
}

TEST_CASE("the skirts hang half a metre and twice as far as an edge leaves the line of a coarser grid") {
	using scene::height_layer::SkirtDepth;
	auto tile{flat(0.0, 0.0, 100.f)};
	scene::height_layer::Piece const whole{{0, 0}, {256, 256}};
	// 0.5 m and a twentieth of the spacing drawn
	CHECK(SkirtDepth(tile, 1, whole) == doctest::Approx(0.5 + 0.05 * 4.0));
	CHECK(SkirtDepth(tile, 2, whole) == doctest::Approx(0.5 + 0.05 * 8.0));
	// a node of the edge of the highest x 0.3 m up, between the nodes of the grid four times as coarse
	tile.heights[static_cast<std::size_t>(2) * 257 + 256] = 100.3f;
	CHECK(SkirtDepth(tile, 1, whole) == doctest::Approx(0.5 + 2.0 * 0.3 + 0.2).epsilon(1e-5));
	// not on the edges of a piece within the tile
	CHECK(SkirtDepth(tile, 1, {{0, 0}, {128, 128}}) == doctest::Approx(0.5 + 0.2));
	// a hole there leaves it out
	tile.holes.assign(tile.heights.size(), 0);
	tile.holes[static_cast<std::size_t>(2) * 257 + 256] = scene::height_layer::hole;
	CHECK(SkirtDepth(tile, 1, whole) == doctest::Approx(0.5 + 0.2));
}

TEST_CASE("the stride drawn grows with the distance, up to two cells along a side") {
	using scene::height_layer::DrawStride;
	CHECK(DrawStride(256, 4.0, 100.0, 120.0) == 1);
	// 120 m of distance a metre of the spacing: 8 m from 960 m, 16 m from 1920 m
	CHECK(DrawStride(256, 4.0, 959.0, 120.0) == 1);
	CHECK(DrawStride(256, 4.0, 960.0, 120.0) == 2);
	CHECK(DrawStride(256, 4.0, 1920.0, 120.0) == 4);
	CHECK(DrawStride(256, 4.0, 1e7, 120.0) == 128);
}

TEST_CASE("the paint of a tile: the entries of the most nodes first, those that can't be drawn left out, a weight of 255 at each node") {
	using scene::height_layer::PaintOf;
	auto tile{flat(0.0, 0.0, 100.f)};
	// drawn with every 128th node: 3 x 3 nodes; the entry 2 at two of them, 1 at one
	auto const at = [](int const Ix, int const Iz) { return static_cast<std::size_t>(Iz) * 257 + Ix; };
	tile.colour[at(128, 0)] = 2;
	tile.colour[at(256, 0)] = 2;
	tile.colour[at(0, 128)] = 1;
	tile.colour[at(1, 1)] = 1; // not drawn
	auto paint{PaintOf(tile, 128, {true, true, true}, 8)};
	CHECK(paint.samples == 2);
	REQUIRE(paint.entries == std::vector<std::uint8_t>{0, 2, 1});
	REQUIRE(paint.weights.size() == 3 * 9);
	// the plane of the entry 2, the second, at the nodes (1, 0) and (2, 0)
	CHECK(paint.weights[9 + 1] == 255);
	CHECK(paint.weights[9 + 2] == 255);
	CHECK(paint.weights[1] == 0);
	CHECK(paint.weights[2 * 9 + 3] == 255);
	CHECK(paint.weights[0] == 255);
	// one entry at most, the entry 0 can't be drawn: 2, of the most nodes left, and no weights
	paint = PaintOf(tile, 128, {false, true, true}, 1);
	REQUIRE(paint.entries == std::vector<std::uint8_t>{2});
	CHECK(paint.weights.empty());
	// two at most: the node (0, 1) of the entry 1 takes the first
	paint = PaintOf(tile, 128, {true, true, true}, 2);
	REQUIRE(paint.entries == std::vector<std::uint8_t>{0, 2});
	CHECK(paint.weights[3] == 255);
	// none can be drawn
	CHECK(PaintOf(tile, 128, {false, false, false}, 8).entries.empty());
}

TEST_CASE("the far terrain leaves out only the sections marked, not the whole square the walk goes through")
{
	using scene::height_layer::DrawnSections;
	// a square of 3 x 3 sections of 1000 m from (-1500, -1500): the middle row drawn, and the corner of the lowest x and z
	DrawnSections sections{{-1500.0, -1500.0}, 3, 1000.0};
	CHECK(sections.Low() == glm::dvec2{-1500.0, -1500.0});
	CHECK(sections.High() == glm::dvec2{1500.0, 1500.0});
	for (double const x : {-1000.0, 0.0, 1000.0})
		sections.Mark({x, 0.0});
	sections.Mark({-1000.0, -1000.0});
	SUBCASE("a piece in one section: left out where that section is marked")
	{
		CHECK(sections.Covers({-500.0, -500.0}, {500.0, 500.0}));
		CHECK(sections.Covers({-1500.0, -1500.0}, {-500.0, -500.0}));
		// a corner the walk didn't draw, as one past the far plane
		CHECK_FALSE(sections.Covers({500.0, 500.0}, {1500.0, 1500.0}));
		CHECK_FALSE(sections.Covers({500.0, -1500.0}, {1500.0, -500.0}));
	}
	SUBCASE("a rectangle over several sections: left out when all of them are")
	{
		CHECK(sections.Covers({-1500.0, -500.0}, {1500.0, 500.0}));
		CHECK_FALSE(sections.Covers({-1500.0, -1500.0}, {1500.0, 500.0}));
		// ending on the edge of a section, it doesn't reach the next one
		CHECK(sections.Covers({-1500.0, -1500.0}, {-500.0, 500.0}));
	}
	SUBCASE("reaching out of the square: drawn")
	{
		CHECK_FALSE(sections.Covers({-1500.0, -500.0}, {2500.0, 500.0}));
		CHECK_FALSE(sections.Covers({-3000.0, -500.0}, {-2000.0, 500.0}));
	}
	SUBCASE("points out of the square mark nothing")
	{
		sections.Mark({2000.0, 2000.0});
		sections.Mark({-2000.0, 0.0});
		CHECK_FALSE(sections.Covers({500.0, 500.0}, {1500.0, 1500.0}));
	}
	SUBCASE("nothing marked: nothing left out")
	{
		DrawnSections const none{{-1500.0, -1500.0}, 3, 1000.0};
		CHECK_FALSE(none.Covers({-500.0, -500.0}, {500.0, 500.0}));
		CHECK_FALSE(DrawnSections{}.Covers({0.0, 0.0}, {1.0, 1.0}));
	}
}

} // TEST_SUITE
