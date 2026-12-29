#include "stdafx.h"
#include "doctest.h"
#include "scratch.h"

#include "model/vertex.h"
#include "scene/heightlayer.h"
#include "scene/shapeblocks.h"
#include "vehicle/derailmotion.h"
#include "world/worldlogiccache.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>
#include <filesystem>
#include <format>
#include <fstream>
#include <limits>
#include <memory>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

// the GPU blocks of the shapes of the sections (scene/shapeblocks.h): the welded compact streams of the shapes of a section, in a
// cache file of the scenario, read back as they were written; a block of another build or other sources, or one that isn't whole,
// is refused, so the section makes its shapes as it always did
namespace {

// the triangles of a quad and of a lone triangle, with their tangents, welded as the section welds its shapes
gfx::vertex_array quad(float const Height) {
	gfx::vertex_array vertices;
	auto const corner = [&vertices, Height](float const X, float const Z) {
		auto &vertex{vertices.emplace_back(glm::vec3{X, Height, Z}, glm::vec3{0.f, 1.f, 0.f}, glm::vec2{X, Z})};
		vertex.tangent = glm::vec4{1.f, 0.f, 0.f, 1.f};
	};
	corner(0.f, 0.f);
	corner(1.f, 0.f);
	corner(1.f, 1.f);
	corner(0.f, 0.f);
	corner(1.f, 1.f);
	corner(0.f, 1.f);
	return vertices;
}

gfx::CompactMesh welded(gfx::vertex_array const &Vertices, gfx::userdata_array const &Userdata) {
	gfx::CompactMesh mesh;
	REQUIRE(gfx::MakeCompactMesh(Vertices, Userdata, false, mesh));
	return mesh;
}

// a section of three shapes: an opaque quad, a translucent one with user data, and one that couldn't be made compact
scene::shape_blocks::SectionBlock section() {
	scene::shape_blocks::SectionBlock block;
	block.Add({0, 6, false, false, 0x0123'4567'89AB'CDEFULL}, welded(quad(0.f), {}));
	gfx::userdata_array userdata(6, gfx::vertex_userdata{glm::vec4{0.25f, 0.5f, 0.75f, 1.f}});
	block.Add({1, 6, true, false, 0xFEDC'BA98'7654'3210ULL}, welded(quad(2.f), userdata));
	block.Add({0, 4, false}, gfx::CompactMesh{});
	return block;
}

bool same(gfx::CompactMesh const &Left, gfx::CompactMesh const &Right) {
	auto const sameattributes{std::ranges::equal(Left.attributes, Right.attributes, [](gfx::compact_attributes const &A, gfx::compact_attributes const &B) { return A.qtangent == B.qtangent && A.texture == B.texture; })};
	auto const sameuserdata{std::ranges::equal(Left.userdata, Right.userdata, [](gfx::vertex_userdata const &A, gfx::vertex_userdata const &B) { return A.data == B.data; })};
	return Left.indices == Right.indices && Left.positions == Right.positions && sameattributes && sameuserdata;
}

std::uint64_t const engine{0x1234'5678'9ABC'DEF0ULL};
std::uint64_t const source{0x0FED'CBA9'8765'4321ULL};

// the file of two sections, made from the sources of the hash
void writeFile(std::string const &Path, std::uint64_t const Source) {
	std::vector<std::pair<world_geometry::tile_id, scene::shape_blocks::SectionBlock>> blocks;
	blocks.emplace_back(*scene::shape_blocks::SectionTile(6, 250, 250), section());
	blocks.emplace_back(*scene::shape_blocks::SectionTile(6, 251, 249), section());
	std::ofstream output{Path, std::ios::binary};
	REQUIRE(scene::shape_blocks::Write(output, blocks, {"grass", "water"}, engine, Source).empty());
}

// the file of two sections in the scratch folder
std::string writeFile(test::scratch_folder const &Folder) {
	auto const path{Folder.path("td.shapes.eu07")};
	writeFile(path, source);
	return path;
}

} // namespace

TEST_CASE("shape blocks: a block reads back as it was written, the shapes in their order with their meshes") {
	auto const block{section()};
	scene::shape_blocks::SectionBlock read;
	REQUIRE(scene::shape_blocks::Decode(scene::shape_blocks::Encode(block), read));
	CHECK(read.shapes == block.shapes);
	REQUIRE(read.shapes.size() == 3);
	CHECK(read.shapes[1].translucent);
	CHECK(read.shapes[1].userdata);
	CHECK(read.shapes[2].vertexCount == 0);
	CHECK(read.shapes[1].source == 0xFEDC'BA98'7654'3210ULL);
	CHECK(same(read.Mesh(0), welded(quad(0.f), {})));
	CHECK(same(read.Mesh(1), block.Mesh(1)));
	CHECK(read.Mesh(1).userdata.size() == read.shapes[1].vertexCount);
	CHECK(read.Mesh(0).userdata.empty());

	// and through the file, each section under its tile
	test::scratch_folder folder{"shape_blocks_round_trip"};
	auto const path{writeFile(folder)};
	scene::shape_blocks::Reader reader;
	REQUIRE(reader.Open(path, engine, source).empty());
	CHECK(reader.Name(1) == "water");
	CHECK(reader.Name(7).empty());
	CHECK(reader.HasBlock(*scene::shape_blocks::SectionTile(6, 251, 249)));
	CHECK_FALSE(reader.HasBlock(*scene::shape_blocks::SectionTile(6, 249, 251)));
	scene::shape_blocks::SectionBlock fromfile;
	std::string reason;
	REQUIRE(reader.Read(*scene::shape_blocks::SectionTile(6, 250, 250), fromfile, reason));
	CHECK(fromfile.shapes == block.shapes);
	CHECK(same(fromfile.Mesh(1), block.Mesh(1)));
	CHECK_FALSE(reader.Read(*scene::shape_blocks::SectionTile(6, 0, 0), fromfile, reason));
}

TEST_CASE("shape blocks: a file of another build or of other sources isn't used, nor is one that isn't there") {
	test::scratch_folder folder{"shape_blocks_stale"};
	auto const path{writeFile(folder)};
	CHECK_FALSE(scene::shape_blocks::Reader{}.Open(path, engine + 1, source).empty());
	CHECK_FALSE(scene::shape_blocks::Reader{}.Open(path, engine, source + 1).empty());
	CHECK_FALSE(scene::shape_blocks::Reader{}.Open(folder.path("none.shapes.eu07"), engine, source).empty());
	CHECK(scene::shape_blocks::EngineHash(1) != scene::shape_blocks::EngineHash(2));
}

TEST_CASE("shape blocks: the caches of the shapes and of the heights are named as the cache of the logic they're made with") {
	CHECK(scene::shape_blocks::FileName("scenery/", "linia053_wrzosy.scn", false) == "scenery/linia053_wrzosy.shapes.eu07");
	CHECK(scene::height_layer::FileName("scenery/", "linia053_wrzosy.scn", false) == "scenery/linia053_wrzosy.heights.eu07");
	// the scenario the starter writes, and the trainsets chosen in the launcher, have caches of their own, as their logic has
	CHECK(scene::shape_blocks::FileName("scenery/", "$$wrzosy.scn", false) == "scenery/$$wrzosy.shapes.eu07");
	CHECK(scene::height_layer::FileName("scenery/", "$$wrzosy.scn", false) == "scenery/$$wrzosy.heights.eu07");
	CHECK(scene::shape_blocks::FileName("scenery/", "linia053_wrzosy.scn", true) == "scenery/linia053_wrzosy.trainsets.shapes.eu07");
	CHECK(scene::height_layer::FileName("scenery/", "linia053_wrzosy.scn", true) == "scenery/linia053_wrzosy.trainsets.heights.eu07");
	CHECK(scene::shape_blocks::FileName("scenery/", "noextension", false) == "scenery/noextension.shapes.eu07");
}

TEST_CASE("shape blocks: the starts of a scenario with and without the launcher's trainsets or the starter's marks keep their caches") {
	// each start writes the cache of its shapes from the sources of its cache of the logic, and finds the others' still current
	test::scratch_folder folder{"shape_blocks_per_logic_cache"};
	auto const plain{scene::shape_blocks::FileName(folder.path(), "td.scn", false)};
	auto const chosen{scene::shape_blocks::FileName(folder.path(), "td.scn", true)};
	auto const starter{scene::shape_blocks::FileName(folder.path(), "$td.scn", false)};
	writeFile(plain, source);
	writeFile(chosen, source + 1);
	writeFile(starter, source + 2);
	CHECK(scene::shape_blocks::Reader{}.Open(plain, engine, source).empty());
	CHECK(scene::shape_blocks::Reader{}.Open(chosen, engine, source + 1).empty());
	CHECK(scene::shape_blocks::Reader{}.Open(starter, engine, source + 2).empty());
}

TEST_CASE("shape blocks: a file cut short or with a broken block is refused") {
	test::scratch_folder folder{"shape_blocks_broken"};
	std::filesystem::path const path{writeFile(folder)};
	auto const size{std::filesystem::file_size(path)};
	std::string bytes(size, '\0');
	{
		std::ifstream input{path, std::ios::binary};
		input.read(bytes.data(), static_cast<std::streamsize>(size));
	}
	// where the block of the first section lies
	auto const tile{*scene::shape_blocks::SectionTile(6, 250, 250)};
	world_cache::directory_entry entry;
	{
		std::ifstream input{path, std::ios::binary};
		world_cache::reader layout;
		REQUIRE(layout.open(input).empty());
		REQUIRE(layout.find(tile, 0).has_value());
		entry = *layout.find(tile, 0);
	}
	REQUIRE(entry.stored_size > 8);
	scene::shape_blocks::SectionBlock block;
	std::string reason;

	// cut inside the block: the file isn't opened, or the block isn't read
	auto const cut{folder.write("cut.shapes.eu07", std::string_view{bytes}.substr(0, entry.offset + entry.stored_size / 2))};
	scene::shape_blocks::Reader cutreader;
	auto const cutopened{cutreader.Open(cut, engine, source).empty()};
	CHECK_FALSE((cutopened && cutreader.Read(tile, block, reason)));

	// a byte of the block changed: the file opens, the block doesn't read, the other one does
	auto broken{bytes};
	auto const place{static_cast<std::size_t>(entry.offset + entry.stored_size / 2)};
	broken[place] = static_cast<char>(broken[place] ^ 0x5A);
	auto const brokenpath{folder.write("broken.shapes.eu07", broken)};
	scene::shape_blocks::Reader reader;
	REQUIRE(reader.Open(brokenpath, engine, source).empty());
	CHECK_FALSE(reader.Read(tile, block, reason));
	CHECK_FALSE(reason.empty());
	CHECK(block.shapes.empty());
	CHECK(reader.Read(*scene::shape_blocks::SectionTile(6, 251, 249), block, reason));
}

TEST_CASE("shape blocks: chunks that aren't a whole block are refused, so the gpu never gets them") {
	auto const good{scene::shape_blocks::Encode(section())};
	scene::shape_blocks::SectionBlock block;
	REQUIRE(scene::shape_blocks::Decode(good, block));

	// without its table of shapes
	auto notable{good};
	notable.erase(notable.begin());
	CHECK_FALSE(scene::shape_blocks::Decode(notable, block));
	CHECK(block.shapes.empty());
	// a stream cut inside an element
	auto cut{good};
	cut[1].data.pop_back();
	CHECK_FALSE(scene::shape_blocks::Decode(cut, block));
	// an index past the vertices of its shape
	auto pastvertices{section()};
	pastvertices.indices[0] = pastvertices.shapes[0].vertexCount;
	CHECK_FALSE(scene::shape_blocks::Decode(scene::shape_blocks::Encode(pastvertices), block));
	// the indices of a shape past the end of the stream
	auto pastindices{section()};
	pastindices.shapes[1].indexCount += 3;
	CHECK_FALSE(scene::shape_blocks::Decode(scene::shape_blocks::Encode(pastindices), block));
	// a position that isn't finite
	auto nan{section()};
	nan.positions[2].y = std::numeric_limits<float>::quiet_NaN();
	CHECK_FALSE(scene::shape_blocks::Decode(scene::shape_blocks::Encode(nan), block));
	// a tag of a later layout is skipped
	auto later{good};
	later.push_back(world_cache::chunk{world_cache::four_cc('N', 'E', 'X', 'T'), 0, {std::byte{1}}});
	CHECK(scene::shape_blocks::Decode(later, block));
}

TEST_CASE("shape blocks: the hash of the source of a shape changes with any of its vertices, their user data and its origin") {
	std::vector<world_vertex> vertices(3);
	for (std::size_t index = 0; index < vertices.size(); ++index) {
		auto const step{static_cast<float>(index)};
		vertices[index].position = glm::dvec3{100.0 + step, 2.0, 300.0 - step};
		vertices[index].normal = glm::vec3{0.f, 1.f, 0.f};
		vertices[index].texture = glm::vec2{0.5f * step, 0.25f};
	}
	gfx::userdata_array const userdata(3, gfx::vertex_userdata{glm::vec4{1.f, 2.f, 3.f, 4.f}});
	glm::dvec3 const origin{100.0, 0.0, 300.0};
	auto const hash{scene::shape_blocks::SourceHash(vertices, userdata, origin)};
	CHECK(hash == scene::shape_blocks::SourceHash(vertices, userdata, origin));

	auto moved{vertices};
	moved[1].position.y += 0.001;
	CHECK(scene::shape_blocks::SourceHash(moved, userdata, origin) != hash);
	auto turned{vertices};
	turned[2].normal = glm::vec3{1.f, 0.f, 0.f};
	CHECK(scene::shape_blocks::SourceHash(turned, userdata, origin) != hash);
	auto mapped{vertices};
	mapped[0].texture.t = 0.75f;
	CHECK(scene::shape_blocks::SourceHash(mapped, userdata, origin) != hash);
	auto data{userdata};
	data[2].data.w = 5.f;
	CHECK(scene::shape_blocks::SourceHash(vertices, data, origin) != hash);
	CHECK(scene::shape_blocks::SourceHash(vertices, {}, origin) != hash);
	CHECK(scene::shape_blocks::SourceHash(vertices, userdata, origin + glm::dvec3{0.0, 0.0, 1.0}) != hash);
}

TEST_CASE("shape blocks: a section is kept under the tile of its row and column, none outside the level") {
	auto const plane{scene::shape_blocks::SectionTile(6, 250, 251)};
	REQUIRE(plane.has_value());
	CHECK(plane->planar());
	CHECK(plane->level() == 14);
	CHECK(plane->to_face_ij().i == 251);
	CHECK(plane->to_face_ij().j == 250);
	CHECK(scene::shape_blocks::SectionTile(2, 100, 200).has_value());
	CHECK_FALSE(scene::shape_blocks::SectionTile(6, -1, 0).has_value());
	CHECK_FALSE(scene::shape_blocks::SectionTile(6, 0, 16384).has_value());
}

// world.terrain: the blocks hold the shapes of their sections whole, the terrain files among them, so that a section is made of its
// block without the scenery: the triangles, what places each shape in the section, the cells and the radii of the areas
namespace {

// the triangles of a patch of terrain as the text gives them, each corner apart, with a tangent
gfx::vertex_array terrainPatch(int const Size) {
	gfx::vertex_array vertices;
	auto const corner = [&vertices](int const X, int const Z) {
		auto const height{0.25f * static_cast<float>((X * 7 + Z * 3) % 5)};
		auto &vertex{vertices.emplace_back(glm::vec3{4.f * static_cast<float>(X), height, 4.f * static_cast<float>(Z)}, glm::vec3{0.f, 1.f, 0.f}, glm::vec2{0.3f * static_cast<float>(X), 0.3f * static_cast<float>(Z)})};
		vertex.tangent = glm::vec4{1.f, 0.f, 0.f, 1.f};
	};
	for (int z = 0; z < Size; ++z) {
		for (int x = 0; x < Size; ++x) {
			corner(x, z);
			corner(x + 1, z);
			corner(x + 1, z + 1);
			corner(x, z);
			corner(x + 1, z + 1);
			corner(x, z + 1);
		}
	}
	return vertices;
}

scene::shape_blocks::ShapeNode node(std::uint32_t const Cell, float const Shift) {
	auto const own{Cell == scene::shape_blocks::ShapeNode::sectionLevel};
	scene::shape_blocks::ShapeNode result;
	result.cell = Cell;
	result.name = own ? "" : "pole";
	result.center = glm::dvec3{250'123.25 + Shift, 301.5, -1'000'250.125};
	result.radius = 412.5f + Shift;
	result.rangeMinSquared = 0.0;
	result.rangeMaxSquared = own ? std::numeric_limits<double>::max() : 1.0e6;
	result.visible = own;
	result.diffuse = glm::vec4{0.8f, 0.7f, 0.6f, 1.f};
	result.ambient = glm::vec4{0.2f, 0.25f, 0.3f, 1.f};
	result.specular = glm::vec4{0.f, 0.f, 0.f, 1.f};
	result.origin = glm::dvec3{250'000.0, 0.0, -1'000'000.0};
	return result;
}

// a section held whole: a patch of ground of its own, a translucent patch in cell 5, and a shape in cell 2 which wasn't made compact
scene::shape_blocks::SectionBlock wholeSection() {
	scene::shape_blocks::SectionBlock block;
	auto const ground{terrainPatch(6)};
	block.Add({0, static_cast<std::uint32_t>(ground.size()), false}, welded(ground, {}));
	block.nodes.push_back(node(scene::shape_blocks::ShapeNode::sectionLevel, 0.f));
	auto const water{terrainPatch(2)};
	gfx::CompactMesh watermesh;
	REQUIRE(gfx::MakeCompactMesh(water, {}, true, watermesh));
	block.Add({1, static_cast<std::uint32_t>(water.size()), true}, watermesh);
	block.nodes.push_back(node(5, 1.f));
	block.Add({0, 5, false}, gfx::CompactMesh{});
	block.nodes.push_back(node(2, 2.f));
	block.cells = {{2, 180.5f}, {5, 251.f}};
	return block;
}

} // namespace

TEST_CASE("shape blocks: the terrain triangles of a section held whole read back as the same triangles, with what places them") {
	auto const block{wholeSection()};
	test::scratch_folder folder{"shape_blocks_whole"};
	auto const path{folder.path() + "l107.shapes.eu07"};
	auto const tile{*scene::shape_blocks::SectionTile(6, 1250, 250)};
	auto const other{*scene::shape_blocks::SectionTile(6, 1251, 250)};
	{
		std::vector<scene::shape_blocks::PlacedBlock> blocks;
		blocks.emplace_back(tile, 790.25f, scene::shape_blocks::Encode(block));
		blocks.emplace_back(other, 707.f, scene::shape_blocks::Encode(wholeSection()));
		std::ofstream output{path, std::ios::binary};
		REQUIRE(scene::shape_blocks::Write(output, std::move(blocks), {"grass", "water@"}, engine, source).empty());
	}
	scene::shape_blocks::Reader reader;
	REQUIRE(reader.Open(path, engine, source).empty());
	CHECK(reader.FileName() == path);
	// the sections and their radii, known before any block is read
	REQUIRE(reader.Sections().size() == 2);
	CHECK(std::ranges::count(reader.Sections(), std::pair{tile, 790.25f}) == 1);
	CHECK(std::ranges::count(reader.Sections(), std::pair{other, 707.f}) == 1);
	scene::shape_blocks::SectionBlock read;
	std::string reason;
	REQUIRE(reader.Read(tile, read, reason));
	CHECK(read.shapes == block.shapes);
	CHECK(read.nodes == block.nodes);
	CHECK(read.cells == block.cells);
	CHECK(reader.Name(read.shapes[1].material) == "water@");
	// every triangle of the text comes back from the welded mesh with its corners bit for bit, the opaque ones in the order the
	// vertex cache of the gpu takes best
	auto const ground{terrainPatch(6)};
	auto const mesh{read.Mesh(0)};
	REQUIRE(mesh.indices.size() == ground.size());
	CHECK(mesh.positions.size() < ground.size() / 3);
	using corners = std::array<float, 15>;
	auto const triangle = [](auto const &Corner) {
		corners result{};
		for (std::size_t index = 0; index < 3; ++index) {
			auto const [position, texture]{Corner(index)};
			result[index * 5 + 0] = position.x;
			result[index * 5 + 1] = position.y;
			result[index * 5 + 2] = position.z;
			result[index * 5 + 3] = texture.x;
			result[index * 5 + 4] = texture.y;
		}
		return result;
	};
	std::vector<corners> written;
	std::vector<corners> back;
	for (std::size_t first = 0; first < ground.size(); first += 3) {
		written.push_back(triangle([&ground, first](std::size_t const Index) { return std::pair{ground[first + Index].position, ground[first + Index].texture}; }));
		back.push_back(triangle([&mesh, first](std::size_t const Index) {
			auto const vertex{mesh.indices[first + Index]};
			return std::pair{mesh.positions[vertex], mesh.attributes[vertex].texture};
		}));
	}
	std::ranges::sort(written);
	std::ranges::sort(back);
	CHECK(back == written);
	// the translucent patch keeps the order of its triangles
	auto const water{terrainPatch(2)};
	auto const watermesh{read.Mesh(1)};
	REQUIRE(watermesh.indices.size() == water.size());
	for (std::size_t corner = 0; corner < water.size(); ++corner)
		CHECK(watermesh.positions[watermesh.indices[corner]] == water[corner].position);
	CHECK(read.shapes[2].vertexCount == 0);
}

TEST_CASE("shape blocks: nodes that don't go with the shapes of a block, or aren't whole, are refused") {
	scene::shape_blocks::SectionBlock read;
	REQUIRE(scene::shape_blocks::Decode(scene::shape_blocks::Encode(wholeSection()), read));
	// a node fewer than the shapes
	auto fewer{wholeSection()};
	fewer.nodes.pop_back();
	CHECK_FALSE(scene::shape_blocks::Decode(scene::shape_blocks::Encode(fewer), read));
	CHECK(read.nodes.empty());
	// a place that isn't finite
	auto nan{wholeSection()};
	nan.nodes[1].center.x = std::numeric_limits<double>::quiet_NaN();
	CHECK_FALSE(scene::shape_blocks::Decode(scene::shape_blocks::Encode(nan), read));
	// the chunk of the nodes cut short, or with a byte too many
	auto const chunks{scene::shape_blocks::Encode(wholeSection())};
	auto const nodes{static_cast<std::size_t>(std::ranges::find(chunks, scene::shape_blocks::nodesTag, &world_cache::chunk::tag) - chunks.begin())};
	REQUIRE(nodes < chunks.size());
	auto cut{chunks};
	cut[nodes].data.resize(cut[nodes].data.size() - 3);
	CHECK_FALSE(scene::shape_blocks::Decode(cut, read));
	auto longer{chunks};
	longer[nodes].data.push_back(std::byte{0});
	CHECK_FALSE(scene::shape_blocks::Decode(longer, read));
	// a block of a section which loads its shapes from the scenery has no nodes, and needs none
	REQUIRE(scene::shape_blocks::Decode(scene::shape_blocks::Encode(section()), read));
	CHECK(read.nodes.empty());
}

TEST_CASE("shape blocks: the blocks held whole are refused when a terrain file of the scenery changes, and without world.terrain") {
	test::scratch_folder folder{"shape_blocks_terrain_changed"};
	auto const terrainfile{folder.write("l107/teren/lup_ter.scm", "node -1 0 none triangles grass 0 0 0 0 1 0 0 0 endtri\n")};
	auto const scenario{folder.write("l107.scn", "include l107/teren/lup_ter.scm end\n")};
	world_logic_cache::load_settings settings;
	settings.terrain = true;
	std::vector<std::string> const files{scenario, terrainfile};
	auto const sourcehash{world_logic_cache::source_hash(files, world_logic_cache::stamp_files(files), settings)};
	auto const path{folder.path() + "l107.shapes.eu07"};
	{
		std::vector<scene::shape_blocks::PlacedBlock> blocks;
		blocks.emplace_back(*scene::shape_blocks::SectionTile(6, 250, 250), 707.f, scene::shape_blocks::Encode(wholeSection()));
		std::ofstream output{path, std::ios::binary};
		REQUIRE(scene::shape_blocks::Write(output, std::move(blocks), {"grass"}, engine, sourcehash).empty());
	}
	// the files as they were: the cache is current
	CHECK(scene::shape_blocks::Reader{}.Open(path, engine, world_logic_cache::source_hash(files, world_logic_cache::stamp_files(files), settings)).empty());
	// a load without world.terrain has another source hash, so it neither uses the cache nor stands for it
	auto without{settings};
	without.terrain = false;
	CHECK(world_logic_cache::source_hash(files, world_logic_cache::stamp_files(files), without) != sourcehash);
	// a triangle more in the terrain file: the cache isn't used, the scenery is read and the cache made anew
	{
		std::ofstream terrain{terrainfile, std::ios::binary | std::ios::app};
		terrain << "node -1 0 none triangles grass 0 0 1 0 1 0 0 0 endtri\n";
	}
	CHECK_FALSE(scene::shape_blocks::Reader{}.Open(path, engine, world_logic_cache::source_hash(files, world_logic_cache::stamp_files(files), settings)).empty());
}

TEST_CASE("shape blocks: the setting of the switch trackbeds decides the blocks held whole, so it goes into their source hash with world.terrain") {
	std::vector<std::string> const files{"l107.scn"};
	world_logic_cache::load_settings settings;
	auto trackbeds{settings};
	trackbeds.switchTrackbeds = true;
	// without world.terrain the tape keeps the shapes of the trackbeds whole and the setting reads them anew: every cache stays current
	CHECK(world_logic_cache::source_hash(files, world_logic_cache::stamp_files(files), trackbeds) == world_logic_cache::source_hash(files, world_logic_cache::stamp_files(files), settings));
	settings.terrain = true;
	trackbeds.terrain = true;
	CHECK(world_logic_cache::source_hash(files, world_logic_cache::stamp_files(files), trackbeds) != world_logic_cache::source_hash(files, world_logic_cache::stamp_files(files), settings));
}

TEST_CASE("shape blocks: world.terrain.heights goes into the source hash only with world.terrain, so the caches made without it stay current") {
	std::vector<std::string> const files{"l107.scn"};
	world_logic_cache::load_settings settings;
	auto heights{settings};
	heights.terrain_heights = true;
	CHECK(world_logic_cache::source_hash(files, world_logic_cache::stamp_files(files), heights) == world_logic_cache::source_hash(files, world_logic_cache::stamp_files(files), settings));
	settings.terrain = true;
	heights.terrain = true;
	// turned on, the tape is recorded anew, and the height layer made with it
	CHECK(world_logic_cache::source_hash(files, world_logic_cache::stamp_files(files), heights) != world_logic_cache::source_hash(files, world_logic_cache::stamp_files(files), settings));
	settings.switchTrackbeds = true;
	heights.switchTrackbeds = true;
	CHECK(world_logic_cache::source_hash(files, world_logic_cache::stamp_files(files), heights) != world_logic_cache::source_hash(files, world_logic_cache::stamp_files(files), settings));
}

TEST_CASE("shape blocks: a file whose table of the sections has a tile that isn't one, or a radius that isn't finite or is negative, is refused") {
	test::scratch_folder folder{"shape_blocks_damaged_sections"};
	auto const path{folder.path() + "damaged.shapes.eu07"};
	auto const written = [&path](std::uint64_t const Raw, float const Radius) {
		world_cache::file_contents contents;
		contents.header.body = world_geometry::body::plane();
		contents.header.layer = world_cache::layer_kind::terrain_surface;
		contents.header.tile_level = 14;
		contents.header.engine_hash = engine;
		contents.header.source_hash = 1;
		world_cache::package_block sections{scene::shape_blocks::sectionsTag, std::vector<std::byte>(12)};
		std::memcpy(sections.data.data(), &Raw, 8);
		std::memcpy(sections.data.data() + 8, &Radius, 4);
		contents.package.push_back(std::move(sections));
		std::ofstream output{path, std::ios::binary};
		REQUIRE(world_cache::write(output, contents).empty());
	};
	auto const tile{scene::shape_blocks::SectionTile(6, 250, 250)->raw()};
	written(tile, 707.f);
	scene::shape_blocks::Reader reader;
	REQUIRE(reader.Open(path, engine, 1).empty());
	CHECK(reader.Sections().size() == 1);
	written(tile + 2, 707.f); // not a tile: its marker bit isn't the lowest set one
	CHECK_FALSE(scene::shape_blocks::Reader{}.Open(path, engine, 1).empty());
	written(tile, std::numeric_limits<float>::quiet_NaN());
	CHECK_FALSE(scene::shape_blocks::Reader{}.Open(path, engine, 1).empty());
	written(tile, -1.f);
	CHECK_FALSE(scene::shape_blocks::Reader{}.Open(path, engine, 1).empty());
}

// world.terrain: the ground of the logic of a section held whole, which the derailed vehicles and the deer read whatever was drawn: made
// of its block, the opaque shapes and those of water, in the numbers the renderer gets of their meshes, the origin and the offsets as floats
namespace {

using corners = std::array<glm::dvec3, 3>;

// the triangles in an order of their own, to compare them as sets
void sortTriangles(std::vector<corners> &Triangles) {
	auto const key = [](corners const &Triangle) {
		return std::array{Triangle[0].x, Triangle[0].y, Triangle[0].z, Triangle[1].x, Triangle[1].y, Triangle[1].z, Triangle[2].x, Triangle[2].y, Triangle[2].z};
	};
	std::ranges::sort(Triangles, [&key](corners const &Left, corners const &Right) { return key(Left) < key(Right); });
}

// the vertices the renderer is given of the corners of the triangles, kept in doubles by the scenery: the offsets from the origin as
// floats (basic_vertex::convert()), and the mesh welded of them (as shape_node::MakeCompactMesh() welds them)
struct uploaded {
	gfx::vertex_array vertices;
	gfx::CompactMesh mesh;
};

uploaded upload(std::vector<glm::dvec3> const &Corners, glm::dvec3 const &Origin, bool const Translucent) {
	uploaded result;
	for (auto const &corner : Corners) {
		// the offset as basic_vertex::convert() makes it
		auto &vertex{result.vertices.emplace_back(static_cast<glm::vec3>(corner - Origin), glm::vec3{0.f, 1.f, 0.f}, glm::vec2{0.f})};
		vertex.tangent = glm::vec4{1.f, 0.f, 0.f, 1.f};
	}
	REQUIRE(gfx::MakeCompactMesh(result.vertices, {}, Translucent, result.mesh));
	return result;
}

} // namespace

TEST_CASE("shape blocks: the ground of the logic of a section held whole is made of its block, in the numbers of its meshes") {
	auto const block{wholeSection()};
	test::scratch_folder folder{"shape_blocks_ground"};
	auto const path{folder.path() + "l107.shapes.eu07"};
	auto const tile{*scene::shape_blocks::SectionTile(6, 1250, 250)};
	{
		std::vector<scene::shape_blocks::PlacedBlock> blocks;
		blocks.emplace_back(tile, 790.25f, scene::shape_blocks::Encode(block));
		std::ofstream output{path, std::ios::binary};
		REQUIRE(scene::shape_blocks::Write(output, std::move(blocks), {"grass", "water@"}, engine, source).empty());
	}
	scene::shape_blocks::Reader reader;
	REQUIRE(reader.Open(path, engine, source).empty());
	std::vector<scene::shape_blocks::GroundShape> ground;
	std::string reason;
	REQUIRE(reader.ReadGround(tile, ground, reason));
	// the patch of its own, opaque, and the translucent patch of water; the shape which wasn't made compact gives none
	REQUIRE(ground.size() == 2);
	for (std::size_t index = 0; index < ground.size(); ++index) {
		auto const mesh{block.Mesh(index)};
		CHECK(ground[index].positions == mesh.positions);
		CHECK(ground[index].indices == mesh.indices);
		CHECK(ground[index].origin == block.nodes[index].origin);
	}
	CHECK_FALSE(ground[0].translucent);
	CHECK_FALSE(ground[0].water);
	CHECK(ground[1].translucent);
	CHECK(ground[1].water);
	// the box of the positions
	CHECK(ground[0].lowest == glm::vec3{0.f, 0.f, 0.f});
	CHECK(ground[0].highest == glm::vec3{24.f, 1.f, 24.f});
	// a translucent shape which isn't water isn't ground
	CHECK(scene::shape_blocks::BlockGround(block, {"grass", "glass"}).size() == 1);
	// a block whose section loads its shapes from the scenery has no nodes, and gives no ground; a tile without a block can't give any
	CHECK(scene::shape_blocks::BlockGround(section(), {"grass", "water"}).empty());
	CHECK_FALSE(reader.ReadGround(*scene::shape_blocks::SectionTile(6, 1251, 250), ground, reason));
}

TEST_CASE("shape blocks: the ground of the logic gives the heights of its mesh, the highest at or below a ceiling as mesh_ground::height") {
	// the shapes as the scenery holds them, far from the zero, each corner apart, in doubles: a slope rising 1 m in 10 m along x, a roof
	// over a corner of it 6.25 m up and a sheet of water over the slope
	glm::dvec3 const origin{250'000.0, 300.0, -1'000'000.0};
	auto const at = [&origin](double const X, double const Z, double const Y) { return origin + glm::dvec3{X, Y, Z}; };
	auto const slope = [](double const X) { return 0.1 * X + 0.123456789; };
	auto const ground{upload({at(0.3, 0.7, slope(0.3)), at(20.1, 0.7, slope(20.1)), at(20.1, 20.9, slope(20.1)), at(0.3, 0.7, slope(0.3)),
	                          at(20.1, 20.9, slope(20.1)), at(0.3, 20.9, slope(0.3))},
	                         origin, false)};
	auto const roof{upload({at(0.0, 0.0, 6.25), at(5.0, 0.0, 6.25), at(0.0, 5.0, 6.25)}, origin, false)};
	auto const water{upload({at(10.0, 10.0, 3.0), at(15.0, 10.0, 3.0), at(10.0, 15.0, 3.0)}, origin, true)};
	scene::shape_blocks::SectionBlock block;
	block.Add({0, 6, false}, ground.mesh);
	block.Add({0, 3, false}, roof.mesh);
	block.Add({1, 3, true}, water.mesh);
	for (int shape = 0; shape < 3; ++shape) {
		auto &node{block.nodes.emplace_back()};
		node.origin = origin;
	}
	scene::shape_blocks::SectionBlock read;
	REQUIRE(scene::shape_blocks::Decode(scene::shape_blocks::Encode(block), read));
	auto const shapes{scene::shape_blocks::BlockGround(read, {"grass", "water"})};
	REQUIRE(shapes.size() == 3);
	// the triangles as the derailed vehicles take them: of the opaque shapes, their corners the origin and the floats of the offsets
	std::vector<corners> triangles;
	for (auto const &shape : shapes) {
		if (shape.translucent)
			continue;
		for (std::size_t index = 0; index + 2 < shape.indices.size(); index += 3) {
			corners const triangle{shape.Point(shape.indices[index]), shape.Point(shape.indices[index + 1]), shape.Point(shape.indices[index + 2])};
			triangles.push_back(triangle);
		}
	}
	REQUIRE(triangles.size() == 3);
	// bit for bit the triangles a drawn section gives: the origin and the floats the renderer holds, each corner in its place
	std::vector<corners> drawn;
	for (auto const *shape : {&ground, &roof})
		for (std::size_t index = 0; index + 2 < shape->vertices.size(); index += 3) {
			corners const triangle{origin + glm::dvec3{shape->vertices[index].position}, origin + glm::dvec3{shape->vertices[index + 1].position},
			                       origin + glm::dvec3{shape->vertices[index + 2].position}};
			drawn.push_back(triangle);
		}
	auto sorted{triangles};
	sortTriangles(sorted);
	sortTriangles(drawn);
	CHECK(sorted == drawn);
	derail_motion::mesh_ground const terrain{triangles, glm::dvec2{origin.x - 5.0, origin.z - 5.0}, glm::dvec2{origin.x + 25.0, origin.z + 25.0}, 2.0};
	auto const height = [&terrain, &origin](double const X, double const Z, double const Ceiling) {
		return terrain.height(origin.x + X, origin.z + Z, origin.y + Ceiling);
	};
	// on the slope, within the float of an offset; the water isn't ground to the vehicles
	for (auto const &[x, z] : {std::pair{10.0, 10.0}, std::pair{12.5, 12.5}, std::pair{19.0, 2.0}, std::pair{1.0, 19.0}}) {
		auto const found{height(x, z, 100.0)};
		REQUIRE(found.has_value());
		CHECK(*found - origin.y == doctest::Approx(slope(x)).epsilon(1e-5));
	}
	// under the roof: the roof, or the slope below a ceiling under the roof
	CHECK(*height(1.0, 1.0, 100.0) - origin.y == doctest::Approx(6.25));
	CHECK(*height(1.0, 1.0, 6.0) - origin.y == doctest::Approx(slope(1.0)).epsilon(1e-5));
	// a ceiling under the slope: nothing; and nothing beyond the mesh
	CHECK_FALSE(height(10.0, 10.0, 0.5).has_value());
	CHECK_FALSE(height(22.0, 10.0, 100.0).has_value());
}

TEST_CASE("shape blocks: a block goes with the shapes it was made of, in their order, and with no others") {
	test::scratch_folder folder{"shape_blocks_match"};
	scene::shape_blocks::Reader reader;
	REQUIRE(reader.Open(writeFile(folder), engine, source).empty());
	scene::shape_blocks::SectionBlock block;
	std::string reason;
	REQUIRE(reader.Read(*scene::shape_blocks::SectionTile(6, 250, 250), block, reason));
	// the three shapes of section(), as the section loads them
	std::vector<scene::shape_blocks::ShapeSource> const shapes{
	    {"grass", 6, false, false, 0x0123'4567'89AB'CDEFULL},
	    {"water", 6, true, true, 0xFEDC'BA98'7654'3210ULL},
	    {"grass", 4, false, false, 0}};
	CHECK(scene::shape_blocks::BlockMatches(block, shapes, reader));

	// a shape without a mesh in the block is made as always, so whether it has user data doesn't count
	auto changed{shapes};
	changed[2].userdata = true;
	CHECK(scene::shape_blocks::BlockMatches(block, changed, reader));

	auto const differs = [&block, &reader](std::vector<scene::shape_blocks::ShapeSource> const &Shapes) {
		return false == scene::shape_blocks::BlockMatches(block, Shapes, reader);
	};
	// a shape more, or less
	changed = shapes;
	changed.push_back(shapes[0]);
	CHECK(differs(changed));
	changed = shapes;
	changed.pop_back();
	CHECK(differs(changed));
	// the shapes in another order: the meshes would go to the wrong shapes
	changed = shapes;
	std::swap(changed[0], changed[1]);
	CHECK(differs(changed));
	// each of what a shape is made of
	changed = shapes;
	changed[0].material = "water";
	CHECK(differs(changed));
	changed = shapes;
	changed[0].vertices = 9;
	CHECK(differs(changed));
	changed = shapes;
	changed[1].translucent = false;
	CHECK(differs(changed));
	changed = shapes;
	changed[1].userdata = false;
	CHECK(differs(changed));
	changed = shapes;
	changed[0].source ^= 1;
	CHECK(differs(changed));
}

TEST_CASE("shape blocks: the blocks of the sections packed one at a time as the file takes them give the file of the blocks packed ahead") {
	// three sections, the table of the sections not in the order of their tiles, each block its own
	std::vector<std::pair<world_geometry::tile_id, float>> const sections{
	    {*scene::shape_blocks::SectionTile(6, 1251, 250), 707.f}, {*scene::shape_blocks::SectionTile(6, 1250, 250), 790.25f}, {*scene::shape_blocks::SectionTile(6, 1250, 251), 600.5f}};
	auto const blockOf = [](std::size_t const Index) {
		auto block{wholeSection()};
		block.nodes[1].name = std::format("pole {}", Index);
		return scene::shape_blocks::Encode(block);
	};
	std::vector<scene::shape_blocks::PlacedBlock> placed;
	for (std::size_t index = 0; index < sections.size(); ++index)
		placed.emplace_back(sections[index].first, sections[index].second, blockOf(index));
	std::ostringstream ahead{std::ios::binary};
	REQUIRE(scene::shape_blocks::Write(ahead, std::move(placed), {"grass", "water@"}, engine, source).empty());

	std::vector<std::size_t> asked;
	auto const pack = [&sections, &blockOf, &asked](std::size_t const Index, world_cache::PackedTile &Packed) {
		asked.push_back(Index);
		scene::shape_blocks::PackedBlock packed;
		auto failure{scene::shape_blocks::Pack({sections[Index].first, sections[Index].second, blockOf(Index)}, packed)};
		Packed = std::move(packed.tile);
		return failure;
	};
	auto const order{scene::shape_blocks::FileOrder(sections)};
	std::ostringstream streamed{std::ios::binary};
	REQUIRE(scene::shape_blocks::Write(streamed, sections, order, {"grass", "water@"}, engine, source, pack).empty());
	CHECK(streamed.str() == ahead.str());
	// each block asked for once, in the order given, that of the tiles, the order of the file
	CHECK(asked == order);
	REQUIRE(asked.size() == sections.size());
	CHECK(std::ranges::is_sorted(asked, {}, [&sections](std::size_t const Index) { return sections[Index].first.raw(); }));
	CHECK(asked.front() != 0);

	// a block that can't be packed ends the file with its reason, and a section given twice is refused
	std::ostringstream failed{std::ios::binary};
	CHECK(scene::shape_blocks::Write(failed, sections, order, {"grass"}, engine, source, [](std::size_t, world_cache::PackedTile &) { return std::string{"too large"}; }) == "too large");
	auto twice{sections};
	twice.push_back(sections[0]);
	std::ostringstream repeated{std::ios::binary};
	CHECK(scene::shape_blocks::Write(repeated, twice, scene::shape_blocks::FileOrder(twice), {"grass", "water@"}, engine, source, [&pack](std::size_t const Index, world_cache::PackedTile &Packed) { return pack(Index % 3, Packed); }) == "a tile repeated in the same level of detail");
}

// the round trip of world.terrain: basic_region::StoreShapes() writes the blocks of the sections one at a time as the file takes them,
// the load reads the file back (openShapeCache()), AttachStoredShapes() gives each section of its table its radius and its block, and
// RestoreShapes() and StoredGround() make the section of its block. the scene isn't linked into the unit tests, so this goes through
// the same calls of shape_blocks those make
namespace {

// a section held whole, made its own by the name of a node and the radius of a cell
scene::shape_blocks::SectionBlock storedSection(std::size_t const Index) {
	auto block{wholeSection()};
	block.nodes[1].name = std::format("pole {}", Index);
	block.cells[0].radius += static_cast<float>(Index);
	return block;
}

void checkSameBlock(scene::shape_blocks::SectionBlock const &Read, scene::shape_blocks::SectionBlock const &Stored) {
	CHECK(Read.shapes == Stored.shapes);
	CHECK(Read.nodes == Stored.nodes);
	CHECK(Read.cells == Stored.cells);
	CHECK(Read.positions == Stored.positions);
	CHECK(Read.indices == Stored.indices);
	CHECK(Read.userdata.size() == Stored.userdata.size());
	REQUIRE(Read.shapes.size() == Stored.shapes.size());
	for (std::size_t shape = 0; shape < Stored.shapes.size(); ++shape)
		CHECK(same(Read.Mesh(shape), Stored.Mesh(shape)));
}

} // namespace

TEST_CASE("shape blocks: the sections stored one block at a time are attached with their radii and restored as they were stored") {
	// the sections in the order of the region, which isn't that of their tiles
	std::vector<std::pair<world_geometry::tile_id, float>> const table{
	    {*scene::shape_blocks::SectionTile(6, 1251, 250), 707.f}, {*scene::shape_blocks::SectionTile(6, 1250, 250), 790.25f}, {*scene::shape_blocks::SectionTile(6, 1250, 252), 600.5f}};
	std::vector<std::string> const names{"grass", "water@"};
	test::scratch_folder folder{"shape_blocks_store_attach_restore"};
	auto const path{folder.path() + "l107.shapes.eu07"};
	{
		std::ofstream output{path, std::ios::binary};
		auto const pack = [&table](std::size_t const Index, world_cache::PackedTile &Packed) {
			scene::shape_blocks::PackedBlock packed;
			auto failure{scene::shape_blocks::Pack({table[Index].first, table[Index].second, scene::shape_blocks::Encode(storedSection(Index))}, packed)};
			Packed = std::move(packed.tile);
			return failure;
		};
		REQUIRE(scene::shape_blocks::Write(output, table, scene::shape_blocks::FileOrder(table), names, engine, source, pack).empty());
	}
	// read back, the table of the sections as it was given, each with its radius, before any block is read
	auto reader{std::make_shared<scene::shape_blocks::Reader>()};
	REQUIRE(reader->Open(path, engine, source).empty());
	CHECK(reader->Sections() == table);
	for (std::size_t index = 0; index < table.size(); ++index) {
		auto const tile{table[index].first};
		REQUIRE(reader->HasBlock(tile));
		auto const stored{storedSection(index)};
		// the shapes of the section with their meshes, what places them and its cells
		scene::shape_blocks::SectionBlock restored;
		std::string reason;
		REQUIRE(reader->Read(tile, restored, reason));
		checkSameBlock(restored, stored);
		for (auto const &shape : restored.shapes)
			CHECK(reader->Name(shape.material) == names[shape.material]);
		// the ground of the logic of the section, the very numbers of the meshes stored
		std::vector<scene::shape_blocks::GroundShape> ground;
		REQUIRE(reader->ReadGround(tile, ground, reason));
		auto const expected{scene::shape_blocks::BlockGround(stored, names)};
		REQUIRE(ground.size() == expected.size());
		for (std::size_t shape = 0; shape < ground.size(); ++shape) {
			CHECK(ground[shape].origin == expected[shape].origin);
			CHECK(ground[shape].water == expected[shape].water);
			CHECK(ground[shape].positions == expected[shape].positions);
			CHECK(ground[shape].indices == expected[shape].indices);
		}
	}
	CHECK_FALSE(reader->HasBlock(*scene::shape_blocks::SectionTile(6, 1250, 251)));
}
