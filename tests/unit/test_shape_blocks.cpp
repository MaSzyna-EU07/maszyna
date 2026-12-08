#include "stdafx.h"
#include "doctest.h"
#include "scratch.h"

#include "model/vertex.h"
#include "scene/shapeblocks.h"

#include <cmath>
#include <filesystem>
#include <fstream>
#include <limits>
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
	block.Add({0, 6, false, false, 0x0123'4567'89AB'CDEFull}, welded(quad(0.f), {}));
	gfx::userdata_array userdata(6, gfx::vertex_userdata{glm::vec4{0.25f, 0.5f, 0.75f, 1.f}});
	block.Add({1, 6, true, false, 0xFEDC'BA98'7654'3210ull}, welded(quad(2.f), userdata));
	block.Add({0, 4, false}, gfx::CompactMesh{});
	return block;
}

bool same(gfx::CompactMesh const &Left, gfx::CompactMesh const &Right) {
	auto const sameattributes{std::ranges::equal(Left.attributes, Right.attributes, [](gfx::compact_attributes const &A, gfx::compact_attributes const &B) { return A.qtangent == B.qtangent && A.texture == B.texture; })};
	auto const sameuserdata{std::ranges::equal(Left.userdata, Right.userdata, [](gfx::vertex_userdata const &A, gfx::vertex_userdata const &B) { return A.data == B.data; })};
	return Left.indices == Right.indices && Left.positions == Right.positions && sameattributes && sameuserdata;
}

std::uint64_t const engine{0x1234'5678'9ABC'DEF0ull};
std::uint64_t const source{0x0FED'CBA9'8765'4321ull};

// the file of two sections in the scratch folder
std::string writeFile(test::scratch_folder const &Folder) {
	std::vector<std::pair<world_geometry::tile_id, scene::shape_blocks::SectionBlock>> blocks;
	blocks.emplace_back(*scene::shape_blocks::SectionTile(6, 250, 250), section());
	blocks.emplace_back(*scene::shape_blocks::SectionTile(6, 251, 249), section());
	auto const path{Folder.path("td.shapes.eu07")};
	std::ofstream output{path, std::ios::binary};
	REQUIRE(scene::shape_blocks::Write(output, blocks, {"grass", "water"}, engine, source).empty());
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
	CHECK(read.shapes[1].source == 0xFEDC'BA98'7654'3210ull);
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

TEST_CASE("shape blocks: a file cut short or with a broken block is refused") {
	test::scratch_folder folder{"shape_blocks_broken"};
	auto const path{writeFile(folder)};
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

TEST_CASE("shape blocks: a block goes with the shapes it was made of, in their order, and with no others") {
	test::scratch_folder folder{"shape_blocks_match"};
	scene::shape_blocks::Reader reader;
	REQUIRE(reader.Open(writeFile(folder), engine, source).empty());
	scene::shape_blocks::SectionBlock block;
	std::string reason;
	REQUIRE(reader.Read(*scene::shape_blocks::SectionTile(6, 250, 250), block, reason));
	// the three shapes of section(), as the section loads them
	std::vector<scene::shape_blocks::ShapeSource> const shapes{
	    {"grass", 6, false, false, 0x0123'4567'89AB'CDEFull},
	    {"water", 6, true, true, 0xFEDC'BA98'7654'3210ull},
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
