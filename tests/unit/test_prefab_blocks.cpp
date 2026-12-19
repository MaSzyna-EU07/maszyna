#include "stdafx.h"
#include "doctest.h"
#include "scratch.h"

#include "model/vertex.h"
#include "scene/prefabblocks.h"
#include "scene/scenenode.h"
#include "scene/shapeblocks.h"
#include "scene/shapespill.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <fstream>
#include <limits>
#include <span>
#include <sstream>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

// the prefabs of the cache of the shapes (world.terrain.prefabs, scene/prefabblocks.h): the geometry of a shape of a template kept once
// and each copy as a record of where it went; a block read is put back together of them, so the section gets the meshes it would get
// without them, and a table or a record that isn't whole refuses the block
namespace {

using scene::prefab_blocks::Piece;
using scene::shape_blocks::MeshPart;
using scene::shape_blocks::Segment;

world_vertex vertex(glm::dvec3 const &Position, glm::vec3 const &Normal, glm::vec2 const &Texture) {
	world_vertex result;
	result.position = Position;
	result.normal = Normal;
	result.texture = Texture;
	return result;
}

// the geometry of a template in its own frame: a quad standing up and a slanted triangle, with texture coordinates that make tangents
std::vector<world_vertex> plant() {
	glm::vec3 const front{0.f, 0.f, 1.f};
	glm::vec3 const slant{glm::normalize(glm::vec3{0.3f, 0.8f, 0.2f})};
	return {vertex({-0.5, 0.0, 0.1}, front, {0.f, 0.f}), vertex({0.5, 0.0, 0.1}, front, {1.f, 0.f}), vertex({0.5, 1.7, 0.1}, front, {1.f, 1.f}),
	        vertex({-0.5, 0.0, 0.1}, front, {0.f, 0.f}), vertex({0.5, 1.7, 0.1}, front, {1.f, 1.f}), vertex({-0.5, 1.7, 0.1}, front, {0.f, 1.f}),
	        vertex({0.0, 0.2, -0.3}, slant, {0.25f, 0.5f}), vertex({0.7, 0.4, -0.1}, slant, {0.75f, 0.5f}), vertex({0.1, 1.1, 0.3}, slant, {0.5f, 0.9f})};
}

// a triangle of the shape's own, in the world
std::vector<world_vertex> ground(double const X) {
	glm::vec3 const up{0.f, 1.f, 0.f};
	return {vertex({X, 0.0, 0.0}, up, {0.f, 0.f}), vertex({X + 4.0, 0.0, 0.0}, up, {2.f, 0.f}), vertex({X, 0.0, 4.0}, up, {0.f, 2.f})};
}

glm::vec3 const rotation{10.f, 35.f, -70.f};
glm::dvec3 const offset{523.25, 12.5, -311.75};
glm::dvec3 const origin{500.0, 0.0, -500.0};

std::vector<world_vertex> placed(glm::vec3 const &Rotation, glm::dvec3 const &Offset) {
	auto vertices{plant()};
	scene::prefab_blocks::PlaceVertices(vertices, Rotation, Offset);
	return vertices;
}

gfx::CompactMesh prefab() {
	gfx::CompactMesh mesh;
	REQUIRE(scene::prefab_blocks::MakePrefab(plant(), mesh));
	return mesh;
}

// the triangles of the vertices welded as a shape's, relative to the origin
gfx::CompactMesh welded(std::vector<world_vertex> const &Vertices, bool const Keeporder) {
	gfx::vertex_array vertices;
	for (auto const &item : Vertices)
		vertices.emplace_back(gfx::basic_vertex::convert(item, origin));
	gfx::calculate_tangents(vertices, gfx::index_array(), GL_TRIANGLES);
	gfx::CompactMesh mesh;
	REQUIRE(gfx::MakeCompactMesh(vertices, {}, Keeporder, mesh));
	return mesh;
}

bool same(gfx::CompactMesh const &Left, gfx::CompactMesh const &Right) {
	auto const sameattributes{std::ranges::equal(Left.attributes, Right.attributes, [](gfx::compact_attributes const &A, gfx::compact_attributes const &B) { return A.qtangent == B.qtangent && A.texture == B.texture; })};
	return Left.indices == Right.indices && Left.positions == Right.positions && sameattributes && Left.userdata.empty() == Right.userdata.empty();
}

// the triangle corners of the mesh, as the gpu takes them
gfx::vertex_array corners(gfx::CompactMesh const &Mesh) {
	auto const vertices{gfx::decode_compact(Mesh.positions, Mesh.attributes)};
	gfx::vertex_array result;
	for (auto const index : Mesh.indices)
		result.push_back(vertices[index]);
	return result;
}

// a block of a shape of segments (its own triangle, the prefab placed, its own triangle again) and of a shape of its own mesh
scene::shape_blocks::SectionBlock segmented(std::vector<gfx::CompactMesh> const &Prefabs) {
	std::vector<MeshPart> parts(3);
	parts[0].own = welded(ground(490.0), false);
	parts[1].prefab = 0;
	parts[1].rotation = rotation;
	parts[1].offset = glm::vec3{offset - origin};
	parts[2].own = welded(ground(530.0), false);
	scene::shape_blocks::SectionBlock block;
	block.Add({0, 15, false}, parts, Prefabs);
	block.Add({1, 3, true}, welded(ground(600.0), true));
	return block;
}

// the same block with the meshes whole
scene::shape_blocks::SectionBlock whole(std::vector<gfx::CompactMesh> const &Prefabs) {
	auto mesh{welded(ground(490.0), false)};
	scene::prefab_blocks::AppendPlaced(Prefabs[0], rotation, glm::vec3{offset - origin}, mesh);
	auto const tail{welded(ground(530.0), false)};
	auto const base{static_cast<gfx::basic_index>(mesh.positions.size())};
	mesh.positions.insert(mesh.positions.end(), tail.positions.begin(), tail.positions.end());
	mesh.attributes.insert(mesh.attributes.end(), tail.attributes.begin(), tail.attributes.end());
	for (auto const index : tail.indices)
		mesh.indices.push_back(base + index);
	scene::shape_blocks::SectionBlock block;
	block.Add({0, 15, false}, mesh);
	block.Add({1, 3, true}, welded(ground(600.0), true));
	return block;
}

} // namespace

TEST_CASE("prefab blocks: the loader's placement turns about Z, X and then Y, then moves; nothing at zero") {
	auto vertices{plant()};
	auto const untouched{vertices};
	scene::prefab_blocks::PlaceVertices(vertices, glm::vec3{0.f}, glm::dvec3{0.0});
	CHECK(std::ranges::equal(vertices, untouched, [](world_vertex const &A, world_vertex const &B) { return A.position == B.position && A.normal == B.normal; }));

	std::vector<world_vertex> point{vertex({1.0, 0.0, 0.0}, {1.f, 0.f, 0.f}, {0.f, 0.f})};
	scene::prefab_blocks::PlaceVertices(point, glm::vec3{0.f, 90.f, 0.f}, glm::dvec3{10.0, 20.0, 30.0});
	CHECK(point[0].position.x == doctest::Approx(10.0));
	CHECK(point[0].position.y == doctest::Approx(20.0));
	CHECK(point[0].position.z == doctest::Approx(29.0));
	CHECK(point[0].normal.z == doctest::Approx(-1.f));
}

TEST_CASE("prefab blocks: the library keeps each geometry once and counts its uses") {
	scene::prefab_blocks::Library library;
	auto const first{library.Add(plant())};
	CHECK(library.Add(plant()) == first);
	auto other{plant()};
	other[4].texture.x = 0.9f;
	auto const second{library.Add(other)};
	CHECK(second != first);
	CHECK(library.Size() == 2);
	CHECK(library.Uses(first) == 2);
	CHECK(library.Uses(second) == 1);
	CHECK(library.Vertices(second)[4].texture.x == 0.9f);
	library.Clear();
	CHECK(library.Size() == 0);
}

TEST_CASE("prefab blocks: a piece matches only the vertices its geometry gives placed, bit for bit") {
	auto shape{ground(490.0)};
	auto const copy{placed(rotation, offset)};
	shape.insert(shape.end(), copy.begin(), copy.end());
	auto const tail{ground(530.0)};
	shape.insert(shape.end(), tail.begin(), tail.end());

	Piece const piece{0, 3, rotation, offset};
	CHECK(scene::prefab_blocks::Matches(piece, plant(), shape));
	CHECK_FALSE(scene::prefab_blocks::Matches({0, 0, rotation, offset}, plant(), shape));
	CHECK_FALSE(scene::prefab_blocks::Matches({0, 6, rotation, offset}, plant(), shape));
	CHECK_FALSE(scene::prefab_blocks::Matches({0, 3, rotation, offset + glm::dvec3{0.0, 0.0, 1e-9}}, plant(), shape));
	CHECK_FALSE(scene::prefab_blocks::Matches({0, 13, rotation, offset}, plant(), shape));
	auto changed{shape};
	changed[7].normal.y = std::nextafter(changed[7].normal.y, 2.f);
	CHECK_FALSE(scene::prefab_blocks::Matches(piece, plant(), changed));
}

TEST_CASE("prefab blocks: the table of the prefabs reads back as written; a changed byte or a cut table is refused") {
	std::vector<gfx::CompactMesh> const prefabs{prefab(), welded(ground(0.0), true)};
	auto const table{scene::prefab_blocks::EncodeTable(prefabs)};
	std::vector<gfx::CompactMesh> read;
	REQUIRE(scene::prefab_blocks::DecodeTable(table, read));
	REQUIRE(read.size() == 2);
	CHECK(same(read[0], prefabs[0]));
	CHECK(same(read[1], prefabs[1]));
	// a prefab of fewer than 65536 vertices keeps its indices in 16 bits: the header, 28 B a vertex, 2 B an index
	CHECK(scene::prefab_blocks::EncodePrefab(prefabs[0]).size() == 16 + 28 * prefabs[0].positions.size() + 2 * prefabs[0].indices.size());

	for (std::size_t at : {std::size_t{2}, std::size_t{30}, table.size() - 1}) {
		auto changed{table};
		changed[at] ^= std::byte{0x10};
		CHECK_FALSE(scene::prefab_blocks::DecodeTable(changed, read));
		CHECK(read.empty());
	}
	CHECK_FALSE(scene::prefab_blocks::DecodeTable(std::span{table}.first(table.size() - 1), read));
	auto longer{table};
	longer.push_back(std::byte{0});
	CHECK_FALSE(scene::prefab_blocks::DecodeTable(longer, read));

	// a block whose index is outside its vertices, even with its id right
	auto broken{prefabs[1]};
	broken.indices[1] = 3;
	gfx::CompactMesh mesh;
	CHECK_FALSE(scene::prefab_blocks::DecodePrefab(scene::prefab_blocks::EncodePrefab(broken), mesh));
	CHECK_FALSE(scene::prefab_blocks::DecodeTable(scene::prefab_blocks::EncodeTable({prefabs[0], broken}), read));
}

TEST_CASE("prefab blocks: a prefab placed gives the triangles the loader's placement gives, within a step of a float") {
	auto const expected{corners(welded(placed(rotation, offset), true))};
	gfx::CompactMesh mesh;
	scene::prefab_blocks::AppendPlaced(prefab(), rotation, glm::vec3{offset - origin}, mesh);
	auto const actual{corners(mesh)};
	REQUIRE(actual.size() == expected.size());
	for (std::size_t index = 0; index < actual.size(); ++index) {
		CHECK(glm::length(actual[index].position - expected[index].position) < 1e-4f);
		CHECK(glm::length(actual[index].normal - expected[index].normal) < 1e-3f);
		CHECK(glm::length(glm::vec3{actual[index].tangent} - glm::vec3{expected[index].tangent}) < 1e-3f);
		CHECK(actual[index].tangent.w == expected[index].tangent.w);
		CHECK(actual[index].texture == expected[index].texture);
	}
	// and its indices after the vertices the mesh had
	gfx::CompactMesh twice;
	scene::prefab_blocks::AppendPlaced(prefab(), rotation, glm::vec3{0.f}, twice);
	scene::prefab_blocks::AppendPlaced(prefab(), rotation, glm::vec3{0.f}, twice);
	CHECK(twice.indices[prefab().indices.size()] == prefab().indices[0] + prefab().positions.size());
}

TEST_CASE("prefab blocks: a block of shapes of segments reads back as the block of their meshes whole") {
	std::vector<gfx::CompactMesh> const prefabs{prefab()};
	auto const block{segmented(prefabs)};
	REQUIRE(block.segments.size() == 2);
	CHECK(block.segments[0].size() == 3);
	CHECK(block.segments[1].empty());
	// the prefab's vertices aren't in the streams
	CHECK(block.positions.size() == 3 * welded(ground(0.0), false).positions.size());

	scene::shape_blocks::SectionBlock read;
	REQUIRE(scene::shape_blocks::Decode(scene::shape_blocks::Encode(block), read, prefabs));
	auto const expected{whole(prefabs)};
	CHECK(read.segments.empty());
	CHECK(read.shapes == expected.shapes);
	CHECK(same(read.Mesh(0), expected.Mesh(0)));
	CHECK(same(read.Mesh(1), expected.Mesh(1)));
	// the meshes as they'd be made of the shape's vertices, within a step of a float
	CHECK(corners(read.Mesh(0)).size() == 15);

	// without the prefabs, or with a record that isn't whole, the block is refused
	CHECK_FALSE(scene::shape_blocks::Decode(scene::shape_blocks::Encode(block), read));
	CHECK(read.shapes.empty());
	auto missing{block};
	missing.segments[0][1].prefab = 1;
	CHECK_FALSE(scene::shape_blocks::Decode(scene::shape_blocks::Encode(missing), read, prefabs));
	auto outside{block};
	outside.segments[0][2].firstVertex = static_cast<std::uint32_t>(block.positions.size());
	CHECK_FALSE(scene::shape_blocks::Decode(scene::shape_blocks::Encode(outside), read, prefabs));
	auto nan{block};
	nan.segments[0][1].offset.y = std::numeric_limits<float>::quiet_NaN();
	CHECK_FALSE(scene::shape_blocks::Decode(scene::shape_blocks::Encode(nan), read, prefabs));
	auto counted{block};
	counted.shapes[0].vertexCount += 1;
	CHECK_FALSE(scene::shape_blocks::Decode(scene::shape_blocks::Encode(counted), read, prefabs));
	auto cut{scene::shape_blocks::Encode(block)};
	cut.back().data.pop_back();
	CHECK_FALSE(scene::shape_blocks::Decode(cut, read, prefabs));
}

TEST_CASE("prefab blocks: the file holds the table of its prefabs only when there are some, and its blocks read put back together") {
	std::vector<gfx::CompactMesh> const prefabs{prefab()};
	std::vector<std::string> const names{"grass", "leaves"};
	std::vector<std::pair<world_geometry::tile_id, float>> const sections{{*scene::shape_blocks::SectionTile(6, 250, 250), 700.f}};
	auto const order{scene::shape_blocks::FileOrder(sections)};
	auto const pack = [&prefabs](std::size_t, world_cache::PackedTile &Packed) {
		scene::shape_blocks::PackedBlock packed;
		auto const failure{scene::shape_blocks::Pack({*scene::shape_blocks::SectionTile(6, 250, 250), 700.f, scene::shape_blocks::Encode(segmented(prefabs))}, packed)};
		Packed = std::move(packed.tile);
		return failure;
	};
	test::scratch_folder folder{"prefab_blocks_file"};
	auto const path{folder.path("calkowo.shapes.eu07")};
	{
		std::ofstream output{path, std::ios::binary};
		REQUIRE(scene::shape_blocks::Write(output, sections, order, scene::shape_blocks::FileHead{names, 1, 2, prefabs}, pack).empty());
	}
	scene::shape_blocks::Reader reader;
	REQUIRE(reader.Open(path, 1, 2).empty());
	REQUIRE(reader.Prefabs().size() == 1);
	scene::shape_blocks::SectionBlock read;
	std::string reason;
	REQUIRE(reader.Read(sections[0].first, read, reason));
	CHECK(same(read.Mesh(0), whole(prefabs).Mesh(0)));
	REQUIRE(reader.ReadApart(sections[0].first, read, reason));
	CHECK(same(read.Mesh(0), whole(prefabs).Mesh(0)));

	// without prefabs the file is the one written without the switch, byte for byte
	auto const plain = [](std::size_t, world_cache::PackedTile &Packed) {
		scene::shape_blocks::PackedBlock packed;
		auto const failure{scene::shape_blocks::Pack({*scene::shape_blocks::SectionTile(6, 250, 250), 700.f, scene::shape_blocks::Encode(scene::shape_blocks::SectionBlock{})}, packed)};
		Packed = std::move(packed.tile);
		return failure;
	};
	std::ostringstream before;
	std::ostringstream after;
	std::vector<gfx::CompactMesh> const none;
	REQUIRE(scene::shape_blocks::Write(before, sections, order, names, 1, 2, plain).empty());
	REQUIRE(scene::shape_blocks::Write(after, sections, order, scene::shape_blocks::FileHead{names, 1, 2, none}, plain).empty());
	CHECK(before.str() == after.str());
	scene::shape_blocks::Reader without;
	std::ofstream{folder.path("plain.shapes.eu07"), std::ios::binary} << before.str();
	REQUIRE(without.Open(folder.path("plain.shapes.eu07"), 1, 2).empty());
	CHECK(without.Prefabs().empty());
}

TEST_CASE("prefab blocks: the spill keeps the pieces of a shape, and a shape without them is spilled as before") {
	scene::shape_node::shapenode_data data;
	data.vertices = ground(490.0);
	auto const copy{placed(rotation, offset)};
	data.vertices.insert(data.vertices.end(), copy.begin(), copy.end());
	data.pieces.emplace_back(scene::prefab_blocks::Piece{4, 3, rotation, offset});
	CHECK(scene::prefab_blocks::Matches(data.pieces[0], plant(), data.vertices));

	std::string bytes;
	scene::shape_spill::Encode("plant", data, bytes);
	std::string name;
	scene::shape_node::shapenode_data read;
	REQUIRE(scene::shape_spill::Decode(bytes, name, read));
	CHECK(read.pieces == data.pieces);
	// a cut note is refused
	CHECK_FALSE(scene::shape_spill::Decode(std::string_view{bytes}.substr(0, bytes.size() - 1), name, read));

	data.pieces.clear();
	std::string plain;
	scene::shape_spill::Encode("plant", data, plain);
	CHECK(plain.size() + 4 + 44 == bytes.size());
	REQUIRE(scene::shape_spill::Decode(plain, name, read));
	CHECK(read.pieces.empty());
}
