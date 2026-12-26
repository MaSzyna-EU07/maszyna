#include "stdafx.h"
#include "doctest.h"
#include "scratch.h"

#include "scene/heightlayer.h"
#include "scene/shapespill.h"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <filesystem>
#include <format>
#include <limits>
#include <optional>
#include <random>
#include <span>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

// the spill of the first load (world.streaming, scene/shapespill.h): the shapes written to a scratch file as the scenery is read come
// back as they were, every bit of them, from the file or from the buffer a failed write left them in; the materials of a section are
// numbered in the order its block meets them before any shape is read back. the terrain shapes written as the blocks are made come back
// in the order of the sections, and the height layer made of them is the one made of the shapes held
namespace {

using scene::shape_spill::Record;

template <typename Type_> bool sameBits(Type_ const &Left, Type_ const &Right) {
	return std::memcmp(&Left, &Right, sizeof(Type_)) == 0;
}

bool sameBits(glm::dvec3 const &Left, glm::dvec3 const &Right) {
	return sameBits(Left.x, Right.x) && sameBits(Left.y, Right.y) && sameBits(Left.z, Right.z);
}

bool sameBits(glm::vec4 const &Left, glm::vec4 const &Right) {
	return sameBits(Left.x, Right.x) && sameBits(Left.y, Right.y) && sameBits(Left.z, Right.z) && sameBits(Left.w, Right.w);
}

void checkSame(scene::shape_node::shapenode_data const &Read, scene::shape_node::shapenode_data const &Written) {
	CHECK(sameBits(Read.area.center, Written.area.center));
	CHECK(sameBits(Read.area.radius, Written.area.radius));
	CHECK(sameBits(Read.rangesquared_min, Written.rangesquared_min));
	CHECK(sameBits(Read.rangesquared_max, Written.rangesquared_max));
	CHECK(Read.visible == Written.visible);
	CHECK(Read.translucent == Written.translucent);
	CHECK(Read.decal == Written.decal);
	CHECK(Read.terrain == Written.terrain);
	CHECK(Read.material == Written.material);
	CHECK(sameBits(Read.lighting.diffuse, Written.lighting.diffuse));
	CHECK(sameBits(Read.lighting.ambient, Written.lighting.ambient));
	CHECK(sameBits(Read.lighting.specular, Written.lighting.specular));
	CHECK(sameBits(Read.origin, Written.origin));
	CHECK(Read.terrainfile == Written.terrainfile);
	REQUIRE(Read.vertices.size() == Written.vertices.size());
	for (std::size_t index = 0; index < Written.vertices.size(); ++index) {
		auto const &read{Read.vertices[index]};
		auto const &written{Written.vertices[index]};
		CHECK(sameBits(read.position, written.position));
		CHECK((sameBits(read.normal.x, written.normal.x) && sameBits(read.normal.y, written.normal.y) && sameBits(read.normal.z, written.normal.z)));
		CHECK((sameBits(read.texture.x, written.texture.x) && sameBits(read.texture.y, written.texture.y)));
	}
	REQUIRE(Read.userdata.size() == Written.userdata.size());
	for (std::size_t index = 0; index < Written.userdata.size(); ++index)
		CHECK(sameBits(Read.userdata[index].data, Written.userdata[index].data));
}

// a shape with every field set, Seed making it its own; numbers whose bits a conversion would change among them
scene::shape_node::shapenode_data shape(int const Seed, std::size_t const Vertices, bool const Userdata) {
	scene::shape_node::shapenode_data data;
	data.area.center = {1234567.123456789 + Seed, -0.0, 1e-310};
	data.area.radius = 707.10678f + static_cast<float>(Seed);
	data.rangesquared_min = 0.0;
	data.rangesquared_max = (Seed % 2 == 0 ? std::numeric_limits<double>::max() : 250000.0);
	data.visible = (Seed % 3 != 0);
	data.translucent = (Seed % 2 == 1);
	data.decal = (Seed % 5 == 0);
	data.terrain = (Seed % 4 == 0);
	data.material = 40 + Seed;
	data.lighting.diffuse = {0.1f, 0.2f, 0.3f, 1.f};
	data.lighting.ambient = {0.25f, 0.5f, 0.75f, 1.f};
	data.lighting.specular = {0.f, -0.f, 1e-40f, 1.f};
	data.origin = {-5000.5, 120.25 + Seed, 3.0e6};
	data.terrainfile = static_cast<std::uint16_t>(Seed * 7);
	for (std::size_t index = 0; index < Vertices; ++index) {
		auto &vertex{data.vertices.emplace_back()};
		vertex.position = {std::nextafter(1000.0 * static_cast<double>(index), 1e9) + Seed, 0.1 * static_cast<double>(index), -2.0e5 / (static_cast<double>(index) + 3.0)};
		vertex.normal = {0.f, 1.f, -0.f};
		vertex.texture = {static_cast<float>(index) * 0.37f, 1.f / 3.f};
		if (Userdata)
			data.userdata.push_back(gfx::vertex_userdata{glm::vec4{0.5f, static_cast<float>(index), -1.f, 1e-38f}});
	}
	return data;
}

} // namespace

TEST_CASE("shape spill: a shape comes back from its bytes with every field the same, bit for bit") {
	auto const written{shape(3, 9, true)};
	std::string bytes;
	scene::shape_spill::Encode("pole \"7\"\twith odd bytes \xC5\x82", written, bytes);
	std::string name;
	scene::shape_node::shapenode_data read;
	REQUIRE(scene::shape_spill::Decode(bytes, name, read));
	CHECK(name == "pole \"7\"\twith odd bytes \xC5\x82");
	checkSame(read, written);

	// with no name, no vertices and no user data, and with each flag alone
	for (int seed = 0; seed < 6; ++seed) {
		auto const plain{shape(seed, 0, false)};
		std::string encoded;
		scene::shape_spill::Encode("", plain, encoded);
		std::string plainname{"x"};
		scene::shape_node::shapenode_data back;
		REQUIRE(scene::shape_spill::Decode(encoded, plainname, back));
		CHECK(plainname.empty());
		checkSame(back, plain);
	}
}

TEST_CASE("shape spill: bytes that aren't one whole shape are refused") {
	std::string bytes;
	scene::shape_spill::Encode("ground", shape(1, 4, true), bytes);
	std::string name;
	scene::shape_node::shapenode_data read;
	// each one cut short
	for (std::size_t size = 0; size < bytes.size(); ++size)
		CHECK_FALSE(scene::shape_spill::Decode(std::string_view{bytes}.substr(0, size), name, read));
	// one with a byte more
	CHECK_FALSE(scene::shape_spill::Decode(bytes + '\0', name, read));
	// a count of vertices the bytes can't hold
	auto huge{bytes};
	auto const at{bytes.size() - (4 * (3 * 8 + 5 * 4) + 4 + 4 * 16 + 4)};
	std::uint32_t const count{0xFFFF'FFFFu};
	std::memcpy(huge.data() + at, &count, sizeof(count));
	CHECK_FALSE(scene::shape_spill::Decode(huge, name, read));
}

TEST_CASE("shape spill: the shapes are read back from the file and from the buffer not written, and the file goes with the spill") {
	test::scratch_folder folder{"shape_spill_file"};
	std::filesystem::path const path{folder.path("l107.shapes.eu07.1f.spill.tmp")};
	std::vector<std::pair<scene::shape_spill::Place, scene::shape_node::shapenode_data>> shapes;
	{
		// a buffer of a few hundred bytes, so most of the shapes go to the file and the last ones stay in it
		scene::shape_spill::Spill spill{path, 600};
		REQUIRE(spill.Ok());
		for (int seed = 0; seed < 40; ++seed) {
			auto data{shape(seed, static_cast<std::size_t>(seed % 7), seed % 3 == 0)};
			auto const place{spill.Add(std::format("shape {}", seed), data)};
			shapes.emplace_back(place, std::move(data));
		}
		CHECK_FALSE(spill.Failed());
		spill.Finish();
		CHECK(std::filesystem::file_size(path) == spill.Size());
		// in any order
		for (std::size_t index = shapes.size(); index-- > 0;) {
			std::string name;
			scene::shape_node::shapenode_data read;
			REQUIRE(spill.Read(shapes[index].first, name, read));
			CHECK(name == "shape " + std::to_string(index));
			checkSame(read, shapes[index].second);
		}
		// a place outside the shapes
		std::string name;
		scene::shape_node::shapenode_data read;
		CHECK_FALSE(spill.Read({spill.Size(), 10}, name, read));
		CHECK_FALSE(spill.Read({shapes[1].first.offset, shapes[1].first.size + 1}, name, read));
	}
	CHECK_FALSE(std::filesystem::exists(path));

	// a folder that isn't there: no spill
	scene::shape_spill::Spill nowhere{folder.path("none/l107.shapes.eu07.1f.spill.tmp")};
	CHECK_FALSE(nowhere.Ok());
}

TEST_CASE("shape spill: after a write fails, as on a full disk, the shapes appended before and since are read back") {
	test::scratch_folder folder{"shape_spill_failed"};
	scene::shape_spill::Spill spill{folder.path("l107.shapes.eu07.2e.spill.tmp"), 600};
	REQUIRE(spill.Ok());
	std::vector<std::pair<scene::shape_spill::Place, scene::shape_node::shapenode_data>> shapes;
	auto const add = [&spill, &shapes](int const Seed) {
		auto data{shape(Seed, 5, false)};
		auto const place{spill.Add("", data)};
		shapes.emplace_back(place, std::move(data));
	};
	for (int seed = 0; seed < 10; ++seed)
		add(seed);
	REQUIRE_FALSE(spill.Failed());
	spill.FailWritesForTest();
	auto seed{10};
	while (false == spill.Failed())
		add(seed++);
	// held in the buffer from then on
	add(seed++);
	add(seed);
	spill.Finish();
	for (auto const &[place, data] : shapes) {
		std::string name;
		scene::shape_node::shapenode_data read;
		REQUIRE(spill.Read(place, name, read));
		checkSame(read, data);
	}
}

TEST_CASE("shape spill: the materials of a section in the order its block meets them, each once") {
	// in the order the shapes came: the section's own, then the cells by their index, opaque before translucent
	std::vector<Record> records;
	auto const add = [&records](material_handle const Material, std::uint32_t const Cell, bool const Translucent) {
		Record record;
		record.material = Material;
		record.cell = Cell;
		record.translucent = Translucent;
		records.push_back(record);
	};
	add(5, 3, false);
	add(7, Record::sectionLevel, false);
	add(5, 0, true);
	add(9, 0, false);
	add(5, Record::sectionLevel, false);
	add(2, 3, true);
	add(7, 0, false);
	add(11, 15, true);
	CHECK(scene::shape_spill::MaterialsInBlockOrder(records) == std::vector<material_handle>{7, 5, 9, 2, 11});
	CHECK(scene::shape_spill::MaterialsInBlockOrder({}).empty());
}

TEST_CASE("shape spill: the files of the spills a load left behind are removed, and only those") {
	test::scratch_folder folder{"shape_spill_stale"};
	auto const cache{folder.path("l107.shapes.eu07")};
	auto const own{scene::shape_spill::FileName(cache)};
	CHECK(own.starts_with(cache + "."));
	CHECK(own.ends_with(".spill.tmp"));
	std::vector<std::string> const stale{folder.write("l107.shapes.eu07.1a2b.spill.tmp", "x"), own};
	{
		// the name of the spill of another load is a number of its own
		std::ofstream{own} << "x";
	}
	std::vector const kept{
	    folder.write("l107.shapes.eu07", "x"), folder.write("l107.shapes.eu07.xyz.spill.tmp", "x"), folder.write("l107.shapes.eu07..spill.tmp", "x"),
	    folder.write("other.shapes.eu07.1a.spill.tmp", "x"), folder.write("l107.shapes.eu07.1a.tape.tmp", "x")};
	scene::shape_spill::RemoveStaleFiles(cache);
	for (auto const &file : stale)
		CHECK_FALSE(std::filesystem::exists(file));
	for (auto const &file : kept)
		CHECK(std::filesystem::exists(file));
}

// the terrain of the spill: the terrain shapes of the sections, as the blocks of the cache meet them, given to the height layer
namespace {

// the vertices of the terrain shape Seed of a section: Triangles triangles whose numbers a conversion would change
std::vector<world_vertex> terrainVertices(int const Seed, std::size_t const Triangles) {
	std::vector<world_vertex> vertices;
	for (std::size_t index = 0; index < 3 * Triangles; ++index) {
		auto &vertex{vertices.emplace_back()};
		vertex.position = {std::nextafter(512000.0 + 3.0 * static_cast<double>(index), 1e9) + Seed, 0.1 * static_cast<double>(index) - Seed, -1.0e5 / (static_cast<double>(index) + 7.0)};
		vertex.normal = {0.f, 1.f, -0.f};
		vertex.texture = {static_cast<float>(index) / 3.f, 1e-40f};
	}
	return vertices;
}

// a terrain shape of a section, held
struct HeldShape {
	material_handle material;
	std::vector<world_vertex> vertices;
};

scene::shape_spill::TerrainShapes terrainOf(std::vector<HeldShape> const &Section) {
	scene::shape_spill::TerrainShapes shapes;
	for (auto const &shape : Section)
		shapes.Add(shape.material, shape.vertices);
	return shapes;
}

// the sections, their shapes held: each section of a few shapes, the third with none
std::vector<std::vector<HeldShape>> terrainSections() {
	std::vector<std::vector<HeldShape>> sections(6);
	for (std::size_t section = 0; section < sections.size(); ++section) {
		if (section == 2)
			continue;
		for (int shape = 0; shape < 4; ++shape) {
			auto const seed{static_cast<int>(section) * 10 + shape};
			sections[section].emplace_back(static_cast<material_handle>(30 + seed % 3), terrainVertices(seed, static_cast<std::size_t>(1 + seed % 5)));
		}
	}
	return sections;
}

// the shapes the spill gives back, with copies of their vertices
std::vector<HeldShape> visited(scene::shape_spill::TerrainSpill &Spill) {
	std::vector<HeldShape> shapes;
	REQUIRE(Spill.Visit([&shapes](material_handle const Material, std::span<world_vertex const> const Vertices) {
		shapes.emplace_back(Material, std::vector<world_vertex>(Vertices.begin(), Vertices.end()));
	}));
	return shapes;
}

void checkSameTerrain(std::vector<HeldShape> const &Read, std::vector<std::vector<HeldShape>> const &Sections) {
	std::vector<HeldShape const *> held;
	for (auto const &section : Sections)
		for (auto const &shape : section)
			held.push_back(&shape);
	REQUIRE(Read.size() == held.size());
	for (std::size_t index = 0; index < held.size(); ++index) {
		CHECK(Read[index].material == held[index]->material);
		REQUIRE(Read[index].vertices.size() == held[index]->vertices.size());
		for (std::size_t vertex = 0; vertex < held[index]->vertices.size(); ++vertex) {
			auto const &read{Read[index].vertices[vertex]};
			auto const &written{held[index]->vertices[vertex]};
			CHECK(sameBits(read.position, written.position));
			CHECK((sameBits(read.normal.x, written.normal.x) && sameBits(read.normal.y, written.normal.y) && sameBits(read.normal.z, written.normal.z)));
			CHECK((sameBits(read.texture.x, written.texture.x) && sameBits(read.texture.y, written.texture.y)));
		}
	}
}

} // namespace

TEST_CASE("shape spill: the terrain of the sections comes back in their order, each shape with its material and its vertices bit for bit") {
	test::scratch_folder folder{"shape_spill_terrain"};
	std::filesystem::path const path{folder.path("l107.heights.eu07.3c.spill.tmp")};
	auto const sections{terrainSections()};
	{
		// a buffer smaller than the vertices of a section, so each section goes to the file as it comes
		scene::shape_spill::TerrainSpill spill{path, 1000};
		REQUIRE(spill.Ok());
		// the sections as the file of the cache takes them, which isn't their order
		for (std::size_t const section : {4u, 0u, 5u, 2u, 1u, 3u})
			spill.Add(section, terrainOf(sections[section]));
		spill.Finish();
		CHECK(std::filesystem::exists(path));
		checkSameTerrain(visited(spill), sections);
		// given twice the same
		checkSameTerrain(visited(spill), sections);
	}
	CHECK_FALSE(std::filesystem::exists(path));

	// none
	scene::shape_spill::TerrainSpill empty{folder.path("l053.heights.eu07.4d.spill.tmp")};
	REQUIRE(empty.Ok());
	empty.Finish();
	CHECK(visited(empty).empty());

	// a folder that isn't there: no spill
	scene::shape_spill::TerrainSpill nowhere{folder.path("none/l107.heights.eu07.3c.spill.tmp")};
	CHECK_FALSE(nowhere.Ok());
}

TEST_CASE("shape spill: after a write of the terrain fails, as on a full disk, the sections written before and since come back") {
	test::scratch_folder folder{"shape_spill_terrain_failed"};
	auto const sections{terrainSections()};
	scene::shape_spill::TerrainSpill spill{folder.path("l107.heights.eu07.5e.spill.tmp"), 100};
	REQUIRE(spill.Ok());
	spill.Add(3, terrainOf(sections[3]));
	spill.Add(1, terrainOf(sections[1]));
	spill.FailWritesForTest();
	for (std::size_t const section : {0u, 5u, 2u, 4u})
		spill.Add(section, terrainOf(sections[section]));
	spill.Finish();
	checkSameTerrain(visited(spill), sections);
}

TEST_CASE("shape spill: the height layer made of the terrain of the spill is the one made of the shapes held, byte for byte") {
	// rectangles over a few finest tiles, some the same in other sections with other materials, so that the order of the shapes
	// decides the material on top where they're as high
	auto const rectangle = [](double const X, double const Z, double const Base) {
		auto const vertex = [Base](double const Vx, double const Vz) {
			return world_vertex{{512'000.0 + Vx, Base + 0.001 * Vx - 0.002 * Vz, 512'000.0 + Vz}, {0.f, 1.f, 0.f}, {0.f, 0.f}};
		};
		return std::vector<world_vertex>{vertex(X, Z), vertex(X + 900.0, Z), vertex(X + 900.0, Z + 700.0), vertex(X, Z), vertex(X + 900.0, Z + 700.0), vertex(X, Z + 700.0)};
	};
	std::vector<std::vector<HeldShape>> const sections{
	    {{7, rectangle(100.0, 100.0, 50.0)}, {8, rectangle(1000.0, 100.0, 52.0)}},
	    {{9, rectangle(100.0, 100.0, 50.0)}, {7, rectangle(600.0, 500.0, 49.0)}},
	    {},
	    {{8, rectangle(1500.0, 900.0, 60.0)}, {9, rectangle(1000.0, 100.0, 52.0)}, {7, rectangle(2000.0, 1500.0, 40.0)}}};
	// the materials numbered as they're met, as the region names them
	auto const write = [](std::vector<scene::height_layer::Surface> const &Surfaces, std::vector<material_handle> const &Materials) {
		std::vector<std::string> names;
		std::vector<scene::height_layer::Surface> numbered;
		for (std::size_t index = 0; index < Surfaces.size(); ++index) {
			auto const name{std::format("ground{}", Materials[index])};
			auto const found{std::ranges::find(names, name)};
			numbered.emplace_back(Surfaces[index].vertices, static_cast<std::uint32_t>(found - names.begin()));
			if (found == names.end())
				names.push_back(name);
		}
		std::ostringstream output;
		scene::height_layer::Summary summary;
		REQUIRE(scene::height_layer::Write(output, numbered, {}, names, 11, 22, summary).empty());
		CHECK(summary.tiles[0] >= 3);
		return output.str();
	};
	std::vector<scene::height_layer::Surface> held;
	std::vector<material_handle> heldMaterials;
	for (auto const &section : sections) {
		for (auto const &shape : section) {
			held.emplace_back(shape.vertices, 0u);
			heldMaterials.push_back(shape.material);
		}
	}
	auto const fromHeld{write(held, heldMaterials)};

	test::scratch_folder folder{"shape_spill_terrain_heights"};
	scene::shape_spill::TerrainSpill spill{folder.path("l107.heights.eu07.6f.spill.tmp"), 64};
	REQUIRE(spill.Ok());
	for (std::size_t const section : {3u, 1u, 0u, 2u})
		spill.Add(section, terrainOf(sections[section]));
	spill.Finish();
	std::vector<scene::height_layer::Surface> spilled;
	std::vector<material_handle> spilledMaterials;
	REQUIRE(spill.Visit([&spilled, &spilledMaterials](material_handle const Material, std::span<world_vertex const> const Vertices) {
		spilled.emplace_back(Vertices, 0u);
		spilledMaterials.push_back(Material);
	}));
	CHECK(write(spilled, spilledMaterials) == fromHeld);

	// the order of the shapes matters: the same shapes in another order make another file
	std::ranges::reverse(held);
	std::ranges::reverse(heldMaterials);
	CHECK(write(held, heldMaterials) != fromHeld);
}

// the shapes a shape put back from the spill merges into (basic_cell::insert()): the first of the list going through it, found among
// those near it
namespace {

// a shape of a list of a cell as the brute force keeps it: its key, its centre and the vertices it holds, which weigh the centre as
// shape_node::merge() moves it
struct ListedShape {
	scene::shape_spill::MergeKey key;
	glm::dvec3 center;
	std::size_t vertices;
};

// the first shape of the list the shape may be merged into, going through the list as basic_cell::insert() does
std::optional<std::size_t> firstByLoop(std::vector<ListedShape> const &List, scene::shape_spill::MergeKey const &Key, glm::dvec3 const &Center) {
	for (std::size_t index = 0; index < List.size(); ++index) {
		if (List[index].key == Key && scene::shape_spill::MergeReach(Center, List[index].center))
			return index;
	}
	return std::nullopt;
}

} // namespace

TEST_CASE("shape spill: the shape a shape merges into is found among those near it as the first of its list, as going through the list finds it") {
	std::vector<scene::shape_spill::MergeKey> keys(6);
	keys[1].material = 7;
	keys[2].rangeMax = 90000.0;
	keys[3].lighting.diffuse.x = 0.5f;
	keys[4].terrain = true;
	keys[4].terrainFile = 3;
	// a range of -0, the same as 0
	keys[5].rangeMin = -0.0;
	auto nan{keys[0]};
	nan.rangeMax = std::numeric_limits<double>::quiet_NaN();
	keys.push_back(nan);

	std::mt19937_64 random{20261212}; // NOSONAR: deterministic test data, not security
	auto const uniform = [&random](double const Low, double const High) { return Low + (High - Low) * (static_cast<double>(random() >> 11) / 9007199254740992.0); };
	// centres in a few clusters, on and around the edges of the cubes of 32 m the index sorts them into, far from the zero and beyond
	// its limits, and some that aren't numbers
	auto const center = [&random, &uniform]() -> glm::dvec3 {
		switch (random() % 8) {
		case 0:
			return {32.0 * static_cast<double>(random() % 8) + uniform(-25.5, 25.5), uniform(-3.0, 3.0), 64.0 * static_cast<double>(random() % 4)};
		case 1:
			return {1'234'567.0 + uniform(0.0, 120.0), 250.0 + uniform(0.0, 10.0), -2'345'678.0 + uniform(0.0, 120.0)};
		case 2:
			return {1e15 + uniform(-40.0, 40.0), 0.0, 0.0};
		case 3:
			return {std::numeric_limits<double>::infinity(), 0.0, 0.0};
		default:
			return {uniform(-200.0, 200.0), uniform(-30.0, 30.0), uniform(-200.0, 200.0)};
		}
	};
	std::vector<ListedShape> list;
	scene::shape_spill::MergeCandidates candidates;
	std::size_t merged{0};
	for (int shape = 0; shape < 12000; ++shape) {
		auto const &key{keys[random() % keys.size()]};
		auto const at{center()};
		auto const vertices{static_cast<std::size_t>(3 + 3 * (random() % 4))};
		auto const expected{firstByLoop(list, key, at)};
		auto const found{candidates.First(key, at)};
		REQUIRE(found == expected);
		if (expected.has_value()) {
			// as shape_node::merge() moves the centre
			auto &target{list[*expected]};
			target.center = glm::mix(target.center, at, static_cast<double>(vertices) / static_cast<double>(vertices + target.vertices));
			target.vertices += vertices;
			candidates.Move(*expected, target.center);
			++merged;
		}
		else {
			list.emplace_back(key, at, vertices);
			candidates.Add(key, at);
		}
	}
	// both kinds came often enough to tell
	CHECK(merged > 1000);
	CHECK(list.size() > 1000);
}

TEST_CASE("shape spill: a shape of the section itself merges into the first of its list of the same key, wherever it lies") {
	// the view ranges don't count at the level of the section (basic_section::insert())
	scene::shape_node::shapenode_data shape;
	shape.rangesquared_max = 1e10;
	auto const key{scene::shape_spill::MergeKey::OfSection(shape)};
	shape.rangesquared_min = 400.0;
	shape.rangesquared_max = std::numeric_limits<double>::quiet_NaN();
	CHECK(scene::shape_spill::MergeKey::OfSection(shape) == key);
	auto other{key};
	other.material = 3;
	auto unlit{key};
	unlit.lighting.ambient.y = std::numeric_limits<float>::quiet_NaN();

	scene::shape_spill::MergeCandidates candidates{false};
	CHECK_FALSE(candidates.First(key, {0.0, 0.0, 0.0}).has_value());
	candidates.Add(other, {5.0, 0.0, 0.0});
	candidates.Add(unlit, {0.0, 0.0, 0.0});
	candidates.Add(key, {1e6, 0.0, 0.0});
	candidates.Add(key, {0.0, 0.0, 0.0});
	CHECK(candidates.First(key, {-3000.0, 10.0, 0.0}) == std::optional<std::size_t>{2});
	CHECK(candidates.First(other, {1e9, 0.0, 0.0}) == std::optional<std::size_t>{0});
	// a shape of a lighting that isn't a number merges with none
	CHECK_FALSE(candidates.First(unlit, {0.0, 0.0, 0.0}).has_value());
	candidates.Move(2, {7.0, 7.0, 7.0});
	CHECK(candidates.First(key, {0.0, 0.0, 0.0}) == std::optional<std::size_t>{2});
}
