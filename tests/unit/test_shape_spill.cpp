#include "stdafx.h"
#include "doctest.h"
#include "scratch.h"

#include "scene/shapespill.h"

#include <cmath>
#include <cstring>
#include <filesystem>
#include <limits>
#include <string>
#include <utility>
#include <vector>

// the spill of the first load (world.streaming, scene/shapespill.h): the shapes written to a scratch file as the scenery is read come
// back as they were, every bit of them, from the file or from the buffer a failed write left them in; the materials of a section are
// numbered in the order its block meets them before any shape is read back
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
	auto const path{folder.path("l107.shapes.eu07.1f.spill.tmp")};
	std::vector<std::pair<scene::shape_spill::Place, scene::shape_node::shapenode_data>> shapes;
	{
		// a buffer of a few hundred bytes, so most of the shapes go to the file and the last ones stay in it
		scene::shape_spill::Spill spill{path, 600};
		REQUIRE(spill.Ok());
		for (int seed = 0; seed < 40; ++seed) {
			auto data{shape(seed, static_cast<std::size_t>(seed % 7), seed % 3 == 0)};
			auto const place{spill.Add("shape " + std::to_string(seed), data)};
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
	std::vector<std::string> const kept{
	    folder.write("l107.shapes.eu07", "x"), folder.write("l107.shapes.eu07.xyz.spill.tmp", "x"), folder.write("l107.shapes.eu07..spill.tmp", "x"),
	    folder.write("other.shapes.eu07.1a.spill.tmp", "x"), folder.write("l107.shapes.eu07.1a.tape.tmp", "x")};
	scene::shape_spill::RemoveStaleFiles(cache);
	for (auto const &file : stale)
		CHECK_FALSE(std::filesystem::exists(file));
	for (auto const &file : kept)
		CHECK(std::filesystem::exists(file));
}
