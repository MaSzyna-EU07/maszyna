#include "stdafx.h"

#include "doctest.h"

#include "model/eu07m/eu07m_build.h"
#include "model/eu07m/eu07m_io.h"
#include "model/eu07m/eu07m_pack.h"
#include "model/eu07m/eu07m_store.h"

#include <filesystem>
#include <fstream>
#include <functional>
#include <span>
#include <string>
#include <format>
#include <sstream>

namespace {

// a model of two meshes: a grid of Size x Size vertices, offset by Shift (the part the variants share when they have the same
// shift), and a small quad of its own
eu07m::model variant(int const Size, float const Shift, float const QuadHeight) {
	eu07m::model model;
	auto const node{[&model](std::string_view const Name, std::int32_t const Parent) {
		eu07m::node_record record;
		record.name = model.intern(Name);
		record.parent = Parent;
		model.nodes.push_back(record);
		return static_cast<std::uint32_t>(model.nodes.size() - 1);
	}};
	auto const root{node("root", -1)};
	auto const body{node("body", static_cast<std::int32_t>(root))};
	auto const plate{node("plate", static_cast<std::int32_t>(root))};
	model.nodes[root].subtree_end = 3;
	model.nodes[body].subtree_end = 2;
	model.nodes[plate].subtree_end = 3;
	model.materials.emplace_back();
	auto const add_primitive = [&model](std::uint32_t const Node, std::uint32_t const First, std::uint32_t const Base, std::uint32_t const Vertices, std::uint32_t const Indices) {
		eu07m::primitive_record primitive;
		primitive.first_index = First;
		primitive.index_count = Indices;
		primitive.base_vertex = Base;
		primitive.vertex_count = Vertices;
		primitive.node = Node;
		primitive.flags = static_cast<std::uint32_t>(eu07m::topology::triangles) | eu07m::primitive_flags::indexed | eu07m::primitive_flags::opaque;
		model.meshes.push_back({static_cast<std::uint32_t>(model.primitives.size()), 1, -1, 0});
		model.nodes[Node].mesh = static_cast<std::int32_t>(model.meshes.size() - 1);
		model.primitives.push_back(primitive);
	};
	auto const vertex = [&model](float const X, float const Y, float const Z) {
		model.positions.push_back({X, Y, Z});
		eu07m::attributes attribute;
		attribute.qtangent = eu07m::encode_qtangent({{0.f, 0.f, 1.f}, {1.f, 0.f, 0.f}, 1.f});
		attribute.uv = {X, Y};
		model.vertex_attributes.push_back(attribute);
	};
	for (int y = 0; y < Size; ++y)
		for (int x = 0; x < Size; ++x)
			vertex(static_cast<float>(x) + Shift, static_cast<float>(y), 0.f);
	for (int y = 0; y + 1 < Size; ++y) {
		for (int x = 0; x + 1 < Size; ++x) {
			auto const a{static_cast<std::uint16_t>(y * Size + x)};
			auto const b{static_cast<std::uint16_t>(a + 1)};
			auto const c{static_cast<std::uint16_t>(a + Size)};
			auto const d{static_cast<std::uint16_t>(c + 1)};
			for (auto const index : {a, b, d, a, d, c})
				model.indices16.push_back(index);
		}
	}
	add_primitive(body, 0, 0, static_cast<std::uint32_t>(Size * Size), static_cast<std::uint32_t>(model.indices16.size()));
	auto const base{static_cast<std::uint32_t>(model.positions.size())};
	auto const first{static_cast<std::uint32_t>(model.indices16.size())};
	for (auto const &corner : std::array<std::array<float, 2>, 4>{{{0.f, 0.f}, {1.f, 0.f}, {1.f, 1.f}, {0.f, 1.f}}})
		vertex(corner[0], corner[1], QuadHeight);
	model.indices16.insert(model.indices16.end(), {0, 1, 2, 0, 2, 3});
	add_primitive(plate, first, base, 4, 6);
	eu07m::build_name_index(model);
	eu07m::compute_bounds(model);
	return model;
}

void save(std::filesystem::path const &Path, std::span<std::byte const> Data) {
	std::ofstream file{Path, std::ios::binary};
	file.write(reinterpret_cast<char const *>(Data.data()), static_cast<std::streamsize>(Data.size()));
}



std::string scratch_pack(std::string const &Name, std::function<void(std::filesystem::path const &)> const &Prepare) {
	auto const folder{std::filesystem::path{EU07_UNIT_TESTS_SCRATCH} / Name};
	std::filesystem::remove_all(folder);
	std::filesystem::create_directories(folder);
	save(folder / "a.ng3d", eu07m::write(variant(40, 0.f, 1.f)));
	save(folder / "b.ng3d", eu07m::write(variant(40, 0.f, 2.f)));
	save(folder / "c.ng3d", eu07m::write(variant(40, 5.f, 3.f)));
	Prepare(folder);
	std::ostringstream log;
	auto const result{eu07m::pack_folder(folder, 4096, log)};
	auto text{std::format("ok {} models {} blocks {} references {} before {} after {} log [{}]", result.ok, result.models, result.blocks, result.references, result.bytes_before, result.bytes_after, log.str())};
	std::filesystem::remove_all(folder);
	auto const named{folder.string()};
	auto at{text.find(named)};
	while (at != std::string::npos)
	{
		text.replace(at, named.size(), "<folder>");
		at = text.find(named, at);
	}
	for( auto &c : text ) { if( c == '\\' ) { c = '/'; } }
	return text;
}

} // namespace

TEST_CASE("eu07m pack: pack_folder over a folder with no store, with a good store and with a broken one") {
	CHECK(scratch_pack("pack_fresh", [](std::filesystem::path const &) {}) == "ok true models 3 blocks 1 references 2 before 43097 after 35324 log [<folder>: 3 models, 1 blocks in the store, 2 references; 43097 bytes -> 35324 bytes\n]");
	CHECK(scratch_pack("pack_again", [](std::filesystem::path const &Folder) {
		      std::ostringstream log;
		      REQUIRE(eu07m::pack_folder(Folder, 4096, log).ok);
	      }) == "ok true models 3 blocks 1 references 2 before 35324 after 35324 log [<folder>: 3 models, 1 blocks in the store, 2 references; 35324 bytes -> 35324 bytes\n]");
	CHECK(scratch_pack("pack_broken", [](std::filesystem::path const &Folder) { save(Folder / eu07m::store_file_name, std::as_bytes(std::span{"not a store at all"})); }) == "ok false models 0 blocks 0 references 0 before 0 after 0 log [<folder>/geometry.ng3p: the geometry store isn't one, or is of a later version\n]");
	CHECK(scratch_pack("pack_other", [](std::filesystem::path const &Folder) {
		      auto const other{eu07m::write(variant(30, 2.f, 1.f))};
		      std::filesystem::create_directories(Folder / "sub");
		      save(Folder / "d.ng3d", other);
		      std::ostringstream log;
		      REQUIRE(eu07m::pack_folder(Folder, 4096, log).ok);
		      std::filesystem::remove(Folder / "d.ng3d");
	      }) == "ok true models 3 blocks 1 references 2 before 35324 after 35324 log [<folder>: 3 models, 1 blocks in the store, 2 references; 35324 bytes -> 35324 bytes\n]");
}
