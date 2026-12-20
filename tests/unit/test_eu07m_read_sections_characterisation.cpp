#include "stdafx.h"

#include "doctest.h"

#include "model/eu07m/eu07m_build.h"
#include "model/eu07m/eu07m_io.h"

#include <cstring>
#include <format>
#include <functional>
#include <string>
#include <vector>

// pins what the reader of an EU07M file makes of the sections: which of them it reads, passes over, refuses, or finds missing

namespace {

eu07m::model small_model() {
	eu07m::model model;
	auto const node = [&model](std::string_view const Name, std::int32_t const Parent, std::uint32_t const End) {
		eu07m::node_record record;
		record.name = model.intern(Name);
		record.parent = Parent;
		record.subtree_end = End;
		model.nodes.push_back(record);
	};
	node("root", -1, 3);
	node("lamp", 0, 2);
	node("door", 0, 3);
	eu07m::build_name_index(model);
	return model;
}

template <typename Type_> Type_ get_at(std::vector<std::byte> const &File, std::size_t const Offset) {
	Type_ value;
	std::memcpy(&value, File.data() + Offset, sizeof(Type_));
	return value;
}

template <typename Type_> void put_at(std::vector<std::byte> &File, std::size_t const Offset, Type_ const &Value) {
	std::memcpy(File.data() + Offset, &Value, sizeof(Type_));
}

std::size_t entry_offset(std::vector<std::byte> const &File, std::uint32_t const Id) {
	auto const header{get_at<eu07m::file_header>(File, 0)};
	for (std::size_t idx = 0; idx < header.section_count; ++idx) {
		auto const offset{header.toc_offset + idx * sizeof(eu07m::section_entry)};
		if (get_at<eu07m::section_entry>(File, offset).id == Id)
			return offset;
	}
	return 0;
}

std::string result_of(std::function<void(std::vector<std::byte> &)> const &Break, eu07m::read_options const &Options) {
	auto file{eu07m::write(small_model(), {false, 9})};
	Break(file);
	eu07m::model model;
	auto const result{eu07m::read(file, model, Options)};
	return std::format("ok {} [{}] nodes {} bytes {}", result.ok, result.error, model.nodes.size(), result.stream_bytes);
}

void change_entry(std::vector<std::byte> &File, std::uint32_t const Id, std::uint32_t const NewId, std::uint32_t const Flags) {
	auto const offset{entry_offset(File, Id)};
	REQUIRE(offset != 0);
	auto entry{get_at<eu07m::section_entry>(File, offset)};
	entry.id = NewId;
	entry.flags = Flags;
	put_at(File, offset, entry);
}

} // namespace

TEST_CASE("eu07m: the reader's treatment of the sections of a file") {
	auto const intact = [](std::vector<std::byte> &) { /* the file is read as it is */ };
	auto const unknown = [](std::vector<std::byte> &File) { change_entry(File, eu07m::section::meshes, eu07m::fourcc("ZZZZ"), 0); };
	auto const unknown_required = [](std::vector<std::byte> &File) { change_entry(File, eu07m::section::meshes, eu07m::fourcc("ZZZZ"), eu07m::section_flags::required); };
	auto const unknown_meshopt = [](std::vector<std::byte> &File) { change_entry(File, eu07m::section::meshes, eu07m::fourcc("ZZZZ"), eu07m::section_flags::meshopt); };
	auto const missing_nodes = [](std::vector<std::byte> &File) { change_entry(File, eu07m::section::nodes, eu07m::fourcc("YYYY"), 0); };
	auto const short_nodes = [](std::vector<std::byte> &File) {
		auto const offset{entry_offset(File, eu07m::section::nodes)};
		auto entry{get_at<eu07m::section_entry>(File, offset)};
		entry.stored_size -= 3;
		entry.size -= 3;
		put_at(File, offset, entry);
	};
	eu07m::read_options keep;
	keep.verify_hash = false;
	eu07m::read_options drop{keep};
	drop.keep_unknown = false;
	eu07m::read_options structure{keep};
	structure.streams = false;
	CHECK(result_of(intact, keep) == "ok true [] nodes 3 bytes 0");
	CHECK(result_of(intact, structure) == "ok true [] nodes 3 bytes 0");
	CHECK(result_of(unknown, keep) == "ok false [the model has no section MESH] nodes 0 bytes 0");
	CHECK(result_of(unknown, drop) == "ok false [the model has no section MESH] nodes 0 bytes 0");
	CHECK(result_of(unknown_required, keep) == "ok false [the model needs section ZZZZ, which this program doesn't know] nodes 0 bytes 0");
	CHECK(result_of(unknown_required, drop) == "ok false [the model needs section ZZZZ, which this program doesn't know] nodes 0 bytes 0");
	CHECK(result_of(unknown_meshopt, keep) == "ok false [the model has no section MESH] nodes 0 bytes 0");
	CHECK(result_of(missing_nodes, keep) == "ok false [the model has no section NODE] nodes 0 bytes 0");
	CHECK(result_of(short_nodes, keep) == "ok false [section NODE holds 3 records of 80 bytes in 237 bytes] nodes 0 bytes 0");
	CHECK(result_of(short_nodes, structure) == "ok false [section NODE holds 3 records of 80 bytes in 237 bytes] nodes 0 bytes 0");
}
