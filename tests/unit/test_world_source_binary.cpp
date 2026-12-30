#include "stdafx.h"
#include "doctest.h"
#include "world/worldsourcebinary.h"

#include <format>
#include <string>
#include <string_view>
#include <vector>

// the binary form of the files of a package of the source (world/worldsourcebinary.h, docs/world-format-eu07.md, section 13): its
// fields are written byte by byte, little-endian, and packed so that the same fields give the same bytes however they come

namespace {

// text of many lines, of the size given, which packs as the text of a scenery does: neither all the same nor random
std::string sceneryText(std::size_t const size) {
	std::string text;
	std::size_t line{0};
	while (text.size() < size) {
		text += std::format("node 900 0 Wire_{} model {} {} {} none 3 endmodel // {}\n", line, line % 997, (line * 7) % 13, line * 3, line % 5 == 0 ? "a comment" : "");
		++line;
	}
	text.resize(size);
	return text;
}

} // namespace

TEST_CASE("the fields of the binary form are little-endian, whatever the machine") {
	world_source_binary::FieldWriter fields;
	fields.U8(0xAB);
	fields.U32(0x01020304);
	fields.U64(0x0102030405060708);
	fields.F32(1.0f);
	fields.F64(-2.0);
	fields.Text("ab");
	CHECK(fields.Bytes() == std::string_view{"\xAB"
	                                         "\x04\x03\x02\x01"
	                                         "\x08\x07\x06\x05\x04\x03\x02\x01"
	                                         "\x00\x00\x80\x3F"
	                                         "\x00\x00\x00\x00\x00\x00\x00\xC0"
	                                         "\x02\x00\x00\x00\x00\x00\x00\x00"
	                                         "ab",
	                                         1 + 4 + 8 + 4 + 8 + 8 + 2});

	world_source_binary::FieldReader reader{fields.Bytes()};
	CHECK(reader.U8() == 0xAB);
	CHECK(reader.U32() == 0x01020304);
	CHECK(reader.U64() == 0x0102030405060708);
	CHECK(reader.F32() == 1.0f);
	CHECK(reader.F64() == -2.0);
	CHECK(reader.Text() == "ab");
	CHECK(reader.Done());
	// a field past the end reads as zero, and so does every one after it
	CHECK(reader.U32() == 0);
	CHECK(reader.Failed());
	CHECK(reader.Text().empty());

	// a text longer than what is left is broken, not read past the end
	world_source_binary::FieldWriter longer;
	longer.U64(100);
	longer.Bytes() += "short";
	world_source_binary::FieldReader broken{longer.Bytes()};
	CHECK(broken.Text().empty());
	CHECK(broken.Failed());
}

TEST_CASE("a file of the binary form has its header in a fixed layout, and reads back as it was packed") {
	auto const bytes{world_source_binary::Pack(world_source_binary::region_type, {"node 1", " ", "endmodel"})};
	REQUIRE(bytes.size() > world_source_binary::header_size);
	CHECK(bytes.substr(0, 4) == "EU07");
	CHECK(bytes.substr(4, 4) == "ESRG");
	CHECK(bytes.substr(8, 4) == std::string_view{"\x05\x00\x00\x00", 4});
	CHECK(bytes.substr(12, 4) == std::string_view{"\x00\x00\x00\x00", 4});
	CHECK(bytes.substr(16, 8) == std::string_view{"\x0F\x00\x00\x00\x00\x00\x00\x00", 8});
	CHECK(world_source_binary::IsBinary(bytes));
	CHECK_FALSE(world_source_binary::IsBinary("// the source of a map"));
	std::string fields;
	REQUIRE(world_source_binary::Unpack(bytes, world_source_binary::region_type, fields).empty());
	CHECK(fields == "node 1 endmodel");

	auto const empty{world_source_binary::Pack(world_source_binary::package_type, {})};
	CHECK(empty.size() == world_source_binary::header_size);
	CHECK(world_source_binary::Unpack(empty, world_source_binary::package_type, fields).empty());
	CHECK(fields.empty());
}

TEST_CASE("the same fields pack to the same bytes, however they are split and however long") {
	// more than three frames, so that they are packed apart and on threads of their own
	auto const text{sceneryText(3 * 1024 * 1024 + 12345)};
	auto const whole{world_source_binary::Pack(world_source_binary::region_type, {text})};
	CHECK(whole == world_source_binary::Pack(world_source_binary::region_type, {text}));
	std::string_view const view{text};
	auto const split{world_source_binary::Pack(world_source_binary::region_type, {view.substr(0, 17), view.substr(17, 1024 * 1024), std::string_view{}, view.substr(17 + 1024 * 1024)})};
	CHECK(split == whole);
	// packed: the text of a scenery takes a fraction of its size
	CHECK(whole.size() < text.size() / 3);
	std::string fields;
	REQUIRE(world_source_binary::Unpack(whole, world_source_binary::region_type, fields).empty());
	CHECK(fields == text);
}

TEST_CASE("the model of the tracks goes after the fields of a package file or a stored scenario, which read as without it") {
	using namespace world_source_binary;
	std::string const text{sceneryText(5000)};
	std::string const model{"the \0 model", 11};
	std::string fields;
	std::string found{"left from before"};
	std::uint32_t inner{0};
	for (auto const type : {package_type, scenario_type}) {
		auto const bytes{PackWithModel(type, {text}, record_version, model)};
		CHECK(HeaderVersion(bytes, type) == model_version);
		REQUIRE(Unpack(bytes, type, fields, &inner, &found).empty());
		CHECK(fields == text);
		CHECK(inner == record_version);
		CHECK(found == model);
		REQUIRE(Unpack(bytes, type, fields).empty());
		CHECK(fields == text);
		// none: the bytes as they were before there was a model
		auto const plain{PackWithModel(type, {text}, record_version, {})};
		CHECK(plain == Pack(type, {text}, record_version));
		REQUIRE(Unpack(plain, type, fields, &inner, &found).empty());
		CHECK(found.empty());
	}
	// in no other kind of a file, with no newer fields inside, and none longer than the file
	CHECK_FALSE(Unpack(PackWithModel(region_type, {text}, record_version, model), region_type, fields).empty());
	CHECK_FALSE(Unpack(PackWithModel(package_type, {text}, version + 1, model), package_type, fields).empty());
	CHECK_FALSE(Unpack(Pack(package_type, {"short"}, model_version), package_type, fields).empty());
	CHECK_FALSE(Unpack(Pack(package_type, {std::string(12, '\xff')}, model_version), package_type, fields).empty());
}

TEST_CASE("a file of the binary form of another kind, of a newer version or broken isn't read") {
	auto const bytes{world_source_binary::Pack(world_source_binary::region_type, {sceneryText(5000)})};
	std::string fields;
	CHECK(world_source_binary::Unpack(bytes, world_source_binary::package_type, fields) == "a file of another kind");

	auto newer{bytes};
	newer[8] = static_cast<char>(world_source_binary::version + 1);
	CHECK(world_source_binary::Unpack(newer, world_source_binary::region_type, fields).find(std::format("newer than this build reads ({})", world_source_binary::version)) != std::string::npos);

	CHECK_FALSE(world_source_binary::Unpack(bytes.substr(0, bytes.size() - 3), world_source_binary::region_type, fields).empty());
	CHECK_FALSE(world_source_binary::Unpack(bytes.substr(0, 10), world_source_binary::region_type, fields).empty());
	// a byte of the packed fields changed: the checksum of the frame doesn't match
	auto changed{bytes};
	changed[changed.size() / 2] = static_cast<char>(changed[changed.size() / 2] ^ 0x5A);
	CHECK_FALSE(world_source_binary::Unpack(changed, world_source_binary::region_type, fields).empty());
	// a size larger than the frames hold isn't allocated
	auto larger{bytes};
	larger[23] = '\x40';
	CHECK(world_source_binary::Unpack(larger, world_source_binary::region_type, fields) == "its packed fields are broken");
}
