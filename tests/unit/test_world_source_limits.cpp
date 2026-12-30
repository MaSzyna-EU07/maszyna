#include "stdafx.h"
#include "doctest.h"
#include "logcapture.h"
#include "scratch.h"
#include "utilities/parser.h"
#include "utilities/utilities.h"
#include "world/worldsource.h"
#include "world/worldsourcebinary.h"
#include "world/worldsourcelimits.h"
#include "zstd.h"

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <format>
#include <initializer_list>
#include <string>
#include <string_view>
#include <vector>

// broken files of a scenery: each ends with its reason, within the limits of world/worldsourcelimits.h

namespace {

std::size_t words(cParser &parser) {
	std::size_t count{0};
	while (false == parser.getToken<std::string>().empty())
		++count;
	return count;
}

// how many of the lines have each of the texts
std::ptrdiff_t told(std::vector<std::string> const &lines, std::initializer_list<std::string_view> const texts) {
	return std::ranges::count_if(lines, [texts](std::string const &line) { return std::ranges::all_of(texts, [&line](std::string_view const text) { return contains(line, text); }); });
}

} // namespace

TEST_CASE("a file which unpacks to far more than it holds is refused before the memory for it is taken") {
	// 256 MiB of zeros in frames of 1 MiB, as a writer makes them: a few kilobytes
	constexpr std::size_t frame{1u << 20};
	constexpr std::uint64_t frames{256};
	std::string const zeros(frame, '\0');
	std::string packed(ZSTD_compressBound(frame), '\0');
	packed.resize(ZSTD_compress(packed.data(), packed.size(), zeros.data(), zeros.size(), 3));
	world_source_binary::FieldWriter header;
	header.U32(world_source_binary::file_magic);
	header.U32(world_source_binary::region_type);
	header.U32(world_source_binary::version);
	header.U32(0);
	header.U64(frames * frame);
	auto file{header.Bytes()};
	for (std::uint64_t index = 0; index < frames; ++index)
		file += packed;
	CHECK(file.size() < 64 * 1024);
	std::string fields;
	CHECK_FALSE(world_source_binary::Unpack(file, world_source_binary::region_type, fields).empty());
	CHECK(fields.capacity() < frame);
}

TEST_CASE("a file which includes itself, or two one another, end") {
	test::scratch_folder const folder{"limits_include"};
	static_cast<void>(folder.write("a.scm", "one\ninclude a.scm end\ntwo\n"));
	static_cast<void>(folder.write("b.scm", "one\ninclude c.scm end\n"));
	static_cast<void>(folder.write("c.scm", "include b.scm end\ntwo\n"));
	cParser itself{"a.scm", cParser::buffer_FILE, folder.path(), true};
	// the file and those included in it, each read to its end
	CHECK(words(itself) == 2 * (world_source_limits::most_include_depth + 1));
	cParser other{"b.scm", cParser::buffer_FILE, folder.path(), true};
	CHECK(words(other) == world_source_limits::most_include_depth + 1);
}

TEST_CASE("the includes read inside one another past the limit are told of once") {
	test::scratch_folder const folder{"limits_ends"};
	static_cast<void>(folder.write("part.inc", "part\n"));
	constexpr int many{world_source_limits::most_open_directives + 6};
	std::string text{"first\n"};
	for (auto line = 0; line < many; ++line)
		text += "include part.inc\n";
	static_cast<void>(folder.write("open.scm", text));
	test::log_capture const log;
	cParser parser{"open.scm", cParser::buffer_FILE, folder.path(), true};
	CHECK(parser.getToken<std::string>() == "first");
	// the first include alone comes to the reader: the others are its parameters
	CHECK(parser.getToken<std::string>() == "part");
	CHECK(parser.getToken<std::string>().empty());
	CHECK(parser.eof());
	auto const lines{log.lines()};
	CHECK(told(lines, {"from line 2 of the file", "open.scm", "have no end"}) == 1);
	CHECK(told(lines, {"the one in line 2 of the file", "open.scm", "has no end ahead of the next include"}) == 1);
}

TEST_CASE("one include without its end is told of by its line") {
	test::scratch_folder const folder{"limits_one_open"};
	static_cast<void>(folder.write("part.inc", "part\n"));
	static_cast<void>(folder.write("open.scm", "first\ninclude part.inc end\ninclude part.inc a\nsecond\nlast\n"));
	static_cast<void>(folder.write("whole.scm", "include open.scm end\nafter\ninclude part.inc end"));
	test::log_capture const log;
	cParser parser{"whole.scm", cParser::buffer_FILE, folder.path(), true};
	std::vector<std::string> read;
	for (auto word{parser.getToken<std::string>()}; false == word.empty(); word = parser.getToken<std::string>())
		read.emplace_back(word);
	CHECK(read == std::vector<std::string>{"first", "part", "part", "after", "part"});
	auto const lines{log.lines()};
	CHECK(told(lines, {"has no end"}) == 1);
	CHECK(told(lines, {"the one in line 3 of the file", "open.scm"}) == 1);
}

TEST_CASE("an include without its end which an end of something else closes is told of by its line") {
	test::scratch_folder const folder{"limits_other_end"};
	static_cast<void>(folder.write("part.inc", "part\n"));
	static_cast<void>(folder.write("open.scm", "first\ninclude part.inc a\ninclude part.inc end\n1 2 3 end\nlast\ninclude part.inc end\n"));
	test::log_capture const log;
	cParser parser{"open.scm", cParser::buffer_FILE, folder.path(), true};
	CHECK(parser.getToken<std::string>() == "first");
	CHECK(parser.getToken<std::string>() == "part");
	CHECK(parser.getToken<std::string>() == "last");
	CHECK(parser.getToken<std::string>() == "part");
	CHECK(parser.getToken<std::string>().empty());
	auto const lines{log.lines()};
	CHECK(told(lines, {"has no end"}) == 1);
	CHECK(told(lines, {"the one in line 2 of the file", "open.scm"}) == 1);
}

TEST_CASE("an include without its end in the last line takes nothing, and isn't told of") {
	test::scratch_folder const folder{"limits_last_line"};
	static_cast<void>(folder.write("part.inc", "(p1)\n"));
	static_cast<void>(folder.write("open.scm", "first\ninclude part.inc a // the last one\n\n"));
	test::log_capture const log;
	cParser parser{"open.scm", cParser::buffer_FILE, folder.path(), true};
	CHECK(parser.getToken<std::string>() == "first");
	CHECK(parser.getToken<std::string>() == "a");
	CHECK(parser.getToken<std::string>().empty());
	CHECK(log.lines().empty());
}

TEST_CASE("the random sets read inside one another past the limit are told of once") {
	constexpr int many{world_source_limits::most_open_sets + 6};
	std::string text;
	SUBCASE("in a list of names") {
		for (auto line = 0; line < many; ++line)
			text += "[ a\n";
	}
	SUBCASE("as the names of includes") {
		for (auto line = 0; line < many; ++line)
			text += "include [ a\n";
	}
	test::scratch_folder const folder{"limits_sets"};
	static_cast<void>(folder.write("open.scm", text));
	test::log_capture const log;
	cParser parser{"open.scm", cParser::buffer_FILE, folder.path(), true, {}, true};
	static_cast<void>(deserialize_random_set(parser));
	CHECK(parser.getToken<std::string>().empty());
	CHECK(parser.eof());
	CHECK(told(log.lines(), {"Bad random set", "from line 1 of the file", "open.scm"}) == 1);
}

TEST_CASE("sets inside one another within the limit are read whole") {
	std::string text;
	for (auto set = 0; set < world_source_limits::most_open_sets; ++set)
		text += "[ ";
	text += "a ";
	for (auto set = 0; set < world_source_limits::most_open_sets; ++set)
		text += "] ";
	test::log_capture const log;
	cParser parser{text + text + "b"};
	CHECK(deserialize_random_set(parser) == "a");
	CHECK(deserialize_random_set(parser) == "a");
	CHECK(deserialize_random_set(parser) == "b");
	CHECK(log.lines().empty());
}

TEST_CASE("an include among the parameters of another is read as one") {
	test::scratch_folder const folder{"limits_one_end"};
	static_cast<void>(folder.write("part.inc", "(p1)\n"));
	test::log_capture const log;
	cParser parser{"include part.inc a include part.inc b end end include part.inc c end", cParser::buffer_TEXT, folder.path()};
	CHECK(parser.getToken<std::string>() == "a");
	CHECK(parser.getToken<std::string>() == "c");
	CHECK(parser.getToken<std::string>().empty());
	CHECK(told(log.lines(), {"the one in line 1 of the file", "has no end ahead of the next include"}) == 1);
}

TEST_CASE("files included deeper than those of any scenery are read whole") {
	test::scratch_folder const folder{"limits_deep"};
	constexpr int deep{40};
	for (auto level = 0; level < deep; ++level)
		static_cast<void>(folder.write(std::format("t{}.inc", level), std::format("(p1)\ninclude t{}.inc (p1) end\n", level + 1)));
	static_cast<void>(folder.write(std::format("t{}.inc", deep), "(p1)\n"));
	cParser parser{"include t0.inc a end", cParser::buffer_TEXT, folder.path()};
	CHECK(words(parser) == deep + 1);
}

TEST_CASE("a word which each template doubles for the next stays short of its limit") {
	test::scratch_folder const folder{"limits_doubled_word"};
	for (auto level = 0; level < 24; ++level)
		static_cast<void>(folder.write(std::format("t{}.inc", level), std::format("include t{}.inc (p1)(p1) end\n", level + 1)));
	static_cast<void>(folder.write("t24.inc", "(p1)\n"));
	cParser parser{"include t0.inc ab end", cParser::buffer_TEXT, folder.path()};
	auto const word{parser.getToken<std::string>()};
	CHECK(word.size() > world_source_limits::most_word / 4);
	CHECK(word.size() <= world_source_limits::most_word);
}

TEST_CASE("a stored scenario naming a package again and again ends at the limit of its text") {
	test::scratch_folder const folder{"limits_scenario"};
	auto const scenery{folder.path("scenery") + "/"};
	world_source::package package;
	package.file = scenery + "map/a.scm";
	package.stands_for = std::string(4 * world_source_limits::mebibyte, ';');
	package.runs.emplace_back(0, "node -1 0 none model 0 0 0 0 a.t3d none endmodel\n", false, "map/a.scm");
	package.binary = true;
	REQUIRE(world_source::write(scenery + "source/a.eu07", package).empty());
	auto const stored{[&folder, &scenery](std::uint64_t const times) {
		world_source_binary::FieldWriter fields;
		fields.Text("a.scn");
		fields.U64(times);
		for (std::uint64_t part = 0; part < times; ++part) {
			fields.U8(1);
			fields.Text("source/a.eu07");
		}
		static_cast<void>(folder.write("scenery/source/files/a.scn.eu07", world_source_binary::Pack(world_source_binary::scenario_type, {fields.Bytes()})));
		std::string text;
		return world_source::ReadStoredFile(scenery + "source/files/a.scn.eu07", text) ? text.size() : 0;
	}};
	CHECK(stored(2) == 2 * package.stands_for.size());
	CHECK(stored(80) == 0);
}
