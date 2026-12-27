// characterisation of the segments the tape of a scenario is split into (world_logic_cache::split_tape), made or taken over from the
// cache written before, and of their reading from the cache (read_split), with the reason given for each part which doesn't read

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <format>
#include <fstream>
#include <ios>
#include <span>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "stdafx.h"
#include "doctest.h"
#include "scratch.h"

#include "utilities/parser.h"
#include "utilities/parsertape.h"
#include "world/worldimport.h"
#include "world/worldlogiccache.h"

namespace {

constexpr std::uint64_t engine{0x5678};
constexpr auto noOpening{static_cast<std::size_t>(-1)};

struct Recorded {
	std::string tape;
	std::vector<std::string> files;
	std::vector<std::size_t> includes;
	world_logic_cache::statement_table table;
};

std::string model(int const number, std::string_view const name) {
	return std::format("node {} 0 {} model {} 0 0 none {} endmodel\n", number, name, number * 10, number);
}

// models enough for a file of their own (world_logic_cache::shared_segment_minimum)
std::string models(std::string_view const name) {
	std::string text;
	for (int index = 0; index < 2000; ++index)
		text += model(index, name);
	return text;
}

// the scenario of these lines recorded as its load does, each model a statement
Recorded record(test::scratch_folder const &folder, std::string const &scenario) {
	folder.write("a.scn", scenario);
	Recorded result;
	parser_tape::writer recorder;
	{
		cParser input{"a.scn", cParser::buffer_FILE, folder.path()};
		input.startRecording(recorder);
		for (;;) {
			world_logic_cache::statement item;
			item.offset = recorder.position();
			item.start = recorder.last_state();
			auto token{input.getToken<std::string>()};
			if (token.empty())
				break;
			item.context = result.table.context_index({});
			result.table.statements.push_back(item);
			while (token != "endmodel")
				token = input.getToken<std::string>();
		}
	}
	result.files = recorder.files();
	result.includes = recorder.includes();
	result.tape = recorder.finish();
	return result;
}

struct Split {
	world_logic_cache::statement_table table;
	std::vector<world_logic_cache::segment> segments;
	std::string error;
};

Split split(Recorded const &recorded, world_logic_cache::earlier_cache const *earlier = nullptr, std::vector<std::size_t> const &cuts = {}) {
	Split result{recorded.table, {}, {}};
	result.error = world_logic_cache::split_tape({recorded.tape, recorded.files, recorded.includes}, result.table, result.segments, {}, earlier, cuts);
	return result;
}

// the segments: how many statements each has, shared or of the scenario, made or taken over, and whether it holds an include whole
std::string shown(Split const &result) {
	std::string text;
	for (std::size_t index = 0; index < result.segments.size(); ++index) {
		auto const &part{result.segments[index]};
		auto const count{std::ranges::count(result.table.statements, static_cast<std::uint32_t>(index), &world_logic_cache::statement::segment)};
		text += std::format("{}{}{}{} ", static_cast<long long>(count), part.shared != 0 ? "s" : "", part.taken != 0 ? "t" : "", part.opening != noOpening ? "w" : "");
	}
	return text;
}

void putNumber(std::string &output, std::uint64_t value) {
	while (value >= 0x80) {
		output.push_back(static_cast<char>((value & 0x7F) | 0x80));
		value >>= 7;
	}
	output.push_back(static_cast<char>(value));
}

// the list of the segments as the cache has it: the hash and the size of each, the one of the segment changed being this
std::string listOf(std::vector<world_logic_cache::segment> const &segments, std::size_t const changed = noOpening, std::size_t const size = 0) {
	std::string result;
	putNumber(result, segments.size());
	for (std::size_t index = 0; index < segments.size(); ++index) {
		putNumber(result, segments[index].shared);
		putNumber(result, index == changed ? size : segments[index].tape.size());
	}
	return result;
}

// a scenario of two large includes with a node between them, split and written as a.logic.eu07 of the folder
class WrittenCache {
  public:
	WrittenCache() {
		folder.write("map.inc", models("m"));
		folder.write("other.inc", models("o"));
		recorded = record(folder, model(1, "a") + "include map.inc end\n" + model(2, "b") + "include other.inc end\n");
		made = split(recorded);
		REQUIRE(made.error.empty());
		REQUIRE(shown(made) == "1 2000sw 1 2000sw ");
		write();
	}
	void write() const {
		REQUIRE(world_logic_cache::write_split(cache(), folder.path(), made.segments, recorded.files, engine, world_logic_cache::load_settings{}, made.table).empty());
	}
	std::string cache() const { return folder.path("a.logic.eu07"); }
	std::string read(world_logic_cache::earlier_cache &earlier) const { return world_logic_cache::read_earlier(cache(), folder.path(), engine, earlier); }
	std::string readSplit(Split &back) const { return world_logic_cache::read_split(cache(), folder.path(), engine, {}, back.segments, back.table); }
	// the cache with the block of the tag holding these bytes instead
	void replaceBlock(std::uint32_t const tag, std::string_view const bytes) const {
		world_cache::file_contents contents;
		{
			std::ifstream input{std::filesystem::path{cache()}, std::ios::binary};
			world_cache::reader reader;
			REQUIRE(reader.open(input).empty());
			contents.header = reader.header();
			contents.names = reader.names();
			for (auto const &entry : reader.package()) {
				std::vector<std::byte> data;
				REQUIRE(reader.read_package_block(input, entry, data).empty());
				if (entry.tag == tag) {
					auto const replaced{std::as_bytes(std::span{bytes.data(), bytes.size()})};
					data.assign(replaced.begin(), replaced.end());
				}
				contents.package.emplace_back(entry.tag, std::move(data));
			}
		}
		std::ofstream output{std::filesystem::path{cache()}, std::ios::binary | std::ios::trunc};
		REQUIRE(world_cache::write(output, contents).empty());
	}

	test::scratch_folder folder{"logic_split_characterisation"};
	Recorded recorded;
	Split made;
};

} // namespace

TEST_CASE("logic cache read: the segments, the shared ones left in their files, and the statements") {
	WrittenCache const written;
	Split back;
	CHECK(written.readSplit(back).empty());
	CHECK(back.table == written.made.table);
	REQUIRE(back.segments.size() == written.made.segments.size());
	for (std::size_t index = 0; index < back.segments.size(); ++index) {
		auto const &part{back.segments[index]};
		auto const &made{written.made.segments[index]};
		CHECK(part.shared == made.shared);
		CHECK(part.files == made.files);
		CHECK(part.Size() == made.Size());
		CHECK(part.tape == (made.shared != 0 ? std::string{} : made.tape));
		CHECK(part.stored == (made.shared != 0 ? world_logic_cache::segment_file_name(written.folder.path(), made.shared) : std::string{}));
		CHECK(part.unread == (made.shared != 0 ? made.tape.size() : 0));
	}
}

TEST_CASE("logic cache read: the reason why the cache can't be taken, with the segments and the statements left as they were") {
	WrittenCache const written;
	auto const &segments{written.made.segments};
	Split back;
	back.segments.resize(7);
	back.table.statements.resize(5);
	SUBCASE("made by another build") {
		CHECK_FALSE(world_logic_cache::read_split(written.cache(), written.folder.path(), engine + 1, {}, back.segments, back.table).empty());
	}
	SUBCASE("a file of the scenery changed") {
		written.folder.write("other.inc", model(1, "x"));
		auto const reason{written.readSplit(back)};
		CHECK(reason.starts_with("the file \""));
		CHECK(reason.ends_with("other.inc\" changed"));
	}
	SUBCASE("no list of the segments") {
		written.replaceBlock(world_logic_cache::segments_tag, "");
		CHECK(written.readSplit(back) == "not a split cache");
	}
	SUBCASE("a table which doesn't read") {
		written.replaceBlock(world_logic_cache::statements_tag, "\x7F");
		CHECK(written.readSplit(back) == "the statement table doesn't read");
	}
	SUBCASE("more segments than the list has bytes for") {
		written.replaceBlock(world_logic_cache::segments_tag, "\x09\x01\x02");
		CHECK(written.readSplit(back) == "the list of segments doesn't read");
	}
	SUBCASE("a number of segments which doesn't read") {
		written.replaceBlock(world_logic_cache::segments_tag, "\xFF");
		CHECK(written.readSplit(back) == "the list of segments doesn't read");
	}
	SUBCASE("no files of the segments") {
		written.replaceBlock(world_logic_cache::segment_files_tag, "");
		CHECK(written.readSplit(back) == "no files of the segments");
	}
	SUBCASE("the list cut short") {
		auto const list{listOf(segments)};
		written.replaceBlock(world_logic_cache::segments_tag, std::string_view{list}.substr(0, list.size() - 1));
		CHECK(written.readSplit(back) == "the list of segments doesn't read");
	}
	SUBCASE("a segment of no bytes") {
		written.replaceBlock(world_logic_cache::segments_tag, listOf(segments, 1, 0));
		CHECK(written.readSplit(back) == "the list of segments doesn't read");
	}
	SUBCASE("a shared segment of another size than its file") {
		written.replaceBlock(world_logic_cache::segments_tag, listOf(segments, 1, segments[1].tape.size() + 1));
		CHECK(written.readSplit(back) == std::format("a shared segment \"{}\" differs from its name", world_logic_cache::segment_file_name(written.folder.path(), segments[1].shared)));
	}
	SUBCASE("the file of a shared segment gone") {
		auto const name{world_logic_cache::segment_file_name(written.folder.path(), segments[3].shared)};
		std::filesystem::remove(name);
		CHECK(written.readSplit(back).starts_with(std::format("a shared segment \"{}\": ", name)));
	}
	SUBCASE("a segment of the scenario longer than what the cache holds") {
		written.replaceBlock(world_logic_cache::segments_tag, listOf(segments, 2, segments[2].tape.size() + 1));
		CHECK(written.readSplit(back) == "a segment of the scenario is cut short");
	}
	SUBCASE("a segment of the scenario shorter than its tape: it has no end") {
		written.replaceBlock(world_logic_cache::segments_tag, listOf(segments, 2, segments[2].tape.size() - 1));
		CHECK(written.readSplit(back) == "the tape of a segment doesn't read");
	}
	SUBCASE("something after the last segment of the list") {
		written.replaceBlock(world_logic_cache::segments_tag, listOf(segments) + "\x01");
		CHECK(written.readSplit(back) == "the list of segments doesn't match the tapes");
	}
	SUBCASE("something after the last tape of the scenario") {
		written.replaceBlock(world_logic_cache::tape_tag, segments[0].tape + segments[2].tape + "x");
		CHECK(written.readSplit(back) == "the list of segments doesn't match the tapes");
	}
	SUBCASE("a statement of a segment which isn't there") {
		auto table{written.made.table};
		table.statements.back().segment = 4;
		written.replaceBlock(world_logic_cache::statements_tag, world_logic_cache::encode_statements(table));
		CHECK(written.readSplit(back) == "a statement lies outside the segments");
	}
	SUBCASE("a statement at the end of its segment") {
		auto table{written.made.table};
		table.statements.back().offset = segments[3].tape.size();
		written.replaceBlock(world_logic_cache::statements_tag, world_logic_cache::encode_statements(table));
		CHECK(written.readSplit(back) == "a statement lies outside the segments");
	}
	CHECK(back.segments.size() == 7);
	CHECK(back.table.statements.size() == 5);
}

TEST_CASE("logic cache split: nothing to split is an error") {
	std::vector<world_logic_cache::segment> segments(2);
	world_logic_cache::statement_table table;
	CHECK(world_logic_cache::split_tape({"x", {}, {}}, table, segments) == "no statements");
	CHECK(segments.empty());
	table.statements.resize(1);
	CHECK(world_logic_cache::split_tape({"", {}, {}}, table, segments) == "no statements");
}

TEST_CASE("logic cache split: the runs, made and taken over, and the includes they hold whole") {
	WrittenCache written;
	auto const &folder{written.folder};
	world_logic_cache::earlier_cache earlier;

	SUBCASE("taken over from a cache which names no include: none is whole") {
		REQUIRE(written.read(earlier).empty());
		auto const taken{split(written.recorded, &earlier)};
		CHECK(taken.error.empty());
		CHECK(shown(taken) == "1 2000st 1 2000st ");
		CHECK(taken.table == written.made.table);
		CHECK(taken.segments[1].files == written.made.segments[1].files);
		CHECK(taken.segments[1].tape.empty());
	}
	SUBCASE("taken over from a cache which names the include of one: that one is whole") {
		written.made.segments[1].include = 0x55;
		written.write();
		REQUIRE(written.read(earlier).empty());
		auto const taken{split(written.recorded, &earlier)};
		CHECK(shown(taken) == "1 2000stw 1 2000st ");
		CHECK(taken.segments[1].opening == written.made.segments[1].opening);
		CHECK(taken.segments[3].opening == noOpening);
	}
	SUBCASE("one taken over, the other made") {
		REQUIRE(written.read(earlier).empty());
		earlier.segments.erase(written.made.segments[1].key);
		CHECK(shown(split(written.recorded, &earlier)) == "1 2000sw 1 2000st ");
	}
	SUBCASE("the includes side by side, and one ending the scenario") {
		CHECK(shown(split(record(folder, "include map.inc end\ninclude other.inc end\n"))) == "2000sw 2000sw ");
	}
	SUBCASE("an include cut in two: the cut stands for the end of the include, so the part ahead of it is told to hold it whole") {
		auto const recorded{record(folder, model(1, "a") + "include map.inc end\n" + model(2, "b"))};
		CHECK(shown(split(recorded, nullptr, {1001})) == "1 1000sw 1000s 1 ");
		// a cut where the include ends changes nothing
		CHECK(shown(split(recorded, nullptr, {2001})) == "1 2000sw 1 ");
	}
	SUBCASE("a small include stays with the scenario") {
		folder.write("small.inc", model(9, "s"));
		CHECK(shown(split(record(folder, model(1, "a") + "include small.inc end\n" + model(2, "b")))) == "1 1 1 ");
	}
	SUBCASE("an include which includes the other") {
		folder.write("both.inc", models("b") + "include other.inc end\n" + model(3, "c"));
		CHECK(shown(split(record(folder, "include both.inc end\n" + model(2, "b")))) == "4001sw 1 ");
	}
	SUBCASE("a statement which the include begins and the scenario ends") {
		folder.write("open.inc", models("p") + "node 1 0 p model 0 0 0\n");
		CHECK(shown(split(record(folder, model(1, "a") + "include open.inc end\nnone 1 endmodel\n" + model(2, "b")))) == "1 2001s 1 ");
	}
}
