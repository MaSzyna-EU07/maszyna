// characterisation of the opening of an include by the parser (cParser::startIncludeFromParser): the terrain files left out of a test
// run without the assets, the include replaced by a tape, the files of a traction folder, and what is kept of an include in a recording
// besides the tokens

#include <format>
#include <string>
#include <vector>

#include "stdafx.h"
#include "doctest.h"
#include "scratch.h"

#include "utilities/Globals.h"
#include "utilities/parser.h"
#include "utilities/parsertape.h"

namespace {

std::string rest(cParser &Parser) {
	std::string joined;
	for (auto token{Parser.getToken<std::string>()}; false == token.empty(); token = Parser.getToken<std::string>()) {
		if (false == joined.empty())
			joined += '|';
		joined += token;
	}
	return joined;
}

struct test_settings {
	bool enabled{Global.test.enabled};
	bool no_assets{Global.test.no_assets};
	bool state{Global.file_binary_terrain_state};
	int skipped{Global.file_binary_terrain_skipped};
	test_settings() = default;
	test_settings(test_settings const &) = delete;
	test_settings &operator=(test_settings const &) = delete;
	~test_settings() {
		Global.test.enabled = enabled;
		Global.test.no_assets = no_assets;
		Global.file_binary_terrain_state = state;
		Global.file_binary_terrain_skipped = skipped;
	}
};

} // namespace

TEST_CASE("parser include: a terrain file is left out of a test run without the assets, with its parameters") {
	test::scratch_folder const folder{"parser_include_noassets"};
	folder.write("map_ter.scm", "terrain");
	folder.write("other.scm", "other (p1)");
	std::string const text{"a include map_ter.scm 1 2 end include other.scm 3 end b"};
	test_settings restored;
	Global.file_binary_terrain_state = false;
	Global.file_binary_terrain_skipped = 0;

	Global.test.enabled = true;
	Global.test.no_assets = true;
	cParser leaving(text, cParser::buffer_TEXT, folder.path());
	CHECK(rest(leaving) == "a|other|3|b");
	CHECK(Global.file_binary_terrain_skipped == 0);

	Global.test.no_assets = false;
	cParser reading(text, cParser::buffer_TEXT, folder.path());
	CHECK(rest(reading) == "a|terrain|other|3|b");

	// the test mode alone leaves nothing out
	Global.test.enabled = false;
	Global.test.no_assets = true;
	cParser game(text, cParser::buffer_TEXT, folder.path());
	CHECK(rest(game) == "a|terrain|other|3|b");
}

TEST_CASE("parser include: the binary terrain wins over the test run without the assets") {
	test::scratch_folder const folder{"parser_include_binary"};
	folder.write("map_ter.scm", "terrain");
	test_settings restored;
	Global.file_binary_terrain_state = true;
	Global.file_binary_terrain_skipped = 0;
	Global.test.enabled = true;
	Global.test.no_assets = true;
	cParser skipping("a include map_ter.scm 1 2 end b", cParser::buffer_TEXT, folder.path());
	CHECK(rest(skipping) == "a|b");
	CHECK(Global.file_binary_terrain_skipped == 1);
}

TEST_CASE("parser include: a tape stands in for the file of an include") {
	test::scratch_folder const folder{"parser_include_tape"};
	folder.write("real.inc", "from the file");
	parser_tape::writer writer;
	writer.begin("tape.inc", {});
	parser_tape::state state;
	state.line = 1;
	state.line_main = 1;
	state.end = 2;
	writer.token("t1", "tape.inc", state);
	state.end = 5;
	writer.token("t2", "tape.inc", state);
	auto const bytes{writer.finish()};
	std::vector<std::string> asked;
	cParser parser("a include tape.inc x y end include real.inc end b", cParser::buffer_TEXT, folder.path());
	parser.tapeIncludes([&asked, &bytes](std::string const &File, std::vector<std::string> const &Parameters) -> std::shared_ptr<parser_tape::reader> {
		asked.push_back(std::format("{}:{}", File, Parameters.size()));
		if (File == "tape.inc")
			return std::make_shared<parser_tape::reader>(bytes);
		return nullptr;
	});
	CHECK(rest(parser) == "a|t1|t2|from|the|file|b");
	CHECK(asked == std::vector<std::string>{"tape.inc:2", "real.inc:0"});
}

TEST_CASE("parser include: the files of a traction folder are left out with the traction, and read with it") {
	test::scratch_folder const folder{"parser_include_traction"};
	folder.write("tr/wire.inc", "wire");
	folder.write("tra/pole.inc", "pole");
	folder.write("trx/other.inc", "other");
	std::string const text{"a include tr/wire.inc end include tra/pole.inc x end include trx/other.inc end b"};
	cParser without(text, cParser::buffer_TEXT, folder.path(), false);
	CHECK(rest(without) == "a|other|b");
	cParser with(text, cParser::buffer_TEXT, folder.path(), true);
	CHECK(rest(with) == "a|wire|pole|other|b");
}
