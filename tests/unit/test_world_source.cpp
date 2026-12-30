#include "stdafx.h"
#include "doctest.h"
#include "letgo.h"
#include "scratch.h"
#include "environment/georeference.h"
#include "utilities/Globals.h"
#include "utilities/parser.h"
#include "utilities/parsertape.h"
#include "world/worldsource.h"
#include "world/worldsourcebinary.h"
#include "world/worldsourceprefab.h"
#include "world/worldsourcechecks.h"
#include "world/worldsourcerecord.h"
#include "world/worldsourceeditor.h"
#include "world/worldsourcepatch.h"
#include "world/scenarioindex.h"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <format>
#include <fstream>
#include <iterator>
#include <map>
#include <set>
#include <optional>
#include <ranges>
#include <stack>
#include <string>
#include <string_view>
#include <thread>
#include <utility>
#include <vector>

// the source of the world format (world/worldsource.h): the maps of a scenario recorded on its tape are split into their packages,
// copied from their files, and read in place of their includes they give the reader the same statements with the same
// transformations (docs/world-format-eu07.md, section 13, the source in the syntax of .scn)

namespace {

// the transformations as the scenery loader keeps them: a stack of origins summed up, one of scales multiplied, and the rotation
struct transformations {
	std::stack<glm::dvec3> offset;
	std::stack<glm::vec3> scale;
	glm::vec3 rotation{0.0f};

	world_logic_cache::context context() const {
		world_logic_cache::context result;
		result.has_offset = false == offset.empty();
		if (result.has_offset) {
			result.offset_x = offset.top().x;
			result.offset_y = offset.top().y;
			result.offset_z = offset.top().z;
		}
		result.has_scale = false == scale.empty();
		if (result.has_scale) {
			result.scale_x = scale.top().x;
			result.scale_y = scale.top().y;
			result.scale_z = scale.top().z;
		}
		result.rotation_x = rotation.x;
		result.rotation_y = rotation.y;
		result.rotation_z = rotation.z;
		return result;
	}
};

// what a reader of the scenery made of it: each node with the name and the place it got, with the line of the main file it was read
// at, and the statements of the tape
struct load {
	std::vector<std::string> transcript;
	world_logic_cache::statement_table table;
	// what each statement made of the surroundings, as the loader notes it for the source
	std::vector<world_source::statement_surroundings> surroundings;
};

// what a node with the tokens makes of the surroundings, as the loader notes it: a model with no name is an instance, at its x and z
// moved by the origin; triangles are geometry, at the origin, as the loader has them with the binary terrain
world_source::statement_surroundings surroundings_of(std::vector<std::string> const &Tokens, world_logic_cache::context const &Context) {
	world_source::statement_surroundings result;
	if (Tokens.size() >= 7 && Tokens[2] == "none" && Tokens[3] == "model") {
		result.part = world_source::surroundings_part::instance;
		result.tile = world_source::surroundings_tile(std::stod(Tokens[4]) + Context.offset_x, std::stod(Tokens[6]) + Context.offset_z);
	}
	else if (Tokens.size() >= 4 && Tokens[3] == "triangles") {
		result.part = world_source::surroundings_part::geometry;
		result.tile = Context.has_offset ? world_source::surroundings_tile(Context.offset_x, Context.offset_z) : 0;
	}
	return result;
}

// the folder of the sceneries while it lives, as the game has it: the includes of the terrain files are named from there
class sceneries_in {
public:
	explicit sceneries_in(std::string_view const Folder) { Global.asCurrentSceneryPath = Folder; }
	~sceneries_in() { Global.asCurrentSceneryPath = m_before; }
	sceneries_in(sceneries_in const &) = delete;
	sceneries_in &operator=(sceneries_in const &) = delete;

private:
	std::string m_before{Global.asCurrentSceneryPath};
};

// a statement of the small grammar of the test: a transformation, a terrain directive, or a node read up to its end keyword. Folder:
// that of the scenario, which the terrain files are named in. returns what it made of the surroundings
world_source::statement_surroundings read_statement(cParser &Input, std::string const &Keyword, std::string_view const Folder, transformations &Location, std::vector<std::string> &Transcript) {
	if (Keyword == "terrain") {
		// as the loader takes a text terrain file: the directive read to its end, then a text of the includes of its files put ahead
		// of the next token, a text with no file name
		std::string includes;
		for (auto file{Input.getToken<std::string>()}; false == file.empty() && file != "endterrain"; file = Input.getToken<std::string>())
			includes += std::format("include \"{}{}\" end ", Folder, file);
		Input.injectString(includes);
		return {};
	}
	if (Keyword == "origin") {
		glm::dvec3 offset;
		Input.getTokens(3);
		Input >> offset.x >> offset.y >> offset.z;
		Location.offset.emplace(offset + (Location.offset.empty() ? glm::dvec3{} : Location.offset.top()));
		return {};
	}
	if (Keyword == "endorigin") {
		Location.offset.pop();
		return {};
	}
	if (Keyword == "scale") {
		glm::vec3 factor;
		Input.getTokens(3);
		Input >> factor.x >> factor.y >> factor.z;
		Location.scale.emplace(factor * (Location.scale.empty() ? glm::vec3{1.0f} : Location.scale.top()));
		return {};
	}
	if (Keyword == "endscale") {
		Location.scale.pop();
		return {};
	}
	if (Keyword == "rotate") {
		Input.getTokens(3);
		Input >> Location.rotation.x >> Location.rotation.y >> Location.rotation.z;
		return {};
	}
	auto line{std::format("{} [{}]", Keyword, std::string{Input.headerText(3)})};
	std::vector<std::string> tokens;
	for (auto token{Input.getToken<std::string>()}; false == token.empty(); token = Input.getToken<std::string>()) {
		line += " " + token;
		tokens.push_back(token);
		if (token.starts_with("end"))
			break;
	}
	auto const context{Location.context()};
	Transcript.push_back(std::format("{} | at {} {} {} scaled {} {} {} turned {} | main line {}", line, context.offset_x, context.offset_y, context.offset_z, context.scale_x, context.scale_y,
	                                 context.scale_z, context.rotation_y, Input.LineMain()));
	return Keyword == "node" ? surroundings_of(tokens, context) : world_source::statement_surroundings{};
}

// reads the scenery, recording its tape when one is given and noting its statements as the loader does, the nodes in two regions
// one after the other. Location: the transformations to read with, which a reader of packages asks for at each include
load read_scenery(cParser &Input, parser_tape::writer const *Tape, transformations *Location = nullptr) {
	load result;
	transformations own;
	auto &location{Location != nullptr ? *Location : own};
	auto start{Tape != nullptr ? Tape->position() : 0};
	auto startstate{Tape != nullptr ? Tape->last_state() : parser_tape::state{}};
	std::size_t nodes{0};
	auto const scenario{Input.Name()};
	auto const folder{scenario.substr(0, scenario.find_last_of('/') + 1)};
	auto keyword{Input.getToken<std::string>()};
	while (false == keyword.empty()) {
		auto const context{location.context()};
		auto const before{result.transcript.size()};
		auto const made{read_statement(Input, keyword, folder, location, result.transcript)};
		if (Tape != nullptr) {
			result.surroundings.push_back(made);
			world_logic_cache::statement item;
			item.offset = start;
			item.start = startstate;
			if (result.transcript.size() > before)
				item.region = (nodes++ % 2 == 0) ? 7 : 9;
			item.context = result.table.context_index(context);
			result.table.statements.push_back(item);
			start = Tape->position();
			startstate = Tape->last_state();
		}
		keyword = Input.getToken<std::string>();
	}
	return result;
}

// the transformations of a rotation alone, ahead of an include
world_logic_cache::context turned(float const X, float const Y, float const Z) {
	world_logic_cache::context result;
	result.rotation_x = X;
	result.rotation_y = Y;
	result.rotation_z = Z;
	return result;
}

bool read_file(std::string const &Name, std::string &Bytes) {
	std::ifstream file{Name, std::ios_base::binary};
	if (false == file.is_open())
		return false;
	Bytes.assign(std::istreambuf_iterator<char>{file}, std::istreambuf_iterator<char>{});
	return true;
}

// the scenario of the folder (main.scn) recorded, its tape split into packages (with the surroundings of the statements,
// Surroundings): what the tests of the packages start from. returns: the scenery as it was recorded
load record_and_split(test::scratch_folder const &Folder, world_source::split_result &Result, bool const Surroundings = false, std::string const &Scenario = "main.scn") {
	parser_tape::writer tape;
	load recorded;
	{
		cParser input{Scenario, cParser::buffer_FILE, Folder.path(), true};
		input.startRecording(tape);
		recorded = read_scenery(input, &tape);
	}
	auto const files{tape.files()};
	auto const bytes{tape.finish()};
	std::vector<world_source::statement_surroundings> const none;
	REQUIRE(world_source::split(bytes, files, recorded.table, read_file, Result, Surroundings ? recorded.surroundings : none).empty());
	return recorded;
}

void write_scenery(test::scratch_folder const &Folder) {
	Folder.write("main.scn",
		"// the scenario\n"
		"node 1000 0 Signal_A model 1.5 2.0 -3.25 Textures/Sem.DDS 7 endmodel\n"
		"// ahead of the map\n"
		"include map/a.scm end\n"
		"// between the includes of the map\n"
		"include tpl/pole.inc Pole_1 12.5 endmodel end\n"
		"include map/b.scm end\n"
		"include tpl/empty.inc end\n"
		"node 500 0 none track 0 0 0 Rail none endtrack\n"
		"include tpl/pole.inc Pole_2 20 endmodel end\n"
		"origin 10 0 0\n"
		"include map/c.scm end\n"
		"endorigin\n"
		"include map/d.scm end\n"
		"node 500 0 Last track 0 0 0 Rail none endtrack\n");
	Folder.write("map/a.scm",
		"\xEF\xBB\xBF// the map, with a byte order mark\n"
		"node 900 0 Wire model 1 2 3 none 3 endmodel\n"
		"rotate 0 33.3 0\n"
		"node 900 0 Wire_2 model 1 2 3 none 3 endmodel // after it\n");
	Folder.write("map/b.scm",
		"origin 100.125 0 -50.0000001\n"
		"node 900 0 B1 model 1 2 3 none 3 endmodel\n"
		"endorigin\n");
	Folder.write("map/c.scm", "node 900 0 C1 model 1 2 3 none 3 endmodel\n");
	Folder.write("map/d.scm", "node 900 0 D1 model 1 2 3 none 3 endmodel\nrotate 0 0 0\n");
	Folder.write("tpl/pole.inc",
		"node 300 0 (p1) model (p2) 0 0 Pole.dds 1 (p3)\n"
		"node 300 0 (p1)_top model (p2) 8 0 Pole.dds 1 (p3)\n");
	Folder.write("tpl/empty.inc", "// nothing\n");
}

} // namespace

TEST_CASE("the tape notes the includes for a reader that asks for them, and the others pass them over") {
	parser_tape::writer tape;
	tape.begin("main.scn", {});
	parser_tape::include_entry entry;
	entry.begin = 17;
	entry.end = 42;
	entry.placed = true;
	entry.templated = true;
	entry.parameters = true;
	tape.include("main.scn", "tpl/pole.inc", entry);
	tape.token("node", "tpl/pole.inc", {});
	tape.side_effect(parser_tape::entry_kind::include_end);
	tape.token("next", "main.scn", {});
	auto const bytes{tape.finish()};

	std::vector<std::string> kinds;
	parser_tape::reader showing{bytes, true};
	while (showing.next_kind() != parser_tape::entry_kind::end) {
		if (showing.next_kind() == parser_tape::entry_kind::include) {
			auto const &include{showing.next_include()};
			CHECK(showing.file_name(include.parent) == "main.scn");
			CHECK(showing.file_name(include.file) == "tpl/pole.inc");
			CHECK(include.begin == 17);
			CHECK(include.end == 42);
			CHECK(include.placed);
			CHECK(include.templated);
			CHECK(include.parameters);
			CHECK_FALSE(include.empty);
		}
		kinds.push_back(std::to_string(static_cast<int>(showing.next_kind())));
		showing.pop();
	}
	CHECK_FALSE(showing.broken());
	CHECK(kinds == std::vector<std::string>{"7", "0", "8", "0"});

	parser_tape::reader passing{bytes};
	std::vector<std::string> tokens;
	while (passing.next_kind() != parser_tape::entry_kind::end) {
		CHECK(passing.next_kind() == parser_tape::entry_kind::token);
		tokens.emplace_back(passing.next_text());
		passing.pop();
	}
	CHECK_FALSE(passing.broken());
	CHECK(tokens == std::vector<std::string>{"node", "next"});
}

TEST_CASE("the maps of a scenario go into packages, which read in place of their includes give the same scenery") {
	test::scratch_folder const folder{"world_source"};
	write_scenery(folder);

	parser_tape::writer tape;
	load recorded;
	{
		cParser input{"main.scn", cParser::buffer_FILE, folder.path(), true};
		input.startRecording(tape);
		recorded = read_scenery(input, &tape);
	}
	auto const files{tape.files()};
	auto const bytes{tape.finish()};
	REQUIRE(recorded.transcript.size() == 12);

	world_source::split_result result;
	REQUIRE(world_source::split(bytes, files, recorded.table, read_file, result).empty());
	// the run of a, the template, b and the empty template; c, read inside an origin of the scenario, and d stand alone. the template
	// on its own brings nothing a package would hold
	REQUIRE(result.packages.size() == 3);
	REQUIRE(result.skipped.size() == 1);
	CHECK(result.skipped[0].first == folder.path() + "tpl/pole.inc");
	CHECK(result.skipped[0].second.find("only templates") != std::string::npos);
	// the templates the packages and the scenario keep as directives are read as files, the files of the maps aren't
	CHECK(result.readAsFiles == std::vector<std::string>{folder.path() + "tpl/empty.inc", folder.path() + "tpl/pole.inc"});
	auto const &map{result.packages[0]};
	CHECK(map.file == folder.path() + "map/a.scm");
	CHECK(world_source::folder_name(folder.path(), map.file) == folder.path() + "source/map/a.eu07");
	CHECK(map.stands_for ==
		"include map/a.scm end\n"
		"// between the includes of the map\n"
		"include tpl/pole.inc Pole_1 12.5 endmodel end\n"
		"include map/b.scm end\n"
		"include tpl/empty.inc end");
	CHECK(map.files == std::vector<std::string>{folder.path() + "map/a.scm", folder.path() + "map/b.scm", folder.path() + "tpl/empty.inc", folder.path() + "tpl/pole.inc"});
	CHECK(result.packages[1].file == folder.path() + "map/c.scm");
	CHECK(result.packages[1].origin == std::array{10.0, 0.0, 0.0});
	CHECK_FALSE(map.origin.has_value());
	CHECK(result.packages[2].file == folder.path() + "map/d.scm");

	auto const region7{world_source::region_text(map, 7)};
	auto const region9{world_source::region_text(map, 9)};
	auto const whole{world_source::region_text(map, 0)};
	// copied from the files, the comments ahead of what's copied with it, the byte order mark left out; the template stays one
	CHECK(region9.find("// the map, with a byte order mark\nnode 900 0 Wire model 1 2 3 none 3 endmodel") != std::string::npos);
	CHECK(region7.find("node 900 0 Wire_2 model 1 2 3 none 3 endmodel") != std::string::npos);
	CHECK(region9.find("// between the includes of the map\ninclude tpl/pole.inc Pole_1 12.5 endmodel end") != std::string::npos);
	CHECK(region9.find("(p1)") == std::string::npos);
	CHECK(whole.find("include tpl/empty.inc end") != std::string::npos);
	CHECK(region9.find("\xEF\xBB\xBF") == std::string::npos);
	// the transformations written out, the shortest decimals giving the same numbers; the rotation the map leaves after it
	CHECK(region9.find("origin 100.125 0 -50.0000001\n") != std::string::npos);
	CHECK(whole.rfind("rotate 0 33.2999") > whole.find("include tpl/empty.inc end"));
	// nothing of the scenario itself
	CHECK(region7.find("Signal_A") == std::string::npos);
	CHECK(region9.find("Signal_A") == std::string::npos);

	// the packages written next to their files, and the scenario read with them in place of their includes
	for (auto &package : result.packages) {
		package.source = 0x1234;
		package.stamps = world_logic_cache::stamp_files(package.files);
		REQUIRE(world_source::write(world_source::folder_name(folder.path(), package.file), package).empty());
		world_source::package header;
		REQUIRE(world_source::read_header(world_source::folder_name(folder.path(), package.file), header));
		CHECK(header.files == package.files);
		CHECK(header.stamps == package.stamps);
		CHECK(header.source == 0x1234);
	}
	std::map<std::string, int, std::less<>> substituted;
	cParser input{"main.scn", cParser::buffer_FILE, folder.path(), true};
	input.substituteIncludes([&substituted, &folder](std::string const &File, std::string_view const Text) -> std::optional<include_substitute> {
		auto const packagefolder{world_source::folder_name(folder.path(), File)};
		world_source::package header;
		if (false == world_source::read_header(packagefolder, header) || false == Text.starts_with(header.stands_for))
			return std::nullopt;
		include_substitute substitute;
		if (false == world_source::read(packagefolder, substitute.text).empty())
			return std::nullopt;
		substitute.length = header.stands_for.size();
		++substituted[File];
		return substitute;
	});
	auto const frompackages{read_scenery(input, nullptr)};
	CHECK(frompackages.transcript == recorded.transcript);
	CHECK(substituted == std::map<std::string, int, std::less<>>{{folder.path() + "map/a.scm", 1}, {folder.path() + "map/c.scm", 1}, {folder.path() + "map/d.scm", 1}});
}

TEST_CASE("a map with a comment like the mark of the runs gets no package") {
	test::scratch_folder const folder{"world_source_mark"};
	folder.write("main.scn", "include map/e.scm end\n");
	folder.write("map/e.scm", "//$x 3 a comment which looks like the mark of a run\nnode 900 0 E1 model 1 2 3 none 3 endmodel\n");
	world_source::split_result result;
	record_and_split(folder, result);
	CHECK(result.packages.empty());
	REQUIRE(result.skipped.size() == 1);
	CHECK(result.skipped[0].second.find("//$x") != std::string::npos);
	// with no package, the files of the map stay files
	CHECK(result.readAsFiles == std::vector<std::string>{folder.path() + "map/e.scm"});
}

TEST_CASE("a file of a map is let go of as its include closes, and read again only where it is included again") {
	// the split held the bytes of every file of the map to its end: the terrain of a large map read from its text was held twice
	test::scratch_folder const folder{"world_source_release"};
	folder.write("main.scn", "include map/m.scm end\nnode 500 0 Last track 0 0 0 Rail none endtrack\n");
	folder.write("map/m.scm",
		"include map/t.scm end\n"
		"node 900 0 M1 model 1 2 3 none 3 endmodel\n"
		"include map/t.scm end\n"
		"// after the second include\n"
		"node 900 0 M2 model 1 2 3 none 3 endmodel\n");
	folder.write("map/t.scm", "// t\nnode 900 0 T1 model 1 2 3 none 3 endmodel\n");
	parser_tape::writer tape;
	load recorded;
	{
		cParser input{"main.scn", cParser::buffer_FILE, folder.path(), true};
		input.startRecording(tape);
		recorded = read_scenery(input, &tape);
	}
	REQUIRE(recorded.transcript.size() == 5);
	auto const files{tape.files()};
	auto const bytes{tape.finish()};
	std::map<std::string, int, std::less<>> reads;
	world_source::file_reader const counting{[&reads](std::string const &Name, std::string &Bytes) {
		++reads[Name];
		return read_file(Name, Bytes);
	}};
	world_source::split_result result;
	REQUIRE(world_source::split(bytes, files, recorded.table, counting, result).empty());
	CHECK(reads.size() == 3);
	CHECK(reads[folder.path() + "map/m.scm"] == 1);
	CHECK(reads[folder.path() + "map/t.scm"] == 2);
	REQUIRE(result.packages.size() == 1);
	// the nodes go into regions 7 and 9 by turns: T1, M1, T1, M2
	auto const region7{world_source::region_text(result.packages[0], 7)};
	auto const region9{world_source::region_text(result.packages[0], 9)};
	auto const first{region7.find("// t\nnode 900 0 T1 model 1 2 3 none 3 endmodel")};
	REQUIRE(first != std::string::npos);
	CHECK(region7.find("// t\nnode 900 0 T1 model 1 2 3 none 3 endmodel", first + 1) != std::string::npos);
	CHECK(region9.find("node 900 0 M1 model 1 2 3 none 3 endmodel") != std::string::npos);
	CHECK(region9.find("// after the second include\nnode 900 0 M2 model 1 2 3 none 3 endmodel") != std::string::npos);
	CHECK(region9.find("T1") == std::string::npos);
}

TEST_CASE("the runs of a package read back only whole") {
	std::string text;
	CHECK(world_source::join_regions({"//$x 1\nb\n", "//$x 0\na\n"}, text).empty());
	CHECK(text == "a\nb\n");
	CHECK_FALSE(world_source::join_regions({"//$x 0\na\n", "//$x 2\nc\n"}, text).empty());
	CHECK_FALSE(world_source::join_regions({"//$x 0\na\n", "//$x 0\nb\n"}, text).empty());
	CHECK_FALSE(world_source::join_regions({"//$x 0"}, text).empty());
	CHECK(world_source::folder_name("scenery/", "scenery/td/drogi.scm") == "scenery/source/td/drogi.eu07");
	CHECK(world_source::folder_name("scenery/", "models/drogi.scm").empty());
	CHECK(world_source::folder_name("scenery/", "scenery/../drogi.scm").empty());
	CHECK(world_source::region_file_name(0) == "logic/package.scm");
	CHECK(world_source::region_file_name(0x1A) == "logic/000000000000001a.scm");
}

TEST_CASE("the model instances of the surroundings go into the tiles of their layer, and read back give the same scenery") {
	test::scratch_folder const folder{"world_source_surroundings"};
	folder.write("main.scn",
		"node 1000 0 Signal_A model 1.5 2.0 -3.25 Textures/Sem.DDS 7 endmodel\n"
		"include map/s.scm end\n"
		"node 500 0 Last track 0 0 0 Rail none endtrack\n");
	folder.write("map/s.scm",
		"// a tree\n"
		"node 900 0 none model 10 0 10 tree.t3d 3 endmodel\n"
		"node 900 0 Wire model 1 2 3 none 3 endmodel\n"
		"rotate 0 30 0\n"
		"node 900 0 none model 2000 0 10 tree.t3d 3 endmodel\n"
		"// a template of trees\n"
		"include tpl/tree.inc 3000 endmodel end\n"
		"include tpl/mixed.inc 50 endmodel end\n"
		"include tpl/bush.inc 5000 0 0 end\n"
		"node 300 0 none triangles ground.dds 0 0 0 end\n"
		"origin 100 0 0\n"
		"node 900 0 none model 20 0 10 tree.t3d 3 endmodel\n"
		"endorigin\n");
	folder.write("tpl/tree.inc",
		"node 300 0 none model (p1) 0 0 tree.t3d 1 (p2)\n"
		"rotate 0 45 0\n"
		"node 300 0 none model (p1) 5 0 tree.t3d 1 (p2)\n");
	folder.write("tpl/bush.inc",
		"origin (p1) (p2) (p3)\n"
		"node 300 0 none triangles bush.dds 0 0 0 end\n"
		"node 300 0 none triangles bush.dds 1 0 0 end\n"
		"endorigin\n");
	folder.write("tpl/mixed.inc",
		"node 300 0 none model (p1) 0 0 tree.t3d 1 (p2)\n"
		"node 300 0 Mixed model (p1) 0 0 pole.t3d 1 (p2)\n");

	auto const nearest{world_source::surroundings_tile(10.0, 10.0)};
	auto const distant{world_source::surroundings_tile(2000.0, 10.0)};
	auto const templated{world_source::surroundings_tile(3000.0, 0.0)};
	REQUIRE(nearest != 0);
	CHECK(world_source::surroundings_tile(120.0, 10.0) == nearest);
	CHECK(distant != nearest);
	CHECK(templated != distant);
	CHECK(world_source::surroundings_tile(1.0e7, 0.0) == 0);
	CHECK(world_source::surroundings_file_name(0x1A) == "surroundings/000000000000001a.scm");

	parser_tape::writer tape;
	load recorded;
	{
		cParser input{"main.scn", cParser::buffer_FILE, folder.path(), true};
		input.startRecording(tape);
		recorded = read_scenery(input, &tape);
	}
	auto const files{tape.files()};
	auto const bytes{tape.finish()};
	REQUIRE(recorded.transcript.size() == 13);

	world_source::split_result result;
	REQUIRE(world_source::split(bytes, files, recorded.table, read_file, result, recorded.surroundings).empty());
	REQUIRE(result.packages.size() == 1);
	auto const &map{result.packages[0]};
	auto const nearby{world_source::region_text(map, nearest, true)};
	// the trees with no name, with the comments ahead of them and the transformations they were read with; the second one in the
	// same tile goes into the same file as a run of its own, after the others in the order of the package
	CHECK(nearby.find("// a tree\nnode 900 0 none model 10 0 10 tree.t3d 3 endmodel") != std::string::npos);
	auto const shifted{nearby.find("node 900 0 none model 20 0 10 tree.t3d 3 endmodel\nendorigin")};
	CHECK(shifted != std::string::npos);
	CHECK(nearby.rfind("origin 100 0 0\n", shifted) != std::string::npos);
	auto const away{world_source::region_text(map, distant, true)};
	CHECK(away.find("node 900 0 none model 2000 0 10 tree.t3d 3 endmodel") > away.find("rotate 0 30 0\n"));
	// a template of trees only stays one instance, in the tile of its first tree; one with a node of a name goes with the logic; a
	// template of geometry goes into the surroundings as well, at the origin it is read in, though plain geometry doesn't
	CHECK(world_source::region_text(map, templated, true).find("// a template of trees\ninclude tpl/tree.inc 3000 endmodel end") != std::string::npos);
	CHECK(world_source::region_text(map, world_source::surroundings_tile(5000.0, 0.0), true).find("include tpl/bush.inc 5000 0 0 end") != std::string::npos);
	std::string logic;
	for (auto const &run : map.runs) {
		if (false == run.surroundings)
			logic += run.text;
	}
	CHECK(logic.find("Wire") != std::string::npos);
	CHECK(logic.find("include tpl/mixed.inc 50 endmodel end") != std::string::npos);
	CHECK(logic.find("node 300 0 none triangles ground.dds 0 0 0 end") != std::string::npos);
	CHECK(logic.find("tree.t3d") == std::string::npos);
	CHECK(logic.find("bush") == std::string::npos);
	CHECK(nearby.find("Wire") == std::string::npos);

	// written, the tiles in the folder of the surroundings, and the scenario read with it gives the same scenery
	auto const packagefolder{world_source::folder_name(folder.path(), map.file)};
	REQUIRE(world_source::write(packagefolder, map).empty());
	std::string packagefile;
	REQUIRE(read_file(packagefolder + "/package.eu07", packagefile));
	CHECK(packagefile.find(std::format("region {}\n", world_source::surroundings_file_name(nearest))) != std::string::npos);
	std::string tilefile;
	REQUIRE(read_file(packagefolder + "/" + world_source::surroundings_file_name(nearest), tilefile));
	CHECK(tilefile == nearby);
	cParser input{"main.scn", cParser::buffer_FILE, folder.path(), true};
	auto substituted{0};
	input.substituteIncludes([&substituted, &packagefolder](std::string const &, std::string_view const Text) -> std::optional<include_substitute> {
		world_source::package header;
		if (false == world_source::read_header(packagefolder, header) || false == Text.starts_with(header.stands_for))
			return std::nullopt;
		include_substitute substitute;
		if (false == world_source::read(packagefolder, substitute.text).empty())
			return std::nullopt;
		substitute.length = header.stands_for.size();
		++substituted;
		return substitute;
	});
	auto const frompackage{read_scenery(input, nullptr)};
	CHECK(substituted == 1);
	CHECK(frompackage.transcript == recorded.transcript);
}

TEST_CASE("a package written anew and cut short leaves no package file over its new files") {
	test::scratch_folder const folder{"world_source_rewrite"};
	auto const packagefolder{folder.path() + "source/map/a.eu07"};
	world_source::package package;
	package.file = folder.path() + "map/a.scm";
	package.stands_for = "include map/a.scm end";
	package.runs.emplace_back(0, "node 900 0 A1 model 1 2 3 none 3 endmodel\n");
	REQUIRE(world_source::write(packagefolder, package).empty());
	world_source::package header;
	REQUIRE(world_source::read_header(packagefolder, header));
	// the text the package stands for can't be written now: a folder in its place
	std::filesystem::remove(folder.path("source/map/a.eu07/stands_for.scm"));
	std::filesystem::create_directories(folder.path("source/map/a.eu07/stands_for.scm"));
	CHECK_FALSE(world_source::write(packagefolder, package).empty());
	CHECK_FALSE(std::filesystem::exists(folder.path("source/map/a.eu07/package.eu07")));
	CHECK_FALSE(world_source::read_header(packagefolder, header));
}

TEST_CASE("a package with a folder in place of the text it stands for has no header") {
	test::scratch_folder const folder{"world_source_folder_in_place"};
	auto const packagefolder{folder.path() + "source/map/a.eu07"};
	world_source::package package;
	package.file = folder.path() + "map/a.scm";
	package.stands_for = "include map/a.scm end";
	package.runs.emplace_back(0, "node 900 0 A1 model 1 2 3 none 3 endmodel\n");
	REQUIRE(world_source::write(packagefolder, package).empty());
	std::filesystem::remove(folder.path("source/map/a.eu07/stands_for.scm"));
	std::filesystem::create_directories(folder.path("source/map/a.eu07/stands_for.scm"));
	// a stream opens a folder on Linux but not on Windows: on both the folder is read as no file
	world_source::package header;
	CHECK_FALSE(world_source::read_header(packagefolder, header));
}

TEST_CASE("a package written anew writes only the files whose bytes changed, and removes those of the regions it no longer has") {
	test::scratch_folder const folder{"world_source_changed"};
	auto const packagefolder{folder.path() + "source/map/a.eu07"};
	std::filesystem::path const root{packagefolder};
	world_source::package package;
	package.file = folder.path() + "map/a.scm";
	package.stands_for = "include map/a.scm end";
	package.runs.emplace_back(1, "node 900 0 A1 model 1 2 3 none 3 endmodel\n");
	package.runs.emplace_back(2, "node 900 0 B1 model 1 2 3 none 3 endmodel\n");
	package.runs.emplace_back(3, "node 900 0 C1 model 1 2 3 none 3 endmodel\n");
	world_source::write_counts counts;
	REQUIRE(world_source::write(packagefolder, package, &counts).empty());
	CHECK(counts.written == 4);
	CHECK(counts.kept == 0);
	CHECK(counts.removed == 0);
	auto const one{root / world_source::region_file_name(1)};
	auto const two{root / world_source::region_file_name(2)};
	auto const three{root / world_source::region_file_name(3)};
	// the times of the files put back, so a file written again would be seen by its time whatever the resolution of the clock
	auto const old{std::filesystem::last_write_time(one) - std::chrono::hours{1}};
	for (auto const &path : {one, two, root / "stands_for.scm"})
		std::filesystem::last_write_time(path, old);
	// writes cut short earlier left their files beside them, in the folder of the regions and in the package folder
	folder.write("source/map/a.eu07/logic/stale.scm.tmp", "node");
	folder.write("source/map/a.eu07/package.eu07.tmp", "version");
	folder.write("source/map/a.eu07/stands_for.scm.tmp", "include");

	// an edit changed the region 2 and took everything out of the region 3
	package.runs[1].text = "node 900 0 B1 model 4 5 6 none 3 endmodel\n";
	package.runs.pop_back();
	REQUIRE(world_source::write(packagefolder, package, &counts).empty());
	CHECK(counts.written == 1);
	CHECK(counts.kept == 2);
	CHECK(counts.removed == 4);
	CHECK(std::filesystem::last_write_time(one) == old);
	CHECK(std::filesystem::last_write_time(root / "stands_for.scm") == old);
	CHECK(std::filesystem::last_write_time(two) != old);
	CHECK_FALSE(std::filesystem::exists(three));
	CHECK_FALSE(std::filesystem::exists(root / "logic/stale.scm.tmp"));
	CHECK_FALSE(std::filesystem::exists(root / "package.eu07.tmp"));
	CHECK_FALSE(std::filesystem::exists(root / "stands_for.scm.tmp"));
	// read back: the region kept and the one written anew, in their order
	std::string text;
	REQUIRE(world_source::read(packagefolder, text).empty());
	CHECK(text == "node 900 0 A1 model 1 2 3 none 3 endmodel\nnode 900 0 B1 model 4 5 6 none 3 endmodel\n");
	// nothing of the writes left beside the files
	for (auto const &entry : std::filesystem::recursive_directory_iterator{root})
		CHECK_FALSE(entry.path().extension() == ".tmp");
}

TEST_CASE("a package stands for its includes only with the rotation it was made with ahead of them") {
	// the rotation of the scenario ahead of the include goes into the package: its runs open with the rotations whole, and another
	// rotation ahead of the same include (which the statements of the map would take from it) doesn't add to them
	test::scratch_folder const folder{"world_source_rotation"};
	folder.write("main.scn", "rotate 0 90 0\ninclude map/r.scm end\nnode 500 0 After track 0 0 0 Rail none endtrack\n");
	folder.write("map/r.scm", "node 900 0 R1 model 1 2 3 none 3 endmodel\n");
	world_source::split_result result;
	record_and_split(folder, result);
	REQUIRE(result.packages.size() == 1);
	auto &package{result.packages[0]};
	CHECK(package.rotation == std::array{0.0f, 90.0f, 0.0f});
	world_logic_cache::load_settings const settings{};
	package.stamps = world_logic_cache::stamp_files(package.files);
	package.source = world_logic_cache::source_hash(package.files, package.stamps, settings);
	auto const packagefolder{world_source::folder_name(folder.path(), package.file)};
	REQUIRE(world_source::write(packagefolder, package).empty());
	world_source::package header;
	REQUIRE(world_source::read_header(packagefolder, header));
	CHECK(header.rotation == package.rotation);

	std::string_view const text{"include map/r.scm end\nnode 500 0 After track 0 0 0 Rail none endtrack\n"};
	auto const same{world_source::substitute(folder.path(), package.file, text, turned(0.0f, 90.0f, 0.0f), settings)};
	REQUIRE(same.has_value());
	CHECK(same->length == package.stands_for.size());
	CHECK(same->name == "source/map/r.eu07");
	CHECK(same->text.find("rotate 0 90 0\nnode 900 0 R1 model") != std::string::npos);
	CHECK_FALSE(world_source::substitute(folder.path(), package.file, text, turned(0.0f, 0.0f, 0.0f), settings).has_value());
	CHECK_FALSE(world_source::substitute(folder.path(), package.file, text, turned(0.0f, 90.5f, 0.0f), settings).has_value());
}

TEST_CASE("a package whose first run is of the surroundings keeps the rotation ahead of its includes") {
	test::scratch_folder const folder{"world_source_rotation_surroundings"};
	folder.write("main.scn", "rotate 0 90 0\ninclude map/r.scm end\nnode 500 0 After track 0 0 0 Rail none endtrack\n");
	folder.write("map/r.scm", "node 900 0 none model 10 0 10 tree.t3d 3 endmodel\nnode 900 0 R1 model 1 2 3 none 3 endmodel\n");
	world_source::split_result result;
	auto const recorded{record_and_split(folder, result, true)};
	REQUIRE(result.packages.size() == 1);
	auto &package{result.packages[0]};
	REQUIRE(package.runs.size() >= 2);
	CHECK(package.runs[0].surroundings);
	CHECK(package.runs[0].text.starts_with("rotate 0 90 0\nnode 900 0 none model 10 0 10"));
	CHECK(package.rotation == std::array{0.0f, 90.0f, 0.0f});
	world_logic_cache::load_settings const settings{};
	package.stamps = world_logic_cache::stamp_files(package.files);
	package.source = world_logic_cache::source_hash(package.files, package.stamps, settings);
	REQUIRE(world_source::write(world_source::folder_name(folder.path(), package.file), package).empty());

	// read in place of the include with the rotation ahead of it, the tile first: the same scenery
	cParser input{"main.scn", cParser::buffer_FILE, folder.path(), true};
	auto substituted{0};
	input.substituteIncludes([&substituted, &folder, &settings](std::string const &File, std::string_view const Text) {
		auto found{world_source::substitute(folder.path(), File, Text, turned(0.0f, 90.0f, 0.0f), settings)};
		substituted += found.has_value() ? 1 : 0;
		return found;
	});
	auto const frompackage{read_scenery(input, nullptr)};
	CHECK(substituted == 1);
	CHECK(frompackage.transcript == recorded.transcript);
}

TEST_CASE("the runs of a package are placed in the text of their region files, as eu07-package cat writes it") {
	test::scratch_folder const folder{"world_source_run_places"};
	world_source::package package;
	package.file = "map/a.scm";
	package.stands_for = "include map/a.scm end";
	package.runs.emplace_back(7, "node A\nnode B\n", false, "scenery/map/a.scm");
	package.runs.emplace_back(9, "x\n", false, "scenery/map/b.scm");
	package.runs.emplace_back(7, "y\nz\n", false, "scenery/map/c.scm");
	auto const packagefolder{world_source::folder_name(folder.path(), package.file)};
	REQUIRE(world_source::write(packagefolder, package).empty());
	std::string text;
	std::vector<include_substitute::run_place> places;
	REQUIRE(world_source::read(packagefolder, text, places).empty());
	CHECK(text == "node A\nnode B\nx\ny\nz\n");
	REQUIRE(places.size() == 3);
	CHECK(places[0].line == 1);
	CHECK(places[1].line == 3);
	CHECK(places[2].line == 4);
	CHECK(places[0].file == "scenery/map/a.scm");
	CHECK(places[2].file == "scenery/map/c.scm");
	CHECK(places[0].region == places[2].region);
	CHECK(places[0].region != places[1].region);
	// the line of each run's first statement in the text of its region file, after the line of its mark
	for (std::size_t run = 0; run < places.size(); ++run) {
		std::ifstream file{std::filesystem::path{packagefolder} / places[run].region, std::ios::binary};
		std::string const bytes{std::istreambuf_iterator<char>{file}, std::istreambuf_iterator<char>{}};
		world_source::RegionFile region;
		REQUIRE(world_source::ReadRegionFile(bytes, region).empty());
		auto const regionText{world_source::RegionFileText(region.runs)};
		std::vector<std::string_view> lines;
		for (auto const line : std::views::split(std::string_view{regionText}, '\n'))
			lines.emplace_back(line.begin(), line.end());
		REQUIRE(places[run].regionLine >= 2);
		REQUIRE(places[run].regionLine <= lines.size());
		CHECK(lines[places[run].regionLine - 2].starts_with(std::format("//$x {} ", run)));
		CHECK(lines[places[run].regionLine - 1] == std::string_view{package.runs[run].text}.substr(0, package.runs[run].text.find('\n')));
	}
	CHECK(places[2].regionLine == 5);
}

namespace {

// a package of one file, written next to it and current: what world_source::substitute() is checked against
struct written_package {
	test::scratch_folder folder;
	std::string file;
	std::string packagefolder;
	world_logic_cache::load_settings settings;

	explicit written_package(std::string const &Name) : folder{Name} {
		file = folder.write("map/a.scm", "node 900 0 A1 model 1 2 3 none 3 endmodel\n");
		world_source::package package;
		package.file = file;
		package.stands_for = "include map/a.scm end";
		package.runs.emplace_back(0, "node 900 0 A1 model 1 2 3 none 3 endmodel\n");
		package.files.push_back(file);
		package.stamps = world_logic_cache::stamp_files(package.files);
		package.source = world_logic_cache::source_hash(package.files, package.stamps, settings);
		packagefolder = world_source::folder_name(folder.path(), file);
		REQUIRE(world_source::write(packagefolder, package).empty());
	}
	bool substituted(std::string_view const Text, world_logic_cache::load_settings const &Settings) const {
		return world_source::substitute(folder.path(), file, Text, {}, Settings).has_value();
	}
	// the package file with a line of it put in place of another
	void replace_line(std::string_view const Line, std::string_view const With) const {
		std::string bytes;
		REQUIRE(read_file(packagefolder + "/package.eu07", bytes));
		auto const at{bytes.find(Line)};
		REQUIRE(at != std::string::npos);
		bytes.replace(at, Line.size(), With);
		folder.write("source/map/a.eu07/package.eu07", bytes);
	}
};

} // namespace

TEST_CASE("a package isn't read in place of other includes, out of date, or of another version") {
	written_package const written{"world_source_refusals"};
	std::string_view const text{"include map/a.scm end\nnode 500 0 After track 0 0 0 Rail none endtrack\n"};
	REQUIRE(written.substituted(text, written.settings));
	SUBCASE("the scenario has other includes there") {
		CHECK_FALSE(written.substituted("include map/b.scm end\n", written.settings));
		CHECK_FALSE(written.substituted("include map/a.scm 1 end\n", written.settings));
		CHECK_FALSE(written.substituted("include map/a.scm", written.settings));
	}
	SUBCASE("the settings of the load changed") {
		auto other{written.settings};
		other.load_traction = false == other.load_traction;
		CHECK_FALSE(written.substituted(text, other));
	}
	SUBCASE("a file changed, of the same size, with another time: its bytes decide") {
		auto const time{std::filesystem::last_write_time(written.file)};
		written.folder.write("map/a.scm", "node 900 0 A2 model 1 2 3 none 3 endmodel\n");
		std::filesystem::last_write_time(written.file, time + std::chrono::hours{1});
		CHECK_FALSE(written.substituted(text, written.settings));
	}
	SUBCASE("a file changed in its size") {
		written.folder.write("map/a.scm", "node 900 0 A1 model 1 2 3 none 3 endmodel\nnode 900 0 A2 model 1 2 3 none 3 endmodel\n");
		CHECK_FALSE(written.substituted(text, written.settings));
	}
	SUBCASE("a file only given another time, as an install does, is still current") {
		auto const time{std::filesystem::last_write_time(written.file)};
		std::filesystem::last_write_time(written.file, time + std::chrono::hours{1});
		CHECK(written.substituted(text, written.settings));
	}
	SUBCASE("a package of the version before, which has no rotation") {
		written.replace_line("version 3\n", "version 2\n");
		CHECK_FALSE(written.substituted(text, written.settings));
	}
	SUBCASE("a package file without its rotation") {
		written.replace_line("rotation 0 0 0\n", "");
		CHECK_FALSE(written.substituted(text, written.settings));
	}
	SUBCASE("a stamp of the package file broken") {
		std::string bytes;
		REQUIRE(read_file(written.packagefolder + "/package.eu07", bytes));
		auto const at{bytes.find("stamp ")};
		REQUIRE(at != std::string::npos);
		written.replace_line(std::string_view{bytes}.substr(at, bytes.find('\n', at) - at), "stamp 1a 2b");
		CHECK_FALSE(written.substituted(text, written.settings));
	}
}

TEST_CASE("a stamp line which isn't three hexadecimal numbers apart by one space is left out") {
	test::scratch_folder const folder{"world_source_stamps"};
	folder.write("p.eu07/stands_for.scm", "include a.scm end");
	folder.write("p.eu07/package.eu07",
		"version 3\n"
		"source 0000000000000001\n"
		"rotation 0 0 0\n"
		"file a.scm\n"
		"stamp 1a 2b 3c\n"
		"stamp 1a 2b\n"
		"stamp 1a\n"
		"stamp \n"
		"stamp 1a 2b 3c 4d\n"
		"stamp 1a  2b 3c\n"
		"stamp 1a 2b 3c \n"
		"stamp zz 2b 3c\n"
		"stamp -1 2b 3c\n"
		"stamp 1a 2b 3x\n"
		"stamp 10000000000000000 2b 3c\n"
		"stamp 4 5 ffffffffffffffff\r\n");
	world_source::package header;
	REQUIRE(world_source::read_header(folder.path("p.eu07"), header));
	CHECK(header.stamps == std::vector<world_logic_cache::file_stamp>{{0x1a, 0x2b, 0x3c}, {4, 5, 0xffffffffffffffffu}});
}

namespace {

// whether the package of the file in the folder is read in place of its include, and whether the editor's compile takes it over
std::pair<bool, bool> readAndTaken(test::scratch_folder const &Folder, std::string const &File, std::string const &PackageFolder, world_logic_cache::load_settings const &Settings) {
	return {world_source::substitute(Folder.path(), File, "include map/a.scm end\n", {}, Settings).has_value(), world_source::earlier_package(PackageFolder, Settings).has_value()};
}

} // namespace

TEST_CASE("a package is current with the files of its map of the other line ends, and one stamped by their bytes before still is") {
	// the scenery files of the SVN are svn:eol-style native: a checkout on Linux has "\n" where the one on Windows has "\r\n"
	test::scratch_folder const folder{"world_source_stamp_line_ends"};
	std::string_view const crlf{"node 900 0 A1 model 1 2 3 none 3 endmodel\r\n"};
	std::string_view const lf{"node 900 0 A1 model 1 2 3 none 3 endmodel\n"};
	auto const file{folder.write("map/a.scm", crlf)};
	world_logic_cache::load_settings const settings{};
	world_source::package package;
	package.file = file;
	package.stands_for = "include map/a.scm end";
	package.runs.emplace_back(0, std::string{crlf});
	package.files.push_back(file);
	package.key = 1;
	package.stamps = world_logic_cache::stamp_files(package.files);
	auto const packagefolder{world_source::folder_name(folder.path(), file)};
	std::pair const current{true, true};
	std::pair const outOfDate{false, false};

	SUBCASE("made of the files with \"\\r\\n\", read with them with \"\\n\"") {
		package.source = world_logic_cache::source_hash(package.files, package.stamps, settings);
		REQUIRE(world_source::write(packagefolder, package).empty());
		CHECK(readAndTaken(folder, file, packagefolder, settings) == current);
		folder.write("map/a.scm", lf);
		CHECK(readAndTaken(folder, file, packagefolder, settings) == current);
		folder.write("map/a.scm", "node 900 0 A2 model 1 2 3 none 3 endmodel\n");
		CHECK(readAndTaken(folder, file, packagefolder, settings) == outOfDate);
	}
	SUBCASE("stamped by the bytes of its files, as before: current at their size with another time, not with the other line ends") {
		package.stamps.front().content = world_logic_cache::fnv1a(crlf);
		package.source = world_logic_cache::source_hash(package.files, package.stamps, settings);
		REQUIRE(world_source::write(packagefolder, package).empty());
		std::filesystem::last_write_time(file, std::filesystem::last_write_time(file) + std::chrono::hours{1});
		CHECK(readAndTaken(folder, file, packagefolder, settings) == current);
		folder.write("map/a.scm", lf);
		CHECK(readAndTaken(folder, file, packagefolder, settings) == outOfDate);
	}
}

namespace {

// main.scn of the folder recorded and split with the packages written before in the folder source/ of the folder, those it can take
// over (world_source::earlier_package), as the build of the hash Engine
world_source::split_result split_with_earlier(test::scratch_folder const &Folder, std::uint64_t const Engine = 7) {
	parser_tape::writer tape;
	load recorded;
	{
		cParser input{"main.scn", cParser::buffer_FILE, Folder.path(), true};
		input.startRecording(tape);
		recorded = read_scenery(input, &tape);
	}
	auto const files{tape.files()};
	auto const bytes{tape.finish()};
	world_source::earlier_packages earlier;
	earlier.engine = Engine;
	earlier.includes = tape.includes();
	earlier.read = [&Folder](std::string const &File) { return world_source::EarlierPackages(Folder.path(), File, {}); };
	world_source::split_result result;
	REQUIRE(world_source::split(bytes, files, recorded.table, read_file, result, {}, &earlier).empty());
	return result;
}

// writes the packages the split made into their folders, with Suffix after the name of each; those taken over hold their files already
void write_made(test::scratch_folder const &Folder, world_source::split_result &Result, std::string const &Suffix = {}) {
	for (auto &package : Result.packages) {
		if (package.taken)
			continue;
		package.stamps = world_logic_cache::stamp_files(package.files);
		package.source = world_logic_cache::source_hash(package.files, package.stamps, {});
		auto const packagefolder{world_source::PackageFolder(Folder.path(), package) + Suffix};
		REQUIRE(world_source::write(packagefolder, package).empty());
		REQUIRE(world_source::WriteKey(world_source::KeyFile(Folder.path(), packagefolder), package));
	}
}

// the files in the folder, by their names in it, with their bytes
std::map<std::string, std::string, std::less<>> files_in(std::filesystem::path const &Folder) {
	std::map<std::string, std::string, std::less<>> files;
	for (auto const &entry : std::filesystem::recursive_directory_iterator{Folder}) {
		if (false == entry.is_regular_file())
			continue;
		std::string bytes;
		REQUIRE(read_file(entry.path().string(), bytes));
		files.try_emplace(std::filesystem::relative(entry.path(), Folder).generic_string(), std::move(bytes));
	}
	return files;
}

// whether the packages the split took over and the ones it made are those a split with nothing written before makes: the folder
// of each package holds the very files that one writes
void check_as_made_anew(test::scratch_folder const &Folder, world_source::split_result const &Result) {
	// nothing taken over: the folders it would read are out of its way
	for (auto const &package : Result.packages)
		std::filesystem::rename(world_source::PackageFolder(Folder.path(), package), world_source::PackageFolder(Folder.path(), package) + ".kept");
	auto anew{split_with_earlier(Folder)};
	REQUIRE(anew.packages.size() == Result.packages.size());
	write_made(Folder, anew, ".anew");
	for (auto const &package : Result.packages) {
		auto const folder{world_source::PackageFolder(Folder.path(), package)};
		std::filesystem::rename(folder + ".kept", folder);
		CHECK(files_in(folder) == files_in(folder + ".anew"));
		std::filesystem::remove_all(folder + ".anew");
	}
}

std::vector<bool> taken_of(world_source::split_result const &Result) {
	std::vector<bool> taken;
	for (auto const &package : Result.packages)
		taken.push_back(package.taken);
	return taken;
}

} // namespace

TEST_CASE("a package written before is taken over while its run of statements is as it was, and made again when it isn't") {
	test::scratch_folder const folder{"world_source_earlier"};
	write_scenery(folder);
	auto first{split_with_earlier(folder)};
	REQUIRE(first.packages.size() == 3);
	CHECK(taken_of(first) == std::vector{false, false, false});
	CHECK(first.packages[0].key != 0);
	CHECK(first.packages[1].key != 0);
	CHECK(first.packages[0].key != first.packages[1].key);
	CHECK(first.packages[2].key != 0);
	CHECK(first.packages[1].key != first.packages[2].key);
	write_made(folder, first);

	SUBCASE("nothing changed: all taken over, their headers as written") {
		auto const again{split_with_earlier(folder)};
		REQUIRE(again.packages.size() == 3);
		CHECK(taken_of(again) == std::vector{true, true, true});
		for (std::size_t index = 0; index < 3; ++index) {
			CHECK(again.packages[index].file == first.packages[index].file);
			CHECK(again.packages[index].key == first.packages[index].key);
			CHECK(again.packages[index].files == first.packages[index].files);
			CHECK(again.packages[index].stamps == first.packages[index].stamps);
			CHECK(again.packages[index].stands_for == first.packages[index].stands_for);
		}
		check_as_made_anew(folder, again);
	}
	SUBCASE("a node of one map edited: its package made again, the others taken over") {
		folder.write("map/d.scm", "node 900 0 D1 model 4 5 6 none 3 endmodel\nrotate 0 0 0\n");
		auto edited{split_with_earlier(folder)};
		REQUIRE(edited.packages.size() == 3);
		CHECK(taken_of(edited) == std::vector{true, true, false});
		CHECK(edited.packages[2].key != first.packages[2].key);
		write_made(folder, edited);
		check_as_made_anew(folder, edited);
	}
	SUBCASE("only a comment of a map edited: the tape is the same, but the package is made again of the new bytes") {
		folder.write("map/d.scm", "node 900 0 D1 model 1 2 3 none 3 endmodel\nrotate 0 0 0\n// a comment\n");
		auto edited{split_with_earlier(folder)};
		CHECK(taken_of(edited) == std::vector{true, true, false});
		CHECK(edited.packages[2].key == first.packages[2].key);
		write_made(folder, edited);
		check_as_made_anew(folder, edited);
	}
	SUBCASE("a comment of another length ahead of the includes: all packages taken over at their new places") {
		auto scenario{std::string{"// the scenario, longer now\n"}};
		std::string bytes;
		REQUIRE(read_file(folder.path("main.scn"), bytes));
		folder.write("main.scn", scenario + bytes.substr(bytes.find('\n') + 1));
		auto edited{split_with_earlier(folder)};
		REQUIRE(edited.packages.size() == 3);
		// the directives of the run of a after its first one are read at other places in the scenario, which its key leaves out
		CHECK(taken_of(edited) == std::vector{true, true, true});
		check_as_made_anew(folder, edited);
	}
	SUBCASE("a line added ahead of the includes, as the editor's //$c: all packages taken over at their new lines") {
		std::string bytes;
		REQUIRE(read_file(folder.path("main.scn"), bytes));
		folder.write("main.scn", bytes.insert(bytes.find('\n') + 1, "//$c 1.000 2.000 3.000 0.10000 0.20000\n"));
		auto edited{split_with_earlier(folder)};
		REQUIRE(edited.packages.size() == 3);
		CHECK(taken_of(edited) == std::vector{true, true, true});
		check_as_made_anew(folder, edited);
	}
	SUBCASE("the text a package stands for edited, at the same places: the package is made again") {
		std::string bytes;
		REQUIRE(read_file(folder.path("main.scn"), bytes));
		// a comment between the includes of the run of a, which the tape doesn't have
		auto const at{bytes.find("// between the includes of the map")};
		REQUIRE(at != std::string::npos);
		bytes.replace(at, 34, "// BETWEEN the includes of the map");
		folder.write("main.scn", bytes);
		auto edited{split_with_earlier(folder)};
		CHECK(taken_of(edited) == std::vector{false, true, true});
		write_made(folder, edited);
		check_as_made_anew(folder, edited);
	}
	SUBCASE("a region file of the package gone: the package is made again") {
		auto const regions{world_source::PackageFolder(folder.path(), first.packages[2]) + "/logic"};
		REQUIRE(std::filesystem::remove(std::filesystem::directory_iterator{regions}->path()));
		auto edited{split_with_earlier(folder)};
		CHECK(taken_of(edited) == std::vector{true, true, false});
	}
	SUBCASE("a package of another build isn't taken over") {
		CHECK(taken_of(split_with_earlier(folder, 8)) == std::vector{false, false, false});
	}
}

namespace {

// the packages of the split written into the folder source/ of the folder, current with the files and the settings
void write_current(test::scratch_folder const &Folder, world_source::split_result &Result, world_logic_cache::load_settings const &Settings) {
	for (auto &package : Result.packages) {
		package.stamps = world_logic_cache::stamp_files(package.files);
		package.source = world_logic_cache::source_hash(package.files, package.stamps, Settings);
		REQUIRE(world_source::write(world_source::folder_name(Folder.path(), package.file), package).empty());
	}
}

// the scenario of the folder (main.scn) read with the packages in place of their includes, as the game reads it with world.source
// (with the transformations of the reader at the include), AbsentMaps as world.binary.standalone; the files of the includes the
// packages stood for go to Substituted
load read_with_packages(test::scratch_folder const &Folder, world_logic_cache::load_settings const &Settings, bool const AbsentMaps, std::vector<std::string> &Substituted,
                        std::string const &Scenario = "main.scn") {
	transformations location;
	cParser input{Scenario, cParser::buffer_FILE, Folder.path(), true};
	input.substituteIncludes([&Folder, &Settings, AbsentMaps, &Substituted, &location](std::string const &File, std::string_view const Text) {
		auto result{world_source::substitute(Folder.path(), File, Text, location.context(), Settings, AbsentMaps)};
		if (result.has_value())
			Substituted.push_back(File);
		return result;
	});
	return read_scenery(input, nullptr, &location);
}

void remove_maps(test::scratch_folder const &Folder, std::vector<std::string> const &Names) {
	for (auto const &name : Names)
		REQUIRE(std::filesystem::remove(Folder.path(name)));
}

} // namespace

TEST_CASE("the runs of a package name the files of the map they were read from, and the package file lists them") {
	test::scratch_folder const folder{"world_source_layers"};
	write_scenery(folder);
	world_source::split_result result;
	record_and_split(folder, result);
	REQUIRE(result.packages.size() == 3);
	auto const &map{result.packages[0]};
	// a run holds one file: what the scenario keeps itself (its template between the files, the empty template) and the rotation the
	// map leaves are of no file
	for (auto const &part : map.runs) {
		CHECK((part.layer.empty() || part.layer == folder.path() + "map/a.scm" || part.layer == folder.path() + "map/b.scm"));
		CHECK((part.layer.empty() || part.text.find("tpl/") == std::string::npos));
	}
	CHECK(map.runs.front().layer == folder.path() + "map/a.scm");
	CHECK(map.runs.back().layer.empty());
	CHECK(world_source::region_text(map, 9).starts_with(std::format("//$x 0 {}map/a.scm\n", folder.path())));
	write_current(folder, result, {});
	world_source::package header;
	REQUIRE(world_source::read_header(world_source::folder_name(folder.path(), map.file), header));
	CHECK(header.layers == std::vector<std::string>{folder.path() + "map/a.scm", folder.path() + "map/b.scm"});
	world_source::package whole;
	REQUIRE(world_source::ReadPackage(world_source::folder_name(folder.path(), map.file), whole).empty());
	REQUIRE(whole.runs.size() == map.runs.size());
	for (std::size_t index = 0; index < whole.runs.size(); ++index) {
		CHECK(whole.runs[index].layer == map.runs[index].layer);
		CHECK(whole.runs[index].text == map.runs[index].text);
	}
	// a reader which knows only the number of a run reads the rest of its mark line as nothing
	std::string text;
	CHECK(world_source::join_regions({"//$x 1 map/b.scm\nb\n", "//$x 0 map/a.scm\r\na\n"}, text).empty());
	CHECK(text == "a\nb\n");
}

TEST_CASE("a package none of whose map files is there is their source with world.binary.standalone") {
	test::scratch_folder const folder{"world_source_standalone"};
	write_scenery(folder);
	world_source::split_result result;
	auto const recorded{record_and_split(folder, result)};
	world_logic_cache::load_settings const settings{};
	write_current(folder, result, settings);
	auto const mapfolder{world_source::folder_name(folder.path(), folder.path() + "map/a.scm")};
	remove_maps(folder, {"map/a.scm", "map/b.scm", "map/c.scm", "map/d.scm"});

	SUBCASE("read in place of the files which aren't there, it gives the same scenery") {
		world_source::package header;
		REQUIRE(world_source::read_header(mapfolder, header));
		CHECK(world_source::Standalone(header));
		std::vector<std::string> substituted;
		CHECK(read_with_packages(folder, settings, true, substituted).transcript == recorded.transcript);
		CHECK(substituted == std::vector<std::string>{folder.path() + "map/a.scm", folder.path() + "map/c.scm", folder.path() + "map/d.scm"});
	}
	SUBCASE("without the key it isn't read, as before") {
		std::vector<std::string> substituted;
		read_with_packages(folder, settings, false, substituted);
		CHECK(substituted.empty());
	}
	SUBCASE("made with other settings of the load it isn't read") {
		auto other{settings};
		other.load_traction = false;
		std::vector<std::string> substituted;
		read_with_packages(folder, other, true, substituted);
		CHECK(substituted.empty());
	}
	SUBCASE("with some of the files of its map there it isn't their source") {
		folder.write("map/b.scm", "node 900 0 B9 model 1 2 3 none 3 endmodel\n");
		world_source::package header;
		REQUIRE(world_source::read_header(mapfolder, header));
		CHECK_FALSE(world_source::Standalone(header));
		std::vector<std::string> substituted;
		read_with_packages(folder, settings, true, substituted);
		CHECK(std::ranges::find(substituted, folder.path() + "map/a.scm") == substituted.end());
	}
}

TEST_CASE("the editor's marks of the files of a map go with their files into the package, and the catenary files into its list") {
	test::scratch_folder const folder{"world_source_marks"};
	folder.write("main.scn",
		"include map/a.scm end\n"
		"include map/marks.scm end\n"
		"include map/b.scm end\n"
		"node 500 0 Last track 0 0 0 Rail none endtrack\n");
	folder.write("map/a.scm",
		"//$p 1 2 3 a profile ahead of everything\n"
		"node 900 0 A1 model 1 2 3 none 3 endmodel\n"
		"//$h 4 5 6 an alignment between the nodes\n"
		"rotate 0 15 0\n"
		"node 900 0 A2 model 1 2 3 none 3 endmodel\n"
		"catenary net/a.ctn endcatenary\n"
		"//$k 7 8 a kilometrage the save added at the end\n"
		"//$r 9 a switch\n");
	folder.write("map/marks.scm", "//$w 10 a layer of grade lines only\n//$s 11 a station\n");
	folder.write("map/b.scm", "node 900 0 B1 model 1 2 3 none 3 endmodel\n//$g 12\n");
	world_source::split_result result;
	auto const recorded{record_and_split(folder, result)};
	REQUIRE(result.packages.size() == 1);
	auto const &map{result.packages.front()};
	CHECK(map.catenaries == std::vector<std::string>{"net/a.ctn"});
	// the runs of each file hold its marks, in their order, and no mark of another file
	auto const marks{[](std::string_view const Text) {
		std::vector<std::string> found;
		for (auto at{Text.find("//$")}; at != std::string_view::npos; at = Text.find("//$", at + 1))
			found.emplace_back(Text.substr(at, Text.find('\n', at) - at));
		return found;
	}};
	for (auto const *name : {"map/a.scm", "map/marks.scm", "map/b.scm"}) {
		std::string text;
		REQUIRE(read_file(folder.path(name), text));
		std::string runs;
		for (auto const &part : map.runs) {
			if (part.layer == folder.path() + name)
				runs += part.text;
		}
		CHECK(marks(runs) == marks(text));
	}
	write_current(folder, result, {});
	world_source::package header;
	REQUIRE(world_source::read_header(world_source::folder_name(folder.path(), map.file), header));
	CHECK(header.layers == std::vector<std::string>{folder.path() + "map/a.scm", folder.path() + "map/marks.scm", folder.path() + "map/b.scm"});
	remove_maps(folder, {"map/a.scm", "map/marks.scm", "map/b.scm"});
	std::vector<std::string> substituted;
	auto const packaged{read_with_packages(folder, {}, true, substituted)};
	CHECK(packaged.transcript == recorded.transcript);
	CHECK(substituted.size() == 1);
}

namespace {

// the packages of the split written into the folders of their names (world_source::PackageFolder()), current with the files
void write_named(test::scratch_folder const &Folder, world_source::split_result &Result) {
	for (auto &package : Result.packages) {
		package.stamps = world_logic_cache::stamp_files(package.files);
		package.source = world_logic_cache::source_hash(package.files, package.stamps, {});
		REQUIRE(world_source::write(world_source::PackageFolder(Folder.path(), package), package).empty());
	}
}

} // namespace

TEST_CASE("scenarios which include a map with other directives get packages of their own, those with the same ones share one") {
	// a package was named by the first file of its map alone, so the build of the later scenario wrote over the package of the
	// earlier one, which then stood for its includes no more
	test::scratch_folder const folder{"world_source_names"};
	folder.write("map/m.scm", "node 900 0 M1 model 1 2 3 none 3 endmodel\n");
	folder.write("map/n.scm", "node 900 0 N1 model 4 5 6 none 3 endmodel\n");
	folder.write("tpl/pole.inc", "node 300 0 (p1) model 1 0 0 Pole.dds 1 endmodel\n");
	std::string const last{"node 500 0 Last track 0 0 0 Rail none endtrack\n"};
	folder.write("main.scn", "include map/m.scm end\n" + last);
	folder.write("same.scn", "// another scenario, of the same map\ninclude map/m.scm end\n" + last);
	folder.write("more.scn", "include map/m.scm end\ninclude map/n.scm end\n" + last);
	folder.write("pole.scn", "include map/m.scm end\ninclude tpl/pole.inc Pole_1 end\n" + last);
	std::vector<std::string> const scenarios{"main.scn", "same.scn", "more.scn", "pole.scn"};
	std::map<std::string, load, std::less<>> recorded;
	std::map<std::string, std::string, std::less<>> folders;
	for (auto const &scenario : scenarios) {
		world_source::split_result result;
		recorded[scenario] = record_and_split(folder, result, false, scenario);
		REQUIRE(result.packages.size() == 1);
		folders[scenario] = world_source::PackageFolder(folder.path(), result.packages.front());
		write_named(folder, result);
	}
	CHECK(folders["main.scn"] == folders["same.scn"]);
	CHECK(folders["main.scn"] != folders["more.scn"]);
	CHECK(folders["main.scn"] != folders["pole.scn"]);
	CHECK(folders["more.scn"] != folders["pole.scn"]);
	// the folder named by the file, with eight hexadecimal digits ahead of .eu07
	auto const &named{folders["main.scn"]};
	CHECK(named.size() == (folder.path() + "source/map/m.12345678.eu07").size());
	CHECK(named.starts_with(folder.path() + "source/map/m."));
	CHECK(named.ends_with(".eu07"));
	CHECK(world_source::PackageFolders(folder.path(), folder.path() + "map/m.scm").size() == 3);
	CHECK(world_source::PackageFolders(folder.path(), folder.path() + "map/n.scm").empty());

	// each scenario reads the package of its directives, with the files of the maps and without them
	for (auto const absent : {false, true}) {
		CAPTURE(absent);
		if (absent)
			remove_maps(folder, {"map/m.scm", "map/n.scm"});
		for (auto const &scenario : scenarios) {
			CAPTURE(scenario);
			std::vector<std::string> substituted;
			CHECK(read_with_packages(folder, {}, absent, substituted, scenario).transcript == recorded[scenario].transcript);
			CHECK(substituted == std::vector<std::string>{folder.path() + "map/m.scm"});
		}
	}
}

TEST_CASE("a terrain directive of a map, whose text terrain file the loader includes from a text of its own, leaves the map its package") {
	// the include of the terrain file comes from a text with no file name, which the split couldn't copy: the run of the map got no
	// package ("the file \"\" can't be read", braniewo_szeroki.scn with l204/l204_teren.scm). the directive is copied, and read from
	// the package it brings the include again. a directive of the scenario itself doesn't begin a run
	test::scratch_folder const folder{"world_source_terrain"};
	sceneries_in const sceneries{folder.path()};
	folder.write("main.scn",
		"include map/t.scm end\n"
		"terrain map/lake.txtf endterrain\n"
		"include map/u.scm end\n"
		"node 500 0 Last track 0 0 0 Rail none endtrack\n");
	folder.write("map/t.scm",
		"node 900 0 T1 model 1 2 3 none 3 endmodel\n"
		"terrain map/water.txtf endterrain\n"
		"node 900 0 T2 model 4 5 6 none 3 endmodel\n");
	folder.write("map/water.txtf", "node 900 0 W1 model 7 8 9 none 3 endmodel\n");
	folder.write("map/lake.txtf", "node 900 0 L1 model 7 8 9 none 3 endmodel\n");
	folder.write("map/u.scm", "node 900 0 U1 model 1 2 3 none 3 endmodel\n");
	world_source::split_result result;
	auto const recorded{record_and_split(folder, result)};
	REQUIRE(recorded.transcript.size() == 6);
	CHECK(result.skipped.empty());
	REQUIRE(result.packages.size() == 2);
	auto const &map{result.packages[0]};
	CHECK(map.file == folder.path() + "map/t.scm");
	CHECK(std::ranges::find(map.files, folder.path() + "map/water.txtf") != map.files.end());
	// the text terrain files, of the maps and of the scenario, are read as files
	CHECK(result.readAsFiles == std::vector<std::string>{folder.path() + "map/lake.txtf", folder.path() + "map/water.txtf"});
	std::string text;
	for (auto const &part : map.runs)
		text += part.text;
	CHECK(text.find("terrain map/water.txtf endterrain") != std::string::npos);
	CHECK(text.find("W1") == std::string::npos);
	CHECK(result.packages[1].file == folder.path() + "map/u.scm");
	write_named(folder, result);
	std::vector<std::string> substituted;
	CHECK(read_with_packages(folder, {}, false, substituted).transcript == recorded.transcript);
	CHECK(substituted == std::vector<std::string>{folder.path() + "map/t.scm", folder.path() + "map/u.scm"});
}

TEST_CASE("the //$g line of the scenario places it as it did, that of a map goes into the package, which stands for the map on the planet too") {
	// the place of the scenery on the planet (world.planet) is the //$g line of the scenario file, which stays text (step 3 of
	// docs/world-format-eu07.md, section 10, puts it into the package); a map's own line is kept at the head of the first run of its
	// file, for the export
	test::scratch_folder const folder{"world_source_georeference"};
	folder.write("main.scn", "//$g PUWG1992 552 720\ninclude map/g.scm end\nnode 500 0 Last track 0 0 0 Rail none endtrack\n");
	folder.write("map/g.scm", "//$g PUWG1992 488 320\nnode 900 0 G1 model 1 2 3 none 3 endmodel\n");
	world_source::split_result result;
	auto const recorded{record_and_split(folder, result)};
	REQUIRE(result.packages.size() == 1);
	auto const fromtext{georeference::MainFileGeoreference(folder.path() + "main.scn")};
	REQUIRE(fromtext.grid == world_geometry::SceneryGrid::puwg1992);
	auto const &map{result.packages.front()};
	REQUIRE(false == map.runs.empty());
	CHECK(map.runs.front().layer == folder.path() + "map/g.scm");
	CHECK(map.runs.front().text.find("//$g PUWG1992 488 320\nnode 900 0 G1") != std::string::npos);
	write_named(folder, result);
	remove_maps(folder, {"map/g.scm"});
	std::vector<std::string> substituted;
	CHECK(read_with_packages(folder, {}, true, substituted).transcript == recorded.transcript);
	CHECK(substituted.size() == 1);
	auto const frompackage{georeference::MainFileGeoreference(folder.path() + "main.scn")};
	CHECK(frompackage.grid == fromtext.grid);
	CHECK(frompackage.east == fromtext.east);
	CHECK(frompackage.north == fromtext.north);
	// made on the plane, the package stands for its map on the planet too, which places what it says
	world_logic_cache::load_settings planet;
	planet.planet = true;
	planet.planetPlacement = "a place by the //$g line";
	substituted.clear();
	CHECK(read_with_packages(folder, world_source::MapSettings(), true, substituted).transcript == recorded.transcript);
	CHECK(substituted.size() == 1);
	substituted.clear();
	read_with_packages(folder, planet, true, substituted);
	CHECK(substituted.empty());
	world_source::package whole;
	REQUIRE(world_source::ReadPackage(world_source::PackageFolder(folder.path(), map), whole).empty());
	CHECK(whole.runs.front().text == map.runs.front().text);
}

TEST_CASE("scenarios which include a map with the same directives share its package whatever their line ends") {
	// most scenarios end their lines with "\r\n", some with "\n": a package of each, the same but for the text it stands for, took
	// the space of the map twice
	test::scratch_folder const folder{"world_source_line_ends"};
	folder.write("map/m.scm", "node 900 0 M1 model 1 2 3 none 3 endmodel\n");
	folder.write("map/n.scm", "node 900 0 N1 model 4 5 6 none 3 endmodel\n");
	folder.write("tpl/pole.inc", "node 300 0 (p1) model 1 0 0 Pole.dds 1 endmodel\n");
	// a template of the scenario between the maps, with a comment ahead of it, goes into the package with the text of the scenario
	folder.write("main.scn",
		"// lines of \\n\ninclude map/m.scm end\n// a pole\ninclude tpl/pole.inc\nPole_1 end\ninclude map/n.scm end\nnode 500 0 Last track 0 0 0 Rail none endtrack\n");
	folder.write("crlf.scn",
		"// lines of \\r\\n\r\ninclude map/m.scm end\r\n// a pole\r\ninclude tpl/pole.inc\r\nPole_1 end\r\ninclude map/n.scm end\r\nnode 500 0 Last track 0 0 0 Rail none endtrack\r\n");
	std::map<std::string, load, std::less<>> recorded;
	std::map<std::string, std::string, std::less<>> folders;
	std::map<std::string, std::vector<world_source::run>, std::less<>> runs;
	for (std::string const scenario : {"main.scn", "crlf.scn"}) {
		world_source::split_result result;
		recorded[scenario] = record_and_split(folder, result, false, scenario);
		REQUIRE(result.packages.size() == 1);
		folders[scenario] = world_source::PackageFolder(folder.path(), result.packages.front());
		runs[scenario] = result.packages.front().runs;
		write_named(folder, result);
	}
	CHECK(folders["main.scn"] == folders["crlf.scn"]);
	// the same files of the package for either, so that the one written later writes none of them anew
	REQUIRE(runs["main.scn"].size() == runs["crlf.scn"].size());
	for (std::size_t index = 0; index < runs["main.scn"].size(); ++index)
		CHECK(runs["main.scn"][index].text == runs["crlf.scn"][index].text);
	CHECK(world_source::PackageFolders(folder.path(), folder.path() + "map/m.scm").size() == 1);
	// the scenario written later leaves the text the package stands for as the first one wrote it
	std::string standsfor;
	REQUIRE(read_file(folders["main.scn"] + "/stands_for.scm", standsfor));
	CHECK(standsfor == "include map/m.scm end\n// a pole\ninclude tpl/pole.inc\nPole_1 end\ninclude map/n.scm end");
	remove_maps(folder, {"map/m.scm", "map/n.scm"});
	for (std::string const scenario : {"main.scn", "crlf.scn"}) {
		CAPTURE(scenario);
		std::vector<std::string> substituted;
		CHECK(read_with_packages(folder, {}, true, substituted, scenario).transcript == recorded[scenario].transcript);
		CHECK(substituted == std::vector<std::string>{folder.path() + "map/m.scm"});
	}
}

namespace {

// the scenario of the folder (main.scn) read as the game reads it with other settings of the load than the default ones the packages
// are made with: without the traction (loadtraction no), and with the template tpl/tree.inc rewritten as treegenx.classic rewrites
// the classic trees. from its files, or with the packages in place of their includes, the files of those going to Substituted
load read_with_other_settings(test::scratch_folder const &Folder, bool const Packages, std::vector<std::string> &Substituted) {
	cParser input{"main.scn", cParser::buffer_FILE, Folder.path(), false};
	input.rewriteIncludes([](std::string_view const File, std::vector<std::string> const &Parameters) -> std::optional<std::string> {
		if (File != "tpl/tree.inc" || Parameters.empty())
			return std::nullopt;
		return std::format("node 300 0 {}_treegenx model 2 0 0 TreeGenX.dds 1 endmodel\n", Parameters.front());
	});
	if (Packages) {
		input.substituteIncludes([&Folder, &Substituted](std::string const &File, std::string_view const Text) {
			auto result{world_source::substitute(Folder.path(), File, Text, {}, world_source::MapSettings(), true)};
			if (result.has_value())
				Substituted.push_back(File);
			return result;
		});
	}
	return read_scenery(input, nullptr);
}

} // namespace

TEST_CASE("a package made with the default settings of the load is read as its files are with other settings") {
	// with the map files gone (stage E3) a package refused for the settings of the load left the scenery without its map. the
	// settings which change what the parser makes of the map change it in the templates, whose directives the package keeps
	test::scratch_folder const folder{"world_source_settings"};
	folder.write("main.scn", "include map/m.scm end\nnode 500 0 Last track 0 0 0 Rail none endtrack\n");
	folder.write("map/m.scm",
		"node 900 0 M1 model 1 2 3 none 3 endmodel\n"
		"include tr/pole.inc Pole_1 end\n"
		"include tpl/tree.inc Tree_1 end\n"
		"node 900 0 M2 model 4 5 6 none 3 endmodel\n");
	folder.write("tr/pole.inc", "node 300 0 (p1) model 1 0 0 Pole.dds 1 endmodel\n");
	folder.write("tpl/tree.inc", "node 300 0 (p1) model 2 0 0 Tree.dds 1 endmodel\n");
	world_source::split_result result;
	auto const recorded{record_and_split(folder, result)};
	REQUIRE(result.packages.size() == 1);
	write_named(folder, result);
	std::vector<std::string> substituted;
	auto const fromfiles{read_with_other_settings(folder, false, substituted)};
	// the parser gives the names in lowercase
	auto const holds{[](load const &Read, std::string_view const Name) {
		return std::ranges::any_of(Read.transcript, [Name](std::string_view const Line) { return Line.find(Name) != std::string_view::npos; });
	}};
	REQUIRE(holds(recorded, "pole_1"));
	CHECK_FALSE(holds(fromfiles, "pole_1"));
	CHECK(holds(fromfiles, "tree_1_treegenx"));
	remove_maps(folder, {"map/m.scm"});
	CHECK(read_with_other_settings(folder, true, substituted).transcript == fromfiles.transcript);
	CHECK(substituted == std::vector<std::string>{folder.path() + "map/m.scm"});
}

TEST_CASE("a map read inside an origin or a scale block of the scenario gets a package, which stands for it only with the same ones ahead") {
	// such a run got no package ("the run of includes is read inside an origin or a scale of the scenario": linia61 and l61+l144 in
	// pctga, origin 0 0 0 and origin 24000 0 48000), so its files had to stay. its runs are written relative to the origin and the scale
	// ahead of it, as the loader adds an origin to the one ahead and multiplies a scale by the one ahead, so read in place of the
	// includes where the scenario has them they give the numbers of the files to the bit
	test::scratch_folder const folder{"world_source_moved"};
	folder.write("main.scn",
		"include map/root.scm end\n"
		"origin 24000.1 0.25 -48000.3\n"
		"// a station of its own place\n"
		"include map/w.scm end\n"
		"include map/x.scm end\n"
		"endorigin\n"
		"scale 2 0.5 3\n"
		"origin 0 257.32 -40000\n"
		"include map/w.scm end\n"
		"endorigin\n"
		"endscale\n"
		"node 500 0 Last track 0 0 0 Rail none endtrack\n");
	folder.write("map/root.scm", "node 900 0 R1 model 1 2 3 none 3 endmodel\n");
	folder.write("map/w.scm",
		"node 900 0 W1 model 1 2 3 none 3 endmodel\n"
		"origin 0.1 0.2 0.3\n"
		"node 900 0 W2 model 1 2 3 none 3 endmodel\n"
		"origin 1e-9 -0.7 7.7\n"
		"node 900 0 W3 model 1 2 3 none 3 endmodel\n"
		"endorigin\n"
		"endorigin\n"
		"scale 1.1 1 0.3\n"
		"node 900 0 W4 model 1 2 3 none 3 endmodel\n"
		"endscale\n"
		"rotate 0 45 0\n");
	folder.write("map/x.scm", "node 900 0 X1 model 4 5 6 none 3 endmodel\n");
	world_source::split_result result;
	auto const recorded{record_and_split(folder, result)};
	REQUIRE(result.skipped.empty());
	REQUIRE(result.packages.size() == 3);
	auto const &root{result.packages[0]};
	auto const &origin{result.packages[1]};
	auto const &scaled{result.packages[2]};
	CHECK_FALSE(root.origin.has_value());
	CHECK_FALSE(root.scale.has_value());
	CHECK(origin.origin == std::array{24000.1, 0.25, -48000.3});
	CHECK_FALSE(origin.scale.has_value());
	CHECK(scaled.origin == std::array{0.0, 257.32, -40000.0});
	CHECK(scaled.scale == std::array{2.0f, 0.5f, 3.0f});
	// a statement at the origin of the scenario has no origin of its own in the package
	CHECK(world_source::region_text(origin, 9).find("origin 24000") == std::string::npos);
	write_named(folder, result);
	world_source::package header;
	REQUIRE(world_source::read_header(world_source::PackageFolder(folder.path(), scaled), header));
	CHECK(header.origin == scaled.origin);
	CHECK(header.scale == scaled.scale);
	std::string bytes;
	REQUIRE(read_file(world_source::PackageFolder(folder.path(), scaled) + "/package.eu07", bytes));
	CHECK(bytes.find("version 4\n") != std::string::npos);
	CHECK(bytes.find("origin 0 257.32 -40000\nscale 2 0.5 3\n") != std::string::npos);
	// a package made at the root is written as before
	REQUIRE(read_file(world_source::PackageFolder(folder.path(), root) + "/package.eu07", bytes));
	CHECK(bytes.find("version 3\n") != std::string::npos);
	CHECK(bytes.find("\norigin ") == std::string::npos);

	// read with the files of the maps and without them: the same scenery, to the bit
	for (auto const absent : {false, true}) {
		CAPTURE(absent);
		if (absent)
			remove_maps(folder, {"map/root.scm", "map/w.scm", "map/x.scm"});
		std::vector<std::string> substituted;
		CHECK(read_with_packages(folder, {}, absent, substituted).transcript == recorded.transcript);
		CHECK(substituted == std::vector<std::string>{folder.path() + "map/root.scm", folder.path() + "map/w.scm", folder.path() + "map/w.scm"});
	}

	// not where the scenario has another origin or scale ahead, or none
	std::string_view const text{"include map/w.scm end\ninclude map/x.scm end\nendorigin\n"};
	auto ahead{turned(0.0f, 0.0f, 0.0f)};
	CHECK_FALSE(world_source::substitute(folder.path(), origin.file, text, ahead, {}, true).has_value());
	ahead.has_offset = true;
	ahead.offset_x = 24000.1;
	ahead.offset_y = 0.25;
	ahead.offset_z = -48000.3;
	CHECK(world_source::substitute(folder.path(), origin.file, text, ahead, {}, true).has_value());
	ahead.offset_z = std::nextafter(ahead.offset_z, 0.0);
	CHECK_FALSE(world_source::substitute(folder.path(), origin.file, text, ahead, {}, true).has_value());
	ahead.offset_z = -48000.3;
	ahead.has_scale = true;
	CHECK_FALSE(world_source::substitute(folder.path(), origin.file, text, ahead, {}, true).has_value());
	// nor a package made at the root inside an origin, where the origins of its map would add to it
	ahead.has_scale = false;
	CHECK_FALSE(world_source::substitute(folder.path(), root.file, "include map/root.scm end\n", ahead, {}, true).has_value());
}

TEST_CASE("a map which closes an origin of the scenario it is read in gets no package") {
	test::scratch_folder const folder{"world_source_moved_closing"};
	folder.write("main.scn",
		"origin 5 0 0\n"
		"origin 1 0 0\n"
		"include map/c.scm end\n"
		"endorigin\n"
		"node 500 0 Last track 0 0 0 Rail none endtrack\n");
	folder.write("map/c.scm", "node 900 0 C1 model 1 2 3 none 3 endmodel\nendorigin\nnode 900 0 C2 model 1 2 3 none 3 endmodel\n");
	world_source::split_result result;
	record_and_split(folder, result);
	CHECK(result.packages.empty());
	REQUIRE(result.skipped.size() == 1);
	CHECK(result.skipped[0].first == folder.path() + "map/c.scm");
}

TEST_CASE("a file included at two places of a scenario gets a package for each, or shares one where they stand for the same text") {
	// the run of the second place got no package ("an earlier run of includes of the scenario opens the same file first"), and with the
	// files of the map gone its includes were read from files that weren't there, or from the package of the first place where its text
	// began with that of the second, which then stood for a part of them only
	test::scratch_folder const folder{"world_source_twice"};
	folder.write("main.scn",
		"include map/a.scm end\n"
		"node 500 0 Between track 0 0 0 Rail none endtrack\n"
		"include map/a.scm end\n"
		"include map/b.scm end\n"
		"node 500 0 Next track 0 0 0 Rail none endtrack\n"
		"node 500 0 Even track 0 0 0 Rail none endtrack\n"
		"include map/a.scm end\n"
		"node 500 0 Again track 0 0 0 Rail none endtrack\n"
		"origin 3 0 0\n"
		"include map/a.scm end\n"
		"endorigin\n"
		"node 500 0 Last track 0 0 0 Rail none endtrack\n");
	folder.write("map/a.scm", "node 900 0 A1 model 1 2 3 none 3 endmodel\norigin 1 0 0\nnode 900 0 A2 model 1 2 3 none 3 endmodel\nendorigin\n");
	folder.write("map/b.scm", "node 900 0 B1 model 4 5 6 none 3 endmodel\n");
	world_source::split_result result;
	auto const recorded{record_and_split(folder, result)};
	CHECK(result.skipped.empty());
	// the first and the third place stand for the same text and share one (the reader of the test puts the nodes into its two
	// regions in turn, so the nodes ahead of the third place are as many as makes its map that of the first)
	REQUIRE(result.packages.size() == 3);
	CHECK(result.packages[0].stands_for == "include map/a.scm end");
	CHECK(result.packages[1].stands_for == "include map/a.scm end\ninclude map/b.scm end");
	CHECK(result.packages[2].stands_for == "include map/a.scm end");
	CHECK(result.packages[2].origin == std::array{3.0, 0.0, 0.0});
	write_named(folder, result);
	CHECK(world_source::PackageFolders(folder.path(), folder.path() + "map/a.scm").size() == 3);
	for (auto const absent : {false, true}) {
		CAPTURE(absent);
		if (absent)
			remove_maps(folder, {"map/a.scm", "map/b.scm"});
		std::vector<std::string> substituted;
		CHECK(read_with_packages(folder, {}, absent, substituted).transcript == recorded.transcript);
		CHECK(substituted == std::vector<std::string>(4, folder.path() + "map/a.scm"));
	}
}

namespace {

// the files of the folder and its folders, by their paths in it, with their bytes
std::map<std::string, std::string, std::less<>> files_of(std::filesystem::path const &Folder) {
	std::map<std::string, std::string, std::less<>> result;
	for (auto const &entry : std::filesystem::recursive_directory_iterator{Folder}) {
		if (entry.is_regular_file())
			REQUIRE(read_file(entry.path().string(), result[std::filesystem::relative(entry.path(), Folder).generic_string()]));
	}
	return result;
}

// a scenario of maps with the editor's marks, a template with parameters, a model of the surroundings, a rotation and an origin of the
// scenario around a map, which goes into a package of version 4 in the text form
void write_binary_scenery(test::scratch_folder const &Folder) {
	Folder.write("main.scn",
		"// the scenario\n"
		"include map/a.scm end\n"
		"include tpl/pole.inc Pole_1 12.5 endmodel end\n"
		"origin 10 0 0\n"
		"include map/b.scm end\n"
		"endorigin\n"
		"node 500 0 Last track 0 0 0 Rail none endtrack\n");
	Folder.write("map/a.scm",
		"//$c 1 2 3 0 0\n"
		"// a tree\n"
		"node 900 0 none model 10 0 10 tree.t3d 3 endmodel\n"
		"node 900 0 Wire model 1 2 3 none 3 endmodel\n"
		"rotate 0 33.3 0\n"
		"node 900 0 Wire_2 model 1 2 3 none 3 endmodel\n"
		"//$k 7 8 a mark the save added at the end\n");
	Folder.write("map/b.scm", "node 900 0 B1 model 1 2 3 none 3 endmodel\n");
	Folder.write("tpl/pole.inc", "node 300 0 (p1) model (p2) 0 0 Pole.dds 1 (p3)\n");
}

} // namespace

TEST_CASE("a package of the binary form holds what the text form does, reads back to the same scenery, and is the same bytes written twice") {
	test::scratch_folder const folder{"world_source_binary"};
	write_binary_scenery(folder);
	world_source::split_result result;
	auto const recorded{record_and_split(folder, result, true)};
	REQUIRE(result.packages.size() == 2);
	CHECK(std::ranges::any_of(result.packages[0].runs, [](world_source::run const &Run) { return Run.surroundings; }));
	CHECK(result.packages[1].origin.has_value());
	for (std::size_t index = 0; index < result.packages.size(); ++index) {
		auto package{result.packages[index]};
		CAPTURE(package.file);
		package.stamps = world_logic_cache::stamp_files(package.files);
		package.source = world_logic_cache::source_hash(package.files, package.stamps, {});
		auto const textfolder{folder.path(std::format("text/{}", index))};
		REQUIRE(world_source::write(textfolder, package).empty());
		package.binary = true;
		auto const binaryfolder{folder.path(std::format("binary/{}", index))};
		REQUIRE(world_source::write(binaryfolder, package).empty());
		REQUIRE(world_source::write(folder.path(std::format("again/{}", index)), package).empty());
		// deterministic: the same package gives the same bytes
		auto const files{files_of(binaryfolder)};
		CHECK(files == files_of(folder.path(std::format("again/{}", index))));
		// its own files only: the package file, holding the text it stands for, and the files of the regions, none of the text
		CHECK(files.contains("package.eu07"));
		CHECK(files.size() == files_of(textfolder).size() - 1);
		for (auto const &[name, bytes] : files) {
			CHECK(name.ends_with(".eu07"));
			CHECK(world_source_binary::IsBinary(bytes));
		}

		// the same header and runs as the text form, and the same text read in place of the includes
		world_source::package fromtext;
		world_source::package frombinary;
		REQUIRE(world_source::ReadPackage(textfolder, fromtext).empty());
		REQUIRE(world_source::ReadPackage(binaryfolder, frombinary).empty());
		CHECK_FALSE(fromtext.binary);
		CHECK(frombinary.binary);
		CHECK(frombinary.runs == package.runs);
		CHECK(frombinary.runs == fromtext.runs);
		CHECK(frombinary.stands_for == fromtext.stands_for);
		CHECK(frombinary.files == fromtext.files);
		CHECK(frombinary.stamps == fromtext.stamps);
		CHECK(frombinary.source == fromtext.source);
		CHECK(frombinary.key == fromtext.key);
		CHECK(frombinary.rotation == fromtext.rotation);
		CHECK(frombinary.origin == fromtext.origin);
		CHECK(frombinary.scale == fromtext.scale);
		CHECK(frombinary.layers == fromtext.layers);
		std::string textread;
		std::string binaryread;
		REQUIRE(world_source::read(textfolder, textread).empty());
		REQUIRE(world_source::read(binaryfolder, binaryread).empty());
		CHECK(binaryread == textread);
		// the same tokens to the parser
		cParser fromtextparser{textread};
		cParser frombinaryparser{binaryread};
		for (auto token{fromtextparser.getToken<std::string>(false)}; false == token.empty(); token = fromtextparser.getToken<std::string>(false))
			CHECK(frombinaryparser.getToken<std::string>(false) == token);
		CHECK(frombinaryparser.getToken<std::string>(false).empty());
	}

	// written in the folders of their names, read in place of their includes with the files of the maps gone: the same scenery
	for (auto &package : result.packages)
		package.binary = true;
	write_named(folder, result);
	remove_maps(folder, {"map/a.scm", "map/b.scm"});
	std::vector<std::string> substituted;
	CHECK(read_with_packages(folder, {}, true, substituted).transcript == recorded.transcript);
	CHECK(substituted == std::vector<std::string>{folder.path() + "map/a.scm", folder.path() + "map/b.scm"});
}

TEST_CASE("a package of the text form written in the binary one in its folder leaves no text, and the other way round") {
	test::scratch_folder const folder{"world_source_binary_convert"};
	auto const packagefolder{folder.path() + "source/map/a.eu07"};
	world_source::package package;
	package.file = folder.path() + "map/a.scm";
	package.stands_for = "include map/a.scm end\r\ninclude map/b.scm end";
	package.runs.emplace_back(0, "node 900 0 A1 model 1 2 3 none 3 endmodel\n");
	package.runs.emplace_back(7, "node 900 0 B1 model 1 2 3 none 3 endmodel\n");
	package.runs.emplace_back(9, "node 900 0 none model 1 2 3 tree.t3d 3 endmodel\n", true);
	package.key = 0x42;
	REQUIRE(world_source::write(packagefolder, package).empty());
	std::string text;
	REQUIRE(world_source::read(packagefolder, text).empty());

	package.binary = true;
	// another scenario of the same includes with lines of "\n"
	auto other{package};
	other.stands_for = world_source::LfLineEnds(package.stands_for);
	REQUIRE(world_source::write(packagefolder, other).empty());
	auto files{files_of(packagefolder)};
	CHECK(files.size() == 4);
	CHECK(files.contains("logic/package.eu07"));
	CHECK(files.contains("logic/0000000000000007.eu07"));
	CHECK(files.contains("surroundings/0000000000000009.eu07"));
	world_source::package header;
	REQUIRE(world_source::read_header(packagefolder, header));
	CHECK(header.binary);
	CHECK(header.stands_for == other.stands_for);
	CHECK(header.key == 0);
	std::string frombinary;
	REQUIRE(world_source::read(packagefolder, frombinary).empty());
	CHECK(frombinary == text);
	world_source::package whole;
	REQUIRE(world_source::ReadPackage(packagefolder, whole).empty());
	CHECK(whole.runs == package.runs);

	// written again, a file of the binary form which holds its bytes already is left as it is
	world_source::write_counts counts;
	REQUIRE(world_source::write(packagefolder, package, &counts).empty());
	CHECK(counts.written == 0);
	CHECK(counts.kept == 3);
	CHECK(counts.removed == 0);

	package.binary = false;
	REQUIRE(world_source::write(packagefolder, package).empty());
	files = files_of(packagefolder);
	CHECK(files.size() == 5);
	CHECK(files.contains("stands_for.scm"));
	CHECK(files.contains("logic/0000000000000007.scm"));
	CHECK_FALSE(files.contains("logic/0000000000000007.eu07"));
	REQUIRE(world_source::read_header(packagefolder, header));
	CHECK_FALSE(header.binary);
}

TEST_CASE("a package has the same bytes whichever scenario of the same includes and whichever build wrote it") {
	// the second full migration (21.12.2026): two workers wrote the packages of calkowo_v2 from its scenarios in other orders, and
	// equal tags got the line ends of the text they stand for, and the key of the run, of the scenario which wrote them last
	test::scratch_folder const folder{"world_source_write_order"};
	world_source::package crlf;
	crlf.file = folder.path() + "map/a.scm";
	crlf.stands_for = "include map/a.scm end\r\ninclude map/b.scm end";
	crlf.runs.emplace_back(0, "node 900 0 A1 model 1 2 3 none 3 endmodel\n");
	crlf.source = 7;
	crlf.key = 0x42;
	// another scenario, or another build (whose hash goes into the key)
	auto lf{crlf};
	lf.stands_for = world_source::LfLineEnds(crlf.stands_for);
	lf.key = 0x17;
	for (auto const binary : {false, true}) {
		CAPTURE(binary);
		crlf.binary = binary;
		lf.binary = binary;
		auto const first{folder.path(binary ? "first.eu07" : "first")};
		auto const second{folder.path(binary ? "second.eu07" : "second")};
		REQUIRE(world_source::write(first, crlf).empty());
		REQUIRE(world_source::write(first, lf).empty());
		REQUIRE(world_source::write(second, lf).empty());
		REQUIRE(world_source::write(second, crlf).empty());
		CHECK(files_of(first) == files_of(second));
		world_source::package header;
		REQUIRE(world_source::read_header(first, header));
		CHECK(header.stands_for == lf.stands_for);
		CHECK(header.key == 0);
	}

	// the key is kept apart, for the sources of the package only
	auto const keyfile{world_source::KeyFile(folder.path(), folder.path("first"))};
	CHECK(keyfile.starts_with(folder.path() + "logic/"));
	REQUIRE(world_source::WriteKey(keyfile, crlf));
	std::string kept;
	REQUIRE(read_file(keyfile, kept));
	CHECK(kept == "source 0000000000000007 key 0000000000000042\n");
}

TEST_CASE("a package of the binary form of a newer version, or broken, isn't read") {
	test::scratch_folder const folder{"world_source_binary_newer"};
	auto const packagefolder{folder.path() + "source/map/a.eu07"};
	world_source::package package;
	package.file = folder.path() + "map/a.scm";
	package.stands_for = "include map/a.scm end";
	package.runs.emplace_back(0, "node 900 0 A1 model 1 2 3 none 3 endmodel\n");
	package.binary = true;
	REQUIRE(world_source::write(packagefolder, package).empty());
	std::string bytes;
	REQUIRE(read_file(packagefolder + "/package.eu07", bytes));
	world_source::package header;
	REQUIRE(world_source::read_header(packagefolder, header));

	auto newer{bytes};
	newer[8] = static_cast<char>(world_source_binary::model_version + 1);
	folder.write("source/map/a.eu07/package.eu07", newer);
	CHECK_FALSE(world_source::read_header(packagefolder, header));
	std::string text;
	CHECK_FALSE(world_source::read(packagefolder, text).empty());

	folder.write("source/map/a.eu07/package.eu07", std::string_view{bytes}.substr(0, bytes.size() - 1));
	CHECK_FALSE(world_source::read_header(packagefolder, header));

	// a region file of another region than its name says
	folder.write("source/map/a.eu07/package.eu07", bytes);
	std::string region;
	REQUIRE(read_file(packagefolder + "/logic/package.eu07", region));
	world_source::package moved{package};
	moved.runs.front().region = 5;
	REQUIRE(world_source::write(folder.path("moved"), moved).empty());
	std::string other;
	REQUIRE(read_file(folder.path("moved/logic/0000000000000005.eu07"), other));
	folder.write("source/map/a.eu07/logic/package.eu07", other);
	world_source::package whole;
	CHECK(world_source::ReadPackage(packagefolder, whole).find("holds another region") != std::string::npos);
}

namespace {

// the folder of the sceneries whose stored files the parsers read in the test below (cParser::ReadStoredFiles() takes a function)
std::string &stored_folder() {
	static std::string folder;
	return folder;
}

bool read_stored(std::string const &Name, std::string &Bytes) {
	auto const stored{world_source::StoredFileName(stored_folder(), Name)};
	return false == stored.empty() && world_source::ReadStoredFile(stored, Bytes);
}

// the stored files read by the parsers while it lives
class stored_files_read {
public:
	explicit stored_files_read(std::string_view const Folder) {
		stored_folder() = Folder;
		cParser::ReadStoredFiles(&read_stored);
	}
	~stored_files_read() { cParser::ReadStoredFiles(nullptr); }
	stored_files_read(stored_files_read const &) = delete;
	stored_files_read &operator=(stored_files_read const &) = delete;
};

} // namespace

TEST_CASE("the files a scenery reads as files go into stored files, and with its packages it loads with no file but the scenario") {
	test::scratch_folder const folder{"world_source_stored"};
	sceneries_in const sceneries{folder.path()};
	write_binary_scenery(folder);
	// a template which includes another, and a text terrain file of a map
	folder.write("tpl/pole.inc", "node 300 0 (p1) model (p2) 0 0 Pole.dds 1 (p3)\ninclude tpl/base.inc (p1)_base end\n");
	folder.write("tpl/base.inc", "node 300 0 (p1) model 0 0 0 Base.dds 1 endmodel\n");
	folder.write("map/b.scm", "node 900 0 B1 model 1 2 3 none 3 endmodel\nterrain map/water.txtf endterrain\n");
	folder.write("map/water.txtf", "node 900 0 W1 model 7 8 9 none 3 endmodel\r\n");
	world_source::split_result result;
	auto const recorded{record_and_split(folder, result, true)};
	REQUIRE(result.packages.size() == 2);
	CHECK(result.readAsFiles == std::vector<std::string>{folder.path() + "map/water.txtf", folder.path() + "tpl/base.inc", folder.path() + "tpl/pole.inc"});
	for (auto &package : result.packages)
		package.binary = true;
	write_named(folder, result);

	CHECK(world_source::StoredFileName(folder.path(), folder.path() + "tpl/pole.inc") == folder.path() + "source/files/tpl/pole.inc.eu07");
	CHECK(world_source::StoredFileName(folder.path(), "elsewhere/pole.inc").empty());
	CHECK(world_source::StoredFileName(folder.path(), folder.path() + "tpl/../pole.inc").empty());
	std::map<std::string, std::string, std::less<>> texts;
	world_source::write_counts counts;
	for (auto const &file : result.readAsFiles) {
		REQUIRE(read_file(file, texts[file]));
		REQUIRE(world_source::StoreFile(world_source::StoredFileName(folder.path(), file), file.substr(folder.path().size()), texts[file], counts).empty());
	}
	CHECK(counts.written == 3);
	// written again: the same bytes, left as they are
	auto const before{files_of(folder.path("source/files"))};
	world_source::write_counts again;
	for (auto const &file : result.readAsFiles)
		REQUIRE(world_source::StoreFile(world_source::StoredFileName(folder.path(), file), file.substr(folder.path().size()), texts[file], again).empty());
	CHECK(again.kept == 3);
	CHECK(again.written == 0);
	CHECK(files_of(folder.path("source/files")) == before);
	// a file the store holds reads back byte for byte, its line ends as they were
	std::string water;
	REQUIRE(world_source::ReadStoredFile(world_source::StoredFileName(folder.path(), folder.path() + "map/water.txtf"), water));
	CHECK(water == "node 900 0 W1 model 7 8 9 none 3 endmodel\r\n");
	CHECK_FALSE(world_source::ReadStoredFile(world_source::StoredFileName(folder.path(), folder.path() + "tpl/none.inc"), water));

	// every file but the scenario gone: the maps from their packages, the templates and the terrain file from their stored files
	remove_maps(folder, {"map/a.scm", "map/b.scm", "map/water.txtf", "tpl/pole.inc", "tpl/base.inc"});
	{
		stored_files_read const stored{folder.path()};
		std::vector<std::string> substituted;
		CHECK(read_with_packages(folder, {}, true, substituted).transcript == recorded.transcript);
		CHECK(substituted == std::vector<std::string>{folder.path() + "map/a.scm", folder.path() + "map/b.scm"});
	}
	// without the stored files read, the templates are missing
	std::vector<std::string> substituted;
	CHECK(read_with_packages(folder, {}, true, substituted).transcript != recorded.transcript);
}

namespace {

// the definitions of the prefabs of the templates of the folder of stored_folder(), made and stored as the load makes them
std::optional<std::uint64_t> make_stored_definition(std::string const &File) {
	std::string bytes;
	if (auto const name{stored_folder() + File}; false == read_file(name, bytes) && false == read_stored(name, bytes))
		return std::nullopt;
	world_source_prefab::Definition definition;
	if (false == world_source_prefab::MakeDefinition(std::move(bytes), &make_stored_definition, definition).empty())
		return std::nullopt;
	auto const hash{world_source_prefab::Name(definition)};
	world_source::write_counts counts;
	REQUIRE(world_source::StorePacked(world_source_prefab::StoreName(stored_folder(), hash), world_source_prefab::Pack(definition), counts).empty());
	return hash;
}

// a template of the folder of stored_folder() from the definition a record read names, nothing else
bool read_noted(std::string const &Name, std::string &Bytes) {
	return world_source_prefab::ReadNoted(stored_folder(), Name, [](std::string const &Path) { return Path; }, Bytes);
}

// the packages written while it lives keep the directives of the templates as instance records, as with world.binary.standalone
class prefabs_made {
public:
	explicit prefabs_made(std::string_view const Folder) {
		stored_folder() = Folder;
		world_source_prefab::MakeDefinitions(&make_stored_definition);
	}
	~prefabs_made() { world_source_prefab::MakeDefinitions(nullptr); }
	prefabs_made(prefabs_made const &) = delete;
	prefabs_made &operator=(prefabs_made const &) = delete;
};

// the version in the header of a file of the binary form
std::uint32_t version_of(std::string const &Bytes) {
	REQUIRE(Bytes.size() >= world_source_binary::header_size);
	return static_cast<std::uint32_t>(static_cast<unsigned char>(Bytes[8])) | (static_cast<std::uint32_t>(static_cast<unsigned char>(Bytes[9])) << 8);
}

// a scenario whose map places templates: one with the editor's marks ahead of it, one including another, one which doesn't reset its
// rotation, so that it carries over to the next node, and one of the traction
void write_prefab_scenery(test::scratch_folder const &Folder) {
	write_binary_scenery(Folder);
	Folder.write("map/a.scm",
		"//$c 1 2 3 0 0\n"
		"node 900 0 none model 10 0 10 tree.t3d 3 endmodel\n"
		"//$o a pole of the editor\n"
		"include tpl/pole.inc Pole_A 3 endmodel end\n"
		"include tpl/turn.inc T1 end\n"
		"node 900 0 After model 1 2 3 none 3 endmodel\n"
		"include\ttr/mast.inc  M1 end\n"
		"include tpl/pole.inc Pole_B 4 endmodel end\n");
	Folder.write("tpl/pole.inc", "node 300 0 (p1) model (p2) 0 0 Pole.dds 1 (p3)\ninclude tpl/base.inc (p1)_base end\n");
	Folder.write("tpl/base.inc", "node 300 0 (p1) model 0 0 0 Base.dds 1 endmodel\n");
	Folder.write("tpl/turn.inc", "rotate 0 45 0\nnode 300 0 (p1) model 0 0 0 Turn.dds 1 endmodel\n");
	Folder.write("tr/mast.inc", "node 300 0 (p1) model 0 0 0 Mast.dds 1 endmodel\n");
}

// the scenery of write_binary_scenery() migrated: its packages in their binary form in the folders of their names, the files of its maps
// gone. returns the scenery as recorded from the files
load migrate(test::scratch_folder const &Folder) {
	write_binary_scenery(Folder);
	world_source::split_result result;
	auto recorded{record_and_split(Folder, result, true)};
	for (auto &package : result.packages)
		package.binary = true;
	write_named(Folder, result);
	remove_maps(Folder, {"map/a.scm", "map/b.scm"});
	return recorded;
}

std::string scenario_text(test::scratch_folder const &Folder) {
	std::string text;
	REQUIRE(read_file(Folder.path("main.scn"), text));
	return text;
}

// the packages of the scenario of the folder written again in the newest version (world_source::package::newest)
void raise_packages(test::scratch_folder const &Folder) {
	std::string error;
	for (auto const &packageFolder : world_source_patch::ScenarioPackages(Folder.path(), scenario_text(Folder), error)) {
		world_source::package package;
		REQUIRE(world_source::ReadPackage(packageFolder, package).empty());
		package.binary = true;
		package.newest = true;
		REQUIRE(world_source::write(packageFolder, package).empty());
	}
	static_cast<void>(world_source_record::TakeCensus());
}

// the maps the parsers read in the tests below, as the editor reads them (cParser::ReadStoredFiles() takes a function)
world_source_editor::MapStore const *&read_maps() {
	static world_source_editor::MapStore const *maps{nullptr};
	return maps;
}

bool read_map(std::string const &Name, std::string &Bytes) {
	auto const *maps{read_maps()};
	if (maps == nullptr || false == Name.starts_with(stored_folder()))
		return false;
	auto const text{maps->Text(Name.substr(stored_folder().size()))};
	if (text == nullptr)
		return false;
	Bytes = *text;
	return true;
}

// the scenario of the folder read as the editor reads it, with the files of the maps which aren't there from the maps (Read: what reads
// them, read_map() or one which reads more)
load read_as_editor(test::scratch_folder const &Folder, world_source_editor::MapStore const &Maps, cParser::stored_file_reader const Read = &read_map) {
	stored_folder() = Folder.path();
	read_maps() = &Maps;
	cParser::ReadStoredFiles(Read);
	load result;
	{
		cParser input{"main.scn", cParser::buffer_FILE, Folder.path(), true};
		result = read_scenery(input, nullptr);
	}
	cParser::ReadStoredFiles(nullptr);
	read_maps() = nullptr;
	return result;
}

// the text with the first one of the part replaced
std::string replaced(std::string Text, std::string_view const Part, std::string_view const With) {
	auto const at{Text.find(Part)};
	REQUIRE(at != std::string::npos);
	Text.replace(at, Part.size(), With);
	return Text;
}

// the names of the files which differ between the two sets, or are in one only
std::vector<std::string> changed_files(std::map<std::string, std::string, std::less<>> const &Before, std::map<std::string, std::string, std::less<>> const &After) {
	std::vector<std::string> result;
	for (auto const &[name, bytes] : After) {
		if (auto const before{Before.find(name)}; before == Before.end() || before->second != bytes)
			result.push_back(name);
	}
	for (auto const &[name, bytes] : Before) {
		if (false == After.contains(name))
			result.push_back(name);
	}
	return result;
}

} // namespace

TEST_CASE("a package of the binary form keeps the directives of templates as instance records, and reads back to the same scenery with no template there") {
	test::scratch_folder const folder{"world_source_prefabs"};
	// no records of another load noted
	world_source_prefab::Forget();
	write_prefab_scenery(folder);
	world_source::split_result result;
	auto const recorded{record_and_split(folder, result, true)};
	REQUIRE(result.packages.size() == 2);
	world_source_prefab::Forget();
	for (std::size_t index = 0; index < result.packages.size(); ++index) {
		auto package{result.packages[index]};
		CAPTURE(package.file);
		package.stamps = world_logic_cache::stamp_files(package.files);
		package.source = world_logic_cache::source_hash(package.files, package.stamps, {});
		package.binary = true;
		// with no definitions made (world.binary.standalone off), of version 5 as before
		auto const before{folder.path(std::format("v5/{}", index))};
		REQUIRE(world_source::write(before, package).empty());
		auto const old{files_of(before)};
		for (auto const &[name, bytes] : old)
			CHECK(version_of(bytes) == world_source_binary::first_version);
		auto const after{folder.path(std::format("v6/{}", index))};
		{
			prefabs_made const made{folder.path()};
			REQUIRE(world_source::write(after, package).empty());
			REQUIRE(world_source::write(folder.path(std::format("again/{}", index)), package).empty());
		}
		// deterministic: the same package gives the same bytes
		auto const files{files_of(after)};
		CHECK(files == files_of(folder.path(std::format("again/{}", index))));
		CHECK(files.size() == old.size());
		auto const records{std::ranges::count_if(files, [](auto const &File) { return version_of(File.second) == world_source_binary::prefab_record_version; })};
		// the package file and the regions of the templates are of version 8 in the package of the map with the templates, the package
		// of the other map holds none
		auto const templated{package.file == folder.path() + "map/a.scm"};
		CHECK(version_of(files.at("package.eu07")) == (templated ? world_source_binary::prefab_record_version : world_source_binary::first_version));
		CHECK((templated ? records >= 2 : records == 0));
		// the same runs, the same text in place of the includes
		world_source::package frombefore;
		world_source::package fromafter;
		REQUIRE(world_source::ReadPackage(before, frombefore).empty());
		REQUIRE(world_source::ReadPackage(after, fromafter).empty());
		CHECK(fromafter.runs == package.runs);
		CHECK(fromafter.runs == frombefore.runs);
		CHECK(fromafter.stands_for == frombefore.stands_for);
		CHECK(fromafter.files == frombefore.files);
		CHECK(fromafter.layers == frombefore.layers);
		std::string beforetext;
		std::string aftertext;
		REQUIRE(world_source::read(before, beforetext).empty());
		REQUIRE(world_source::read(after, aftertext).empty());
		CHECK(aftertext == beforetext);
		// "Export to .scn" writes the directives of the templates back, as from version 5
		auto const exported{world_source_editor::ExportLayers(fromafter)};
		CHECK(exported == world_source_editor::ExportLayers(frombefore));
		if (templated) {
			CHECK(std::ranges::any_of(exported, [](std::pair<std::string, std::string> const &layer) { return layer.second.find("include tpl/pole.inc Pole_A 3 endmodel end") != std::string::npos; }));
		}
	}
	// the definitions: the templates the map places and the one a template includes, named by their bytes and those they include
	std::vector<std::string> stored;
	for (auto const &[name, bytes] : files_of(folder.path("source/prefabs")))
		stored.push_back(name);
	std::vector<std::string> expected;
	stored_folder() = folder.path();
	for (auto const *name : {"tpl/pole.inc", "tpl/base.inc", "tpl/turn.inc", "tr/mast.inc"}) {
		auto const made{make_stored_definition(name)};
		REQUIRE(made.has_value());
		expected.push_back(std::format("{:016x}.eu07", *made));
	}
	std::ranges::sort(expected);
	CHECK(stored == expected);
	// the four directives of the map and the one of the scenario between its maps, written twice
	auto const census{world_source_prefab::TakeCensus()};
	CHECK(census.instances == 10);
	CHECK(census.uses.size() == 3);

	// written in the folders of their names, read in place of their includes with the files of the maps and the templates gone and no
	// stored files: the templates from their definitions, the same scenery
	for (auto &package : result.packages)
		package.binary = true;
	{
		prefabs_made const made{folder.path()};
		write_named(folder, result);
	}
	// the directive of the template the scenario has between its maps is in the package, a record too
	remove_maps(folder, {"map/a.scm", "map/b.scm", "tpl/pole.inc", "tpl/turn.inc", "tr/mast.inc", "tpl/base.inc"});
	world_source_prefab::Forget();
	{
		stored_folder() = folder.path();
		cParser::ReadStoredFiles(&read_noted);
		std::vector<std::string> substituted;
		auto const read{read_with_packages(folder, {}, true, substituted)};
		cParser::ReadStoredFiles(nullptr);
		CHECK(read.transcript == recorded.transcript);
		CHECK(substituted == std::vector<std::string>{folder.path() + "map/a.scm", folder.path() + "map/b.scm"});
	}
	// without the definitions read, the templates are missing
	world_source_prefab::Forget();
	std::vector<std::string> substituted;
	CHECK(read_with_packages(folder, {}, true, substituted).transcript != recorded.transcript);
}

TEST_CASE("the editor reads the files of the maps from their packages, with the marks of their layers, and gets the same scenery") {
	test::scratch_folder const folder{"world_source_editor_read"};
	auto const recorded{migrate(folder)};
	world_source_editor::MapStore maps;
	maps.Open(folder.path(), scenario_text(folder));
	REQUIRE_FALSE(maps.Empty());
	CHECK(maps.Holds("map/a.scm"));
	CHECK(maps.Holds("map/b.scm"));
	CHECK_FALSE(maps.Holds("tpl/pole.inc"));
	auto const a{maps.Text("map/a.scm")};
	REQUIRE(a != nullptr);
	// the runs, each after its mark line, the marks of the editor with them, the one added at the end of the file too
	CHECK(a->starts_with(std::format("//$x 0 {}map/a.scm\n", folder.path())));
	CHECK(a->find("//$c 1 2 3 0 0\n") != std::string::npos);
	CHECK(a->find("//$k 7 8 a mark the save added at the end\n") != std::string::npos);
	CHECK(maps.Text("map/none.scm") == nullptr);
	CHECK(read_as_editor(folder, maps).transcript == recorded.transcript);
}

TEST_CASE("the editor saves into the packages only the files of the regions it changed, and the scenery loads as edited") {
	test::scratch_folder const folder{"world_source_editor_save"};
	auto const recorded{migrate(folder)};
	world_source_checks::Register();
	// the packages in the newest version, which a save of the editor keeps them in (an older one it writes whole, the next test case)
	raise_packages(folder);
	world_source_editor::MapStore maps;
	maps.Open(folder.path(), scenario_text(folder));
	auto const before{files_of(folder.path("source"))};
	auto const a{*maps.Text("map/a.scm")};
	auto const b{*maps.Text("map/b.scm")};

	SUBCASE("saved with nothing edited, the packages are byte for byte as they were") {
		std::vector<std::string> written;
		CHECK(maps.Write({{"map/a.scm", a}, {"map/b.scm", b}}, written).empty());
		CHECK(written.empty());
		CHECK(files_of(folder.path("source")) == before);
		// and each file of a map taken back from its text gives its runs as they were
		std::string error;
		auto const packages{world_source_patch::ScenarioPackages(folder.path(), scenario_text(folder), error)};
		REQUIRE(packages.size() == 2);
		for (auto const &packagefolder : packages) {
			world_source::package package;
			REQUIRE(world_source::ReadPackage(packagefolder, package).empty());
			auto const runs{package.runs};
			for (auto const &layer : package.layers) {
				std::set<std::pair<bool, std::uint64_t>> changed;
				CHECK(world_source_editor::SetLayerText(package, layer, world_source_editor::LayerText(package, layer), changed).empty());
				CHECK(changed.empty());
			}
			CHECK(package.runs == runs);
		}
	}
	SUBCASE("a node moved changes the file of its region and the package file alone, and the scenery loads with it moved") {
		auto const edited{replaced(a, "Wire_2 model 1 2 3", "Wire_2 model 4 2 3")};
		std::vector<std::string> written;
		REQUIRE(maps.Write({{"map/a.scm", edited}, {"map/b.scm", b}}, written).empty());
		CHECK(written.size() == 1);
		auto const changed{changed_files(before, files_of(folder.path("source")))};
		// and the copy of the package file as the editor found it, beside it
		REQUIRE(changed.size() == 3);
		CHECK(std::ranges::count_if(changed, [](std::string_view const Name) { return Name.ends_with("/package.eu07"); }) == 1);
		CHECK(std::ranges::count_if(changed, [](std::string_view const Name) { return Name.find("/logic/") != std::string::npos; }) == 1);
		// beside the folder of the package, out of it
		auto const copy{std::ranges::find_if(changed, [](std::string_view const Name) { return Name.ends_with(".eu07.bak"); })};
		REQUIRE(copy != changed.end());
		CHECK(files_of(folder.path("source")).at(*copy) == before.at(copy->substr(0, copy->size() - 4) + "/package.eu07"));
		CHECK(*maps.Text("map/a.scm") == edited);

		auto expected{recorded.transcript};
		auto const moved{std::ranges::find_if(expected, [](std::string_view const Line) { return Line.find("Wire_2") != std::string::npos; })};
		REQUIRE(moved != expected.end());
		*moved = replaced(*moved, "model 1 2 3", "model 4 2 3");
		// as the game reads the packages, and as the editor reads them again
		std::vector<std::string> substituted;
		CHECK(read_with_packages(folder, world_source::MapSettings(), true, substituted).transcript == expected);
		CHECK(substituted.size() == 2);
		world_source_editor::MapStore again;
		again.Open(folder.path(), scenario_text(folder));
		CHECK(*again.Text("map/a.scm") == edited);
		CHECK(read_as_editor(folder, again).transcript == expected);
	}
	SUBCASE("what the editor adds at the end of a file goes into its last run, read with the rotation the file leaves") {
		auto const added{a + "node 900 0 Added model 5 6 7 none 3 endmodel\n"};
		std::vector<std::string> written;
		REQUIRE(maps.Write({{"map/a.scm", added}}, written).empty());
		// read as saved, where the spans of the editor point; made anew it differs only by the rotation the file leaves, after it
		auto const again{*maps.Text("map/a.scm")};
		CHECK(again == added);
		world_source_editor::MapStore reopened;
		reopened.Open(folder.path(), scenario_text(folder));
		CHECK(reopened.Text("map/a.scm")->starts_with(added));
		CHECK(reopened.Text("map/a.scm")->substr(added.size()).starts_with("rotate "));
		// saved again as it reads now, nothing changes
		auto const saved{files_of(folder.path("source"))};
		written.clear();
		REQUIRE(maps.Write({{"map/a.scm", again}}, written).empty());
		CHECK(written.empty());
		CHECK(files_of(folder.path("source")) == saved);

		std::vector<std::string> substituted;
		auto transcript{read_with_packages(folder, world_source::MapSettings(), true, substituted).transcript};
		auto const node{std::ranges::find_if(transcript, [](std::string_view const Line) { return Line.find("Added") != std::string::npos; })};
		REQUIRE(node != transcript.end());
		auto const wire{std::ranges::find_if(recorded.transcript, [](std::string_view const Line) { return Line.find("Wire_2") != std::string::npos; })};
		REQUIRE(wire != recorded.transcript.end());
		auto const turned = [](std::string_view const Line) { return Line.substr(Line.find(" turned "), Line.find(" | main") - Line.find(" turned ")); };
		CHECK(turned(*node) == turned(*wire));
		transcript.erase(node);
		CHECK(transcript == recorded.transcript);
	}
	SUBCASE("a text which doesn't hold the runs of the package is refused, the package left as it was") {
		std::vector<std::string> written;
		CHECK_FALSE(maps.Write({{"map/a.scm", "node 900 0 X model 1 2 3 none 3 endmodel\n"}}, written).empty());
		if (auto const marks{a.find("\n//$x ")}; marks != std::string::npos)
			CHECK_FALSE(maps.Write({{"map/a.scm", a.substr(0, marks + 1)}}, written).empty());
		CHECK_FALSE(maps.Write({{"map/none.scm", a}}, written).empty());
		CHECK(written.empty());
		CHECK(files_of(folder.path("source")) == before);
	}
	SUBCASE("a write which fails half way puts back the bytes of every package it wrote, and the last write can be taken back") {
		auto const editedA{replaced(a, "Wire_2 model 1 2 3", "Wire_2 model 4 2 3")};
		auto const editedB{replaced(b, "B1 model 1 2 3", "B1 model 5 2 3")};
		for (auto const *blocked : {"/a.", "/b."}) {
			CAPTURE(blocked);
			world_source_editor::MapStore store;
			store.Open(folder.path(), scenario_text(folder));
			// the package file of the one package can't be replaced: a folder in the way of its temporary file
			std::string error;
			auto const packages{world_source_patch::ScenarioPackages(folder.path(), scenario_text(folder), error)};
			auto const package{std::ranges::find_if(packages, [blocked](std::string_view const Folder) { return Folder.find(blocked) != std::string::npos; })};
			REQUIRE(package != packages.end());
			std::filesystem::create_directories(std::filesystem::path{*package} / "package.eu07.tmp" / "in the way");
			std::vector<std::string> written;
			CHECK_FALSE(store.Write({{"map/a.scm", editedA}, {"map/b.scm", editedB}}, written).empty());
			std::filesystem::remove_all(std::filesystem::path{*package} / "package.eu07.tmp");
			auto after{files_of(folder.path("source"))};
			std::erase_if(after, [](auto const &File) { return File.first.ends_with(".bak"); });
			CHECK(after == before);
			CHECK(*store.Text("map/a.scm") == a);
			CHECK(*store.Text("map/b.scm") == b);
			// the scenery reads as it did
			std::vector<std::string> substituted;
			CHECK(read_with_packages(folder, world_source::MapSettings(), true, substituted).transcript == recorded.transcript);
		}
		std::vector<std::string> written;
		REQUIRE(maps.Write({{"map/a.scm", editedA}, {"map/b.scm", editedB}}, written).empty());
		CHECK(written.size() == 2);
		CHECK(maps.TakeBack().empty());
		auto after{files_of(folder.path("source"))};
		std::erase_if(after, [](auto const &File) { return File.first.ends_with(".bak"); });
		CHECK(after == before);
		CHECK(*maps.Text("map/a.scm") == a);
		// nothing more to take back
		CHECK(maps.TakeBack().empty());
		CHECK(files_of(folder.path("source")).size() == before.size() + 2);
	}
	SUBCASE("the scenario file can't be saved with the includes a package stands for changed") {
		auto const scenario{scenario_text(folder)};
		CHECK(maps.CheckScenario(scenario).empty());
		CHECK(maps.CheckScenario(scenario + "node 500 0 More track 0 0 0 Rail none endtrack\n").empty());
		CHECK_FALSE(maps.CheckScenario(replaced(scenario, "include map/b.scm end\n", "")).empty());
	}
}

TEST_CASE("the editor saves a package of an older version whole in the newest one, and puts every file of it back when the save fails") {
	world_source_checks::Register();
	for (auto const binary : {true, false}) {
		CAPTURE(binary);
		test::scratch_folder const folder{"world_source_editor_newest"};
		auto const recorded{migrate(folder)};
		std::string error;
		auto const packages{world_source_patch::ScenarioPackages(folder.path(), scenario_text(folder), error)};
		auto const packageA{std::ranges::find_if(packages, [](std::string_view const Folder) { return Folder.find("/a.") != std::string::npos; })};
		REQUIRE(packageA != packages.end());
		// of version 5, or of the text form (version 4)
		if (false == binary) {
			for (auto const &packageFolder : packages) {
				world_source::package package;
				REQUIRE(world_source::ReadPackage(packageFolder, package).empty());
				package.binary = false;
				REQUIRE(world_source::write(packageFolder, package).empty());
			}
		}
		auto const other{std::ranges::find_if(packages, [](std::string_view const Folder) { return Folder.find("/b.") != std::string::npos; })};
		REQUIRE(other != packages.end());
		world_source_editor::MapStore maps;
		maps.Open(folder.path(), scenario_text(folder));
		// as the save finds them
		auto const before{files_of(folder.path("source"))};
		auto const otherBefore{files_of(*other)};
		auto const a{*maps.Text("map/a.scm")};
		auto const edited{replaced(a, "Wire_2 model 1 2 3", "Wire_2 model 4 2 3")};

		// a save which fails half way through the package: every file of it back as it was, those of the text form included. a folder in
		// the way of the temporary file of the package file, or of the text form, whose package file the write removes first, of a region
		// file of the binary form, which isn't there yet
		std::filesystem::path blocked{std::filesystem::path{*packageA} / "package.eu07.tmp"};
		if (false == binary) {
			world_source::package package;
			REQUIRE(world_source::ReadPackage(*packageA, package).empty());
			auto const run{std::ranges::find_if(package.runs, [](world_source::run const &Run) { return false == Run.surroundings; })};
			REQUIRE(run != package.runs.end());
			blocked = std::filesystem::path{*packageA} / (world_source::region_file_name(run->region, true) + ".tmp");
		}
		std::filesystem::create_directories(blocked / "in the way");
		std::vector<std::string> written;
		auto const failedWith{maps.Write({{"map/a.scm", edited}}, written)};
		CHECK_FALSE(failedWith.empty());
		// (the folder in the way of the package file stands in the way of putting it back too, though it is as it was)
		CHECK((binary || failedWith.find("can't all be taken back") == std::string::npos));
		std::filesystem::remove_all(blocked);
		auto after{files_of(folder.path("source"))};
		std::erase_if(after, [](auto const &File) { return File.first.ends_with(".bak"); });
		for (auto const &name : changed_files(before, after))
			FAIL_CHECK(name);

		// saved: every file of the package in the newest version, the other package as it was, and taken back whole
		REQUIRE(maps.Write({{"map/a.scm", edited}}, written).empty());
		std::size_t files{0};
		for (auto const &[name, bytes] : files_of(*packageA)) {
			CAPTURE(name);
			CHECK(name.ends_with(".eu07"));
			auto const type{name == "package.eu07" ? world_source_binary::package_type : world_source_binary::region_type};
			CHECK(world_source_binary::HeaderVersion(bytes, type) == std::optional{world_source_binary::NewestVersion(type)});
			++files;
		}
		CHECK(files >= 2);
		CHECK(files_of(*other) == otherBefore);
		auto expected{recorded.transcript};
		auto const moved{std::ranges::find_if(expected, [](std::string_view const Line) { return Line.find("Wire_2") != std::string::npos; })};
		REQUIRE(moved != expected.end());
		*moved = replaced(*moved, "model 1 2 3", "model 4 2 3");
		std::vector<std::string> substituted;
		CHECK(read_with_packages(folder, world_source::MapSettings(), true, substituted).transcript == expected);
		CHECK(maps.TakeBack().empty());
		after = files_of(folder.path("source"));
		std::erase_if(after, [](auto const &File) { return File.first.ends_with(".bak"); });
		for (auto const &name : changed_files(before, after))
			FAIL_CHECK(name);
	}
	static_cast<void>(world_source_record::TakeCensus());
}

#ifdef _WIN32
// the files of the regions of the packages, opened as a virus scanner reads them: others may read and write them, not replace them
std::vector<HANDLE> holdRegions(test::scratch_folder const &Folder) {
	std::vector<HANDLE> held;
	for (auto const &entry : std::filesystem::recursive_directory_iterator{std::filesystem::path{Folder.path("source")}}) {
		if (entry.is_regular_file() && entry.path().generic_string().find("/logic/") != std::string::npos)
			held.push_back(CreateFileW(entry.path().c_str(), GENERIC_READ, FILE_SHARE_READ | FILE_SHARE_WRITE, nullptr, OPEN_EXISTING, FILE_ATTRIBUTE_NORMAL, nullptr));
	}
	return held;
}

void release(std::vector<HANDLE> const &Held) {
	for (auto const handle : Held)
		CloseHandle(handle);
}

TEST_CASE("the editor refuses a save it couldn't take back, a file of the package it would replace unreadable, and writes nothing") {
	world_source_checks::Register();
	// of an older version, saved whole, and in the newest one, the files of the regions changed only
	for (auto const newest : {false, true}) {
		CAPTURE(newest);
		test::scratch_folder const folder{"world_source_editor_unreadable"};
		static_cast<void>(migrate(folder));
		if (newest)
			raise_packages(folder);
		world_source_editor::MapStore maps;
		maps.Open(folder.path(), scenario_text(folder));
		auto const edited{replaced(*maps.Text("map/a.scm"), "Wire_2 model 1 2 3", "Wire_2 model 4 2 3")};
		auto const before{files_of(folder.path("source"))};
		// the files of the regions open to no one else, as a program holding them whole: they can't be read
		std::vector<HANDLE> held;
		for (auto const &entry : std::filesystem::recursive_directory_iterator{std::filesystem::path{folder.path("source")}}) {
			if (entry.is_regular_file() && entry.path().generic_string().find("/logic/") != std::string::npos)
				held.push_back(CreateFileW(entry.path().c_str(), GENERIC_READ, 0, nullptr, OPEN_EXISTING, FILE_ATTRIBUTE_NORMAL, nullptr));
		}
		REQUIRE_FALSE(held.empty());
		std::vector<std::string> written;
		auto const failedWith{maps.Write({{"map/a.scm", edited}}, written)};
		release(held);
		CHECK(failedWith.find("can't be kept for a take-back") != std::string::npos);
		CHECK(written.empty());
		CHECK(changed_files(before, files_of(folder.path("source"))).empty());
	}
	static_cast<void>(world_source_record::TakeCensus());
}

// a scenario in the newest version, which a save keeps it in, writing only the files of the regions it changes, with an edit to save
struct held_scenario {
	test::scratch_folder const folder{"world_source_editor_held"};
	world_source_editor::MapStore maps;
	std::string b;
	std::string edited;

	held_scenario() {
		static_cast<void>(migrate(folder));
		world_source_checks::Register();
		raise_packages(folder);
		maps.Open(folder.path(), scenario_text(folder));
		b = *maps.Text("map/b.scm");
		edited = replaced(*maps.Text("map/a.scm"), "Wire_2 model 1 2 3", "Wire_2 model 4 2 3");
	}
	std::string save(std::vector<std::string> &Written) { return maps.Write({{"map/a.scm", edited}, {"map/b.scm", b}}, Written); }
};

TEST_CASE("the editor saves into a package whose files are held a moment by another program, and takes back a save they stay held for") {
	SUBCASE("held a moment, the save waits for them") {
		test::until_let_go_in_time([] {
			held_scenario scenario;
			auto const held{holdRegions(scenario.folder)};
			REQUIRE_FALSE(held.empty());
			test::let_go_later letGo{[&held] { release(held); }};
			std::vector<std::string> written;
			auto const failure{scenario.save(written)};
			if (!letGo.in_time())
				return false;
			CHECK(failure.empty());
			CHECK(written.size() == 1);
			CHECK(*scenario.maps.Text("map/a.scm") == scenario.edited);
			return true;
		});
	}
	SUBCASE("held through the save and its take-back, every file of the packages is as it was, and the save gives up in bounded time") {
		held_scenario scenario;
		auto const before{files_of(scenario.folder.path("source"))};
		auto const held{holdRegions(scenario.folder)};
		REQUIRE_FALSE(held.empty());
		std::vector<std::string> written;
		auto const start{std::chrono::steady_clock::now()};
		auto const failure{scenario.save(written)};
		auto const took{std::chrono::steady_clock::now() - start};
		release(held);
		CHECK_FALSE(failure.empty());
		// a second for the write, another for the take-back
		CHECK(took < std::chrono::seconds{5});
		auto after{files_of(scenario.folder.path("source"))};
		// but the copy of the package file the editor makes beside it once
		std::erase_if(after, [&before](auto const &file) { return false == before.contains(file.first) && file.first.ends_with(".eu07.bak"); });
		CHECK(after == before);
	}
}
#endif

TEST_CASE("Export to .scn writes the files of the maps from their packages, which load to the same scenery") {
	test::scratch_folder const folder{"world_source_editor_export"};
	auto const recorded{migrate(folder)};
	world_source_editor::MapStore maps;
	maps.Open(folder.path(), scenario_text(folder));
	// a template read from its stored file goes along
	std::string pole;
	REQUIRE(read_file(folder.path("tpl/pole.inc"), pole));
	world_source::write_counts counts;
	REQUIRE(world_source::StoreFile(world_source::StoredFileName(folder.path(), folder.path() + "tpl/pole.inc"), "tpl/pole.inc", pole, counts).empty());
	maps.NoteStored("tpl/pole.inc");
	std::size_t files{0};
	auto const failure{maps.Export("main.scn", folder.path("export"), files)};
	INFO(failure);
	REQUIRE(failure.empty());
	CHECK(files == 4);
	std::string a;
	REQUIRE(read_file(folder.path("export/map/a.scm"), a));
	CHECK(a.find("//$x") == std::string::npos);
	CHECK(a.find("//$c 1 2 3 0 0\n") != std::string::npos);
	CHECK(a.find("//$k 7 8 a mark the save added at the end\n") != std::string::npos);
	std::string template_text;
	REQUIRE(read_file(folder.path("export/tpl/pole.inc"), template_text));
	CHECK(template_text == pole);
	// read from the text alone, as the game reads it with no packages
	cParser input{"main.scn", cParser::buffer_FILE, folder.path("export") + "/", true};
	CHECK(read_scenery(input, nullptr).transcript == recorded.transcript);
}

TEST_CASE("the stored files no index of a scenario lists are those no scenario reads, and the converter removes them") {
	test::scratch_folder const folder{"world_source_editor_prune"};
	world_source::write_counts counts;
	for (auto const *name : {"tpl/read.inc", "tpl/Other.inc", "tpl/gone.inc"})
		REQUIRE(world_source::StoreFile(world_source::StoredFileName(folder.path(), folder.path() + name), name, "node\n", counts).empty());
	scenario_index::Index index;
	index.scenario = "main.scn";
	index.stored = std::vector<std::string>{"tpl/read.inc"};
	// listed in another case, as the scenario names it
	scenario_index::Index other;
	other.scenario = "other.scn";
	other.stored = std::vector<std::string>{"tpl/other.inc"};
	// the list goes into the text of the index and back
	scenario_index::Index parsed;
	REQUIRE(scenario_index::Parse(scenario_index::Text(index), parsed).empty());
	CHECK(parsed == index);
	scenario_index::Index none;
	REQUIRE(scenario_index::Parse(scenario_index::Text(scenario_index::Index{}), none).empty());
	CHECK_FALSE(none.stored.has_value());

	REQUIRE(scenario_index::Write(scenario_index::FileName(folder.path(), "main.scn"), index).empty());
	REQUIRE(scenario_index::Write(scenario_index::FileName(folder.path(), "other.scn"), other).empty());
	std::vector<std::filesystem::path> unread;
	REQUIRE(world_source_editor::UnreadStoredFiles(folder.path(), unread).empty());
	REQUIRE(unread.size() == 1);
	CHECK(unread.front().filename() == "gone.inc.eu07");

	SUBCASE("removed, the others stay") {
		std::size_t removed{0};
		REQUIRE(world_source_editor::PruneStoredFiles(folder.path(), removed).empty());
		CHECK(removed == 1);
		CHECK(std::filesystem::exists(world_source::StoredFileName(folder.path(), folder.path() + "tpl/read.inc")));
		CHECK(std::filesystem::exists(world_source::StoredFileName(folder.path(), folder.path() + "tpl/Other.inc")));
		CHECK_FALSE(std::filesystem::exists(world_source::StoredFileName(folder.path(), folder.path() + "tpl/gone.inc")));
	}
	SUBCASE("an index written before the indexes listed them leaves all of them") {
		scenario_index::Index old;
		old.scenario = "old.scn";
		REQUIRE(scenario_index::Write(scenario_index::FileName(folder.path(), "old.scn"), old).empty());
		std::size_t removed{0};
		CHECK_FALSE(world_source_editor::PruneStoredFiles(folder.path(), removed).empty());
		CHECK(removed == 0);
		CHECK(std::filesystem::exists(world_source::StoredFileName(folder.path(), folder.path() + "tpl/gone.inc")));
	}
}

TEST_CASE("what the editor adds at the end of a file of a map goes into the last run of its logic, not into the surroundings") {
	world_source::package package;
	package.runs.emplace_back(1, "rotate 0 0 0\nnode 1 0 Track track\n", false, "map/c.scm");
	package.runs.emplace_back(2, "rotate 0 0 0\nnode 1 0 none model\n", true, "map/c.scm");
	package.runs.emplace_back(3, "rotate 0 45 0\n", false, "");
	package.layers = {"map/c.scm"};
	auto const text{world_source_editor::LayerText(package, "map/c.scm")};
	REQUIRE(text.ends_with("node 1 0 none model\nrotate 0 45 0\n"));
	std::set<std::pair<bool, std::uint64_t>> changed;
	REQUIRE(world_source_editor::SetLayerText(package, "map/c.scm", text + "node 2 0 Added track\n", changed).empty());
	CHECK(package.runs[0].text == "rotate 0 0 0\nnode 1 0 Track track\nrotate 0 45 0\nnode 2 0 Added track\n");
	CHECK(package.runs[1].text == "rotate 0 0 0\nnode 1 0 none model\n");
	CHECK(changed == std::set<std::pair<bool, std::uint64_t>>{{false, 1}});
	// the file of the surroundings alone keeps it in its last run
	world_source::package surroundings;
	surroundings.runs = {package.runs[1], package.runs[2]};
	surroundings.layers = {"map/c.scm"};
	changed.clear();
	REQUIRE(world_source_editor::SetLayerText(surroundings, "map/c.scm", world_source_editor::LayerText(surroundings, "map/c.scm") + "node 2 0 Added track\n", changed).empty());
	CHECK(surroundings.runs[0].text == "rotate 0 0 0\nnode 1 0 none model\nrotate 0 45 0\nnode 2 0 Added track\n");
}

TEST_CASE("the stored files aren't pruned while a package holds files of maps no index of a scenario lists") {
	test::scratch_folder const folder{"world_source_editor_prune_unlisted"};
	migrate(folder);
	world_source::write_counts counts;
	REQUIRE(world_source::StoreFile(world_source::StoredFileName(folder.path(), folder.path() + "tpl/pole.inc"), "tpl/pole.inc", "node\n", counts).empty());
	scenario_index::Index index;
	index.scenario = "main.scn";
	index.stored = std::vector<std::string>{"tpl/pole.inc"};
	REQUIRE(scenario_index::Write(scenario_index::FileName(folder.path(), "main.scn"), index).empty());
	std::vector<std::filesystem::path> unread;
	CHECK_FALSE(world_source_editor::UnreadStoredFiles(folder.path(), unread).empty());
	// the files the packages hold, as the compile lists them
	std::string error;
	for (auto const &packagefolder : world_source_patch::ScenarioPackages(folder.path(), scenario_text(folder), error)) {
		world_source::package header;
		REQUIRE(world_source::read_header(packagefolder, header));
		for (auto const &file : header.files)
			index.held.push_back(file.substr(folder.path().size()));
	}
	REQUIRE(index.held.size() >= 2);
	REQUIRE(scenario_index::Write(scenario_index::FileName(folder.path(), "main.scn"), index).empty());
	CHECK(world_source_editor::UnreadStoredFiles(folder.path(), unread).empty());
	CHECK(unread.empty());
}

TEST_CASE("a file of a map with no line end after its last statement has that statement once in the package") {
	// the include of such a file closes with the last token of its last statement, before the statement is copied: its tail went into
	// the package ahead of the statement, so that the statement was read twice from the package (21.12.2026, a second car on the road)
	test::scratch_folder const folder{"world_source_no_final_line_end"};
	folder.write("map/a.scm", "node 900 0 A1 model 1 2 3 none 3 endmodel\nnode 900 0 A2 model 4 5 6 none 3 endmodel");
	folder.write("map/b.scm", "node 900 0 B1 model 7 8 9 none 3 endmodel\r\nnode 900 0 B2 model 7 8 10 none 3 endmodel");
	folder.write("map/c.scm", "node 900 0 C1 model 11 12 13 none 3 endmodel\n// the end\nnode 900 0 C2 model 14 15 16 none 3 endmodel");
	// a in the middle of a run, b (with its lines ended by \r\n) and c at its end; the run followed by a statement of the scenario, or
	// at the end of the scenario, which has a line end after it or not
	folder.write("main.scn", "include map/a.scm end\r\ninclude map/b.scm end\r\ninclude map/c.scm end\r\nnode 500 0 Last track 0 0 0 Rail none endtrack\r\n");
	folder.write("last.scn", "include map/a.scm end\r\ninclude map/b.scm end\r\ninclude map/c.scm end\r\n");
	folder.write("eof.scn", "include map/a.scm end\r\ninclude map/b.scm end\r\ninclude map/c.scm end");
	std::map<std::string, load, std::less<>> recorded;
	world_logic_cache::load_settings const settings{};
	for (std::string const scenario : {"main.scn", "last.scn", "eof.scn"}) {
		CAPTURE(scenario);
		world_source::split_result result;
		recorded[scenario] = record_and_split(folder, result, false, scenario);
		REQUIRE(result.packages.size() == 1);
		std::string text;
		for (auto const &run : result.packages.front().runs)
			text += run.text;
		for (std::string_view const name : {"A2 ", "B2 ", "C2 "}) {
			CAPTURE(name);
			std::size_t count{0};
			for (auto at{text.find(name)}; at != std::string::npos; at = text.find(name, at + 1))
				++count;
			CHECK(count == 1);
		}
		write_current(folder, result, settings);
	}
	remove_maps(folder, {"map/a.scm", "map/b.scm", "map/c.scm"});
	for (std::string const scenario : {"main.scn", "last.scn", "eof.scn"}) {
		CAPTURE(scenario);
		std::vector<std::string> substituted;
		CHECK(read_with_packages(folder, settings, true, substituted, scenario).transcript == recorded[scenario].transcript);
		CHECK(substituted == std::vector<std::string>{folder.path() + "map/a.scm"});
	}
}

TEST_CASE("a scenario is read from packages by default only where it includes a file with a package it can read") {
	test::scratch_folder const folder{"world_source_includes_packages"};
	write_scenery(folder);
	std::string scenario;
	REQUIRE(read_file(folder.path("main.scn"), scenario));
	// another scenario of the same map, with other directives after its first include
	std::string const other{"include map/a.scm end\ninclude map/b.scm end\nFirstInit\n"};
	// no folder of the packages at all
	CHECK_FALSE(world_source::IncludesPackages(folder.path(), scenario));
	// an empty folder named as a package isn't one
	std::filesystem::create_directories(folder.path("source/map/a.0123abcd.eu07"));
	CHECK_FALSE(world_source::IncludesPackages(folder.path(), scenario));
	std::filesystem::remove_all(folder.path("source"));

	world_source::split_result result;
	record_and_split(folder, result);
	world_logic_cache::load_settings const settings{};
	write_current(folder, result, settings);
	auto const mapfolder{world_source::folder_name(folder.path(), folder.path() + "map/a.scm")};
	// named by a tag, as the packages are written
	REQUIRE(mapfolder.ends_with(".eu07"));
	std::filesystem::rename(mapfolder, mapfolder.substr(0, mapfolder.size() - 5) + ".0123abcd.eu07");

	SUBCASE("a current package of the scenario") {
		CHECK(world_source::IncludesPackages(folder.path(), scenario));
		// the line ends of another checkout
		std::string crlf;
		for (auto const character : scenario) {
			if (character == '\n')
				crlf += '\r';
			crlf += character;
		}
		CHECK(world_source::IncludesPackages(folder.path(), crlf));
	}
	SUBCASE("the packages of another scenario of the map, of another tag") {
		CHECK_FALSE(world_source::IncludesPackages(folder.path(), other));
	}
	SUBCASE("a package whose map files changed since") {
		for (auto const *name : {"map/a.scm", "map/b.scm", "map/c.scm", "map/d.scm"}) {
			std::string text;
			REQUIRE(read_file(folder.path(name), text));
			folder.write(name, text + "// edited\n");
		}
		CHECK_FALSE(world_source::IncludesPackages(folder.path(), scenario));
	}
	SUBCASE("a package whose map files are gone") {
		remove_maps(folder, {"map/a.scm", "map/b.scm", "map/c.scm", "map/d.scm"});
		CHECK(world_source::IncludesPackages(folder.path(), scenario));
		CHECK_FALSE(world_source::IncludesPackages(folder.path(), other));
	}
	SUBCASE("a package whose map files are gone, made with other settings of the load") {
		auto changed{settings};
		changed.load_traction = false;
		std::filesystem::remove_all(folder.path("source"));
		write_current(folder, result, changed);
		remove_maps(folder, {"map/a.scm", "map/b.scm", "map/c.scm", "map/d.scm"});
		CHECK_FALSE(world_source::IncludesPackages(folder.path(), scenario));
	}
}

namespace {

// a file the editor reads where it isn't there: a map from the map store, a template from the definition a record read names
bool read_map_or_noted(std::string const &Name, std::string &Bytes) {
	return read_map(Name, Bytes) || read_noted(Name, Bytes);
}

// the files of the binary form of version 6 among the files
std::size_t prefab_files(std::map<std::string, std::string, std::less<>> const &Files) {
	return static_cast<std::size_t>(std::ranges::count_if(Files, [](auto const &File) { return File.first.ends_with(".eu07") && version_of(File.second) == world_source_binary::prefab_version; }));
}

} // namespace

TEST_CASE("the editor opens packages of records with the templates gone, saves a region keeping its records, and exports the templates") {
	test::scratch_folder const folder{"world_source_editor_prefabs"};
	// no records of another load noted
	world_source_prefab::Forget();
	write_prefab_scenery(folder);
	world_source::split_result result;
	auto const recorded{record_and_split(folder, result, true)};
	for (auto &package : result.packages)
		package.binary = true;
	{
		prefabs_made const made{folder.path()};
		write_named(folder, result);
	}
	std::string pole;
	REQUIRE(read_file(folder.path("tpl/pole.inc"), pole));
	remove_maps(folder, {"map/a.scm", "map/b.scm", "tpl/pole.inc", "tpl/turn.inc", "tr/mast.inc", "tpl/base.inc"});
	auto const definitions{files_of(folder.path("source/prefabs"))};
	auto const versions{prefab_files(files_of(folder.path("source")))};
	REQUIRE(versions >= 2);

	// opened as the editor opens it, the records noted first (state_serializer::deserialize_begin()): the templates from their definitions
	world_source_prefab::Forget();
	world_source_editor::MapStore maps;
	maps.Open(folder.path(), scenario_text(folder));
	REQUIRE(maps.Holds("map/a.scm"));
	CHECK(read_as_editor(folder, maps, &read_map_or_noted).transcript == recorded.transcript);

	// a node moved, saved where the packages are written in the binary form: the templates can't be read, and the region keeps its
	// records with the definitions they named
	auto const edited{replaced(*maps.Text("map/a.scm"), "After model 1 2 3", "After model 4 2 3")};
	{
		prefabs_made const made{folder.path()};
		std::vector<std::string> written;
		REQUIRE(maps.Write({{"map/a.scm", edited}}, written).empty());
		CHECK(written.size() == 1);
	}
	CHECK(files_of(folder.path("source/prefabs")) == definitions);
	// the package saved is whole in the newest version, its regions with their instance records of version 8 as they were (read below);
	// the definitions keep theirs
	CHECK(prefab_files(files_of(folder.path("source"))) == versions);
	auto expected{recorded.transcript};
	auto const moved{std::ranges::find_if(expected, [](std::string_view const Line) { return Line.find("After") != std::string::npos; })};
	REQUIRE(moved != expected.end());
	*moved = replaced(*moved, "model 1 2 3", "model 4 2 3");
	// as the editor reads it again, and as the game reads the packages
	world_source_prefab::Forget();
	world_source_editor::MapStore again;
	again.Open(folder.path(), scenario_text(folder));
	CHECK(read_as_editor(folder, again, &read_map_or_noted).transcript == expected);
	{
		cParser::ReadStoredFiles(&read_noted);
		std::vector<std::string> substituted;
		auto const read{read_with_packages(folder, {}, true, substituted)};
		cParser::ReadStoredFiles(nullptr);
		CHECK(read.transcript == expected);
	}

	// "Export to .scn" writes a template the load read from its definition as its text
	again.NoteStored("tpl/pole.inc");
	std::size_t files{0};
	REQUIRE(again.Export("main.scn", folder.path("export"), files).empty());
	std::string exported;
	REQUIRE(read_file(folder.path("export/tpl/pole.inc"), exported));
	CHECK(exported == pole);
	world_source_prefab::Forget();
}

namespace {

// the files of the binary form of version 7 or newer (with records) among the files
std::size_t record_files(std::map<std::string, std::string, std::less<>> const &Files) {
	return static_cast<std::size_t>(std::ranges::count_if(Files, [](auto const &File) { return File.first.ends_with(".eu07") && version_of(File.second) >= world_source_binary::record_version; }));
}

// the packages written while it lives keep the events and the memory cells as records, as with world.binary.standalone
class records_made {
public:
	records_made() {
		world_source_checks::Register();
		world_source_record::MakeRecords(true);
	}
	~records_made() {
		world_source_record::MakeRecords(false);
		static_cast<void>(world_source_record::TakeCensus());
	}
	records_made(records_made const &) = delete;
	records_made &operator=(records_made const &) = delete;
};

} // namespace

TEST_CASE("the editor opens packages of records, saves a region keeping its records with the default settings, and Export to .scn writes their statements") {
	test::scratch_folder const folder{"world_source_editor_records"};
	write_binary_scenery(folder);
	folder.write("map/a.scm",
	             "//$c 1 2 3 0 0\n"
	             "// a cell\n"
	             "node -1 0 c1 memcell 0 0 0 t 1 2 none endmemcell\n"
	             "event e1 updatevalues 0.5 c1 a 1 2 endevent // after it\n"
	             "node 900 0 After model 1 2 3 none 3 endmodel\n"
	             "event e2 multiple 0 none e1 else e3 condition trackfree endevent\n");
	world_source::split_result result;
	auto const recorded{record_and_split(folder, result, true)};
	for (auto &package : result.packages)
		package.binary = true;
	{
		records_made const made;
		write_named(folder, result);
	}
	remove_maps(folder, {"map/a.scm", "map/b.scm"});
	auto const versions{record_files(files_of(folder.path("source")))};
	REQUIRE(versions >= 1);

	world_source_editor::MapStore maps;
	maps.Open(folder.path(), scenario_text(folder));
	REQUIRE(maps.Holds("map/a.scm"));
	CHECK(read_as_editor(folder, maps).transcript == recorded.transcript);

	// a node moved and saved with the default settings (world.binary.standalone off): the region keeps its records, and the editor and
	// the game read it as edited
	auto const edited{replaced(*maps.Text("map/a.scm"), "After model 1 2 3", "After model 4 2 3")};
	std::vector<std::string> written;
	REQUIRE(maps.Write({{"map/a.scm", edited}}, written).empty());
	CHECK(record_files(files_of(folder.path("source"))) == versions);
	auto expected{recorded.transcript};
	auto const moved{std::ranges::find_if(expected, [](std::string_view const Line) { return Line.find("After") != std::string::npos; })};
	REQUIRE(moved != expected.end());
	*moved = replaced(*moved, "model 1 2 3", "model 4 2 3");
	world_source_editor::MapStore again;
	again.Open(folder.path(), scenario_text(folder));
	CHECK(read_as_editor(folder, again).transcript == expected);
	std::vector<std::string> substituted;
	CHECK(read_with_packages(folder, {}, true, substituted).transcript == expected);

	// "Export to .scn" writes the statements of the records, which the game reads to the same scenery as the packages
	std::size_t files{0};
	REQUIRE(again.Export("main.scn", folder.path("export"), files).empty());
	std::string exported;
	REQUIRE(read_file(folder.path("export/map/a.scm"), exported));
	CHECK(exported.find("event e1 updatevalues 0.5 c1 a 1 2 endevent") != std::string::npos);
	CHECK(exported.find("// a cell\n") != std::string::npos);
	// the template, which is still there as a file and so isn't exported, beside the files exported
	std::filesystem::create_directories(folder.path("export/tpl"));
	std::filesystem::copy_file(folder.path("tpl/pole.inc"), folder.path("export/tpl/pole.inc"));
	cParser input{"main.scn", cParser::buffer_FILE, folder.path("export") + "/", true};
	CHECK(read_scenery(input, nullptr).transcript == expected);
}

TEST_CASE("the stored scenario holds the scenario file without the runs of its packages, and gives it back whole") {
	test::scratch_folder const folder{"world_source_stored_scenario"};
	write_scenery(folder);
	world_source::split_result result;
	auto const recorded{record_and_split(folder, result)};
	write_named(folder, result);
	std::vector<world_source::stored_run> runs;
	for (auto const &package : result.packages)
		runs.emplace_back(world_source::PackageFolder(folder.path(), package).substr(folder.path().size()), package.stands_for);
	std::string original;
	{
		std::ifstream file{folder.path("main.scn"), std::ios_base::binary};
		original.assign(std::istreambuf_iterator<char>{file}, std::istreambuf_iterator<char>{});
	}
	auto const stored{world_source::StoredFileName(folder.path(), folder.path() + "main.scn")};
	CHECK(stored == folder.path() + "source/files/main.scn.eu07");
	world_source::write_counts counts;
	REQUIRE(world_source::StoreScenario(stored, "main.scn", original, runs, counts).empty());
	CHECK(counts.written == 1);

	// the text of the maps isn't in it, only in the packages; what the scenario has itself is
	std::string packed;
	{
		std::ifstream file{stored, std::ios_base::binary};
		packed.assign(std::istreambuf_iterator<char>{file}, std::istreambuf_iterator<char>{});
	}
	std::string fields;
	REQUIRE(world_source_binary::Unpack(packed, world_source_binary::scenario_type, fields).empty());
	CHECK(fields.find("include map/a.scm end") == std::string::npos);
	CHECK(fields.find("node 500 0 Last track") != std::string::npos);

	// read back, the text of the scenario file, which loads as the file did, with the packages
	std::string text;
	REQUIRE(world_source::ReadStoredFile(stored, text));
	CHECK(text == world_source::LfLineEnds(original));
	folder.write("main.scn", text);
	std::vector<std::string> substituted;
	CHECK(read_with_packages(folder, {}, false, substituted).transcript == recorded.transcript);
	CHECK(substituted.size() == result.packages.size());

	SUBCASE("stored again the same, its file is left as it was") {
		world_source::write_counts again;
		REQUIRE(world_source::StoreScenario(stored, "main.scn", original, runs, again).empty());
		CHECK(again.kept == 1);
	}
	SUBCASE("with a package of it gone it can't be read") {
		std::filesystem::remove_all(world_source::PackageFolder(folder.path(), result.packages.front()));
		CHECK_FALSE(world_source::ReadStoredFile(stored, text));
	}
	SUBCASE("the converter's prune leaves it, though no index lists it among the files read, and it's read after") {
		scenario_index::Index index;
		index.scenario = "main.scn";
		index.stored = std::vector<std::string>{};
		for (auto const &package : result.packages)
			for (auto const &file : package.files)
				index.held.push_back(file.substr(folder.path().size()));
		REQUIRE(scenario_index::Write(scenario_index::FileName(folder.path(), "main.scn"), index).empty());
		std::size_t removed{0};
		auto const failure{world_source_editor::PruneStoredFiles(folder.path(), removed)};
		INFO(failure);
		REQUIRE(failure.empty());
		CHECK(removed == 0);
		CHECK(world_source::ReadStoredFile(stored, text));
	}
}

namespace {

// the files of the folder as they are on the disk, for world_source::StoredOnly() and the like
std::string as_named(std::string const &Path) {
	return Path;
}

// stores the scenario of the folder (main.scn) with the packages it includes and writes its index, as the compile does, and takes its
// file away: the scenario is stored only
std::string store_scenario_only(test::scratch_folder const &Folder) {
	auto const text{scenario_text(Folder)};
	std::string error;
	std::vector<world_source::stored_run> runs;
	for (auto const &packagefolder : world_source_patch::ScenarioPackages(Folder.path(), text, error)) {
		world_source::package header;
		REQUIRE(world_source::read_header(packagefolder, header));
		runs.emplace_back(packagefolder.substr(Folder.path().size()), header.stands_for);
	}
	world_source::write_counts counts;
	REQUIRE(world_source::StoreScenario(world_source::StoredFileName(Folder.path(), Folder.path() + "main.scn"), "main.scn", text, runs, counts).empty());
	auto const reader{[&Folder](std::string const &Name, std::string &Bytes) { return read_file(Folder.path(Name), Bytes); }};
	scenario_index::Index index;
	REQUIRE(scenario_index::Make("main.scn", reader, {}, nullptr, index).empty());
	index.stored = std::vector<std::string>{"tpl/pole.inc"};
	REQUIRE(scenario_index::Write(scenario_index::FileName(Folder.path(), "main.scn"), index).empty());
	std::filesystem::remove(Folder.path("main.scn"));
	return text;
}

} // namespace

TEST_CASE("a scenario is stored only with its file gone and its stored scenario there, and its text comes from either") {
	test::scratch_folder const folder{"world_source_stored_only"};
	migrate(folder);
	std::string text;
	CHECK_FALSE(world_source::StoredOnly(folder.path(), "main.scn", &as_named));
	REQUIRE(world_source::ScenarioText(folder.path(), "main.scn", &as_named, text));
	CHECK(text == scenario_text(folder));
	CHECK(world_source::StoredOnlyScenarios(folder.path(), &as_named).empty());

	auto const original{store_scenario_only(folder)};
	CHECK(world_source::StoredOnly(folder.path(), "main.scn", &as_named));
	// a starter's copy of it, as the scenario it was made of
	CHECK(world_source::StoredOnly(folder.path(), "$main.scn", &as_named));
	CHECK_FALSE(world_source::StoredOnly(folder.path(), "other.scn", &as_named));
	CHECK(world_source::StoredOnlyScenarios(folder.path(), &as_named) == std::vector<std::string>{"main.scn"});
	// eu07 -scenario-text
	text.clear();
	REQUIRE(world_source::ScenarioText(folder.path(), "main.scn", &as_named, text));
	CHECK(text == world_source::LfLineEnds(original));
	CHECK_FALSE(world_source::ScenarioText(folder.path(), "other.scn", &as_named, text));
	// the packages it has, with the text each stands for, once each
	std::vector<world_source::stored_run> runs;
	REQUIRE(world_source::StoredScenarioRuns(world_source::StoredFileName(folder.path(), folder.path() + "main.scn"), runs).empty());
	REQUIRE(runs.size() == 2);
	for (auto const &run : runs)
		CHECK(original.find(run.standsFor) != std::string::npos);

	SUBCASE("with its file back, the file wins") {
		folder.write("main.scn", original);
		CHECK_FALSE(world_source::StoredOnly(folder.path(), "main.scn", &as_named));
		CHECK(world_source::StoredOnlyScenarios(folder.path(), &as_named).empty());
	}
	SUBCASE("the //$g line of a scenario stored only places it") {
		auto const saved{Global.asCurrentSceneryPath};
		Global.asCurrentSceneryPath = folder.path();
		CHECK(georeference::MainFileGeoreference("main.scn").grid == world_geometry::SceneryGrid::none);
		folder.write("main.scn", "//$g PUWG1992 552 720\n" + original);
		auto const fromtext{georeference::MainFileGeoreference("main.scn")};
		store_scenario_only(folder);
		auto const fromstored{georeference::MainFileGeoreference("main.scn")};
		Global.asCurrentSceneryPath = saved;
		REQUIRE(fromtext.grid == world_geometry::SceneryGrid::puwg1992);
		CHECK(fromstored.grid == fromtext.grid);
		CHECK(fromstored.east == fromtext.east);
		CHECK(fromstored.north == fromtext.north);
	}
}

TEST_CASE("the editor saves a scenario stored only into its stored scenario and its index, and Export to .scn gives its text back") {
	test::scratch_folder const folder{"world_source_editor_stored_scenario"};
	auto const recorded{migrate(folder)};
	store_scenario_only(folder);
	std::string text;
	REQUIRE(world_source::ScenarioText(folder.path(), "main.scn", &as_named, text));
	world_source_editor::MapStore maps;
	maps.Open(folder.path(), text);
	REQUIRE(maps.OpenScenario("main.scn").empty());
	CHECK(maps.Holds("main.scn"));
	REQUIRE(maps.Text("main.scn") != nullptr);
	CHECK(*maps.Text("main.scn") == text);
	// read as the editor reads it, the scenario too through the store
	CHECK(read_as_editor(folder, maps).transcript == recorded.transcript);
	auto const before{files_of(folder.path("source"))};
	auto const stored{world_source::StoredFileName(folder.path(), folder.path() + "main.scn")};
	auto const indexfile{scenario_index::FileName(folder.path(), "main.scn")};

	SUBCASE("saved as it was, nothing is written") {
		std::vector<std::string> written;
		CHECK(maps.Write({{"main.scn", text}}, written).empty());
		CHECK(written.empty());
		CHECK(files_of(folder.path("source")) == before);
	}
	SUBCASE("the model of the tracks goes into the file its tracks are in, alone or with them, and stays through what is written later") {
		CHECK(maps.Model().empty());
		std::vector<std::string> written;
		maps.SetModel("model 1", "main.scn");
		CHECK(maps.ModelWaits());
		REQUIRE(maps.Write({}, written).empty());
		CHECK_FALSE(maps.ModelWaits());
		CHECK(maps.Model() == "model 1");
		CHECK(world_source::StoredModel(stored) == "model 1");
		CHECK(written.empty());
		// the text as it was, and a second one with the text in one write
		std::string back;
		REQUIRE(world_source::ReadStoredFile(stored, back));
		CHECK(back == text);
		maps.SetModel("model 2", "main.scn");
		REQUIRE(maps.Write({{"main.scn", text + "FirstInit\n"}}, written).empty());
		CHECK(world_source::StoredModel(stored) == "model 2");
		// taken back with it
		CHECK(maps.TakeBack().empty());
		CHECK(maps.Model() == "model 1");
		CHECK(world_source::StoredModel(stored) == "model 1");
		REQUIRE(world_source::ReadStoredFile(stored, back));
		CHECK(back == text);
		// a write of the text alone keeps it, and the same model again writes nothing
		REQUIRE(maps.Write({{"main.scn", text + "FirstInit\n"}}, written).empty());
		CHECK(world_source::StoredModel(stored) == "model 1");
		auto const now{files_of(folder.path("source"))};
		maps.SetModel("model 1", "main.scn");
		REQUIRE(maps.Write({}, written).empty());
		CHECK(files_of(folder.path("source")) == now);
	}
	SUBCASE("a layer made in the editor goes into a stored file, with the model of its tracks, listed in the index, taken back whole") {
		std::string const layer{"nowe/tory.scm"};
		std::string const content{"// scenery layer created in the editor\nnode -1 0 t9 track normal 100 1.435 0.2 25 20 0 flat vis 0 0 0 0 0 0 0 0 0 0 100 0 endtrack\n"};
		CHECK_FALSE(maps.Holds(layer));
		CHECK(maps.Text(layer) == nullptr);
		CHECK(maps.Beside(layer) == "source/files/nowe/tory.scm.eu07");
		// one with its text on the disk, one of a package and the scenario itself aren't kept so
		folder.write("tekst.scm", "// text\n");
		CHECK(maps.Beside("tekst.scm").empty());
		CHECK(maps.Beside("main.scn").empty());
		CHECK(maps.Beside("../obok.scm").empty());

		auto const edited{text + "include nowe/tory.scm end\n"};
		std::vector<std::string> written;
		// refused until the editor says it made it
		CHECK_FALSE(maps.Write({{layer, content}, {"main.scn", edited}}, written).empty());
		CHECK_FALSE(std::filesystem::exists(folder.path("source/files/nowe/tory.scm.eu07")));
		maps.AddFile(layer);
		// of the next write alone, so given anew with each save
		maps.SetModel("model of the layer", layer);
		REQUIRE(maps.Write({{layer, content}, {"main.scn", edited}}, written).empty());
		CHECK_FALSE(std::filesystem::exists(folder.path(layer)));
		CHECK(maps.Holds(layer));
		CHECK_FALSE(maps.Fixed(layer));
		CHECK(maps.Model() == "model of the layer");
		auto const file{folder.path("source/files/nowe/tory.scm.eu07")};
		CHECK(world_source::StoredModel(file) == "model of the layer");
		CHECK(world_source::StoredModel(stored).empty());
		std::string back;
		REQUIRE(world_source::ReadStoredFile(file, back));
		CHECK(back == content);
		// the index lists it, so that it isn't taken for one nothing reads
		scenario_index::Index index;
		REQUIRE(scenario_index::Read(indexfile, index).empty());
		REQUIRE(index.stored.has_value());
		CHECK(std::ranges::find(*index.stored, layer) != index.stored->end());
		// what the versions of the scenery keep: the layer, not there before, and the stored scenario with its index
		auto const replaced{maps.Replaced()};
		auto const kept{std::ranges::find(replaced, std::string{"source/files/nowe/tory.scm.eu07"}, [](auto const &entry) { return entry.first; })};
		REQUIRE(kept != replaced.end());
		CHECK_FALSE(kept->second.has_value());
		CHECK(std::ranges::any_of(replaced, [](auto const &entry) { return entry.first == "source/files/main.scn.eu07" && entry.second.has_value(); }));

		// opened again: read as a layer, its model with it; a change of its text alone keeps the model
		world_source_editor::MapStore again;
		again.Open(folder.path(), edited);
		REQUIRE(again.OpenScenario("main.scn").empty());
		REQUIRE(again.Text(layer) != nullptr);
		CHECK(*again.Text(layer) == content);
		CHECK(again.Holds(layer));
		CHECK(again.Model() == "model of the layer");
		REQUIRE(again.Write({{layer, content + "// more\n"}}, written).empty());
		CHECK(world_source::StoredModel(file) == "model of the layer");
		CHECK(again.TakeBack().empty());
		REQUIRE(world_source::ReadStoredFile(file, back));
		CHECK(back == content);

		// the save which made it taken back: gone, and not of the store any more
		CHECK(maps.TakeBack().empty());
		CHECK_FALSE(std::filesystem::exists(file));
		CHECK_FALSE(maps.Holds(layer));
		CHECK(maps.Model().empty());
		CHECK(*maps.Text("main.scn") == text);
	}
	SUBCASE("a file the tools keep by themselves goes into a stored file and into the export") {
		REQUIRE(maps.WriteBeside("main_obrotnice.scm", "// controls\n").empty());
		CHECK_FALSE(std::filesystem::exists(folder.path("main_obrotnice.scm")));
		std::size_t files{0};
		REQUIRE(maps.Export("main.scn", folder.path("export"), files).empty());
		std::string exported;
		REQUIRE(read_file(folder.path("export/main_obrotnice.scm"), exported));
		CHECK(exported == "// controls\n");
	}
	SUBCASE("the model of tracks of a map goes into its package, read by whoever opens it, kept by a write of the package") {
		std::vector<world_source::stored_run> runs;
		REQUIRE(world_source::StoredScenarioRuns(stored, runs).empty());
		world_source::package package;
		auto const root{folder.path() + runs.back().folder};
		REQUIRE(world_source::ReadPackage(root, package).empty());
		REQUIRE_FALSE(package.layers.empty());
		auto const layer{package.layers.front().substr(folder.path().size())};
		std::vector<std::string> written;
		maps.SetModel("model of the map", layer);
		REQUIRE(maps.Write({}, written).empty());
		CHECK(written.size() == 1);
		CHECK(world_source::StoredModel(stored).empty());
		world_source::package now;
		REQUIRE(world_source::ReadPackage(root, now).empty());
		CHECK(now.model == "model of the map");
		CHECK(now.runs.size() == package.runs.size());
		REQUIRE(world_source::write(root, now).empty());
		world_source_editor::MapStore again;
		again.Open(folder.path(), text);
		CHECK(again.Model() == "model of the map");
		CHECK(maps.TakeBack().empty());
		CHECK(maps.Model().empty());
	}
	SUBCASE("a trainset added goes into the stored scenario and its index, the packages stay, and the export gives the text") {
		auto const edited{text + "trainset T1 Track_A 0 0\nnode -1 0 V1 dynamic pkp/wagon none wagon 0 nobody 3 0 enddynamic\nendtrainset\n"};
		std::vector<std::string> written;
		REQUIRE(maps.Write({{"main.scn", edited}}, written).empty());
		CHECK(written.empty());
		CHECK(*maps.Text("main.scn") == edited);
		std::string back;
		REQUIRE(world_source::ReadStoredFile(stored, back));
		CHECK(back == edited);
		// of version 5 before, in the newest version now
		CHECK(version_of(before.at("files/main.scn.eu07")) == world_source_binary::first_version);
		CHECK(version_of(files_of(folder.path("source")).at("files/main.scn.eu07")) == world_source_binary::NewestVersion(world_source_binary::scenario_type));
		// the stored scenario, its index and the copy of the stored scenario before the first save
		CHECK(changed_files(before, files_of(folder.path("source"))) == std::vector<std::string>{"files/main.scn.eu07", "files/main.scn.eu07.bak", "main.scenario.eu07"});
		CHECK(files_of(folder.path("source")).at("files/main.scn.eu07.bak") == before.at("files/main.scn.eu07"));
		scenario_index::Index index;
		REQUIRE(scenario_index::Read(indexfile, index).empty());
		REQUIRE(index.trainsets.size() == 1);
		CHECK(index.trainsets.front().name == "t1");
		CHECK(index.trainsets.front().file == "main.scn");
		CHECK(index.stored == std::optional<std::vector<std::string>>{std::vector<std::string>{"tpl/pole.inc"}});
		std::size_t files{0};
		REQUIRE(maps.Export("main.scn", folder.path("export"), files).empty());
		std::string exported;
		REQUIRE(read_file(folder.path("export/main.scn"), exported));
		CHECK(exported == edited);
		// and taken back, byte for byte; the copy stays
		CHECK(maps.TakeBack().empty());
		CHECK(changed_files(before, files_of(folder.path("source"))) == std::vector<std::string>{"files/main.scn.eu07.bak"});
		CHECK(*maps.Text("main.scn") == text);
	}
	SUBCASE("with the default settings the save keeps it binary: its statements as records (the newest version), its index of the binary form") {
		world_source_checks::Register();
		REQUIRE_FALSE(world_source_record::Making());
		auto const edited{text + "trainset T1 Track_A 0 0\n//$o a train\nnode -1 0 V1 dynamic pkp/wagon none wagon 0 nobody 3 0 enddynamic\nendtrainset\n"};
		std::vector<std::string> written;
		REQUIRE(maps.Write({{"main.scn", edited}}, written).empty());
		static_cast<void>(world_source_record::TakeCensus());
		auto const files{files_of(folder.path("source"))};
		CHECK(version_of(files.at("files/main.scn.eu07")) == world_source_binary::NewestVersion(world_source_binary::scenario_type));
		// the newest version of a stored scenario, which the editors show
		CHECK(world_source_binary::NewestVersion(world_source_binary::scenario_type) == world_source_binary::prefab_record_version);
		CHECK(world_source_binary::IsKind(files.at("main.scenario.eu07"), world_source_binary::index_type));
		std::string fields;
		REQUIRE(world_source_binary::Unpack(files.at("files/main.scn.eu07"), world_source_binary::scenario_type, fields).empty());
		CHECK(fields.find("trainset") == std::string::npos);
		std::string back;
		REQUIRE(world_source::ReadStoredFile(stored, back));
		CHECK(back == edited);
		// and saved again, it stays so
		REQUIRE(maps.Write({{"main.scn", edited + "FirstInit\n"}}, written).empty());
		static_cast<void>(world_source_record::TakeCensus());
		CHECK(version_of(files_of(folder.path("source")).at("files/main.scn.eu07")) == world_source_binary::NewestVersion(world_source_binary::scenario_type));
	}
	SUBCASE("two saves in a row: the second goes on from the first, the copy is made once") {
		auto const first{text + "trainset T1 Track_A 0 0\nnode -1 0 V1 dynamic pkp/wagon none wagon 0 nobody 3 0 enddynamic\nendtrainset\n"};
		auto const second{first + "trainset T2 Track_A 0 0\nnode -1 0 V2 dynamic pkp/wagon none wagon 0 nobody 3 0 enddynamic\nendtrainset\n"};
		std::vector<std::string> written;
		REQUIRE(maps.Write({{"main.scn", first}}, written).empty());
		REQUIRE(maps.Write({{"main.scn", second}}, written).empty());
		std::string back;
		REQUIRE(world_source::ReadStoredFile(stored, back));
		CHECK(back == second);
		CHECK(files_of(folder.path("source")).at("files/main.scn.eu07.bak") == before.at("files/main.scn.eu07"));
		scenario_index::Index index;
		REQUIRE(scenario_index::Read(indexfile, index).empty());
		CHECK(index.trainsets.size() == 2);
	}
	SUBCASE("two saves of statements whose records write them otherwise (time 08:05, two spaces): the second isn't refused") {
		world_source_checks::Register();
		auto const first{text + "time 08:05  0:00 0:00 endtime\ntrainset T1 Track_A 0 0\nnode -1 0 V1 dynamic pkp/wagon none wagon 0  nobody 3 0 enddynamic\nendtrainset\n"};
		auto const second{first + "trainset T2 Track_A 0 0\nnode -1 0 V2 dynamic pkp/wagon none wagon 0 nobody 3 0 enddynamic\nendtrainset\n"};
		std::vector<std::string> written;
		REQUIRE(maps.Write({{"main.scn", first}}, written).empty());
		std::string back;
		REQUIRE(world_source::ReadStoredFile(stored, back));
		// the records' own form: the disk holds another text than the editor's
		CHECK(back.find("time 8:05 0:00 0:00 endtime") != std::string::npos);
		CHECK(back != first);
		CHECK(maps.Write({{"main.scn", second}}, written).empty());
		REQUIRE(world_source::ReadStoredFile(stored, back));
		CHECK(back.find("V2") != std::string::npos);
		// taken back to the first save, a save from there isn't refused either
		CHECK(maps.TakeBack().empty());
		CHECK(maps.Write({{"main.scn", second + "FirstInit\n"}}, written).empty());
		// nor after taking that save back
		CHECK(maps.TakeBack().empty());
		CHECK(maps.Write({{"main.scn", first + "FirstInit\n"}}, written).empty());
		static_cast<void>(world_source_record::TakeCensus());
	}
	SUBCASE("a stored file read in the session is listed by the index with those before") {
		maps.NoteStored("tpl/lamp.inc");
		maps.NoteStored("TPL/Pole.inc");
		std::vector<std::string> written;
		REQUIRE(maps.Write({{"main.scn", text + "trainset T1 Track_A 0 0\nnode -1 0 V1 dynamic pkp/wagon none wagon 0 nobody 3 0 enddynamic\nendtrainset\n"}}, written).empty());
		scenario_index::Index index;
		REQUIRE(scenario_index::Read(indexfile, index).empty());
		CHECK(index.stored == std::optional<std::vector<std::string>>{std::vector<std::string>{"tpl/pole.inc", "tpl/lamp.inc"}});
	}
	SUBCASE("with its file back, nothing is written") {
		folder.write("main.scn", text);
		auto const now{files_of(folder.path("source"))};
		std::vector<std::string> written;
		auto const a{*maps.Text("map/a.scm")};
		CHECK_FALSE(maps.Write({{"map/a.scm", replaced(a, "Wire_2 model 1 2 3", "Wire_2 model 4 2 3")}, {"main.scn", text + "\n"}}, written).empty());
		CHECK(written.empty());
		CHECK(files_of(folder.path("source")) == now);
	}
	SUBCASE("with its stored scenario changed outside of the editor, nothing is written") {
		std::vector<world_source::stored_run> runs;
		REQUIRE(world_source::StoredScenarioRuns(stored, runs).empty());
		world_source::write_counts counts;
		REQUIRE(world_source::StoreScenario(stored, "main.scn", text + "// another\n", runs, counts).empty());
		auto const now{files_of(folder.path("source"))};
		std::vector<std::string> written;
		CHECK_FALSE(maps.Write({{"main.scn", text + "\n"}}, written).empty());
		CHECK(files_of(folder.path("source")) == now);
	}
	SUBCASE("an index that can't be written puts the stored scenario back") {
		std::filesystem::create_directory(indexfile + ".tmp");
		std::vector<std::string> written;
		CHECK_FALSE(maps.Write({{"main.scn", text + "trainset T1 Track_A 0 0\nnode -1 0 V1 dynamic pkp/wagon none wagon 0 nobody 3 0 enddynamic\nendtrainset\n"}}, written).empty());
		CHECK(files_of(folder.path("source")).at("files/main.scn.eu07") == before.at("files/main.scn.eu07"));
		CHECK(files_of(folder.path("source")).at("main.scenario.eu07") == before.at("main.scenario.eu07"));
		CHECK(*maps.Text("main.scn") == text);
		std::filesystem::remove(indexfile + ".tmp");
	}
	SUBCASE("a node of a map and the scenario saved at once, the scenery loads as edited") {
		auto const a{*maps.Text("map/a.scm")};
		auto const edited{text + "node 500 0 More track 0 0 0 Rail none endtrack\n"};
		std::vector<std::string> written;
		REQUIRE(maps.Write({{"map/a.scm", replaced(a, "Wire_2 model 1 2 3", "Wire_2 model 4 2 3")}, {"main.scn", edited}}, written).empty());
		CHECK(written.size() == 1);
		world_source_editor::MapStore again;
		std::string reread;
		REQUIRE(world_source::ScenarioText(folder.path(), "main.scn", &as_named, reread));
		CHECK(reread == edited);
		again.Open(folder.path(), reread);
		REQUIRE(again.OpenScenario("main.scn").empty());
		auto const transcript{read_as_editor(folder, again).transcript};
		CHECK(std::ranges::any_of(transcript, [](std::string_view const Line) { return Line.find("Wire_2") != std::string::npos && Line.find("model 4 2 3") != std::string::npos; }));
		CHECK(std::ranges::any_of(transcript, [](std::string_view const Line) { return Line.find("More") != std::string::npos; }));
	}
	SUBCASE("a scenario whose includes of a package changed is refused") {
		CHECK_FALSE(maps.CheckScenario(replaced(text, "include map/a.scm end\n", "")).empty());
	}
}

TEST_CASE("the repository of a scenery tracks the stored scenario and the index of a scenario stored only") {
	test::scratch_folder const folder{"world_source_stored_files_tracked"};
	migrate(folder);
	CHECK(world_source_editor::StoredScenarioFiles(folder.path(), "main.scn", &as_named).empty());
	auto const original{store_scenario_only(folder)};
	CHECK(world_source_editor::StoredScenarioFiles(folder.path(), "main.scn", &as_named) == std::vector<std::string>{"source/files/main.scn.eu07", "source/main.scenario.eu07"});
	// a starter's copy is a file of its own
	folder.write("$main.scn", original);
	CHECK(world_source_editor::StoredScenarioFiles(folder.path(), "$main.scn", &as_named).empty());
}

TEST_CASE("a stored file of version 8 holds the directives of templates as instance records, and a template the records of its body with slots") {
	test::scratch_folder const folder{"world_source_stored_file_8"};
	world_source_checks::Register();
	folder.write("tr/mast.inc", "node 300 0 (p1) model 0 0 0 Mast.dds 1 endmodel\n");
	std::string const map{"// the masts\ninclude tr/mast.inc M1 end\nnode 900 0 After model 1 2 3 none 3 endmodel\n"};
	auto const stored{folder.path("source/files/map.ctr.eu07")};
	world_source::write_counts counts;
	{
		prefabs_made const made{folder.path()};
		REQUIRE(world_source::StoreFile(stored, "map.ctr", map, counts, world_source::StoredRecords::made).empty());
	}
	CHECK(world_source_binary::FileHeaderVersion(std::filesystem::path{stored}, world_source_binary::file_type) == std::optional{world_source_binary::prefab_record_version});
	// read back: the directive byte for byte, and the template noted, so that the parser reads it from its definition
	world_source_prefab::Forget();
	std::string back;
	REQUIRE(world_source::ReadStoredFile(stored, back));
	CHECK(back == map);
	CHECK(world_source_prefab::Noted("tr/mast.inc").has_value());
	world_source_prefab::Forget();
	// the texts it holds as text (eu07-package scan): the instance record of the directive passed over
	std::string packed;
	REQUIRE(world_source::ReadBytes(stored, packed));
	std::vector<std::string> texts;
	REQUIRE(world_source::HeldTexts(packed, texts).empty());
	CHECK_FALSE(texts.empty());
	CHECK(std::ranges::none_of(texts, [](std::string const &text) { return text.find("include") != std::string::npos; }));
	// without the definitions made: version 7, the directive a record of its words
	REQUIRE(world_source::StoreFile(stored, "map.ctr", map, counts, world_source::StoredRecords::made).empty());
	CHECK(world_source_binary::FileHeaderVersion(std::filesystem::path{stored}, world_source_binary::file_type) == std::optional{world_source_binary::record_version});

	// a template: its memory cell with the parameters in its place a record with slots, which the text keeps as (pN)
	std::string const cell{"node -1 0 (p1)_sem_mem memcell (p2) (p3) (p4) SetVelocity 0.0 0.0 none endmemcell\n"};
	auto const kept{folder.path("source/files/ss5.inc.eu07")};
	REQUIRE(world_source::StoreFile(kept, "ss5.inc", cell, counts, world_source::StoredRecords::made).empty());
	CHECK(world_source_binary::FileHeaderVersion(std::filesystem::path{kept}, world_source_binary::file_type) == std::optional{world_source_binary::prefab_record_version});
	REQUIRE(world_source::ReadStoredFile(kept, back));
	CHECK(back == "node -1 0 (p1)_sem_mem memcell (p2) (p3) (p4) SetVelocity 0 0 none endmemcell\n");
	static_cast<void>(world_source_record::TakeCensus());
	static_cast<void>(world_source_prefab::TakeCensus());
}
