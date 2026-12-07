#include "stdafx.h"
#include "doctest.h"
#include "scratch.h"
#include "utilities/parser.h"
#include "utilities/parsertape.h"
#include "world/worldsource.h"

#include <format>
#include <fstream>
#include <iterator>
#include <map>
#include <stack>
#include <string>
#include <vector>

// the source of the world format (world/worldsource.h): the maps of a scenario recorded on its tape are split into their packages,
// copied from their files, and read in place of their includes they give the reader the same statements with the same
// transformations (docs/world-format-eu07.md, section 13, the source in the syntax of .scn)

namespace {

// the transformations as the scenery loader keeps them: a stack of origins summed up, and the rotation
struct transformations {
	std::stack<glm::dvec3> offset;
	glm::vec3 rotation{0.0f};

	world_logic_cache::context context() const {
		world_logic_cache::context result;
		result.has_offset = false == offset.empty();
		if (result.has_offset) {
			result.offset_x = offset.top().x;
			result.offset_y = offset.top().y;
			result.offset_z = offset.top().z;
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

// a statement of the small grammar of the test: a transformation, or a node read up to its end keyword. returns what it made of the
// surroundings
world_source::statement_surroundings read_statement(cParser &Input, std::string const &Keyword, transformations &Location, std::vector<std::string> &Transcript) {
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
	if (Keyword == "rotate") {
		Input.getTokens(3);
		Input >> Location.rotation.x >> Location.rotation.y >> Location.rotation.z;
		return {};
	}
	auto line{std::format("{} [{}]", Keyword, std::string{Input.headerText(3)})};
	std::vector<std::string> tokens;
	while (true) {
		auto const token{Input.getToken<std::string>()};
		if (token.empty())
			break;
		line += " " + token;
		tokens.push_back(token);
		if (token.starts_with("end"))
			break;
	}
	auto const context{Location.context()};
	Transcript.push_back(std::format("{} | at {} {} {} turned {} | main line {}", line, context.offset_x, context.offset_y, context.offset_z, context.rotation_y, Input.LineMain()));
	return Keyword == "node" ? surroundings_of(tokens, context) : world_source::statement_surroundings{};
}

// reads the scenery, recording its tape when one is given and noting its statements as the loader does, the nodes in two regions
// one after the other
load read_scenery(cParser &Input, parser_tape::writer *Tape) {
	load result;
	transformations location;
	auto start{Tape != nullptr ? Tape->position() : 0};
	auto startstate{Tape != nullptr ? Tape->last_state() : parser_tape::state{}};
	std::size_t nodes{0};
	auto keyword{Input.getToken<std::string>()};
	while (false == keyword.empty()) {
		auto const context{location.context()};
		auto const before{result.transcript.size()};
		auto const made{read_statement(Input, keyword, location, result.transcript)};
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

bool read_file(std::string const &Name, std::string &Bytes) {
	std::ifstream file{Name, std::ios_base::binary};
	if (false == file.is_open())
		return false;
	Bytes.assign(std::istreambuf_iterator<char>{file}, std::istreambuf_iterator<char>{});
	return true;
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
	// the run of a, the template, b and the empty template; d stands alone. the template on its own brings nothing a package would
	// hold, and c is read inside an origin of the scenario
	REQUIRE(result.packages.size() == 2);
	REQUIRE(result.skipped.size() == 2);
	CHECK(result.skipped[0].first == folder.path() + "tpl/pole.inc");
	CHECK(result.skipped[0].second.find("only templates") != std::string::npos);
	CHECK(result.skipped[1].first == folder.path() + "map/c.scm");
	CHECK(result.skipped[1].second.find("origin") != std::string::npos);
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
	CHECK(result.packages[1].file == folder.path() + "map/d.scm");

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
		REQUIRE(world_source::write(world_source::folder_name(folder.path(), package.file), package).empty());
	}
	std::map<std::string, int> substituted;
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
	CHECK(substituted == std::map<std::string, int>{{folder.path() + "map/a.scm", 1}, {folder.path() + "map/d.scm", 1}});
}

TEST_CASE("a map with a comment like the mark of the runs gets no package") {
	test::scratch_folder const folder{"world_source_mark"};
	folder.write("main.scn", "include map/e.scm end\n");
	folder.write("map/e.scm", "//$x 3 a comment which looks like the mark of a run\nnode 900 0 E1 model 1 2 3 none 3 endmodel\n");
	parser_tape::writer tape;
	load recorded;
	{
		cParser input{"main.scn", cParser::buffer_FILE, folder.path(), true};
		input.startRecording(tape);
		recorded = read_scenery(input, &tape);
	}
	auto const files{tape.files()};
	auto const bytes{tape.finish()};
	world_source::split_result result;
	REQUIRE(world_source::split(bytes, files, recorded.table, read_file, result).empty());
	CHECK(result.packages.empty());
	REQUIRE(result.skipped.size() == 1);
	CHECK(result.skipped[0].second.find("//$x") != std::string::npos);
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
