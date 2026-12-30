#include "stdafx.h"
#include "doctest.h"
#include "scratch.h"
#include "utilities/parser.h"
#include "utilities/parsertape.h"
#include "utilities/utilities.h"
#include "world/worldlogiccache.h"
#include "world/worldsource.h"
#include "world/worldsourcepatch.h"

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <filesystem>
#include <format>
#include <fstream>
#include <functional>
#include <iterator>
#include <map>
#include <optional>
#include <stack>
#include <string>
#include <string_view>
#include <vector>

// the packages of the source of the world format patched after an edit of numbers and comments (world/worldsourcepatch.h): the package
// patched is the one a split of the edited text writes, byte for byte but for its key, or the patch is refused and the package stays
// as it was

namespace {

// what the loader of the test made of the scenario: the tape, its files, the statements and what each made of the surroundings
struct Recorded {
	std::string tape;
	std::vector<std::string> files;
	std::vector<std::size_t> includes;
	world_logic_cache::statement_table table;
	std::vector<world_source::statement_surroundings> surroundings;
};

// the transformations as the loader keeps them: the origins summed up, and the rotation
struct Transformations {
	std::stack<glm::dvec3> offset;
	glm::vec3 rotation{0.0f};

	world_logic_cache::context Context() const {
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

// a node read as the loader of the test reads it: its tokens up to its end keyword, and its region and what it made of the
// surroundings, as the loader notes them. a model or a track is placed at its first point, moved by the origin; a model with no
// name and a range which isn't infinite (negative) is an instance of the surroundings; triangles are geometry, in the tile of the origin
void readNode(cParser &input, world_logic_cache::context const &context, world_logic_cache::statement &item, world_source::statement_surroundings &made) {
	static_cast<void>(input.headerText(4));
	std::vector<std::string> tokens;
	for (auto token{input.getToken<std::string>()}; false == token.empty(); token = input.getToken<std::string>()) {
		tokens.push_back(token);
		if (token.starts_with("end"))
			break;
	}
	if (tokens.size() >= 7 && (tokens[3] == "model" || tokens[3] == "track")) {
		auto const x{std::stod(tokens[4]) + context.offset_x};
		auto const z{std::stod(tokens[6]) + context.offset_z};
		item.region = world_logic_cache::statement_region(x, z);
		if (tokens[2] == "none" && tokens[3] == "model" && std::stod(tokens[0]) >= 0.0)
			made = {world_source::surroundings_part::instance, world_source::surroundings_tile(x, z)};
	}
	else if (tokens.size() >= 4 && tokens[3] == "triangles" && context.has_offset)
		made = {world_source::surroundings_part::geometry, world_source::surroundings_tile(context.offset_x, context.offset_z)};
}

void readTransformation(cParser &input, std::string_view const keyword, Transformations &location) {
	if (keyword == "origin") {
		glm::dvec3 offset;
		input.getTokens(3);
		input >> offset.x >> offset.y >> offset.z;
		location.offset.emplace(offset + (location.offset.empty() ? glm::dvec3{} : location.offset.top()));
	}
	else if (keyword == "endorigin")
		location.offset.pop();
	else if (keyword == "rotate") {
		input.getTokens(3);
		input >> location.rotation.x >> location.rotation.y >> location.rotation.z;
	}
}

// records main.scn of the folder as the loader of the test reads it
Recorded record(test::scratch_folder const &folder) {
	Recorded result;
	parser_tape::writer tape;
	{
		cParser input{"main.scn", cParser::buffer_FILE, folder.path(), true};
		input.startRecording(tape);
		Transformations location;
		auto start{tape.position()};
		auto startstate{tape.last_state()};
		auto keyword{input.getToken<std::string>()};
		while (false == keyword.empty()) {
			world_logic_cache::statement item;
			item.offset = start;
			item.start = startstate;
			item.context = result.table.context_index(location.Context());
			world_source::statement_surroundings made;
			if (keyword == "node")
				readNode(input, location.Context(), item, made);
			else
				readTransformation(input, keyword, location);
			result.table.statements.push_back(item);
			result.surroundings.push_back(made);
			start = tape.position();
			startstate = tape.last_state();
			keyword = input.getToken<std::string>();
		}
	}
	result.files = tape.files();
	result.includes = tape.includes();
	result.tape = tape.finish();
	return result;
}

// in the case the file has on a case-sensitive file system, as the game reads the files of the scenery for the split
bool readFile(std::string const &name, std::string &bytes) {
	std::ifstream file{FileOnDisk(name), std::ios_base::binary};
	if (false == file.is_open())
		return false;
	bytes.assign(std::istreambuf_iterator<char>{file}, std::istreambuf_iterator<char>{});
	return true;
}

world_logic_cache::load_settings const settings;

// the packages a full build writes of main.scn of the folder: split with the keys of their runs, stamped
std::vector<world_source::package> build(test::scratch_folder const &folder) {
	auto const recorded{record(folder)};
	world_source::earlier_packages earlier;
	earlier.engine = 0x5eed;
	earlier.includes = recorded.includes;
	world_source::split_result result;
	REQUIRE(world_source::split(recorded.tape, recorded.files, recorded.table, readFile, result, recorded.surroundings, &earlier).empty());
	for (auto &package : result.packages) {
		package.stamps = world_logic_cache::stamp_files(package.files);
		package.source = world_logic_cache::source_hash(package.files, package.stamps, settings);
	}
	return result.packages;
}

// the bytes of each file of the package written into the folder, by its name in the folder
std::map<std::string, std::string, std::less<>> written(std::filesystem::path const &folder, world_source::package const &package) {
	std::filesystem::remove_all(folder);
	REQUIRE(world_source::write(folder.string(), package).empty());
	std::map<std::string, std::string, std::less<>> result;
	for (auto const &entry : std::filesystem::recursive_directory_iterator{folder}) {
		if (false == entry.is_regular_file())
			continue;
		std::string bytes;
		REQUIRE(readFile(entry.path().string(), bytes));
		result.try_emplace(std::filesystem::relative(entry.path(), folder).generic_string(), std::move(bytes));
	}
	return result;
}

// a scenery of two maps: models of the logic and of the surroundings, a track, the editor's marks, a nested include, template
// instances of a tree with parameters, and transformations
void writeScenery(test::scratch_folder const &folder) {
	folder.write("main.scn",
		"// the scenario\r\n"
		"//$c 1 2 3 0 0\r\n"
		"include map/a.scm end\r\n"
		"// between the includes\r\n"
		"include;tpl/tree.inc;tex/oak;612.5;0;640.25;0;15;6;end //Plants\r\n"
		"// ahead of b\r\n"
		"include map/b.scm end\r\n"
		"node 500 0 Last track 0 0 0 Rail none endtrack\r\n"
		"FirstInit\r\n");
	folder.write("map/a.scm",
		"\xEF\xBB\xBF// the map\r\n"
		"node 900 0 Signal_1 model 300.5 1.0 400.25 sem.t3d none endmodel\r\n"
		"node 900 0 none model 500.125 0.0 520.5 dom.t3d none endmodel // a house\r\n"
		"//$o some editor data\r\n"
		"node 900 0 none model 530 0.0 525 dom.t3d none endmodel\r\n"
		"node 1000 0 Track_1 track\r\n"
		"    100.0 0.0 200.0 0.0 //point 1\r\n"
		"    150.0 0.0 260.0 0.0 //point 2\r\n"
		"    endtrack\r\n"
		"node 1000 0 Track_2 track\r\n"
		"    150.0 0.0 260.0 0.0 //point 2\r\n"
		"    210.0 0.0 330.0 0.0\r\n"
		"    endtrack\r\n"
		"include map/nested/n.scm end\r\n"
		"origin 50 0 50\r\n"
		"node 900 0 Pole_1 model 10 0 20 pole.t3d none endmodel\r\n"
		"endorigin\r\n"
		"node 900 0 Twin model 700 0 700 twin.t3d none endmodel\r\n"
		"//$k kilometrage\r\n");
	folder.write("map/nested/n.scm",
		"// nested\r\n"
		"node 900 0 none model 610 0.0 590 shed.t3d none endmodel\r\n"
		"node 900 0 Nested_1 model 620 0.0 595 shed.t3d none endmodel\r\n");
	folder.write("map/b.scm",
		"include;tpl/tree.inc;tex/birch;520.5;0;530.75;0;12;5;end //Plants\r\n"
		"node 900 0 B_1 model 800 0 810 b.t3d none endmodel\r\n");
	folder.write("tpl/tree.inc",
		"origin (p2) (p3) (p4)\r\n"
		"rotate 0 (p5) 0\r\n"
		"node -1 0 none triangles (p1)\r\n"
		"(p7) (p6) 0 end\r\n"
		"-(p7) 0 0 end\r\n"
		"0 (p6) (p7) endtri\r\n"
		"rotate 0 0 0\r\n"
		"endorigin\r\n");
}

// an edit of a file of the folder as the editor saves it: the text found once in the file replaced
struct EditMaker {
	static constexpr std::size_t onlyOne{static_cast<std::size_t>(-1)};
	test::scratch_folder const &folder;
	std::vector<world_source_patch::EditedFile> files;

	// Find: the text replaced, found once in the file (empty for an insertion at the end); Placement: where the statement is after it
	void Replace(std::string const &name, std::string const &find, std::string const &text, std::optional<glm::dvec2> const placement = std::nullopt) {
		ReplaceNth(name, find, onlyOne, text, placement);
	}
	// as Replace(), the text found as many times ahead as Nth; onlyOne: found once in the file
	void ReplaceNth(std::string const &name, std::string_view const find, std::size_t const nth, std::string const &text, std::optional<glm::dvec2> const placement) {
		auto const path{folder.path() + name};
		auto *file{Find(path)};
		if (file == nullptr) {
			file = &files.emplace_back();
			file->file = path;
			REQUIRE(readFile(path, file->before));
		}
		std::string current;
		REQUIRE(readFile(path, current));
		auto at{find.empty() ? current.size() : current.find(find)};
		std::size_t skipped{0};
		while (nth != onlyOne && skipped < nth && at != std::string::npos) {
			at = current.find(find, at + 1);
			++skipped;
		}
		REQUIRE(at != std::string::npos);
		REQUIRE((find.empty() || nth != onlyOne || current.find(find, at + 1) == std::string::npos));
		// the place in the text before the edits of the file: the edits ahead moved it
		auto offset{static_cast<std::int64_t>(at)};
		for (auto const &edit : file->edits)
			offset -= static_cast<std::int64_t>(edit.text.size()) - (edit.end - edit.begin);
		file->edits.emplace_back(offset, offset + static_cast<std::int64_t>(find.size()), text, placement);
		current.replace(at, find.size(), text);
		folder.write(name, current);
		file->stamp = world_logic_cache::stamp_files({path}).front();
	}
	world_source_patch::EditedFile *Find(std::string_view const path) {
		for (auto &file : files) {
			if (file.file == path)
				return &file;
		}
		return nullptr;
	}
};

// the packages of the scenery as written before, read back from their folders
std::vector<world_source::package> readBack(test::scratch_folder const &folder, std::vector<world_source::package> const &packages) {
	std::vector<world_source::package> result;
	for (auto const &package : packages) {
		auto const name{folder.path(std::format("earlier/{}", result.size()))};
		std::filesystem::remove_all(name);
		REQUIRE(world_source::write(name, package).empty());
		auto &read{result.emplace_back()};
		REQUIRE(world_source::ReadPackage(name, read).empty());
		read.file = package.file;
	}
	return result;
}

// patches the packages written before the edits; returns the reason of the first refusal, empty if all were patched. Changed: how many
// had to be written anew
std::string patchAll(std::vector<world_source::package> &packages, EditMaker const &edits, test::scratch_folder const &folder, int &changed, world_logic_cache::load_settings const &with = settings) {
	changed = 0;
	for (auto &package : packages) {
		auto const before{package};
		world_source_patch::PackageChange change;
		if (auto const failure{world_source_patch::PatchPackage(package, edits.files, folder.path() + "main.scn", with, change)}; false == failure.empty()) {
			// refused: the package as it was
			CHECK(package.runs.size() == before.runs.size());
			for (std::size_t index = 0; index < package.runs.size(); ++index)
				CHECK(package.runs[index].text == before.runs[index].text);
			CHECK(package.stamps == before.stamps);
			CHECK(package.key == before.key);
			return failure;
		}
		changed += change.changed ? 1 : 0;
		// every run patched is of a region the change names
		REQUIRE(package.runs.size() == before.runs.size());
		for (std::size_t index = 0; index < package.runs.size(); ++index) {
			if (package.runs[index].text != before.runs[index].text)
				CHECK(change.regions.contains({package.runs[index].surroundings, package.runs[index].region}));
		}
	}
	return {};
}

// the packages patched are those a full build of the edited text writes, file for file, byte for byte
void checkSame(test::scratch_folder const &folder, std::vector<world_source::package> const &patched, std::vector<world_source::package> const &full) {
	REQUIRE(patched.size() == full.size());
	for (std::size_t index = 0; index < full.size(); ++index) {
		CHECK(full[index].key != 0);
		CHECK(world_source::LfLineEnds(patched[index].stands_for) == world_source::LfLineEnds(full[index].stands_for));
		CHECK(patched[index].stamps == full[index].stamps);
		CHECK(patched[index].source == full[index].source);
		auto const left{written(folder.path(std::format("patched/{}", index)), patched[index])};
		auto const right{written(folder.path(std::format("full/{}", index)), full[index])};
		CHECK(left == right);
	}
}

// the packages written before the edits, the edits made, then the patch, which is checked against a full build
struct Fixture {
	test::scratch_folder folder;
	std::vector<world_source::package> earlier;
	EditMaker edits{folder, {}};

	explicit Fixture(std::string const &name) : folder{name} {
		writeScenery(folder);
		Rebuild();
	}
	// the package built anew of the files as they are now, as the one before the edits
	void Rebuild() {
		auto const packages{build(folder)};
		REQUIRE(packages.size() == 1);
		earlier = readBack(folder, packages);
	}
	// the text put into the scenario ahead of the include the package stands for, and the package built anew
	void InsertAheadOfPackage(std::string_view const text) {
		std::string scenario;
		REQUIRE(readFile(folder.path() + "main.scn", scenario));
		scenario.insert(scenario.find("include map/a.scm"), text);
		folder.write("main.scn", scenario);
		Rebuild();
	}
	// patched, and the same as the full build
	void CheckPatched(int const expectChanged = 1) {
		int changed{0};
		REQUIRE(patchAll(earlier, edits, folder, changed) == "");
		CHECK(changed == expectChanged);
		// no package holds the key of its run (world_source::KeyFile()), patched or not
		CHECK(earlier.front().key == 0);
		checkSame(folder, earlier, build(folder));
	}
	// refused with a reason which says so
	void CheckRefused(std::string_view const reason, world_logic_cache::load_settings const &with = settings) {
		int changed{0};
		auto const failure{patchAll(earlier, edits, folder, changed, with)};
		INFO(failure);
		CHECK(failure.find(reason) != std::string::npos);
	}
};

} // namespace

TEST_CASE("a package read back from its files is the package written") {
	test::scratch_folder const folder{"world_source_patch_read"};
	writeScenery(folder);
	auto const packages{build(folder)};
	REQUIRE(packages.size() == 1);
	auto const read{readBack(folder, packages)};
	auto const &left{packages.front()};
	auto const &right{read.front()};
	CHECK(right.stands_for == world_source::LfLineEnds(left.stands_for));
	CHECK(right.files == left.files);
	CHECK(right.stamps == left.stamps);
	CHECK(right.source == left.source);
	// the key of the run isn't in the package (world_source::KeyFile())
	CHECK(right.key == 0);
	CHECK(right.rotation == left.rotation);
	REQUIRE(right.runs.size() == left.runs.size());
	for (std::size_t index = 0; index < left.runs.size(); ++index) {
		CHECK(right.runs[index].region == left.runs[index].region);
		CHECK(right.runs[index].surroundings == left.runs[index].surroundings);
		CHECK(right.runs[index].text == left.runs[index].text);
	}
	// the surroundings and the logic both there, so that the cases below cover both
	CHECK(std::ranges::any_of(left.runs, [](world_source::run const &run) { return run.surroundings; }));
	CHECK(std::ranges::any_of(left.runs, [](world_source::run const &run) { return false == run.surroundings && run.region != 0; }));
}

TEST_CASE("a package patched after an edit is the package of the edited text") {
	SUBCASE("a model of the surroundings moved in its tile") {
		Fixture fixture{"world_source_patch_instance"};
		fixture.edits.Replace("map/a.scm", "500.125 0.0 520.5", "502.75 0.5 521.125", glm::dvec2{502.75, 521.125});
		fixture.CheckPatched();
	}
	SUBCASE("a model of the logic moved in its region") {
		Fixture fixture{"world_source_patch_model"};
		fixture.edits.Replace("map/a.scm", "node 900 0 Signal_1 model 300.5 1.0 400.25 sem.t3d none endmodel", "node 900 0 Signal_1 model 310.5 1.0 401.25 sem.t3d none endmodel", glm::dvec2{310.5, 401.25});
		fixture.CheckPatched();
	}
	SUBCASE("a model inside an origin moved") {
		Fixture fixture{"world_source_patch_origin"};
		fixture.edits.Replace("map/a.scm", "Pole_1 model 10 0 20", "Pole_1 model 12 0 21", glm::dvec2{62.0, 71.0});
		fixture.CheckPatched();
	}
	SUBCASE("a number of a point of a track") {
		Fixture fixture{"world_source_patch_track"};
		fixture.edits.Replace("map/a.scm", "    100.0 0.0 200.0 0.0 //point 1", "    100.0 0.25 200.0 0.0 //point 1", glm::dvec2{100.0, 200.0});
		fixture.CheckPatched();
	}
	SUBCASE("a mark of the editor ahead of a statement edited") {
		Fixture fixture{"world_source_patch_mark"};
		fixture.edits.Replace("map/a.scm", "//$o some editor data\r\n", "//$o other data, longer than before\r\n");
		fixture.CheckPatched();
	}
	SUBCASE("a mark of the editor taken away and put at the end of the file, after its last statement") {
		Fixture fixture{"world_source_patch_mark_moved"};
		fixture.edits.Replace("map/a.scm", "//$o some editor data\r\n", "");
		fixture.edits.Replace("map/a.scm", "", "//$o some editor data\r\n");
		fixture.CheckPatched();
	}
	SUBCASE("a mark of the editor after the last statement of its file") {
		Fixture fixture{"world_source_patch_mark_trailing"};
		fixture.edits.Replace("map/a.scm", "//$k kilometrage\r\n", "//$k kilometrage, changed\r\n");
		fixture.CheckPatched();
	}
	SUBCASE("a line end added at the end of a file which ends with its last statement") {
		Fixture fixture{"world_source_patch_blank_end"};
		fixture.edits.Replace("map/nested/n.scm", "", "\r\n");
		fixture.CheckPatched();
	}
	SUBCASE("a mark of the editor added at the end of a file which ended with its last statement: the package is made anew") {
		Fixture fixture{"world_source_patch_first_trailing"};
		fixture.edits.Replace("map/nested/n.scm", "", "//$k a new kilometrage\r\n");
		fixture.CheckRefused("follows the last token");
	}
	SUBCASE("a mark of the scenario outside the text the package stands for leaves the package as it was") {
		Fixture fixture{"world_source_patch_scenario_mark"};
		fixture.edits.Replace("main.scn", "//$c 1 2 3 0 0\r\n", "//$c 4 5 6 0.5 1\r\n");
		fixture.CheckPatched(0);
	}
	SUBCASE("a tree of a template moved: the directive of a template instance in an included file") {
		Fixture fixture{"world_source_patch_tree"};
		fixture.edits.Replace("map/b.scm", "tex/birch;520.5;0;530.75;0;12;5;end", "tex/birch;523.5;0;531.75;0;12;5;end", glm::dvec2{523.5, 531.75});
		fixture.CheckPatched();
	}
	SUBCASE("a tree of a template moved in the scenario file, inside the text the package stands for") {
		Fixture fixture{"world_source_patch_tree_scenario"};
		fixture.edits.Replace("main.scn", "tex/oak;612.5;0;640.25", "tex/oak;615.5;0;641.25", glm::dvec2{615.5, 641.25});
		fixture.CheckPatched();
	}
	SUBCASE("a comment of the scenario between its includes, which goes with the template instance after it") {
		Fixture fixture{"world_source_patch_scenario_comment"};
		fixture.edits.Replace("main.scn", "// between the includes\r\n", "// between the includes, edited\r\n");
		fixture.CheckPatched();
	}
	SUBCASE("a model of a nested include moved") {
		Fixture fixture{"world_source_patch_nested"};
		fixture.edits.Replace("map/nested/n.scm", "Nested_1 model 620 0.0 595", "Nested_1 model 621 0.0 596", glm::dvec2{621.0, 596.0});
		fixture.CheckPatched();
	}
	SUBCASE("the point two tracks are joined at moved in both, on lines alike") {
		Fixture fixture{"world_source_patch_joined"};
		fixture.edits.ReplaceNth("map/a.scm", "150.0 0.0 260.0", 0, "150.0 0.0 261.5", glm::dvec2{100.0, 200.0});
		fixture.edits.ReplaceNth("map/a.scm", "150.0 0.0 260.0", 0, "150.0 0.0 261.5", glm::dvec2{150.0, 261.5});
		fixture.CheckPatched();
	}
	SUBCASE("edits of several files at once") {
		Fixture fixture{"world_source_patch_several"};
		fixture.edits.Replace("map/a.scm", "500.125 0.0 520.5", "501.125 0.0 520.5", glm::dvec2{501.125, 520.5});
		fixture.edits.ReplaceNth("map/a.scm", "    150.0 0.0 260.0 0.0 //point 2", 0, "    150.0 0.0 261.5 0.0 //point 2", glm::dvec2{100.0, 200.0});
		fixture.edits.Replace("map/nested/n.scm", "610 0.0 590", "611 0.0 590", glm::dvec2{611.0, 590.0});
		fixture.edits.Replace("main.scn", "//$c 1 2 3 0 0\r\n", "");
		fixture.CheckPatched();
	}
	SUBCASE("a file of the package named on the disk in another case than the tape has it") {
		Fixture fixture{"world_source_patch_file_case"};
		std::filesystem::rename(fixture.folder.path() + "map/nested/n.scm", fixture.folder.path() + "map/nested/N.scm");
		fixture.edits.Replace("map/a.scm", "500.125 0.0 520.5", "502.75 0.5 521.125", glm::dvec2{502.75, 521.125});
		fixture.CheckPatched();
	}
	SUBCASE("a number of a node of the scenario right after an origin, ahead of the text the package stands for") {
		Fixture fixture{"world_source_patch_after_origin"};
		fixture.InsertAheadOfPackage("origin 1 0 1\r\nnode 500 0 First track 0 0 0 Rail none endtrack\r\nendorigin\r\n");
		fixture.edits.Replace("main.scn", "First track 0 0 0", "First track 5 0 0");
		fixture.CheckPatched(0);
	}
}

TEST_CASE("a package isn't patched after an edit it can't follow") {
	SUBCASE("a model of the surroundings moved into another tile") {
		Fixture fixture{"world_source_patch_no_tile"};
		fixture.edits.Replace("map/a.scm", "500.125 0.0 520.5", "1500.125 0.0 520.5", glm::dvec2{1500.125, 520.5});
		fixture.CheckRefused("leaves its tile");
	}
	SUBCASE("a model of the surroundings moved closer than a metre to the edge of its tile") {
		Fixture fixture{"world_source_patch_no_edge"};
		fixture.edits.Replace("map/a.scm", "500.125 0.0 520.5", "1023.5 0.0 520.5", glm::dvec2{1023.5, 520.5});
		fixture.CheckRefused("leaves its tile");
	}
	SUBCASE("a statement moved with no place given") {
		Fixture fixture{"world_source_patch_no_place"};
		fixture.edits.Replace("map/a.scm", "500.125 0.0 520.5", "501.125 0.0 520.5");
		fixture.CheckRefused("no place given");
	}
	SUBCASE("a name changed") {
		Fixture fixture{"world_source_patch_no_name"};
		fixture.edits.Replace("map/a.scm", "Signal_1 model", "Signal_2 model", glm::dvec2{300.5, 400.25});
		fixture.CheckRefused("not a number");
	}
	SUBCASE("a token added") {
		Fixture fixture{"world_source_patch_no_token"};
		fixture.edits.Replace("map/a.scm", "sem.t3d none endmodel", "sem.t3d none lights 1 endmodel", glm::dvec2{300.5, 400.25});
		fixture.CheckRefused("adds or removes tokens");
	}
	SUBCASE("a line end added after the last token of a statement, which would move its end") {
		Fixture fixture{"world_source_patch_no_end"};
		fixture.edits.Replace("map/a.scm", "300.5 1.0 400.25 sem.t3d none endmodel", "300.5 1.0 400.25 sem.t3d none endmodel\r\n", glm::dvec2{300.5, 400.25});
		fixture.CheckRefused("follows the last token");
	}
	SUBCASE("a statement added at the end of a file") {
		Fixture fixture{"world_source_patch_no_addition"};
		fixture.edits.Replace("map/nested/n.scm", "", "node 900 0 New model 1 0 1 n.t3d none endmodel\r\n");
		fixture.CheckRefused("adds or removes tokens");
	}
	SUBCASE("a transformation edited") {
		Fixture fixture{"world_source_patch_no_origin"};
		fixture.edits.Replace("map/a.scm", "origin 50 0 50", "origin 51 0 50");
		fixture.CheckRefused("transformation");
	}
	SUBCASE("the text of an edit twice in the package") {
		Fixture fixture{"world_source_patch_no_twice"};
		// the same definition in another file of the package
		fixture.folder.write("map/nested/n.scm",
			"// nested\r\n"
			"node 900 0 none model 610 0.0 590 shed.t3d none endmodel\r\n"
			"node 900 0 Nested_1 model 620 0.0 595 shed.t3d none endmodel\r\n"
			"node 900 0 Twin model 700 0 700 twin.t3d none endmodel\r\n");
		auto packages{build(fixture.folder)};
		fixture.earlier = readBack(fixture.folder, packages);
		fixture.edits.Replace("map/a.scm", "Twin model 700 0 700", "Twin model 701 0 700", glm::dvec2{701.0, 700.0});
		fixture.CheckRefused("in the package more than once");
	}
	SUBCASE("the settings of the load aren't those the package was made with") {
		Fixture fixture{"world_source_patch_no_settings"};
		fixture.edits.Replace("map/a.scm", "500.125 0.0 520.5", "501.125 0.0 520.5", glm::dvec2{501.125, 520.5});
		world_logic_cache::load_settings other;
		other.load_traction = false;
		fixture.CheckRefused("source hash", other);
	}
	SUBCASE("the package wasn't made of the text before the edits") {
		Fixture fixture{"world_source_patch_no_stamp"};
		fixture.edits.Replace("map/a.scm", "500.125 0.0 520.5", "501.125 0.0 520.5", glm::dvec2{501.125, 520.5});
		fixture.edits.files.front().before += "// changed since";
		fixture.CheckRefused("wasn't made of the text");
	}
	SUBCASE("an edit of the scenario across the edge of the text the package stands for") {
		Fixture fixture{"world_source_patch_no_edge_of_run"};
		fixture.edits.Replace("main.scn", "//$c 1 2 3 0 0\r\ninclude map/a.scm", "//$c 1 2 3 0 0\r\ninclude map/a.scm");
		fixture.CheckRefused("across the edge");
	}
	SUBCASE("the range of a model of the surroundings made infinite, which takes it out of the surroundings") {
		Fixture fixture{"world_source_patch_no_range"};
		fixture.edits.Replace("map/a.scm", "node 900 0 none model 500.125", "node -1 0 none model 500.125", glm::dvec2{500.125, 520.5});
		fixture.CheckRefused("a range of a node");
	}
	SUBCASE("a rotation of the scenario ahead of the text the package stands for, which the package was read with") {
		Fixture fixture{"world_source_patch_no_rotation"};
		fixture.InsertAheadOfPackage("rotate 0 0 0\r\n");
		fixture.edits.Replace("main.scn", "rotate 0 0 0", "rotate 0 10 0");
		fixture.CheckRefused("a transformation of the scenario file ahead of the text the package stands for");
	}
	SUBCASE("the numbers of an origin of the scenario on a line of their own, ahead of the text the package stands for") {
		Fixture fixture{"world_source_patch_no_origin_numbers"};
		fixture.InsertAheadOfPackage("origin\r\n1 0 1\r\nendorigin\r\n");
		fixture.edits.Replace("main.scn", "1 0 1\r\n", "2 0 1\r\n");
		fixture.CheckRefused("a transformation of the scenario file ahead of the text the package stands for");
	}
	SUBCASE("a comment of a template, which goes as its include directive, whose text is in a file the package copies too") {
		Fixture fixture{"world_source_patch_no_template_text"};
		std::string map;
		REQUIRE(readFile(fixture.folder.path() + "map/a.scm", map));
		map.insert(map.find("node 900 0 Twin"), "// the same note\r\n");
		fixture.folder.write("map/a.scm", map);
		std::string tree;
		REQUIRE(readFile(fixture.folder.path() + "tpl/tree.inc", tree));
		fixture.folder.write("tpl/tree.inc", "// the same note\r\n" + tree);
		fixture.Rebuild();
		fixture.edits.Replace("tpl/tree.inc", "// the same note\r\n", "// the same note, edited\r\n");
		fixture.CheckRefused("of the package too");
	}
	SUBCASE("a comment the scenario has between its includes, which the package doesn't hold") {
		Fixture fixture{"world_source_patch_no_comment"};
		fixture.edits.Replace("main.scn", "// ahead of b\r\n", "// ahead of b, edited\r\n");
		fixture.CheckRefused("nowhere");
	}
}

TEST_CASE("the packages of a scenario patched in their folders after an edit are those a full build writes") {
	test::scratch_folder const folder{"world_source_patch_folders"};
	writeScenery(folder);
	std::string scenario;
	REQUIRE(readFile(folder.path() + "main.scn", scenario));
	auto const earlier{build(folder)};
	REQUIRE(earlier.size() == 1);
	auto const packagefolder{world_source::folder_name(folder.path(), earlier.front().file)};
	REQUIRE(world_source::write(packagefolder, earlier.front()).empty());
	// a package of another scenario, which holds an edited file too, is left as it is
	auto other{earlier.front()};
	other.stands_for = "include map/a.scm end // of another scenario";
	auto const otherfolder{folder.path("source/other.eu07")};
	REQUIRE(world_source::write(otherfolder, other).empty());
	auto const othertext{written(folder.path("othercopy"), other)};
	// the packages of the scenario, which its version control keeps with it: not the one of another scenario
	std::string error;
	auto const packages{world_source_patch::ScenarioPackages(folder.path(), scenario, error)};
	CHECK(error.empty());
	REQUIRE(packages.size() == 1);
	CHECK(std::filesystem::equivalent(packages.front(), packagefolder));

	EditMaker edits{folder, {}};
	edits.Replace("map/a.scm", "500.125 0.0 520.5", "502.75 0.5 521.125", glm::dvec2{502.75, 521.125});
	edits.Replace("main.scn", "// between the includes\r\n", "// between the includes, edited\r\n");
	world_source_patch::PatchCounts counts;
	REQUIRE(world_source_patch::PatchPackages(folder.path(), folder.path() + "main.scn", scenario, edits.files, settings, &counts) == "");
	CHECK(counts.patched == 1);
	CHECK(counts.unchanged == 0);
	world_source::package patched;
	REQUIRE(world_source::ReadPackage(packagefolder, patched).empty());
	CHECK(patched.key == 0);
	auto const full{build(folder)};
	REQUIRE(full.size() == 1);
	CHECK(written(folder.path("patchedcopy"), patched) == written(folder.path("fullcopy"), full.front()));
	world_source::package left;
	REQUIRE(world_source::ReadPackage(otherfolder, left).empty());
	CHECK(written(folder.path("othercopy"), left) == othertext);

	SUBCASE("a refusal writes nothing") {
		std::string now;
		REQUIRE(readFile(folder.path() + "main.scn", now));
		edits.files.clear();
		edits.Replace("map/a.scm", "Signal_1 model", "Signal_2 model", glm::dvec2{300.5, 400.25});
		auto const before{written(folder.path("beforecopy"), patched)};
		CHECK(world_source_patch::PatchPackages(folder.path(), folder.path() + "main.scn", now, edits.files, settings).find("not a number") != std::string::npos);
		world_source::package after;
		REQUIRE(world_source::ReadPackage(packagefolder, after).empty());
		CHECK(written(folder.path("aftercopy"), after) == before);
	}
}

TEST_CASE("a package of the binary form is patched after an edit in its form, into the files a full build writes") {
	test::scratch_folder const folder{"world_source_patch_binary"};
	writeScenery(folder);
	std::string scenario;
	REQUIRE(readFile(folder.path() + "main.scn", scenario));
	auto earlier{build(folder)};
	REQUIRE(earlier.size() == 1);
	earlier.front().binary = true;
	std::filesystem::path const packagefolder{world_source::folder_name(folder.path(), earlier.front().file)};
	REQUIRE(world_source::write(packagefolder.string(), earlier.front()).empty());
	// the times of the files put back, so a file written again is seen by its time whatever the resolution of the clock
	std::map<std::string, std::filesystem::file_time_type, std::less<>> times;
	for (auto const &entry : std::filesystem::recursive_directory_iterator{packagefolder}) {
		if (false == entry.is_regular_file())
			continue;
		auto const old{entry.last_write_time() - std::chrono::hours{1}};
		std::filesystem::last_write_time(entry.path(), old);
		times[std::filesystem::relative(entry.path(), packagefolder).generic_string()] = old;
	}

	EditMaker edits{folder, {}};
	edits.Replace("map/a.scm", "500.125 0.0 520.5", "502.75 0.5 521.125", glm::dvec2{502.75, 521.125});
	world_source_patch::PatchCounts counts;
	REQUIRE(world_source_patch::PatchPackages(folder.path(), folder.path() + "main.scn", scenario, edits.files, settings, &counts) == "");
	CHECK(counts.patched == 1);
	world_source::package patched;
	REQUIRE(world_source::ReadPackage(packagefolder.string(), patched).empty());
	CHECK(patched.binary);
	CHECK(patched.key == 0);
	// the files of the regions not edited are left as they were, none of the text form is written
	std::size_t changed{0};
	for (auto const &entry : std::filesystem::recursive_directory_iterator{packagefolder}) {
		if (false == entry.is_regular_file())
			continue;
		auto const name{std::filesystem::relative(entry.path(), packagefolder).generic_string()};
		CHECK(name.ends_with(".eu07"));
		if (name != "package.eu07" && entry.last_write_time() != times[name])
			++changed;
	}
	CHECK(changed == 1);
	auto full{build(folder).front()};
	full.binary = true;
	full.key = 0;
	CHECK(written(folder.path("patchedcopy"), patched) == written(folder.path("fullcopy"), full));
}
