#include "stdafx.h"
#include "doctest.h"
#include "scratch.h"
#include "utilities/parser.h"
#include "world/worldlogiccache.h"
#include "world/worldlogicpatch.h"

#include <array>
#include <filesystem>
#include <format>
#include <fstream>
#include <iterator>
#include <ranges>
#include <stack>
#include <string>
#include <string_view>
#include <vector>

// the logic cache of a scenario patched after a save of the editor (world/worldlogicpatch.h): the cache patched is the one a full build of
// the edited text writes, but for the keys of the segments patched, or the patch is refused and nothing is written

namespace {

constexpr std::uint64_t engine{0x1234};

struct Recorded {
	std::string tape;
	std::vector<std::string> files;
	std::vector<std::size_t> includes;
	world_logic_cache::statement_table table;
};

// the transformations as the loader holds them: the origins added up, the rotation
struct Placement {
	std::stack<std::array<double, 3>> offsets;
	std::array<float, 3> rotation{0.0f, 0.0f, 0.0f};

	world_logic_cache::context context() const {
		world_logic_cache::context result;
		result.has_offset = !offsets.empty();
		if (result.has_offset) {
			result.offset_x = offsets.top()[0];
			result.offset_y = offsets.top()[1];
			result.offset_z = offsets.top()[2];
		}
		result.rotation_x = rotation[0];
		result.rotation_y = rotation[1];
		result.rotation_z = rotation[2];
		return result;
	}
	std::array<double, 3> offset() const { return offsets.empty() ? std::array<double, 3>{0.0, 0.0, 0.0} : offsets.top(); }
};

void readUntil(cParser &Input, std::string const &Endmark) {
	auto token{Input.getToken<std::string>()};
	while (!token.empty() && token != Endmark)
		token = Input.getToken<std::string>();
}

// reads a node as the loader does (its header as written, the four words after its keyword lowered, the model of a model and its skin as
// written, the rest lowered up to its end mark); a model goes into the region of its place
std::uint64_t readNode(cParser &Input, Placement const &Place) {
	static_cast<void>(Input.headerText(4));
	Input.getTokens(4);
	std::string rangemax;
	std::string rangemin;
	std::string name;
	std::string type;
	Input >> rangemax >> rangemin >> name >> type;
	std::uint64_t region{0};
	if (type == "model") {
		Input.getTokens(4);
		double x{0.0};
		double y{0.0};
		double z{0.0};
		Input >> x >> y >> z;
		region = world_logic_cache::statement_region(Place.offset()[0] + x, Place.offset()[2] + z);
		static_cast<void>(Input.getToken<std::string>(false));
		static_cast<void>(Input.getToken<std::string>(false));
	}
	readUntil(Input, "end" + type);
	return region;
}

void readDirective(cParser &Input, std::string const &Keyword, Placement &Place) {
	if (Keyword == "endorigin") {
		Place.offsets.pop();
		return;
	}
	Input.getTokens(3);
	if (Keyword == "origin") {
		std::array<double, 3> offset{};
		Input >> offset[0] >> offset[1] >> offset[2];
		auto const top{Place.offset()};
		Place.offsets.push({offset[0] + top[0], offset[1] + top[1], offset[2] + top[2]});
	}
	else
		Input >> Place.rotation[0] >> Place.rotation[1] >> Place.rotation[2];
}

// records the scenario as the loader does: a statement at each keyword, from the place and the state before it, with the transformations
// it is read with and its region
Recorded record(test::scratch_folder const &Folder) {
	Recorded result;
	parser_tape::writer recorder;
	{
		cParser input{"a.scn", cParser::buffer_FILE, Folder.path()};
		input.startRecording(recorder);
		Placement place;
		auto position{recorder.position()};
		auto state{recorder.last_state()};
		for (auto keyword{input.getToken<std::string>()}; !keyword.empty(); keyword = input.getToken<std::string>()) {
			world_logic_cache::statement item;
			item.offset = position;
			item.start = state;
			item.context = result.table.context_index(place.context());
			if (keyword == "node")
				item.region = readNode(input, place);
			else if (keyword == "origin" || keyword == "endorigin" || keyword == "rotate")
				readDirective(input, keyword, place);
			else
				readUntil(input, "end" + keyword);
			result.table.statements.push_back(item);
			position = recorder.position();
			state = recorder.last_state();
		}
	}
	result.files = recorder.files();
	result.includes = recorder.includes();
	result.tape = recorder.finish();
	return result;
}

// the full build: the scenario recorded, split and written into the folder
void build(test::scratch_folder const &Folder) {
	auto recorded{record(Folder)};
	std::vector<world_logic_cache::segment> segments;
	REQUIRE(world_logic_cache::split_tape(recorded.tape, recorded.files, recorded.includes, recorded.table, segments).empty());
	REQUIRE(world_logic_cache::write_split(Folder.path() + "a.logic.eu07", Folder.path(), segments, recorded.files, engine, {}, recorded.table).empty());
}

std::string const treeTemplate{"origin (p1) (p2) (p3)\n"
                               "rotate 0 (p4) 0\n"
                               "node -1 0 none model 0 0 0 0 Sosna.t3d none endmodel\n"
                               "rotate 0 0 0\n"
                               "endorigin\n"};
std::string const scenarioFile{"//$c 1.000 2.000 3.000 0.10000 0.20000\n"
                               "node 100 0 M_a model 4010.0 0.0 4020.0 0 Dom.t3d none endmodel\n"
                               "include map.scm end\n"
                               "node 100 0 M_c model 4001.0 0.0 4002.0 0 Dom.t3d none endmodel\n"};

// the map: an instance of a template with an origin, and enough models for a segment of its own; all in the middle of a region
std::string mapFile(std::string_view const Rotation = "45") {
	auto map{std::format("include tree.inc 4010.0 0.0 4020.0 {} end\n", Rotation)};
	for (std::size_t index = 0; index < 3000; ++index)
		map += std::format("node {} 0 m{} model {} 0 4000 0 Dom.t3d none endmodel\n", index, index, index + 1000);
	return map;
}

void writeScenario(test::scratch_folder const &Folder, std::string_view const Rotation = "45") {
	Folder.write("tree.inc", treeTemplate);
	Folder.write("map.scm", mapFile(Rotation));
	Folder.write("a.scn", scenarioFile);
}

std::string readFile(std::string const &Name) {
	std::ifstream file{std::filesystem::path{Name}, std::ios::binary};
	return {std::istreambuf_iterator<char>{file}, std::istreambuf_iterator<char>{}};
}

// the span of the one place the text has the old text at, replaced by the new one
world_logic_patch::Edit change(std::string const &Text, std::string const &Old, std::string const &New, world_logic_patch::EditKind const Kind) {
	auto const begin{Text.find(Old)};
	REQUIRE(begin != std::string::npos);
	REQUIRE(Text.find(Old, begin + 1) == std::string::npos);
	world_logic_patch::Edit edit;
	edit.begin = static_cast<std::int64_t>(begin);
	edit.end = static_cast<std::int64_t>(begin + Old.size());
	edit.text = New;
	edit.kind = Kind;
	return edit;
}

// the file edited: its text after the edits, written into the folder
world_logic_patch::FileEdits edited(test::scratch_folder const &Folder, std::string const &Name, std::string const &Before, std::vector<world_logic_patch::Edit> Edits) {
	world_logic_patch::FileEdits file{Folder.path() + Name, Before, Before, std::move(Edits)};
	for (auto const &edit : file.edits | std::views::reverse)
		file.after.replace(static_cast<std::size_t>(edit.begin), static_cast<std::size_t>(edit.end - edit.begin), edit.text);
	Folder.write(Name, file.after);
	return file;
}

world_logic_patch::Request request(test::scratch_folder const &Folder, std::vector<world_logic_patch::FileEdits> Files) {
	world_logic_patch::Request result;
	result.cacheFile = Folder.path() + "a.logic.eu07";
	result.sceneryFolder = Folder.path();
	result.engine = engine;
	result.settings = {world_logic_cache::load_settings{}};
	result.files = std::move(Files);
	return result;
}

world_logic_cache::split_blocks blocksOf(test::scratch_folder const &Folder) {
	world_logic_cache::split_blocks blocks;
	REQUIRE(world_logic_cache::read_split_blocks(Folder.path() + "a.logic.eu07", engine, blocks).empty());
	return blocks;
}

// the tapes of the shared segments of the cache
std::vector<std::string> sharedTapes(test::scratch_folder const &Folder, world_logic_cache::split_blocks const &Blocks) {
	std::vector<std::string> tapes;
	for (auto const &item : Blocks.segments) {
		if (item.shared == 0)
			continue;
		auto &tape{tapes.emplace_back()};
		REQUIRE(world_logic_cache::read_shared_segment(Folder.path(), engine, item.shared, item.size, tape).empty());
	}
	return tapes;
}

// a model of the map moved, the tree of the map moved and turned, a model of the scenario moved and the camera of the editor
std::vector<world_logic_patch::FileEdits> editNumbers(test::scratch_folder const &Folder) {
	using enum world_logic_patch::EditKind;
	auto const map{mapFile()};
	auto model{change(map, "node 1500 0 m1500 model 2500 0 4000 0", "node 1500 0 m1500 model 2500.25 0 3996.5 0", node)};
	model.location = std::array{2500.25, 3996.5};
	auto scenario{change(scenarioFile, "node 100 0 M_a model 4010.0 0.0 4020.0 0", "node 100 0 M_a model 4012.5 0.0 4021.0 90", node)};
	scenario.location = std::array{4012.5, 4021.0};
	return {edited(Folder, "a.scn", scenarioFile, {change(scenarioFile, "//$c 1.000 2.000 3.000 0.10000 0.20000\n", "//$c 11.500 2.000 -3.250 0.10000 0.20000\n", mark), scenario}),
	        edited(Folder, "map.scm", map, {change(map, "include tree.inc 4010.0 0.0 4020.0 45 end", "include tree.inc 4010.25 0.0 4021.0 135 end", include), model})};
}

} // namespace

TEST_CASE("the logic cache patched after edits of numbers is the one a full build writes, but for the keys of the segments patched") {
	test::scratch_folder const folder{"logic_patch"};
	writeScenario(folder);
	build(folder);
	auto const before{blocksOf(folder)};
	REQUIRE(std::ranges::count_if(before.segments, [](world_logic_cache::split_blocks::listed const &Item) { return Item.shared != 0; }) == 1);
	auto const asked{request(folder, editNumbers(folder))};
	world_logic_patch::Outcome outcome;
	auto const failure{world_logic_patch::Patch(asked, outcome)};
	INFO(failure);
	REQUIRE(failure.empty());
	CHECK(outcome.patched >= 2);
	auto const patched{blocksOf(folder)};
	auto const patchedtapes{sharedTapes(folder, patched)};
	// the full build of the edited text, in place of the patched cache
	std::filesystem::remove(folder.path("a.logic.eu07"));
	std::filesystem::remove_all(folder.path("logic"));
	build(folder);
	auto const full{blocksOf(folder)};
	CHECK(outcome.source == full.source);
	CHECK(patched.source == full.source);
	CHECK(patched.files == full.files);
	CHECK(patched.stamps == full.stamps);
	CHECK(patched.statements == full.statements);
	CHECK(patched.inline_tapes == full.inline_tapes);
	CHECK(patchedtapes == sharedTapes(folder, full));
	REQUIRE(patched.segments.size() == full.segments.size());
	for (std::size_t index = 0; index < full.segments.size(); ++index) {
		INFO(index);
		CHECK(patched.segments[index].shared == full.segments[index].shared);
		CHECK(patched.segments[index].size == full.segments[index].size);
		CHECK(patched.segments[index].files == full.segments[index].files);
		// the key of a segment patched is that of no run, so the next build makes the segment rather than take it over
		CHECK((patched.segments[index].key == 0 || patched.segments[index].key == full.segments[index].key));
	}
	// the transformations of the statements of the tree moved follow it
	CHECK(patched.statements.contexts != before.statements.contexts);
}

TEST_CASE("an include turned from no rotation adds transformations, and the statements after it take the indices of the full build") {
	test::scratch_folder const folder{"logic_patch_contexts"};
	writeScenario(folder, "0");
	build(folder);
	auto const before{blocksOf(folder)};
	auto const map{mapFile("0")};
	using enum world_logic_patch::EditKind;
	auto const asked{request(folder, {edited(folder, "map.scm", map, {change(map, "include tree.inc 4010.0 0.0 4020.0 0 end", "include tree.inc 4010.0 0.0 4020.0 30 end", include)})})};
	world_logic_patch::Outcome outcome;
	auto const failure{world_logic_patch::Patch(asked, outcome)};
	INFO(failure);
	REQUIRE(failure.empty());
	auto const patched{blocksOf(folder)};
	std::filesystem::remove(folder.path("a.logic.eu07"));
	std::filesystem::remove_all(folder.path("logic"));
	build(folder);
	auto const full{blocksOf(folder)};
	// the rotation of 30 differs from the transformations around it, which no longer fold into those before
	CHECK(full.statements.contexts.size() == before.statements.contexts.size() + 2);
	CHECK(patched.statements.contexts == full.statements.contexts);
	CHECK(patched.statements == full.statements);
	CHECK(patched.source == full.source);
}

TEST_CASE("the segments an edit patches are those which hold the edited file") {
	world_logic_cache::split_blocks blocks;
	blocks.segments.resize(4);
	blocks.segments[0].files = {0};
	blocks.segments[1].files = {1, 2};
	blocks.segments[2].files = {3};
	blocks.segments[3].files = {0, 2};
	CHECK(world_logic_patch::SegmentsOf(blocks, {2}) == std::vector<std::size_t>{1, 3});
	CHECK(world_logic_patch::SegmentsOf(blocks, {0, 3}) == std::vector<std::size_t>{0, 2, 3});
	CHECK(world_logic_patch::SegmentsOf(blocks, {4}).empty());
}

TEST_CASE("the edits the patch leaves to the compiler by their kinds") {
	using enum world_logic_patch::EditKind;
	auto const refusal{[](world_logic_patch::EditKind const Kind, std::int64_t const Begin, std::int64_t const End, std::string const &Text) {
		world_logic_patch::Edit edit;
		edit.begin = Begin;
		edit.end = End;
		edit.text = Text;
		edit.kind = Kind;
		return world_logic_patch::KindRefusal({{"a.scn", "", "", {edit}}});
	}};
	CHECK(refusal(node, 0, 10, "node").empty());
	CHECK(refusal(include, 0, 10, "include").empty());
	CHECK(refusal(mark, 5, 5, "//$c 1 2 3\n").empty());
	CHECK(refusal(mark, 0, 10, "").empty());
	CHECK(refusal(node, 5, 5, "node") == R"("a.scn": a node added or removed)");
	CHECK(refusal(node, 0, 10, "") == R"("a.scn": a node added or removed)");
	CHECK(refusal(include, 0, 10, "") == R"("a.scn": an include added or removed)");
	CHECK(refusal(include, 5, 5, "include x end") == R"("a.scn": an include added or removed)");
	CHECK(refusal(other, 5, 5, "text") == R"("a.scn": text added or a shape)");
}

TEST_CASE("a patch which can't be shown to give the cache of a full build writes nothing") {
	test::scratch_folder const folder{"logic_patch_refused"};
	writeScenario(folder);
	build(folder);
	auto const cache{readFile(folder.path("a.logic.eu07"))};
	using enum world_logic_patch::EditKind;
	auto const refused{[&folder, &cache](world_logic_patch::Request const &Asked) {
		world_logic_patch::Outcome outcome;
		auto failure{world_logic_patch::Patch(Asked, outcome)};
		CHECK(readFile(folder.path("a.logic.eu07")) == cache);
		return failure;
	}};
	SUBCASE("a node added") {
		auto addition{change(scenarioFile, "include map.scm end\n", "include map.scm end\nnode 1 0 M_b model 1 0 1 0 Dom.t3d none endmodel\n", other)};
		CHECK(refused(request(folder, {edited(folder, "a.scn", scenarioFile, {addition})})) == std::format(R"("{}a.scn": text added or a shape)", folder.path()));
	}
	SUBCASE("a node renamed") {
		auto rename{change(scenarioFile, "node 100 0 M_a model", "node 100 0 M_b model", node)};
		rename.location = std::array{4010.0, 4020.0};
		CHECK(refused(request(folder, {edited(folder, "a.scn", scenarioFile, {rename})})).ends_with(R"("M_a" becomes "M_b", only numbers may change)"));
	}
	SUBCASE("a node moved to another region") {
		auto moved{change(scenarioFile, "node 100 0 M_a model 4010.0 0.0 4020.0", "node 100 0 M_a model 12000.0 0.0 4020.0", node)};
		moved.location = std::array{12000.0, 4020.0};
		CHECK(refused(request(folder, {edited(folder, "a.scn", scenarioFile, {moved})})).ends_with("a node moves out of the region of its statement, or near its edge"));
	}
	SUBCASE("a node of a region whose place isn't known") {
		auto moved{change(scenarioFile, "node 100 0 M_a model 4010.0", "node 100 0 M_a model 4010.5", node)};
		CHECK(refused(request(folder, {edited(folder, "a.scn", scenarioFile, {moved})})).ends_with("a node of a region whose place isn't known"));
	}
	SUBCASE("a cache of another text than the one the save started from") {
		auto stale{scenarioFile};
		stale.replace(stale.find("4010.0 0.0 4020.0"), 6, "4011.0");
		auto moved{change(stale, "node 100 0 M_a model 4011.0", "node 100 0 M_a model 4012.0", node)};
		moved.location = std::array{4012.0, 4020.0};
		CHECK(refused(request(folder, {edited(folder, "a.scn", stale, {moved})})) == std::format(R"(the cache wasn't made of the text of "{}a.scn" the save started from)", folder.path()));
	}
	SUBCASE("another file changed since the cache was written") {
		folder.write("tree.inc", treeTemplate + "// changed\n");
		auto moved{change(scenarioFile, "node 100 0 M_a model 4010.0", "node 100 0 M_a model 4010.5", node)};
		moved.location = std::array{4010.5, 4020.0};
		CHECK(refused(request(folder, {edited(folder, "a.scn", scenarioFile, {moved})})) == std::format(R"(the file "{}tree.inc" changed since the cache was written)", folder.path()));
	}
	SUBCASE("the cache written with other settings") {
		auto moved{change(scenarioFile, "node 100 0 M_a model 4010.0", "node 100 0 M_a model 4010.5", node)};
		moved.location = std::array{4010.5, 4020.0};
		auto asked{request(folder, {edited(folder, "a.scn", scenarioFile, {moved})})};
		asked.settings.front().load_traction = false;
		CHECK(refused(asked) == "the source hash of the cache isn't that of any of the settings");
	}
}
