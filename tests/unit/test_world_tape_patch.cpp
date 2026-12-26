#include "stdafx.h"
#include "doctest.h"
#include "scratch.h"
#include "utilities/parser.h"
#include "world/worldlogiccache.h"
#include "world/worldtapepatch.h"

#include <algorithm>
#include <format>
#include <ranges>
#include <span>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

// the tape of the logic cache patched after an edit which changed only numbers (world/worldtapepatch.h): the tape patched is the one a
// recording of the edited text gives, byte for byte, or the patch is refused

namespace {

struct Recorded {
	std::string tape;
	std::vector<std::string> files;
	std::vector<std::size_t> includes;
	world_logic_cache::statement_table table;
};

// reads the tokens up to the end mark, as the loader passes over the rest of an entry
void readUntil(cParser &Input, std::string_view const Endmark) {
	auto token{Input.getToken<std::string>()};
	while (!token.empty() && token != Endmark)
		token = Input.getToken<std::string>();
}

// reads a node as the loader does: its header as written (headerText), the four words after its keyword lowered, the model of a model
// and its skin as written, the rest lowered up to its end mark
void readNode(cParser &Input) {
	static_cast<void>(Input.headerText(4));
	Input.getTokens(4);
	std::string rangemax;
	std::string rangemin;
	std::string name;
	std::string type;
	Input >> rangemax >> rangemin >> name >> type;
	if (type == "model") {
		Input.getTokens(4);
		static_cast<void>(Input.getToken<std::string>(false));
		static_cast<void>(Input.getToken<std::string>(false));
	}
	readUntil(Input, "end" + type);
}

// records the scenario as the loader does: a statement at each keyword, from the place and the state before it
Recorded record(test::scratch_folder const &Folder, std::string const &File) {
	Recorded result;
	parser_tape::writer recorder;
	{
		cParser input{File, cParser::buffer_FILE, Folder.path()};
		input.startRecording(recorder);
		auto position{recorder.position()};
		auto state{recorder.last_state()};
		for (auto keyword{input.getToken<std::string>()}; !keyword.empty(); keyword = input.getToken<std::string>()) {
			world_logic_cache::statement item;
			item.offset = position;
			item.start = state;
			item.context = result.table.context_index({});
			result.table.statements.push_back(item);
			if (keyword == "node")
				readNode(input);
			else
				readUntil(input, "end" + keyword);
			position = recorder.position();
			state = recorder.last_state();
		}
	}
	result.files = recorder.files();
	result.includes = recorder.includes();
	result.tape = recorder.finish();
	return result;
}

// the span of the one place the text has the old text at, replaced by the new one
world_tape_patch::SpanEdit change(std::string_view const Text, std::string_view const Old, std::string const &New) {
	auto const begin{Text.find(Old)};
	REQUIRE(begin != std::string_view::npos);
	REQUIRE(Text.find(Old, begin + 1) == std::string_view::npos);
	return {static_cast<std::int64_t>(begin), static_cast<std::int64_t>(begin + Old.size()), New};
}

// the new text put ahead of the one place the text has the anchor at
world_tape_patch::SpanEdit insertion(std::string const &Text, std::string const &Anchor, std::string const &New) {
	auto edit{change(Text, Anchor, New)};
	edit.end = edit.begin;
	return edit;
}

// the edits of the file in the folder, by their beginnings, written into it; returns them with the text before
world_tape_patch::FileEdits edited(test::scratch_folder const &Folder, std::string const &Name, std::string const &Before, std::vector<world_tape_patch::SpanEdit> Edits) {
	std::ranges::sort(Edits, {}, &world_tape_patch::SpanEdit::begin);
	std::string after{Before};
	for (auto const &edit : Edits | std::views::reverse)
		after.replace(static_cast<std::size_t>(edit.begin), static_cast<std::size_t>(edit.end - edit.begin), edit.text);
	Folder.write(Name, after);
	return {Folder.path() + Name, Before, std::move(Edits)};
}

std::string const treeTemplate{"node -1 0 none model (p1) (p2) (p3) (p4) Sosna.t3d none endmodel\n"
                               "node -1 0 none model (p1) 1.5 (p3) 0 Krzak.t3d none endmodel\n"};
std::string const innerFile{"node 500 0 inner_m model 5.0 0.0 6.0 30 Budka.t3d none endmodel\n"
                            "node -1 0 inner_t track normal 20 1.435 0.25 0.5 15 0 flat vis rail 1 tex 0 0.2 event0 ev_inner endtrack\n"};
std::string const secondFile{"node 200 0 second_m model 1 2 3 0 Szopa.t3d none endmodel\n"};
std::string const scenarioFile{"//$c 1.000 2.000 3.000 0.10000 0.20000\n"
                               "node 100 0 M_a model 10.0 0.0 20.0 0 Dom.t3d none endmodel\n"
                               "include map.scm end\n"
                               "node -1 0 t_a track normal 100 1.435 0.25 0.5 15 0 flat vis rail 1 tex 0 0.2 event0 ev_a endtrack\n"
                               "include second.scm end\n"
                               "node 100 0 M_c model 1.0 0.0 2.0 0 Dom.t3d none endmodel\n"};

// the map: a track, an instance of a template with parameters, a nested include, and enough nodes for a run of statements cut in two
// (world_logic_cache::shared_run_statements)
std::string mapFile() {
	std::string map{"node -1 0 map_t track normal 50 1.435 0.25 0.5 15 0 flat vis rail 1 tex 0 0.2 event1 ev_map isolated iso_map endtrack\n"
	                "include tree.inc 10.0 0.0 20.0 45 end\n"
	                "include inner.scm end\n"};
	for (std::size_t index = 0; index < world_logic_cache::shared_run_statements + 2000; ++index)
		map += std::format("node {} 0 m{} model {} 0 0 0 Dom.t3d none endmodel\n", index, index, index * 10);
	return map;
}

void writeScenario(test::scratch_folder const &Folder) {
	Folder.write("tree.inc", treeTemplate);
	Folder.write("inner.scm", innerFile);
	Folder.write("second.scm", secondFile);
	Folder.write("map.scm", mapFile());
	Folder.write("a.scn", scenarioFile);
}

// the edits of the check, written into the folder: numbers of models and tracks, a //$c line changed and one added, an edit in the
// nested include, an instance of a template with other parameters, an edit of the scenario file between two includes, and one on each
// side of the cut of the run of the map
std::vector<world_tape_patch::FileEdits> editScenario(test::scratch_folder const &Folder) {
	std::vector<world_tape_patch::FileEdits> result;
	auto const map{mapFile()};
	// a node of the map after the cut of its run
	auto const late{world_logic_cache::shared_run_statements + 1000};
	auto const lateNode{std::format("node {} 0 m{} model {}0 0 0 0", late, late, late)};
	result.push_back(edited(Folder, "a.scn", scenarioFile,
	                        {change(scenarioFile, "//$c 1.000 2.000 3.000 0.10000 0.20000", "//$c 11.500 2.000 -3.250 0.10000 0.20000"),
	                         insertion(scenarioFile, "include map.scm end", "//$o 5.000 6.000\n"),
	                         change(scenarioFile, "node 100 0 M_a model 10.0 0.0 20.0 0 Dom.t3d none endmodel", "node 150 0 M_a model 12.5 0.0 20.0 90 Dom.t3d none endmodel"),
	                         change(scenarioFile, "node -1 0 t_a track normal 100 1.435 0.25 0.5 15 0 flat vis rail 1 tex 0 0.2 event0 ev_a endtrack",
	                                "node -1 0 t_a track normal 1000.5 1.435 0.25 0.5 15 0 flat vis rail 1 tex 0 0.25 event0 ev_a endtrack")}));
	result.push_back(edited(Folder, "map.scm", map,
	                        {change(map, "node -1 0 map_t track normal 50 1.435", "node -1 0 map_t track normal 55 1.435"),
	                         change(map, "include tree.inc 10.0 0.0 20.0 45 end", "include tree.inc 10.25 0.0 21.0 135 end"),
	                         change(map, "node 1000 0 m1000 model 10000 0 0 0 Dom.t3d none endmodel", "node 1000 0 m1000 model 10000.125 0 -7 0 Dom.t3d none endmodel"),
	                         change(map, lateNode, std::format("node {} 0 m{} model {}0 0.5 0 0", late, late, late))}));
	result.push_back(edited(Folder, "inner.scm", innerFile, {change(innerFile, "node 500 0 inner_m model 5.0 0.0 6.0 30", "node 500 0 inner_m model 5.5 0.0 -6.0 30")}));
	return result;
}

// the statements of the table on the segment of the index
std::span<world_logic_cache::statement const> statementsOf(world_logic_cache::statement_table const &Table, std::uint32_t const Segment) {
	auto const first{std::ranges::find(Table.statements, Segment, &world_logic_cache::statement::segment)};
	auto const last{std::ranges::find_if(first, Table.statements.end(), [Segment](world_logic_cache::statement const &Item) { return Item.segment != Segment; })};
	return {first, last};
}

// why the edit of the one place the scenario file has the old text at can't be patched, the empty string when it can
std::string refusal(test::scratch_folder const &Folder, std::string const &Scenario, std::string const &Old, std::string const &New) {
	std::vector<world_tape_patch::FileEdits> const edits{{Folder.path() + "a.scn", Scenario, {change(Scenario, Old, New)}}};
	std::vector<world_tape_patch::PreparedFile> prepared;
	return world_tape_patch::PrepareEdits(edits, Folder.path(), true, prepared);
}

} // namespace

TEST_CASE("a tape copied with no edit is the same bytes") {
	test::scratch_folder const folder{"tape_patch_copy"};
	writeScenario(folder);
	auto const recorded{record(folder, "a.scn")};
	world_tape_patch::PatchedSegment patched;
	REQUIRE(world_tape_patch::PatchSegment(recorded.tape, recorded.table.statements, {}, folder.path() + "a.scn", patched).empty());
	CHECK(patched.tape == recorded.tape);
	CHECK(patched.statements == recorded.table.statements);
	CHECK(patched.patched.empty());
}

TEST_CASE("a tape patched with the edits of numbers is the tape recorded from the edited text, whole and in its segments") {
	test::scratch_folder const folder{"tape_patch"};
	writeScenario(folder);
	auto a{record(folder, "a.scn")};
	auto const edits{editScenario(folder)};
	auto b{record(folder, "a.scn")};
	REQUIRE(a.table.statements.size() == b.table.statements.size());
	REQUIRE(a.tape != b.tape);
	std::vector<world_tape_patch::PreparedFile> prepared;
	auto const reason{world_tape_patch::PrepareEdits(edits, folder.path(), true, prepared)};
	INFO(reason);
	REQUIRE(reason.empty());
	auto const scenario{folder.path() + "a.scn"};
	// the edits of the comments hold no token: only the place of what comes after them moves
	using patched_edits = std::vector<std::pair<std::size_t, std::size_t>>;
	patched_edits const statements{{0, 1}, {0, 3}, {1, 0}, {1, 1}, {1, 2}, {1, 3}, {2, 0}};

	SUBCASE("the whole tape") {
		world_tape_patch::PatchedSegment patched;
		auto const failure{world_tape_patch::PatchSegment(a.tape, a.table.statements, prepared, scenario, patched)};
		INFO(failure);
		REQUIRE(failure.empty());
		CHECK(patched.tape == b.tape);
		CHECK(patched.statements == b.table.statements);
		auto found{patched.patched};
		std::ranges::sort(found);
		CHECK(found == statements);
	}
	SUBCASE("each segment") {
		std::vector<world_logic_cache::segment> segmentsa;
		std::vector<world_logic_cache::segment> segmentsb;
		REQUIRE(world_logic_cache::split_tape({a.tape, a.files, a.includes}, a.table, segmentsa).empty());
		REQUIRE(world_logic_cache::split_tape({b.tape, b.files, b.includes}, b.table, segmentsb).empty());
		REQUIRE(segmentsa.size() == segmentsb.size());
		REQUIRE(std::ranges::count_if(segmentsa, [](world_logic_cache::segment const &Part) { return Part.shared != 0; }) == 2);
		// the map, cut in two, is held whole by neither of its runs, so that neither is taken over for the whole include by a load of
		// another version of the scenario file (world_logic_cache::segment::opening)
		CHECK(std::ranges::none_of(segmentsa, [](world_logic_cache::segment const &Part) { return Part.opening != static_cast<std::size_t>(-1); }));
		patched_edits found;
		for (std::uint32_t index = 0; index < segmentsa.size(); ++index) {
			INFO(index);
			world_tape_patch::PatchedSegment patched;
			auto const failure{world_tape_patch::PatchSegment(segmentsa[index].tape, statementsOf(a.table, index), prepared, scenario, patched)};
			INFO(failure);
			REQUIRE(failure.empty());
			CHECK(patched.tape == segmentsb[index].tape);
			auto const expected{statementsOf(b.table, index)};
			CHECK(std::ranges::equal(patched.statements, expected));
			found.insert(found.end(), patched.patched.begin(), patched.patched.end());
		}
		std::ranges::sort(found);
		CHECK(found == statements);
	}
}

TEST_CASE("an edit which changes more than numbers is refused, with its reason") {
	test::scratch_folder const folder{"tape_patch_refused"};
	std::string const scenario{"node 100 0 7 model 1.0 0.0 2.0 0 Dom.t3d none endmodel\n"
	                           "node -1 0 t_a track normal 100 1.435 0.25 0.5 15 0 flat vis rail 1 tex 0 0.2 event0 101 endtrack\n"};
	folder.write("a.scn", scenario);
	auto const refused{[&folder, &scenario](std::string const &Old, std::string const &New) { return refusal(folder, scenario, Old, New); }};
	// the track up to the name of its event
	std::string const track{"node -1 0 t_a track normal 100 1.435 0.25 0.5 15 0 flat vis rail 1 tex 0 0.2 event0 "};
	SUBCASE("a node renamed") {
		CHECK(refused("node 100 0 7 model", "node 100 0 8 model").ends_with(R"(the name "7" becomes "8")"));
		CHECK(refused("node 100 0 7 model", "node 100 0 dom model").ends_with(R"("7" becomes "dom", only numbers may change)"));
	}
	SUBCASE("a token added") {
		CHECK(refused("0 Dom.t3d none endmodel", "0 0 Dom.t3d none endmodel").ends_with("4 tokens become 5"));
	}
	SUBCASE("the name of an event changed") {
		CHECK(refused(track + "101", track + "102").ends_with(R"(the name "101" becomes "102")"));
	}
	SUBCASE("the case of a model changed") {
		CHECK(refused("Dom.t3d", "dom.t3d").ends_with(R"("Dom.t3d" becomes "dom.t3d", the case changed)"));
	}
	SUBCASE("the place of a refusal") {
		CHECK(refused(track + "101", track + "102").starts_with(std::format(R"("{}a.scn":2: )", folder.path())));
	}
}

TEST_CASE("an edit which leaves a comment open at the end of its span, before or after, is refused") {
	// the comment goes on past the span in the file, so what follows the span reads otherwise than the tokens of the span say: a
	// recording of the new text drops the tokens a comment opened takes, or holds those a comment removed gave back
	test::scratch_folder const folder{"tape_patch_comment"};
	std::string const scenario{"node 100 0 M_a model 1.0 0.0 2.0 0 Dom.t3d none endmodel // the house\n"
	                           "node 100 0 M_b model 3.0 0.0 4.0 0 Dom.t3d none endmodel\n"};
	folder.write("a.scn", scenario);
	auto const refused{[&folder, &scenario](std::string const &Old, std::string const &New) { return refusal(folder, scenario, Old, New); }};
	SUBCASE("a line comment opened") {
		CHECK(refused("node 100 0 M_a model 1.0", "node 100 0 M_a model 1.0 //").ends_with("the new text leaves a comment or a quote open at the end of its span"));
	}
	SUBCASE("a block comment opened and not closed") {
		CHECK(refused("node 100 0 M_b model 3.0", "node 100 0 M_b model 3.0 /*").ends_with("the new text leaves a comment or a quote open at the end of its span"));
	}
	SUBCASE("a line comment removed") {
		CHECK(refused("node 100 0 M_a model 1.0 0.0 2.0 0 Dom.t3d none endmodel //", "node 100 0 M_a model 1.0 0.0 2.0 0 Dom.t3d none endmodel")
		          .ends_with("the old text leaves a comment or a quote open at the end of its span"));
	}
	SUBCASE("a comment closed in the span may change") {
		CHECK(refused("node 100 0 M_a model 1.0 0.0 2.0 0 Dom.t3d none endmodel // the house", "node 100 0 M_a model 1.5 0.0 2.0 0 Dom.t3d none endmodel // a house").empty());
	}
}

TEST_CASE("an edit of a number which is or may be a name is refused") {
	// the statement table and the bindings of the regions go by the names: of the nodes, the events and the trainsets, and the names
	// the statements refer to. only the numbers of the statements which hold no name but at known places may change
	test::scratch_folder const folder{"tape_patch_names"};
	std::string const scenario{"event 5 multiple 0 none ev_a endevent\n"
	                           "event ev_m multiple 0 none 7 endevent\n"
	                           "node -1 0 mc memcell 0 0 0 text 1 2 8 endmemcell\n"
	                           "node -1 0 t_a track normal 100 1.435 0.25 0.5 15 0 flat vis rail 1 tex 0 0.2 event0 101 friction 102 endtrack\n"
	                           "trainset 9 t_a 0 0 node -1 0 v1 dynamic pkp ep07 ep07 t_a 10 headdriver 3 enddynamic endtrainset\n"
	                           "origin 1 2 3\n"
	                           "camera 1 2 3 0 0 0 1 endcamera\n"
	                           "endorigin\n"};
	folder.write("a.scn", scenario);
	auto const refused{[&folder, &scenario](std::string const &Old, std::string const &New) { return refusal(folder, scenario, Old, New); }};
	std::string const track{"node -1 0 t_a track normal 100 1.435 0.25 0.5 15 0 flat vis rail 1 tex 0 0.2 event0 101 friction "};
	SUBCASE("the name of an event") {
		CHECK(refused("event 5 multiple", "event 6 multiple").ends_with(R"(the name "5" becomes "6")"));
	}
	SUBCASE("an event an event sets off") {
		CHECK(refused("event ev_m multiple 0 none 7", "event ev_m multiple 0 none 8").ends_with(R"("7" becomes "8" in a statement whose numbers may be names)"));
	}
	SUBCASE("the track of a memory cell") {
		CHECK(refused("node -1 0 mc memcell 0 0 0 text 1 2 8", "node -1 0 mc memcell 0 0 0 text 1 2 9").ends_with(R"("8" becomes "9" in a statement whose numbers may be names)"));
	}
	SUBCASE("the memory cell of the friction of a track") {
		CHECK(refused(track + "102", track + "103").ends_with(R"(the name "102" becomes "103")"));
	}
	SUBCASE("the name of a trainset") {
		CHECK(refused("trainset 9 t_a", "trainset 10 t_a").ends_with(R"(the name "9" becomes "10")"));
	}
	SUBCASE("a span which begins amid a statement") {
		CHECK(refused("101", "104").ends_with(R"("101" becomes "104" in a statement whose numbers may be names)"));
	}
	SUBCASE("the numbers of a transformation and of a camera may change") {
		CHECK(refused("origin 1 2 3", "origin 1.5 2 -3").empty());
		CHECK(refused("camera 1 2 3", "camera 1 2.5 3").empty());
	}
}

TEST_CASE("a patch of a tape which doesn't hold the old text is refused") {
	test::scratch_folder const folder{"tape_patch_stale"};
	writeScenario(folder);
	auto const recorded{record(folder, "a.scn")};
	// the text before the edit isn't the one the tape was recorded from: another number where the edit is
	auto stale{scenarioFile};
	stale.replace(stale.find("10.0 0.0 20.0"), 4, "11.0");
	std::vector<world_tape_patch::FileEdits> const edits{
	    {folder.path() + "a.scn", stale, {change(stale, "node 100 0 M_a model 11.0 0.0 20.0", "node 100 0 M_a model 12.0 0.0 20.0")}}};
	std::vector<world_tape_patch::PreparedFile> prepared;
	REQUIRE(world_tape_patch::PrepareEdits(edits, folder.path(), true, prepared).empty());
	world_tape_patch::PatchedSegment patched;
	auto const failure{world_tape_patch::PatchSegment(recorded.tape, recorded.table.statements, prepared, folder.path() + "a.scn", patched)};
	CHECK(failure == std::format(R"(the tape holds "10.0" where the text edited at "{}a.scn":2 held "11.0")", folder.path()));
}
