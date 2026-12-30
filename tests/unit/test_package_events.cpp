#include "stdafx.h"
#include "doctest.h"
#include "scratch.h"

#include <algorithm>
#include <filesystem>
#include <sstream>
#include <string>
#include <vector>

#include "imgui/imgui.h"
#include "tools/package/packagecommands.h"
#include "tools/package/packagedocument.h"
#include "tools/package/packageevents.h"
#include "tools/package/packagegui.h"
#include "world/worldsource.h"

// the events of a package in eu07-package (tools/package/packageevents.h): read by the game's own parser of the events, listed with
// what they refer to and what names them, and edited, added and deleted as edits of their runs, saved through the game's writer

namespace {

namespace fs = std::filesystem;

constexpr std::uint64_t region{0x0123456789abcdefULL};

struct EventsScratch {
	fs::path path;
	explicit EventsScratch(std::string const &name) : path(test::scratch_path("package_events_" + name)) {
		fs::remove_all(path);
		fs::create_directories(path);
	}
	EventsScratch(EventsScratch const &) = delete;
	EventsScratch &operator=(EventsScratch const &) = delete;
	~EventsScratch() {
		std::error_code error;
		fs::remove_all(path, error);
	}
};

// a package with a cell, a track and a launcher in the run of a region, and events in the run of the whole package
fs::path writePackage(fs::path const &folder) {
	world_source::package package;
	package.file = "scenery/sample/map.scm";
	package.stands_for = "include sample/map.scm end\n";
	package.runs.emplace_back(0,
	                          "// the logic\n"
	                          "event ev_open multiple 0 none ev_set ev_log endevent\n"
	                          "event ev_set updatevalues 1.5 cell_a text 1 2 endevent\n"
	                          "  event ev_log logvalues 0 cell_a endevent  \n"
	                          "event ev_copy copyvalues 0 cell_a cell_b endevent\n",
	                          false, "scenery/sample/map.scm");
	package.runs.emplace_back(region,
	                          "node -1 0 cell_a memcell 10 0 20 text 1 2 none endmemcell\n"
	                          "node 1000 0 track_a track normal 100 1.435 0.2 20 10 0 1.5 vis\nevent1 ev_open\nendtrack\n"
	                          "node -1 0 launcher_a eventlauncher 10 0 20 5 none 0 ev_set end\n",
	                          false, "scenery/sample/map.scm");
	package.files = {"scenery/sample/map.scm"};
	package.stamps = {{100, 0x1d000000, 0x1111}};
	package.binary = true;
	auto const path{folder / "map.0a0b0c0d.eu07"};
	REQUIRE(world_source::write(path.string(), package).empty());
	return path;
}

std::vector<std::string> namesOf(package_tool::EventIndex const &index, std::vector<std::size_t> const &events) {
	std::vector<std::string> names;
	for (auto const event : events)
		names.push_back(index.Events()[event].statement.name);
	return names;
}

std::size_t eventNamed(package_tool::Document const &document, std::string const &name) {
	auto const &events{document.Events().Events()};
	auto const found{std::ranges::find_if(events, [&name](package_tool::EventEntry const &entry) { return entry.statement.name == name; })};
	REQUIRE(found != events.end());
	return static_cast<std::size_t>(found - events.begin());
}

} // namespace

TEST_CASE("an event statement is taken only when the game's parser of the events takes it") {
	auto const multiple{package_tool::CheckEvent("event Ev_A multiple 0 none ev_b else ev_c endevent")};
	CHECK(multiple.refusal.empty());
	CHECK(multiple.name == "ev_a");
	CHECK(multiple.type == "multiple");
	CHECK(multiple.names == std::vector<std::string>{"ev_b", "ev_c"});
	auto const copy{package_tool::CheckEvent("// a comment\nevent ev_copy copyvalues 0 cell_a|cell_c cell_b 3 endevent // after it\n")};
	CHECK(copy.refusal.empty());
	CHECK(copy.names == std::vector<std::string>{"cell_a", "cell_c", "cell_b"});

	CHECK(package_tool::CheckEvent("event ev_a teleport 0 none endevent").refusal.find("unrecognized type \"teleport\"") != std::string::npos);
	CHECK(package_tool::CheckEvent("event ev_a multiple 0 none ev_b").refusal.find("endevent") != std::string::npos);
	CHECK(package_tool::CheckEvent("event ev_a multiple 0 none endevent event ev_b multiple 0 none endevent").refusal.find("one event statement") != std::string::npos);
	CHECK(package_tool::CheckEvent("event ev_a multiple 0 none endevent node -1 0 c memcell 0 0 0 none 0 0 none endmemcell").refusal.find("one event statement")
	      != std::string::npos);
	CHECK(package_tool::CheckEvent("event ev_a multiple 0 none endevent end").refusal.find("nothing after it") != std::string::npos);
	CHECK(package_tool::CheckEvent("rotate 0 0 0").refusal.find("one event statement") != std::string::npos);
	CHECK(package_tool::CheckEvent("").refusal.find("one event statement") != std::string::npos);
}

TEST_CASE("the events of a package are listed with what they refer to and what names them") {
	EventsScratch folder{"list"};
	auto const path{writePackage(folder.path)};
	package_tool::Document document;
	REQUIRE(document.Open(path / "package.eu07") == "");
	auto const &index{document.Events()};
	REQUIRE(index.Events().size() == 4);
	CHECK(namesOf(index, index.Filter("")) == std::vector<std::string>{"ev_open", "ev_set", "ev_log", "ev_copy"});
	CHECK(namesOf(index, index.Filter("VALUES")) == std::vector<std::string>{"ev_set", "ev_log", "ev_copy"});
	CHECK(namesOf(index, index.Filter("cell_b")) == std::vector<std::string>{"ev_copy"});
	CHECK(document.EventText(1) == "event ev_set updatevalues 1.5 cell_a text 1 2 endevent");
	CHECK(document.RunLabel(1).find(world_source::region_file_name(region, true)) != std::string::npos);

	auto const callers{index.Callers("ev_set")};
	REQUIRE(callers.size() == 2);
	CHECK(callers[0].kind == "event multiple");
	CHECK(callers[0].name == "ev_open");
	CHECK(callers[1].kind == "node eventlauncher");
	CHECK(callers[1].name == "launcher_a");
	CHECK(callers[1].source == 1);
	auto const track{index.Callers("ev_open")};
	REQUIRE(track.size() == 1);
	CHECK(track[0].name == "track_a");
	CHECK(index.Knows("cell_a"));
	CHECK_FALSE(index.Knows("cell_b"));
}

TEST_CASE("events edited, added and deleted are saved into their runs, and the game reads them so") {
	EventsScratch folder{"edit"};
	auto const path{writePackage(folder.path)};
	package_tool::Document document;
	REQUIRE(document.Open(path / "package.eu07") == "");
	std::vector<std::string> warnings;

	// refused: nothing changes
	CHECK(document.EditEvent(eventNamed(document, "ev_set"), "event ev_set teleport 0 cell_a endevent", warnings).find("doesn't take it") != std::string::npos);
	CHECK(document.EditEvent(eventNamed(document, "ev_set"), "event ev_set multiple 0 none endevent\n//$x 4\n", warnings).find("mark of the runs") != std::string::npos);
	CHECK_FALSE(document.Dirty());

	// edited in place; a name no event or node has is a warning, as it may be in another package
	REQUIRE(document.EditEvent(eventNamed(document, "ev_set"), "event ev_set updatevalues 3 cell_a text 5 6 endevent", warnings) == "");
	CHECK(warnings.empty());
	REQUIRE(document.EditEvent(eventNamed(document, "ev_open"), "event ev_open multiple 0 none ev_set ev_elsewhere endevent", warnings) == "");
	REQUIRE(warnings.size() == 1);
	CHECK(warnings[0].find("\"ev_elsewhere\"") != std::string::npos);
	// a new event goes into the run of the first node it names; with none, into the last run of the logic
	warnings.clear();
	std::size_t added{0};
	REQUIRE(document.AddEvent("event ev_new updatevalues 0 cell_a text 7 8 endevent", warnings, added) == "");
	CHECK(warnings.empty());
	CHECK(added == eventNamed(document, "ev_new"));
	CHECK(document.Events().Events()[added].source == 1);
	REQUIRE(document.AddEvent("event ev_far multiple 0 none ev_log endevent", warnings, added) == "");
	CHECK(document.Events().Events()[eventNamed(document, "ev_far")].source == 1);
	REQUIRE(document.AddEvent("event ev_far multiple 0 none endevent", warnings, added) == "");
	CHECK(warnings.back().find("is there already") != std::string::npos);
	// the second of the name: its own place, not that of the first
	CHECK(added == eventNamed(document, "ev_far") + 1);
	// deleted with its line
	REQUIRE(document.DeleteEvent(eventNamed(document, "ev_log")) == "");
	CHECK(document.Events().Events().size() == 6);
	REQUIRE(document.Save() == "");

	// the package read again by the game's reader, its events by the game's parser
	world_source::package read;
	REQUIRE(world_source::ReadPackage(path.string(), read).empty());
	CHECK(read.runs[0].text
	      == "// the logic\n"
	         "event ev_open multiple 0 none ev_set ev_elsewhere endevent\n"
	         "event ev_set updatevalues 3 cell_a text 5 6 endevent\n"
	         "event ev_copy copyvalues 0 cell_a cell_b endevent\n");
	CHECK(read.runs[1].text.ends_with("node -1 0 launcher_a eventlauncher 10 0 20 5 none 0 ev_set end\n"
	                                  "event ev_new updatevalues 0 cell_a text 7 8 endevent\n"
	                                  "event ev_far multiple 0 none ev_log endevent\n"
	                                  "event ev_far multiple 0 none endevent\n"));
	std::vector<package_tool::EventSource> sources;
	for (std::size_t run = 0; run < read.runs.size(); ++run)
		sources.emplace_back(run, read.runs[run].text);
	package_tool::EventIndex const loaded{sources};
	CHECK(std::ranges::all_of(loaded.Events(), [](package_tool::EventEntry const &entry) { return entry.check.refusal.empty(); }));
	auto const set{std::ranges::find_if(loaded.Events(), [](package_tool::EventEntry const &entry) { return entry.statement.name == "ev_set"; })};
	REQUIRE(set != loaded.Events().end());
	CHECK(set->check.names == std::vector<std::string>{"cell_a"});
}

TEST_CASE("a new event which names a model of the surroundings goes into the logic, which is read at the start") {
	EventsScratch folder{"surroundings"};
	world_source::package package;
	package.file = "scenery/sample/map.scm";
	package.stands_for = "include sample/map.scm end\n";
	package.runs.emplace_back(region, "node -1 0 cell_a memcell 10 0 20 text 1 2 none endmemcell\n", false, "scenery/sample/map.scm");
	package.runs.emplace_back(region, "node 500 0 lamp_a model 10 0 20 0 lamp.t3d none endmodel\n", true, "scenery/sample/map.scm");
	package.files = {"scenery/sample/map.scm"};
	package.stamps = {{100, 0x1d000000, 0x1111}};
	package.binary = true;
	auto const path{folder.path / "map.0a0b0c0d.eu07"};
	REQUIRE(world_source::write(path.string(), package).empty());

	package_tool::Document document;
	REQUIRE(document.Open(path / "package.eu07") == "");
	std::vector<std::string> warnings;
	std::size_t added{0};
	REQUIRE(document.AddEvent("event ev_lamp lights 0 lamp_a 1 endevent", warnings, added) == "");
	CHECK(warnings.empty());
	CHECK(document.Events().Events()[added].source == 0);
	REQUIRE(document.Save() == "");
	world_source::package read;
	REQUIRE(world_source::ReadPackage(path.string(), read).empty());
	CHECK(read.runs[0].text.find("ev_lamp") != std::string::npos);
	CHECK(read.runs[1].text.find("ev_lamp") == std::string::npos);
}

TEST_CASE("the statements the game would hang on or read past are refused") {
	// a word too many or mistyped after the values of an updatevalues: the game skips it now, and says so, where it never ended before
	CHECK(package_tool::CheckEvent("event e updatevalues 0 cell_a text 1 2 3 endevent").refusal.find("unknown word \"3\"") != std::string::npos);
	CHECK(package_tool::CheckEvent("event e updatevalues 0 cell_a text 1 2 conditon trackfree endevent").refusal.find("unknown word \"conditon\"") != std::string::npos);
	CHECK(package_tool::CheckEvent("event e updatevalues 0 cell_a text 1 2 condition trackfree endevent").refusal == "");
	// a value missing: the parser takes endevent for it
	CHECK(package_tool::CheckEvent("event e updatevalues 0 cell_a text 1 endevent").refusal.find("a value is missing") != std::string::npos);
	CHECK(package_tool::CheckEvent("event e trackvel 0 t1 endevent").refusal.find("a value is missing") != std::string::npos);
	CHECK(package_tool::CheckEvent("event e trackvel 0 t1 40 endevent").refusal == "");
	// a comment after endevent which isn't closed would take in what follows the statement
	CHECK(package_tool::CheckEvent("event e multiple 0 none a endevent /* note").refusal.find("isn't closed") != std::string::npos);
	CHECK(package_tool::CheckEvent("event e multiple 0 none a endevent /* note */").refusal == "");
	// a statement without its endevent, and another on the next line: two statements, not one with the second taken in
	CHECK(package_tool::CheckEvent("event a trackvel 0 t1 40\nevent b multiple 0 none c endevent").refusal.find("one event statement") != std::string::npos);
	// quotes glue a word, comments and all, as the parser reads them
	auto const quoted{package_tool::CheckEvent("event e updatevalues 0 cell_a \"a//b\" 1 2 endevent")};
	CHECK(quoted.refusal == "");
	// the names of a sound and of the cell of a texture
	CHECK(package_tool::CheckEvent("event s sound 0 snd_a|snd_b 1 endevent").names == std::vector<std::string>{"snd_a", "snd_b"});
	CHECK(package_tool::CheckEvent("event t texture 0 model_a 1 skin.dds cell_t endevent").names == std::vector<std::string>{"model_a", "cell_t"});
}

TEST_CASE("a statement without its endevent is listed refused, and taken away alone") {
	std::string const text{"event ev_a trackvel 0 t1 40\n"
	                       "node -1 0 cell_a memcell 10 0 20 text 1 2 none endmemcell\n"
	                       "event ev_b multiple 0 none ev_c endevent\n"
	                       "include x.inc ev_c 1.5 end\n"};
	std::vector<package_tool::EventStatement> events;
	std::vector<package_tool::NodeMention> nodes;
	package_tool::ScanText(text, events, nodes);
	REQUIRE(events.size() == 2);
	CHECK(text.substr(events[0].begin, events[0].end - events[0].begin) == "event ev_a trackvel 0 t1 40");
	CHECK(events[1].name == "ev_b");
	std::vector<package_tool::EventSource> const sources{{0, text}};
	package_tool::EventIndex const index{sources};
	CHECK(index.Events()[0].check.refusal.find("endevent") != std::string::npos);
	// the parameters of an include may name events of the package (its templates)
	auto const callers{index.Callers("ev_c")};
	REQUIRE(callers.size() == 2);
	CHECK(callers[1].kind == "include");
	CHECK(callers[1].name == "x.inc");
	// the numbers with a fraction name nothing
	CHECK(std::ranges::find(nodes.back().words, "1.5") == nodes.back().words.end());
}

TEST_CASE("a new event goes ahead of the end of the origin of its run, and a comment closing a statement keeps to its line") {
	EventsScratch folder{"origin"};
	world_source::package package;
	package.file = "scenery/sample/map.scm";
	package.stands_for = "include sample/map.scm end\n";
	package.runs.emplace_back(region,
	                          "rotate 0 0 0\norigin 100 0 200\n"
	                          "node -1 0 cell_a memcell 10 0 20 text 1 2 none endmemcell\n"
	                          "event ev_a multiple 0 none endevent event ev_b multiple 0 none endevent\n"
	                          "endorigin\n",
	                          false, "scenery/sample/map.scm");
	package.files = {"scenery/sample/map.scm"};
	package.stamps = {{100, 0x1d000000, 0x1111}};
	package.binary = true;
	auto const path{folder.path / "map.0a0b0c0d.eu07"};
	REQUIRE(world_source::write(path.string(), package).empty());
	package_tool::Document document;
	REQUIRE(document.Open(path / "package.eu07") == "");
	std::vector<std::string> warnings;
	std::size_t added{0};
	REQUIRE(document.AddEvent("event ev_put putvalues 0 cell_a 1 2 3 text 1 2 endevent", warnings, added) == "");
	REQUIRE(document.EditEvent(eventNamed(document, "ev_a"), "event ev_a multiple 0 none endevent // a note", warnings) == "");
	REQUIRE(document.Save() == "");
	world_source::package read;
	REQUIRE(world_source::ReadPackage(path.string(), read).empty());
	CHECK(read.runs[0].text
	      == "rotate 0 0 0\norigin 100 0 200\n"
	         "node -1 0 cell_a memcell 10 0 20 text 1 2 none endmemcell\n"
	         "event ev_a multiple 0 none endevent // a note\n event ev_b multiple 0 none endevent\n"
	         "event ev_put putvalues 0 cell_a 1 2 3 text 1 2 endevent\n"
	         "endorigin\n");
	CHECK(document.Events().Events().size() == 3);
}

TEST_CASE("an event of Windows-1250 whose letters read as UTF-8 too is shown and edited in Windows-1250") {
	EventsScratch folder{"cp1250"};
	world_source::package package;
	package.file = "scenery/sample/map.scm";
	package.stands_for = "include sample/map.scm end\n";
	// "RÓŻANA" in Windows-1250: D3 AF is a valid sequence of UTF-8 as well
	package.runs.emplace_back(0, "event R\xd3\xaf" "ANA multiple 0 none endevent\n", false, "scenery/sample/map.scm");
	package.files = {"scenery/sample/map.scm"};
	package.stamps = {{100, 0x1d000000, 0x1111}};
	package.binary = true;
	auto const path{folder.path / "map.0a0b0c0d.eu07"};
	REQUIRE(world_source::write(path.string(), package).empty());
	package_tool::Document document;
	REQUIRE(document.Open(path / "package.eu07") == "");
	CHECK(document.EventText(0) == "event R\xc3\x93\xc5\xbb" "ANA multiple 0 none endevent");
	CHECK(document.ShownName(document.Events().Events()[0].statement.name) == "r\xc3\x93\xc5\xbb" "ana");
	std::vector<std::string> warnings;
	REQUIRE(document.EditEvent(0, "event R\xc3\x93\xc5\xbb" "ANA multiple 5 none endevent", warnings) == "");
	REQUIRE(document.Save() == "");
	world_source::package read;
	REQUIRE(world_source::ReadPackage(path.string(), read).empty());
	CHECK(read.runs[0].text == "event R\xd3\xaf" "ANA multiple 5 none endevent\n");
}

TEST_CASE("the view of the events is drawn, and edits through it") {
	EventsScratch folder{"view"};
	auto const path{writePackage(folder.path)};
	ImGui::CreateContext();
	auto &io{ImGui::GetIO()};
	io.IniFilename = nullptr;
	io.DisplaySize = ImVec2{1280.f, 800.f};
	io.DeltaTime = 1.f / 60.f;
	unsigned char *pixels{nullptr};
	auto width{0};
	auto height{0};
	io.Fonts->GetTexDataAsRGBA32(&pixels, &width, &height);
	auto const frame{[](package_tool::Window &window) {
		ImGui::NewFrame();
		window.Draw();
		ImGui::Render();
		return ImGui::GetDrawData()->TotalVtxCount;
	}};
	package_tool::Window window;
	window.Open(path / "package.eu07");
	window.ShowEvents(true);
	CHECK(frame(window) > 0);
	auto &view{window.Events()};
	view.Select(window.CurrentDocument(), "ev_set");
	CHECK(frame(window) > 0);
	view.SetText("event ev_set updatevalues 0 cell_a text 9 9 endevent");
	auto document{window.CurrentDocument()};
	auto const applied{view.Apply(document)};
	REQUIRE(applied.has_value());
	CHECK_FALSE(applied->error);
	view.SetText("event ev_set nothing endevent");
	auto const refused{view.Apply(document)};
	REQUIRE(refused.has_value());
	CHECK(refused->error);
	view.BeginNew();
	CHECK(frame(window) > 0);
	view.SetFilter("cell_a");
	CHECK(frame(window) > 0);
	// an edit keeps the event selected, the second of a repeated name too
	view.BeginNew();
	view.SetText("event ev_set multiple 0 none endevent");
	REQUIRE(view.Apply(document).has_value());
	auto const second{document.Events().Events().size() - 1};
	view.SetText("event ev_set multiple 7 none endevent");
	REQUIRE_FALSE(view.Apply(document)->error);
	CHECK(document.EventText(second) == "event ev_set multiple 7 none endevent");
	CHECK(document.EventText(eventNamed(document, "ev_set")) == "event ev_set updatevalues 0 cell_a text 9 9 endevent");
	CHECK_FALSE(view.Pending(document));
	view.SetText("event ev_set multiple 8 none endevent");
	CHECK(view.Pending(document));
	REQUIRE(document.DeleteEvent(second) == "");
	view.Reset();
	view.Select(document, "ev_copy");
	auto const deleted{view.Delete(document)};
	REQUIRE(deleted.has_value());
	CHECK_FALSE(deleted->error);
	CHECK(document.Events().Events().size() == 3);
	ImGui::DestroyContext();
}

TEST_CASE("the command line lists the events of a package, those of a filter only") {
	EventsScratch folder{"command"};
	auto const path{writePackage(folder.path)};
	std::ostringstream out;
	std::ostringstream errors;
	CHECK(package_tool::RunCommand({"events", (path / "package.eu07").string(), "cell_b"}, {}, out, errors) == 0);
	CHECK(out.str().starts_with("ev_copy\tcopyvalues\trun 0"));
	CHECK(std::ranges::count(out.str(), '\n') == 1);
	out.str({});
	CHECK(package_tool::RunCommand({"events", (path / "package.eu07").string()}, {}, out, errors) == 0);
	CHECK(std::ranges::count(out.str(), '\n') == 4);
	CHECK(package_tool::RunCommand({"events"}, {}, out, errors) == 2);
}

TEST_CASE("a word is looked for in every part of a package") {
	EventsScratch folder{"everywhere"};
	auto const path{writePackage(folder.path)};
	package_tool::Window window;
	window.Open(path / "package.eu07");
	window.ShowContents();
	window.Search("EV_COPY");
	CHECK(window.SearchEverywhere());
	window.Search("a word nobody wrote");
	CHECK_FALSE(window.SearchEverywhere());
}

TEST_CASE("the names of the events and of what uses them are kept as written, beside the ones the parser compares") {
	std::vector<package_tool::EventStatement> events;
	std::vector<package_tool::NodeMention> nodes;
	package_tool::ScanText("event Mac_WjazdB multiple 0 none endevent\nevent \"Two Words\" multiple 0 none endevent\nnode -1 0 Tor_1 track normal end\ninclude Tpl/A.inc Mac_WjazdB end\n", events, nodes);
	REQUIRE(events.size() == 2);
	CHECK(events[0].name == "mac_wjazdb");
	CHECK(events[0].written == "Mac_WjazdB");
	CHECK(events[1].written == "Two Words");
	REQUIRE(nodes.size() == 2);
	CHECK(nodes[0].written == "Tor_1");
	CHECK(nodes[1].written == "Tpl/A.inc");
}
