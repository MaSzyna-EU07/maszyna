#include "stdafx.h"

#include "doctest.h"

#include <algorithm>
#include <filesystem>
#include <fstream>
#include <memory>
#include <stdexcept>
#include <stop_token>
#include <string>
#include <string_view>
#include <vector>

#include "tools/package/packagenames.h"
#include "tools/package/packagescripthelp.h"
#include "world/worldsourcechecks.h"

// the names of a scenery for the script of eu07-package (tools/package/packagenames.h)

namespace {

namespace fs = std::filesystem;

struct NamesScratch {
	fs::path path;
	explicit NamesScratch(std::string const &name) : path(fs::path{EU07_UNIT_TESTS_SCRATCH} / "package_names" / name / "scenery") {
		fs::remove_all(path);
		fs::create_directories(path);
	}
	NamesScratch(NamesScratch const &) = delete;
	NamesScratch &operator=(NamesScratch const &) = delete;
	~NamesScratch() {
		std::error_code error;
		fs::remove_all(path.parent_path(), error);
	}
	void Write(fs::path const &file, std::string_view const text) const {
		fs::create_directories((path / file).parent_path());
		std::ofstream{path / file, std::ios::binary} << text;
	}
};

// what a reading of the names ends with when it fails
struct NamesNotRead : std::runtime_error {
	using std::runtime_error::runtime_error;
};

void writeOutside(fs::path const &path) {
	std::ofstream{path, std::ios::binary} << "event outside multiple 0 none endevent\n";
}

} // namespace

TEST_CASE("the names of a file are read with their lines, comments and the lists of numbers passed over") {
	auto const names{package_tool::ReadNames("// event no multiple 0 none endevent\nevent One multiple 0 none two endevent\n/* node -1 0 no model\n*/ node -1 0 Cell memcell 0 0 0 t 1 2 none endmemcell\n"
	                                         "node -1 0 none triangles event 0 0 0 0 0 0 0 0 endtri node -1 0 Track track normal 1 isolated Iz1 event2 One endtrack\n"
	                                         "include tpl/a.inc \"two words\" (p1) end\n")};
	REQUIRE(names.defined.size() == 4);
	CHECK(names.defined[0].name == "One");
	CHECK(names.defined[0].kind == "event");
	CHECK(names.defined[0].line == 2);
	CHECK(names.defined[1].name == "Cell");
	CHECK(names.defined[1].kind == "memcell");
	CHECK(names.defined[1].line == 4);
	CHECK(names.defined[2].name == "Track");
	CHECK(names.defined[3].name == "Iz1");
	CHECK(names.defined[3].kind == "isolated circuit");
	REQUIRE(names.included.size() == 1);
	CHECK(names.included[0].file == "tpl/a.inc");
	CHECK(names.included[0].parameters == std::vector<std::string>{"two words", "(p1)"});
}

TEST_CASE("the names of the scenarios which include a file are those of all their files, the ones made by templates among them") {
	NamesScratch const folder{"scenario"};
	folder.Write("one.scn", "include map/events.ctr end\ninclude map/map.scm end\n");
	folder.Write("two.scn", "include other.scm end\n");
	folder.Write("three.scn", "include map/list.scm end\n");
	folder.Write("map/list.scm", "include map\\Events.ctr end\nevent of_three multiple 0 none endevent\n");
	folder.Write("other.scm", "event elsewhere multiple 0 none endevent\n");
	folder.Write("map/events.ctr", "event start multiple 0 none sem_a_S1 endevent\n");
	folder.Write("map/map.scm", "include tpl/sem.inc sem_a 1 end\nnode -1 0 t1 track normal event2 start endtrack\n");
	folder.Write("tpl/sem.inc", "event (p1)_S1 multiple 0 none start endevent\ninclude tpl/light.inc (p1)_light end\n");
	folder.Write("tpl/light.inc", "node -1 0 (p1)(p2) model 0 0 0 0 a.t3d none endmodel\n");
	auto const names{package_tool::ReadSceneryNames(folder.path, "map/events.ctr", {})};
	CHECK(names.Scenarios() == std::vector<std::string>{"one.scn"});
	CHECK_FALSE(names.Incomplete());
	auto const *const signal{names.Find("SEM_A_s1")};
	REQUIRE(signal != nullptr);
	CHECK(names.Find("sem_a_s1") == signal);
	CHECK(signal->name == "sem_a_S1");
	CHECK(signal->places.front().file == "tpl/sem.inc");
	CHECK(names.Find("sem_a_lightnone") != nullptr);
	CHECK(names.Find("t1") != nullptr);
	CHECK(names.Find("start") != nullptr);
	CHECK(names.Find("elsewhere") == nullptr);

	auto const uses{package_tool::FindNameUses(folder.path, names.Files(), "start", 100, {})};
	REQUIRE(uses.size() == 2);
	CHECK(std::ranges::count(uses, std::string{"map/map.scm"}, &package_tool::NameUse::file) == 1);
	CHECK(uses.front().line + uses.back().line == 3);

	// a file no scenario includes, and one of a scenario which includes a file that isn't there
	CHECK(package_tool::ReadSceneryNames(folder.path, "map/none.ctr", {}).Scenarios().empty());
	folder.Write("four.scn", "include lost.scm end\ninclude lonely.ctr end\n");
	folder.Write("lonely.ctr", "event lonely multiple 0 none endevent\n");
	// a name which leads out of the folder is no file of the sceneries, whatever is there
	writeOutside(folder.path.parent_path() / "outside.ctr");
	folder.Write("six.scn", "include ../outside.ctr end\ninclude out.ctr end\n");
	folder.Write("out.ctr", "event inside multiple 0 none endevent\n");
	auto const inside{package_tool::ReadSceneryNames(folder.path, "out.ctr", {})};
	CHECK(inside.Find("inside") != nullptr);
	CHECK(inside.Find("outside") == nullptr);
	fs::remove(folder.path.parent_path() / "outside.ctr");
	// the game finds nothing in it either; one which is there and can't be read may define any name
	CHECK_FALSE(package_tool::ReadSceneryNames(folder.path, "lonely.ctr", {}).Incomplete());
	fs::create_directories(folder.path / "lost.scm");
	auto const incomplete{std::make_shared<package_tool::SceneryNames const>(package_tool::ReadSceneryNames(folder.path, "lonely.ctr", {}))};
	CHECK(incomplete->Incomplete());
	package_tool::Script script;
	script.SetText("event lonely multiple 0 none unknown endevent\n");
	script.CheckAll();
	package_tool::ScriptHelp help;
	help.SetNames(incomplete);
	CHECK(help.NameProblems(script).empty());
	// one a scenario includes by another file
	folder.Write("map/deep.ctr", "event deep multiple 0 none endevent\n");
	folder.Write("map/map2.scm", "include map/deep.ctr end\n");
	folder.Write("five.scn", "include map/map2.scm end\n");
	CHECK(package_tool::ReadSceneryNames(folder.path, "map/deep.ctr", {}).Scenarios() == std::vector<std::string>{"five.scn"});
	CHECK(package_tool::SceneryFolderOfFile(folder.path / "map" / "events.ctr") == folder.path);

	package_tool::Background<package_tool::SceneryNames> reader;
	reader.Begin([&folder](std::stop_token const &stop) { return package_tool::ReadSceneryNames(folder.path, "map/events.ctr", stop); });
	reader.Wait();
	auto const read{reader.Result()};
	REQUIRE(read != nullptr);
	CHECK(read->Find("t1") != nullptr);
	reader.Forget();
	CHECK(reader.Result() == nullptr);
	// an exception on the thread doesn't end the program: nothing is known then
	reader.Begin([](std::stop_token const &) -> package_tool::SceneryNames { throw NamesNotRead{"a name the code page hasn't"}; });
	reader.Wait();
	auto const thrown{reader.Result()};
	REQUIRE(thrown != nullptr);
	CHECK(thrown->Scenarios().empty());
}

TEST_CASE("the help of a script proposes what can stand at the cursor, finds the names and tells those nothing has") {
	NamesScratch const folder{"help"};
	folder.Write("one.scn", "include events.ctr end\ninclude map.scm end\n");
	std::string const text{"event Start multiple 0 none second Lost endevent\nevent second updatevalues 0 cell_a 1 2 3 endevent\nevent Start multiple 0 none second endevent\nnode -1 0 second memcell 0 0 0 t 1 2 none endmemcell\n"};
	folder.Write("events.ctr", text);
	folder.Write("map.scm", "node -1 0 Cell_A memcell 0 0 0 t 1 2 none endmemcell\nnode -1 0 Cell_B memcell 0 0 0 t 1 2 none endmemcell\n");
	world_source_checks::Register();
	package_tool::Script script;
	script.SetText(text);
	script.CheckAll();
	package_tool::ScriptHelp help;
	// while the names aren't read only what the script says itself is told
	REQUIRE(help.NameProblems(script).size() == 1);
	CHECK(script.LineOf(help.NameProblems(script).front().begin) == 2);
	help.SetNames(std::make_shared<package_tool::SceneryNames const>(package_tool::ReadSceneryNames(folder.path, "events.ctr", {})));
	auto const problems{help.NameProblems(script)};
	REQUIRE(problems.size() == 2);
	CHECK(text.substr(problems[0].begin, problems[0].end - problems[0].begin) == "Lost");

	CHECK(problems[0].severity == package_tool::Severity::warning);

	CHECK(help.NameAt(script, text.find("cell_a") + 2) == "cell_a");
	CHECK(help.NameAt(script, text.find("multiple 0") + 9).empty());
	CHECK(help.NameAt(script, 2).empty());
	CHECK(help.DefinedAt(script, "SECOND") == text.find("second updatevalues"));
	CHECK_FALSE(help.DefinedAt(script, "cell_a").has_value());
	CHECK(help.UsedAt(script, "second") == std::vector<std::size_t>{text.find("second Lost"), text.rfind("second endevent")});

	auto const proposed{[&help, &script](std::string const &written) {
		script.SetText(written);
		std::vector<std::string> words;
		for (auto const &completion : help.Complete(script, written.size()).words)
			words.push_back(completion.text);
		return words;
	}};
	CHECK(proposed("ev") == std::vector<std::string>{"event"});
	CHECK(proposed("event a mult") == std::vector<std::string>{"multiple"});
	CHECK(proposed("event a multiple 0 none cell_") == std::vector<std::string>{"Cell_A", "Cell_B"});
	CHECK(proposed("event a multiple 0 none _b") == std::vector<std::string>{"Cell_B"});
	CHECK(proposed("node -1 0 x memc") == std::vector<std::string>{"memcell"});
	auto const next{proposed("event a multiple 0 none second ")};
	REQUIRE(false == next.empty());
	CHECK(next.front() == "endevent");
	CHECK(proposed("event a").empty());
	// after a whole statement a new one begins
	auto const fresh{proposed("event a multiple 0 none b endevent\n")};
	CHECK(std::ranges::find(fresh, "event") != fresh.end());
	CHECK(std::ranges::find(fresh, "Cell_A") == fresh.end());
	// a scenario which joins the events of one name may have two of them
	folder.Write("one.scn", "config joinduplicatedevents 1 endconfig\ninclude events.ctr end\ninclude map.scm end\n");
	script.SetText(text);
	script.CheckAll();
	help.SetNames(std::make_shared<package_tool::SceneryNames const>(package_tool::ReadSceneryNames(folder.path, "events.ctr", {})));
	CHECK(help.NameProblems(script).size() == 1);
}
