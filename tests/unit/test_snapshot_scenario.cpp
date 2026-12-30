#include "stdafx.h"
#include "doctest.h"

#include "scratch.h"
#include "simulation/simulationsnapshotscenario.h"
#include "utilities/Globals.h"

#include <fstream>
#include <sstream>
#include <string>

// the scenario and the trainsets a simulation snapshot was taken with (simulation/simulationsnapshotscenario.cpp)

namespace {

namespace snapshot = simulation::snapshot;

// a folder of sceneries of the test, with the settings as they were given back at its end
struct sceneries {
	sceneries() { Global.asCurrentSceneryPath = folder.path(); }
	~sceneries()
	{
		Global.asCurrentSceneryPath = path;
		Global.SceneryFile = file;
		Global.trainset_overrides = trainsets;
	}
	sceneries(sceneries const &) = delete;
	sceneries &operator=(sceneries const &) = delete;

	// the bytes of a file there, "none" without it
	std::string read(std::string const &Name) const
	{
		std::ifstream input{folder.path(Name), std::ios::binary};
		if (false == input.is_open())
			return "none";
		std::ostringstream text;
		text << input.rdbuf();
		return text.str();
	}

	test::scratch_folder folder{"snapshot_scenario"};
	std::string path{Global.asCurrentSceneryPath};
	std::string file{Global.SceneryFile};
	std::unordered_map<int, std::string> trainsets{Global.trainset_overrides};
};

snapshot::document through_text(snapshot::scenario_state const &State)
{
	snapshot::document document;
	document.add("snapshot", "1");
	snapshot::set_scenario(document, State);
	document.add("player", "EP07-424");
	auto read{snapshot::parse(snapshot::to_text(document))};
	REQUIRE(read.problems.empty());
	REQUIRE(read.records == document.records);
	return read;
}

// everything a line of a scenario may have in it
constexpr std::string_view scenario{"//$n Zmigr\xf3" "d, \"towarowy\"\n"
                                    "\n"
                                    "include td.scm end // the scenery\n"
                                    "include\n"
                                    "endscenario endtrainset <> <a | b ; /* c */ (p1)\n"
                                    "trainset none t1 0 0.1\n"
                                    "\tnode -1 0 ST43-195 dynamic pkp\\st43_v1 st43-195 060Da 0 headdriver 3 0 enddynamic  \n"
                                    "endtrainset\n"};

} // namespace

TEST_CASE("snapshot: the text of the scenario and the trainsets chosen come back the same")
{
	snapshot::scenario_state state{"linie/td.scn", std::string{scenario}, {}};
	CHECK(snapshot::read_scenario(through_text(state)) == state);
	state.trainsets = {{6, "trainset none t1 0.000000 0.100000\nnode -1 0 EP07-424 dynamic pkp/ep07_v2 ep07-424 303e 0 headdriver 3 0 enddynamic\nendtrainset\n"}, {120, ""}};
	CHECK(snapshot::read_scenario(through_text(state)) == state);
	// the last line without its end
	state.text = "time 10:00 0 0 endtime";
	CHECK(snapshot::read_scenario(through_text(state)) == state);
	CHECK(snapshot::take_refusals().empty());
}

TEST_CASE("snapshot: a file written before the scenario was kept has none")
{
	snapshot::document document;
	document.add("snapshot", "1").set("scenery", "td.scn");
	CHECK_FALSE(snapshot::read_scenario(document).has_value());
	CHECK(snapshot::take_refusals().empty());
}

TEST_CASE("snapshot: a scenario outside of the folder of the sceneries, or another file, is refused")
{
	for (auto const *file : {"../eu07.scn", "C:/td.scn", "/td.scn", R"(\\host\td.scn)", "td.exe", "eu07.ini", ""})
	{
		CAPTURE(file);
		snapshot::document document;
		snapshot::set_scenario(document, {file, "text", {}});
		CHECK_FALSE(snapshot::read_scenario(document).has_value());
		CHECK(snapshot::take_refusals().size() == 1);
	}
	snapshot::document document;
	snapshot::set_scenario(document, {"td.scn", "text", {}});
	document.add("trainset", "1.5");
	document.add("trainset", "none");
	CHECK(snapshot::read_scenario(document).value_or(snapshot::scenario_state{}).trainsets.empty());
	CHECK(snapshot::take_refusals().size() == 2);
}

TEST_CASE("snapshot: a scenario without a line of text is refused, not written over its copy")
{
	snapshot::document document;
	snapshot::set_scenario(document, {"td.scn", "", {}});
	CHECK_FALSE(snapshot::read_scenario(document).has_value());
	CHECK(snapshot::take_refusals().size() == 1);
}

TEST_CASE("snapshot: the copy a launcher makes of a scenario is the same scenario")
{
	CHECK(snapshot::scenario_copy("td.scn") == "$td.scn");
	CHECK(snapshot::scenario_copy("$td.scn") == "$td.scn");
	CHECK(snapshot::scenario_copy("linie/td.scn") == "linie/$td.scn");
	CHECK(snapshot::same_scenario("$td.scn", "TD.scn"));
	CHECK(snapshot::same_scenario("linie\\$td.scn", "linie/td.scn"));
	CHECK_FALSE(snapshot::same_scenario("td.scn", "td2.scn"));
}

TEST_CASE("snapshot: a scenario which is as it was loads from its own file, with the trainsets chosen")
{
	sceneries const now;
	now.folder.write("td.scn", "include a.scm end\r\ntrainset none t1 0 0\r\nendtrainset\r\n");
	Global.SceneryFile = "td.scn";
	Global.trainset_overrides = {{2, "trainset none t1 0 0\nendtrainset\n"}};
	snapshot::scenario_loading();
	auto const &state{snapshot::loaded_scenario()};
	CHECK(state.text == "include a.scm end\ntrainset none t1 0 0\nendtrainset\n");

	Global.SceneryFile = "other.scn";
	Global.trainset_overrides = {{1, "other"}};
	CHECK(snapshot::put_back_scenario(state).empty());
	CHECK(Global.SceneryFile == "td.scn");
	CHECK(Global.trainset_overrides == std::unordered_map<int, std::string>{{2, "trainset none t1 0 0\nendtrainset\n"}});
	CHECK(now.read("$td.scn") == "none");
}

TEST_CASE("snapshot: the copy of a launcher written over by a later start is put back")
{
	sceneries const now;
	now.folder.write("td.scn", "the scenario");
	now.folder.write("$td.scn", "the trainsets of the first start");
	Global.SceneryFile = "$td.scn";
	Global.trainset_overrides.clear();
	snapshot::scenario_loading();
	now.folder.write("$td.scn", "those of the second");
	// what was loaded counts, not what the file has now
	auto const &state{snapshot::loaded_scenario()};
	CHECK(state.text == "the trainsets of the first start");

	CHECK(snapshot::put_back_scenario(state).empty());
	CHECK(Global.SceneryFile == "$td.scn");
	CHECK(now.read("$td.scn") == "the trainsets of the first start");
	CHECK(now.read("td.scn") == "the scenario");
}

TEST_CASE("snapshot: a scenario changed or gone since loads from a copy, its own file stays as it is")
{
	sceneries const now;
	snapshot::scenario_state const state{"td.scn", "as it was", {{1, "trainset"}}};
	CHECK(snapshot::put_back_scenario(state).empty());
	CHECK(Global.SceneryFile == "$td.scn");
	CHECK(now.read("td.scn") == "none");

	now.folder.write("td.scn", "changed");
	now.folder.write("$td.scn", "of a launcher");
	CHECK(snapshot::put_back_scenario(state).empty());
	CHECK(Global.SceneryFile == "$td.scn");
	CHECK(Global.trainset_overrides.contains(1));
	CHECK(now.read("td.scn") == "changed");
	CHECK(now.read("$td.scn") == "as it was");
}

TEST_CASE("snapshot: a copy which can't be written leaves the settings as they are")
{
	sceneries const now;
	Global.SceneryFile = "other.scn";
	CHECK_FALSE(snapshot::put_back_scenario({"nofolder/td.scn", "text", {}}).empty());
	CHECK(Global.SceneryFile == "other.scn");
}
