#include "stdafx.h"
#include "doctest.h"

#include "scratch.h"
#include "simulation/simulationsnapshot.h"
#include "simulation/simulationsnapshotlist.h"
#include "simulation/simulationsnapshotscenario.h"
#include "utilities/Globals.h"

#include <chrono>
#include <filesystem>
#include <string>
#include <vector>

// the list of the saved games of the launcher (simulation/simulationsnapshotlist.cpp)

namespace {

namespace snapshot = simulation::snapshot;
using snapshot::saved_scenery;

// a folder of sceneries and one of saved games of the test, with the settings as they were given back at its end
struct folders {
	folders()
	{
		Global.asCurrentSceneryPath = root.path() + "scenery/";
		Global.snapshot_dir = root.path("snapshots");
		std::filesystem::create_directories(Global.snapshot_dir);
	}
	~folders()
	{
		Global.asCurrentSceneryPath = path;
		Global.snapshot_dir = games;
	}
	folders(folders const &) = delete;
	folders &operator=(folders const &) = delete;

	// a saved game, written that many hours from now. returns its file
	std::string save(std::string const &Name, snapshot::scenario_state const &Scenario, std::string const &Vehicle, int const Hours) const
	{
		snapshot::document document;
		document.add("snapshot", "1").set("scenery", Scenario.file).set("timer", 2820.5);
		if (false == Scenario.text.empty())
			snapshot::set_scenario(document, Scenario);
		document.add("time", "now").set("hour", 10).set("minute", 42);
		if (false == Vehicle.empty())
			document.add("player", Vehicle).set("radiovolume", 0.5);
		// past what the list reads
		document.add("memcell", "cell").set("text", "a b");
		auto const file{root.write("snapshots/" + Name, snapshot::to_text(document))};
		age(file, Hours);
		return file;
	}
	void scenery(std::string const &Name, std::string const &Text, int const Hours) const { age(root.write("scenery/" + Name, Text), Hours); }
	static void age(std::string const &File, int const Hours) { std::filesystem::last_write_time(File, std::filesystem::file_time_type::clock::now() + std::chrono::hours{Hours}); }

	test::scratch_folder root{"snapshot_list"};
	std::string path{Global.asCurrentSceneryPath};
	std::string games{Global.snapshot_dir};
};

constexpr auto scenario{"//$n Ba\xb3tyk \n"
                        "include Linia\\Tory.scm end // include old.scm end\n"
                        "trainset none t1 0 0\n"
                        "node -1 0 EN57-1230ra dynamic pkp\\en57_v1 a b 0 headdriver 3 0 enddynamic\n"
                        "node -1 0 EN57-1230 dynamic pkp\\en57_v1 a b 0 headdriver 3 0 enddynamic\n"
                        "endtrainset\n"};

} // namespace

TEST_CASE("saved games: the start of a file is read without the rest")
{
	folders const now;
	auto const file{now.save("a.snapshot", {"baltyk.scn", scenario, {}}, "en57-1230", 0)};
	std::vector<std::string_view> const types{"snapshot", "time"};
	auto const start{snapshot::load_until(file, types)};
	CHECK(start.problems.empty());
	CHECK(start.find("time", "now") != nullptr);
	CHECK(start.of("player").empty());
	std::vector<std::string_view> const none{"snapshot", "nothing"};
	CHECK(snapshot::load_until(file, none).of("memcell").size() == 1);
	CHECK_FALSE(snapshot::load_until(now.root.path("snapshots/b.snapshot"), types).problems.empty());
}

TEST_CASE("saved games: what the list shows of one")
{
	folders const now;
	now.scenery("linia/tory.scm", "", -2);
	auto const file{now.save("a.snapshot", {"$baltyk.scn", scenario, {}}, "en57-1230", -1)};
	auto const game{snapshot::read_saved_game(file)};
	REQUIRE(game.has_value());
	CHECK(game->file == file);
	CHECK(game->scenario == "baltyk.scn");
	CHECK(game->title == "Ba\xc5\x82tyk");
	CHECK(game->vehicle == "EN57-1230");
	CHECK(game->hour == 10);
	CHECK(game->minute == 42);
	CHECK(game->driven == doctest::Approx(2820.5));
	CHECK(game->scenery == saved_scenery::same);
}

TEST_CASE("saved games: the vehicle the player chose in the launcher is named as its trainset has it")
{
	folders const now;
	auto const file{now.save("a.snapshot", {"td.scn", "time 10:00 0 0 endtime\n", {{3, "trainset none t1 0 0\nnode -1 0 SM42-520 dynamic a b c 0 headdriver 3 0 enddynamic\n"}}}, "sm42-520", 0)};
	auto const game{snapshot::read_saved_game(file)};
	REQUIRE(game.has_value());
	CHECK(game->vehicle == "SM42-520");
	// no name of its own: that of its file
	CHECK(game->title == "td");
	CHECK(game->scenery == saved_scenery::same);
}

TEST_CASE("saved games: a scenery changed or gone since is told by its files")
{
	folders const now;
	snapshot::scenario_state const state{"baltyk.scn", scenario, {}};
	auto const file{now.save("a.snapshot", state, {}, -1)};
	CHECK(snapshot::read_saved_game(file).value_or(snapshot::saved_game{}).scenery == saved_scenery::missing);
	now.scenery("linia/tory.scm", "", 0);
	CHECK(snapshot::read_saved_game(file).value_or(snapshot::saved_game{}).scenery == saved_scenery::changed);
	now.scenery("linia/tory.scm", "", -2);
	CHECK(snapshot::read_saved_game(file).value_or(snapshot::saved_game{}).scenery == saved_scenery::same);
}

TEST_CASE("saved games: one written before it kept its scenario needs the file of the scenario")
{
	folders const now;
	auto const file{now.save("a.snapshot", {"$td.scn", {}, {}}, {}, -1)};
	auto game{snapshot::read_saved_game(file)};
	REQUIRE(game.has_value());
	CHECK(game->scenery == saved_scenery::missing);
	CHECK(game->title == "td");
	CHECK(game->vehicle.empty());
	now.scenery("td.scn", "//$n Tor\n", -2);
	game = snapshot::read_saved_game(file);
	REQUIRE(game.has_value());
	CHECK(game->scenery == saved_scenery::same);
	CHECK(game->title == "Tor");
}

TEST_CASE("saved games: the newest first, other files left out")
{
	folders const now;
	CHECK(snapshot::saved_games().empty());
	now.save("old.snapshot", {"a.scn", "text", {}}, {}, -5);
	now.save("new.snapshot", {"b.scn", "text", {}}, {}, -1);
	now.save("middle.snapshot", {"c.scn", "text", {}}, {}, -3);
	now.save("other.txt", {"d.scn", "text", {}}, {}, 0);
	now.root.write("snapshots/broken.snapshot", "not one");
	std::vector<std::string> scenarios;
	for (auto const &game : snapshot::saved_games())
		scenarios.emplace_back(game.scenario);
	CHECK(scenarios == std::vector<std::string>{"b.scn", "c.scn", "a.scn"});
	Global.snapshot_dir = now.root.path("nofolder");
	CHECK(snapshot::saved_games().empty());
}

TEST_CASE("saved games: only the file of the one chosen is deleted")
{
	folders const now;
	now.save("a.snapshot", {"a.scn", "text", {}}, {}, -1);
	auto const other{now.save("b.snapshot", {"b.scn", "text", {}}, {}, -2)};
	now.scenery("a.scn", "text", -3);
	auto const games{snapshot::saved_games()};
	REQUIRE(games.size() == 2);
	CHECK(snapshot::delete_saved_game(games.front()).empty());
	CHECK_FALSE(std::filesystem::exists(games.front().file));
	CHECK(std::filesystem::exists(other));
	CHECK(std::filesystem::exists(now.root.path("scenery/a.scn")));

	// not a file of the folder of the saved games
	auto stray{games.back()};
	stray.file = now.root.path("scenery/a.scn");
	CHECK_FALSE(snapshot::delete_saved_game(stray).empty());
	stray.file = now.root.write("scenery/a.snapshot", "text");
	CHECK_FALSE(snapshot::delete_saved_game(stray).empty());
	stray.file = now.root.path("snapshots/../scenery/a.snapshot");
	CHECK_FALSE(snapshot::delete_saved_game(stray).empty());
	stray.file = now.root.path("snapshots/folder.snapshot");
	std::filesystem::create_directory(stray.file);
	CHECK_FALSE(snapshot::delete_saved_game(stray).empty());
	CHECK(std::filesystem::exists(stray.file));
	stray.file = now.root.path("scenery/a.snapshot");
	CHECK(std::filesystem::exists(stray.file));
	CHECK(std::filesystem::exists(now.root.path("scenery/a.scn")));
}

TEST_CASE("saved games: the game started again for the list leaves the scenery behind")
{
	using texts = std::vector<std::string>;
	CHECK(snapshot::list_arguments({}) == texts{"--saved-games"});
	CHECK(snapshot::list_arguments(texts{"-s", "td.scn", "-v", "ep07-1010", "-seed", "12"}) == texts{"--saved-games"});
	CHECK(snapshot::list_arguments(texts{"-ini", "my.ini", "-s", "td.scn", "-vr", "-ini", "other.ini"}) == texts{"-ini", "my.ini", "-vr", "-ini", "other.ini", "--saved-games"});
	CHECK(snapshot::list_arguments(texts{"--saved-games"}) == texts{"--saved-games"});
	CHECK(snapshot::list_arguments(texts{"--load-snapshot", "a.snapshot", "--snapshot-at", "10", "b.snapshot"}) == texts{"--saved-games"});
	// one without its file
	CHECK(snapshot::list_arguments(texts{"-ini"}) == texts{"--saved-games"});
}

TEST_CASE("saved games: the files a scenario includes")
{
	auto const files{snapshot::included_files("include A\\b.scm 1 2 end include c.inc end\n// include no.scm end\nTerrain d.txtf endterrain\ninclude [e.scm f.scm] end\ninclude (p1).scm end\ninclude")};
	CHECK(files == std::vector<std::string>{"a/b.scm", "c.inc", "d.txtf"});
}
