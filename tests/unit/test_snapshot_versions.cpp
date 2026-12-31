#include "stdafx.h"
#include "doctest.h"
#include "scratch.h"

#include "simulation/simulationsnapshot.h"
#include "simulation/simulationsnapshotcab.h"
#include "simulation/simulationsnapshotlist.h"
#include "simulation/simulationsnapshotmodel.h"
#include "simulation/simulationsnapshotscenario.h"
#include "simulation/simulationsnapshotweather.h"

#include <format>
#include <iterator>
#include <string>
#include <string_view>
#include <vector>

// a file of each older version of the format is still read, and what it doesn't keep stays as it is. the entries are the ones the game
// of that version wrote, shortened. a new version of the format brings the file of the one before it here (old_files())

namespace {

namespace snapshot = simulation::snapshot;

constexpr std::string_view time_and_cells{"time now year 2026 month 12 day 11 weekday 5 hour 10 minute 35 second 29 milliseconds 0 endtime\n"
                                          "weather now overcast 1.7 fog 700 temperature 15 wind 283.845,0,-0.617,-0.061,7.65,0,-0,0 endweather\n"
                                          "memcell stacja1_j_sem_mem text SetVelocity value1 40 value2 -1 sent 1 endmemcell\n"
                                          "switch zwr02 state 1 velocity 40 endswitch\n"
                                          "model stacja1_a light0 0 light1 0 light2 1 light3 0 light4 0 endmodel\n"};

constexpr std::string_view changed_models{"modelstate autotest_gate parts 1 part0 ramie01 part0motion 1,-45.689762115478516,0,0,-90,0,0,1.5,0,0,0,0,0,0,0 endmodelstate\n"
                                          "modelstate autotest_gate2 parts 1 part0 ramie01 part0motion 2,0,0,0,0,0,0,0,0,1,0,0,1,0,0 skin1 textures/tabl/a-12 endmodelstate\n"
                                          "visibility autotest_gate2 kind model visible 0 endvisibility\n"};

constexpr std::string_view cab_and_weather{"weatherstate rails state 0.05993137136101723,0.6294076442718506,0,0 endweatherstate\n"
                                           "player ep07-424 light0 0 light0dimmed 0 light1 1 light1dimmed 0 light2 0 light2dimmed 0 instrumentlight 1\n"
                                           "    desklight 0 timetablelight 0 radiovolume 0.725 fmpower 0 fmvolume 0.5 endplayer\n"};

constexpr std::string_view kept_scenario{"scenario td.scn line \"|//$n Tor do\xb6wiadczalny\" line \"|//$i td.jpg\" line | line \"|time 10:34 06:30 19:00 endtime\"\n"
                                         "    line \"|include td/drogi.scm end\" line | endscenario\n"};

constexpr std::string_view places{"trackplace tdo_n5 kind \"normal 1\" points 0.396851,0.4127145401388407,36.1112,0.396825,0.38,136.111 endtrackplace\n"};

std::string header(int const Version)
{
	return std::format("snapshot {} scenery td.scn seed 2301474613 timer 63.52 tracks 99 switches 2 memcells 23 events 414 launchers 0 vehicles 4 names e079359431659af8{} endsnapshot\n", Version, Version >= 5 ? " places all" : "");
}

// a file of each version before the present one, the first one first
std::vector<std::string> old_files()
{
	std::string const start{time_and_cells};
	std::string const models{changed_models};
	std::string const cab{cab_and_weather};
	return {
	    header(1) + start + "player ep07-424 cab 1 endplayer\n",
	    header(2) + start + models + "player ep07-424 endplayer\n",
	    header(3) + start + models + cab,
	    header(4) + std::string{kept_scenario} + start + models + cab,
	    header(5) + std::string{kept_scenario} + start + models + cab + std::string{places},
	};
}

cab_state cab_just_made()
{
	cab_state cab;
	cab.lights[1].on = true;
	cab.radio_volume = 0.75f;
	return cab;
}

} // namespace

TEST_CASE("snapshot: a file of each older version of the format is used, with what it keeps")
{
	auto const files{old_files()};
	REQUIRE(std::ssize(files) == snapshot::format_version - 1);
	for (auto version{1}; version < snapshot::format_version; ++version)
	{
		CAPTURE(version);
		auto const read{snapshot::parse(files[version - 1])};
		REQUIRE(read.version() == version);
		CHECK(read.problems.empty());
		// the log tells of the older version, and nothing has to be forced
		CHECK(read.warnings.size() == 1);
		CHECK(snapshot::accepted(read, false));
		CHECK(read.find("memcell", "stacja1_j_sem_mem") != nullptr);
		CHECK(read.find("switch", "zwr02") != nullptr);

		// 2: the models the events changed
		auto const *gate{read.find("modelstate", "autotest_gate2")};
		CHECK((gate != nullptr) == (version >= 2));
		if (gate != nullptr)
		{
			auto const state{snapshot::read_model_state(*gate)};
			REQUIRE(state.parts.size() == 1);
			CHECK(state.parts.front().motion.shift.y == 1.0);
			CHECK(state.skins[0] == "textures/tabl/a-12");
		}
		// 3: the weather changed and the cab. without them the weather follows the entry "weather", and the cab stays as it's made
		CHECK(read.of("weatherstate").empty() == (version < 3));
		auto const *player{read.find("player", "ep07-424")};
		REQUIRE(player != nullptr);
		CHECK((snapshot::read_cab(*player, cab_just_made()) == cab_just_made()) == (version < 3));
		// 4: the scenario. without it the one of the name in the header loads, as its file is now
		CHECK(snapshot::read_scenario(read).has_value() == (version >= 4));
		// 5: where the things stand. without it a scenery with any track, event, cell or vehicle more or less refuses the file
		// (6 brings the orders of the roads among the events of a driver, tests/scenarios/cases/snapshot_td_bus_bay_ahead.json)
		CHECK(read.header()->has("places") == (version >= 5));
		CHECK(read.of("trackplace").empty() == (version < 5));
		CHECK(snapshot::take_refusals().empty());
	}
}

TEST_CASE("saved games: a file of each older version of the format is on the list")
{
	test::scratch_folder const folder{"snapshot_versions"};
	auto version{0};
	for (auto const &text : old_files())
	{
		++version;
		CAPTURE(version);
		auto const game{snapshot::read_saved_game(folder.write("old.snapshot", text))};
		REQUIRE(game.has_value());
		CHECK(game->scenario == "td.scn");
		CHECK(game->vehicle == "ep07-424");
		CHECK(game->hour == 10);
		CHECK(game->minute == 35);
		CHECK(game->driven == doctest::Approx(63.52));
	}
}
