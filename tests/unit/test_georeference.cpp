#include "stdafx.h"
#include "doctest.h"
#include "editor/editorGeoreference.hpp"
#include "environment/georeference.h"
#include "scratch.h"
#include "utilities/Globals.h"

#include <filesystem>
#include <iterator>
#include <string>

namespace
{

// the folder of the scenery for one test
struct scenery_folder
{
	std::string before{Global.asCurrentSceneryPath};
	explicit scenery_folder(std::string_view const Path) { Global.asCurrentSceneryPath = Path; }
	~scenery_folder() { Global.asCurrentSceneryPath = before; }
	scenery_folder(scenery_folder const &) = delete;
	scenery_folder &operator=(scenery_folder const &) = delete;
};

std::string text_of(std::filesystem::path const &Name)
{
	auto const stream{georeference::SceneryStream(Name)};
	return {std::istreambuf_iterator<char>(*stream), std::istreambuf_iterator<char>()};
}

} // namespace

TEST_CASE("georeference: a file of the scenery is read from the folder of the scenery only, whatever the case of its name")
{
	test::scratch_folder const folder{"georeference_files"};
	std::filesystem::path const outside{folder.write("outside.inc", "outside")};
	folder.write("scenery/Main.scn", "main");
	folder.write("scenery/irt/part.inc", "part");
	scenery_folder const scenery{folder.path() + "scenery/"};
	CHECK(text_of("Main.scn") == "main");
	CHECK(text_of("main.scn") == "main");
	CHECK(text_of("irt/part.inc") == "part");
	CHECK(text_of("missing.inc").empty());
	// a leading separator is of a name in the folder, as the parser of the scenery has it
	CHECK(text_of("/irt/part.inc") == "part");
	CHECK(text_of(outside).empty());
	CHECK(text_of("//eu07-unit-test.invalid/share/part.inc").empty());
	CHECK(text_of("").empty());
	std::string up;
	for (int step{0}; step < 40; ++step)
		up += "../";
	CHECK(text_of(up + "part.inc").empty());
}

TEST_CASE("georeference: the scenario itself may be given by its full path")
{
	test::scratch_folder const folder{"georeference_scenario"};
	std::filesystem::path const scenario{folder.write("elsewhere/main.scn", "//$g PUWG1992 552 720\n")};
	scenery_folder const scenery{folder.path() + "scenery/"};
	CHECK(georeference::MainFileGeoreference(scenario.string()).grid == world_geometry::SceneryGrid::puwg1992);
	CHECK(text_of(scenario).empty());
	auto const before{Global.SceneryFile};
	Global.SceneryFile = scenario.string();
	CHECK_FALSE(text_of(scenario).empty());
	Global.SceneryFile = before;
}

TEST_CASE("georeference: a plain include is looked into, in any case and after any whitespace")
{
	georeference::IncludeScanner scanner;
	CHECK(scanner.Take("include a.inc end") == "a.inc");
	CHECK(scanner.Take("\t INCLUDE IRT\\irt_sceneria.inc end\r") == "IRT/irt_sceneria.inc");
	CHECK(scanner.Take("node -1 0 none include b.inc") == "");
}

TEST_CASE("georeference: a commented out include isn't looked into")
{
	georeference::IncludeScanner scanner;
	CHECK(scanner.Take("// include a.inc end") == "");
	CHECK(scanner.Take("/* include a.inc end */") == "");
	CHECK(scanner.Take("/* the old ones") == "");
	CHECK(scanner.Take("include a.inc end") == "");
	CHECK(scanner.Take("*/ include b.inc end") == "b.inc");
	CHECK(scanner.Take("// no block starts here /*") == "");
	CHECK(scanner.Take("include c.inc end // */") == "c.inc");
}

TEST_CASE("georeference: an include moved by origin isn't looked into")
{
	georeference::IncludeScanner scanner;
	scanner.Take("origin 100 0 200");
	scanner.Take("origin 1 0 2");
	CHECK(scanner.Take("include a.inc end") == "");
	scanner.Take("endorigin");
	CHECK(scanner.Take("include a.inc end") == "");
	scanner.Take("endorigin");
	CHECK(scanner.Take("include a.inc end") == "a.inc");
}

TEST_CASE("georeference: an include turned by rotate isn't looked into until the turn is zero again")
{
	georeference::IncludeScanner scanner;
	scanner.Take("rotate 0 90");
	scanner.Take("0");
	CHECK(scanner.Take("include a.inc end") == "");
	scanner.Take("rotate 0 0 0");
	CHECK(scanner.Take("include a.inc end") == "a.inc");
}

TEST_CASE("georeference: the //$g line gives the place of the scenery on the planet, PUWG 1992 in metres, EU07-424 in kilometres")
{
	using enum world_geometry::SceneryGrid;
	auto const puwg{georeference::ParseGeoreference("//$g PUWG1992 488 320")};
	CHECK(puwg.grid == puwg1992);
	CHECK(puwg.east == 488'000.0);
	CHECK(puwg.north == 320'000.0);
	// in metres as the editor writes them, the same
	auto const metres{georeference::ParseGeoreference("//$g PUWG1992 488123.5 320456.25\r")};
	CHECK(metres.east == 488'123.5);
	CHECK(metres.north == 320'456.25);
	auto const grid{georeference::ParseGeoreference("//$g EU07-424 514 441 //Drawinowo")};
	CHECK(grid.grid == eu07424);
	CHECK(grid.east == 514.0);
	CHECK(grid.north == 441.0);
	// a system the game doesn't know, a line without the numbers, no mark: none
	CHECK(georeference::ParseGeoreference("//$g UTM34 488 320").grid == none);
	CHECK(georeference::ParseGeoreference("//$g PUWG1992").grid == none);
	CHECK(georeference::ParseGeoreference("node -1 0 none model 0 0 0").grid == none);
}
