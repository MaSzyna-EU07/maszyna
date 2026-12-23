#include "stdafx.h"
#include "doctest.h"
#include "scratch.h"
#include "editor/editorForeign.hpp"

#include <filesystem>
#include <fstream>
#include <string>
#include <vector>

// characterisation of the reading of the sources file of the editor (parse_line in editor/editorForeign.cpp): each word of a
// line, the lines refused with the reason the status gives, and what the lines taken give the list of the map layers, the
// credits and the reach of the sources. Nothing is fetched

namespace
{

namespace fs = std::filesystem;

// the sources file is looked for in the current folder: a folder of the scratch space of the tests
struct sources_folder
{
	fs::path before{fs::current_path()};
	fs::path path{test::scratch_path("foreign_sources")};
	sources_folder()
	{
		std::error_code error;
		fs::remove_all(path, error);
		fs::create_directories(path / "editor", error);
		fs::current_path(path);
	}
	~sources_folder()
	{
		std::error_code error;
		fs::current_path(before, error);
		fs::remove_all(path, error);
		editor_foreign::reload();
	}
	sources_folder(sources_folder const &) = delete;
	sources_folder &operator=(sources_folder const &) = delete;
};

void write_sources(std::string const &Lines)
{
	std::ofstream{"editor/foreign_sources.txt", std::ios::binary | std::ios::trunc} << Lines;
	editor_foreign::reload();
}

std::string const kLines{
    "# a comment\n"
    "\n"
    "   \t\n"
    "ortho a\n"
    "bogus a wms url=x\n"
    "ortho a tms url=x\n"
    "ortho a wms url\n"
    "ortho a wms url=x area=1,2,3\n"
    "ortho a wms url=x area=1,2,x,4\n"
    "ortho a wms url=x crs=abc\n"
    "ortho a wms url=x bogus=1\n"
    "ortho a wms crs=2180\n"
    "ortho a wms url=x crs=1234\n"
    "ortho o1 wms url=http://o1 credit=First_Credit priority=7 resolution=0.5 max=99999 feather=-3 crs=2180 area=100,10,101,11\n"
    "terrain t1 wcs url=http://t1 offset=auto nodata=-9999 blend=-5 crs=2180 area=14,49,24,55\n"
    "terrain t2 xyz url=http://t2 offset=1.5 encoding=terrarium zoom=40 credit=T2 area=100,10,101,11\n"
    "map m1 xyz url=http://m1 title=Map_One credit=M_C tile=20 magnify=5 priority=3\n"
    "  map m2 wms url=http://m2 tile=0 magnify=0 zoom=-4 priority=1 crs=2180 credit=M_C max=1 encoding=png\n"
    "map m3 xyz url=http://m3\r\n"
    "ortho o2 wcs url=http://o2 crs=4326 offset=2 magnify=64 tile=3 area=100,10,101,11\n"};

std::string const kStatus{
    "2 imagery, 2 terrain, 3 map layers\n"
    "line 4: too few words\n"
    "line 5: not ortho, terrain or map: bogus\n"
    "line 6: not wms, wcs or xyz: tms\n"
    "line 7: no = in url\n"
    "line 8: area isn't west,south,east,north\n"
    "line 9: area isn't west,south,east,north\n"
    "line 10: not a number: crs=abc\n"
    "line 11: unknown key bogus\n"
    "line 12: no url=\n"
    "line 13: crs=1234 isn't known\n"};

} // namespace

TEST_CASE("foreign sources: the lines of the sources file, taken and refused")
{
	sources_folder folder;
	write_sources(kLines);
	CHECK(editor_foreign::status() == kStatus);
	// the map layers by priority, their titles and credits with spaces, the tiles of the editor within 1 to 16
	auto const layers{editor_foreign::layers()};
	REQUIRE(layers.size() == 3);
	CHECK(layers[0].name == "m2");
	CHECK(layers[0].title == "m2");
	CHECK(layers[0].credit == "M C");
	CHECK(layers[0].tile == 1);
	CHECK(layers[1].name == "m1");
	CHECK(layers[1].title == "Map One");
	CHECK(layers[1].credit == "M C");
	CHECK(layers[1].tile == 16);
	CHECK(layers[2].name == "m3");
	CHECK(layers[2].title == "m3");
	CHECK(layers[2].credit.empty());
	CHECK(layers[2].tile == 1);
	CHECK(editor_foreign::credits(editor_foreign::kind::ortho) == "First Credit");
	CHECK(editor_foreign::credits(editor_foreign::kind::terrain) == "T2");
	CHECK(editor_foreign::credits(editor_foreign::kind::map) == "M C");
	// the areas: the imagery and the second terrain far away, the first terrain over Poland, the map layers everywhere
	editor_foreign::area const poland{499000.0, 399000.0, 501000.0, 401000.0};
	CHECK_FALSE(editor_foreign::reaches(editor_foreign::kind::ortho, poland));
	CHECK(editor_foreign::reaches(editor_foreign::kind::terrain, poland));
	CHECK(editor_foreign::reaches(editor_foreign::kind::map, poland));
}

TEST_CASE("foreign sources: a file with no source in it, and no file at all")
{
	sources_folder folder;
	write_sources("# nothing\n");
	CHECK(editor_foreign::status() == "0 imagery, 0 terrain, 0 map layers\n");
	CHECK(editor_foreign::layers().empty());
	std::error_code error;
	fs::remove("editor/foreign_sources.txt", error);
	editor_foreign::reload();
	CHECK(editor_foreign::status() == "no editor/foreign_sources.txt: only geoportal.gov.pl");
}
