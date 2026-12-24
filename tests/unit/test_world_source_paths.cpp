#include "stdafx.h"
#include "doctest.h"
#include "scratch.h"
#include "tools/package/packageprefabs.h"
#include "world/scenarioindex.h"
#include "world/worldlogiccache.h"
#include "world/worldsource.h"
#include "world/worldsourceeditor.h"
#include "world/worldsourcepaths.h"

#include <filesystem>
#include <format>
#include <string>
#include <string_view>

// the names of files the files of the world source give are read and written in the folder of the sceneries alone, and none is looked at
// on a share of the network

namespace {

constexpr std::string_view statement{"node -1 0 none model 0 0 0 0 a.t3d none endmodel\n"};

// a package of a map of one run, read from the layer, in the folder of the sceneries of the scratch folder; its folder
std::string packageOf(test::scratch_folder const &Folder, std::string const &Layer) {
	world_source::package package;
	package.file = Folder.path("scenery/map/a.scm");
	package.stands_for = "include map/a.scm end";
	package.runs.emplace_back(0, std::string{statement}, false, Layer);
	package.binary = true;
	auto const written{world_source::PackageFolder(Folder.path("scenery") + "/", package)};
	REQUIRE(world_source::write(written, package).empty());
	return written;
}

} // namespace

TEST_CASE("a name a file of the world source gives is taken only where it leads to a file in its folder") {
	using world_source_paths::Inside;
	for (std::string_view const name : {"a.scm", "map/a.scm", "map\\a.scm", "map//a.scm", "./map/a.scm", "map/../other/a.scm", "tory/rz 1-9.inc", "za\xbf\xf3\xb3\xe6.inc", "console/a.scm",
	                                    "$copy.scn", ".hidden/a.scm"}) {
		CAPTURE(std::string{name});
		CHECK(Inside(name));
	}
	for (std::string_view const name : {"", ".", "map/..", "../a.scm", "map/../../a.scm", "map\\..\\..\\a.scm", "/a.scm", "\\a.scm", "//server/share/a.scm", "\\\\server\\share\\a.scm",
	                                    "\\\\?\\C:\\a.scm", "C:/a.scm", "c:a.scm", "a.scm:stream", "nul", "map/NUL.scm", "com1.scm", "con /a.scm", "conout$", "map /a.scm", "a.scm.", "map/... /a.scm",
	                                    "a\n.scm", "a*.scm", "a|b"}) {
		CAPTURE(std::string{name});
		CHECK_FALSE(Inside(name));
	}
	CHECK_FALSE(Inside(std::string_view{"a.scm\0.bat", 10}));
	// those of the files of a map, only looked at: whole names too, none of a share or a device
	using world_source_paths::Local;
	for (std::string_view const name : {"scenery/map/a.scm", "C:/game/scenery/map/a.scm", "c:\\game\\a.scm", "/home/player/scenery/a.scm", "../scenery/a.scm"}) {
		CAPTURE(std::string{name});
		CHECK(Local(name));
	}
	for (std::string_view const name : {"", "//server/share/a.scm", "\\\\server\\share\\a.scm", "/\\server/a.scm", "\\\\.\\pipe\\a", "C://server/a.scm", "C:/a.scm:stream", "C:/nul", "c:c:/a.scm", "map/a\n.scm"}) {
		CAPTURE(std::string{name});
		CHECK_FALSE(Local(name));
	}
}

TEST_CASE("a package file of the text form names no region file outside of its folder") {
	test::scratch_folder const folder{"world_source_region_outside"};
	auto const outside{folder.write("other.scm", std::format("//$x 0\n{}", statement))};
	for (auto const &name : {outside, std::string{"../../../other.scm"}, std::string{"\\\\127.0.0.1\\share\\a.scm"}, std::string{"//127.0.0.1/share/a.scm"}}) {
		CAPTURE(name);
		static_cast<void>(folder.write("scenery/source/a.eu07/package.eu07", std::format("version 3\nsource 0\nruns 1\nrotation 0 0 0\nregion {}\n", name)));
		static_cast<void>(folder.write("scenery/source/a.eu07/stands_for.scm", "include a.scm end"));
		std::string text;
		CHECK_FALSE(world_source::read(folder.path("scenery/source/a.eu07"), text).empty());
		CHECK(text.empty());
	}
}

TEST_CASE("a package which names a file of its map on a share or a device isn't read") {
	test::scratch_folder const folder{"world_source_layer_outside"};
	for (auto const &layer : {std::string{"\\\\127.0.0.1\\share\\a.scm"}, std::string{"//127.0.0.1/share/a.scm"}, folder.path("scenery") + "/a.scm:stream",
	                          folder.path("scenery") + "/nul"}) {
		CAPTURE(layer);
		world_source::package header;
		CHECK_FALSE(world_source::read_header(packageOf(folder, layer), header));
	}
	for (auto const &layer : {folder.path("scenery") + "/map/a.scm", std::string{"scenery/map/a.scm"}}) {
		CAPTURE(layer);
		world_source::package header;
		CHECK(world_source::read_header(packageOf(folder, layer), header));
	}
}

TEST_CASE("Export to .scn writes no file outside of the folder it is given") {
	test::scratch_folder const folder{"world_source_export_outside"};
	auto const scenery{folder.path("scenery") + "/"};
	static_cast<void>(folder.write("scenery/main.scn", "include map/a.scm end"));
	for (auto const &layer : {scenery + "../outside/b.scm", folder.path("outside/b.scm"), std::string{"../outside/b.scm"}}) {
		CAPTURE(layer);
		packageOf(folder, layer);
		world_source_editor::MapStore maps;
		maps.Open(scenery, "include map/a.scm end");
		std::size_t files{0};
		static_cast<void>(maps.Export("main.scn", folder.path("export"), files));
		CHECK_FALSE(std::filesystem::exists(folder.path("outside/b.scm")));
	}
	// nor a file the load read from its stored file
	world_source_editor::MapStore maps;
	maps.Open(scenery, "");
	auto const name{std::string{"sub/../../b.inc"}};
	static_cast<void>(folder.write("scenery/source/files/b.inc.eu07", "x"));
	maps.NoteStored(name);
	std::size_t files{0};
	CHECK_FALSE(maps.Export("main.scn", folder.path("export"), files).empty());
	CHECK_FALSE(std::filesystem::exists(folder.path("b.inc")));
}

TEST_CASE("eu07-package shows no file outside of the folder of the sceneries as a template") {
	test::scratch_folder const folder{"world_source_template_outside"};
	auto const outside{folder.write("other.inc", statement)};
	static_cast<void>(folder.write("scenery/tpl/a.inc", statement));
	std::filesystem::path const scenery{folder.path("scenery")};
	CHECK(package_tool::FindTemplate(scenery, "tpl/a.inc").problem.empty());
	for (auto const &name : {outside, std::string{"../other.inc"}, std::string{"//127.0.0.1/share/a.inc"}}) {
		CAPTURE(name);
		CHECK(package_tool::FindTemplate(scenery, name).problem == "its name leads out of the folder of the sceneries");
	}
}

TEST_CASE("a file of a cache on a share of the network isn't looked at") {
	CHECK_FALSE(world_logic_cache::stamp_current("//127.0.0.1/share/a.scm", {}));
	CHECK(world_source_paths::OnNetwork("\\\\127.0.0.1\\share"));
	CHECK(world_source_paths::OnNetwork("//./pipe/a"));
	CHECK_FALSE(world_source_paths::OnNetwork("/a"));
	CHECK_FALSE(world_source_paths::OnNetwork("scenery//a"));
}

TEST_CASE("the files a scenario includes are read for its index in the folder of the sceneries alone") {
	test::scratch_folder const folder{"world_source_index_outside"};
	auto const outside{folder.write("other.scm", "trainset a none 0 0 endtrainset\n")};
	static_cast<void>(folder.write("scenery/map/a.scm", "trainset b none 0 0 endtrainset\n"));
	auto const read{scenario_index::SceneryFiles(folder.path("scenery") + "/", [](std::string const &path) { return path; })};
	std::string bytes;
	CHECK(read("map/a.scm", bytes));
	bytes.clear();
	for (auto const &name : {std::string{"../other.scm"}, std::string{"map/../../other.scm"}, outside}) {
		CAPTURE(name);
		CHECK_FALSE(read(name, bytes));
		CHECK(bytes.empty());
	}
}
