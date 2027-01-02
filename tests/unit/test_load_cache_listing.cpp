#include "stdafx.h"
#include "doctest.h"
#include "scratch.h"
#include "utilities/Globals.h"
#include "utilities/utilities.h"

#include <algorithm>
#include <array>
#include <filesystem>
#include <fstream>
#include <set>
#include <string>
#include <string_view>
#include <system_error>

// whether a file of the assets exists, while a load keeps what it reads: answered by one listing of its folder, except for what the
// load writes itself, which is looked for on the disk each time

namespace
{

namespace fs = std::filesystem;

// the current folder is a folder of the scratch space with a vehicle's folder and a folder of models in it, the cache on while it
// lasts
struct assets_folder
{
	fs::path before{fs::current_path()};
	fs::path path{test::scratch_path("load_cache_listing")};
	assets_folder()
	{
		std::error_code error;
		fs::remove_all(path, error);
		fs::create_directories(path / "dynamic" / "pkp" / "ep07", error);
		std::ofstream{path / "dynamic" / "pkp" / "ep07" / "EP07.mmd"} << "models: ep07.e3d\n";
		fs::create_directories(path / "models" / "linia", error);
		std::ofstream{path / "models" / "linia" / "slup.t3d"} << "Parent: none\n";
		fs::current_path(path);
		load_cache::enable(true);
	}
	~assets_folder()
	{
		load_cache::enable(false);
		std::error_code error;
		fs::current_path(before, error);
		fs::remove_all(path, error);
	}
	assets_folder(assets_folder const &) = delete;
	assets_folder &operator=(assets_folder const &) = delete;
};

// the files of the loading code (the folders the test goes through) that open a file for writing, each with where it writes. what a
// load writes into a folder of the assets (dynamic/, sounds/, models/, textures/) has its folder or the kind of its files in
// written_folders or written_kinds of load_cache (utilities/utilities.cpp), which the cache never answers for
struct writer
{
	std::string_view file;
	std::string_view writes;
};
constexpr std::array known_writers{
    writer{"model/Model3d.cpp", "with convertmodels the .e3d copy of a .t3d, beside it: written()"},
    writer{"model/Texture.cpp", "the .dds made of a .tga, beside it: a load in play that looks for it again goes on with the .tga"},
    writer{"model/TreeGenXModels.cpp", "the models of the trees, models/treegenx/: written_folders"},
    writer{"model/eu07m/eu07m_convert.cpp", "the .ng3d converted from a model by eu07 -eu07m and the editor, beside it: written_kinds"},
    writer{"model/eu07m/eu07m_pack.cpp", "the store of a folder of models, .ng3p, by eu07 -eu07m: written_kinds"},
    writer{"model/t3dwriter.cpp", "the models of the poles of the power lines, models/generated/: written_folders"},
    writer{"physics/consistbraking.h", "the log of the braking, MEDLOGS/"},
    writer{"rendering/common/drivercrashguard.cpp", "the marks of the driver's crashes, in the profile"},
    writer{"rendering/screenshot.cpp", "the screenshots"},
    writer{"rendering/vulkan14/vulkan14scene.cpp", "the list of the pipelines, in the cache of the profile"},
    writer{"rendering/vulkan14/vulkan14shaders.cpp", "the compiled shaders, in the cache of the profile"},
    writer{"scene/cachestamp.cpp", "the stamps of the caches of the scenery"},
    writer{"scene/heightmapterrain.cpp", "the heightmap terrain, terrain/, saved by the editor"},
    writer{"scene/regionfile.cpp", "the region files, the caches of the scenery"},
    writer{"scene/regionfile.h", "the region files, the caches of the scenery"},
    writer{"scene/scenelayerssave.cpp", "the files of the scenery, saved by the editor"},
    writer{"scene/scenerychunks.cpp", "the chunks of the scenery, its caches"},
    writer{"scene/sceneterrain.cpp", "the binary terrain, beside its text in the scenery"},
    writer{"scene/shapespill.h", "the shapes spilled while a shape cache is made"},
    writer{"scene/sharedcache.cpp", "the shared shape caches, scenery/shapes/"},
    writer{"scripting/luasandbox.cpp", "the data of the scripts, in the profile"},
    writer{"simulation/sceneryexport.cpp", "the scenery exported as text by the editor, beside the scenery"},
    writer{"simulation/simulationsnapshot.cpp", "the saved states, in the profile"},
    writer{"simulation/simulationsnapshot.h", "the saved states, in the profile"},
    writer{"simulation/simulationsnapshotwriter.cpp", "the file beside a saved state which claims it, in the profile"},
    writer{"simulation/simulationstateserializer.cpp", "the tape of the logic cache, the packages of the world source"},
    writer{"simulation/simulationstateserializer.h", "the tape of the logic cache"},
    writer{"utilities/Logs.cpp", "the logs"},
    writer{"utilities/crashdump.cpp", "the crash dumps"},
    writer{"utilities/crashdump_wer.cpp", "the crash dumps"},
    writer{"utilities/crashdump_writer.cpp", "the crash dumps"},
    writer{"utilities/crashreporter.cpp", "the crash reports"},
    writer{"utilities/filesopenedahead.cpp", "the lists of the files a load opened, filesahead/ in the cache of the profile"},
    writer{"utilities/inifile.cpp", "a setting of eu07.ini put into it by the menus, beside the game or in the profile"},
    writer{"utilities/physicslog.cpp", "the physics logs, physicslog/"},
    writer{"utilities/sessionstate.cpp", "the state of the session, in the profile"},
    writer{"utilities/translation.cpp", "nothing: reads the translations through an fstream"},
    writer{"utilities/utilities.cpp", "WriteFileWhole() and the renames of the files written aside, for their callers"},
    writer{"utilities/utilities.h", "WriteFileWhole(), for its callers"},
    writer{"vehicle/blackboxfile.cpp", "the black box of the vehicle"},
    writer{"vehicle/odometer.cpp", "the odometers, in the profile"},
    writer{"world/catenary_scene.cpp", "the files of the catenary, saved by the editor"},
    writer{"world/powerline_pole.cpp", "the texts of the luminaires and the materials of the poles, models/generated/ and textures/generated/: written_folders; the catalogue of the editor"},
    writer{"world/scenarioindex.cpp", "the index of a scenario, scenery/source/"},
    writer{"world/scenerymerge.cpp", "the scenery made of two by the editor, scenery/source/ and terrain/"},
    writer{"world/tractionreach.cpp", "the reach of the cells of the catenary, beside the index of a scenario in scenery/source/"},
    writer{"world/trees/treeexport.cpp", "the materials of the bark, beside the models of the trees in models/treegenx/: written_folders"},
    writer{"world/trees/treepool.cpp", "the models of the trees, models/treegenx/: written_folders"},
    writer{"world/trees/treetexture.cpp", "the textures of the trees, beside their models in models/treegenx/: written_folders"},
    writer{"world/worldlogiccache.cpp", "the logic caches, scenery/logic/"},
    writer{"world/worldlogiccache.h", "the logic caches, scenery/logic/"},
    writer{"world/worldsource.cpp", "the packages and the stored files of the world source, scenery/source/"},
    writer{"world/worldsourceeditor.cpp", "the files of the world source, saved by the editor"}};

// what a line which writes a file has
constexpr std::array needles{std::string_view{"std::ofstream"},   std::string_view{"std::fstream"},    std::string_view{"std::filesystem::rename"},
                             std::string_view{"std::filesystem::copy"}, std::string_view{"WriteFileWhole("}, std::string_view{"GENERIC_WRITE"},
                             std::string_view{"stbi_write_"},     std::string_view{"png_image_write"}, std::string_view{"_wfopen"}};

// whether the line opens a file for writing, as the loading code does
bool writes(std::string_view const Line)
{
	if (std::ranges::any_of(needles, [Line](std::string_view const Needle) { return Line.find(Needle) != std::string_view::npos; }))
		return true;
	return Line.find("fopen(") != std::string_view::npos && (Line.find("\"w") != std::string_view::npos || Line.find("\"a") != std::string_view::npos);
}

bool writesAnywhere(fs::path const &File)
{
	std::ifstream input{File};
	for (std::string line; std::getline(input, line);)
	{
		if (writes(line))
			return true;
	}
	return false;
}

} // namespace

TEST_CASE("a file of the assets is found in any case by the listing of its folder, which is kept while the load lasts")
{
	assets_folder const folder;
	CHECK(FileExists("dynamic/pkp/ep07/EP07.mmd"));
#ifdef _WIN32
	// elsewhere a name is looked for in its own case, as before the listings (FileCased() finds the other cases)
	CHECK(FileExists("dynamic/pkp/ep07/ep07.mmd"));
	CHECK(FileExists("dynamic\\PKP\\ep07\\Ep07.MMD"));
#endif
	CHECK_FALSE(FileExists("dynamic/pkp/ep07/ep07.fiz"));
	CHECK_FALSE(FileExists("dynamic/pkp/missing/ep07.mmd"));
	// a folder is in the listing of the one above it
	CHECK(FileExists("dynamic/pkp/ep07"));
}

TEST_CASE("a name differing only in the case of its letters gives the answer the disk gives")
{
	assets_folder const folder;
	for (auto const *name : {"dynamic/pkp/ep07/EP07.mmd", "dynamic/pkp/ep07/ep07.mmd", "DYNAMIC/Pkp/EP07/Ep07.Mmd", "dynamic/pkp/EP07/ep07.FIZ", "Sounds/none.ogg"}) {
		CAPTURE(name);
		CHECK(FileExists(name) == fs::exists(name));
#ifdef _WIN32
		// elsewhere FileCased() finds a file in another case than the disk's
		CHECK(FileCased(name).empty() != fs::exists(name));
#endif
	}
}

TEST_CASE("what a load writes itself is seen in the same load: the trees, the power lines, the converted models, a folder made for them")
{
	assets_folder const folder;
	// the copies of the text models written as convertmodels asks
	struct converting
	{
		int before{Global.iConvertModels};
		converting() { Global.iConvertModels |= 1; }
		~converting() { Global.iConvertModels = before; }
		converting(converting const &) = delete;
		converting &operator=(converting const &) = delete;
	};
	converting const convertmodels;
	// the folders the writes go to listed before them
	CHECK(FileExists("dynamic/pkp/ep07/EP07.mmd"));
	CHECK(FileExists("models/linia/slup.t3d"));
	CHECK_FALSE(FileExists("models/brzoza.t3d"));
	CHECK_FALSE(FileExists("textures/none.dds"));
	for (auto const *name : {"models/treegenx", "models/treegenx/summer_100_g3/brzoza_1.t3d", "models/treegenx/summer_100_g3/brzoza_bark.mat",
	                         "models/generated/powerline/p_1.t3d", "models/generated/powerline/e3d/lampa.t3d", "textures/generated/powerline/lampa.mat",
	                         "dynamic/pkp/ep07/ep07.e3d", "models/linia/slup.e3d", "models/linia/slup.ng3d", "models/linia/geometry.ng3p", "scenery/made.scn"}) {
		CAPTURE(name);
		REQUIRE_FALSE(FileExists(name));
		fs::path const file{name};
		std::error_code error;
		if (file.has_extension())
		{
			fs::create_directories(file.parent_path(), error);
			std::ofstream{file} << "made\n";
		}
		else
		{
			fs::create_directories(file, error);
		}
		CHECK(FileExists(name));
#ifdef _WIN32
		auto upper{std::string{name}};
		std::ranges::transform(upper, upper.begin(), [](char const Letter) { return (Letter >= 'a' && Letter <= 'z') ? static_cast<char>(Letter - 'a' + 'A') : Letter; });
		CHECK(FileExists(upper));
#endif
	}
	// the files beside them are still answered by the listings
	CHECK(FileExists("dynamic/pkp/ep07/EP07.mmd"));
	CHECK(FileExists("models/linia/slup.t3d"));
}

TEST_CASE("a name the listing doesn't answer for is looked for on the disk")
{
	assets_folder const folder;
	// outside of the folders of the assets, and with a part of a path the listing wouldn't match
	CHECK(FileExists("dynamic/pkp/../pkp/ep07/EP07.mmd"));
	CHECK_FALSE(FileExists("scenery/none.scn"));
}

TEST_CASE("every place of the loading code that writes a file is known, with where it writes")
{
	// a new one: if a load writes with it into a folder of the assets, its folder or kind goes to written_folders or written_kinds of
	// load_cache (utilities/utilities.cpp); it goes to known_writers here either way
	fs::path const root{(fs::path{EU07_GAME_DATA} / "..").lexically_normal()};
	std::set<std::string, std::less<>> found;
	for (auto const *top : {"audio", "environment", "model", "physics", "rendering", "scene", "scripting", "signalling", "simulation", "utilities", "vehicle", "world"}) {
		for (auto const &entry : fs::recursive_directory_iterator{root / top}) {
			auto const extension{entry.path().extension()};
			if (entry.is_regular_file() && (extension == ".cpp" || extension == ".h") && writesAnywhere(entry.path()))
				found.insert(entry.path().lexically_relative(root).generic_string());
		}
	}
	std::set<std::string, std::less<>> known;
	for (auto const &item : known_writers)
		known.emplace(item.file);
	for (auto const &file : found) {
		CAPTURE(file);
		CHECK_MESSAGE(known.contains(file), "a new place writes files: say in known_writers where, and if a load writes into a folder of the assets, tell load_cache");
	}
	for (auto const &file : known) {
		CAPTURE(file);
		CHECK_MESSAGE(found.contains(file), "a known writer no longer writes: take it out of known_writers");
	}
}

TEST_CASE("with file.loadcache no a load in play looks for every file on the disk, as before; a test run keeps what it reads either way")
{
	struct settings
	{
		bool test{Global.test.enabled};
		bool cache{Global.file_loadcache};
		bool editor{Global.editor_session};
		settings() = default;
		~settings()
		{
			Global.test.enabled = test;
			Global.file_loadcache = cache;
			Global.editor_session = editor;
		}
		settings(settings const &) = delete;
		settings &operator=(settings const &) = delete;
	};
	settings const kept;
	Global.test.enabled = false;
	Global.editor_session = false;
	Global.file_loadcache = true;
	CHECK(load_cache::ForLoad());
	Global.editor_session = true;
	CHECK_FALSE(load_cache::ForLoad());
	Global.editor_session = false;
	Global.file_loadcache = false;
	CHECK_FALSE(load_cache::ForLoad());
	Global.test.enabled = true;
	CHECK(load_cache::ForLoad());
	Global.test.enabled = false;

	assets_folder const folder;
	load_cache::enable(load_cache::ForLoad());
	CHECK_FALSE(load_cache::enabled());
	CHECK(FileExists("dynamic/pkp/ep07/EP07.mmd"));
	CHECK_FALSE(FileExists("dynamic/pkp/ep07/ep07.fiz"));
	std::ofstream{"dynamic/pkp/ep07/ep07.fiz"} << "Param. Category=train\n";
	CHECK(FileExists("dynamic/pkp/ep07/ep07.fiz"));
}

TEST_CASE("a file read in the load is kept for the next read only up to kept_file_size: a map or its terrain is read again instead")
{
	assets_folder const folder;
	std::string const atLimit(load_cache::kept_file_size, 'a');
	load_cache::keep_file("scenery/template.inc", atLimit);
	REQUIRE(load_cache::file("scenery/template.inc") != nullptr);
	CHECK(*load_cache::file("scenery/template.inc") == atLimit);
	load_cache::keep_file("scenery/map_ter.scm", std::string(load_cache::kept_file_size + 1, 'b'));
	CHECK(load_cache::file("scenery/map_ter.scm") == nullptr);
}
