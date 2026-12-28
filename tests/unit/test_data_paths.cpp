// the names of the files the data gives (a scenery, a vehicle, a model): what they lead to is looked for only inside the folder
// of the simulator (data_path_safe(), utilities/utilities.h), as the models, the textures, the sounds and the includes are. the
// managers of the models, the textures and the sounds are built only into the game; here the check, the lookup they use
// (DataFileExists()) and the includes of the parser

#include "stdafx.h"
#include "doctest.h"
#include "logcapture.h"
#include "scratch.h"

#include "utilities/Globals.h"
#include "utilities/Logs.h"
#include "utilities/parser.h"
#include "utilities/utilities.h"

#include <algorithm>
#include <filesystem>
#include <string>
#include <vector>

namespace {

namespace fs = std::filesystem;

// the files are looked for from the current folder, as the game looks for them from its own: the scratch folder of a test
struct current_folder {
	fs::path before{fs::current_path()};
	explicit current_folder(fs::path const &Path) { fs::current_path(Path); }
	~current_folder() {
		std::error_code error;
		fs::current_path(before, error);
	}
	current_folder(current_folder const &) = delete;
	current_folder &operator=(current_folder const &) = delete;
};

std::size_t logged(std::vector<std::string> const &Lines, std::string const &Text) {
	return static_cast<std::size_t>(std::ranges::count_if(Lines, [&](std::string_view const Line) { return Line.find(Text) != std::string_view::npos; }));
}

std::string rest(cParser &Parser) {
	std::string joined;
	for (auto token{Parser.getToken<std::string>()}; false == token.empty(); token = Parser.getToken<std::string>()) {
		if (false == joined.empty())
			joined += '|';
		joined += token;
	}
	return joined;
}

} // namespace

TEST_CASE("data paths: a relative name inside the folder of the simulator is looked for") {
	CHECK(data_path_safe("models/budynki/dom"));
	CHECK(data_path_safe("textures\\tabl\\l101-2m"));
	CHECK(data_path_safe("Scenery/Kozki/Base.scm"));
	CHECK(data_path_safe("#sharp"));
	CHECK(data_path_safe("./textures/a"));
	// dots inside a name aren't a step up
	CHECK(data_path_safe("a/..b"));
	CHECK(data_path_safe("a/b.."));
	CHECK(data_path_safe("a/.b/c"));
	// a separator after the folder the name is looked for in
	CHECK(data_path_safe("models//scenery/bud/dom"));
	CHECK(data_path_safe("models/\\scenery\\bud\\dom"));
	// a step up which stays in the folder of the simulator, as the data has them: a model of a vehicle placed in a scenery, the
	// textures of a vehicle named from its folder
	CHECK(data_path_safe("models/../dynamic/pkp/wozek_torowy_v1/wozek"));
	CHECK(data_path_safe("dynamic/road/star200/../textures\\pojazdy/star200_green"));
	CHECK(data_path_safe("textures/../textures/szybkosc_5kmh"));
	CHECK(data_path_safe("models/.."));
	// the dots and the spaces of a name of one dot: the folder itself
	CHECK(data_path_safe("models/. /. /x"));
}

TEST_CASE("data paths: a name leading out of the folder of the simulator isn't") {
	CHECK_FALSE(data_path_safe(""));
	// a share of the network
	CHECK_FALSE(data_path_safe("\\\\eu07-unit-test.invalid\\share\\model"));
	CHECK_FALSE(data_path_safe("//eu07-unit-test.invalid/share/model"));
	CHECK_FALSE(data_path_safe("\\/eu07-unit-test.invalid/share/model"));
	CHECK_FALSE(data_path_safe("\\\\?\\UNC\\eu07-unit-test.invalid\\share\\model"));
	// the root of the drive, a drive
	CHECK_FALSE(data_path_safe("/scenery/bud/dom"));
	CHECK_FALSE(data_path_safe("\\scenery\\bud\\dom"));
	CHECK_FALSE(data_path_safe("C:\\Windows\\win.ini"));
	CHECK_FALSE(data_path_safe("c:/windows/win.ini"));
	CHECK_FALSE(data_path_safe("c:win.ini"));
	// a stream of a file, a scheme
	CHECK_FALSE(data_path_safe("models/dom.e3d:stream"));
	CHECK_FALSE(data_path_safe("file://eu07-unit-test.invalid/share"));
	// a step up, however written
	CHECK_FALSE(data_path_safe(".."));
	CHECK_FALSE(data_path_safe("../eu07.ini"));
	CHECK_FALSE(data_path_safe("models/../../eu07.ini"));
	CHECK_FALSE(data_path_safe("models\\..\\..\\eu07.ini"));
	CHECK_FALSE(data_path_safe("models/../.."));
	CHECK_FALSE(data_path_safe("models/dom/../../../eu07.ini"));
	CHECK_FALSE(data_path_safe("models/.. /.. /x"));
	CHECK_FALSE(data_path_safe("models/.../.../x"));
	CHECK_FALSE(data_path_safe("models/..../.. . /x"));
	// a NUL ends the name the system sees
	CHECK_FALSE(data_path_safe(std::string{"textures/a\0/../../x", 19}));
}

TEST_CASE("data paths: a name looked for in a folder the code gives may step up as far as the folder goes") {
	CHECK(data_path_safe("scenery/", "../models/x.inc"));
	CHECK(data_path_safe("scenery/", "/x.inc"));
	CHECK(data_path_safe("scenery/", "\\\\eu07-unit-test.invalid\\share\\x.inc"));
	CHECK(data_path_safe("dynamic/pkp/ep07_v1/", "../../../textures/x"));
	CHECK_FALSE(data_path_safe("scenery/", "../../x.inc"));
	CHECK_FALSE(data_path_safe("dynamic/pkp/ep07_v1/", "../../../../x"));
	CHECK_FALSE(data_path_safe("scenery/", "c:/x.inc"));
	CHECK_FALSE(data_path_safe("scenery/", ""));
	// a folder made of a name of the data, which leads outside itself: nothing in it
	CHECK_FALSE(data_path_safe("dynamic/../../", "x"));
	CHECK_FALSE(data_path_safe("../", "x"));
	// no folder: from the folder of the simulator
	CHECK_FALSE(data_path_safe("", "/x.inc"));
	CHECK_FALSE(data_path_safe("", "../x.inc"));
}

TEST_CASE("data paths: the files the data names are found inside the folder of the simulator only") {
	test::scratch_folder const folder{"data_paths_files"};
	auto const absolute{folder.write("textures/tex.png", "x")};
	current_folder const current{folder.root()};
	test::log_capture const log;

	auto const [file, extension]{DataFileExists({"textures/tex"}, {".dds", ".png"})};
	CHECK(file == "textures/tex");
	CHECK(extension == ".png");
	// the same file named by a path of the system: there for FileExists(), not for the data
	auto const stem{absolute.substr(0, absolute.size() - 4)};
	CHECK(FileExists({stem}, {".png"}).first == stem);
	CHECK(DataFileExists({stem}, {".png"}).first.empty());
	// a name with a leading separator, looked for after a folder as well: found there, and nothing to tell
	auto const before{logged(log.lines(), "leads outside")};
	CHECK(DataFileExists({"/tex", "textures//tex"}, {".png"}).first == "textures//tex");
	CHECK(logged(log.lines(), "leads outside") == before);
	// a step up which stays in the folder: found
	CHECK(DataFileExists({"textures/../textures/tex"}, {".png"}).first == "textures/../textures/tex");
	// out of the folder in every path: nothing looked for, and told once
	auto const outside{"../" + folder.root().filename().string() + "/textures/tex"};
	REQUIRE(FileExists({outside}, {".png"}).first == outside);
	CHECK(DataFileExists({outside, "textures/../" + outside}, {".png"}).first.empty());
	CHECK(DataFileExists({outside}, {".png"}).first.empty());
	CHECK(logged(log.lines(), "\"" + outside + "\" leads outside") == 1);
}

TEST_CASE("data paths: the traits of a texture and the textures made by scripts are nothing to tell of") {
	test::log_capture const log;
	CHECK(DataFileExists({"textures/tabor/kolo:st", "tabor/kolo:st"}, {".mat"}).first.empty());
	CHECK(DataFileExists({"textures/make:scripts/tablica?a=b,1"}, {".mat"}).first.empty());
	CHECK(logged(log.lines(), "leads outside") == 0);
	// a drive, an address and a step out are, traits or not
	CHECK(DataFileExists({"c:/eu07_unit_test/a"}, {".mat"}).first.empty());
	CHECK(DataFileExists({"textures/http://eu07-unit-test.invalid/a"}, {".mat"}).first.empty());
	CHECK(DataFileExists({"../eu07_unit_test_traits:st"}, {".mat"}).first.empty());
	CHECK(logged(log.lines(), "leads outside") == 3);
}

TEST_CASE("data paths: a rejected path is written to the log once") {
	test::log_capture const log;
	CHECK(DataPathAllowed("sounds/x"));
	CHECK_FALSE(DataPathAllowed("\\\\eu07-unit-test.invalid\\once\\x"));
	CHECK_FALSE(DataPathAllowed("\\\\eu07-unit-test.invalid\\once\\x"));
	CHECK(logged(log.lines(), "eu07-unit-test.invalid\\once\\x\" leads outside") == 1);
	CHECK(logged(log.lines(), "sounds/x") == 0);
}

TEST_CASE("data paths: a path a thread without a log rejected is told of when the load comes to it") {
	test::log_capture const log;
	auto const path{"../eu07_unit_test_ahead"};
	SetLogMuted(true);
	CHECK_FALSE(DataPathAllowed(path));
	SetLogMuted(false);
	// the log of the tests keeps the lines a recording takes in the game: only those which come after it count
	auto const lines{[&log] { return logged(log.lines(), "eu07_unit_test_ahead\" leads outside"); }};
	CHECK(lines() == 0);
	{
		std::vector<RecordedLog> discarded;
		LogRecording const recording{&discarded};
		cParser::ReadAhead(true);
		CHECK_FALSE(DataPathAllowed(path));
		cParser::ReadAhead(false);
	}
	auto const ahead{lines()};
	CHECK_FALSE(DataPathAllowed(path));
	CHECK(lines() == ahead + 1);
	CHECK_FALSE(DataPathAllowed(path));
	CHECK(lines() == ahead + 1);
}

TEST_CASE("data paths: an include leading out of the folder of the simulator isn't opened") {
	// the simulator in game/, a file beside it
	test::scratch_folder const folder{"data_paths_include"};
	folder.write("game/scenery/inner.inc", "inner (p1)");
	folder.write("game/models/shared.inc", "shared (p1)");
	folder.write("secret.inc", "secret");
	current_folder const current{folder.root() / "game"};
	test::log_capture const log;

	cParser parser("a include ../../secret.inc 1 end include inner.inc 2 end include /inner.inc 3 end include ../models/shared.inc 4 end b",
	               cParser::buffer_TEXT, "scenery/");
	CHECK(rest(parser) == "a|inner|2|inner|3|shared|4|b");
	CHECK(logged(log.lines(), "\"scenery/../../secret.inc\" leads outside") == 1);
}

TEST_CASE("data paths: a text with no folder includes from the folder of the simulator only") {
	// a text the data gives, as the skin of an event with a memory cell: no share of the network, no root of the drive. ("//" would
	// begin a comment)
	test::log_capture const log;
	cParser parser(R"(a include \\eu07-unit-test.invalid\share\y.inc end include /eu07_unit_test_root.inc end b)", cParser::buffer_TEXT);
	CHECK(rest(parser) == "a|b");
	CHECK(logged(log.lines(), "\"//eu07-unit-test.invalid/share/y.inc\" leads outside") == 1);
	CHECK(logged(log.lines(), "\"/eu07_unit_test_root.inc\" leads outside") == 1);
}

TEST_CASE("data paths: a refused include of a file read by its lines leaves the lines after it") {
	// a .fiz is read so
	test::scratch_folder const folder{"data_paths_lines"};
	folder.write("game/dynamic/inner.inc", "inner");
	folder.write("secret.inc", "secret");
	current_folder const current{folder.root() / "game"};

	cParser parser("first\ninclude ../../secret.inc 1 2 end\nsecond\ninclude inner.inc end\nthird\n", cParser::buffer_TEXT, "dynamic/");
	std::vector<std::string> lines;
	while (parser.ok()) {
		if (auto line{parser.getToken<std::string>(false, "\n\r")}; false == line.empty())
			lines.emplace_back(std::move(line));
	}
	CHECK(lines == std::vector<std::string>{"first", "second", "inner", "third"});
}

TEST_CASE("data paths: a text put ahead of the next token includes from the folder of the scenery, and nothing outside") {
	test::scratch_folder const folder{"data_paths_injected"};
	folder.write("scenery/terrain.txtf", "terrain");
	folder.write("secret.inc", "secret");
	auto const before{Global.asCurrentSceneryPath};
	Global.asCurrentSceneryPath = folder.path() + "scenery/";
	auto const &scenery{Global.asCurrentSceneryPath};
	{
		cParser parser("b", cParser::buffer_TEXT);
		parser.injectString("include " + scenery + "terrain.txtf end include " + scenery + "../../../../../../../../../../../../../../../../x.inc end include " + folder.path() +
		                    "secret.inc end include ../secret.inc end a");
		CHECK(rest(parser) == "terrain|a|b");
	}
	Global.asCurrentSceneryPath = before;
}
