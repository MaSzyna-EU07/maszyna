#include "stdafx.h"
#include "doctest.h"
#include "scratch.h"
#include "utilities/filesopenedahead.h"

#include <filesystem>
#include <fstream>
#include <iterator>
#include <string>
#include <vector>

// the list of the files the last load of a scenario opened (file.openahead) is a file of the user's cache folder: read as one which may
// be damaged or made up, it gives none of its names unless it is whole and right, and none which leads out of the folder of the game

namespace {

std::string contentOf(std::filesystem::path const &File) {
	std::ifstream input{File, std::ios::binary};
	return {std::istreambuf_iterator<char>{input}, std::istreambuf_iterator<char>{}};
}

} // namespace

TEST_CASE("files_opened_ahead: the list of a scenario has a name of its own any system takes") {
	using files_opened_ahead::ListName;
	CHECK(ListName("tomaszewo_raj40821.scn") == ListName("Tomaszewo_RAJ40821.scn"));
	CHECK(ListName("a/x.scn") != ListName("b/x.scn"));
	CHECK(ListName("a/x.scn") == ListName("a\\x.scn"));
	auto const odd{ListName(std::string(500, 'z') + "/../con:*?<>|\"x y.scn")};
	CHECK(odd.size() <= 48 + 1 + 16 + 4);
	CHECK(odd.find_first_not_of("abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789-_.") == std::string::npos);
	CHECK(odd.ends_with(".txt"));
}

TEST_CASE("files_opened_ahead: only a name inside the folder of the game goes into a list") {
	using files_opened_ahead::ListedName;
	CHECK(ListedName("./textures\\pkp/a.dds") == "textures/pkp/a.dds");
	CHECK(ListedName("scenery/../models/a.e3d") == "scenery/../models/a.e3d");
	CHECK_FALSE(ListedName("").has_value());
	CHECK_FALSE(ListedName("C:/Windows/win.ini").has_value());
	CHECK_FALSE(ListedName("/etc/passwd").has_value());
	CHECK_FALSE(ListedName("//server/share/a.dds").has_value());
	CHECK_FALSE(ListedName("\\\\?\\C:\\a.dds").has_value());
	CHECK_FALSE(ListedName("../a.dds").has_value());
	CHECK_FALSE(ListedName("textures/con").has_value());
	CHECK_FALSE(ListedName("textures/a.dds:stream").has_value());
	CHECK_FALSE(ListedName("textures/a\r").has_value());
	CHECK_FALSE(ListedName(std::string(2000, 'a')).has_value());
}

TEST_CASE("files_opened_ahead: a list is read back whole, and a damaged one gives nothing") {
	test::scratch_folder const folder{"files_opened_ahead_list"};
	auto const file{folder.root() / "cache" / "list.txt"};
	std::vector<std::string> const names{"scenery/a.scm", "textures/a.dds", "models/a.e3d"};
	REQUIRE(files_opened_ahead::WriteList(file, names));
	CHECK(files_opened_ahead::ReadList(file) == names);
	// nothing left beside it
	CHECK(std::distance(std::filesystem::directory_iterator{file.parent_path()}, std::filesystem::directory_iterator{}) == 1);

	CHECK_FALSE(files_opened_ahead::ReadList(folder.root() / "none.txt").has_value());
	auto const damaged = [&folder](std::string const &Content) { return files_opened_ahead::ReadList(folder.write("damaged.txt", Content)); };
	CHECK(damaged("eu07 files opened ahead 1\n") == std::vector<std::string>{});
	CHECK_FALSE(damaged("").has_value());
	CHECK_FALSE(damaged("eu07 files opened ahead 2\nscenery/a.scm\n").has_value());
	CHECK_FALSE(damaged("eu07 files opened ahead 1\nscenery/a.scm\n../../a.dds\n").has_value());
	CHECK_FALSE(damaged("eu07 files opened ahead 1\nC:/a.dds\n").has_value());
	CHECK_FALSE(damaged("eu07 files opened ahead 1\r\nscenery/a.scm\r\n").has_value());
	CHECK_FALSE(damaged("eu07 files opened ahead 1\n" + std::string(5000, 'a') + "\n").has_value());
}

TEST_CASE("files_opened_ahead: a load which ends whole leaves its files as the list, one broken off the list as it was") {
	test::scratch_folder const folder{"files_opened_ahead_load"};
	auto const list{folder.root() / "list.txt"};

	// no list yet: the files opened are noted once each, in their order, and only those inside the folder of the game
	files_opened_ahead::Begin(list);
	files_opened_ahead::Opened("textures/none-a.dds");
	files_opened_ahead::Opened("./textures/none-a.dds");
	files_opened_ahead::Opened("C:/none.dds");
	files_opened_ahead::Opened("models/none-b.e3d");
	files_opened_ahead::End();
	CHECK(files_opened_ahead::ReadList(list) == std::vector<std::string>{"textures/none-a.dds", "models/none-b.e3d"});
	CHECK(files_opened_ahead::Counts().unlisted == 2);
	// noted no more after the end
	files_opened_ahead::Opened("models/none-c.e3d");

	// the next load begins with that list: its threads open the listed files (missing here, which does no harm) and the load comes to
	// each of them after a thread or before one
	files_opened_ahead::Begin(list);
	files_opened_ahead::Opened("models/none-b.e3d");
	files_opened_ahead::Opened("models/none-c.e3d");
	auto const counts{files_opened_ahead::Counts()};
	CHECK(counts.listed == 2);
	CHECK(counts.ahead + counts.during + counts.first == 1);
	CHECK(counts.unlisted == 1);
	// broken off: the list stays
	auto const before{contentOf(list)};
	files_opened_ahead::Stop();
	CHECK(contentOf(list) == before);
	// and a load begun over one going on doesn't write the list of the one going on
	files_opened_ahead::Begin(list);
	files_opened_ahead::Opened("models/none-d.e3d");
	files_opened_ahead::Begin(list);
	files_opened_ahead::Opened("models/none-e.e3d");
	files_opened_ahead::End();
	CHECK(files_opened_ahead::ReadList(list) == std::vector<std::string>{"models/none-e.e3d"});
}

TEST_CASE("files_opened_ahead: the threads started with the program go on into the load of the same scenario") {
	test::scratch_folder const folder{"files_opened_ahead_start"};
	auto const list{folder.root() / "list.txt"};
	REQUIRE(files_opened_ahead::WriteList(list, {"models/none-a.e3d", "models/none-b.e3d"}));

	files_opened_ahead::OpenAhead(list);
	// nothing is noted before the load begins
	files_opened_ahead::Opened("models/none-c.e3d");
	CHECK(files_opened_ahead::Counts().unlisted == 0);
	files_opened_ahead::Begin(list);
	files_opened_ahead::Opened("models/none-a.e3d");
	auto const counts{files_opened_ahead::Counts()};
	CHECK(counts.listed == 2);
	CHECK(counts.ahead + counts.during + counts.first == 1);
	files_opened_ahead::Stop();
	CHECK(files_opened_ahead::ReadList(list) == std::vector<std::string>{"models/none-a.e3d", "models/none-b.e3d"});
}
