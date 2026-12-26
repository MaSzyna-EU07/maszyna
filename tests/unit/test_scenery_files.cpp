#include "stdafx.h"
#include "doctest.h"
#include "editor/sceneryFiles.hpp"

#include <string>
#include <vector>

TEST_CASE("scenery files: the files of a scenery named from the game folder, each once, the templates and the names leaving it left out")
{
	std::vector<std::string> const files{"$lk27.scn", "lk27\\tory.scm", "LK27/Tory.scm", "lk27/siec.ctn", "ip/pkp/sem.inc", "../evil.scm", "/abs.scm", ""};
	std::vector<std::string> const folders{"terrain\\lk27", "terrain/LK27/", "../terrain/x/"};
	auto const tracked{scenery_files::Collect("scenery/", files, folders)};
	CHECK(tracked.files == std::vector<std::string>{"scenery/$lk27.scn", "scenery/lk27/siec.ctn", "scenery/lk27/tory.scm"});
	CHECK(tracked.folders == std::vector<std::string>{"terrain/lk27/"});
}

TEST_CASE("scenery files: the scenery folder is taken with or without its trailing slash")
{
	std::vector<std::string> const files{"a.scn"};
	CHECK(scenery_files::Collect("scenery", files, {}).files == std::vector<std::string>{"scenery/a.scn"});
	CHECK(scenery_files::Collect("scenery\\", files, {}).files == std::vector<std::string>{"scenery/a.scn"});
}
