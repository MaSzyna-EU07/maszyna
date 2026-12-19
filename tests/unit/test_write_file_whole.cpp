#include "stdafx.h"
#include "doctest.h"

#include "scratch.h"
#include "utilities/utilities.h"

#include <filesystem>
#include <fstream>
#include <iterator>
#include <string>

// the files the editor saves for good (the terrain, the presets, the forest map): a write that fails leaves the old content
namespace {

std::string content_of(std::string const &Path) {
	std::ifstream file{Path, std::ios::binary};
	return {std::istreambuf_iterator<char>{file}, std::istreambuf_iterator<char>{}};
}

} // namespace

TEST_CASE("a file written whole replaces the old one") {
	test::scratch_folder const folder{"write_file_whole"};
	auto const path{folder.write("file.txt", "old")};
	CHECK(WriteFileWhole(path, "new content"));
	CHECK(content_of(path) == "new content");
	CHECK_FALSE(std::filesystem::exists(path + ".tmp"));
}

TEST_CASE("a file that can't be put in place stays as it was, without a leftover") {
	test::scratch_folder const folder{"write_file_whole_fails"};
	// a folder with something in it can't be replaced by a file
	folder.write("taken/inside.txt", "x");
	auto const path{folder.path("taken")};
	CHECK_FALSE(WriteFileWhole(path, "new content"));
	CHECK(std::filesystem::is_directory(path));
	CHECK_FALSE(std::filesystem::exists(path + ".tmp"));
	// nor one in a folder that isn't there
	CHECK_FALSE(WriteFileWhole(folder.path("missing/file.txt"), "new content"));
}
