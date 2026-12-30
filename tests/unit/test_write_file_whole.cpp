#include "stdafx.h"
#include "doctest.h"

#include "letgo.h"
#include "scratch.h"
#include "utilities/utilities.h"

#include <algorithm>
#include <chrono>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <string>
#include <system_error>

// the files the editor saves for good (the terrain, the presets, the forest map): a write that fails leaves the old content
namespace {

std::string content_of(std::string const &Path) {
	std::ifstream file{Path, std::ios::binary};
	return {std::istreambuf_iterator<char>{file}, std::istreambuf_iterator<char>{}};
}

#ifdef _WIN32
// the file opened as a virus scanner reads it: others may read and write it, not replace it
HANDLE hold(std::string const &Path) {
	return CreateFileA(Path.c_str(), GENERIC_READ, FILE_SHARE_READ | FILE_SHARE_WRITE, nullptr, OPEN_EXISTING, FILE_ATTRIBUTE_NORMAL, nullptr);
}
#endif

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
	std::filesystem::path const path{folder.path("taken")};
	CHECK_FALSE(WriteFileWhole(path, "new content"));
	CHECK(std::filesystem::is_directory(path));
	CHECK_FALSE(std::filesystem::exists(folder.path("taken.tmp")));
	// nor one in a folder that isn't there
	CHECK_FALSE(WriteFileWhole(folder.path("missing/file.txt"), "new content"));
}

TEST_CASE("a rename which fails for another reason than a file held fails at once, without using the wait") {
	test::scratch_folder const folder{"rename_held_other"};
	RenameWait wait;
	std::error_code error;
	CHECK_FALSE(RenameHeld(folder.path("missing.txt"), folder.path("file.txt"), error, wait));
	CHECK(error);
	// nor a folder in the place of the file
	folder.write("taken/inside.txt", "x");
	auto const from{folder.write("file.tmp", "new")};
	CHECK_FALSE(RenameHeld(from, folder.path("taken"), error, wait));
	CHECK(wait.left == std::chrono::milliseconds{1000});
}

#ifdef _WIN32
TEST_CASE("a file held a moment by another program is replaced once it lets go") {
	test::until_let_go_in_time([] {
		test::scratch_folder const folder{"rename_held_moment"};
		auto const path{folder.write("file.txt", "old")};
		auto const held{hold(path)};
		REQUIRE(held != INVALID_HANDLE_VALUE);
		test::let_go_later release{[held] { CloseHandle(held); }};
		auto const written{WriteFileWhole(path, "new content")};
		if (!release.in_time())
			return false;
		CHECK(written);
		CHECK(content_of(path) == "new content");
		return true;
	});
}

TEST_CASE("a file held for good is given up after the wait, and the renames sharing the wait don't wait for it again") {
	test::scratch_folder const folder{"rename_held_for_good"};
	auto const first{folder.write("first.txt", "old")};
	auto const second{folder.write("second.txt", "old")};
	auto const heldFirst{hold(first)};
	auto const heldSecond{hold(second)};
	REQUIRE(heldFirst != INVALID_HANDLE_VALUE);
	REQUIRE(heldSecond != INVALID_HANDLE_VALUE);
	RenameWait wait;
	std::error_code error;
	auto const start{std::chrono::steady_clock::now()};
	CHECK_FALSE(RenameHeld(folder.write("first.tmp", "new"), first, error, wait));
	auto const waited{std::chrono::steady_clock::now() - start};
	CHECK(waited >= std::chrono::milliseconds{900});
	CHECK(wait.left.count() == 0);
	// a wait of its own would take a second each time; without it only a busy machine makes one of them that long
	auto shortest{std::chrono::steady_clock::duration::max()};
	for (auto attempt{0}; attempt < 20 && shortest >= std::chrono::milliseconds{900}; ++attempt) {
		auto const again{std::chrono::steady_clock::now()};
		CHECK_FALSE(RenameHeld(folder.write("second.tmp", "new"), second, error, wait));
		shortest = std::min(shortest, std::chrono::steady_clock::now() - again);
	}
	CHECK(shortest < std::chrono::milliseconds{900});
	CloseHandle(heldFirst);
	CloseHandle(heldSecond);
	CHECK(content_of(first) == "old");
	CHECK(content_of(second) == "old");
}
#endif
