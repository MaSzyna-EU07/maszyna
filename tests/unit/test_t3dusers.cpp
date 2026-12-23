#include "stdafx.h"

#include "doctest.h"
#include "scratch.h"

#include "model/t3dusers.h"

#include <chrono>
#include <filesystem>
#include <fstream>
#include <string>
#include <thread>
#include <vector>

namespace {

// a folder of the game in the build folder, with T3D files which include one another, removed when the test is over
class game_folder {
  public:
	game_folder() : m_root{test::scratch_path("t3dusers_game")} {
		std::filesystem::remove_all(m_root);
		write("dynamic/c/parts.t3d", "Parent: none\nType: Mesh\nName: part\n");
		write("dynamic/a/base.t3d", "include dynamic/c/parts.t3d end\nParent: none\n");
		write("dynamic/b/main.t3d", "Include dynamic\\a\\base.t3d end\n// include dynamic/x/commented.t3d end\n");
		write("models/m.t3d", "include Dynamic/C/Parts.t3d 1 2 end\n");
		// not a model: not read
		write("models/notes.txt", "include dynamic/c/parts.t3d end\n");
	}
	game_folder(game_folder const &) = delete;
	game_folder &operator=(game_folder const &) = delete;
	~game_folder() {
		std::error_code error;
		std::filesystem::remove_all(m_root, error);
	}
	std::filesystem::path const &root() const {
		return m_root;
	}

  private:
	void write(std::filesystem::path const &Name, std::string const &Text) const {
		auto const path{m_root / Name};
		std::filesystem::create_directories(path.parent_path());
		std::ofstream{path, std::ios::binary} << Text;
	}

	std::filesystem::path m_root;
};

std::vector<std::filesystem::path> const folders{"dynamic", "models"};

} // namespace

TEST_CASE("t3d users: the files which include a file, directly or through others") {
	game_folder const game;
	t3d_edit::ReadCounts counts;
	std::stop_source const stop;
	auto const index{t3d_edit::ReadIncluders(game.root(), folders, stop.get_token(), counts)};
	CHECK(counts.found.load() == 4);
	CHECK(counts.read.load() == 4);
	CHECK(t3d_edit::DirectUsersOf(index, "dynamic/c/parts.t3d") == std::vector<std::string>{"dynamic/a/base.t3d", "models/m.t3d"});
	CHECK(t3d_edit::UsersOf(index, "Dynamic\\C\\parts.t3d") == std::vector<std::string>{"dynamic/a/base.t3d", "dynamic/b/main.t3d", "models/m.t3d"});
	CHECK(t3d_edit::UsersOf(index, "dynamic/a/base.t3d") == std::vector<std::string>{"dynamic/b/main.t3d"});
	CHECK(t3d_edit::UsersOf(index, "dynamic/x/commented.t3d").empty());
	CHECK(t3d_edit::UsersOf(index, "dynamic/b/main.t3d").empty());
}

TEST_CASE("t3d users: the index read on a thread of its own") {
	game_folder const game;
	t3d_edit::IncludeIndex index;
	CHECK(index.Users("dynamic/c/parts.t3d").empty());
	index.Start(game.root(), folders);
	CHECK(index.Started());
	auto const until{std::chrono::steady_clock::now() + std::chrono::seconds{30}};
	while ((false == index.Ready()) && (std::chrono::steady_clock::now() < until)) {
		std::this_thread::sleep_for(std::chrono::milliseconds{5});
	}
	REQUIRE(index.Ready());
	CHECK(index.FilesRead() == 4);
	CHECK(index.Users("dynamic/c/parts.t3d").size() == 3);
	CHECK(index.DirectUsers("dynamic/c/parts.t3d").size() == 2);
}
