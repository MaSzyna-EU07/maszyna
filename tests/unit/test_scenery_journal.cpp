#include "stdafx.h"
#include "doctest.h"
#include "editor/sceneryJournal.hpp"

#include <filesystem>
#include <fstream>
#include <iterator>
#include <string>
#include <vector>

namespace
{

namespace fs = std::filesystem;

// a scenery folder of its own in the build folder, removed when the test ends
struct scratch_folder
{
	fs::path path{fs::path{EU07_UNIT_TESTS_SCRATCH} / "scenery_journal_test"};
	scratch_folder()
	{
		std::error_code error;
		fs::remove_all(path, error);
		fs::create_directories(path / "inc", error);
	}
	~scratch_folder()
	{
		std::error_code error;
		fs::remove_all(path, error);
	}
	scratch_folder(scratch_folder const &) = delete;
	scratch_folder &operator=(scratch_folder const &) = delete;
};

void write(fs::path const &Path, std::string const &Text)
{
	std::ofstream{Path, std::ios::binary | std::ios::trunc} << Text;
}

std::string read(fs::path const &Path)
{
	std::ifstream input{Path, std::ios::binary};
	return {std::istreambuf_iterator<char>(input), std::istreambuf_iterator<char>()};
}

// a save of the editor: the files written as given, the journal told what they held before
int save(fs::path const &Folder, std::vector<std::pair<std::string, std::string>> const &Files, char const *Summary)
{
	std::vector<scenery_journal::saved_file> saved;
	for (auto const &[name, text] : Files)
	{
		std::optional<std::string> before;
		if (fs::exists(Folder / name))
			before = read(Folder / name);
		write(Folder / name, text);
		saved.push_back({name, before});
	}
	std::string error;
	auto const number{scenery_journal::record(Folder / "test.scn", Folder, Summary, saved, error)};
	CHECK(error.empty());
	return number;
}

} // namespace

TEST_CASE("scenery journal: the description is kept beside the scenery, and an empty one removes its file")
{
	scratch_folder folder;
	auto const scenario{folder.path / "test.scn"};
	CHECK(scenery_journal::read_notes(scenario).empty());
	CHECK(scenery_journal::write_notes(scenario, "the station to finish\nsignals missing"));
	CHECK(scenery_journal::read_notes(scenario) == "the station to finish\nsignals missing");
	CHECK(fs::exists(folder.path / "test.scn.notes.txt"));
	CHECK(scenery_journal::write_notes(scenario, "  \n"));
	CHECK_FALSE(fs::exists(folder.path / "test.scn.notes.txt"));
}

TEST_CASE("scenery journal: each save is an entry with its files, the newest first, and its note can be written later")
{
	scratch_folder folder;
	auto const scenario{folder.path / "test.scn"};
	write(scenario, "original scn");
	CHECK(save(folder.path, {{"test.scn", "scn 1"}, {"inc/a.inc", "a 1"}}, "added: 2") == 1);
	CHECK(save(folder.path, {{"test.scn", "scn 2"}}, "moved: 1") == 2);
	auto const list{scenery_journal::entries(scenario)};
	REQUIRE(list.size() == 2);
	CHECK(list[0].number == 2);
	CHECK(list[0].summary == "moved: 1");
	CHECK(list[1].files == std::vector<std::string>{"test.scn", "inc/a.inc"});
	CHECK(scenery_journal::set_note(scenario, 1, "first try of the station\nto check the switches"));
	auto const again{scenery_journal::entries(scenario)};
	CHECK(again[1].note == "first try of the station\nto check the switches");
	CHECK(again[1].summary == "added: 2");
	CHECK_FALSE(scenery_journal::set_note(scenario, 7, "no such entry"));
}

TEST_CASE("scenery journal: going back gives the files as the entry left them, and can be taken back")
{
	scratch_folder folder;
	auto const scenario{folder.path / "test.scn"};
	write(scenario, "original scn");
	write(folder.path / "inc/b.inc", "b original");
	save(folder.path, {{"test.scn", "scn 1"}}, "1");
	save(folder.path, {{"test.scn", "scn 2"}, {"inc/b.inc", "b 2"}, {"inc/new.inc", "new 2"}}, "2");
	save(folder.path, {{"test.scn", "scn 3"}}, "3");

	std::string error;
	REQUIRE(scenery_journal::restore(scenario, folder.path, 1, error));
	CHECK(error.empty());
	CHECK(read(scenario) == "scn 1");
	// written first by a later save: its content from before that save
	CHECK(read(folder.path / "inc/b.inc") == "b original");
	// made by a later save: left where it is, the files brought back don't include it
	CHECK(read(folder.path / "inc/new.inc") == "new 2");
	// the state before going back and the state after it are entries too
	auto const list{scenery_journal::entries(scenario)};
	REQUIRE(list.size() == 5);
	CHECK(list[1].number == 4);

	REQUIRE(scenery_journal::restore(scenario, folder.path, 4, error));
	CHECK(read(scenario) == "scn 3");
	CHECK(read(folder.path / "inc/b.inc") == "b 2");

	CHECK_FALSE(scenery_journal::restore(scenario, folder.path, 99, error));
	CHECK_FALSE(error.empty());
}

TEST_CASE("scenery journal: a name leaving the scenery folder isn't taken")
{
	CHECK(scenery_journal::safe_name("test.scn"));
	CHECK(scenery_journal::safe_name("inc/a.inc"));
	CHECK_FALSE(scenery_journal::safe_name(""));
	CHECK_FALSE(scenery_journal::safe_name("../eu07.ini"));
	CHECK_FALSE(scenery_journal::safe_name("inc/../../x.scn"));
	CHECK_FALSE(scenery_journal::safe_name("/etc/x"));
}

TEST_CASE("scenery journal: the deletion takes the scenario, its backups, the description and the journal, not other files")
{
	scratch_folder folder;
	auto const scenario{folder.path / "test.scn"};
	write(scenario, "scn");
	write(folder.path / "test.scn.bak", "bak");
	write(folder.path / "test.scn.bak-20261216-010203-przed-terenem-edytora", "bak");
	write(folder.path / "test.scn.bakery.scn", "another scenery");
	write(folder.path / "test2.scn", "another scenery");
	scenery_journal::write_notes(scenario, "notes");
	save(folder.path, {{"test.scn", "scn 1"}}, "1");
	std::vector<std::string> names;
	for (auto const &file : scenery_journal::owned_files(scenario))
		names.emplace_back(file.filename().string());
	std::ranges::sort(names);
	CHECK(names == std::vector<std::string>{"test.scn", "test.scn.bak", "test.scn.bak-20261216-010203-przed-terenem-edytora", "test.scn.history", "test.scn.notes.txt"});
}
