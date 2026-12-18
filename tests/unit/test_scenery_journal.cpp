#include "stdafx.h"
#include "doctest.h"
#include "editor/sceneryJournal.hpp"

#include <algorithm>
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

// a plain save of the editor: the files written as given, the journal told what they held before
void save(fs::path const &Folder, std::vector<std::pair<std::string, std::string>> const &Files)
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
	scenery_journal::note_saved(Folder / "test.scn", saved);
}

int version(fs::path const &Folder, char const *Text)
{
	std::string error;
	auto const number{scenery_journal::record(Folder / "test.scn", Folder, Text, {}, error)};
	CHECK(error.empty());
	return number;
}

scenery_journal::change_count count_of(std::vector<scenery_journal::change_count> const &Counts, std::string const &Kind)
{
	auto const found{std::ranges::find(Counts, Kind, &scenery_journal::change_count::kind)};
	return found == Counts.end() ? scenery_journal::change_count{Kind} : *found;
}

} // namespace

TEST_CASE("scenery journal: the description is kept beside the scenery, and an empty one removes its file")
{
	scratch_folder folder;
	auto const scenario{folder.path / "test.scn"};
	CHECK(scenery_journal::read_notes(scenario) == std::string{});
	CHECK(scenery_journal::write_notes(scenario, "the station to finish\nsignals missing"));
	CHECK(scenery_journal::read_notes(scenario) == "the station to finish\nsignals missing");
	CHECK(fs::exists(folder.path / "test.scn.notes.txt"));
	CHECK(scenery_journal::write_notes(scenario, "  \n"));
	CHECK_FALSE(fs::exists(folder.path / "test.scn.notes.txt"));
}

TEST_CASE("scenery journal: plain saves make no entry, a version takes every file they wrote since the last one")
{
	scratch_folder folder;
	auto const scenario{folder.path / "test.scn"};
	write(scenario, "original scn");
	save(folder.path, {{"test.scn", "scn 1"}});
	save(folder.path, {{"inc/a.inc", "a 1"}, {"test.scn", "scn 2"}});
	CHECK(scenery_journal::entries(scenario).empty());
	CHECK(scenery_journal::waiting(scenario) == std::vector<std::string>{"test.scn", "inc/a.inc"});
	CHECK(version(folder.path, "the station\nsignals to do") == 1);
	CHECK(scenery_journal::waiting(scenario).empty());
	// nothing waits: no version
	CHECK(version(folder.path, "nothing") == 0);
	save(folder.path, {{"test.scn", "scn 3"}});
	CHECK(version(folder.path, "more") == 2);
	auto const list{scenery_journal::entries(scenario)};
	REQUIRE(list.size() == 2);
	CHECK(list[0].number == 2);
	CHECK(list[0].files == std::vector<std::string>{"test.scn"});
	CHECK(list[1].text == "the station\nsignals to do");
	CHECK(list[1].files == std::vector<std::string>{"test.scn", "inc/a.inc"});
	CHECK(list[1].time.size() == 19);
}

TEST_CASE("scenery journal: going back gives the files as the version left them, and can be taken back")
{
	scratch_folder folder;
	auto const scenario{folder.path / "test.scn"};
	write(scenario, "original scn");
	write(folder.path / "inc/b.inc", "b original");
	save(folder.path, {{"test.scn", "scn 1"}});
	save(folder.path, {{"test.scn", "scn 1b"}});
	version(folder.path, "1");
	save(folder.path, {{"test.scn", "scn 2"}, {"inc/b.inc", "b 2"}, {"inc/new.inc", "new 2"}});
	version(folder.path, "2");
	save(folder.path, {{"test.scn", "scn 3"}});
	version(folder.path, "3");

	std::string error;
	REQUIRE(scenery_journal::restore(scenario, folder.path, 1, error));
	CHECK(error.empty());
	CHECK(read(scenario) == "scn 1b");
	// first saved after the version: its content from before the editor wrote it
	CHECK(read(folder.path / "inc/b.inc") == "b original");
	// made after the version: left where it is, the files brought back don't include it
	CHECK(read(folder.path / "inc/new.inc") == "new 2");
	auto const list{scenery_journal::entries(scenario)};
	REQUIRE(list.size() == 5);
	CHECK(list[1].number == 4);

	REQUIRE(scenery_journal::restore(scenario, folder.path, 4, error));
	CHECK(read(scenario) == "scn 3");
	CHECK(read(folder.path / "inc/b.inc") == "b 2");

	CHECK_FALSE(scenery_journal::restore(scenario, folder.path, 99, error));
	CHECK_FALSE(error.empty());
}

TEST_CASE("scenery journal: the definitions of two versions of a file compared by kind")
{
	std::string const old{
	    "// a comment with node -1 0 x track\n"
	    "node -1 0 t1 track normal 100 1.435 0.2 25 20 0 1 flat\n 0 0 0 0 0 0 0 0 0 0 0 0 0 0 100 0 endtrack\n"
	    "node -1 0 t2 track normal 50 endtrack\n"
	    "node -1 0 none model 1 0 2 0 drzewa/sosna.t3d none endmodel\n"
	    "/* node -1 0 hidden track endtrack */\n"
	    "event e1 multiple 0 none a b endevent\n"
	    "include inc/a.inc 1 2 end\n"};
	std::string const now{
	    "node -1 0 t1 track normal 100 1.435 0.2 25 20 0 1 flat\n 0 0 0 0 0 0 0 0 0 0 0 0 0 0 120 0 endtrack\n"
	    "node -1 0 t3 track normal 40 endtrack\n"
	    "node -1 0 t4 track normal 40 endtrack\n"
	    "node -1 0 none model 5 0 2 0 drzewa/sosna.t3d none endmodel\n"
	    "node -1 0 none model 9 0 2 0 drzewa/sosna.t3d none endmodel\n"
	    "node 1000 0 tri1 triangles grass/x\n 0 0 0 endtri\n"
	    "event e1 multiple 0 none a b endevent\n"
	    "include inc/a.inc 1 2 end\n"};
	auto const counts{scenery_journal::compare(old, now)};
	auto const tracks{count_of(counts, "tracks")};
	CHECK(tracks.added == 2);
	CHECK(tracks.removed == 1);
	CHECK(tracks.changed == 1);
	// unnamed: the one moved is one removed and one added
	auto const models{count_of(counts, "models")};
	CHECK(models.added == 2);
	CHECK(models.removed == 1);
	CHECK(count_of(counts, "shapes and terrain").added == 1);
	// the same in both: not listed
	CHECK(std::ranges::none_of(counts, [](auto const &Count) { return Count.kind == "events" || Count.kind == "includes"; }));
	CHECK(counts.front().kind == "tracks");
	CHECK(scenery_journal::describe(counts).starts_with("tracks: +2, -1, changed 1\nmodels: +2, -1"));
}

TEST_CASE("scenery journal: an event launcher and a power source end with a bare end, as the loader reads them")
{
	// before: an event launcher took in the tokens up to the next endevent, a power source those up to the next endtraction
	std::string const old{
	    "node -1 0 l1 eventlauncher 0 0 0 10 none 0 ev1 end\n"
	    "event ev1 multiple 0 none a b endevent\n"
	    "node -1 0 ps1 tractionpowersource 0 0 0 3000 600 10 0.2 0.2 0.1 end\n"
	    "node -1 0 w1 traction none 0 endtraction\n"
	    "node -1 0 t1 track normal 50 endtrack\n"};
	std::string const now{
	    "node -1 0 l1 eventlauncher 0 0 0 20 none 0 ev1 end\n"
	    "event ev1 multiple 0 none a b endevent\n"
	    "node -1 0 ps1 tractionpowersource 0 0 0 3000 600 10 0.2 0.2 0.1 end\n"
	    "node -1 0 w1 traction none 0 endtraction\n"
	    "node -1 0 t1 track normal 50 endtrack\n"
	    "node -1 0 t2 track normal 40 endtrack\n"};
	auto const counts{scenery_journal::compare(old, now)};
	auto const launchers{count_of(counts, "event launchers")};
	CHECK(launchers.changed == 1);
	CHECK(launchers.added == 0);
	CHECK(count_of(counts, "tracks").added == 1);
	// the event, the power source and the wire are the same in both: not listed
	CHECK(std::ranges::none_of(counts, [](auto const &Count) { return Count.kind == "events" || Count.kind == "catenary power" || Count.kind == "catenary"; }));
}

TEST_CASE("scenery journal: the changes since the last version are counted from the files waiting")
{
	scratch_folder folder;
	auto const scenario{folder.path / "test.scn"};
	write(scenario, "node -1 0 t1 track normal 1 endtrack\n");
	save(folder.path, {{"test.scn", "node -1 0 t1 track normal 1 endtrack\nnode -1 0 t2 track normal 1 endtrack\n"}});
	CHECK(count_of(scenery_journal::changes_since_version(scenario, folder.path), "tracks").added == 1);
	version(folder.path, "t2");
	save(folder.path, {{"test.scn", "node -1 0 t2 track normal 1 endtrack\n"}});
	auto const counts{scenery_journal::changes_since_version(scenario, folder.path)};
	CHECK(count_of(counts, "tracks").removed == 1);
	CHECK(count_of(counts, "tracks").added == 0);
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
	save(folder.path, {{"test.scn", "scn 1"}});
	std::vector<std::string> names;
	for (auto const &file : scenery_journal::owned_files(scenario))
		names.emplace_back(file.filename().string());
	std::ranges::sort(names);
	CHECK(names == std::vector<std::string>{"test.scn", "test.scn.bak", "test.scn.bak-20261216-010203-przed-terenem-edytora", "test.scn.history", "test.scn.notes.txt"});
}
