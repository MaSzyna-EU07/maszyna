#include "stdafx.h"
#include "doctest.h"
#include "letgo.h"
#include "scratch.h"
#include "editor/sceneryJournal.hpp"
#include "utilities/utilities.h"

#include <algorithm>
#include <chrono>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <string>
#include <thread>
#include <vector>

namespace
{

namespace fs = std::filesystem;

// a scenery folder of its own in the build folder, removed when the test ends
struct ScratchFolder
{
	fs::path path{test::scratch_path("scenery_journal")};
	ScratchFolder()
	{
		std::error_code error;
		fs::remove_all(path, error);
		fs::create_directories(path / "inc", error);
	}
	~ScratchFolder()
	{
		std::error_code error;
		fs::remove_all(path, error);
	}
	ScratchFolder(ScratchFolder const &) = delete;
	ScratchFolder &operator=(ScratchFolder const &) = delete;
};

void write(fs::path const &path, std::string const &text)
{
	std::ofstream{path, std::ios::binary | std::ios::trunc} << text;
}

std::string read(fs::path const &path)
{
	std::ifstream input{path, std::ios::binary};
	return {std::istreambuf_iterator<char>(input), std::istreambuf_iterator<char>()};
}

// a plain save of the editor: the files written as given, the journal told what they held before
void save(fs::path const &folder, std::vector<std::pair<std::string, std::string>> const &files)
{
	std::vector<scenery_journal::SavedFile> saved;
	for (auto const &[name, text] : files)
	{
		std::optional<std::string> before;
		if (fs::exists(folder / name))
			before = read(folder / name);
		write(folder / name, text);
		saved.emplace_back(name, before);
	}
	scenery_journal::NoteSaved(folder / "test.scn", saved);
}

int version(fs::path const &folder, char const *text)
{
	std::string error;
	auto const number{scenery_journal::Record(folder / "test.scn", folder, text, {}, error)};
	CHECK(error.empty());
	return number;
}

scenery_journal::ChangeCount countOf(std::vector<scenery_journal::ChangeCount> const &counts, std::string const &kind)
{
	auto const found{std::ranges::find(counts, kind, &scenery_journal::ChangeCount::kind)};
	return found == counts.end() ? scenery_journal::ChangeCount{kind} : *found;
}


// a write of Path made to fail: the journal writes through Path.tmp, and a folder there holding a file can't be opened for
// writing nor removed in its place, on any system and without rights taken away
void blockWrite(fs::path const &path)
{
	auto temporary{path};
	temporary += ".tmp";
	fs::create_directories(temporary);
	write(temporary / "held", "held");
}

void unblockWrite(fs::path const &path)
{
	auto temporary{path};
	temporary += ".tmp";
	std::error_code error;
	fs::remove_all(temporary, error);
}

// the files of a folder and its subfolders with their content, the journal left out: what the scenery is on the disk
std::vector<std::pair<std::string, std::string>> sceneryFiles(fs::path const &folder)
{
	std::vector<std::pair<std::string, std::string>> files;
	for (auto const &item : fs::recursive_directory_iterator{folder})
	{
		auto const name{fs::relative(item.path(), folder).generic_string()};
		if (name.starts_with("test.scn.history") || false == item.is_regular_file())
			continue;
		files.emplace_back(name, read(item.path()));
	}
	std::ranges::sort(files);
	return files;
}
} // namespace

TEST_CASE("scenery journal: the description is kept beside the scenery, and an empty one removes its file")
{
	ScratchFolder folder;
	auto const scenario{folder.path / "test.scn"};
	CHECK(scenery_journal::ReadNotes(scenario) == std::string{});
	CHECK(scenery_journal::WriteNotes(scenario, "the station to finish\nsignals missing"));
	CHECK(scenery_journal::ReadNotes(scenario) == "the station to finish\nsignals missing");
	CHECK(fs::exists(folder.path / "test.scn.notes.txt"));
	CHECK(scenery_journal::WriteNotes(scenario, "  \n"));
	CHECK_FALSE(fs::exists(folder.path / "test.scn.notes.txt"));
}

TEST_CASE("scenery journal: plain saves make no entry, a version takes every file they wrote since the last one")
{
	ScratchFolder folder;
	auto const scenario{folder.path / "test.scn"};
	write(scenario, "original scn");
	save(folder.path, {{"test.scn", "scn 1"}});
	save(folder.path, {{"inc/a.inc", "a 1"}, {"test.scn", "scn 2"}});
	CHECK(scenery_journal::Entries(scenario).empty());
	CHECK(scenery_journal::Waiting(scenario) == std::vector<std::string>{"test.scn", "inc/a.inc"});
	CHECK(version(folder.path, "the station\nsignals to do") == 1);
	CHECK(scenery_journal::Waiting(scenario).empty());
	// nothing waits: no version
	CHECK(version(folder.path, "nothing") == 0);
	save(folder.path, {{"test.scn", "scn 3"}});
	CHECK(version(folder.path, "more") == 2);
	auto const list{scenery_journal::Entries(scenario)};
	REQUIRE(list.size() == 2);
	CHECK(list[0].number == 2);
	CHECK(list[0].files == std::vector<std::string>{"test.scn"});
	CHECK(list[1].text == "the station\nsignals to do");
	CHECK(list[1].files == std::vector<std::string>{"test.scn", "inc/a.inc"});
	CHECK(list[1].time.size() == 19);
}

TEST_CASE("scenery journal: going back gives the files as the version left them, and can be taken back")
{
	ScratchFolder folder;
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
	REQUIRE(scenery_journal::Restore(scenario, folder.path, 1, error));
	CHECK(error.empty());
	CHECK(read(scenario) == "scn 1b");
	// first saved after the version: its content from before the editor wrote it
	CHECK(read(folder.path / "inc/b.inc") == "b original");
	// made after the version: left where it is, the files brought back don't include it
	CHECK(read(folder.path / "inc/new.inc") == "new 2");
	auto const list{scenery_journal::Entries(scenario)};
	REQUIRE(list.size() == 5);
	CHECK(list[1].number == 4);

	REQUIRE(scenery_journal::Restore(scenario, folder.path, 4, error));
	CHECK(read(scenario) == "scn 3");
	CHECK(read(folder.path / "inc/b.inc") == "b 2");

	CHECK_FALSE(scenery_journal::Restore(scenario, folder.path, 99, error));
	CHECK_FALSE(error.empty());
}

TEST_CASE("scenery journal: going back brings back a file saved since the last version too, the same at the first step")
{
	ScratchFolder folder;
	auto const scenario{folder.path / "test.scn"};
	write(scenario, "original scn");
	write(folder.path / "inc/a.inc", "a original");
	save(folder.path, {{"test.scn", "scn 1"}});
	version(folder.path, "1");
	// saved after version 1 and in no version: it waits, its original in base/
	save(folder.path, {{"inc/a.inc", "a edited"}});

	std::string error;
	REQUIRE(scenery_journal::Restore(scenario, folder.path, 1, error));
	CHECK(read(scenario) == "scn 1");
	CHECK(read(folder.path / "inc/a.inc") == "a original");
	// the state before the step keeps the edit, so going back to it gives it again
	auto const list{scenery_journal::Entries(scenario)};
	REQUIRE(list.size() == 3);
	REQUIRE(scenery_journal::Restore(scenario, folder.path, list[1].number, error));
	CHECK(read(folder.path / "inc/a.inc") == "a edited");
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
	auto const counts{scenery_journal::Compare(old, now)};
	auto const tracks{countOf(counts, "tracks")};
	CHECK(tracks.added == 2);
	CHECK(tracks.removed == 1);
	CHECK(tracks.changed == 1);
	// unnamed: the one moved is one removed and one added
	auto const models{countOf(counts, "models")};
	CHECK(models.added == 2);
	CHECK(models.removed == 1);
	CHECK(countOf(counts, "shapes and terrain").added == 1);
	// the same in both: not listed
	CHECK(std::ranges::none_of(counts, [](auto const &count) { return count.kind == "events" || count.kind == "includes"; }));
	CHECK(counts.front().kind == "tracks");
	CHECK(scenery_journal::Describe(counts).starts_with("tracks: +2, -1, changed 1\nmodels: +2, -1"));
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
	auto const counts{scenery_journal::Compare(old, now)};
	auto const launchers{countOf(counts, "event launchers")};
	CHECK(launchers.changed == 1);
	CHECK(launchers.added == 0);
	CHECK(countOf(counts, "tracks").added == 1);
	// the event, the power source and the wire are the same in both: not listed
	CHECK(std::ranges::none_of(counts, [](auto const &count) { return count.kind == "events" || count.kind == "catenary power" || count.kind == "catenary"; }));
}

TEST_CASE("scenery journal: the changes since the last version are counted from the files waiting")
{
	ScratchFolder folder;
	auto const scenario{folder.path / "test.scn"};
	write(scenario, "node -1 0 t1 track normal 1 endtrack\n");
	save(folder.path, {{"test.scn", "node -1 0 t1 track normal 1 endtrack\nnode -1 0 t2 track normal 1 endtrack\n"}});
	CHECK(countOf(scenery_journal::ChangesSinceVersion(scenario, folder.path), "tracks").added == 1);
	version(folder.path, "t2");
	save(folder.path, {{"test.scn", "node -1 0 t2 track normal 1 endtrack\n"}});
	auto const counts{scenery_journal::ChangesSinceVersion(scenario, folder.path)};
	CHECK(countOf(counts, "tracks").removed == 1);
	CHECK(countOf(counts, "tracks").added == 0);
}

TEST_CASE("scenery journal: a name leaving the scenery folder isn't taken")
{
	CHECK(scenery_journal::SafeName("test.scn"));
	CHECK(scenery_journal::SafeName("inc/a.inc"));
	CHECK_FALSE(scenery_journal::SafeName(""));
	CHECK_FALSE(scenery_journal::SafeName("../eu07.ini"));
	CHECK_FALSE(scenery_journal::SafeName("inc/../../x.scn"));
	CHECK_FALSE(scenery_journal::SafeName("/etc/x"));
}

TEST_CASE("scenery journal: the deletion takes the scenario, its backups, the description and the journal, not other files")
{
	ScratchFolder folder;
	auto const scenario{folder.path / "test.scn"};
	write(scenario, "scn");
	write(folder.path / "test.scn.bak", "bak");
	write(folder.path / "test.scn.bak-20261216-010203-przed-terenem-edytora", "bak");
	write(folder.path / "test.scn.bakery.scn", "another scenery");
	write(folder.path / "test2.scn", "another scenery");
	scenery_journal::WriteNotes(scenario, "notes");
	save(folder.path, {{"test.scn", "scn 1"}});
	std::vector<std::string> names;
	for (auto const &file : scenery_journal::OwnedFiles(scenario))
		names.emplace_back(file.filename().string());
	std::ranges::sort(names);
	CHECK(names == std::vector<std::string>{"test.scn", "test.scn.bak", "test.scn.bak-20261216-010203-przed-terenem-edytora", "test.scn.history", "test.scn.notes.txt"});
}

TEST_CASE("scenery journal: going back changes no file when the state before it can't be kept")
{
	ScratchFolder folder;
	auto const scenario{folder.path / "test.scn"};
	write(scenario, "original scn");
	save(folder.path, {{"test.scn", "scn 1"}});
	version(folder.path, "1");
	save(folder.path, {{"test.scn", "scn 2"}, {"inc/a.inc", "a 2"}});
	auto const before{sceneryFiles(folder.path)};
	// the entry of the state before going back is #2: its copy of the scenario can't be written
	blockWrite(folder.path / "test.scn.history" / "0002" / "after" / "test.scn");

	std::string error;
	CHECK_FALSE(scenery_journal::Restore(scenario, folder.path, 1, error));
	CHECK_FALSE(error.empty());
	CHECK(sceneryFiles(folder.path) == before);
	// no entry is left of it, and what waited for a version still waits
	CHECK(scenery_journal::Entries(scenario).size() == 1);
	CHECK(scenery_journal::Waiting(scenario) == std::vector<std::string>{"test.scn", "inc/a.inc"});
}

TEST_CASE("scenery journal: going back stopped at a file puts those brought back so far as they were, a file made by it removed")
{
	ScratchFolder folder;
	auto const scenario{folder.path / "test.scn"};
	write(scenario, "original scn");
	write(folder.path / "inc/b.inc", "b original");
	save(folder.path, {{"test.scn", "scn 1"}, {"inc/a.inc", "a 1"}, {"inc/b.inc", "b 1"}});
	version(folder.path, "1");
	save(folder.path, {{"test.scn", "scn 2"}, {"inc/b.inc", "b 2"}});
	version(folder.path, "2");
	// inc/a.inc is taken away by hand: going back would make it anew
	fs::remove(folder.path / "inc/a.inc");
	auto const before{sceneryFiles(folder.path)};
	// the files come back in the order of their names: inc/a.inc, inc/b.inc, then test.scn, which fails
	blockWrite(scenario);

	std::string error;
	CHECK_FALSE(scenery_journal::Restore(scenario, folder.path, 1, error));
	CHECK(error.find("test.scn") != std::string::npos);
	unblockWrite(scenario);
	CHECK(sceneryFiles(folder.path) == before);
	CHECK_FALSE(fs::exists(folder.path / "inc/a.inc"));
	// the state before is kept as an entry, so the step can be made again once the file can be written
	REQUIRE(scenery_journal::Restore(scenario, folder.path, 1, error));
	CHECK(read(scenario) == "scn 1");
	CHECK(read(folder.path / "inc/a.inc") == "a 1");
	CHECK(read(folder.path / "inc/b.inc") == "b 1");
}

TEST_CASE("scenery journal: going back with nothing kept to bring back makes no entry and leaves the files waiting")
{
	ScratchFolder folder;
	auto const scenario{folder.path / "test.scn"};
	write(scenario, "original scn");
	save(folder.path, {{"test.scn", "scn 1"}});
	version(folder.path, "1");
	// the copies of the version lost (a journal damaged by hand)
	fs::remove_all(folder.path / "test.scn.history" / "0001" / "after");
	// a file made after the version: it waits, with no content from before
	save(folder.path, {{"inc/new.inc", "new"}});
	auto const before{sceneryFiles(folder.path)};

	std::string error;
	CHECK_FALSE(scenery_journal::Restore(scenario, folder.path, 1, error));
	CHECK_FALSE(error.empty());
	CHECK(sceneryFiles(folder.path) == before);
	CHECK(scenery_journal::Entries(scenario).size() == 1);
	CHECK(scenery_journal::Waiting(scenario) == std::vector<std::string>{"inc/new.inc"});
}

TEST_CASE("scenery journal: a file named on the disk in another case than in the scenery is the one kept and brought back")
{
	ScratchFolder folder;
	auto const scenario{folder.path / "test.scn"};
	fs::create_directories(folder.path / "Data");
	write(scenario, "scn");
	// the parser gives the name in lowercase, the file on the disk keeps its own case
	write(folder.path / "Data/A.inc", "node -1 0 t1 track normal 1 endtrack\n");
	scenery_journal::NoteSaved(scenario, std::vector<scenery_journal::SavedFile>{{"data/a.inc", std::string{"a original"}}});
	auto const reported{FilesInAnotherCase()};
	version(folder.path, "1");
	write(folder.path / "Data/A.inc", "node -1 0 t1 track normal 1 endtrack\nnode -1 0 t2 track normal 1 endtrack\n");
	scenery_journal::NoteSaved(scenario, std::vector<scenery_journal::SavedFile>{{"data/a.inc", std::string{"node -1 0 t1 track normal 1 endtrack\n"}}});
	// read from the file on the disk: one track more than the version has
	CHECK(countOf(scenery_journal::ChangesSinceVersion(scenario, folder.path), "tracks").added == 1);
	version(folder.path, "2");

	std::string error;
	REQUIRE(scenery_journal::Restore(scenario, folder.path, 1, error));
	CHECK(read(folder.path / "Data/A.inc") == "node -1 0 t1 track normal 1 endtrack\n");
	// written over the file there, not as a second one in lowercase beside it
	std::vector<std::string> names;
	for (auto const &item : fs::directory_iterator{folder.path})
		names.emplace_back(item.path().filename().string());
	CHECK(std::ranges::count_if(names, [](std::string const &name) { return name == "Data" || name == "data"; }) == 1);
	CHECK(std::ranges::distance(fs::directory_iterator{folder.path / "Data"}, fs::directory_iterator{}) == 1);
	// the journal isn't the loading of the data: what it finds in another case isn't reported as such
	CHECK(FilesInAnotherCase() == reported);
}

TEST_CASE("scenery journal: a description which can't be read is told apart from none")
{
	ScratchFolder folder;
	auto const scenario{folder.path / "test.scn"};
	CHECK(scenery_journal::ReadNotes(scenario) == std::string{});
	fs::create_directories(scenery_journal::NotesFile(scenario));
	CHECK_FALSE(scenery_journal::ReadNotes(scenario).has_value());
}

TEST_CASE("scenery journal: the files a save writes by itself are found by their content before and after it")
{
	ScratchFolder folder;
	write(folder.path / "a.ctn", "a original");
	write(folder.path / "c.scm", "c original");
	auto const before{scenery_journal::Take(folder.path, std::vector<std::string>{"a.ctn", "inc/b.scm", "c.scm", "d.scm"})};
	write(folder.path / "a.ctn", "a changed");
	write(folder.path / "inc/b.scm", "b made");
	// c.scm written with the same content, d.scm not made at all
	write(folder.path / "c.scm", "c original");

	auto const written{scenery_journal::Written(folder.path, before)};
	REQUIRE(written.size() == 2);
	CHECK(written[0].name == "a.ctn");
	CHECK(written[0].before == std::optional<std::string>{"a original"});
	CHECK(written[1].name == "inc/b.scm");
	CHECK_FALSE(written[1].before.has_value());

	// what they are goes to the journal as the files of a plain save do
	scenery_journal::NoteSaved(folder.path / "test.scn", written);
	CHECK(scenery_journal::Waiting(folder.path / "test.scn") == std::vector<std::string>{"a.ctn", "inc/b.scm"});
}

#ifdef _WIN32
TEST_CASE("scenery journal: the list of the files waiting for a version, held a moment by another program, still gets the names of a save")
{
	test::until_let_go_in_time([] {
		ScratchFolder folder;
		save(folder.path, {{"a.scm", "a"}});
		auto const list{scenery_journal::HistoryFolder(folder.path / "test.scn") / "waiting.txt"};
		// read by another program as a virus scanner does, which lets others read and write it but not replace it
		auto const held{CreateFileW(list.c_str(), GENERIC_READ, FILE_SHARE_READ | FILE_SHARE_WRITE, nullptr, OPEN_EXISTING, FILE_ATTRIBUTE_NORMAL, nullptr)};
		REQUIRE(held != INVALID_HANDLE_VALUE);
		test::let_go_later release{[held] { CloseHandle(held); }};
		save(folder.path, {{"b.scm", "b"}});
		if (false == release.in_time())
			return false;
		CHECK(scenery_journal::Waiting(folder.path / "test.scn") == std::vector<std::string>{"a.scm", "b.scm"});
		return true;
	});
}

TEST_CASE("scenery journal: the list of the files waiting for a version, held a moment so that it can't be read, keeps the names it has")
{
	test::until_let_go_in_time([] {
		ScratchFolder folder;
		save(folder.path, {{"a.scm", "a"}});
		auto const list{scenery_journal::HistoryFolder(folder.path / "test.scn") / "waiting.txt"};
		auto const held{CreateFileW(list.c_str(), GENERIC_READ, 0, nullptr, OPEN_EXISTING, FILE_ATTRIBUTE_NORMAL, nullptr)};
		REQUIRE(held != INVALID_HANDLE_VALUE);
		test::let_go_later release{[held] { CloseHandle(held); }};
		save(folder.path, {{"b.scm", "b"}});
		if (false == release.in_time())
			return false;
		CHECK(scenery_journal::Waiting(folder.path / "test.scn") == std::vector<std::string>{"a.scm", "b.scm"});
		return true;
	});
}
#endif

TEST_CASE("scenery journal: a list of the files waiting for a version which can't be read is neither written anew nor taken as empty")
{
	ScratchFolder folder;
	save(folder.path, {{"a.scm", "a"}});
	// a folder in the place of the list: there, but not a file which could be read
	auto const list{scenery_journal::HistoryFolder(folder.path / "test.scn") / "waiting.txt"};
	fs::remove(list);
	fs::create_directories(list);
	write(list / "held", "held");
	save(folder.path, {{"b.scm", "b"}});
	CHECK(fs::is_directory(list));
	std::string error;
	CHECK(scenery_journal::Record(folder.path / "test.scn", folder.path, "v", {}, error) == 0);
	CHECK_FALSE(error.empty());
	CHECK(fs::is_directory(list));
	CHECK(scenery_journal::Entries(folder.path / "test.scn").empty());
}
