/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <cstddef>
#include <filesystem>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <vector>

// what the editor keeps beside a scenery for the one who makes it: a working description, and the journal of its versions, a
// changelog with a copy of the files each version left, to go back to. none of it is read by the simulator or the starter, and
// the scenery files stay as they are: it all lives in "<scenery>.notes.txt" and the folder "<scenery>.history" next to the
// scenario file.
//
// a plain save makes no entry. it puts the files it wrote on the list of those waiting for the next version (waiting.txt), and
// the first time a file is saved before any version has it, its content from before goes to base/. a version is a numbered
// folder: entry.txt (the time stamp, the text and the files), after/ with the files as the version left them, and before/ with
// the content a file had before the journal first saw it changed (taken from base/). a file the editor made has nothing there.
// the entries are never changed nor removed
namespace scenery_journal
{

struct entry
{
	int number{0};
	std::string time; // local, "2026-12-16 01:23:45", given when the entry is made
	std::string text; // what changed, as the author confirmed it, may be several lines
	std::vector<std::string> files; // relative to the scenery folder
};

// a file a save wrote: its name relative to the scenery folder, and its text before the save if it had one
struct saved_file
{
	std::string name;
	std::optional<std::string> before;
};

// how many definitions of a kind a version adds, removes and changes. kind is a msgid of the translations ("tracks"...)
struct change_count
{
	std::string kind;
	std::size_t added{0};
	std::size_t removed{0};
	std::size_t changed{0};
};

std::filesystem::path notes_file(std::filesystem::path const &Scenario);
std::filesystem::path history_folder(std::filesystem::path const &Scenario);

// empty without a description; nothing if there is one which couldn't be read
std::optional<std::string> read_notes(std::filesystem::path const &Scenario);
// an empty description removes the file
bool write_notes(std::filesystem::path const &Scenario, std::string_view Notes);

// a plain save wrote Files: they wait for the next version, and the content one had before is kept if no version has it yet
void note_saved(std::filesystem::path const &Scenario, std::span<saved_file const> Files);
// the files written since the last version, in the order they were first saved
std::vector<std::string> waiting(std::filesystem::path const &Scenario);

// a new version with Text, of the files waiting and of Also, read from Folder (the scenery folder). returns its number, 0 if it
// couldn't be made (with Error) or there was no file to keep
int record(std::filesystem::path const &Scenario, std::filesystem::path const &Folder, std::string_view Text, std::span<std::string const> Also, std::string &Error);
// the entries, the newest first
std::vector<entry> entries(std::filesystem::path const &Scenario);

// the files of Folder brought back to how version Number left them. the state before it and the state after it become two new
// entries, so the step can be taken back the same way. a file made after that version is left where it is: the files brought
// back don't include it
bool restore(std::filesystem::path const &Scenario, std::filesystem::path const &Folder, int Number, std::string &Error);

// the definitions of two texts of a scenery file compared: nodes by their type and name, events, includes and trainsets. a node
// without a name is known only by its whole definition, so one moved counts as removed and added
std::vector<change_count> compare(std::string_view Old, std::string_view New);
// the files waiting, as they are on the disk, against the last version (or, for a file no version has, its content from before)
std::vector<change_count> changes_since_version(std::filesystem::path const &Scenario, std::filesystem::path const &Folder);
// the counts as lines of a changelog, in the language of the translations: "tracks: +12, -2, changed 5"
std::string describe(std::span<change_count const> Counts);

// what goes when the scenery is deleted: the scenario file, its backups made by the saves, the description and the journal.
// the files it includes aren't on the list, other sceneries may use them
std::vector<std::filesystem::path> owned_files(std::filesystem::path const &Scenario);

// a name relative to the scenery folder that stays inside it: no root, no "..", not empty
bool safe_name(std::string_view Name);

} // namespace scenery_journal
