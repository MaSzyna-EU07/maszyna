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

struct Entry
{
	int number{0};
	std::string time; // local, "2026-12-16 01:23:45", given when the entry is made
	std::string text; // what changed, as the author confirmed it, may be several lines
	std::vector<std::string> files; // relative to the scenery folder
};

// a file a save wrote: its name relative to the scenery folder, and its text before the save if it had one
struct SavedFile
{
	std::string name;
	std::optional<std::string> before;
};

// how many definitions of a kind a version adds, removes and changes. kind is a msgid of the translations ("tracks"...)
struct ChangeCount
{
	std::string kind;
	std::size_t added{0};
	std::size_t removed{0};
	std::size_t changed{0};
};

std::filesystem::path NotesFile(std::filesystem::path const &scenario);
std::filesystem::path HistoryFolder(std::filesystem::path const &scenario);

// empty without a description; nothing if there is one which couldn't be read
std::optional<std::string> ReadNotes(std::filesystem::path const &scenario);
// an empty description removes the file
bool WriteNotes(std::filesystem::path const &scenario, std::string_view notes);

// a plain save wrote Files: they wait for the next version, and the content one had before is kept if no version has it yet
void NoteSaved(std::filesystem::path const &scenario, std::span<SavedFile const> files);
// the files written since the last version, in the order they were first saved
std::vector<std::string> Waiting(std::filesystem::path const &scenario);

// a file of the scenery folder as it was before a save: its content, none if it wasn't there
struct FileState
{
	std::string name;
	std::optional<std::string> content;
};
// the files of Folder a save writes by itself, outside of the layers of the scenery (the catenary files, the controls of the
// turntables and of the noses), taken before it
std::vector<FileState> Take(std::filesystem::path const &folder, std::span<std::string const> names);
// those of Before which the save wrote: there after it, with another content or new, each with its content from before
std::vector<SavedFile> Written(std::filesystem::path const &folder, std::span<FileState const> before);

// a new version with Text, of the files waiting and of Also, read from Folder (the scenery folder). returns its number, 0 if it
// couldn't be made (with Error) or there was no file to keep
int Record(std::filesystem::path const &scenario, std::filesystem::path const &folder, std::string_view text, std::span<std::string const> also, std::string &errorText);
// the entries, the newest first
std::vector<Entry> Entries(std::filesystem::path const &scenario);

// the files of Folder brought back to how version Number left them. the state before it and the state after it become two new
// entries, so the step can be taken back the same way. a file made after that version is left where it is: the files brought
// back don't include it
bool Restore(std::filesystem::path const &scenario, std::filesystem::path const &folder, int number, std::string &errorText);

// the definitions of two texts of a scenery file compared: nodes by their type and name, events, includes and trainsets. a node
// without a name is known only by its whole definition, so one moved counts as removed and added
std::vector<ChangeCount> Compare(std::string_view older, std::string_view newer);
// the files waiting, as they are on the disk, against the last version (or, for a file no version has, its content from before)
std::vector<ChangeCount> ChangesSinceVersion(std::filesystem::path const &scenario, std::filesystem::path const &folder);
// the counts as lines of a changelog, in the language of the translations: "tracks: +12, -2, changed 5"
std::string Describe(std::span<ChangeCount const> counts);

// what goes when the scenery is deleted: the scenario file, its backups made by the saves, the description and the journal.
// the files it includes aren't on the list, other sceneries may use them
std::vector<std::filesystem::path> OwnedFiles(std::filesystem::path const &scenario);

// a name relative to the scenery folder that stays inside it: no root, no "..", not empty
bool SafeName(std::string_view name);

} // namespace scenery_journal
