/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <filesystem>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <vector>

// what the editor keeps beside a scenery for the one who makes it: a working description, and the journal of the saves with a
// copy of the files each save wrote, to go back to. none of it is read by the simulator or the starter, and the scenery files
// stay as they are: it all lives in "<scenery>.notes.txt" and the folder "<scenery>.history" next to the scenario file.
//
// the folder holds one numbered folder for each save: entry.txt (the time, the summary, the note and the files), after/ with
// the files as the save left them, and before/ with the content a file had before the first save the journal saw of it. a file
// the save made has nothing in before/
namespace scenery_journal
{

struct entry
{
	int number{0};
	std::string time; // local, "2026-12-16 01:23:45"
	std::string summary; // what the editor counted, one line
	std::string note; // what the author wrote, may be several lines
	std::vector<std::string> files; // relative to the scenery folder
};

// a file a save wrote: its name relative to the scenery folder, and its text before the save if it had one
struct saved_file
{
	std::string name;
	std::optional<std::string> before;
};

std::filesystem::path notes_file(std::filesystem::path const &Scenario);
std::filesystem::path history_folder(std::filesystem::path const &Scenario);

std::string read_notes(std::filesystem::path const &Scenario);
// an empty description removes the file
bool write_notes(std::filesystem::path const &Scenario, std::string_view Notes);

// a new entry for a save that wrote Files, read from Folder (the scenery folder). returns its number, 0 if it couldn't be made
int record(std::filesystem::path const &Scenario, std::filesystem::path const &Folder, std::string_view Summary, std::span<saved_file const> Files, std::string &Error);
// the entries, the newest first
std::vector<entry> entries(std::filesystem::path const &Scenario);
bool set_note(std::filesystem::path const &Scenario, int Number, std::string_view Note);

// the files of Folder brought back to how entry Number left them. the state before it and the state after it become two new
// entries, so the step can be taken back the same way. a file made after that entry is left where it is: the files brought back
// don't include it
bool restore(std::filesystem::path const &Scenario, std::filesystem::path const &Folder, int Number, std::string &Error);

// what goes when the scenery is deleted: the scenario file, its backups made by the saves, the description and the journal.
// the files it includes aren't on the list, other sceneries may use them
std::vector<std::filesystem::path> owned_files(std::filesystem::path const &Scenario);

// a name relative to the scenery folder that stays inside it: no root, no "..", not empty
bool safe_name(std::string_view Name);

} // namespace scenery_journal
