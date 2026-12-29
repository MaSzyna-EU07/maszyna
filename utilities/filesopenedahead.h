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
#include <string>
#include <string_view>
#include <vector>

// the files the last load of a scenario opened, opened again by threads of their own as the next load of it begins (file.openahead).
// the first opening of a file since the system last saw it costs several milliseconds, most likely its scan on access, and later
// openings a tenth of a millisecond; the scans of several files run at once, so the threads take that cost off the loading thread.
// they only open the files and read nothing. the list is kept in the user's cache folder, one per scenario, and is written anew
// at the end of each load which ended whole
namespace files_opened_ahead {

// the file of the list of the scenario in the user's cache folder, named by ListName(); none without a cache folder
std::filesystem::path ListFile(std::string_view Scenario);
// the threads begin to open the files of the list as the program starts, before the load of the scenario given to it begins
void OpenAhead(std::filesystem::path const &List);
// a load begins with the list of its scenario: the threads open the files of the list, those started by OpenAhead() with this list go
// on, and the files the load opens are noted. a load which was going on ends without its list being written
void Begin(std::filesystem::path const &List);
// a file the load opened, by the name it was opened with
void Opened(std::string_view Name);
// the load ended whole: its files replace the list of the scenario, and the log says how many the threads opened first
void End();
// the load was broken off: the threads stop, and the list of the scenario stays as it was
void Stop();

// the name of the file of the list of the scenario in the cache folder: a name any system takes, in lower case, the same for the same
// scenario whatever the case it is named in
std::string ListName(std::string_view Scenario);
// the names of the list in the file, none for a file which isn't one whole and right
std::optional<std::vector<std::string>> ReadList(std::filesystem::path const &File);
// writes the list whole or not at all (through a temporary file); whether it was written
bool WriteList(std::filesystem::path const &File, std::vector<std::string> const &Names);
// the name of a file as it goes into a list (the separators turned to '/', no leading "./"), none for one which may not go there:
// one which isn't inside the folder of the game (absolute, a share, a device, steps up) or is too long
std::optional<std::string> ListedName(std::string_view Name);

// the numbers of the last load, for the log and the tests
struct counts {
	std::size_t listed{0}; // names on the list the load began with
	std::size_t ahead{0}; // listed files the threads had opened when the load came to them
	std::size_t during{0}; // listed files a thread was opening when the load came to them
	std::size_t first{0}; // listed files the load came to before any thread, which the threads then passed over
	std::size_t unlisted{0}; // files the load opened which weren't on the list
};
counts Counts();

} // namespace files_opened_ahead
