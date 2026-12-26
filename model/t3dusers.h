/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <atomic>
#include <cstddef>
#include <filesystem>
#include <functional>
#include <mutex>
#include <stop_token>
#include <string>
#include <string_view>
#include <thread>
#include <unordered_map>
#include <vector>

#include "utilities/stringhash.h"

namespace t3d_edit
{

// the T3D files which include each file, keyed as FileKey has them: the include written in them -> the files which write it
using Includers = std::unordered_map<std::string, std::vector<std::string>, string_hash, std::equal_to<>>;

// what the reading of the folders counts as it goes, for the window which waits for it
struct ReadCounts
{
	std::atomic<std::size_t> read{0};
	std::atomic<std::size_t> found{0};
};

// the T3D files under the Folders of Root (the folder of the game) and the files they include, the files named from Root as the
// game names them; Stop ends it early with what was read till then
Includers ReadIncluders(std::filesystem::path const &Root, std::vector<std::filesystem::path> const &Folders, std::stop_token const &Stop, ReadCounts &Counts);

// the files of Index which include File (as FileKey has it), directly or through other files, sorted; File itself not among them
std::vector<std::string> UsersOf(Includers const &Index, std::string_view File);
// those of them which include it themselves
std::vector<std::string> DirectUsersOf(Includers const &Index, std::string_view File);

// which T3D files of the game include which, so that a change of a file included by many models says how many it changes. the
// folders are read once, on a thread of their own, as reading every model of the game takes a while
class IncludeIndex
{
  public:
	IncludeIndex() = default;
	IncludeIndex(IncludeIndex const &) = delete;
	IncludeIndex &operator=(IncludeIndex const &) = delete;
	~IncludeIndex() = default;

	// the reading of the Folders of Root started, unless it was already
	void Start(std::filesystem::path Root, std::vector<std::filesystem::path> Folders);
	bool Started() const { return started; }
	// the folders are read through
	bool Ready() const { return ready.load(); }
	std::size_t FilesRead() const { return counts.read.load(); }
	std::size_t FilesFound() const { return counts.found.load(); }
	// UsersOf and DirectUsersOf of the files read; empty till it's Ready
	std::vector<std::string> Users(std::string_view File) const;
	std::vector<std::string> DirectUsers(std::string_view File) const;

  private:
	void read(std::stop_token const &Stop, std::filesystem::path const &Root, std::vector<std::filesystem::path> const &Folders);

	mutable std::mutex lock;
	Includers includers;
	ReadCounts counts;
	std::atomic<bool> ready{false};
	bool started{false};
	std::jthread worker; // the last: it's stopped and joined before what it writes goes
};

} // namespace t3d_edit
