/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include "simulation/simulationsnapshot.h"

#include <chrono>
#include <cstddef>
#include <future>
#include <optional>
#include <string>
#include <thread>

namespace simulation::snapshot {

// how the writing of a file ended
struct written_file {
	std::string file;
	std::string error; // empty if the file is there, whole
	std::size_t entries{0};
	double milliseconds{0.0}; // how long it took
};

// writes snapshots on a thread of its own, one at a time: the text of a large scenery takes long to put together and to write, and the
// game would stand still for it. the state itself is taken by the caller (capture()), as only between two frames it's of one moment.
// the thread has the document to itself. going away, the writer waits for the file to be done
class background_writer {

public:
	background_writer() = default;
	~background_writer();
	background_writer(background_writer const &) = delete;
	background_writer &operator=(background_writer const &) = delete;

	// whether a file is being written, or how it ended wasn't asked for yet (take(), wait())
	bool busy() const { return m_writing.valid(); }
	// has the document written to the file. returns: false, with nothing done, if the writer is busy
	bool start(std::string File, document Document);
	// how the writing ended, once; empty if there's none or it still goes on
	std::optional<written_file> take();
	// the same, after waiting for the end of it
	std::optional<written_file> wait();

private:
	std::future<written_file> m_writing;
	std::jthread m_writer; // declared after the future, so it is joined first
};

// how old a file "<name>.snapshot.tmp" has to be to be one nobody writes any more: writing one takes seconds
inline constexpr std::chrono::minutes leftover_age{10};

// makes the file beside File which it's written to first ("<file>.tmp"), empty, so that no other game run from the same folder takes the
// same File meanwhile; putting it in place or failing to write it gives it up. for the names games share, those of autosave_file()
enum class claim {
	made,
	taken, // another game writes that one now
	failed // the folder can't be written to, which the writing will tell the reason of
};
claim claim_file(std::string const &File);
void give_up_claim(std::string const &File);

// deletes what a game which was cut off while it wrote left in the folder: "<name>.snapshot.tmp". the ones younger than leftover_age stay,
// another game may be writing them. returns: how many were deleted
int remove_leftovers(std::string const &Folder);

} // namespace simulation::snapshot
