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

#include <cstddef>
#include <future>
#include <optional>
#include <string>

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
};

// deletes what a game which was cut off while it wrote left in the folder: "<name>.snapshot.tmp". those of the last hour stay, another
// game may be writing them. returns: how many were deleted
int remove_leftovers(std::string const &Folder);

} // namespace simulation::snapshot
