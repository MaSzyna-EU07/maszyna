/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <iosfwd>
#include <memory>
#include <string>

namespace blackbox {

// the file of a recording, written on a thread of its own: what the writer puts in the stream is kept in memory, and
// handed to the thread at each hand_over(), so the simulation doesn't wait for the disk. the bytes reach the file in the
// order they were put in the stream, each part handed over flushed to the system before the next is written
class file_output {
public:
	file_output();
	file_output(file_output const &) = delete;
	file_output &operator=(file_output const &) = delete;
	// closed, if it wasn't
	~file_output();

	// the file made, or emptied, and the thread started. false if it couldn't be made
	bool open(std::string const &Filename);
	bool is_open() const;
	// where the records go, also while it isn't open (they are dropped at the next hand_over() then)
	std::ostream &stream();
	// what was put in the stream since the last time goes to the file
	void hand_over();
	// the rest written, the thread ended and the file closed
	void close();

private:
	struct state;
	std::unique_ptr<state> m_state;
};

} // namespace blackbox
