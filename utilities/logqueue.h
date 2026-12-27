/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <chrono>
#include <condition_variable>
#include <cstddef>
#include <deque>
#include <functional>
#include <mutex>
#include <string>
#include <utility>

// the lines logged by any thread, kept until the log service takes them to write them out. kept apart from the log
// service so the unit tests can check it
class log_queue {
  public:
	// the lines of the log (each with whether it is an error, which the console shows so), and the lines of the list
	// of errors, in the order they were logged
	struct lines {
		// std::deque moves without noexcept: say it here, so the lines taken move rather than copy
		lines() = default;
		lines(lines const &) = default;
		lines &operator=(lines const &) = default;
		lines(lines &&) noexcept = default;
		lines &operator=(lines &&) noexcept = default;
		~lines() = default;
		std::deque<std::pair<std::string, bool>> log;
		std::deque<std::string> errors;
	};
	// told of a line of the log as it is logged, in the order of the lines (the crash report keeps the last ones)
	using note_function = std::function<void(char const *Text, std::size_t Length)>;

	void push_log(std::string Line, bool IsError, note_function const &Note = nullptr);
	void push_error(std::string Line);
	// all the lines logged since the last take; the queue is left empty
	lines take();
	// waits for Timeout, or less when stop() is called meanwhile; once stopped, returns at once
	void wait_for(std::chrono::milliseconds Timeout);
	void stop();
	bool stopped() const;

  private:
	mutable std::mutex m_mutex;
	std::condition_variable m_stop;
	lines m_lines;
	bool m_stopped{false};
};
