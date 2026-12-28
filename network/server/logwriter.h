/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the lines of the log, written on a thread of their own: a console which stops (its text being selected on Windows, a pipe nobody reads)
// holds up only them, not the server

#pragma once

#include <chrono>
#include <cstddef>
#include <functional>
#include <memory>
#include <string>
#include <string_view>

namespace network::mp_server
{

class LogWriter
{
  public:
	// writes one line, may take as long as it likes
	using Sink = std::function<void(std::string const &)>;

	explicit LogWriter(Sink sink);
	// doesn't wait for the lines still there: see Finish()
	~LogWriter();
	LogWriter(LogWriter const &) = delete;
	LogWriter &operator=(LogWriter const &) = delete;

	// from any thread, returns at once. past linesKept those which wait are left out and counted
	void Write(std::string_view line);
	// waits for the lines written so far, at most so long. returns: whether they are out
	bool Finish(std::chrono::milliseconds longest);

	static constexpr std::size_t linesKept{1000};

  private:
	struct State;
	std::shared_ptr<State> state; // the thread's as well, which may outlive this in a write which doesn't end
};

} // namespace network::mp_server
