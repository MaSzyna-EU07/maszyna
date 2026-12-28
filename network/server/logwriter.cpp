/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "network/server/logwriter.h"

#include <condition_variable>
#include <deque>
#include <format>
#include <mutex>
#include <thread>
#include <utility>

namespace network::mp_server
{

struct LogWriter::State
{
	explicit State(Sink newSink) : sink(std::move(newSink)) {}

	// on the thread of the log
	void Run()
	{
		std::unique_lock lock{mutex};
		while (true)
		{
			changed.wait(lock, [this]() { return ended || false == lines.empty(); });
			if (lines.empty())
			{
				return;
			}
			auto const line{std::move(lines.front())};
			lines.pop_front();
			auto const missing{std::exchange(leftOut, 0)};
			writing = true;
			lock.unlock();
			sink(line);
			if (missing > 0)
			{
				sink(std::format("({} lines of the log were left out, they came faster than they could be written)", missing));
			}
			lock.lock();
			writing = false;
			changed.notify_all();
		}
	}

	Sink sink;
	std::mutex mutex;
	std::condition_variable changed;
	std::deque<std::string> lines;
	std::size_t leftOut{0};
	bool writing{false};
	bool ended{false};
};

LogWriter::LogWriter(Sink sink) : state(std::make_shared<State>(std::move(sink)))
{
	// let go of rather than joined: it may be in a write to a console which has stopped, and the program has to end all the same
	std::thread([kept = state]() { kept->Run(); }).detach(); // NOSONAR(cpp:S6168): a std::jthread would wait for that write
}

LogWriter::~LogWriter()
{
	std::scoped_lock const lock{state->mutex};
	state->ended = true;
	state->changed.notify_all();
}

void LogWriter::Write(std::string_view const line)
{
	std::scoped_lock const lock{state->mutex};
	if (state->lines.size() >= linesKept)
	{
		++state->leftOut;
		return;
	}
	state->lines.emplace_back(line);
	state->changed.notify_all();
}

bool LogWriter::Finish(std::chrono::milliseconds const longest)
{
	std::unique_lock lock{state->mutex};
	return state->changed.wait_for(lock, longest, [this]() { return state->lines.empty() && false == state->writing; });
}

} // namespace network::mp_server
