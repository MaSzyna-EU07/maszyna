/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "vehicle/blackboxfile.h"

#include <condition_variable>
#include <fstream>
#include <mutex>
#include <ostream>
#include <stop_token>
#include <streambuf>
#include <thread>

namespace blackbox {

namespace {

// the bytes put in the stream, kept in a string
class memory_buffer : public std::streambuf {
public:
	std::string bytes;

protected:
	int_type overflow(int_type const Character) override {
		if (false == traits_type::eq_int_type(Character, traits_type::eof()))
			bytes.push_back(traits_type::to_char_type(Character));
		return traits_type::not_eof(Character);
	}
	std::streamsize xsputn(char const *Data, std::streamsize const Count) override {
		bytes.append(Data, static_cast<std::size_t>(Count));
		return Count;
	}
};

} // namespace

struct file_output::state {
	memory_buffer buffer;
	std::ostream stream{&buffer};
	std::ofstream file;
	std::mutex mutex;
	// woken by a hand-over, and by the request to stop
	std::condition_variable wake;
	std::string pending; // handed over, not taken by the thread yet
	std::string writing; // taken by the thread: kept between the parts, so its memory is used again
	// the last member, so it is destroyed first: its destructor asks the thread to stop and joins it while what the
	// thread uses is still there
	std::jthread thread;

	void run(std::stop_token const &Stop) {
		// the request to stop wakes the thread. notified under the mutex, so it can't fall between the check of the
		// predicate and the wait
		std::stop_callback const wakeup{Stop, [this] {
			std::scoped_lock lock{mutex};
			wake.notify_all();
		}};
		for (;;) {
			{
				std::unique_lock lock{mutex};
				wake.wait(lock, [this, &Stop] { return (false == pending.empty()) || Stop.stop_requested(); });
				if (pending.empty())
					return; // asked to stop, and all of it written
				writing.swap(pending);
			}
			file.write(writing.data(), static_cast<std::streamsize>(writing.size()));
			file.flush();
			writing.clear();
		}
	}
};

file_output::file_output() : m_state{std::make_unique<state>()} {}

file_output::~file_output() {
	// close() locks the mutex and joins the thread, and either may throw std::system_error, which mustn't leave a
	// destructor. a thread still running then is stopped and joined by the destructor of its std::jthread
	try {
		close();
	}
	catch (...) {
		// the recording is being dropped anyway: what didn't reach the file stays out of it
		m_state.reset();
	}
}

bool file_output::open(std::string const &Filename) {
	close();
	m_state->file.open(Filename, std::ios::out | std::ios::binary | std::ios::trunc);
	if (false == m_state->file.is_open())
		return false;
	m_state->thread = std::jthread{[state = m_state.get()](std::stop_token const &Stop) { state->run(Stop); }};
	return true;
}

bool file_output::is_open() const {
	return m_state->file.is_open();
}

std::ostream &file_output::stream() {
	return m_state->stream;
}

void file_output::hand_over() {
	auto &bytes{m_state->buffer.bytes};
	if (bytes.empty())
		return;
	if (false == m_state->thread.joinable()) {
		// not open: nowhere for them to go
		bytes.clear();
		return;
	}
	{
		std::scoped_lock lock{m_state->mutex};
		if (m_state->pending.empty())
			m_state->pending.swap(bytes); // and the memory of the empty one goes on collecting
		else
			m_state->pending.append(bytes);
	}
	bytes.clear();
	m_state->wake.notify_one();
}

void file_output::close() {
	hand_over();
	if (m_state->thread.joinable()) {
		m_state->thread.request_stop();
		m_state->thread.join();
	}
	if (m_state->file.is_open())
		m_state->file.close();
}

} // namespace blackbox
