#pragma once

#ifdef _WIN32

#include "doctest.h"

#include <chrono>
#include <functional>
#include <semaphore>
#include <thread>
#include <utility>

namespace test {

// a file the test holds let go 200 ms on, from a thread of its own, as another program lets it go. the game waits about a second for
// such a file, and its last try comes after the whole of that second: a file let go before is always got. on a busy machine the thread
// may come later than that, which tells nothing of the game
class let_go_later {
  public:
	explicit let_go_later(std::function<void()> Release)
	    : m_thread{[this, release = std::move(Release)] {
		      // a moment of work, not to wait behind everything else the machine does
		      SetThreadPriority(GetCurrentThread(), THREAD_PRIORITY_TIME_CRITICAL);
		      m_ready.release();
		      m_started.acquire();
		      std::this_thread::sleep_until(m_start + std::chrono::milliseconds{200});
		      release();
		      m_took = std::chrono::steady_clock::now() - m_start;
	      }} {
		// the time counts from when the thread runs, a busy machine is slow to start it
		m_ready.acquire();
		m_start = std::chrono::steady_clock::now();
		m_started.release();
	}
	// waits for the file to be let go. returns: whether that was in the time the game waits
	bool in_time() {
		m_thread.join();
		return m_took < std::chrono::milliseconds{900};
	}

  private:
	std::binary_semaphore m_ready{0};
	std::binary_semaphore m_started{0};
	std::chrono::steady_clock::time_point m_start{};
	std::chrono::steady_clock::duration m_took{};
	std::jthread m_thread; // the last: it uses the others
};

// Once holds a file, lets it go with let_go_later and checks what the game made of it, or returns false when it was let go too late to
// tell: then it's done once more, from the start
inline void until_let_go_in_time(std::function<bool()> const &Once) {
	auto told{false};
	for (auto attempt{0}; attempt < 20 && !told; ++attempt)
		told = Once();
	CHECK_MESSAGE(told, "a thread of the test let the file go too late each time, the machine is too busy");
}

} // namespace test

#endif
