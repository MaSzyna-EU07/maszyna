/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <functional>
#include <memory>
#include <mutex>
#include <semaphore>
#include <thread>
#include <vector>

// threads for work split into independent parts (Global.performance_multithreading). each job says how many threads its work is
// worth, up to all the logical cores of the machine; the thread which asks for the work takes part in it too. the threads are
// made when a job asks for more of them than there are. between the jobs a thread looks out for the next one for a while
// (spin_time, or the time the pool was made with), as the jobs of a frame come close after one another, then sleeps on a
// semaphore of its own. a pool whose jobs come far apart is made with no such time: its threads sleep right after each job.
// a job takes the threads which look out for it, and wakes sleeping ones for the seats left: the asking thread wakes two at
// most, and each thread which takes a seat wakes two more, so that no thread wakes them all one after another
class worker_pool
{
  public:
	// Lookout: how long a thread looks out for the next job before it sleeps; zero: it sleeps right after each job
	explicit worker_pool(std::chrono::microseconds const Lookout = spin_time) : m_lookout{Lookout} {}
	worker_pool(worker_pool const &) = delete;
	worker_pool &operator=(worker_pool const &) = delete;
	~worker_pool();

	// threads a job can get, the calling one included: all the logical cores with Global.performance_multithreading, otherwise one
	static std::size_t capacity();
	// threads Work parts are worth, one for each PerThread of them, rounded, one at least: what the work alone asks for, whatever
	// the machine gives (capacity()). a job whose results depend on how it is split must go by this, not by capacity(), which
	// differs from machine to machine and with performance.multithreading; run() takes no more threads than there are anyway
	static constexpr std::size_t worth(std::size_t const Work, std::size_t const PerThread)
	{
		return std::max<std::size_t>(1, (Work + PerThread / 2) / PerThread);
	}
	// calls Work(index) once for each index below Count, on at most Threads threads (the calling one included, at most capacity()),
	// and returns when all the calls are done. the calls follow no order. not reentrant: Work can't call run(). an exception
	// thrown by Work is passed on, once the other calls are done
	void run(std::size_t const Count, std::size_t const Threads, std::function<void(std::size_t)> const &Work);
	// threads made so far, the calling one included
	std::size_t size() const
	{
		return m_threads.size() + 1;
	}
	// how long a thread looks out for the next job before it sleeps, unless the pool was made with another time; also how long the
	// thread which asked for a job looks out for the end of it before it waits
	static constexpr std::chrono::microseconds spin_time{50};

  private:
	struct alignas(64) thread_data
	{
		std::binary_semaphore start{0}; // released to wake the thread from its sleep
		std::atomic<bool> sleeping{false}; // set by the thread before it sleeps, taken by the one which wakes it
		std::jthread thread; // joined by the destructor of the pool
	};

	// the ticket of a job: its number in the upper bits, the seats left for the threads of the pool in the lower ones
	static constexpr unsigned seat_bits{16};
	static constexpr std::uint64_t seat_mask{(std::uint64_t{1} << seat_bits) - 1};

	// makes threads up to the given count
	void grow(std::size_t const Workers);
	// Seen: the number of the last job before the thread was made, which isn't for it
	void worker(thread_data &Data, std::uint64_t Seen);
	// the ticket of the first job after the one numbered Seen: looked out for, then slept for
	std::uint64_t next_job(thread_data &Data, std::uint64_t const Seen) const;
	// wakes up to Count sleeping threads while the job of the ticket has seats left
	void wake(std::uint64_t const Job, std::size_t Count) const;
	// takes the indices left of the current job
	void work(std::function<void(std::size_t)> const &Work, std::size_t const Count);

	std::vector<std::unique_ptr<thread_data>> m_threads;
	std::mutex m_mutex; // of m_exception
	// the current job, set before its ticket is
	std::function<void(std::size_t)> const *m_work{nullptr};
	std::size_t m_count{0};
	alignas(64) std::atomic<std::uint64_t> m_ticket{0};
	alignas(64) std::atomic<std::size_t> m_next{0};
	alignas(64) std::atomic<std::size_t> m_finished{0}; // threads of the pool done with the current job
	std::exception_ptr m_exception;
	std::atomic<bool> m_stop{false};
	std::chrono::microseconds const m_lookout; // how long a thread looks out for the next job before it sleeps
};

// the pool of the application
worker_pool &Workers();
