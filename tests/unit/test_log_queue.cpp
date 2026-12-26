#include "stdafx.h"
#include "doctest.h"

#include "utilities/logqueue.h"

#include <atomic>
#include <chrono>
#include <cstdio>
#include <format>
#include <string>
#include <thread>
#include <vector>

// the queue of the lines every thread logs, which the log service takes and writes out. every thread logs into it at
// once with the log service taking from it: every line must come out once, those of each thread in the order logged

namespace {

std::size_t &noted_lines()
{
	static std::size_t count{0};
	return count;
}
void count_noted(char const *, std::size_t) { ++noted_lines(); } // called under the lock of the queue

// "<thread> <number>"
std::pair<int, int> line_origin(std::string const &Line)
{
	int thread{-1};
	int number{-1};
	std::sscanf(Line.c_str(), "%d %d", &thread, &number);
	return {thread, number};
}

} // namespace

TEST_CASE("log queue: the lines are taken in the order logged, and the queue is left empty")
{
	log_queue queue;
	queue.push_log("first", false);
	queue.push_error("an error");
	queue.push_log("second", true);

	auto const taken{queue.take()};
	REQUIRE(taken.log.size() == 2);
	CHECK(taken.log[0].first == "first");
	CHECK(taken.log[0].second == false);
	CHECK(taken.log[1].first == "second");
	CHECK(taken.log[1].second == true);
	REQUIRE(taken.errors.size() == 1);
	CHECK(taken.errors[0] == "an error");

	auto const again{queue.take()};
	CHECK(again.log.empty());
	CHECK(again.errors.empty());
}

TEST_CASE("log queue: the lines logged by many threads at once all come out, those of each thread in order")
{
	constexpr int threads{8};
	constexpr int lines_per_thread{20000};
	log_queue queue;
	noted_lines() = 0;

	// what the log service took; checked once every thread has ended, as a failed REQUIRE in a thread would end the run
	std::vector<log_queue::lines> taken;
	auto const keep{[&taken](log_queue::lines &&Taken) { taken.push_back(std::move(Taken)); }};

	// the log service: takes what there is, as the threads log; after the stop, what is left
	std::thread service([&queue, &keep] { // NOSONAR(cpp:S6168): no std::jthread in the libc++ of the macOS build
		for (bool last{false}; false == last;)
		{
			last = queue.stopped();
			keep(queue.take());
			if (false == last)
				queue.wait_for(std::chrono::milliseconds{1});
		}
	});

	std::atomic<bool> go{false};
	std::vector<std::jthread> loggers;
	for (int thread = 0; thread < threads; ++thread)
		loggers.emplace_back([&go, &queue, thread] {
			while (false == go)
				std::this_thread::yield();
			for (int number = 0; number < lines_per_thread; ++number)
			{
				auto const line{std::format("{} {}", thread, number)};
				queue.push_log(line, number % 3 == 0, count_noted);
				if (number % 5 == 0)
					queue.push_error(line);
			}
		});
	go = true;
	for (auto &logger : loggers)
		logger.join();
	queue.stop();
	service.join();

	std::vector<std::vector<int>> log_seen(threads);
	std::vector<std::vector<int>> errors_seen(threads);
	for (auto const &pass : taken)
	{
		for (auto const &[line, is_error] : pass.log)
		{
			auto const [thread, number]{line_origin(line)};
			REQUIRE(thread >= 0);
			REQUIRE(thread < threads);
			CHECK(is_error == (number % 3 == 0));
			log_seen[thread].push_back(number);
		}
		for (auto const &line : pass.errors)
		{
			auto const [thread, number]{line_origin(line)};
			REQUIRE(thread >= 0);
			REQUIRE(thread < threads);
			errors_seen[thread].push_back(number);
		}
	}
	CHECK(noted_lines() == std::size_t{threads} * lines_per_thread);
	for (int thread = 0; thread < threads; ++thread)
	{
		CAPTURE(thread);
		REQUIRE(log_seen[thread].size() == std::size_t{lines_per_thread});
		for (int number = 0; number < lines_per_thread; ++number)
			if (log_seen[thread][number] != number)
				FAIL_CHECK("line " << log_seen[thread][number] << " where " << number << " was due");
		REQUIRE(errors_seen[thread].size() == std::size_t{(lines_per_thread + 4) / 5});
		for (std::size_t index = 0; index < errors_seen[thread].size(); ++index)
			if (errors_seen[thread][index] != static_cast<int>(index * 5))
				FAIL_CHECK("error " << errors_seen[thread][index] << " where " << index * 5 << " was due");
	}
}

TEST_CASE("log queue: the stop ends the wait of the log service at once, rather than after its pause")
{
	log_queue queue;
	auto const start{std::chrono::steady_clock::now()};
	std::thread service([&queue] { queue.wait_for(std::chrono::seconds{30}); }); // NOSONAR(cpp:S6168): as above
	std::this_thread::sleep_for(std::chrono::milliseconds{20});
	queue.stop();
	service.join();
	CHECK(std::chrono::steady_clock::now() - start < std::chrono::seconds{10});

	// and every wait after the stop returns at once too
	auto const after{std::chrono::steady_clock::now()};
	queue.wait_for(std::chrono::seconds{30});
	CHECK(std::chrono::steady_clock::now() - after < std::chrono::seconds{10});
	CHECK(queue.stopped());
}
