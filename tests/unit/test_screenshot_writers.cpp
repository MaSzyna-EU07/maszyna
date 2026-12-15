#include "stdafx.h"
#include "doctest.h"
#include "rendering/screenshot.h"

#include <atomic>
#include <chrono>
#include <thread>

TEST_CASE("screenshot writers: waiting with none running returns at once") {
	ScreenshotWriters writers;
	writers.Wait();
}

TEST_CASE("screenshot writers: the wait lasts until the writer has finished") {
	ScreenshotWriters writers;
	std::atomic<bool> finished{false};
	writers.Begin();
	std::jthread writer{[&writers, &finished] {
		std::this_thread::sleep_for(std::chrono::milliseconds(100));
		finished = true;
		writers.End();
	}};
	writers.Wait();
	CHECK(finished.load());
}
