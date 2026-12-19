#pragma once

#include <condition_variable>
#include <memory>
#include <mutex>

// counts the threads still writing a screenshot, so that the closing waits for them
class ScreenshotWriters
{
public:
	void Begin()
	{
		std::scoped_lock const lock{mutex};
		++running;
	}
	void End()
	{
		// notified under the lock, so that no Wait() returns (and lets the process end) before this thread is done with `done`
		std::scoped_lock const lock{mutex};
		--running;
		done.notify_all();
	}
	// blocks until every writer begun has ended
	void Wait()
	{
		std::unique_lock lock{mutex};
		done.wait(lock, [this] { return running == 0; });
	}

private:
	std::mutex mutex;
	std::condition_variable done;
	int running{0};
};

class screenshot_manager
{
    static void screenshot_save_thread(std::unique_ptr<char[]> img, int w, int h);

public:
	// writes an image of the window to a png file in the directory of the screenshots, on a thread of its own. Image: rgb rows,
	// tightly packed, the bottom one first (taken over by the thread)
	static void save(std::unique_ptr<char[]> Image, int Width, int Height);
	// the closing: the screenshots still being encoded are finished before the process ends
	static void WaitForWriters();
};
