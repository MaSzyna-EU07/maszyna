/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include "application/loadingscene.h"
#include "rendering/common/loadingcanvas.h"

#include <atomic>
#include <future>
#include <memory>
#include <mutex>
#include <stop_token>
#include <thread>

struct ImFont;

// draws the loading screen in the main window by a thread of its own, with the renderer of the game: it moves on smoothly whatever the
// main thread is busy with, a program being linked or a large file included. all of it is for the main thread
class LoadingThread
{
  public:
	// returns: nothing where the renderer doesn't lend its window, the main thread draws the loading screen then
	static std::unique_ptr<LoadingThread> Start(LoadingScene scene, LoadingPicture background);

	LoadingThread(std::unique_ptr<gfx::loading_canvas> newCanvas, LoadingScene newScene, LoadingPicture newBackground);
	LoadingThread(LoadingThread const &) = delete;
	LoadingThread &operator=(LoadingThread const &) = delete;
	// the renderer has the window back
	~LoadingThread();

	// what to show from now on
	void Show(LoadingStatus const &newStatus);
	// whether the train has left the screen
	bool HasDeparted() const { return departed; }
	// ends the drawing. returns: the scene as it was left
	LoadingScene const &Stop();

  private:
	void run(std::stop_token const &stopped, std::promise<bool> &ready);
	void drawFrames(std::stop_token const &stopped, ImFont *font, std::promise<bool> &ready);
	void drawFrame(ImFont *font, ImVec2 size);

	std::unique_ptr<gfx::loading_canvas> canvas;
	std::mutex mutex; // of the status
	LoadingStatus status;
	std::atomic<bool> departed{false};
	// of the thread, until it ends
	LoadingScene scene;
	LoadingPicture background;
	std::uint64_t backgroundImage{0};
	std::jthread thread;
};
