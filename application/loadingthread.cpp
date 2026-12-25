/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "application/loadingthread.h"
#include "application/uilayer.h"
#include "rendering/renderer.h"
#include "utilities/Logs.h"

#include <algorithm>
#include <chrono>
#include <format>
#include <utility>

namespace
{

using Clock = std::chrono::steady_clock;

// the frames come at the pace of the display; not faster than this where it isn't waited for
constexpr std::chrono::milliseconds shortestFrame{5};
// the first frames take long, the driver makes its programs with them: drawn before the loading goes on
constexpr int firstFrames{4};

} // namespace

LoadingThread::LoadingThread(std::unique_ptr<gfx::loading_canvas> newCanvas, LoadingScene newScene, LoadingPicture newBackground)
    : canvas{std::move(newCanvas)}, scene{std::move(newScene)}, background{std::move(newBackground)}
{
}

LoadingThread::~LoadingThread()
{
	Stop();
}

std::unique_ptr<LoadingThread> LoadingThread::Start(LoadingScene scene, LoadingPicture background)
{
	if (background.rgba.empty())
		return nullptr;
	if (auto canvas{GfxRenderer->Lend_Window()}; canvas != nullptr)
	{
		auto result{std::make_unique<LoadingThread>(std::move(canvas), std::move(scene), std::move(background))};
		std::promise<bool> ready;
		auto isReady{ready.get_future()};
		result->thread = std::jthread{[drawn = result.get(), ready = std::move(ready)](std::stop_token const &stopped) mutable { drawn->run(stopped, ready); }};
		if (isReady.get())
		{
#ifdef _WIN32
			// the main thread, which has the window, may be busy for seconds: the system puts no pale picture of a program not responding
			// over the loading screen
			DisableProcessWindowsGhosting();
#endif
			return result;
		}
	}
	WriteLog("Loading screen: no thread of its own, drawn by the main one");
	return nullptr;
}

void LoadingThread::Show(LoadingStatus const &newStatus)
{
	std::scoped_lock const lock{mutex};
	status = newStatus;
}

LoadingScene const &LoadingThread::Stop()
{
	if (thread.joinable())
	{
		thread.request_stop();
		thread.join();
	}
	return scene;
}

void LoadingThread::run(std::stop_token const &stopped, std::promise<bool> &ready)
{
#ifdef _WIN32
	// a frame of it takes next to nothing, but it's due on time while all the processors work on the loading
	SetThreadPriority(GetCurrentThread(), THREAD_PRIORITY_ABOVE_NORMAL);
#endif
	auto *const gui{ImGui::CreateContext()};
	ImGui::GetIO().IniFilename = nullptr;
	auto *font{ui_layer::AddLoadingFont(*ImGui::GetIO().Fonts, 1.f)};
	if (font == nullptr)
		font = ImGui::GetIO().Fonts->AddFontDefault();
	if (canvas->Begin())
	{
		auto const maker{[this](LoadingPicture const &picture, bool const srgb) { return canvas->MakeImage(picture.rgba.data(), picture.width, picture.height, srgb); }};
		backgroundImage = maker(background, true);
		scene.MakeImages(maker);
		drawFrames(stopped, font, ready);
	}
	else
		ready.set_value(false);
	canvas->End();
	ImGui::DestroyContext(gui);
}

void LoadingThread::drawFrames(std::stop_token const &stopped, ImFont *const font, std::promise<bool> &ready)
{
	auto unready{firstFrames};
	auto last{Clock::now()};
	std::size_t frames{0};
	Clock::duration longest{};
	while (false == stopped.stop_requested())
	{
		auto const now{Clock::now()};
		if (auto const size{canvas->BeginFrame()}; size.x > 0 && size.y > 0)
		{
			ImGui::GetIO().DeltaTime = std::max(0.0001f, std::chrono::duration<float>(now - last).count());
			drawFrame(font, {static_cast<float>(size.x), static_cast<float>(size.y)});
			canvas->EndFrame(ImGui::GetDrawData());
			longest = std::max(longest, frames == 0 ? Clock::duration{} : now - last);
			frames += unready == 0 ? 1 : 0;
		}
		// counted without anything to draw as well: the window may be minimized
		if (unready > 0 && --unready == 0)
			ready.set_value(true);
		last = now;
		std::this_thread::sleep_until(now + shortestFrame);
	}
	WriteLog(std::format("Loading screen: {} frames, the longest {} ms", frames, std::chrono::duration_cast<std::chrono::milliseconds>(longest).count()));
}

void LoadingThread::drawFrame(ImFont *const font, ImVec2 const size)
{
	LoadingStatus shown;
	{
		std::scoped_lock const lock{mutex};
		shown = status;
	}
	ImGui::GetIO().DisplaySize = size;
	ImGui::NewFrame();
	auto &list{*ImGui::GetForegroundDrawList()};
	// the background covers the whole window and keeps its proportions
	auto const scale{std::max(size.x / static_cast<float>(background.width), size.y / static_cast<float>(background.height))};
	ImVec2 const covered{static_cast<float>(background.width) * scale, static_cast<float>(background.height) * scale};
	ImVec2 const corner{(size.x - covered.x) * 0.5f, (size.y - covered.y) * 0.5f};
	list.AddImage(static_cast<ImTextureID>(backgroundImage), corner, {corner.x + covered.x, corner.y + covered.y});
	LoadingScene::OpenWindow(size);
	scene.Draw(list, size, font, shown);
	ImGui::End();
	ImGui::Render();
	departed = scene.HasDeparted();
}
