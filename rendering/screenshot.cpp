#include "stdafx.h"
#include "rendering/screenshot.h"
#include "utilities/globalsession.h"
#include "utilities/Logs.h"
#include "utilities/utilities.h"
#include <png.h>

#include <chrono>
#include <filesystem>
#include <format>
#include <system_error>

namespace {
ScreenshotWriters &writers()
{
	static ScreenshotWriters instance;
	return instance;
}
}

void screenshot_manager::screenshot_save_thread( std::unique_ptr<char[]> img, int w, int h )
{
	png_image png;
	memset(&png, 0, sizeof(png_image));
	png.version = PNG_IMAGE_VERSION;
    png.width = w;
    png.height = h;

    png.format = PNG_FORMAT_RGB;
    int stride = -w * 3;

	std::tm const tm_info = local_tm(std::chrono::system_clock::to_time_t(std::chrono::system_clock::now()));
	auto const datetime{std::format("{:04}-{:02}-{:02}_{:02}-{:02}-{:02}", tm_info.tm_year + 1900, tm_info.tm_mon + 1, tm_info.tm_mday, tm_info.tm_hour, tm_info.tm_min, tm_info.tm_sec)};

	// tells apart the screenshots of one second; set on every system (macOS defines no __unix__)
	auto const perf{static_cast<uint64_t>(std::chrono::steady_clock::now().time_since_epoch().count())};

	std::string filename = std::format("{}/{}_{}.png", Global.screenshot_dir, datetime, perf);

	// written under another name and renamed, so whoever waits for the file never reads half of it
	std::filesystem::path const partial{std::format("{}.part", filename)};
	bool saved{png_image_write_to_file(&png, partial.string().c_str(), 0, img.get(), stride, nullptr) == 1};
	if (saved)
	{
		std::error_code renamed;
		std::filesystem::rename(partial, filename, renamed);
		saved = false == static_cast<bool>(renamed);
	}
	if (saved)
		WriteLog("saved " + filename);
	else
	{
		std::error_code ignored;
		std::filesystem::remove(partial, ignored);
		WriteLog("failed to save " + filename);
	}

	writers().End();
}

void screenshot_manager::save(std::unique_ptr<char[]> Image, int Width, int Height)
{
	writers().Begin();
	try
	{
		std::jthread t(screenshot_save_thread, std::move(Image), Width, Height);
		t.detach();
	}
	catch (...)
	{
		// a thread that couldn't be started never ends its writer
		writers().End();
		throw;
	}
}

void screenshot_manager::WaitForWriters()
{
	writers().Wait();
}

