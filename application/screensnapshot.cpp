/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "application/screensnapshot.h"

#include "scripting/PyInt.h"
#include "scripting/scriptscreens.h"
#include "simulation/simulation.h"
#include "stb/stb_image_write.h"

#include <nlohmann/json.hpp>

#include <cstring>
#include <mutex>

namespace
{

// sharp enough for the small print of a screen, at a tenth of the raw size
int constexpr quality{85};

// the python screens come bottom row first, 4 bytes a pixel
bool copyPython(python_rt &target, std::uint64_t &serial, ScreenImage &image)
{
	std::scoped_lock lock{target.mutex};
	auto const drawn{static_cast<std::uint64_t>(target.timestamp.time_since_epoch().count())};
	auto const row{static_cast<std::size_t>(target.width) * 4};
	if (drawn == serial || target.width <= 0 || target.height <= 0 || target.image.size() < row * target.height)
		return false;
	serial = drawn;
	image.width = target.width;
	image.height = target.height;
	image.pixels.resize(row * target.height);
	for (auto y{0}; y < target.height; ++y)
		std::memcpy(image.pixels.data() + y * row, target.image.data() + (target.height - 1 - y) * row, row);
	return true;
}

} // namespace

namespace screen_snapshot
{

std::vector<TTrain::shared_screen> Screens()
{
	auto const *train{simulation::Train};
	return train != nullptr ? train->shared_screens() : std::vector<TTrain::shared_screen>{};
}

std::string List(std::vector<TTrain::shared_screen> const &screens)
{
	auto names{nlohmann::json::array()};
	for (auto const &screen : screens)
		names.push_back(screen.name);
	return names.dump(-1, ' ', false, nlohmann::json::error_handler_t::replace);
}

bool Copy(TTrain::shared_screen const &screen, std::uint64_t &serial, ScreenImage &image)
{
	if (screen.python != nullptr)
		return copyPython(*screen.python, serial, image);
	if (screen.script != nullptr)
		return script_screens::copy_image(*screen.script, serial, image.pixels, image.width, image.height);
	return false;
}

std::string Jpeg(ScreenImage const &image)
{
	std::string result;
	auto const append = [](void *context, void *data, int size) { static_cast<std::string *>(context)->append(static_cast<char const *>(data), static_cast<std::size_t>(size)); };
	// the fourth byte of a pixel is left out by the format, whatever the script put there
	stbi_write_jpg_to_func(append, &result, image.width, image.height, 4, image.pixels.data(), quality);
	return result;
}

} // namespace screen_snapshot
