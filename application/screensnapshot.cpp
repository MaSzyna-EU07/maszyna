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

#include "model/Model3d.h"
#include "rendering/renderer.h"
#include "scripting/PyInt.h"
#include "scripting/scriptscreens.h"
#include "simulation/simulation.h"
#include "utilities/Logs.h"
#include "vehicle/Train.h"
#include "stb/stb_image_write.h"

#include <nlohmann/json.hpp>

#include <cstring>
#include <algorithm>
#include <format>
#include <mutex>
#include <stdexcept>
#include <utility>

namespace
{

// sharp enough for the small print of a screen, at a tenth of the raw size
int constexpr quality{85};

// the python screens come bottom row first, 4 bytes a pixel
bool copyPython(python_rt &target, std::uint64_t &serial, screen_islands::Image &image)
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

// the triangles of the meshes of the model which show the material
std::vector<screen_islands::Triangle> trianglesOf(TModel3d const &model, material_handle const material)
{
	std::vector<screen_islands::Triangle> triangles;
	std::vector<TSubModel const *> pending{model.Root};
	while (false == pending.empty())
	{
		auto const *submodel{pending.back()};
		pending.pop_back();
		if (submodel == nullptr)
			continue;
		pending.push_back(submodel->Next);
		pending.push_back(submodel->Child);
		auto const handle{submodel->m_geometry.handle};
		if (submodel->GetMaterial() != material || (handle.bank == 0 && handle.chunk == 0))
			continue;
		auto const &vertices{GfxRenderer->Vertices(handle)};
		auto const &indices{GfxRenderer->Indices(handle)};
		auto const count{indices.empty() ? vertices.size() : indices.size()};
		for (std::size_t corner = 0; corner + 2 < count; corner += 3)
		{
			screen_islands::Triangle triangle;
			for (std::size_t i = 0; i < 3; ++i)
				triangle[i] = vertices[indices.empty() ? corner + i : indices[corner + i]].texture;
			triangles.push_back(triangle);
		}
	}
	return triangles;
}

// the monitors of one screen; the whole image when its meshes don't tell them apart
void addMonitors(std::vector<screen_snapshot::Monitor> &monitors, TTrain::SharedScreen const &screen)
{
	auto parts{screen.material > 0 ? screen_islands::Find(trianglesOf(*screen.model, screen.material)) : std::vector<screen_islands::Part>{}};
	if (parts.empty())
		parts.emplace_back();
	for (std::size_t i = 0; i < parts.size(); ++i)
		monitors.emplace_back(parts.size() > 1 ? std::format("{} {}", screen.name, i + 1) : screen.name, screen.python, screen.script, screen.touches, parts[i]);
}

std::string jpegOf(screen_islands::Image const &image)
{
	std::string result;
	auto const append = [](void *context, void *data, int size) { static_cast<std::string *>(context)->append(static_cast<char const *>(data), static_cast<std::size_t>(size)); };
	// the fourth byte of a pixel is left out by the format, whatever the script put there
	stbi_write_jpg_to_func(append, &result, image.width, image.height, 4, image.pixels.data(), quality);
	return result;
}

} // namespace

namespace screen_snapshot
{

std::vector<Monitor> const &Monitors::Current()
{
	auto const *train{simulation::Train};
	auto const screens{train != nullptr ? train->SharedScreens() : std::vector<TTrain::SharedScreen>{}};
	// compared by what they own, not by address: a new list may get the place of one gone
	auto const same = [](std::weak_ptr<std::vector<glm::vec2>> const &one, TTrain::SharedScreen const &other) { return false == one.owner_before(other.touches) && false == other.touches.owner_before(one); };
	if (false == std::ranges::equal(seen, screens, same))
	{
		++generation;
		seen.clear();
		for (auto const &screen : screens)
			seen.emplace_back(screen.touches);
		monitors.clear();
		for (auto const &screen : screens)
			addMonitors(monitors, screen);
		for (auto const &monitor : monitors)
			WriteLog(std::format("phone screens: \"{}\" at {:.3f} {:.3f} {:.3f} {:.3f}", monitor.name, monitor.part.left, monitor.part.top, monitor.part.right, monitor.part.bottom));
	}
	return monitors;
}

std::string List(std::vector<Monitor> const &monitors)
{
	auto names{nlohmann::json::array()};
	for (auto const &monitor : monitors)
		names.push_back(monitor.name);
	return names.dump(-1, ' ', false, nlohmann::json::error_handler_t::replace);
}

std::function<std::string()> Take(Monitor const &monitor, std::uint64_t &serial)
{
	if (auto const python{monitor.python.lock()})
	{
		screen_islands::Image image;
		if (false == copyPython(*python, serial, image))
			return {};
		return [whole = std::move(image), part = monitor.part] { return jpegOf(screen_islands::Crop(whole, part)); };
	}
	script_screens::post_image image;
	std::vector<script_screens::post_step> steps;
	if (auto const script{monitor.script.lock()}; script == nullptr || false == script_screens::CopyImage(*script, serial, image, steps))
		return {};
	return [drawn = std::move(image), post = std::move(steps), part = monitor.part] {
		auto done{drawn};
		if (false == script_screens::apply_post(done, post))
			throw std::runtime_error{"the post-processing of the image of a screen failed"};
		return jpegOf(screen_islands::Crop({done.width, done.height, std::move(done.pixels)}, part));
	};
}

void Touch(Monitor const &monitor, float const x, float const y)
{
	if (auto const touches{monitor.touches.lock()})
		touches->push_back(screen_islands::Place(monitor.part, x, y));
}

} // namespace screen_snapshot
