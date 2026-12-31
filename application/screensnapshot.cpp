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

#include "input/drivermouseinput.h"
#include "model/Model3d.h"
#include "rendering/common/uvtriangles.h"
#include "scripting/PyInt.h"
#include "scripting/scriptscreens.h"
#include "simulation/simulation.h"
#include "utilities/Logs.h"
#include "vehicle/Gauge.h"
#include "vehicle/Train.h"
#include "stb/stb_image_write.h"

#include <glm/gtc/matrix_transform.hpp>
#include <glm/gtc/type_ptr.hpp>

#include <algorithm>
#include <array>
#include <cstring>
#include <format>
#include <mutex>
#include <stdexcept>
#include <unordered_map>
#include <utility>

namespace
{

// thrown in place of an image which couldn't be made
class NotDrawn : public std::runtime_error
{
  public:
	using std::runtime_error::runtime_error;
};

// sharp enough for the small print of a screen, at a tenth of the raw size
int constexpr quality{85};

// the python screens come bottom row first, 4 bytes a pixel. only the part is copied: several monitors may be on one image
bool copyPython(python_rt &target, screen_islands::Part const &part, std::uint64_t &serial, screen_islands::Image &image)
{
	std::scoped_lock lock{target.mutex};
	auto const drawn{static_cast<std::uint64_t>(target.timestamp.time_since_epoch().count())};
	auto const whole{static_cast<std::size_t>(target.width) * 4};
	if (drawn == serial || target.width <= 0 || target.height <= 0 || target.image.size() < whole * target.height)
		return false;
	serial = drawn;
	auto const cut{screen_islands::CutOf(part, target.width, target.height)};
	auto const row{static_cast<std::size_t>(cut.width) * 4};
	image.width = cut.width;
	image.height = cut.height;
	image.pixels.resize(row * cut.height);
	for (auto y{0}; y < cut.height; ++y)
		std::memcpy(image.pixels.data() + y * row, target.image.data() + (target.height - 1 - cut.top - y) * whole + static_cast<std::size_t>(cut.left) * 4, row);
	return true;
}

// the triangles of the meshes of the model which show the material
std::vector<screen_islands::Triangle> trianglesOf(TModel3d const &model, material_handle const material)
{
	std::vector<screen_islands::Triangle> triangles;
	gfx::VisitSubmodels(model.Root, [material, &triangles](TSubModel const *submodel) {
		gfx::ForEachUvTriangle(submodel, material, [&triangles](std::array<glm::vec3, 3> const &, screen_islands::Triangle const &uvs) { triangles.push_back(uvs); });
	});
	return triangles;
}

// the monitors of one screen; the whole image when its meshes don't tell them apart
void addMonitors(std::vector<screen_snapshot::Monitor> &monitors, TTrain::SharedScreen const &screen)
{
	auto parts{screen.material > 0 ? screen_islands::Find(trianglesOf(*screen.model, screen.material)) : std::vector<screen_islands::Part>{}};
	if (parts.empty())
		parts.emplace_back();
	for (std::size_t i = 0; i < parts.size(); ++i)
		monitors.emplace_back(parts.size() > 1 ? std::format("{} {}", screen.name, i + 1) : screen.name, screen.python, screen.script, screen.touches, parts[i], screen.model, screen.material, screen.radio);
}

// a submodel of the cab where it is now
struct PlacedPart
{
	TSubModel const *submodel;
	glm::mat4 frame;
};

using Gauges = std::unordered_map<TSubModel const *, TGauge const *>;

void addGauge(Gauges &gauges, TGauge const &gauge)
{
	for (auto const *submodel : {gauge.SubModel, gauge.SubModelOn})
		if (submodel != nullptr)
			gauges.try_emplace(submodel, &gauge);
	for (auto const &mirror : gauge.mirrors())
		addGauge(gauges, mirror);
}

// what the gauge does to its submodel now (TGauge::UpdateAnimation())
glm::mat4 motionOf(TGauge const &gauge)
{
	auto const shown{gauge.ScaledValue(gauge.GetValue())};
	if (gauge.turns())
		return glm::rotate(glm::mat4{1.f}, glm::radians(360.f * shown), glm::vec3{0.f, 1.f, 0.f});
	return gauge.slides() ? glm::translate(glm::mat4{1.f}, glm::vec3{0.f, 0.f, shown}) : glm::mat4{1.f};
}

// the submodels shown from the given one on, with those under them. the controls take the parts under them along: the keypad on the
// back of a page of a screen comes to the front with the page
void addShown(std::vector<PlacedPart> &parts, TSubModel *submodel, glm::mat4 const &parent, Gauges const &gauges)
{
	for (; submodel != nullptr; submodel = submodel->NextGet())
	{
		if (submodel->iVisible == 0)
			continue;
		auto frame{parent};
		if (auto const *const matrix{submodel->GetMatrix()}; matrix != nullptr)
			frame *= glm::make_mat4(matrix->readArray());
		if (auto const gauge{gauges.find(submodel)}; gauge != gauges.end())
			frame *= motionOf(*gauge->second);
		parts.emplace_back(submodel, frame);
		addShown(parts, submodel->ChildGet(), frame, gauges);
	}
}

// the places of the cab where the material shows the place of its texture, each with the submodel it is on
std::vector<std::pair<TSubModel const *, screen_islands::Spot>> spotsOf(std::vector<PlacedPart> const &parts, material_handle const material, glm::vec2 const &texture)
{
	std::vector<std::pair<TSubModel const *, screen_islands::Spot>> spots;
	for (auto const &[submodel, frame] : parts)
	{
		if (submodel->GetMaterial() != material)
			continue;
		gfx::ForEachTriangle(submodel, [&frame] { return frame; }, [&spots, &texture, submodel](screen_islands::Corners const &corners, screen_islands::Triangle const &uvs) {
			if (auto const spot{screen_islands::SpotOf(corners, uvs, texture)})
				spots.emplace_back(submodel, *spot);
		});
	}
	return spots;
}

// the labels of the controls a click of the mouse on a place of a screen can work, empty where there is none
struct ControlsAt
{
	std::string over; // the topmost of those over the image
	std::string screen; // the one the screen itself is
};

ControlsAt controlsAt(TModel3d const &model, material_handle const material, glm::vec2 const &texture)
{
	// m, a lever or a wheel which happens to be in front of the screen is farther
	float constexpr reach{0.02f};
	auto const &train{*simulation::Train};
	Gauges gauges;
	for (auto const &[label, gauge] : train.Controls())
		addGauge(gauges, *gauge);
	std::vector<PlacedPart> parts;
	addShown(parts, model.Root, glm::mat4{1.f}, gauges);
	auto const spots{spotsOf(parts, material, texture)};
	ControlsAt result;
	auto highest{0.f};
	for (auto const &[submodel, frame] : parts)
	{
		auto const label{train.GetLabel(submodel)};
		if (label.empty())
			continue;
		gfx::ForEachTriangle(submodel, [&frame] { return frame; }, [&spots, &highest, &result, &label](screen_islands::Corners const &corners, screen_islands::Triangle const &) {
			for (auto const &[screen, spot] : spots)
				if (auto const distance{screen_islands::Over(spot, corners, reach)}; distance.value_or(0.f) > highest)
				{
					highest = *distance;
					result.over = label;
				}
		});
	}
	if (false == spots.empty())
		result.screen = train.GetLabel(spots.front().first);
	return result;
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
	if (auto const same = [](std::weak_ptr<std::vector<glm::vec2>> const &one, TTrain::SharedScreen const &other) { return false == one.owner_before(other.touches) && false == other.touches.owner_before(one); };
	    false == std::ranges::equal(seen, screens, same))
	{
		++generation;
		seen.clear();
		for (auto const &screen : screens)
			seen.emplace_back(screen.touches);
		monitors.clear();
		for (auto const &screen : screens)
			addMonitors(monitors, screen);
		for (auto const &monitor : monitors)
			WriteLog(std::format("phone view: screen \"{}\" at {:.3f} {:.3f} {:.3f} {:.3f}", monitor.name, monitor.part.left, monitor.part.top, monitor.part.right, monitor.part.bottom));
	}
	return monitors;
}

std::function<std::string()> Take(Monitor const &monitor, std::uint64_t &serial)
{
	if (auto const python{monitor.python.lock()})
	{
		screen_islands::Image image;
		if (false == copyPython(*python, monitor.part, serial, image))
			return {};
		return [shown = std::move(image)] { return jpegOf(shown); };
	}
	script_screens::post_image image;
	std::vector<script_screens::post_step> steps;
	if (auto const script{monitor.script.lock()}; script == nullptr || false == script_screens::CopyImage(*script, serial, image, steps))
		return {};
	return [drawn = std::move(image), post = std::move(steps), part = monitor.part] {
		auto done{drawn};
		if (false == script_screens::apply_post(done, post))
			throw NotDrawn{"the post-processing of the image of a screen failed"};
		return jpegOf(screen_islands::Crop({done.width, done.height, std::move(done.pixels)}, part));
	};
}

void Touch(Monitor const &monitor, float const x, float const y)
{
	auto const touches{monitor.touches.lock()};
	if (touches == nullptr)
		return;
	auto const place{screen_islands::Place(monitor.part, x, y)};
	auto const controls{monitor.model != nullptr && monitor.material > 0 ? controlsAt(*monitor.model, monitor.material, place) : ControlsAt{}};
	// as with the mouse: a control over the image takes the click, one which is the screen shares it with the script
	if (drivermouse_input::Click(controls.over))
		return;
	touches->push_back(place);
	drivermouse_input::Click(controls.screen);
}

} // namespace screen_snapshot
