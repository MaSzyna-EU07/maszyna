/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "application/diagnosticchannel.h"

#include "application/application.h"
#include "rendering/renderer.h"
#include "utilities/globalsession.h"
#include "utilities/Logs.h"

#include <algorithm>
#include <cmath>
#include <charconv>
#include <cstring>
#include <exception>
#include <filesystem>
#include <format>
#include <system_error>
#include <utility>

namespace
{

// json has no nan or inf, which a broken camera position would print
double finite(double const value)
{
	return std::isfinite(value) ? value : 0.0;
}

// the text as a string of json
std::string jsonString(std::string_view const text)
{
	std::string result{"\""};
	for (char const character : text)
	{
		if (static_cast<unsigned char>(character) < 0x20)
		{
			result += std::format("\\u{:04x}", static_cast<unsigned>(character));
			continue;
		}
		if (character == '"' || character == '\\')
			result += '\\';
		result += character;
	}
	return result + '"';
}

// the whole text as a number
bool parsed(std::string_view const text, double &value)
{
	auto const [last, error]{std::from_chars(text.data(), text.data() + text.size(), value)};
	return error == std::errc{} && last == text.data() + text.size();
}

std::string failure(std::string_view const message)
{
	return std::format(R"({{"error":{}}})", jsonString(message));
}

std::string const succeeded{R"({"ok":true})"};

// a path as utf-8, as the tools read it, whatever the code page of the system
std::string utf8(std::filesystem::path const &path)
{
	auto const text{path.generic_u8string()};
	return {text.begin(), text.end()};
}

// what a tool needs to make sense of a screenshot and of where to click: the sizes of the window (the coordinates of the
// mouse) and of the frame (the pixels of a screenshot), and where the simulator keeps its screenshots and log
std::string state()
{
	auto const folder{std::filesystem::current_path()};
	// no screenshotsdir in eu07.ini leaves the folder empty, which absolute() doesn't take
	auto const screenshots{Global.screenshot_dir.empty() ? folder : std::filesystem::absolute(Global.screenshot_dir)};
	auto const &camera{Global.pCamera.Pos};
	return std::format(R"({{"window":[{},{}],"framebuffer":[{},{}],"cursor":[{},{}],"picking":{},"camera":[{:.2f},{:.2f},{:.2f}],"folder":{},"screenshots":{}}})",
	                   Global.window_size.x, Global.window_size.y, Global.fb_size.x, Global.fb_size.y, Global.cursor_pos.x, Global.cursor_pos.y,
	                   Global.ControlPicking, finite(camera.x), finite(camera.y), finite(camera.z), jsonString(utf8(folder)), jsonString(utf8(screenshots)));
}

} // namespace

void DiagnosticChannel::Open()
{
	auto const *variable{selftest_script("EU07_DIAGNOSTICS_PORT")};
	if (variable == nullptr)
		return;
	int port{0};
	std::string_view const text{variable};
	auto const *begin{text.data()};
	auto const *end{begin + text.size()};
	if (auto const [last, error]{std::from_chars(begin, end, port)}; error != std::errc{} || last != end || port <= 0 || port > 65535)
	{
		ErrorLog(std::format("diagnostics: EU07_DIAGNOSTICS_PORT \"{}\" isn't a port", variable));
		return;
	}
	try
	{
		server = std::make_unique<DiagnosticServer>(static_cast<std::uint16_t>(port));
		WriteLog(std::format("diagnostics: listening on 127.0.0.1:{}", server->Port()));
	}
	catch (std::exception const &error)
	{
		ErrorLog(std::format("diagnostics: can't listen on port {}: {}", port, error.what()));
	}
}

void DiagnosticChannel::Pump()
{
	if (server == nullptr)
		return;
	for (auto const &request : server->Take())
	{
		if (request.closed)
		{
			releaseHeld(request.connection);
			continue;
		}
		// a command gone wrong is the tool's error, not the end of the simulator
		try
		{
			request.answer(reply(request.line, request.connection));
		}
		catch (std::exception const &error)
		{
			request.answer(failure(error.what()));
		}
	}
	input.deliver();
}

// a tool gone (closed, crashed, killed while holding) leaves nothing pressed: no brake or throttle held on for good
void DiagnosticChannel::releaseHeld(std::uint64_t const connection)
{
	auto const found{held.find(connection)};
	if (found == held.end())
		return;
	auto const releases{std::move(found->second)};
	held.erase(found);
	for (auto const &[what, release] : releases)
	{
		try
		{
			answerTo(release);
		}
		catch (std::exception const &error)
		{
			ErrorLog(std::format("diagnostics: can't let go of {}: {}", what, error.what()));
		}
	}
}

std::string DiagnosticChannel::reply(std::string_view const line, std::uint64_t const connection)
{
	auto answer{answerTo(line)};
	if (auto const hold{DiagnosticHoldOf(line)}; hold && answer == succeeded)
	{
		if (hold->pressed)
			held[connection].insert_or_assign(hold->what, hold->release);
		else
			held[connection].erase(hold->what);
	}
	return answer;
}

std::string DiagnosticChannel::answerTo(std::string_view const line)
{
	std::istringstream words{std::string{line}};
	std::string name;
	words >> name;
	if (name == "state")
		return state();
	// what the renderer measured of the last frames: the times of the parts of a frame, and its counts
	if (name == "timings")
		return std::format(R"({{"times":{},"stats":{}}})", jsonString(GfxRenderer->info_times()), jsonString(GfxRenderer->info_stats()));
	if (name == "screenshot")
	{
		// without it the simulator writes to the root of the disk
		if (Global.screenshot_dir.empty())
			return failure("screenshotsdir isn't set in eu07.ini");
		Application.queue_screenshot(true);
		return succeeded;
	}
	if (name == "command")
		return command(words);
	if (name == "camera")
	{
		// the free camera moved there, as the map moves it; in the coordinates of the world, as `state` gives the camera: the
		// scenery's on the plane (y up), the body's with world.planet (near 6378137 0 0 at the zero of a scenery)
		glm::dvec3 location{0.0};
		words >> location.x >> location.y >> location.z;
		if (words.fail())
			return failure("camera takes x y z");
		// only the driver mode takes the move up; elsewhere it would wait for the next drive
		if (Application.CurrentMode() != eu07_application::mode::driver)
			return failure("camera works in the driver mode only");
		Global.CameraTeleport = location;
		return succeeded;
	}
	// the mouse of the channel points: in the cab it works in picking mode, as outside it the cursor turns the view (by the
	// distance from the corner of the window). shift+alt switches it on as for the player; the view turns with viewturn
	if ((name == "mouse" || name == "button" || name == "wheel") && (false == Global.ControlPicking) && (Application.CurrentMode() == eu07_application::mode::driver))
	{
		// a shift a tool holds stays held: only alt is tapped then
		auto const shiftHeld{std::ranges::any_of(held, [](auto const &tool) { return tool.second.contains("key shift"); })};
		for (std::string_view const step : {"press shift", "tap alt", "release shift"})
		{
			if (shiftHeld && step.ends_with("shift"))
				continue;
			std::istringstream keys{std::string{step}};
			std::string action;
			keys >> action;
			input.dispatch(action, keys);
		}
	}
	if (input.dispatch(name, words))
		return succeeded;
	return failure(std::format("unknown command {}", name));
}

// a command of the simulation by its name, as the keyboard posts it: pressed and released, with the parameters given
std::string DiagnosticChannel::command(std::istringstream &words) const
{
	std::string name;
	std::string firstText{"0"};
	std::string secondText{"0"};
	std::string action{"tap"};
	words >> name >> firstText >> secondText >> action;
	double first{0.0};
	double second{0.0};
	if (false == parsed(firstText, first) || false == parsed(secondText, second))
		return failure(std::format("command takes numbers as its parameters, not {} {}", firstText, secondText));
	auto const found{simulation::commandMap.find(name)};
	if (found == simulation::commandMap.end())
		return failure(std::format("unknown simulation command {}", name));
	if (action != "tap" && action != "press" && action != "release")
		return failure(std::format("command takes tap, press or release, not {}", action));
	// a command that acts while held (moving, braking) needs its press and release frames apart: the tool sends them so
	if (action != "release")
		relay.post(found->second, first, second, GLFW_PRESS, 0);
	if (action != "press")
		relay.post(found->second, first, second, GLFW_RELEASE, 0);
	return succeeded;
}
