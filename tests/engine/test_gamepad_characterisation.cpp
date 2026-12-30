// what the gamepad does with its settings and its axes and buttons (input/gamepadinput.cpp), kept as it was before the reading of
// the settings and the walk of the axes were split into functions of their own

#include "stdafx.h"
#include "doctest.h"
#include "engine.h"
#include "fake_joystick.h"
#include "kept_text.h"

#include "input/gamepadinput.h"
#include "utilities/utilities.h"

#include <array>
#include <format>
#include <random>
#include <string>
#include <string_view>
#include <vector>

namespace {

constexpr std::string_view settingsFile{"eu07_input-gamepad.ini"};

// the gamepad with the settings read, as the game makes it
struct Gamepad
{
	explicit Gamepad(std::string_view const Settings, std::size_t const Axes = 4, std::size_t const Buttons = 6) : file{settingsFile, Settings}
	{
		test::joystick() = {"pad", std::vector<float>(Axes, 0.f), std::vector<unsigned char>(Buttons, GLFW_RELEASE)};
		test::clock() = {0.02, 0.016, 0.0};
		test::takeJournal();
		CHECK(input.init());
	}
	~Gamepad() { test::joystick() = {}; }
	Gamepad(Gamepad const &) = delete;
	Gamepad &operator=(Gamepad const &) = delete;

	// a poll with the axes and the buttons as they are; the commands kept in a map come in its order (test::takeSortedJournal())
	std::string poll(std::string_view const Title)
	{
		input.poll();
		return std::format("{}\n{}", Title, test::takeSortedJournal());
	}

	test::UserFile file;
	gamepad_input input;
};

std::string polledAxes(Gamepad &Pad, std::size_t const Axis)
{
	std::string text;
	for (auto const value : {0.f, 0.1f, 0.5f, 1.f, 1.f, -0.1f, -0.6f, -1.f, -1.f, 0.7f, 0.f, 0.f})
	{
		test::joystick().axes[Axis] = value;
		text += Pad.poll(std::format("axis {} at {}", Axis, test::number(value)));
	}
	return text;
}

// every axis and every button moved with each of the modes of the axes chosen in its turn
std::string tried(Gamepad &Pad, std::vector<std::size_t> const &Modes)
{
	auto text{"settings\n" + test::takeJournal()};
	for (std::size_t axis = 0; axis < test::joystick().axes.size(); ++axis)
	{
		text += polledAxes(Pad, axis);
	}
	for (auto const mode : Modes)
	{
		test::joystick().buttons[mode] = GLFW_PRESS;
		text += Pad.poll(std::format("mode {}", mode));
		for (std::size_t axis = 0; axis < test::joystick().axes.size(); ++axis)
		{
			text += polledAxes(Pad, axis);
		}
		test::joystick().buttons[mode] = GLFW_RELEASE;
		text += Pad.poll("no mode");
	}
	for (auto &button : test::joystick().buttons)
	{
		button = GLFW_PRESS;
		text += Pad.poll("a button pressed");
		text += Pad.poll("held");
		button = GLFW_RELEASE;
		text += Pad.poll("let go");
	}
	return text;
}

std::string_view picked(std::vector<std::string_view> const &Words, std::mt19937 &Random) // NOSONAR(cpp:S2245) seeded on purpose, the same draws in every run; nothing secret
{
	return Words[Random() % Words.size()];
}

// a line of the settings put together of words which belong there and of some which don't
std::string randomLine(std::mt19937 &Random) // NOSONAR(cpp:S2245) seeded on purpose, the same draws in every run; nothing secret
{
	static std::vector<std::string_view> const points{"axis0", "axis1", "axis2", "axis3", "axis7", "axis", "button0", "button1", "button2", "button5", "button9", "lever1", "// axis1"};
	static std::vector<std::string_view> const words{"value", "value_invert", "3state", "mode", "mode0", "mode1", "mode2", "x", "y", "1", "2", "viewturn", "movehorizontal", "movevertical", "mastercontrollerset",
	                                                 "trainbrakeset", "mastercontrollerincrease", "mastercontrollerdecrease", "sandboxactivate", "nosuchcommand"};
	std::string line{picked(points, Random)};
	for (auto count{Random() % 9}; count > 0; --count)
	{
		line += std::format(" {}", picked(words, Random));
	}
	return line + (Random() % 4 == 0 ? "\r\n" : "\n");
}

} // namespace

TEST_CASE("gamepad: without a joystick, or without the settings, nothing is sent")
{
	test::takeJournal();
	test::joystick() = {};
	gamepad_input input;
	CHECK_FALSE(input.init());
	input.poll();
	CHECK(test::takeJournal() == "  log: No gamepad detected\n");

	test::joystick() = {"pad", {1.f}, {GLFW_PRESS}};
	CHECK(input.init());
	input.poll();
	CHECK(test::takeJournal() == "  log: Connected gamepad: pad\n  error: Failed to open file \"eu07_input-gamepad.ini\"\n");
	test::joystick() = {};
}

TEST_CASE("gamepad: the settings are read as they were")
{
	Gamepad pad{"axis0 value viewturn x mode1 value mastercontrollerset 1 mode2 3state mastercontrollerincrease mastercontrollerdecrease\n"
	            "axis1 value_invert viewturn y mode1 3state trainbrakeincrease trainbrakedecrease mode2 value_invert trainbrakeset 2\r\n"
	            "\n"
	            "axis2 3state sandboxactivate none mode1 value movehorizontal x\n"
	            "axis3 value movehorizontal y mode1 value movehorizontalfast y mode2 lever sandboxactivate value\n"
	            "axis9 value viewturn x\n"
	            "lever0 value viewturn x\n"
	            "button0 sandboxactivate\n"
	            "button1 mode 1\n"
	            "button2 mode 2\n"
	            "button3 mode\n"
	            "button4 nosuchcommand\n"
	            "button5\n"
	            "button6 sandboxactivate\n"};
	test::checkKept("gamepad_settings", tried(pad, {1, 2}));
}

TEST_CASE("gamepad: a control mode without its command, and an axis named twice")
{
	Gamepad pad{"axis0 3state mastercontrollerincrease\n"
	            "axis1 value\n"
	            "axis2 value viewturn\n"
	            "axis2 value viewturn y\n"
	            "axis3 3state nosuchcommand mastercontrollerdecrease\n"};
	test::checkKept("gamepad_mistakes", tried(pad, {}));
}

TEST_CASE("gamepad: the commands of an axis of three states come in the order of its moves")
{
	Gamepad pad{"axis0 3state mastercontrollerincrease mastercontrollerdecrease\n"};
	test::clock().frame = 0.2; // enough for more than one command a frame
	auto &axis{test::joystick().axes[0]};
	pad.input.poll();
	test::takeJournal();
	axis = 1.f;
	pad.input.poll();
	CHECK(test::takeJournal() == "  mastercontrollerincrease 0 0 action 1 to 0\n  mastercontrollerincrease 0 0 action 1 to 0\n");
	axis = -1.f;
	pad.input.poll();
	CHECK(test::takeJournal() == "  mastercontrollerincrease 0 0 action 0 to 0\n  mastercontrollerdecrease 0 0 action 1 to 0\n  mastercontrollerdecrease 0 0 action 1 to 0\n");
	axis = 0.f;
	pad.input.poll();
	CHECK(test::takeJournal() == "  mastercontrollerdecrease 0 0 action 0 to 0\n  mastercontrollerincrease 0 0 action 0 to 0\n");
}

TEST_CASE("gamepad: the dead zone and the sensitivity of the controls are set in the bindings file")
{
	// a frame of 0.19 s charges an axis held to its end with 2.85 commands
	Gamepad pad{"deadzone 0.4\n"
	            "axis0 sensitivity 2 3state mastercontrollerincrease mastercontrollerdecrease mode1 3state trainbrakeincrease trainbrakedecrease\n"
	            "axis1 sensitivity 0.5 value movehorizontal x\n"
	            "button1 mode 1\n"};
	test::clock().frame = 0.19;
	auto &axes{test::joystick().axes};
	auto const sent{[](std::string_view const Text, std::string_view const Command) {
		int count{0};
		for (auto place{Text.find(Command)}; place != std::string_view::npos; place = Text.find(Command, place + 1))
		{
			++count;
		}
		return count;
	}};
	test::takeJournal();
	// within the dead zone set wider
	axes[0] = 0.35f;
	pad.input.poll();
	CHECK(sent(test::takeJournal(), "mastercontrollerincrease 0 0 action 1") == 0);
	axes[0] = 1.f;
	pad.input.poll();
	CHECK(sent(test::takeJournal(), "mastercontrollerincrease 0 0 action 1") == 5); // twice as many: 5.7
	axes[0] = 0.f;
	pad.input.poll();
	// the other control mode has a sensitivity of its own
	test::joystick().buttons[1] = GLFW_PRESS;
	axes[0] = 1.f;
	test::takeJournal();
	pad.input.poll();
	CHECK(sent(test::takeJournal(), "trainbrakeincrease 0 0 action 1") == 2);
	test::joystick().buttons[1] = GLFW_RELEASE;
	axes[0] = 0.f;
	pad.input.poll();
	test::takeJournal();
	axes[1] = 1.f;
	pad.input.poll();
	CHECK(sent(test::takeJournal(), "movehorizontal 0.5 0 action 1") == 1);
}

TEST_CASE("gamepad: a dead zone or a sensitivity out of range is told and not taken")
{
	Gamepad pad{"deadzone 1\naxis0 sensitivity 0 value movehorizontal x\n"};
	CHECK(test::takeJournal() == "  log: Connected gamepad: pad\n"
	                             "  log: Gamepad dead zone has to be a number from 0 to 0.9\n"
	                             "  log: Gamepad binding for axis0 specified sensitivity which isn't a number above 0, up to 100\n");
	test::joystick().axes[0] = 1.f;
	pad.input.poll();
	CHECK(test::takeJournal() == "  movehorizontal 1 0 action 1 to 0\n");
}

TEST_CASE("gamepad: pulled out, what was held is let go and the levers stay")
{
	Gamepad pad{"axis0 value mastercontrollerset x\naxis1 3state trainbrakeincrease trainbrakedecrease\naxis2 value movehorizontal x\nbutton0 command sandboxactivate\n"};
	test::joystick().axes = {0.6f, 1.f, 0.7f, 0.f};
	test::joystick().buttons[0] = GLFW_PRESS;
	auto const held{pad.poll("plugged in")};
	CAPTURE(held);
	CHECK(contains(held, "sandboxactivate 0 0 action 1"));
	CHECK(contains(held, "mastercontrollerset "));
	CHECK_FALSE(contains(held, "movehorizontal 0 0"));
	test::joystick().axes.clear();
	test::joystick().buttons.clear();
	auto const out{pad.poll("pulled out")};
	CAPTURE(out);
	CHECK(contains(out, "sandboxactivate 0 0 action 0"));
	CHECK(contains(out, "trainbrakeincrease 0 0 action 0"));
	CHECK(contains(out, "movehorizontal 0 0 action 1"));
	CHECK_FALSE(contains(out, "mastercontrollerset"));
	// a while later nothing is held any more
	auto const later{pad.poll("later")};
	CAPTURE(later);
	CHECK_FALSE(contains(later, "action 2"));
	CHECK_FALSE(contains(later, "trainbrakeincrease 0 0 action 1"));
	CHECK_FALSE(contains(later, "mastercontrollerset"));
	// and it's read again once it's back
	test::joystick().axes = {0.6f, 0.f, 0.f, 0.f};
	test::joystick().buttons.assign(6, GLFW_RELEASE);
	auto const back{pad.poll("back")};
	CAPTURE(back);
	CHECK(contains(back, "mastercontrollerset "));
}

TEST_CASE("gamepad: what a gamepad plugged in in place of the first one lacks is let go")
{
	Gamepad pad{"axis1 value mastercontrollerset x\nbutton2 command sandboxactivate\nbutton0 command hornlowactivate\n", 2, 3};
	test::joystick().axes[1] = 0.6f;
	test::joystick().buttons[2] = GLFW_PRESS;
	auto const first{pad.poll("the first one")};
	CAPTURE(first);
	CHECK(contains(first, "sandboxactivate 0 0 action 1"));
	CHECK_FALSE(contains(first, "mastercontrollerset 0.5 0"));
	// the vectors keep what was past their new ends in their memory, as the one glfw gives might
	test::joystick().axes.resize(1);
	test::joystick().buttons.resize(1);
	auto const swapped{pad.poll("the other one")};
	CAPTURE(swapped);
	CHECK(contains(swapped, "sandboxactivate 0 0 action 0"));
	CHECK_FALSE(contains(swapped, "mastercontrollerset")); // the lever stays where it was, the middle of its range is no rest
	// and it goes on with the buttons it has
	test::joystick().buttons[0] = GLFW_PRESS;
	auto const pressed{pad.poll("a button")};
	CAPTURE(pressed);
	CHECK(contains(pressed, "hornlowactivate 0 0 action 1"));
	CHECK_FALSE(contains(pressed, "sandboxactivate"));
}

TEST_CASE("gamepad: a mode button let go before the stick lets go of what the stick held")
{
	Gamepad pad{"axis0 value movehorizontal x mode0 3state hornhighactivate hornlowactivate\nbutton0 mode 0\n"};
	test::clock().frame = 0.2;
	test::joystick().buttons[0] = GLFW_PRESS;
	test::joystick().axes[0] = -1.f;
	auto const held{pad.poll("the horn")};
	CAPTURE(held);
	CHECK(contains(held, "hornlowactivate 0 0 action 1"));
	test::joystick().buttons[0] = GLFW_RELEASE;
	auto const letGo{pad.poll("the mode let go")};
	CAPTURE(letGo);
	CHECK(contains(letGo, "hornlowactivate 0 0 action 0"));
	CHECK_FALSE(contains(letGo, "hornhighactivate"));
}

TEST_CASE("gamepad: a button chooses the mode of its number in the settings")
{
	Gamepad pad{"axis0 value movehorizontal x mode1 3state trainbrakeincrease trainbrakedecrease mode4 3state sandboxactivate none\nbutton4 mode 1\n"};
	test::clock().frame = 0.2;
	test::joystick().buttons[4] = GLFW_PRESS;
	test::joystick().axes[0] = 1.f;
	auto const held{pad.poll("button 4")};
	CAPTURE(held);
	CHECK(contains(held, "trainbrakeincrease 0 0 action 1"));
	CHECK_FALSE(contains(held, "sandboxactivate"));
}

TEST_CASE("gamepad: settings put together at random")
{
	std::mt19937 random{20261222}; // NOSONAR(cpp:S2245) seeded on purpose, the same draws in every run; nothing secret
	std::string text;
	for (auto run{test::runs(12, 4000)}; run > 0; --run)
	{
		std::string settings;
		for (auto lines{2 + random() % 8}; lines > 0; --lines)
		{
			settings += randomLine(random);
		}
		Gamepad pad{settings};
		text += "run\n" + test::takeJournal();
		for (int step = 0; step < 12; ++step)
		{
			for (auto &axis : test::joystick().axes)
			{
				// in steps of 1/16, away from the edge of the dead zone and from a whole charge of the axes
				axis = static_cast<float>(static_cast<int>(random() % 33) - 16) / 16.f;
			}
			auto &button{test::joystick().buttons[random() % 6]};
			button = button == GLFW_PRESS ? GLFW_RELEASE : GLFW_PRESS;
			test::clock().frame = static_cast<double>(random() % 5) / 32.0;
			text += pad.poll("poll");
		}
	}
	test::checkKept("gamepad_random", text);
}
