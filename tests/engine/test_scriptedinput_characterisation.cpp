// the commands of the scripted input and the steps of its scripts (application/scriptedinput.cpp), kept as they were before the
// functions were split

#include "stdafx.h"
#include "doctest.h"
#include "engine.h"
#include "kept_text.h"

#include "application/scriptedinput.h"
#include "imgui/imgui.h"
#include "utilities/Globals.h"
#include "utilities/utilities.h"

#include <cstdlib>
#include <format>
#include <random>
#include <sstream>
#include <string>
#include <string_view>
#include <vector>

namespace {

// a command given and what it sent, at once and as it was delivered
std::string given(scripted_input &Input, std::string const &Line)
{
	std::istringstream words{Line};
	std::string command;
	words >> command;
	auto const known{Input.dispatch(command, words)};
	auto text{std::format("{}\n  = known {}\n{}", Line, known, test::takeJournal())};
	Input.deliver();
	return text + "  delivered\n" + test::takeJournal();
}

void setVariable(char const *Name, std::string const &Value)
{
#ifdef _WIN32
	_putenv_s(Name, Value.c_str());
#else
	setenv(Name, Value.c_str(), 1);
#endif
}

// that of a variable, nothing when there is none
std::string variable(char const *Name)
{
	auto const *const value{std::getenv(Name)};
	return value != nullptr ? value : "";
}

// the script of a file, a step at a time
std::string stepped(std::string_view const Script, int const Steps)
{
	test::UserFile const file{"script.txt", Script};
	setVariable("EU07_ENGINE_TESTS_SCRIPT", user_config_path("script.txt").string());
	input_script script{"EU07_ENGINE_TESTS_SCRIPT"};
	std::string text;
	for (int step = 1; step <= Steps; ++step)
	{
		script.step();
		script.deliver();
		if (auto const sent{test::takeJournal()}; false == sent.empty())
		{
			text += std::format("step {}\n{}", step, sent);
		}
	}
	setVariable("EU07_ENGINE_TESTS_SCRIPT", "");
	// the first line names the file, of a folder which differs from run to run
	auto const folder{text.find(" steps from ")};
	return folder != std::string::npos ? text.erase(folder, text.find('\n', folder) - folder) : text;
}

} // namespace

TEST_CASE("scripted input: the commands")
{
	scripted_input input{false};
	std::string text;
	for (auto const *line :
	     {"mouse 10 20.25", "mouse 11 21", "leave", "mouse 12", "button left press", "button right release", "button middle press", "button", "wheel -2.5", "wheel", "press ctrl", "press shift", "button right press", "wheel 1",
	      "tap a", "release ctrl", "tap alt", "release shift", "release a", "press nokey", "tap", "tap F5", "tap f12", "tap 7", "tap [", "tap page_up", "tap num_8", "tap insert", "tap space", "type  Two words ",
	      "type \xC5\x82\xE2\x82\xAC\xF0\x9F\x98\x80z", "type \xE2\x82", "type", "softcursor", "nosuch 1 2", ""})
	{
		text += given(input, line);
	}
	CHECK(ImGui::GetIO().MouseDrawCursor);
	given(input, "softcursor 0");
	CHECK_FALSE(ImGui::GetIO().MouseDrawCursor);
	CHECK(input.mouse() == glm::dvec2{12.0, 0.0});
	CHECK(Global.cursor_pos == glm::ivec2{12, 0});
	CHECK_FALSE(scripted_input::driving());
	CHECK(scripted_input::HoldsMouse());
	test::checkKept("scripted_commands", text);
}

TEST_CASE("scripted input: commands at random")
{
	static std::vector<std::string> const lines{"mouse 1 2",    "leave",       "button right press", "button left release", "wheel 1",   "press ctrl", "release ctrl", "tap ctrl", "press shift",
	                                            "release shift", "press alt", "release alt",       "tap b",               "tap enter", "press del",  "type xyz",     "tap what", "softcursor 0"};
	std::mt19937 random{20261222}; // NOSONAR(cpp:S2245) seeded on purpose, the same draws in every run; nothing secret
	std::string text;
	for (auto run{test::runs(3, 3000)}; run > 0; --run)
	{
		scripted_input input{false};
		text += "run\n";
		// the mouse is known to have entered only while a command before holds it, which is a matter of the time
		given(input, "mouse 3 4");
		for (int step = 0; step < 25; ++step)
		{
			text += given(input, lines[random() % lines.size()]);
		}
	}
	test::checkKept("scripted_random", text);
}

TEST_CASE("scripted input: a script")
{
	auto const text{stepped("# a comment\n"
	                        "log it  begins\n"
	                        "\n"
	                        "tap a\n"
	                        "wait 2\n"
	                        "nosuch command\n"
	                        "screenshot\n"
	                        "editorscript other.txt\n"
	                        "log\n"
	                        "wait\n"
	                        "press shift\n"
	                        "quit\n"
	                        "log never\n",
	                        60)};
	CHECK(variable("EU07_EDITOR_SELFTEST") == "other.txt");
	setVariable("EU07_EDITOR_SELFTEST", "");
	test::checkKept("scripted_script", text);
}

TEST_CASE("scripted input: a script which takes over, one with nothing in it and none at all")
{
	CHECK(stepped("", 3) == "step 1\n  log: SELFTEST: 0\n");
	input_script none{"EU07_ENGINE_TESTS_NO_SCRIPT"};
	none.step();
	none.step();
	CHECK(test::takeJournal().empty());
}
