/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "application/scriptedinput.h"

#include "application/application.h"
#include "application/uilayer.h"
#include "utilities/globalsession.h"
#include "utilities/Logs.h"
#include "utilities/utilities.h"
#include "editor/editorFormat.hpp"
#include "imgui/imgui.h"
#include "input/keyboardinput.h"

#include <format>
#include <algorithm>
#include <cctype>
#include <cstdlib>
#include <fstream>
#include <map>
#include <string_view>

namespace // NOSONAR(cpp:S1000) not a header, only tests/engine/scripted_input_with_scripts.cpp includes it
{

int key_named(std::string const &Name)
{
	static std::map<std::string, int, std::less<>> const names{{"ctrl", GLFW_KEY_LEFT_CONTROL}, {"shift", GLFW_KEY_LEFT_SHIFT}, {"alt", GLFW_KEY_LEFT_ALT}, {"esc", GLFW_KEY_ESCAPE}, {"enter", GLFW_KEY_ENTER}, {"backspace", GLFW_KEY_BACKSPACE},
	                                              {"del", GLFW_KEY_DELETE}, {"space", GLFW_KEY_SPACE}, {"tab", GLFW_KEY_TAB}};
	if (auto const found{names.find(Name)}; found != names.end())
		return found->second;
	static std::map<std::string, int, std::less<>> const more{{"insert", GLFW_KEY_INSERT}, {"home", GLFW_KEY_HOME}, {"end", GLFW_KEY_END}, {"grave", GLFW_KEY_GRAVE_ACCENT}};
	if (auto const found{more.find(Name)}; found != more.end())
		return found->second;
	// the punctuation keys glfw numbers as their characters: ' , - . / ; = [ \ ] `
	if (Name.size() == 1 && std::string_view{"',-./;=[\\]`"}.find(Name[0]) != std::string_view::npos)
		return static_cast<unsigned char>(Name[0]);
	if (Name.size() == 1 && std::isalpha(static_cast<unsigned char>(Name[0])))
		return GLFW_KEY_A + (std::toupper(static_cast<unsigned char>(Name[0])) - 'A');
	if (Name.size() == 1 && std::isdigit(static_cast<unsigned char>(Name[0])))
		return GLFW_KEY_0 + (Name[0] - '0');
	if (Name.size() > 1 && (Name[0] == 'f' || Name[0] == 'F') && std::isdigit(static_cast<unsigned char>(Name[1])))
		return GLFW_KEY_F1 + std::stoi(Name.substr(1)) - 1;
	// the rest by the names of eu07_input-keyboard.ini: num_8, page_up, left, =, \ and the like
	if (auto const found{std::ranges::find_if(keyboard_input::keytonamemap, [&Name](auto const &entry) { return entry.second == Name; })};
	    found != keyboard_input::keytonamemap.end())
		return found->first;
	return GLFW_KEY_UNKNOWN;
}

int modifier_of(int const Key)
{
	if (Key == GLFW_KEY_LEFT_CONTROL)
	{
		return GLFW_MOD_CONTROL;
	}
	if (Key == GLFW_KEY_LEFT_SHIFT)
	{
		return GLFW_MOD_SHIFT;
	}
	if (Key == GLFW_KEY_LEFT_ALT)
	{
		return GLFW_MOD_ALT;
	}
	return 0;
}

void modifiers(int const Mods)
{
	auto &io{ImGui::GetIO()};
	io.AddKeyEvent(ImGuiMod_Ctrl, (Mods & GLFW_MOD_CONTROL) != 0);
	io.AddKeyEvent(ImGuiMod_Shift, (Mods & GLFW_MOD_SHIFT) != 0);
	io.AddKeyEvent(ImGuiMod_Alt, (Mods & GLFW_MOD_ALT) != 0);
}

// how many bytes of a character of UTF-8 follow its first one
std::size_t bytesAfter(unsigned char const Lead)
{
	if (Lead >= 0xF0)
	{
		return 3;
	}
	if (Lead >= 0xE0)
	{
		return 2;
	}
	return Lead >= 0xC0 ? 1 : 0;
}

} // namespace

char const *selftest_script([[maybe_unused]] char const *Variable)
{
#if WITH_EDITOR_SELFTESTS
	return std::getenv(Variable);
#else
	return nullptr;
#endif
}

void scripted_input::queue(std::function<void()> Event)
{
	if (takesOver)
		s_driving = true;
	m_events.emplace_back(std::move(Event));
}

void scripted_input::deliver()
{
	auto const events{std::move(m_events)};
	m_events.clear();
	for (auto const &event : events)
		event();
}

// a channel that doesn't take over has the mouse for a while after each of its mouse commands, so that the cursor of the player,
// over the window by chance, doesn't move its cursor between the move and the click
void scripted_input::holdMouse() const
{
	if (false == takesOver)
		mouseUntil = std::chrono::steady_clock::now() + std::chrono::seconds{5};
}

void scripted_input::mouse_to(glm::dvec2 const &Screen)
{
	// once the hold is over the player's mouse may have left the window: entered again
	bool const entered{m_mouse.has_value() && HoldsMouse()};
	holdMouse();
	m_mouse = Screen;
	queue([Screen, entered]() {
		if (false == entered)
			ui_layer::cursor_enter_callback(1);
		ui_layer::cursor_pos_callback(Screen.x, Screen.y);
		Global.cursor_pos = glm::ivec2(Screen);
		Application.on_cursor_pos(Screen.x, Screen.y);
	});
}

bool scripted_input::dispatch(std::string const &Command, std::istringstream &Words)
{
	if (Command == "mouse")
	{
		glm::dvec2 screen{0.0};
		Words >> screen.x >> screen.y;
		mouse_to(screen);
		WriteLog(format("SELFTEST mouse %.0f %.0f", screen.x, screen.y));
		return true;
	}
	if (Command == "leave")
	{
		m_mouse.reset();
		queue([]() { ui_layer::cursor_enter_callback(0); });
		WriteLog("SELFTEST leave");
		return true;
	}
	if (Command == "button")
	{
		sendButton(Words);
		return true;
	}
	if (Command == "wheel")
	{
		double offset{0.0};
		Words >> offset;
		holdMouse();
		queue([offset, mods = m_mods]() {
			Application.on_scroll(0.0, offset);
			modifiers(mods);
		});
		return true;
	}
	if (Command == "press" || Command == "release" || Command == "tap")
	{
		sendKey(Command, Words);
		return true;
	}
	if (Command == "type")
	{
		typeText(Words);
		return true;
	}
	if (Command == "softcursor")
	{
		int on{1};
		Words >> on;
		ImGui::GetIO().MouseDrawCursor = on != 0;
		return true;
	}
	return false;
}

// a button of the mouse, the left one unless named, pressed unless it's told to be released
void scripted_input::sendButton(std::istringstream &Words)
{
	std::string which;
	std::string action;
	Words >> which >> action;
	auto button{GLFW_MOUSE_BUTTON_LEFT};
	if (which == "right")
	{
		button = GLFW_MOUSE_BUTTON_RIGHT;
	}
	else if (which == "middle")
	{
		button = GLFW_MOUSE_BUTTON_MIDDLE;
	}
	auto const state{action == "release" ? GLFW_RELEASE : GLFW_PRESS};
	holdMouse();
	queue([button, state, mods = m_mods]() {
		Application.on_mouse_button(button, state, mods);
		modifiers(mods);
	});
}

// a key pressed, released or both (tap)
void scripted_input::sendKey(std::string const &Command, std::istringstream &Words)
{
	std::string name;
	Words >> name;
	auto const key{key_named(name)};
	if (key == GLFW_KEY_UNKNOWN)
	{
		WriteLog("SELFTEST " + Command + ": unknown key " + name);
		return;
	}
	if (Command != "release")
	{
		m_mods |= modifier_of(key);
		queue([key, mods = m_mods]() {
			Application.on_key(key, 0, GLFW_PRESS, mods);
			modifiers(mods);
		});
	}
	if (Command != "press")
	{
		m_mods &= ~modifier_of(key);
		queue([key, mods = m_mods]() {
			Application.on_key(key, 0, GLFW_RELEASE, mods);
			modifiers(mods);
		});
	}
}

// the rest of the line, a character (of UTF-8) at a time
void scripted_input::typeText(std::istringstream &Words)
{
	std::string text;
	std::getline(Words >> std::ws, text);
	for (std::size_t index = 0; index < text.size();)
	{
		auto const lead{static_cast<unsigned char>(text[index])};
		auto const extra{bytesAfter(lead)};
		unsigned int code{extra == 0 ? lead : lead & (0x3Fu >> extra)};
		for (std::size_t k = 1; k <= extra && index + k < text.size(); ++k)
			code = (code << 6) | (static_cast<unsigned char>(text[index + k]) & 0x3Fu);
		queue([code]() { Application.on_char(code); });
		index += extra + 1;
	}
}

// reads the steps of the script the variable names, if it names one
void input_script::load()
{
	auto const *file{selftest_script(m_variable)};
	if (file == nullptr)
		return;
	std::ifstream stream(file);
	std::string line;
	while (std::getline(stream, line))
		if (false == line.empty() && line.front() != '#')
			m_lines.push_back(line);
	WriteLog(std::format("SELFTEST: {} steps from {}", m_lines.size(), file));
}

void input_script::step()
{
	if (false == m_loaded)
	{
		m_loaded = true;
		load();
	}
	if (m_wait > 0)
	{
		--m_wait;
		return;
	}
	bool more{true};
	while (more && m_next < m_lines.size())
	{
		std::istringstream words(m_lines[m_next++]);
		std::string command;
		words >> command;
		more = run(command, words);
	}
}

// does a step of the script. returns: false if the ones after it are left for the frames to come
bool input_script::run(std::string const &Command, std::istringstream &Words)
{
	if (Command == "wait")
	{
		Words >> m_wait;
		return false;
	}
	if (Command == "screenshot")
	{
		Application.queue_screenshot();
		m_wait = 3;
		return false;
	}
	if (Command == "log")
	{
		std::string text;
		std::getline(Words >> std::ws, text);
		WriteLog("SELFTEST " + text);
		return true;
	}
	if (Command == "editorscript")
	{
		std::string file;
		Words >> file;
#ifdef _WIN32
		_putenv_s("EU07_EDITOR_SELFTEST", file.c_str());
#else
		setenv("EU07_EDITOR_SELFTEST", file.c_str(), 1);
#endif
		WriteLog("SELFTEST editor script " + file);
		return true;
	}
	if (Command == "quit")
	{
		if (false == m_quitting)
		{
			WriteLog("SELFTEST done");
			m_quitting = true;
			m_wait = 30;
			--m_next;
			return false;
		}
		Application.queue_quit(true);
		return false;
	}
	if (false == m_input.dispatch(Command, Words))
		WriteLog("SELFTEST unknown command " + Command);
	return true;
}
