#include "stdafx.h"
#include "doctest.h"
#include "scratch.h"
#include "logcapture.h"
#include "editor/editorSettings.hpp"
#include "input/editorkeyboardinput.h"

#include <algorithm>
#include <filesystem>
#include <format>
#include <fstream>
#include <random>
#include <string>
#include <string_view>
#include <system_error>

// the keys of the camera of the editor given by the player in eu07_input-editor.ini (eu07/maszyna#622)

namespace {

using enum user_command;
using scheme = editorSettings::movement_scheme;

// the editor's keyboard with a file of the Text read over the keys of the Scheme
class Keyboard : public editorkeyboard_input {
public:
	explicit Keyboard(std::string_view const Text, scheme const Scheme = scheme::wsad) {
		auto const before{EditorSettings.movement()};
		EditorSettings.movement(Scheme);
		editorkeyboard_input::default_bindings();
		EditorSettings.movement(before);

		auto const path{test::scratch_path(std::format("editor_keys_{}.ini", std::random_device{}()))};
		std::error_code ignored;
		std::filesystem::create_directories(path.parent_path(), ignored);
		std::ofstream{path, std::ios::binary} << Text;
		test::log_capture const capture;
		recall_camera_keys(path.string());
		bind();
		logged = capture.lines().size();
		std::filesystem::remove(path, ignored);
	}

	std::size_t logged{0};
};

} // namespace

TEST_CASE("editor keyboard: the keys of the file go over those of the scheme, the rest stay") {
	Keyboard const keyboard{"moveup r // Move up\r\nmovedown f\r\n"};
	CHECK(keyboard.binding(moveup) == GLFW_KEY_R);
	CHECK(keyboard.binding(movedown) == GLFW_KEY_F);
	CHECK(keyboard.binding(moveforward) == GLFW_KEY_W);
	CHECK(keyboard.binding(moveleft) == GLFW_KEY_A);
	CHECK(keyboard.logged == 0);

	Keyboard const arrows{"moveup home\n", scheme::legacy};
	CHECK(arrows.binding(moveup) == GLFW_KEY_HOME);
	CHECK(arrows.binding(movedown) == GLFW_KEY_PAGE_DOWN);
}

TEST_CASE("editor keyboard: two keys can be swapped, and a key taken by the file is given up by the one which had it") {
	Keyboard const swapped{"moveup q\nmovedown e\n"};
	CHECK(swapped.binding(moveup) == GLFW_KEY_Q);
	CHECK(swapped.binding(movedown) == GLFW_KEY_E);

	Keyboard const taken{"moveup w\n"};
	CHECK(taken.binding(moveup) == GLFW_KEY_W);
	CHECK(taken.binding(moveforward) <= 0);
	CHECK(taken.logged == 1);
}

TEST_CASE("editor keyboard: only the camera is bound there, by keys the editor leaves free") {
	Keyboard keyboard{"mastercontrollerincrease w\nmoveup enter\nmovedown shift f\nmoveleft f5\n"};
	CHECK(keyboard.bindings().size() == 6);
	CHECK(keyboard.binding(moveforward) == GLFW_KEY_W);
	CHECK(keyboard.binding(moveup) == GLFW_KEY_E);
	CHECK(keyboard.binding(moveleft) == GLFW_KEY_A);
	CHECK(keyboard.binding(movedown) == GLFW_KEY_F); // Shift is for the speed
	CHECK(keyboard.logged == 3);
}
