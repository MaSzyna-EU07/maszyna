#include "stdafx.h"
#include "doctest.h"
#include "scratch.h"
#include "input/driverkeyboardinput.h"
#include "logcapture.h"

#include <filesystem>
#include <format>
#include <map>
#include <set>
#include <string>
#include <string_view>
#include <system_error>
#include <vector>

// the preset of the keyboard for a MacBook (data/eu07_input-keyboard-macbook.ini, docs/macos.md), read the way the game
// reads the file of the profile: the bindings of the code first, the file over them (driverkeyboard_input::init())
namespace
{

struct PresetKeyboard : driverkeyboard_input
{
	explicit PresetKeyboard(std::string_view const path)
	{
		using enum user_command;
		driverkeyboard_input::default_bindings();
		loaded = recall_bindings(path);
		yield_default(flashlighttoggle);
		for (auto command{static_cast<int>(eventkey0)}; command <= static_cast<int>(eventkey9); ++command)
		{
			yield_default(static_cast<user_command>(command));
		}
		bind();
	}

	// the command a key gives, pressed as the window passes it on (driver_mode::on_key()), with the modifiers held before it
	user_command pressed(std::vector<int> const &modifiers, int const pressedKey)
	{
		for (int const modifier : modifiers)
		{
			key(modifier, GLFW_PRESS);
		}
		key(pressedKey, GLFW_PRESS);
		auto const given{command()};
		key(pressedKey, GLFW_RELEASE);
		for (int const modifier : modifiers)
		{
			key(modifier, GLFW_RELEASE);
		}
		return given;
	}

	bool loaded{false};
};

// the keys of the built-in keyboard of a MacBook, the F-keys with Fn. no keypad, Insert, Delete (its delete is Backspace),
// Home, End, Page Up, Page Down or Pause
bool onMacBook(int const key)
{
	static std::set const others{GLFW_KEY_MINUS, GLFW_KEY_EQUAL, GLFW_KEY_LEFT_BRACKET, GLFW_KEY_RIGHT_BRACKET, GLFW_KEY_BACKSLASH,
	                                  GLFW_KEY_SEMICOLON, GLFW_KEY_APOSTROPHE, GLFW_KEY_COMMA, GLFW_KEY_PERIOD, GLFW_KEY_SLASH,
	                                  GLFW_KEY_SPACE, GLFW_KEY_ENTER, GLFW_KEY_TAB, GLFW_KEY_ESCAPE, GLFW_KEY_BACKSPACE,
	                                  GLFW_KEY_LEFT, GLFW_KEY_RIGHT, GLFW_KEY_UP, GLFW_KEY_DOWN};
	return (key >= GLFW_KEY_A && key <= GLFW_KEY_Z) || (key >= GLFW_KEY_0 && key <= GLFW_KEY_9) || (key >= GLFW_KEY_F1 && key <= GLFW_KEY_F12)
	       || others.contains(key);
}

// the keys a binding would take from the game, which handles them itself only when no binding has them
// (driver_mode::on_key(), OnKeyDown(), driver_ui::on_key()), or that macOS keeps for itself
std::map<int, std::string> reservedKeys()
{
	constexpr auto shift{keyboard_input::keymodifier::shift};
	constexpr auto control{keyboard_input::keymodifier::control};
	std::map<int, std::string> reserved;
	for (int digit{GLFW_KEY_0}; digit <= GLFW_KEY_9; ++digit)
	{
		reserved.try_emplace(digit | control, "a camera of the free fly mode");
	}
	for (int const bracket : {GLFW_KEY_LEFT_BRACKET, GLFW_KEY_RIGHT_BRACKET})
	{
		// [ and ] pick the vehicle in the views of the consist, with Shift too
		reserved.try_emplace(bracket, "the views of the consist");
		reserved.try_emplace(bracket | shift, "the views of the consist");
	}
	reserved.try_emplace(GLFW_KEY_TAB, "the map panel");
	for (int key{GLFW_KEY_F1}; key <= GLFW_KEY_F12; ++key)
	{
		reserved.try_emplace(key, "the panels and views on the F-keys");
	}
	for (int key{GLFW_KEY_F1}; key <= GLFW_KEY_F8; ++key)
	{
		reserved.try_emplace(key | control, "the keyboard navigation of macOS");
	}
	reserved.try_emplace(GLFW_KEY_SPACE | control, "the input sources of macOS");
	return reserved;
}

std::string named(user_command const command)
{
	return simulation::Commands_descriptions[static_cast<std::size_t>(command)].name;
}

// a folder in the build folder, removed when the test is through with it, also when it stops early
struct ScratchFolder
{
	explicit ScratchFolder(std::string_view const name) : path(test::scratch_path(name))
	{
		std::error_code ignored;
		std::filesystem::remove_all(path, ignored);
		std::filesystem::create_directories(path);
	}
	ScratchFolder(ScratchFolder const &) = delete;
	ScratchFolder &operator=(ScratchFolder const &) = delete;
	~ScratchFolder()
	{
		std::error_code ignored;
		std::filesystem::remove_all(path, ignored);
	}

	std::filesystem::path const path;
};

} // namespace

TEST_CASE("macbook keyboard preset: every command has a key of its own that a MacBook has")
{
	test::log_capture const capture;
	PresetKeyboard keyboard{EU07_GAME_DATA "/eu07_input-keyboard-macbook.ini"};
	auto const logged{capture.lines()};

	REQUIRE(keyboard.loaded);
	// every line names a command and keys the game knows
	CHECK(logged.empty());

	auto const &bindings{keyboard.bindings()};
	std::set<int> movementKeys;
	for (auto const command : {user_command::moveleft, user_command::moveright, user_command::moveforward, user_command::moveback,
	                           user_command::moveup, user_command::movedown})
	{
		auto const key{std::get<int>(bindings.at(command))};
		INFO(named(command));
		// keyboard_input::poll() takes the key of a movement as it is: it has no modifier
		CHECK((key & 0xffff0000) == 0);
		movementKeys.insert(key);
	}

	auto const reserved{reservedKeys()};
	std::map<int, user_command> owners;
	for (auto const &[command, binding] : bindings)
	{
		auto const key{std::get<int>(binding)};
		if (key == 0)
		{
			continue;
		}
		INFO(named(command));
		CHECK(onMacBook(key & 0xffff));
		if (auto const [owner, added]{owners.try_emplace(key, command)}; false == added)
		{
			FAIL_CHECK(std::format("the key of {} is the one of {}", named(command), named(owner->second)));
		}
		if (auto const lookup{reserved.find(key)}; lookup != reserved.end())
		{
			FAIL_CHECK(std::format("the key is kept for {}", lookup->second));
		}
		// a movement key moves with every modifier held (keyboard_input::key()), so no other command can have it
		if (false == movementKeys.contains(key))
		{
			CHECK_FALSE(movementKeys.contains(key & 0xffff));
		}
	}
}

TEST_CASE("macbook keyboard preset: the keys of the driving commands give them")
{
	PresetKeyboard keyboard{EU07_GAME_DATA "/eu07_input-keyboard-macbook.ini"};
	REQUIRE(keyboard.loaded);

	using enum user_command;
	constexpr int shiftKey{GLFW_KEY_LEFT_SHIFT};
	constexpr int ctrlKey{GLFW_KEY_LEFT_CONTROL};
	CHECK(keyboard.pressed({}, GLFW_KEY_EQUAL) == mastercontrollerincrease);
	CHECK(keyboard.pressed({}, GLFW_KEY_MINUS) == mastercontrollerdecrease);
	CHECK(keyboard.pressed({shiftKey}, GLFW_KEY_MINUS) == mastercontrollerdecreasefast);
	CHECK(keyboard.pressed({ctrlKey}, GLFW_KEY_EQUAL) == secondcontrollerincrease);
	CHECK(keyboard.pressed({ctrlKey, shiftKey}, GLFW_KEY_MINUS) == secondcontrollerdecreasefast);
	CHECK(keyboard.pressed({}, GLFW_KEY_3) == trainbrakeincrease);
	CHECK(keyboard.pressed({}, GLFW_KEY_9) == trainbrakedecrease);
	CHECK(keyboard.pressed({}, GLFW_KEY_6) == trainbrakerelease);
	CHECK(keyboard.pressed({}, GLFW_KEY_0) == trainbrakeemergency);
	CHECK(keyboard.pressed({}, GLFW_KEY_1) == independentbrakeincrease);
	CHECK(keyboard.pressed({}, GLFW_KEY_7) == independentbrakedecrease);
	CHECK(keyboard.pressed({}, GLFW_KEY_4) == independentbrakebailoff);
	CHECK(keyboard.pressed({}, GLFW_KEY_K) == trainbrakecharging);
	CHECK(keyboard.pressed({}, GLFW_KEY_V) == wheelspinbrakeactivate);
	CHECK(keyboard.pressed({ctrlKey, shiftKey}, GLFW_KEY_1) == generictoggle1);
	CHECK(keyboard.pressed({shiftKey}, GLFW_KEY_A) == nearestcarcouplingincrease);
	CHECK(keyboard.pressed({shiftKey}, GLFW_KEY_U) == cabchangeforward);
	// the keys that stay where they were
	CHECK(keyboard.pressed({}, GLFW_KEY_D) == reverserincrease);
	CHECK(keyboard.pressed({}, GLFW_KEY_SPACE) == alerteracknowledge);
	CHECK(keyboard.pressed({}, GLFW_KEY_A) == hornlowactivate);
	// the preset leaves Shift+digit to the events of the scenery
	CHECK(keyboard.pressed({shiftKey}, GLFW_KEY_0) == eventkey0);
	CHECK(keyboard.pressed({shiftKey}, GLFW_KEY_1) == eventkey1);
	CHECK(keyboard.pressed({shiftKey}, GLFW_KEY_9) == eventkey9);
}

TEST_CASE("keyboard bindings: saved and read back, they are the same, entries without a description too")
{
	ScratchFolder const folder{"keyboard_bindings_save"};
	auto const file{folder.path / "eu07_input-keyboard.ini"};
	std::filesystem::copy_file(EU07_GAME_DATA "/eu07_input-keyboard-macbook.ini", file);

	PresetKeyboard saved{file.generic_string()};
	REQUIRE(saved.loaded);
	// every other entry without a description, the first one among them
	bool clear{true};
	for (auto &[command, setup] : saved.bindings())
	{
		if (clear)
		{
			std::get<std::string>(setup).clear();
		}
		clear = !clear;
	}
	saved.dump_bindings();

	PresetKeyboard readBack{file.generic_string()};
	CHECK(readBack.loaded);
	CHECK(std::filesystem::exists(file));
	CHECK_FALSE(std::filesystem::exists(folder.path / "eu07_input-keyboard.ini.tmp"));
	CHECK(readBack.bindings() == saved.bindings());
}
