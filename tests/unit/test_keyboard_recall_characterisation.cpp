#include "stdafx.h"
#include "doctest.h"
#include "scratch.h"
#include "input/driverkeyboardinput.h"
#include "input/eventkeys.h"
#include "logcapture.h"
#include "utilities/Globals.h"

#include <cstdint>
#include <filesystem>
#include <format>
#include <fstream>
#include <random>
#include <string>
#include <string_view>
#include <system_error>
#include <vector>

// characterisation of keyboard_input::recall_bindings( path ) (input/keyboardinput.cpp): a file of bindings read over the ones of the
// code. Lines drawn from the commands, the modifiers, the keys the game knows and the ones it doesn't, the "//" which starts the
// description of a binding, and from the words of it; what the reading leaves in the bindings, in the set of the commands the file
// lists and in the log is read into a text, and the text of all of them is kept as a hash, taken before the function was split up

namespace
{

class RecallKeyboard : public driverkeyboard_input
{
  public:
	// the answer of the reading and everything it leaves behind, as a text
	std::string read(std::string const &path, bool const WithDefaults)
	{
		if (WithDefaults)
		{
			default_bindings();
			// the event keys came after the hash below was taken
			std::erase_if(m_bindingsetups, [](auto const &Setup) { return input::event_key(Setup.first).has_value(); });
		}
		test::log_capture const capture;
		auto const answer{recall_bindings(path)};
		std::string text{answer ? "read\n" : "refused\n"};
		for (auto const &[command, binding] : bindings())
		{
			text += std::format("binding {} {} [{}]\n", static_cast<int>(command), std::get<int>(binding), std::get<std::string>(binding));
		}
		for (auto const command : m_recalled)
		{
			text += std::format("recalled {}\n", static_cast<int>(command));
		}
		for (auto const &line : capture.lines())
		{
			text += std::format("log {}\n", line);
		}
		text += std::format("file {}\n", bindingsFile == path ? "kept" : "other");
		return text;
	}
};

// the keyboard with its bindings in use, as the driver mode has it
class BoundKeyboard : public driverkeyboard_input
{
  public:
	explicit BoundKeyboard(std::string const &path)
	{
		driverkeyboard_input::default_bindings();
		recall_bindings(path);
		bind();
	}

	// the camera is moved by the movement
	bool moves(user_command const Movement) const { return is_movement_held(binding(Movement)); }
	// Shift or Ctrl makes the movement forward or back faster
	bool faster(int const Modifier) const { return speeds_up(Modifier, {binding(user_command::moveforward), binding(user_command::moveback)}); }
};

// the modifiers as the driver mode tells of them, put back as they were
class HeldModifiers
{
  public:
	HeldModifiers(bool const Shift, bool const Ctrl)
	{
		Global.shiftState = Shift;
		Global.ctrlState = Ctrl;
	}
	HeldModifiers(HeldModifiers const &) = delete;
	HeldModifiers &operator=(HeldModifiers const &) = delete;
	~HeldModifiers()
	{
		Global.shiftState = shift;
		Global.ctrlState = ctrl;
	}

  private:
	bool const shift{Global.shiftState};
	bool const ctrl{Global.ctrlState};
};

struct ScratchFile
{
	explicit ScratchFile(std::string_view const name) : path(test::scratch_path(name))
	{
		std::error_code ignored;
		std::filesystem::create_directories(path.parent_path(), ignored);
	}
	ScratchFile(ScratchFile const &) = delete;
	ScratchFile &operator=(ScratchFile const &) = delete;
	~ScratchFile()
	{
		std::error_code ignored;
		std::filesystem::remove(path, ignored);
	}

	void write(std::string const &text) const
	{
		std::ofstream file{path, std::ios::binary};
		file << text;
	}

	std::filesystem::path const path;
};

int constexpr kShift{keyboard_input::keymodifier::shift};
int constexpr kControl{keyboard_input::keymodifier::control};

std::string name_of(std::size_t const Command)
{
	return simulation::Commands_descriptions[Command].name;
}

// what a file makes of the bindings, from the code's defaults or from none
std::string reading_of(std::string const &Text, bool const WithDefaults = false)
{
	// a name of its own for each process: the cases of this file run in two processes at once when the ranges of the test run
	// part between them, and with one name each read what the other was writing
	static auto const name{std::format("keyboard_recall_{}.ini", std::random_device{}())};
	ScratchFile const file{name};
	file.write(Text);
	RecallKeyboard keyboard;
	return keyboard.read(file.path.string(), WithDefaults);
}

bool has_part(std::string_view const Text, std::string_view const Part)
{
	return Text.find(Part) != std::string_view::npos;
}

std::uint64_t fnv(std::string const &Text, std::uint64_t Hash)
{
	for (auto const c : Text)
	{
		Hash ^= static_cast<unsigned char>(c);
		Hash *= 1099511628211ULL;
	}
	return Hash;
}

std::vector<char const *> const kWords{"shift", "ctrl", "none", "a", "z", "5", "f1", "space", "num_5", "page_up", "bogus", "//", "hello", "world", "shift", "ctrl", "a"};

} // namespace

TEST_CASE("keyboard bindings: a file which isn't there is refused and leaves the bindings as they were")
{
	RecallKeyboard keyboard;
	auto const text{keyboard.read((std::filesystem::path{EU07_UNIT_TESTS_SCRATCH} / "no_such_keyboard_file.ini").string(), true)};
	CHECK(text.starts_with("refused\n"));
	CHECK(has_part(text, "binding "));
	CHECK_FALSE(has_part(text, "recalled "));
	CHECK(has_part(text, "file kept"));
}

TEST_CASE("keyboard bindings: the entries of a file are read as they were")
{
	auto const first{name_of(1)};
	auto const second{name_of(2)};
	auto const third{name_of(3)};
	// modifiers and a key, kept when another key follows in the entry
	auto const modified{reading_of(first + " shift ctrl a\n")};
	CHECK(has_part(modified, std::format("binding 1 {} []", kShift | kControl | GLFW_KEY_A)));
	CHECK(has_part(modified, "recalled 1\n"));
	auto const two_keys{reading_of(second + " ctrl a b\n")};
	CHECK(has_part(two_keys, std::format("binding 2 {} []", kControl | GLFW_KEY_B)));
	// "none" takes the key away
	CHECK(has_part(reading_of(third + " shift a none\n"), "binding 3 0 []"));
	// a description after "//", of several words, and in front of the key
	auto const described{reading_of(first + " a // the first word and the others\n")};
	CHECK(has_part(described, std::format("binding 1 {} [the first word and the others]", GLFW_KEY_A)));
	// a key the game doesn't know is logged, and the entry is kept with what it had
	auto const unknown{reading_of(first + " shift bogus\n")};
	CHECK(has_part(unknown, std::format("binding 1 {} []", kShift)));
	CHECK(has_part(unknown, "log Keyboard binding included unrecognized key, \"bogus\"\n"));
	// a command nobody knows is logged and skipped
	auto const stranger{reading_of("nosuchcommand a\n" + second + " b\n")};
	CHECK(has_part(stranger, "log Keyboard binding defined for unknown command, \"nosuchcommand\"\n"));
	CHECK(has_part(stranger, std::format("binding 2 {} []", GLFW_KEY_B)));
	// a command with no key is not bound, and not recalled
	auto const bare{reading_of(first + "\n")};
	CHECK_FALSE(has_part(bare, "binding "));
	CHECK_FALSE(has_part(bare, "recalled "));
	// over the bindings of the code
	auto const over{reading_of(first + " 5\n", true)};
	CHECK(has_part(over, std::format("binding 1 {} []", GLFW_KEY_5)));
}

TEST_CASE("keyboard bindings: files drawn from the words of an entry are read as they were")
{
	std::mt19937 generator{20261220u}; // NOSONAR(cpp:S2245) seeded on purpose, the test draws the same inputs every run; nothing secret is drawn
	auto const pick = [&generator](std::size_t const Bound) { return static_cast<std::size_t>(generator() % static_cast<unsigned>(Bound)); };
	auto const commands{simulation::Commands_descriptions.size()};
	REQUIRE(commands > 8);
	std::uint64_t hash{14695981039346656037ULL};
	std::size_t refused{0};
	for (int round = 0; round < 400; ++round)
	{
		std::string text;
		for (auto lines = 1 + pick(6); lines > 0; --lines)
		{
			// a command which is one, one which is none, or a blank line
			switch (pick(8))
			{
			case 0: text += "\n"; break;
			case 1: text += "unknowncommand "; break;
			default: text += name_of(pick(commands < 12 ? commands : 12)) + " "; break;
			}
			for (auto words = pick(7); words > 0; --words)
			{
				text += std::string{kWords[pick(kWords.size())]} + " ";
			}
			text += "\n";
		}
		auto const reading{reading_of(text, round % 3 == 0)};
		CAPTURE(text);
		hash = fnv(reading, hash);
		refused += reading.starts_with("refused") ? 1 : 0;
	}
	CHECK(refused == 0);
	CHECK(hash == 17235684289747150433ULL);
}

TEST_CASE("keyboard: a movement bound with a modifier leaves the key to the other commands of it")
{
	using enum user_command;
	ScratchFile const file{"keyboard_movement_modifier.ini"};
	file.write("moveforward shift w\nwaterpumptoggle w\nwaterpumpbreakertoggle ctrl w\n");
	BoundKeyboard keyboard{file.path.string()};

	keyboard.key(GLFW_KEY_W, GLFW_PRESS);
	CHECK(keyboard.command() == waterpumptoggle);
	CHECK_FALSE(keyboard.moves(moveforward));
	keyboard.key(GLFW_KEY_W, GLFW_RELEASE);

	keyboard.key(GLFW_KEY_LEFT_CONTROL, GLFW_PRESS);
	keyboard.key(GLFW_KEY_W, GLFW_PRESS);
	CHECK(keyboard.command() == waterpumpbreakertoggle);
	CHECK_FALSE(keyboard.moves(moveforward));
	keyboard.key(GLFW_KEY_W, GLFW_RELEASE);
	keyboard.key(GLFW_KEY_LEFT_CONTROL, GLFW_RELEASE);

	keyboard.key(GLFW_KEY_LEFT_SHIFT, GLFW_PRESS);
	CHECK(keyboard.key(GLFW_KEY_W, GLFW_PRESS));
	CHECK(keyboard.command() == none);
	CHECK(keyboard.moves(moveforward));
	// held on without Shift it stays the movement
	keyboard.key(GLFW_KEY_LEFT_SHIFT, GLFW_RELEASE);
	CHECK(keyboard.key(GLFW_KEY_W, GLFW_REPEAT));
	CHECK(keyboard.command() == none);
	CHECK(keyboard.moves(moveforward));
	CHECK(keyboard.key(GLFW_KEY_W, GLFW_RELEASE));
	CHECK_FALSE(keyboard.moves(moveforward));
}

TEST_CASE("keyboard: a movement bound without a modifier works with Shift and Ctrl held as well")
{
	using enum user_command;
	ScratchFile const file{"keyboard_movement_bare.ini"};
	file.write("moveforward w\nmoveback shift w\n");
	BoundKeyboard keyboard{file.path.string()};

	keyboard.key(GLFW_KEY_LEFT_CONTROL, GLFW_PRESS);
	CHECK(keyboard.key(GLFW_KEY_W, GLFW_PRESS));
	CHECK(keyboard.moves(moveforward));
	CHECK_FALSE(keyboard.moves(moveback));
	keyboard.key(GLFW_KEY_W, GLFW_RELEASE);
	keyboard.key(GLFW_KEY_LEFT_CONTROL, GLFW_RELEASE);

	// unless another movement is bound with them
	keyboard.key(GLFW_KEY_LEFT_SHIFT, GLFW_PRESS);
	CHECK(keyboard.key(GLFW_KEY_W, GLFW_PRESS));
	CHECK(keyboard.moves(moveback));
	CHECK_FALSE(keyboard.moves(moveforward));
	keyboard.key(GLFW_KEY_W, GLFW_RELEASE);
	keyboard.key(GLFW_KEY_LEFT_SHIFT, GLFW_RELEASE);
}

TEST_CASE("keyboard: a modifier a movement is bound with doesn't make it faster, the other one does")
{
	using enum user_command;
	ScratchFile const file{"keyboard_movement_speed.ini"};
	file.write("moveforward ctrl w\nmoveback s\n");
	BoundKeyboard keyboard{file.path.string()};

	keyboard.key(GLFW_KEY_LEFT_CONTROL, GLFW_PRESS);
	keyboard.key(GLFW_KEY_W, GLFW_PRESS);
	REQUIRE(keyboard.moves(moveforward));
	{
		HeldModifiers const held{false, true};
		CHECK_FALSE(keyboard.faster(kControl));
		CHECK_FALSE(keyboard.faster(kShift));
	}
	{
		HeldModifiers const held{true, true};
		CHECK_FALSE(keyboard.faster(kControl));
		CHECK(keyboard.faster(kShift));
	}
	keyboard.key(GLFW_KEY_W, GLFW_RELEASE);

	// the movement bound without it goes faster, as before
	keyboard.key(GLFW_KEY_S, GLFW_PRESS);
	REQUIRE(keyboard.moves(moveback));
	{
		HeldModifiers const held{false, true};
		CHECK(keyboard.faster(kControl));
	}
	keyboard.key(GLFW_KEY_S, GLFW_RELEASE);
	keyboard.key(GLFW_KEY_LEFT_CONTROL, GLFW_RELEASE);
}
