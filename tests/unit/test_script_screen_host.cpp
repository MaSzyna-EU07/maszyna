#include "stdafx.h"
#include "doctest.h"
#include "scratch.h"

// the script screen host (scripting/scriptscreens.cpp) with the real runtimes: a script reads its input, draws an
// image that goes to the screen's texture, bottom row first, and sends a command; a script stuck in a loop is stopped,
// even when it catches the error; a Lua script can't reach files, the system, precompiled code or the metatables of the
// api; what a call may send, log, read or make is capped. the Lua cases need WITH_LUA, the WebAssembly ones WITH_WASM

#include "scripting/scriptscreens.h"
#include "scripting/scriptscreenprogram.h"
#include "input/command.h"
#include "interfaces/ITexture.h"
#include "utilities/dictionary.h"
#ifdef WITH_LUA
#include "stb/stb_image.h"
#include "stb/stb_image_write.h"
#endif

#include <algorithm>
#include <array>
#include <chrono>
#include <cstddef>
#include <filesystem>
#include <format>
#include <fstream>
#include <functional>
#include <memory>
#include <span>
#include <string>
#include <string_view>
#include <thread>
#include <vector>

// the engine's command queue, which the test build doesn't link: the commands the screens send
// are kept here instead

namespace {

std::vector<std::pair<command_data, std::uint32_t>> &sent_commands() {
	static std::vector<std::pair<command_data, std::uint32_t>> commands;
	return commands;
}

} // namespace

namespace simulation {
command_queue Commands; // NOSONAR the engine's extern global, input/command.h
} // namespace simulation

void command_queue::push(command_data const &Command, uint32_t const Recipient) { // NOSONAR signature from input/command.h
	sent_commands().emplace_back(Command, Recipient);
}

namespace {

// a texture that keeps what was uploaded to it
struct recording_texture : ITexture {
	bool create(bool) override { return true; }
	int get_width() const override { return width; }
	int get_height() const override { return height; }
	size_t get_id() const override { return id; }
	void release() override { /* nothing held */ }
	void make_stub() override { /* nothing held */ }
	std::string_view get_traits() const override { return ""; }
	std::string_view get_name() const override { return "recording"; }
	std::string_view get_type() const override { return "make:"; }
	bool is_stub() const override { return false; }
	bool get_has_alpha() const override { return true; }
	bool get_is_ready() const override { return ready; }
	void set_components_hint(int) override { /* not used */ }
	void make_from_memory(size_t const Width, size_t const Height, const uint8_t *Data) override { update_from_memory(Width, Height, Data); }
	void update_from_memory(size_t const Width, size_t const Height, const uint8_t *Data) override {
		width = static_cast<int>(Width);
		height = static_cast<int>(Height);
		pixels.assign(Data, Data + Width * Height * 4);
		++uploads;
	}

	bool ready{true};
	size_t id{1};
	int width{0};
	int height{0};
	int uploads{0};
	std::vector<std::uint8_t> pixels;
};

// a folder of its own for the scripts of a test, removed with the object. it's made in the build folder of the tests
// (EU07_UNIT_TESTS_SCRATCH, see CMakeLists.txt), not in the system's temporary folder, which anyone can write to. the
// scripts are one level down in it, so a file a test puts next to their folder ("../name") is still inside the folder
// of the test, and is removed with it
class script_folder {
  public:
	explicit script_folder(std::string const &Name)
	    : m_root{test::scratch_path("script_screen_" + Name)}, m_folder{m_root / "scripts"} {
		std::filesystem::remove_all(m_root);
		std::filesystem::create_directories(m_folder);
	}
	~script_folder() {
		std::error_code error;
		std::filesystem::remove_all(m_root, error);
	}
	script_folder(script_folder const &) = delete;
	script_folder &operator=(script_folder const &) = delete;

	// writes the file, returns its path as the game names scripts
	std::string write(std::filesystem::path const &Name, std::span<std::uint8_t const> const Bytes) const {
		auto const path{m_folder / Name};
		std::filesystem::create_directories(path.parent_path());
		std::ofstream file{path, std::ios::binary};
		file.write(reinterpret_cast<char const *>(Bytes.data()), static_cast<std::streamsize>(Bytes.size()));
		return path.generic_string();
	}
	std::string write(std::string const &Name, std::string_view const Text) const {
		return write(Name, std::span{reinterpret_cast<std::uint8_t const *>(Text.data()), Text.size()});
	}

  private:
	std::filesystem::path m_root; // the folder of the test
	std::filesystem::path m_folder; // the folder of its scripts
};

// runs frames until the condition holds, or gives up after a few seconds
template <typename Condition_> bool run_until(script_screen_queue &Queue, Condition_ const &Condition) {
	auto const deadline{std::chrono::steady_clock::now() + std::chrono::seconds(20)};
	while (std::chrono::steady_clock::now() < deadline) {
		Queue.update();
		if (Condition()) {
			return true;
		}
		std::this_thread::sleep_for(std::chrono::milliseconds(5));
	}
	return false;
}

std::shared_ptr<dictionary_source> speed(double const Value) {
	auto input{std::make_shared<dictionary_source>()};
	input->insert("speed", Value);
	return input;
}

script_screen_queue::screen_request request(script_language const Language, std::string const &Script, std::string const &Key, ITexture *Texture,
                                            script_screen_kind const Kind = script_screen_kind::cab) {
	return {.kind = Kind, .language = Language, .script = Script, .key = Key, .texture = Texture, .frames = 0};
}

// submits a refresh as soon as the screen is due
void refresh(script_screen_queue &Queue, std::shared_ptr<script_screen> const &Screen, std::shared_ptr<dictionary_source> Input, std::uint32_t const Vehicle) {
	REQUIRE(run_until(Queue, [&Queue, &Screen] { return Queue.due(*Screen); }));
	Queue.submit(Screen, std::move(Input), Vehicle);
}

// runs frames for a while: long enough for the worker to load and run a screen that was submitted
void run_frames(script_screen_queue &Queue) {
	for (int frame = 0; frame < 40; ++frame) {
		Queue.update();
		std::this_thread::sleep_for(std::chrono::milliseconds(5));
	}
}

// the limits of the sandbox (scripting/scriptscreenprogram.h), as the tests expect them
constexpr std::size_t commands_per_call{64};
constexpr std::size_t log_lines_per_call{32};
constexpr std::size_t log_line_length{1024};
constexpr std::size_t screen_file_size{16 * 1024 * 1024};

} // namespace

// the lines logged while the object lives, kept by the engine stubs (engine_stubs.cpp)
void unit_tests_log_capture(bool Enabled);
std::vector<std::string> unit_tests_logged_lines();

namespace {

class log_capture {
  public:
	log_capture() { unit_tests_log_capture(true); }
	~log_capture() { unit_tests_log_capture(false); }
	log_capture(log_capture const &) = delete;
	log_capture &operator=(log_capture const &) = delete;

	// the lines logged so far with the text in them
	std::vector<std::string> lines_with(std::string_view const Text) const {
		std::vector<std::string> result;
		for (auto &line : unit_tests_logged_lines()) {
			if (line.find(Text) != std::string::npos) {
				result.push_back(std::move(line));
			}
		}
		return result;
	}
};

} // namespace

TEST_CASE("script screens: a language that doesn't run gets no screens") {
	script_screen_queue queue;
	// not started
	CHECK_FALSE(queue.runs(script_language::lua));
	CHECK(queue.acquire(request(script_language::lua, "x.lua", "x", nullptr)) == nullptr);
}

TEST_CASE("script screens: the language of a script is told by its extension") {
	CHECK(script_language_of("scripts/led_111a20.lua") == script_language::lua);
	CHECK(script_language_of("dynamic/pkp/x/ekran.wasm") == script_language::wasm);
	CHECK_FALSE(script_language_of("scripts/led_111a20").has_value());
}

#ifdef WITH_WASM

namespace {

// the modules, encoded by hand. "paint": a 2x2 screen in the colour 0xFF0000vv, vv being the input value
// "speed", which sends the command "etcsdmi" with the parameters (vv, 7):
//   (import "eu07" "get_float" (func $get_float (param i32 i32) (result f64)))
//   (import "eu07" "command" (func $command (param i32 i32 i32 i32)))
//   (memory (export "memory") 1)
//   (data (i32.const 0) "speed") (data (i32.const 16) "etcsdmi")
//   (func (export "screen_width") (result i32) i32.const 2)
//   (func (export "screen_height") (result i32) i32.const 2)
//   (func (export "screen_render") (result i32) (local $v i32)
//     (local.set $v (i32.trunc_f64_s (call $get_float (i32.const 0) (i32.const 5))))
//     (i32.store (i32.const 1024) (i32.or (local.get $v) (i32.const 0xFF000000))) ... the same at 1028, 1032, 1036
//     (call $command (i32.const 16) (i32.const 7) (local.get $v) (i32.const 7))
//     (i32.const 1024))
constexpr std::array<std::uint8_t, 254> paint_module{
	0x00, 0x61, 0x73, 0x6d, 0x01, 0x00, 0x00, 0x00, 0x01, 0x12, 0x03, 0x60, 0x02, 0x7f, 0x7f, 0x01,
	0x7c, 0x60, 0x04, 0x7f, 0x7f, 0x7f, 0x7f, 0x00, 0x60, 0x00, 0x01, 0x7f, 0x02, 0x21, 0x02, 0x04,
	0x65, 0x75, 0x30, 0x37, 0x09, 0x67, 0x65, 0x74, 0x5f, 0x66, 0x6c, 0x6f, 0x61, 0x74, 0x00, 0x00,
	0x04, 0x65, 0x75, 0x30, 0x37, 0x07, 0x63, 0x6f, 0x6d, 0x6d, 0x61, 0x6e, 0x64, 0x00, 0x01, 0x03,
	0x04, 0x03, 0x02, 0x02, 0x02, 0x05, 0x03, 0x01, 0x00, 0x01, 0x07, 0x39, 0x04, 0x06, 0x6d, 0x65,
	0x6d, 0x6f, 0x72, 0x79, 0x02, 0x00, 0x0c, 0x73, 0x63, 0x72, 0x65, 0x65, 0x6e, 0x5f, 0x77, 0x69,
	0x64, 0x74, 0x68, 0x00, 0x02, 0x0d, 0x73, 0x63, 0x72, 0x65, 0x65, 0x6e, 0x5f, 0x68, 0x65, 0x69,
	0x67, 0x68, 0x74, 0x00, 0x03, 0x0d, 0x73, 0x63, 0x72, 0x65, 0x65, 0x6e, 0x5f, 0x72, 0x65, 0x6e,
	0x64, 0x65, 0x72, 0x00, 0x04, 0x0a, 0x5e, 0x03, 0x04, 0x00, 0x41, 0x02, 0x0b, 0x04, 0x00, 0x41,
	0x02, 0x0b, 0x52, 0x01, 0x01, 0x7f, 0x41, 0x00, 0x41, 0x05, 0x10, 0x00, 0xaa, 0x21, 0x00, 0x41,
	0x80, 0x08, 0x20, 0x00, 0x41, 0x80, 0x80, 0x80, 0x78, 0x72, 0x36, 0x02, 0x00, 0x41, 0x84, 0x08,
	0x20, 0x00, 0x41, 0x80, 0x80, 0x80, 0x78, 0x72, 0x36, 0x02, 0x00, 0x41, 0x88, 0x08, 0x20, 0x00,
	0x41, 0x80, 0x80, 0x80, 0x78, 0x72, 0x36, 0x02, 0x00, 0x41, 0x8c, 0x08, 0x20, 0x00, 0x41, 0x80,
	0x80, 0x80, 0x78, 0x72, 0x36, 0x02, 0x00, 0x41, 0x10, 0x41, 0x07, 0x20, 0x00, 0x41, 0x07, 0x10,
	0x01, 0x41, 0x80, 0x08, 0x0b, 0x0b, 0x17, 0x02, 0x00, 0x41, 0x00, 0x0b, 0x05, 0x73, 0x70, 0x65,
	0x65, 0x64, 0x00, 0x41, 0x10, 0x0b, 0x07, 0x65, 0x74, 0x63, 0x73, 0x64, 0x6d, 0x69};

// "spin": exports the same functions as "paint", but screen_render never returns: (loop $l (br $l))
constexpr std::array<std::uint8_t, 108> spin_module{
	0x00, 0x61, 0x73, 0x6d, 0x01, 0x00, 0x00, 0x00, 0x01, 0x05, 0x01, 0x60, 0x00, 0x01, 0x7f, 0x03,
	0x04, 0x03, 0x00, 0x00, 0x00, 0x05, 0x03, 0x01, 0x00, 0x01, 0x07, 0x39, 0x04, 0x06, 0x6d, 0x65,
	0x6d, 0x6f, 0x72, 0x79, 0x02, 0x00, 0x0c, 0x73, 0x63, 0x72, 0x65, 0x65, 0x6e, 0x5f, 0x77, 0x69,
	0x64, 0x74, 0x68, 0x00, 0x00, 0x0d, 0x73, 0x63, 0x72, 0x65, 0x65, 0x6e, 0x5f, 0x68, 0x65, 0x69,
	0x67, 0x68, 0x74, 0x00, 0x01, 0x0d, 0x73, 0x63, 0x72, 0x65, 0x65, 0x6e, 0x5f, 0x72, 0x65, 0x6e,
	0x64, 0x65, 0x72, 0x00, 0x02, 0x0a, 0x15, 0x03, 0x04, 0x00, 0x41, 0x02, 0x0b, 0x04, 0x00, 0x41,
	0x02, 0x0b, 0x09, 0x00, 0x03, 0x40, 0x0c, 0x00, 0x0b, 0x41, 0x00, 0x0b};

// "flood": screen_render sends the command "etcsdmi" 1000 times (with the parameters (i, 0)), then logs a line of
// 4000 'a' 100 times, and returns 0:
//   (import "eu07" "command" (func $command (param i32 i32 i32 i32)))
//   (import "eu07" "log" (func $log (param i32 i32)))
//   (memory (export "memory") 1)
//   (data (i32.const 0) "etcsdmi")
//   (func (export "screen_width") (result i32) i32.const 2)
//   (func (export "screen_height") (result i32) i32.const 2)
//   (func (export "screen_render") (result i32) (local $i i32)
//     ;; for i in 0..1000: (call $command (i32.const 0) (i32.const 7) (local.get $i) (i32.const 0))
//     ;; for i in 0..4000: (i32.store8 (i32.add (local.get $i) (i32.const 64)) (i32.const 97))
//     ;; for i in 0..100: (call $log (i32.const 64) (i32.const 4000))
//     (i32.const 0))
constexpr std::array<std::uint8_t, 273> flood_module{
	0x00, 0x61, 0x73, 0x6d, 0x01, 0x00, 0x00, 0x00, 0x01, 0x11, 0x03, 0x60, 0x04, 0x7f, 0x7f, 0x7f,
	0x7f, 0x00, 0x60, 0x02, 0x7f, 0x7f, 0x00, 0x60, 0x00, 0x01, 0x7f, 0x02, 0x1b, 0x02, 0x04, 0x65,
	0x75, 0x30, 0x37, 0x07, 0x63, 0x6f, 0x6d, 0x6d, 0x61, 0x6e, 0x64, 0x00, 0x00, 0x04, 0x65, 0x75,
	0x30, 0x37, 0x03, 0x6c, 0x6f, 0x67, 0x00, 0x01, 0x03, 0x04, 0x03, 0x02, 0x02, 0x02, 0x05, 0x03,
	0x01, 0x00, 0x01, 0x07, 0x39, 0x04, 0x06, 0x6d, 0x65, 0x6d, 0x6f, 0x72, 0x79, 0x02, 0x00, 0x0c,
	0x73, 0x63, 0x72, 0x65, 0x65, 0x6e, 0x5f, 0x77, 0x69, 0x64, 0x74, 0x68, 0x00, 0x02, 0x0d, 0x73,
	0x63, 0x72, 0x65, 0x65, 0x6e, 0x5f, 0x68, 0x65, 0x69, 0x67, 0x68, 0x74, 0x00, 0x03, 0x0d, 0x73,
	0x63, 0x72, 0x65, 0x65, 0x6e, 0x5f, 0x72, 0x65, 0x6e, 0x64, 0x65, 0x72, 0x00, 0x04, 0x0a, 0x81,
	0x01, 0x03, 0x04, 0x00, 0x41, 0x02, 0x0b, 0x04, 0x00, 0x41, 0x02, 0x0b, 0x75, 0x01, 0x01, 0x7f,
	0x41, 0x00, 0x21, 0x00, 0x02, 0x40, 0x03, 0x40, 0x20, 0x00, 0x41, 0xe8, 0x07, 0x4e, 0x0d, 0x01,
	0x41, 0x00, 0x41, 0x07, 0x20, 0x00, 0x41, 0x00, 0x10, 0x00, 0x20, 0x00, 0x41, 0x01, 0x6a, 0x21,
	0x00, 0x0c, 0x00, 0x0b, 0x0b, 0x41, 0x00, 0x21, 0x00, 0x02, 0x40, 0x03, 0x40, 0x20, 0x00, 0x41,
	0xa0, 0x1f, 0x4e, 0x0d, 0x01, 0x20, 0x00, 0x41, 0xc0, 0x00, 0x6a, 0x41, 0xe1, 0x00, 0x3a, 0x00,
	0x00, 0x20, 0x00, 0x41, 0x01, 0x6a, 0x21, 0x00, 0x0c, 0x00, 0x0b, 0x0b, 0x41, 0x00, 0x21, 0x00,
	0x02, 0x40, 0x03, 0x40, 0x20, 0x00, 0x41, 0xe4, 0x00, 0x4e, 0x0d, 0x01, 0x41, 0xc0, 0x00, 0x41,
	0xa0, 0x1f, 0x10, 0x01, 0x20, 0x00, 0x41, 0x01, 0x6a, 0x21, 0x00, 0x0c, 0x00, 0x0b, 0x0b, 0x41,
	0x00, 0x0b, 0x0b, 0x0d, 0x01, 0x00, 0x41, 0x00, 0x0b, 0x07, 0x65, 0x74, 0x63, 0x73, 0x64, 0x6d,
	0x69};

// "reader": screen_render reads a file in a loop: (loop $l (drop (call $file_read (i32.const 0) (i32.const 1)
// (i32.const 0) (i32.const 0))) (br $l)), with "x" at 0
constexpr std::array<std::uint8_t, 156> reader_module{
	0x00, 0x61, 0x73, 0x6d, 0x01, 0x00, 0x00, 0x00, 0x01, 0x0d, 0x02, 0x60, 0x04, 0x7f, 0x7f, 0x7f,
	0x7f, 0x01, 0x7f, 0x60, 0x00, 0x01, 0x7f, 0x02, 0x12, 0x01, 0x04, 0x65, 0x75, 0x30, 0x37, 0x09,
	0x66, 0x69, 0x6c, 0x65, 0x5f, 0x72, 0x65, 0x61, 0x64, 0x00, 0x00, 0x03, 0x04, 0x03, 0x01, 0x01,
	0x01, 0x05, 0x03, 0x01, 0x00, 0x01, 0x07, 0x39, 0x04, 0x06, 0x6d, 0x65, 0x6d, 0x6f, 0x72, 0x79,
	0x02, 0x00, 0x0c, 0x73, 0x63, 0x72, 0x65, 0x65, 0x6e, 0x5f, 0x77, 0x69, 0x64, 0x74, 0x68, 0x00,
	0x01, 0x0d, 0x73, 0x63, 0x72, 0x65, 0x65, 0x6e, 0x5f, 0x68, 0x65, 0x69, 0x67, 0x68, 0x74, 0x00,
	0x02, 0x0d, 0x73, 0x63, 0x72, 0x65, 0x65, 0x6e, 0x5f, 0x72, 0x65, 0x6e, 0x64, 0x65, 0x72, 0x00,
	0x03, 0x0a, 0x20, 0x03, 0x04, 0x00, 0x41, 0x02, 0x0b, 0x04, 0x00, 0x41, 0x02, 0x0b, 0x14, 0x00,
	0x03, 0x40, 0x41, 0x00, 0x41, 0x01, 0x41, 0x00, 0x41, 0x00, 0x10, 0x00, 0x1a, 0x0c, 0x00, 0x0b,
	0x41, 0x00, 0x0b, 0x0b, 0x07, 0x01, 0x00, 0x41, 0x00, 0x0b, 0x01, 0x78};

// "large": screen_render returns 0, but the memory starts with 2049 pages, one over the 128 MB of a screen
constexpr std::array<std::uint8_t, 104> large_memory_module{
	0x00, 0x61, 0x73, 0x6d, 0x01, 0x00, 0x00, 0x00, 0x01, 0x05, 0x01, 0x60, 0x00, 0x01, 0x7f, 0x03,
	0x04, 0x03, 0x00, 0x00, 0x00, 0x05, 0x04, 0x01, 0x00, 0x81, 0x10, 0x07, 0x39, 0x04, 0x06, 0x6d,
	0x65, 0x6d, 0x6f, 0x72, 0x79, 0x02, 0x00, 0x0c, 0x73, 0x63, 0x72, 0x65, 0x65, 0x6e, 0x5f, 0x77,
	0x69, 0x64, 0x74, 0x68, 0x00, 0x00, 0x0d, 0x73, 0x63, 0x72, 0x65, 0x65, 0x6e, 0x5f, 0x68, 0x65,
	0x69, 0x67, 0x68, 0x74, 0x00, 0x01, 0x0d, 0x73, 0x63, 0x72, 0x65, 0x65, 0x6e, 0x5f, 0x72, 0x65,
	0x6e, 0x64, 0x65, 0x72, 0x00, 0x02, 0x0a, 0x10, 0x03, 0x04, 0x00, 0x41, 0x02, 0x0b, 0x04, 0x00,
	0x41, 0x02, 0x0b, 0x04, 0x00, 0x41, 0x00, 0x0b};

} // namespace

TEST_CASE("wasm screens: a cab screen draws from its input and sends commands to its vehicle") {
	sent_commands().clear();
	script_folder const folder{"wasm_paint"};
	auto const module_path{folder.write("paint.wasm", paint_module)};
	script_screen_queue queue;
	REQUIRE(queue.init());
	REQUIRE(queue.runs(script_language::wasm));

	recording_texture texture;
	auto const screen{queue.acquire(request(script_language::wasm, module_path, "cab", &texture))};
	REQUIRE(screen != nullptr);
	// the same key, the same screen
	CHECK(queue.acquire(request(script_language::wasm, module_path, "cab", &texture)) == screen);

	refresh(queue, screen, speed(5.0), 42);
	REQUIRE(run_until(queue, [&texture] { return texture.uploads > 0 && false == sent_commands().empty(); }));

	CHECK(texture.width == 2);
	CHECK(texture.height == 2);
	REQUIRE(texture.pixels.size() == 16);
	std::array<std::uint8_t, 4> const expected{0x05, 0x00, 0x00, 0xFF};
	for (std::size_t pixel = 0; pixel < 4; ++pixel) {
		CAPTURE(pixel);
		CHECK(std::equal(expected.begin(), expected.end(), texture.pixels.begin() + static_cast<std::ptrdiff_t>(pixel * 4)));
	}

	REQUIRE(sent_commands().size() == 1);
	auto const &[command, recipient]{sent_commands().front()};
	CHECK(command.command == user_command::etcsdmi);
	CHECK(command.param1 == 5.0);
	CHECK(command.param2 == 7.0);
	CHECK(recipient == (static_cast<std::uint32_t>(command_target::vehicle) | 42u));

	queue.exit();
}

TEST_CASE("wasm screens: the image goes up again when the texture is made anew, and waits while it isn't there") {
	sent_commands().clear();
	script_folder const folder{"wasm_reupload"};
	auto const module_path{folder.write("paint.wasm", paint_module)};
	script_screen_queue queue;
	REQUIRE(queue.init());

	recording_texture texture;
	texture.ready = false;
	auto const screen{queue.acquire(request(script_language::wasm, module_path, "cab", &texture))};
	refresh(queue, screen, speed(9.0), 1);
	REQUIRE(run_until(queue, [] { return false == sent_commands().empty(); }));
	queue.update();
	CHECK(texture.uploads == 0);

	texture.ready = true;
	queue.update();
	CHECK(texture.uploads == 1);
	queue.update();
	CHECK(texture.uploads == 1);

	// released and made again: a new gl texture
	texture.id = 2;
	queue.update();
	CHECK(texture.uploads == 2);

	queue.exit();
}

TEST_CASE("wasm screens: a screen outside the cab draws, but its commands are dropped") {
	sent_commands().clear();
	script_folder const folder{"wasm_sign"};
	auto const module_path{folder.write("paint.wasm", paint_module)};
	script_screen_queue queue;
	REQUIRE(queue.init());

	recording_texture texture;
	auto const screen{queue.acquire(request(script_language::wasm, module_path, "sign", &texture, script_screen_kind::external))};
	refresh(queue, screen, speed(3.0), 0);
	REQUIRE(run_until(queue, [&texture] { return texture.uploads > 0; }));
	queue.update();
	CHECK(sent_commands().empty());

	queue.exit();
}

TEST_CASE("wasm screens: a screen stuck in a loop is stopped, and the others keep working") {
	script_folder const folder{"wasm_spin"};
	auto const spinning{folder.write("spin.wasm", spin_module)};
	auto const painting{folder.write("paint.wasm", paint_module)};
	script_screen_queue queue;
	REQUIRE(queue.init());

	recording_texture stuck;
	recording_texture working;
	auto const first{queue.acquire(request(script_language::wasm, spinning, "spin", &stuck))};
	auto const second{queue.acquire(request(script_language::wasm, painting, "paint", &working))};
	refresh(queue, first, speed(1.0), 1);
	refresh(queue, second, speed(2.0), 1);

	REQUIRE(run_until(queue, [&working] { return working.uploads > 0; }));
	CHECK(stuck.uploads == 0);
	// the stuck screen ran first, into the instruction limit, and isn't due any more
	CHECK_FALSE(queue.due(*first));

	queue.exit();
}

TEST_CASE("wasm screens: the work of the native functions in one call has a limit") {
	log_capture const log;
	script_folder const folder{"wasm_reader"};
	auto const reading{folder.write("reader.wasm", reader_module)};
	script_screen_queue queue;
	REQUIRE(queue.init());

	recording_texture texture;
	auto const screen{queue.acquire(request(script_language::wasm, reading, "reader", &texture))};
	refresh(queue, screen, speed(0.0), 1);
	CHECK(run_until(queue, [&log] { return false == log.lines_with("too much work of the native functions").empty(); }));
	run_frames(queue);
	CHECK_FALSE(queue.due(*screen));
	queue.exit();
}

TEST_CASE("wasm screens: a module over the limit of the memory isn't loaded") {
	log_capture const log;
	script_folder const folder{"wasm_large_memory"};
	auto const large{folder.write("large.wasm", large_memory_module)};
	script_screen_queue queue;
	REQUIRE(queue.init());

	recording_texture texture;
	auto const screen{queue.acquire(request(script_language::wasm, large, "large", &texture))};
	refresh(queue, screen, speed(0.0), 1);
	CHECK(run_until(queue, [&log] { return false == log.lines_with("2049 pages of memory").empty(); }));
	run_frames(queue);
	CHECK_FALSE(queue.due(*screen));
	queue.exit();
}

TEST_CASE("wasm screens: the screens outlive the queue without harm") {
	script_folder const folder{"wasm_outlive"};
	auto const module_path{folder.write("paint.wasm", paint_module)};
	std::shared_ptr<script_screen> screen;
	recording_texture texture;
	{
		script_screen_queue queue;
		REQUIRE(queue.init());
		screen = queue.acquire(request(script_language::wasm, module_path, "cab", &texture));
		refresh(queue, screen, speed(4.0), 1);
		REQUIRE(run_until(queue, [&texture] { return texture.uploads > 0; }));
	}
	// the queue and the runtime are gone, the vehicle still holds its screen
	CHECK(screen != nullptr);
	screen.reset();
}

TEST_CASE("wasm screens: refreshes queued while the worker takes the earlier ones all run") {
	// the main thread queues refreshes while the worker takes them off the queue: both have to hold the lock of the
	// queue throughout (MSZ-A997Q-C5M8D, the worker took an empty refresh off a queue changed under it)
	sent_commands().clear();
	script_folder const folder{"wasm_busy"};
	auto const module_path{folder.write("paint.wasm", paint_module)};
	script_screen_queue queue;
	REQUIRE(queue.init());

	std::array<recording_texture, 32> textures;
	std::vector<std::shared_ptr<script_screen>> screens;
	for (std::size_t idx = 0; idx < textures.size(); ++idx) {
		screens.push_back(queue.acquire(request(script_language::wasm, module_path, std::format("busy{}", idx), &textures[idx])));
		REQUIRE(screens.back() != nullptr);
	}
	for (int round = 0; round < 20000; ++round) {
		for (auto const &screen : screens) {
			queue.submit(screen, speed(1.0), 1);
		}
		if (round % 100 == 0) {
			queue.update();
		}
	}
	CHECK(run_until(queue, [&textures] { return std::ranges::all_of(textures, [](recording_texture const &Texture) { return Texture.uploads > 0; }); }));
	queue.exit();
	sent_commands().clear();
}

TEST_CASE("wasm screens: the commands and the log lines of one call are capped") {
	sent_commands().clear();
	log_capture const log;
	script_folder const folder{"wasm_flood"};
	auto const modulePath{folder.write("flood.wasm", flood_module)};
	script_screen_queue queue;
	REQUIRE(queue.init());

	recording_texture texture;
	auto const screen{queue.acquire(request(script_language::wasm, modulePath, "flood", &texture))};
	refresh(queue, screen, speed(0.0), 3);
	REQUIRE(run_until(queue, [] { return false == sent_commands().empty(); }));
	queue.update();
	// the first ones go, the rest is dropped
	CHECK(sent_commands().size() == commands_per_call);
	CHECK(sent_commands().back().first.param1 == static_cast<double>(commands_per_call - 1));

	auto const lines{log.lines_with("aaaaaaaaaa")};
	REQUIRE(false == lines.empty());
	CHECK(lines.size() <= log_lines_per_call);
	auto const longest{std::ranges::max(lines, {}, [](std::string_view const Line) { return Line.size(); })};
	CHECK(longest.size() < modulePath.size() + log_line_length + 100);
	queue.exit();
}

TEST_CASE("wasm screens: a module larger than the limit isn't loaded") {
	// the screen of "paint", with a custom section that makes the file larger than a screen may read
	std::vector<std::uint8_t> bytes(paint_module.begin(), paint_module.end());
	auto const payload{screen_file_size};
	auto size{static_cast<std::uint32_t>(payload + 2)}; // the name: its length and one letter
	bytes.push_back(0x00);
	do {
		auto const low{static_cast<std::uint8_t>(size & 0x7f)};
		size >>= 7;
		bytes.push_back(size != 0 ? std::to_integer<std::uint8_t>(std::byte{low} | std::byte{0x80}) : low);
	} while (size != 0);
	bytes.push_back(0x01);
	bytes.push_back('x');
	bytes.resize(bytes.size() + payload, 0);

	script_folder const folder{"wasm_large"};
	auto const modulePath{folder.write("large.wasm", bytes)};
	script_screen_queue queue;
	REQUIRE(queue.init());

	recording_texture texture;
	auto const screen{queue.acquire(request(script_language::wasm, modulePath, "large", &texture))};
	refresh(queue, screen, speed(1.0), 1);
	run_frames(queue);
	CHECK_FALSE(queue.due(*screen));
	CHECK(texture.uploads == 0);
	queue.exit();
}

#endif

#ifdef WITH_LUA

namespace {

// the game's texture loader turns every image stb_image reads bottom row first (model/Texture.cpp); for the length of
// a test, the same here
class images_flipped_as_in_the_game {
  public:
	images_flipped_as_in_the_game() { stbi_set_flip_vertically_on_load(1); }
	~images_flipped_as_in_the_game() { stbi_set_flip_vertically_on_load(0); }
	images_flipped_as_in_the_game(images_flipped_as_in_the_game const &) = delete;
	images_flipped_as_in_the_game &operator=(images_flipped_as_in_the_game const &) = delete;
};

// a 2x2 screen in the colour (speed, 0, 0), sending the command "etcsdmi" with (speed, 7)
constexpr std::string_view paint_script{R"(
local screen = {}
function screen.render(state)
	eu07.command("etcsdmi", state.speed, 7)
	return eu07.image(2, 2, { state.speed, 0, 0 })
end
return screen
)"};

// 1x2: a red row above a green one
constexpr std::string_view rows_script{R"(
return {
	render = function(state)
		local image = eu07.image(1, 2, { 0, 0, 0 })
		image:set(0, 0, { 255, 0, 0 })
		image:set(0, 1, { 0, 255, 0 })
		return image
	end
}
)"};

// 1x1, white when nothing of the world outside the sandbox is reachable, black otherwise
constexpr std::string_view sandbox_script{R"(
local reachable = io or os or ffi or debug or package or require or load or loadstring or dofile or loadfile or string.dump or jit
local escapes = eu07.read_file("../outside.txt") or eu07.read_file("/etc/hosts") or eu07.read_file("c:/windows/win.ini")
local inside = eu07.read_file("data/inside.txt")
local ok = not reachable and not escapes and inside == "inside"
return {
	render = function(state)
		return eu07.image(1, 1, ok and { 255, 255, 255 } or { 0, 0, 0 })
	end
}
)"};

// never returns from render
constexpr std::string_view spin_script{R"(
return { render = function(state) while true do end end }
)"};

// draws once, then reports nothing new
constexpr std::string_view once_script{R"(
local drawn = false
return {
	render = function(state)
		if drawn then return nil end
		drawn = true
		return eu07.image(1, 1, { 1, 2, 3 })
	end
}
)"};

// uses a helper script and a font next to it
constexpr std::string_view include_script{R"(
local helper = eu07.include("helper.lua")
local font = eu07.font("font/test")
return {
	render = function(state)
		local image = eu07.image(8, 2, { 0, 0, 0 })
		local x = image:draw_text(font, 0, 0, helper.text, { 255, 0, 0 })
		image:set(7, 1, { x, font:text_width("ab"), font:height() })
		return image
	end
}
)"};

constexpr std::string_view helper_script{R"(
return { text = "ab" }
)"};

// a font of two glyphs a column apart: "a" two columns wide, lit in its top row, "b" one column, lit in both rows.
// written as a .png by stb_image_write, the way the game's fonts are
std::vector<std::uint8_t> test_font_png() {
	constexpr int width{4};
	constexpr int height{2};
	std::array<std::uint8_t, width * height * 4> pixels{};
	pixels.fill(255);
	auto const lit{[&pixels](int const X, int const Y) { pixels[(Y * width + X) * 4] = 0; }};
	lit(0, 0);
	lit(1, 0);
	lit(3, 0);
	lit(3, 1);
	std::vector<std::uint8_t> result;
	auto const append{[](void *Target, void *Data, int const Size) {
		auto *bytes{static_cast<std::uint8_t const *>(Data)};
		static_cast<std::vector<std::uint8_t> *>(Target)->insert(static_cast<std::vector<std::uint8_t> *>(Target)->end(), bytes, bytes + Size);
	}};
	stbi_write_png_to_func(append, &result, width, height, 4, pixels.data(), width * 4);
	return result;
}

} // namespace

TEST_CASE("lua screens: a cab screen draws from its input and sends commands to its vehicle") {
	sent_commands().clear();
	script_folder const folder{"lua_paint"};
	auto const script{folder.write("paint.lua", paint_script)};
	script_screen_queue queue;
	REQUIRE(queue.init());
	REQUIRE(queue.runs(script_language::lua));

	recording_texture texture;
	auto const screen{queue.acquire(request(script_language::lua, script, "cab", &texture))};
	REQUIRE(screen != nullptr);
	refresh(queue, screen, speed(5.0), 42);
	REQUIRE(run_until(queue, [&texture] { return texture.uploads > 0 && false == sent_commands().empty(); }));

	CHECK(texture.width == 2);
	CHECK(texture.height == 2);
	REQUIRE(texture.pixels.size() == 16);
	CHECK(texture.pixels[0] == 5);
	CHECK(texture.pixels[1] == 0);
	CHECK(texture.pixels[3] == 255);

	REQUIRE(sent_commands().size() == 1);
	auto const &[command, recipient]{sent_commands().front()};
	CHECK(command.command == user_command::etcsdmi);
	CHECK(command.param1 == 5.0);
	CHECK(command.param2 == 7.0);
	CHECK(recipient == (static_cast<std::uint32_t>(command_target::vehicle) | 42u));
	queue.exit();
}

TEST_CASE("lua screens: the texture gets the bottom row first, as from the python screens") {
	script_folder const folder{"lua_rows"};
	auto const script{folder.write("rows.lua", rows_script)};
	script_screen_queue queue;
	REQUIRE(queue.init());

	recording_texture texture;
	auto const screen{queue.acquire(request(script_language::lua, script, "rows", &texture))};
	refresh(queue, screen, speed(0.0), 1);
	REQUIRE(run_until(queue, [&texture] { return texture.uploads > 0; }));
	REQUIRE(texture.pixels.size() == 8);
	// green, the bottom row, first
	CHECK(texture.pixels[0] == 0);
	CHECK(texture.pixels[1] == 255);
	CHECK(texture.pixels[4] == 255);
	CHECK(texture.pixels[5] == 0);
	queue.exit();
}

TEST_CASE("lua screens: a script reaches no files outside its folder, nor the system, nor ffi") {
	script_folder const folder{"lua_sandbox"};
	// next to the folder of the scripts, where the script mustn't reach
	folder.write("../outside.txt", std::string_view{"outside"});
	folder.write("data/inside.txt", std::string_view{"inside"});
	auto const script{folder.write("sandbox.lua", sandbox_script)};
	script_screen_queue queue;
	REQUIRE(queue.init());

	recording_texture texture;
	auto const screen{queue.acquire(request(script_language::lua, script, "sandbox", &texture))};
	refresh(queue, screen, speed(0.0), 1);
	REQUIRE(run_until(queue, [&texture] { return texture.uploads > 0; }));
	REQUIRE(texture.pixels.size() == 4);
	CHECK(texture.pixels[0] == 255);
	queue.exit();
}

TEST_CASE("lua screens: precompiled code isn't loaded") {
	script_folder const folder{"lua_bytecode"};
	// LuaJIT bytecode starts with ESC "LJ"
	auto const script{folder.write("compiled.lua", std::string_view{"\x1bLJ\x02\x00 not a script"})};
	script_screen_queue queue;
	REQUIRE(queue.init());

	recording_texture texture;
	auto const screen{queue.acquire(request(script_language::lua, script, "compiled", &texture))};
	refresh(queue, screen, speed(0.0), 1);
	// it fails to load, and isn't refreshed again: a screen that runs would be due again within a few frames
	for (int frame = 0; frame < 40; ++frame) {
		queue.update();
		std::this_thread::sleep_for(std::chrono::milliseconds(5));
	}
	CHECK_FALSE(queue.due(*screen));
	CHECK(texture.uploads == 0);
	queue.exit();
}

TEST_CASE("lua screens: a script stuck in a loop is stopped, and the others keep working") {
	script_folder const folder{"lua_spin"};
	auto const spinning{folder.write("spin.lua", spin_script)};
	auto const painting{folder.write("paint.lua", paint_script)};
	script_screen_queue queue;
	REQUIRE(queue.init());

	recording_texture stuck;
	recording_texture working;
	auto const first{queue.acquire(request(script_language::lua, spinning, "spin", &stuck))};
	auto const second{queue.acquire(request(script_language::lua, painting, "paint", &working))};
	refresh(queue, first, speed(1.0), 1);
	refresh(queue, second, speed(2.0), 1);

	REQUIRE(run_until(queue, [&working] { return working.uploads > 0; }));
	CHECK(stuck.uploads == 0);
	CHECK_FALSE(queue.due(*first));
	queue.exit();
}

TEST_CASE("lua screens: nil from render keeps the image there is") {
	script_folder const folder{"lua_once"};
	auto const script{folder.write("once.lua", once_script)};
	script_screen_queue queue;
	REQUIRE(queue.init());

	recording_texture texture;
	auto const screen{queue.acquire(request(script_language::lua, script, "once", &texture))};
	refresh(queue, screen, speed(0.0), 1);
	REQUIRE(run_until(queue, [&texture] { return texture.uploads > 0; }));
	refresh(queue, screen, speed(0.0), 1);
	refresh(queue, screen, speed(0.0), 1);
	for (int frame = 0; frame < 20; ++frame) {
		queue.update();
		std::this_thread::sleep_for(std::chrono::milliseconds(5));
	}
	CHECK(texture.uploads == 1);
	CHECK(texture.pixels[2] == 3);
	queue.exit();
}

TEST_CASE("lua screens: a script includes another and reads a font of the python screens' format") {
	script_folder const folder{"lua_include"};
	auto const script{folder.write("include.lua", include_script)};
	folder.write("helper.lua", helper_script);
	folder.write("font/test.png", test_font_png());
	folder.write("font/test.txt", std::string_view{"// a comment line\r\na2\r\nb1\r\n"});
	// the fonts are read top row first all the same
	images_flipped_as_in_the_game const flipped;
	script_screen_queue queue;
	REQUIRE(queue.init());

	recording_texture texture;
	auto const screen{queue.acquire(request(script_language::lua, script, "include", &texture))};
	refresh(queue, screen, speed(0.0), 1);
	REQUIRE(run_until(queue, [&texture] { return texture.uploads > 0; }));
	REQUIRE(texture.pixels.size() == 8 * 2 * 4);
	// bottom row first: the top row of the image is the second row of the texture
	auto const top{[&texture](int const X) { return texture.pixels[(8 + X) * 4]; }};
	auto const bottom{[&texture](int const X) { return texture.pixels[X * 4]; }};
	CHECK(top(0) == 255);
	CHECK(top(1) == 255);
	CHECK(top(2) == 0); // the spacing column
	CHECK(top(3) == 255);
	CHECK(bottom(0) == 0);
	CHECK(bottom(3) == 255);
	// the x after the text (2 + 1 + 1 + 1), its width and the font's height
	CHECK(texture.pixels[7 * 4] == 5);
	CHECK(texture.pixels[7 * 4 + 1] == 5);
	CHECK(texture.pixels[7 * 4 + 2] == 2);
	queue.exit();
}

namespace {

// 2x1, red and green, shown through led_post without the glow and a resize to 4x3
constexpr std::string_view posted_script{R"(
return {
	render = function(state)
		local image = eu07.image(2, 1, { 255, 0, 0 })
		image:set(1, 0, { 0, 255, 0 })
		return image:led_post(false):resize(4, 3)
	end
}
)"};

// reads an image after led_post: its size, a pixel of the frame and one of a diode
constexpr std::string_view read_posted_script{R"(
return {
	render = function(state)
		local posted = eu07.image(2, 1, { 255, 255, 255 }):led_post(false)
		local width, height = posted:width(), posted:height()
		local frame = posted:get(0, 0)
		local diode = posted:get(1, 1)
		return eu07.image(1, 1, { width * 10 + height, frame, diode })
	end
}
)"};

// a gpu that keeps what it was given, or one that can't do it
struct recording_processor : script_screens::post_processor {
	bool apply(ITexture & /*Target*/, std::span<std::uint8_t const> const Pixels, int const Width, int const Height,
	           std::span<script_screens::post_step const> const Steps) override {
		++calls;
		pixels.assign(Pixels.begin(), Pixels.end());
		width = Width;
		height = Height;
		steps.assign(Steps.begin(), Steps.end());
		return works;
	}

	bool works{true};
	int calls{0};
	std::vector<std::uint8_t> pixels;
	int width{0};
	int height{0};
	std::vector<script_screens::post_step> steps;
};

// what posted_script shows, done on the cpu, bottom row first
std::vector<std::uint8_t> posted_on_cpu() {
	script_screens::post_step led;
	led.type = script_screens::post_step::kind::led;
	led.bloom = false;
	script_screens::post_step resize;
	resize.type = script_screens::post_step::kind::resize;
	resize.width = 4;
	resize.height = 3;
	std::array const steps{led, resize};
	script_screens::post_image image{{255, 0, 0, 255, 0, 255, 0, 255}, 2, 1};
	REQUIRE(script_screens::apply_post(image, steps));
	std::vector<std::uint8_t> result;
	for (auto row = image.height - 1; row >= 0; --row) {
		auto const first{image.pixels.begin() + static_cast<std::ptrdiff_t>(script_screens::image_size(image.width, row))};
		result.insert(result.end(), first, first + image.width * 4);
	}
	return result;
}

} // namespace

TEST_CASE("lua screens: led_post and resize of the image shown go to the gpu, with the image as drawn") {
	script_folder const folder{"lua_post_gpu"};
	auto const script{folder.write("posted.lua", posted_script)};
	script_screen_queue queue;
	REQUIRE(queue.init());
	recording_processor gpu;
	queue.set_post_processor(&gpu);

	recording_texture texture;
	auto const screen{queue.acquire(request(script_language::lua, script, "posted", &texture, script_screen_kind::external))};
	refresh(queue, screen, speed(0.0), 1);
	REQUIRE(run_until(queue, [&gpu] { return gpu.calls > 0; }));
	CHECK(texture.uploads == 0);
	CHECK(gpu.width == 2);
	CHECK(gpu.height == 1);
	CHECK(gpu.pixels == std::vector<std::uint8_t>{255, 0, 0, 255, 0, 255, 0, 255});
	REQUIRE(gpu.steps.size() == 2);
	CHECK(gpu.steps[0].type == script_screens::post_step::kind::led);
	CHECK_FALSE(gpu.steps[0].bloom);
	CHECK(gpu.steps[1].type == script_screens::post_step::kind::resize);
	CHECK(gpu.steps[1].width == 4);
	CHECK(gpu.steps[1].height == 3);
	queue.exit();
}

TEST_CASE("lua screens: without a gpu, led_post and resize run on the cpu") {
	script_folder const folder{"lua_post_cpu"};
	auto const script{folder.write("posted.lua", posted_script)};
	script_screen_queue queue;
	REQUIRE(queue.init());

	recording_texture texture;
	auto const screen{queue.acquire(request(script_language::lua, script, "posted", &texture, script_screen_kind::external))};
	refresh(queue, screen, speed(0.0), 1);
	REQUIRE(run_until(queue, [&texture] { return texture.uploads > 0; }));
	CHECK(texture.width == 4);
	CHECK(texture.height == 3);
	CHECK(texture.pixels == posted_on_cpu());
	queue.exit();
}

TEST_CASE("lua screens: when the gpu can't do the post-processing, the cpu does it from then on") {
	script_folder const folder{"lua_post_fallback"};
	auto const script{folder.write("posted.lua", posted_script)};
	script_screen_queue queue;
	REQUIRE(queue.init());
	recording_processor gpu;
	gpu.works = false;
	queue.set_post_processor(&gpu);

	recording_texture texture;
	auto const screen{queue.acquire(request(script_language::lua, script, "posted", &texture, script_screen_kind::external))};
	refresh(queue, screen, speed(0.0), 1);
	REQUIRE(run_until(queue, [&texture] { return texture.uploads > 0; }));
	CHECK(gpu.calls == 1);
	CHECK(texture.width == 4);
	CHECK(texture.pixels == posted_on_cpu());

	refresh(queue, screen, speed(0.0), 1);
	REQUIRE(run_until(queue, [&texture] { return texture.uploads > 1; }));
	CHECK(gpu.calls == 1);
	CHECK(texture.pixels == posted_on_cpu());
	queue.exit();
}

TEST_CASE("lua screens: an image read after led_post has its post-processing done first") {
	script_folder const folder{"lua_post_read"};
	auto const script{folder.write("read.lua", read_posted_script)};
	script_screen_queue queue;
	REQUIRE(queue.init());
	recording_processor gpu;
	queue.set_post_processor(&gpu);

	recording_texture texture;
	auto const screen{queue.acquire(request(script_language::lua, script, "read", &texture, script_screen_kind::external))};
	refresh(queue, screen, speed(0.0), 1);
	REQUIRE(run_until(queue, [&texture] { return texture.uploads > 0; }));
	CHECK(gpu.calls == 0);
	REQUIRE(texture.pixels.size() == 4);
	CHECK(texture.pixels[0] == 64); // 6 x 4
	CHECK(texture.pixels[1] == 0);
	CHECK(texture.pixels[2] == 255);
	queue.exit();
}

namespace {

// scripts that catch the error of the instruction limit and go on looping
constexpr std::string_view pcall_spin_script{R"(
local function spin() while true do end end
return { render = function(state) while true do pcall(spin) end end }
)"};

constexpr std::string_view nested_pcall_spin_script{R"(
local function spin() while true do end end
return { render = function(state) while true do pcall(function() while true do pcall(spin) end end) end end }
)"};

constexpr std::string_view xpcall_spin_script{R"(
local function spin() while true do end end
local function handler() while true do end end
return { render = function(state) while true do xpcall(spin, handler) end end }
)"};

constexpr std::string_view coroutine_spin_script{R"(
local function spin() while true do end end
return { render = function(state) while true do coroutine.resume(coroutine.create(spin)) end end }
)"};

// white when the metatable of an image can't be reached, and its __gc can't be called
constexpr std::string_view metatable_script{R"(
local image = eu07.image(1, 1)
local metatable = getmetatable(image)
local locked = type(metatable) ~= "table"
-- only where the metatable is locked: an unlocked one would destroy the image twice
local collected = locked and pcall(function() return metatable.__gc(image) end)
local usable = image:width() == 1
return {
	render = function(state)
		return eu07.image(1, 1, (locked and not collected and usable) and { 255, 255, 255 } or { 0, 0, 0 })
	end
}
)"};

// white when string.rep refuses a result over the limit and makes the ones under it
constexpr std::string_view repeat_script{R"(
local huge = pcall(string.rep, "x", 64 * 1024 * 1024)
local method = pcall(function() return ("ab"):rep(16 * 1024 * 1024) end)
local endless = pcall(string.rep, "x", 1e300)
local fits = #string.rep("x", 1024 * 1024) == 1024 * 1024 and ("ab"):rep(3) == "ababab" and ("x"):rep(0) == "" and ("x"):rep(-1) == ""
return {
	render = function(state)
		return eu07.image(1, 1, (not huge and not method and not endless and fits) and { 255, 255, 255 } or { 0, 0, 0 })
	end
}
)"};

// white when an image larger than a screen can be isn't decoded, and a small one is
constexpr std::string_view large_png_script{R"(
local sprite = pcall(eu07.sprite, "large")
local font = pcall(eu07.font, "large")
local small = pcall(eu07.sprite, "small")
return {
	render = function(state)
		return eu07.image(1, 1, (not sprite and not font and small) and { 255, 255, 255 } or { 0, 0, 0 })
	end
}
)"};

// a long command name first, then too many commands and log lines for one call
constexpr std::string_view flood_script{R"(
return {
	render = function(state)
		eu07.command("etcsdmi" .. ("q"):rep(100), 1, 0)
		for i = 0, 999 do eu07.command("etcsdmi", i, 0) end
		for i = 1, 100 do eu07.log(("y"):rep(5000)) end
		return eu07.image(1, 1)
	end
}
)"};

// white when a file larger than a screen may read, and a folder, read as nothing
constexpr std::string_view large_file_script{R"(
local large = eu07.read_file("large.bin")
local folder = eu07.read_file("data")
local small = eu07.read_file("data/small.txt")
return {
	render = function(state)
		return eu07.image(1, 1, (large == nil and folder == nil and small == "small") and { 255, 255, 255 } or { 0, 0, 0 })
	end
}
)"};

// a white image of the size, as a .png
std::vector<std::uint8_t> white_png(int const Width, int const Height) {
	std::vector<std::uint8_t> const pixels(static_cast<std::size_t>(Width) * Height * 4, 255);
	std::vector<std::uint8_t> result;
	auto const append{[](void *Target, void *Data, int const Size) {
		auto *bytes{static_cast<std::uint8_t const *>(Data)};
		static_cast<std::vector<std::uint8_t> *>(Target)->insert(static_cast<std::vector<std::uint8_t> *>(Target)->end(), bytes, bytes + Size);
	}};
	stbi_write_png_to_func(append, &result, Width, Height, 4, pixels.data(), Width * 4);
	return result;
}

// runs the script of a screen once; the first pixel of what it drew, or -1 when it drew nothing (after a wait)
int first_pixel(std::string const &Script, std::string const &Key) {
	script_screen_queue queue;
	REQUIRE(queue.init());
	recording_texture texture;
	auto const screen{queue.acquire(request(script_language::lua, Script, Key, &texture))};
	refresh(queue, screen, speed(0.0), 1);
	auto const drawn{run_until(queue, [&texture] { return texture.uploads > 0; })};
	queue.exit();
	return drawn && false == texture.pixels.empty() ? texture.pixels[0] : -1;
}

} // namespace

TEST_CASE("lua screens: a script catching the instruction limit with pcall, xpcall or a coroutine is stopped all the same") {
	script_folder const folder{"lua_pcall_spin"};
	auto const painting{folder.write("paint.lua", paint_script)};
	for (auto const &[name, code] : {std::pair{"pcall.lua", pcall_spin_script}, std::pair{"nested.lua", nested_pcall_spin_script},
	                                 std::pair{"xpcall.lua", xpcall_spin_script}, std::pair{"coroutine.lua", coroutine_spin_script}}) {
		CAPTURE(name);
		auto const spinning{folder.write(name, code)};
		// a worker stuck for good would keep the queue's destructor waiting: such a queue is left behind, so the test
		// fails instead of hanging the run
		auto *queue{new script_screen_queue}; // NOSONAR see above
		REQUIRE(queue->init());

		recording_texture stuck;
		recording_texture working;
		auto const first{queue->acquire(request(script_language::lua, spinning, "spin", &stuck))};
		auto const second{queue->acquire(request(script_language::lua, painting, "paint", &working))};
		refresh(*queue, first, speed(1.0), 1);
		refresh(*queue, second, speed(2.0), 1);

		auto const stopped{run_until(*queue, [&working] { return working.uploads > 0; })};
		CHECK(stopped);
		if (false == stopped) {
			// the stuck worker doesn't touch the textures, and nothing uploads to them any more
			continue;
		}
		CHECK(stuck.uploads == 0);
		CHECK_FALSE(queue->due(*first));
		queue->exit();
		delete queue; // NOSONAR see above
	}
}

TEST_CASE("lua screens: xpcall passes the arguments, and the error to its handler") {
	script_folder const folder{"lua_xpcall"};
	constexpr std::string_view script{R"(
local ok1, sum = xpcall(function(a, b) return a + b end, function(e) return "handled" end, 2, 3)
local ok2, handled = xpcall(function() error("boom") end, function(e) return "handled: " .. tostring(e) end)
local ok3 = xpcall(function() error("boom") end, function(e) error("again") end)
local good = ok1 and sum == 5 and not ok2 and handled:find("handled: .*boom") ~= nil and not ok3
return {
	render = function(state)
		return eu07.image(1, 1, good and { 255, 255, 255 } or { 0, 0, 0 })
	end
}
)"};
	CHECK(first_pixel(folder.write("xpcall.lua", script), "xpcall") == 255);
}

TEST_CASE("lua screens: the metatables of the api objects can't be reached from a script") {
	script_folder const folder{"lua_metatable"};
	CHECK(first_pixel(folder.write("metatable.lua", metatable_script), "metatable") == 255);
}

TEST_CASE("lua screens: string.rep makes no string over the limit") {
	script_folder const folder{"lua_rep"};
	CHECK(first_pixel(folder.write("rep.lua", repeat_script), "rep") == 255);
}

TEST_CASE("lua screens: a .png larger than a screen image isn't decoded") {
	script_folder const folder{"lua_large_png"};
	folder.write("large.png", white_png(5000, 1));
	folder.write("large.txt", std::string_view{"//\na1\n"});
	folder.write("small.png", white_png(2, 2));
	CHECK(first_pixel(folder.write("png.lua", large_png_script), "png") == 255);
}

TEST_CASE("lua screens: the commands and the log lines of one call are capped") {
	sent_commands().clear();
	log_capture const log;
	script_folder const folder{"lua_flood"};
	auto const script{folder.write("flood.lua", flood_script)};
	script_screen_queue queue;
	REQUIRE(queue.init());

	recording_texture texture;
	auto const screen{queue.acquire(request(script_language::lua, script, "flood", &texture))};
	refresh(queue, screen, speed(0.0), 3);
	REQUIRE(run_until(queue, [] { return false == sent_commands().empty(); }));
	queue.update();
	// the long name is dropped, of the rest the first ones go
	CHECK(sent_commands().size() == commands_per_call);
	CHECK(sent_commands().front().first.param1 == 0.0);
	CHECK(sent_commands().back().first.param1 == static_cast<double>(commands_per_call - 1));
	// the command of the long name didn't get as far as the engine's command names
	CHECK(log.lines_with("not found").empty());

	auto const lines{log.lines_with("yyyyyyyyyy")};
	REQUIRE(false == lines.empty());
	CHECK(lines.size() <= log_lines_per_call);
	auto const longest{std::ranges::max(lines, {}, [](std::string_view const Line) { return Line.size(); })};
	CHECK(longest.size() < script.size() + log_line_length + 100);
	queue.exit();
}

TEST_CASE("lua screens: a file larger than the limit, or a folder, reads as nothing") {
	script_folder const folder{"lua_large_file"};
	folder.write("large.bin", std::string(screen_file_size + 1, 'x'));
	folder.write("data/small.txt", std::string_view{"small"});
	CHECK(first_pixel(folder.write("file.lua", large_file_script), "file") == 255);
}

TEST_CASE("lua screens: a script larger than the limit isn't loaded") {
	script_folder const folder{"lua_large_script"};
	std::string code{"return { render = function(state) return eu07.image(1, 1, { 255, 255, 255 }) end }\n--"};
	code.append(screen_file_size, 'x');
	auto const script{folder.write("large.lua", code)};
	script_screen_queue queue;
	REQUIRE(queue.init());

	recording_texture texture;
	auto const screen{queue.acquire(request(script_language::lua, script, "large", &texture))};
	refresh(queue, screen, speed(0.0), 1);
	run_frames(queue);
	CHECK_FALSE(queue.due(*screen));
	CHECK(texture.uploads == 0);
	queue.exit();
}

namespace {

// white when the script gets no userdata of its own (newproxy), and a table's __gc isn't called: no finalizer of the
// script's, which LuaJIT would run without the hook
constexpr std::string_view finalizer_script{R"(
local collected = false
setmetatable({}, { __gc = function() collected = true end })
collectgarbage()
collectgarbage()
local good = newproxy == nil and ffi == nil and require == nil and not collected
return {
	render = function(state)
		return eu07.image(1, 1, good and { 255, 255, 255 } or { 0, 0, 0 })
	end
}
)"};

// a table whose metatable fails, loops, or gives render: the game reads the table in protected mode
constexpr std::string_view failing_index_script{R"(
return setmetatable({}, { __index = function() error("x") end })
)"};

constexpr std::string_view looping_index_script{R"(
return setmetatable({}, { __index = function() while true do end end })
)"};

constexpr std::string_view inherited_render_script{R"(
local base = { render = function(state) return eu07.image(1, 1, { 255, 255, 255 }) end }
return setmetatable({}, { __index = base })
)"};

// starts, then fails when render is read for a refresh
constexpr std::string_view failing_later_script{R"(
local started = false
return setmetatable({}, { __index = function(t, key)
	if key == "init" then return function() started = true end end
	if key == "render" then
		if started then error("render can't be read any more") end
		return function() end
	end
end })
)"};

// white when the pattern functions refuse what may take too long, and do what doesn't
constexpr std::string_view pattern_script{R"(
local long = ("a"):rep(1000000)
local function refused(...)
	local ok, message = pcall(...)
	return not ok and message:find("may take too long", 1, true) ~= nil
end
local slow = refused(string.find, long, ".-b")
	and refused(function() return long:find(".-b") end)
	and refused(string.match, long, "(a*)b")
	and refused(string.gsub, long, "a-b", "")
	and refused(function() for x in long:gmatch("a-b") do end end)
	and refused(string.find, ("a"):rep(1000), "a?a?a?a?a?a?a?a?a?a?a?a?a?a?a?a?a?a?a?a?a?a?a?a?a?a?a?a?a?a?aaaaaaaaaaaaaaaaaaaaaaaaaaaaaab")
	and refused(string.find, long, ("a"):rep(1000) .. "b", 1, true)
-- %b walks to the end of the subject from each opening character that nothing closes
local open = ("("):rep(1000000)
slow = slow and refused(string.find, open, '%b()')
	and refused(string.gsub, open, '%b()', "")
	and refused(function() for x in open:gmatch('%b()') do end end)
-- what a screen does: lines of a file, fields of a line, a plain search, short subjects
local text = ("key=value\n"):rep(10000)
local lines = 0
for line in text:gmatch("[^\n]+") do lines = lines + 1 end
local key, value = ("speed=120"):match("^(%w+)=(%d+)$")
local spaced = select(2, (("a  b   c "):rep(100)):gsub("%s+", " "))
local found = long:find("aaab", 1, true) == nil and (long .. "b"):find("ab", 1, true) == 1000000
local calls = select(2, (("call(a, b) "):rep(10000)):gsub('%b()', ""))
local fast = lines == 10000 and key == "speed" and value == "120" and spaced == 300 and found and calls == 10000
	and ("x = 1"):find("=") == 3 and ("abc"):gsub("b", "%0%0") == "abbc"
return {
	render = function(state)
		return eu07.image(1, 1, (slow and fast) and { 255, 255, 255 } or { 0, 0, 0 })
	end
}
)"};

// white when what makes a large string in one call is refused past the memory of a screen
constexpr std::string_view large_result_script{R"(
local mega = ("x"):rep(1024 * 1024)
local function refused(...)
	local ok, message = pcall(...)
	return not ok and message:find("over the memory of a screen", 1, true) ~= nil
end
local parts = {}
for i = 1, 200 do parts[i] = mega end
local format = refused(string.format, ("%s"):rep(200), unpack(parts))
local concat = refused(table.concat, parts)
local gsub = refused(string.gsub, mega, "", ("y"):rep(1000))
local gsub_table = refused(string.gsub, mega, ".", { x = ("y"):rep(1000) })
local fits = #table.concat({ mega, mega }, ",") == 2 * 1024 * 1024 + 1 and #string.format("%s%s", mega, mega) == 2 * 1024 * 1024
	and select(2, mega:gsub("x", "yy")) == 1024 * 1024
return {
	render = function(state)
		return eu07.image(1, 1, (format and concat and gsub and gsub_table and fits) and { 255, 255, 255 } or { 0, 0, 0 })
	end
}
)"};

// white when gsub takes a table with a metatable as Lua does (the metatable doesn't get to the library as an argument),
// and a line is trimmed: with the usual idiom on a long line of words, without a pattern on a long run of spaces
constexpr std::string_view gsub_metatable_trim_script{R"(
local upper = setmetatable({}, { __index = function(_, k) return k:upper() end })
local replaced, count = ("one two"):gsub("%w+", upper)
local line = ("word  next\tone "):rep(700)
local trimmed = ("  " .. line .. "  "):match("^%s*(.-)%s*$")
local ok, message = pcall(string.match, "x" .. (" "):rep(1000000) .. "x", "^%s*(.-)%s*$")
local refused = not ok and message:find("may take too long", 1, true) ~= nil
local function trim(s)
	local first = s:find("%S")
	if not first then return "" end
	return s:sub(first, #s - s:reverse():find("%S") + 1)
end
local spaced = trim("  x" .. (" "):rep(1000000) .. "x  ")
local good = replaced == "ONE TWO" and count == 2 and trimmed == line:sub(1, -2) and refused
	and #spaced == 1000002 and trim("   ") == "" and trim(" a b ") == "a b"
return {
	render = function(state)
		return eu07.image(1, 1, good and { 255, 255, 255 } or { 0, 0, 0 })
	end
}
)"};

// white when the images a screen holds are held to its memory, and the images it dropped don't count. an image of
// 4096 x 4096 is 64 MB, half the memory of a screen: the second one kept is refused, and the 4 dropped ones (twice
// the memory) would be refused too if the dropped ones counted. no more of them: each is filled pixel by pixel, slowly
// in the coverage build (GCC -O0 --coverage), and with 20 of them the screen sometimes didn't draw in its 20 s there
constexpr std::string_view image_memory_script{R"(
local kept = {}
local ok, message = pcall(function()
	for i = 1, 100 do kept[i] = eu07.image(4096, 4096) end
end)
local refused = not ok and message:find("memory limit exceeded", 1, true) ~= nil and #kept < 100
kept = nil
local dropped = pcall(function()
	for i = 1, 4 do local image = eu07.image(4096, 4096) end
end)
return {
	render = function(state)
		return eu07.image(1, 1, (refused and dropped) and { 255, 255, 255 } or { 0, 0, 0 })
	end
}
)"};

// holds more and more memory, a little at a time
constexpr std::string_view growing_script{R"(
local kept = {}
for i = 1, 10000000 do kept[i] = ("x"):rep(1000) .. i end
return { render = function(state) return eu07.image(1, 1, { 255, 255, 255 }) end }
)"};

// the memory limit of the Lua screens made while it lives, in place of max_screen_memory: a test that fills the memory
// of a screen stays small
class screen_memory_limit {
  public:
	explicit screen_memory_limit(std::size_t const Bytes) { script_screens::set_lua_screen_memory_limit(Bytes); }
	~screen_memory_limit() { script_screens::set_lua_screen_memory_limit(script_screens::max_screen_memory); }
	screen_memory_limit(screen_memory_limit const &) = delete;
	screen_memory_limit &operator=(screen_memory_limit const &) = delete;
};

constexpr std::size_t small_screen_memory{32 * 1024 * 1024};

// with small_screen_memory: a concatenation of 80 MB in one operation, from a string of 8 MB, refused as it is made, in
// the pcall, as the instruction hook would see it only once it is made
constexpr std::string_view one_concatenation_script{R"(
local a = ("x"):rep(1024 * 1024)
for i = 1, 3 do a = a .. a end
local ok, message = pcall(function() return #(a .. a .. a .. a .. a .. a .. a .. a .. a .. a) end)
local refused = #a == 8 * 1024 * 1024 and not ok and message:find("not enough memory", 1, true) ~= nil
a = nil
return {
	render = function(state)
		return eu07.image(1, 1, refused and { 255, 255, 255 } or { 0, 0, 0 })
	end
}
)"};

// doubles a string to 2 GB, 64 times small_screen_memory, in some fifty instructions: fewer than the thousand after
// which the instruction hook looks at the heap
constexpr std::string_view doubling_script{R"(
local s = ("x"):rep(1024 * 1024)
for i = 1, 11 do s = s .. s end
return { render = function(state) return eu07.image(1, 1, { 255, 255, 255 }) end }
)"};

// white when a coroutine yields across xpcall, and xpcall without a handler is an error
constexpr std::string_view xpcall_yield_script{R"(
local resume = coroutine.wrap(function()
	local ok, value = xpcall(function()
		coroutine.yield(1)
		return 2
	end, function(e) return e end)
	coroutine.yield(ok and value)
	local caught, handled = xpcall(function()
		coroutine.yield(3)
		error("boom")
	end, function(e) return "handled: " .. e end)
	coroutine.yield(not caught and handled:find("handled: .*boom") ~= nil)
end)
local first, second, third, fourth = resume(), resume(), resume(), resume()
local missing = not pcall(xpcall, print)
local good = first == 1 and second == 2 and third == 3 and fourth == true and missing
return {
	render = function(state)
		return eu07.image(1, 1, good and { 255, 255, 255 } or { 0, 0, 0 })
	end
}
)"};

// loads the script as a screen next to a working one: the working one draws, the script's screen draws nothing, and
// nothing hangs or ends the program
void check_switched_off(script_folder const &Folder, std::string const &Name, std::string_view const Code) {
	auto const painting{Folder.write("paint.lua", paint_script)};
	auto const failing{Folder.write(Name, Code)};
	auto *queue{new script_screen_queue}; // NOSONAR a stuck worker would keep the destructor waiting, see above
	REQUIRE(queue->init());
	recording_texture switched_off;
	recording_texture working;
	auto const first{queue->acquire(request(script_language::lua, failing, Name, &switched_off))};
	auto const second{queue->acquire(request(script_language::lua, painting, "paint", &working))};
	refresh(*queue, first, speed(1.0), 1);
	refresh(*queue, second, speed(2.0), 1);
	auto const drawn{run_until(*queue, [&working] { return working.uploads > 0; })};
	CHECK(drawn);
	if (false == drawn) {
		return;
	}
	run_frames(*queue);
	CHECK(switched_off.uploads == 0);
	CHECK_FALSE(queue->due(*first));
	queue->exit();
	delete queue; // NOSONAR see above
}

} // namespace

TEST_CASE("lua screens: a script makes no finalizer of its own") {
	script_folder const folder{"lua_finalizer"};
	CHECK(first_pixel(folder.write("finalizer.lua", finalizer_script), "finalizer") == 255);
}

TEST_CASE("lua screens: the table of a script is read in protected mode") {
	log_capture const log;
	script_folder const folder{"lua_index"};
	SUBCASE("a metatable that fails") {
		check_switched_off(folder, "failing.lua", failing_index_script);
		CHECK_FALSE(log.lines_with("reading render and init failed").empty());
	}
	SUBCASE("a metatable that loops") {
		check_switched_off(folder, "looping.lua", looping_index_script);
		CHECK_FALSE(log.lines_with("instruction limit exceeded").empty());
	}
	SUBCASE("a metatable that fails once the screen runs") {
		check_switched_off(folder, "later.lua", failing_later_script);
		CHECK_FALSE(log.lines_with("render can't be read any more").empty());
	}
	SUBCASE("a metatable that gives render") {
		CHECK(first_pixel(folder.write("inherited.lua", inherited_render_script), "inherited") == 255);
	}
}

TEST_CASE("lua screens: the pattern functions refuse what may take too long, and do the rest") {
	script_folder const folder{"lua_patterns"};
	auto const started{std::chrono::steady_clock::now()};
	CHECK(first_pixel(folder.write("patterns.lua", pattern_script), "patterns") == 255);
	// the refused calls take no time, the others little
	CHECK(std::chrono::steady_clock::now() - started < std::chrono::seconds(10));
}

TEST_CASE("lua screens: what makes a large string in one call is held to the memory of a screen") {
	script_folder const folder{"lua_large_result"};
	CHECK(first_pixel(folder.write("large.lua", large_result_script), "large") == 255);
}

TEST_CASE("lua screens: gsub with a table that has a metatable, and the trim of a long line") {
	script_folder const folder{"lua_gsub_metatable_trim"};
	auto const started{std::chrono::steady_clock::now()};
	CHECK(first_pixel(folder.write("trim.lua", gsub_metatable_trim_script), "trim") == 255);
	CHECK(std::chrono::steady_clock::now() - started < std::chrono::seconds(10));
}

TEST_CASE("lua screens: the images a screen holds are held to its memory") {
	script_folder const folder{"lua_image_memory"};
	CHECK(first_pixel(folder.write("images.lua", image_memory_script), "images") == 255);
}

TEST_CASE("lua screens: a screen holding more than its memory is switched off") {
	log_capture const log;
	script_folder const folder{"lua_growing"};
	check_switched_off(folder, "growing.lua", growing_script);
	CHECK(log.lines_with("memory limit exceeded").size() + log.lines_with("not enough memory").size() > 0);
}

TEST_CASE("lua screens: a string made over the memory in one operation is refused") {
	screen_memory_limit const limit{small_screen_memory};
	script_folder const folder{"lua_one_concatenation"};
	CHECK(first_pixel(folder.write("concatenation.lua", one_concatenation_script), "concatenation") == 255);
	CHECK(script_screens::lua_screen_memory_peak() <= 2 * small_screen_memory);
}

TEST_CASE("lua screens: a string doubled in a loop stops at the memory of the screen, not at LuaJIT's own limit") {
	log_capture const log;
	screen_memory_limit const limit{small_screen_memory};
	script_folder const folder{"lua_doubling"};
	check_switched_off(folder, "doubling.lua", doubling_script);
	CHECK(log.lines_with("not enough memory").size() + log.lines_with("memory limit exceeded").size() > 0);
	// past the limit between two checks of the hook, but refused before twice the limit (its garbage included). with
	// LuaJIT 2.0 on x64 and no allocator in front of LuaJIT's own, this went on to its own limit, over 1 GB
	auto const peak{script_screens::lua_screen_memory_peak()};
	CAPTURE(peak);
	CHECK(peak > small_screen_memory);
	CHECK(peak <= 2 * small_screen_memory);
}

TEST_CASE("lua screens: a coroutine yields across xpcall") {
	script_folder const folder{"lua_xpcall_yield"};
	CHECK(first_pixel(folder.write("yield.lua", xpcall_yield_script), "yield") == 255);
}

#endif
