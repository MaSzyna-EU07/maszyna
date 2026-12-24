#include "stdafx.h"

#include "doctest.h"

#include "audio/outputchoice.h"
#include "utilities/inifile.h"

#include <filesystem>
#include <fstream>
#include <iterator>

// the choice of the output device in the menu, and the setting it leaves in eu07.ini

namespace
{

constexpr auto key{"sound.openal.renderer"};

// "Głośniki (USB)" in UTF-8 and in code page 1250
std::string const speakers{"G\xC5\x82o\xC5\x9Bniki (USB)"};
std::string const speakers1250{"G\xB3o\x9Cniki (USB)"};

std::string content(std::filesystem::path const &File)
{
	std::ifstream input{File, std::ios::binary};
	return {std::istreambuf_iterator<char>{input}, {}};
}

} // namespace

TEST_CASE("output choice: the device set is marked, whatever way its name is written")
{
	std::vector<std::string> const devices{"OpenAL Soft on " + speakers, "OpenAL Soft on Headphones"};
	for (auto const &preferred : {speakers, speakers1250, devices.front()})
	{
		CAPTURE(preferred);
		auto const choices{audio::output_choices(devices, preferred)};
		REQUIRE(choices.size() == 2);
		CHECK(choices[0].name == devices[0]);
		CHECK(choices[0].selected);
		CHECK(choices[0].connected);
		CHECK_FALSE(choices[1].selected);
	}
}

TEST_CASE("output choice: nothing is marked for the default output, and a device which isn't there comes last")
{
	std::vector<std::string> const devices{"Speakers", "Headphones", "Speakers"};
	auto const standard{audio::output_choices(devices, "")};
	REQUIRE(standard.size() == 2); // a name listed twice opens the same device
	CHECK_FALSE(standard[0].selected);
	CHECK_FALSE(standard[1].selected);

	auto const missing{audio::output_choices(devices, speakers1250)};
	REQUIRE(missing.size() == 3);
	CHECK(missing[2].name == speakers);
	CHECK(missing[2].selected);
	CHECK_FALSE(missing[2].connected);
}

TEST_CASE("eu07.ini: a setting is changed in its place and the rest stays")
{
	std::string const text{"// sound.openal.renderer \"Old\"\r\nsound.volume 1.5\t// loudness\r\nSound.OpenAL.Renderer \"Some device\" // mine\r\nfullscreen yes\r\n"};
	CHECK(ini_file::setting(text, key) == "Some device");
	auto const changed{ini_file::with_setting(text, key, "Another")};
	REQUIRE(changed.has_value());
	CHECK(*changed == "// sound.openal.renderer \"Old\"\r\nsound.volume 1.5\t// loudness\r\nSound.OpenAL.Renderer \"Another\" // mine\r\nfullscreen yes\r\n");
	auto const removed{ini_file::with_setting(text, key, std::nullopt)};
	REQUIRE(removed.has_value());
	CHECK(*removed == "// sound.openal.renderer \"Old\"\r\nsound.volume 1.5\t// loudness\r\nfullscreen yes\r\n");
}

TEST_CASE("eu07.ini: a setting which isn't there goes to the end, one in a comment doesn't count")
{
	CHECK(ini_file::with_setting("", key, "A") == "sound.openal.renderer \"A\"\r\n");
	CHECK(ini_file::with_setting("fullscreen yes", key, "A") == "fullscreen yes\nsound.openal.renderer \"A\"\n");
	CHECK(ini_file::with_setting("/* sound.openal.renderer B */\r\n", key, "A") == "/* sound.openal.renderer B */\r\nsound.openal.renderer \"A\"\r\n");
	CHECK(ini_file::with_setting("fullscreen yes\n", key, std::nullopt) == "fullscreen yes\n");
}

TEST_CASE("eu07.ini: odd texts")
{
	// the last of two is the one the game goes by; without a value both go
	std::string const twice{"sound.openal.renderer A\nfullscreen yes sound.openal.renderer B vsync no\n"};
	CHECK(ini_file::setting(twice, key) == "B");
	CHECK(ini_file::with_setting(twice, key, "C") == "sound.openal.renderer A\nfullscreen yes sound.openal.renderer \"C\" vsync no\n");
	CHECK(ini_file::setting(ini_file::with_setting(twice, key, std::nullopt).value_or("sound.openal.renderer left"), key) == std::nullopt);
	// quotes in a name come back as they were
	CHECK(ini_file::setting(ini_file::with_setting("", key, "a \"b\" \\ // c").value_or(""), key) == "a \"b\" \\ // c");
	// an end inside a comment would take in what is added
	CHECK_FALSE(ini_file::with_setting("fullscreen yes /* off", key, "A").has_value());
	CHECK_FALSE(ini_file::with_setting("", key, "A\nfullscreen no").has_value());
	CHECK_FALSE(ini_file::with_setting("", key, "").has_value());
}

TEST_CASE("eu07.ini: the file is written in the encoding it has")
{
	auto const file{std::filesystem::temp_directory_path() / "eu07_test_output_choice.ini"};
	auto const saved{[&file](std::string const &Text) {
		std::ofstream{file, std::ios::binary} << Text;
		REQUIRE(ini_file::save_setting(file, key, speakers));
		return content(file);
	}};
	// "głośność" as the starter writes it, and in UTF-8
	CHECK(saved("// g\xB3o\x9Cno\x9C\xE6\n") == "// g\xB3o\x9Cno\x9C\xE6\nsound.openal.renderer \"" + speakers1250 + "\"\n");
	CHECK(saved("// g\xC5\x82o\xC5\x9Bno\xC5\x9B\xC4\x87\n") == "// g\xC5\x82o\xC5\x9Bno\xC5\x9B\xC4\x87\nsound.openal.renderer \"" + speakers + "\"\n");
	CHECK(saved("vsync no\n") == "vsync no\nsound.openal.renderer \"" + speakers1250 + "\"\n");
	// taken out again, nothing else is left behind
	REQUIRE(ini_file::save_setting(file, key, std::nullopt));
	CHECK(content(file) == "vsync no\n");
	CHECK_FALSE(std::filesystem::exists(std::filesystem::path{file} += ".new"));
	std::filesystem::remove(file);
}
