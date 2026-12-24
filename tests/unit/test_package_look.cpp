#include "stdafx.h"

#include "doctest.h"

#include <filesystem>
#include <fstream>
#include <sstream>
#include <string>
#include <string_view>

#include "application/uistyle.h"
#include "imgui/imgui.h"
#include "tools/package/packagegui.h"
#include "tools/package/packagelook.h"
#include "tools/package/packageprofileview.h"
#include "tools/package/packageui.h"

// the look of eu07-package's window (tools/package/packagelook.h, packageui.h): the choice of the palette, the texts cut to their room, the
// window drawn in both palettes at any size

namespace {

namespace fs = std::filesystem;

struct LookScratch {
	fs::path path{fs::path{EU07_UNIT_TESTS_SCRATCH} / "package_look"};
	LookScratch() { fs::remove_all(path); }
	~LookScratch() {
		std::error_code error;
		fs::remove_all(path, error);
	}
	LookScratch(LookScratch const &) = delete;
	LookScratch &operator=(LookScratch const &) = delete;
};

// a letter is one wide, whatever its bytes
float lettersOf(std::string_view const text) {
	auto count{0.f};
	for (auto const byte : text)
		count += (static_cast<unsigned char>(byte) & 0xC0U) != 0x80U ? 1.f : 0.f;
	return count;
}

} // namespace

TEST_CASE("the palette of eu07-package is kept, and follows the editor's unless one is chosen") {
	using package_tool::DarkPanels;
	using package_tool::Palette;
	LookScratch const scratch;
	auto const file{scratch.path / "settings" / "eu07_package.ini"};
	CHECK(package_tool::ReadSettings(file) == package_tool::Settings{});
	for (auto const palette : {Palette::light, Palette::dark, Palette::asEditor}) {
		for (auto const language : {package_tool::Language::polish, package_tool::Language::english, package_tool::Language::asGame}) {
			package_tool::Settings const settings{palette, language};
			REQUIRE(package_tool::WriteSettings(file, settings));
			CHECK(package_tool::ReadSettings(file) == settings);
		}
	}
	std::ofstream{file} << "other 1\ncolours purple\nlanguage pl\n";
	CHECK(package_tool::ReadSettings(file) == package_tool::Settings{Palette::asEditor, package_tool::Language::polish});

	// the flat palettes of the editor have no counterpart in the tool: dark, as without its settings
	CHECK(DarkPanels(Palette::asEditor, std::nullopt));
	CHECK(DarkPanels(Palette::asEditor, ui_style::green));
	CHECK(DarkPanels(Palette::asEditor, ui_style::amber));
	CHECK(DarkPanels(Palette::asEditor, ui_style::dark));
	CHECK_FALSE(DarkPanels(Palette::asEditor, ui_style::light));
	CHECK(DarkPanels(Palette::dark, ui_style::light));
	CHECK_FALSE(DarkPanels(Palette::light, ui_style::dark));
}

TEST_CASE("a text longer than its room is cut in the middle, between whole letters") {
	using package_tool::CutMiddle;
	CHECK(CutMiddle("package.eu07", 12.f, lettersOf) == "package.eu07");
	auto const cut{CutMiddle("C:/scenery/source/td/drogi.eu07/package.eu07", 20.f, lettersOf)};
	CHECK(lettersOf(cut) == 20.f);
	CHECK(cut.starts_with("C:/"));
	CHECK(cut.ends_with("package.eu07"));
	CHECK(cut.find("\xE2\x80\xA6") != std::string::npos);
	// two bytes a letter: no half of one is left at the cut
	std::string const letters{"\xC5\xBC\xC3\xB3\xC5\x82\xC4\x87\xC5\xBC\xC3\xB3\xC5\x82\xC4\x87"};
	for (auto const room : {1.f, 2.f, 3.f, 4.f, 5.f, 6.f, 7.f}) {
		auto const part{CutMiddle(letters, room, lettersOf)};
		CAPTURE(room);
		CHECK(lettersOf(part) <= room);
		CHECK(package_tool::IsUtf8(part));
	}
	CHECK(CutMiddle("abc", 0.f, lettersOf) == "\xE2\x80\xA6");
	CHECK(CutMiddle("", 0.f, lettersOf).empty());
}

TEST_CASE("the window of eu07-package takes the palette of the editor, with the accent of its view, at any size") {
	ImGui::CreateContext();
	auto &io{ImGui::GetIO()};
	io.IniFilename = nullptr;
	io.DeltaTime = 1.f / 60.f;
	unsigned char *pixels{nullptr};
	auto width{0};
	auto height{0};
	io.Fonts->GetTexDataAsRGBA32(&pixels, &width, &height);
	package_tool::Window window;
	for (auto const palette : {package_tool::Palette::dark, package_tool::Palette::light}) {
		window.SetLook({.settings = {.palette = palette}, .scale = 1.25f});
		for (auto const size : {ImVec2{1600.f, 1000.f}, ImVec2{320.f, 200.f}, ImVec2{40.f, 30.f}}) {
			io.DisplaySize = size;
			ImGui::NewFrame();
			window.Draw();
			ImGui::Render();
			CHECK(ImGui::GetDrawData()->TotalVtxCount > 0);
		}
		auto const dark{palette == package_tool::Palette::dark};
		auto const accent{ui_style::Colour(ui_style::blue.On(dark))};
		CHECK(ImGui::GetStyle().Colors[ImGuiCol_SliderGrab].z == doctest::Approx(accent.z));
		CHECK((ImGui::GetStyle().Colors[ImGuiCol_WindowBg].x < .5f) == dark);
		// the scale applies once, however many frames were drawn
		CHECK(ImGui::GetStyle().WindowRounding == 15.f);
	}
	ImGui::DestroyContext();
}

TEST_CASE("the language of the window is the one of the settings of the game, or the one chosen") {
	std::istringstream settings{"// lang en\nfullscreen yes\nlang pl // of the texts\n"};
	CHECK(package_tool::LanguageIn(settings) == "pl");
	std::istringstream ended{"lang en;\n"};
	CHECK(package_tool::LanguageIn(ended) == "en");
	std::istringstream none{"language pl\n"};
	CHECK(package_tool::LanguageIn(none).empty());

	package_tool::Look look;
	CHECK_FALSE(look.Polish());
	look.gamePolish = true;
	CHECK(look.Polish());
	look.settings.language = package_tool::Language::english;
	CHECK_FALSE(look.Polish());
}

TEST_CASE("the text of a profile of the rails is read a point a line, the first line with a fault told") {
	auto const good{package_tool::ReadProfileLines("0 0 1 0 0 // the foot\n\n0.1 -0.2 0 1 0.5\n")};
	CHECK(good.fault.empty());
	REQUIRE(good.points.size() == 2);
	CHECK(good.points[1].y == doctest::Approx(-0.2f));
	// a number missing: the point keeps its place, so that it can be marked
	auto const shorter{package_tool::ReadProfileLines("0 0 1 0 0\n0.1 -0.2 0 1\n0.2 0 0 1 1\n")};
	CHECK(shorter.fault == "4 numbers instead of five: x, y, normal x, normal y and u");
	CHECK(shorter.line == 2);
	CHECK(shorter.point == 1);
	CHECK(shorter.points.size() == 3);
	// a word which isn't a number ahead of a place: no point of it
	auto const word{package_tool::ReadProfileLines("0 0 1 0 0\nx 1 0 1 0\n")};
	CHECK(word.fault == "\"x\" isn't a number");
	CHECK(word.line == 2);
	CHECK(word.points.size() == 1);
}
