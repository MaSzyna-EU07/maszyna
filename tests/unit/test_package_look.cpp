#include "stdafx.h"

#include "doctest.h"

#include <filesystem>
#include <fstream>
#include <string>
#include <string_view>

#include "application/uistyle.h"
#include "imgui/imgui.h"
#include "tools/package/packagegui.h"
#include "tools/package/packagelook.h"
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
	CHECK(package_tool::ReadPalette(file) == Palette::asEditor);
	for (auto const palette : {Palette::light, Palette::dark, Palette::asEditor}) {
		REQUIRE(package_tool::WritePalette(file, palette));
		CHECK(package_tool::ReadPalette(file) == palette);
	}
	std::ofstream{file} << "other 1\ncolours purple\n";
	CHECK(package_tool::ReadPalette(file) == Palette::asEditor);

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
	for (auto room{1.f}; room < 8.f; room += 1.f) {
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
		window.SetLook({.palette = palette, .scale = 1.25f});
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
