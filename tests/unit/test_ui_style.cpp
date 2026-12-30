#include "stdafx.h"

#include "doctest.h"

#include "application/uistyle.h"

#include <array>
#include <format>
#include <fstream>
#include <cmath>
#include <sstream>
#include <string>

// the look of the interface of the game and of the scenery editor: every size and colour of the style of imgui each palette sets is
// compared to the ones data/ui_style_palettes.txt holds, recorded from the code of ui_layer before it moved into ui_style
// (application/uistyle.cpp). a change of the look on purpose changes the file with it: the test writes what it found beside the program

namespace
{

// the case of a palette: what ui_layer hands over of the settings
struct Look
{
	int palette;
	int accent;
	float opacity;
	float scale;
};

// style-dump-begin
void line(std::string &text, char const *name, float const value)
{
	text += std::format("{} {:.7g}\n", name, value);
}

void line(std::string &text, char const *name, ImVec2 const &value)
{
	text += std::format("{} {:.7g} {:.7g}\n", name, value.x, value.y);
}

void line(std::string &text, char const *name, int const value)
{
	text += std::format("{} {}\n", name, value);
}

#define STYLE_LINE(member) line(text, #member, style.member)

// every member of the style, a line each
std::string dump(ImGuiStyle const &style)
{
	std::string text;
	STYLE_LINE(Alpha);
	STYLE_LINE(DisabledAlpha);
	STYLE_LINE(WindowPadding);
	STYLE_LINE(WindowRounding);
	STYLE_LINE(WindowBorderSize);
	STYLE_LINE(WindowBorderHoverPadding);
	STYLE_LINE(WindowMinSize);
	STYLE_LINE(WindowTitleAlign);
	line(text, "WindowMenuButtonPosition", static_cast<int>(style.WindowMenuButtonPosition));
	STYLE_LINE(ChildRounding);
	STYLE_LINE(ChildBorderSize);
	STYLE_LINE(PopupRounding);
	STYLE_LINE(PopupBorderSize);
	STYLE_LINE(FramePadding);
	STYLE_LINE(FrameRounding);
	STYLE_LINE(FrameBorderSize);
	STYLE_LINE(ItemSpacing);
	STYLE_LINE(ItemInnerSpacing);
	STYLE_LINE(CellPadding);
	STYLE_LINE(TouchExtraPadding);
	STYLE_LINE(IndentSpacing);
	STYLE_LINE(ColumnsMinSpacing);
	STYLE_LINE(ScrollbarSize);
	STYLE_LINE(ScrollbarRounding);
	STYLE_LINE(GrabMinSize);
	STYLE_LINE(GrabRounding);
	STYLE_LINE(LogSliderDeadzone);
	STYLE_LINE(ImageBorderSize);
	STYLE_LINE(TabRounding);
	STYLE_LINE(TabBorderSize);
	STYLE_LINE(TabCloseButtonMinWidthSelected);
	STYLE_LINE(TabCloseButtonMinWidthUnselected);
	STYLE_LINE(TabBarBorderSize);
	STYLE_LINE(TabBarOverlineSize);
	STYLE_LINE(TableAngledHeadersAngle);
	STYLE_LINE(TableAngledHeadersTextAlign);
	line(text, "ColorButtonPosition", static_cast<int>(style.ColorButtonPosition));
	STYLE_LINE(ButtonTextAlign);
	STYLE_LINE(SelectableTextAlign);
	STYLE_LINE(SeparatorTextBorderSize);
	STYLE_LINE(SeparatorTextAlign);
	STYLE_LINE(SeparatorTextPadding);
	STYLE_LINE(DisplayWindowPadding);
	STYLE_LINE(DisplaySafeAreaPadding);
	STYLE_LINE(DockingSeparatorSize);
	STYLE_LINE(MouseCursorScale);
	line(text, "AntiAliasedLines", style.AntiAliasedLines ? 1 : 0);
	line(text, "AntiAliasedLinesUseTex", style.AntiAliasedLinesUseTex ? 1 : 0);
	line(text, "AntiAliasedFill", style.AntiAliasedFill ? 1 : 0);
	STYLE_LINE(CurveTessellationTol);
	STYLE_LINE(CircleTessellationMaxError);
	for (int colour = 0; colour < ImGuiCol_COUNT; ++colour)
	{
		auto const &value{style.Colors[colour]};
		text += std::format("{} {:.7g} {:.7g} {:.7g} {:.7g}\n", ImGui::GetStyleColorName(colour), value.x, value.y, value.z, value.w);
	}
	STYLE_LINE(HoverStationaryDelay);
	STYLE_LINE(HoverDelayShort);
	STYLE_LINE(HoverDelayNormal);
	STYLE_LINE(HoverFlagsForTooltipMouse);
	STYLE_LINE(HoverFlagsForTooltipNav);
	return text;
}

#undef STYLE_LINE

// the four palettes, the rounded ones also with the accent of a work mode, a window less see-through than their least and at another
// scale of the interface
constexpr std::array<Look, 8> looks{{{0, -1, 0.94f, 1.0f}, {1, -1, 0.94f, 1.0f}, {2, -1, 0.94f, 1.0f}, {3, -1, 0.94f, 1.0f},
                       {0, -1, 0.5f, 1.5f},  {1, -1, 0.5f, 1.5f},  {2, 0x12866a, 0.5f, 1.5f}, {3, 0x2bc49b, 0.5f, 1.5f}}};

template <typename Apply_> std::string dumpLooks(Apply_ const &apply)
{
	std::string text;
	for (auto const &look : looks)
	{
		ImGui::CreateContext();
		apply(look);
		text += std::format("palette {} accent {:x} opacity {:.7g} scale {:.7g}\n", look.palette, look.accent, look.opacity, look.scale);
		text += dump(ImGui::GetStyle());
		ImGui::DestroyContext();
	}
	return text;
}
// style-dump-end

} // namespace

TEST_CASE("ui style: the four palettes set every size and colour of the interface as before the move out of ui_layer")
{
	auto const found{dumpLooks([](Look const &look) {
		ui_style::SetGeometry(ui_style::Rounded(look.palette), look.scale);
		ui_style::SetColours(look.palette, look.accent, look.opacity);
	})};
	std::ifstream file{EU07_UNIT_TESTS_DATA "/ui_style_palettes.txt"};
	std::istringstream lines{found};
	std::string expected;
	std::string line;
	std::string look;
	std::size_t count{0};
	std::size_t different{0};
	while (std::getline(lines, line))
	{
		REQUIRE(std::getline(file, expected));
		if (false == expected.empty() && expected.back() == '\r')
			expected.pop_back();
		if (line.starts_with("palette"))
			look = line;
		CAPTURE(look);
		CHECK(line == expected);
		different += line == expected ? 0 : 1;
		++count;
	}
	CHECK_FALSE(std::getline(file, expected));
	CHECK(count == std::size(looks) * (1 + 56 + ImGuiCol_COUNT));
	if (different > 0)
		std::ofstream{"ui_style_palettes.found.txt"} << found;
}

TEST_CASE("ui style: the accents of the work modes, brighter on the dark panels")
{
	CHECK(ui_style::blue.On(false) == 0x2a55e5);
	CHECK(ui_style::blue.On(true) == 0x5b82ff);
	CHECK(ui_style::teal.On(true) == 0x2bc49b);
	CHECK_FALSE(ui_style::Rounded(ui_style::green));
	CHECK_FALSE(ui_style::Rounded(ui_style::amber));
	CHECK(ui_style::Rounded(ui_style::light));
	CHECK(ui_style::Rounded(ui_style::dark));
}

TEST_CASE("ui style: a text in a colour of the dark panels is darkened to be read on the light ones alone")
{
	auto const luminance = [](ImVec4 const &of) { return 0.2126f * std::pow(of.x, 2.2f) + 0.7152f * std::pow(of.y, 2.2f) + 0.0722f * std::pow(of.z, 2.2f); };
	ImVec4 const yellow{1.0f, 0.83f, 0.3f, 1.0f};
	ImVec4 const navy{0.05f, 0.1f, 0.3f, 1.0f};
	ImGui::CreateContext();
	for (auto const palette : {ui_style::green, ui_style::amber, ui_style::light, ui_style::dark})
	{
		ui_style::SetColours(palette, -1, 1.0f);
		CAPTURE(palette);
		auto const ink{ui_style::Ink(yellow)};
		CHECK((ink.x == yellow.x) == (palette != ui_style::light));
		CHECK(ui_style::Ink(navy).x == navy.x);
		if (palette == ui_style::light)
			CHECK((luminance(ImGui::GetStyle().Colors[ImGuiCol_WindowBg]) + 0.05f) / (luminance(ink) + 0.05f) >= 4.49f);
	}
	ImGui::DestroyContext();
}
