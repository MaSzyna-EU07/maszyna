/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "application/uistyle.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <iterator>

namespace ui_style
{

namespace
{

// the colour from mixed with the colour to, amount of to from 0 to 1
int mix(int const from, int const to, float const amount)
{
	auto const channel = [from, to, amount](int const shift) {
		auto const a{static_cast<float>((from >> shift) & 0xff)};
		auto const b{static_cast<float>((to >> shift) & 0xff)};
		return static_cast<int>(std::lround(std::lerp(a, b, amount))) << shift;
	};
	return channel(16) | channel(8) | channel(0);
}

// the light or the dark palette of the editor, its accent the colour of the work mode
void roundedColours(bool const darkPanels, int const accentGiven, float const opacityGiven)
{
	struct tones
	{
		int text;
		int muted;
		int panel;
		int popup;
		int field;
		int fieldhover;
		int fieldactive;
		int line;
		int grab;
		int grabhover;
	};
	tones const lightTones{0x15181e, 0x8a93a2, 0xffffff, 0xffffff, 0xeff1f5, 0xe5e8ee, 0xdde1e8, 0xe3e6eb, 0xc9ced6, 0xaeb4be};
	tones const darkTones{0xeef0f4, 0x747d8b, 0x1a1d23, 0x1d2026, 0x2a2e36, 0x333842, 0x3b414c, 0x2c3038, 0x3b414c, 0x4a515e};
	auto const &t{darkPanels ? darkTones : lightTones};
	auto accent{darkPanels ? blue.onDark : blue.onLight};
	if (accentGiven >= 0)
		accent = accentGiven;
	// the accent laid thinly over the panel: chosen rows, headers, tabs
	auto const soft{mix(t.panel, accent, darkPanels ? 0.24f : 0.14f)};
	auto const softer{mix(t.panel, accent, darkPanels ? 0.15f : 0.08f)};
	auto const strong{mix(t.panel, accent, darkPanels ? 0.36f : 0.24f)};
	auto const bright{mix(accent, 0xffffff, darkPanels ? 0.2f : 0.0f)};
	// the windows float over the 3d view: a little more opaque than the flat ones, to keep the text readable
	auto const opacity{std::max(opacityGiven, 0.9f)};

	auto *colors{ImGui::GetStyle().Colors};
	colors[ImGuiCol_Text] = Colour(t.text);
	colors[ImGuiCol_TextDisabled] = Colour(t.muted);
	colors[ImGuiCol_WindowBg] = Colour(t.panel, opacity);
	colors[ImGuiCol_ChildBg] = ImVec4(0.0f, 0.0f, 0.0f, 0.0f);
	colors[ImGuiCol_PopupBg] = Colour(t.popup, 0.99f);
	colors[ImGuiCol_Border] = darkPanels ? ImVec4(0.0f, 0.0f, 0.0f, 0.45f) : ImVec4(0.07f, 0.09f, 0.14f, 0.10f);
	colors[ImGuiCol_BorderShadow] = ImVec4(0.0f, 0.0f, 0.0f, 0.0f);
	colors[ImGuiCol_FrameBg] = Colour(t.field);
	colors[ImGuiCol_FrameBgHovered] = Colour(t.fieldhover);
	colors[ImGuiCol_FrameBgActive] = Colour(t.fieldactive);
	colors[ImGuiCol_TitleBg] = Colour(t.panel, opacity);
	colors[ImGuiCol_TitleBgActive] = Colour(t.panel, opacity);
	colors[ImGuiCol_TitleBgCollapsed] = Colour(t.panel, 0.75f);
	colors[ImGuiCol_MenuBarBg] = Colour(t.panel, opacity);
	colors[ImGuiCol_ScrollbarBg] = ImVec4(0.0f, 0.0f, 0.0f, 0.0f);
	colors[ImGuiCol_ScrollbarGrab] = Colour(t.grab);
	colors[ImGuiCol_ScrollbarGrabHovered] = Colour(t.grabhover);
	colors[ImGuiCol_ScrollbarGrabActive] = Colour(accent);
	colors[ImGuiCol_CheckMark] = Colour(bright);
	colors[ImGuiCol_SliderGrab] = Colour(accent);
	colors[ImGuiCol_SliderGrabActive] = Colour(bright);
	colors[ImGuiCol_Button] = Colour(t.field);
	colors[ImGuiCol_ButtonHovered] = Colour(t.fieldhover);
	colors[ImGuiCol_ButtonActive] = Colour(strong);
	colors[ImGuiCol_Header] = Colour(soft);
	colors[ImGuiCol_HeaderHovered] = Colour(softer);
	colors[ImGuiCol_HeaderActive] = Colour(strong);
	colors[ImGuiCol_Separator] = Colour(t.line);
	colors[ImGuiCol_SeparatorHovered] = Colour(accent);
	colors[ImGuiCol_SeparatorActive] = Colour(bright);
	colors[ImGuiCol_ResizeGrip] = ImVec4(0.0f, 0.0f, 0.0f, 0.0f);
	colors[ImGuiCol_ResizeGripHovered] = Colour(accent, 0.6f);
	colors[ImGuiCol_ResizeGripActive] = Colour(accent);
	colors[ImGuiCol_Tab] = Colour(t.field);
	colors[ImGuiCol_TabHovered] = Colour(t.fieldhover);
	colors[ImGuiCol_TabActive] = Colour(soft);
	colors[ImGuiCol_TabUnfocused] = Colour(t.field);
	colors[ImGuiCol_TabUnfocusedActive] = Colour(softer);
	colors[ImGuiCol_TabSelectedOverline] = Colour(accent);
	colors[ImGuiCol_TabDimmedSelectedOverline] = Colour(soft);
	colors[ImGuiCol_PlotLines] = Colour(accent);
	colors[ImGuiCol_PlotLinesHovered] = Colour(bright);
	colors[ImGuiCol_PlotHistogram] = Colour(accent);
	colors[ImGuiCol_PlotHistogramHovered] = Colour(bright);
	colors[ImGuiCol_TableHeaderBg] = Colour(t.field);
	colors[ImGuiCol_TableBorderStrong] = Colour(t.line);
	colors[ImGuiCol_TableBorderLight] = Colour(t.line);
	colors[ImGuiCol_TableRowBg] = ImVec4(0.0f, 0.0f, 0.0f, 0.0f);
	colors[ImGuiCol_TableRowBgAlt] = Colour(t.field, 0.5f);
	colors[ImGuiCol_TextSelectedBg] = Colour(accent, 0.35f);
	colors[ImGuiCol_DragDropTarget] = Colour(accent, 0.9f);
	colors[ImGuiCol_NavHighlight] = Colour(accent);
	colors[ImGuiCol_NavWindowingHighlight] = ImVec4(1.0f, 1.0f, 1.0f, 0.7f);
	colors[ImGuiCol_NavWindowingDimBg] = ImVec4(0.8f, 0.8f, 0.8f, 0.2f);
	colors[ImGuiCol_ModalWindowDimBg] = Colour(0x15181e, 0.35f);
	colors[ImGuiCol_DockingPreview] = Colour(accent, 0.5f);
	colors[ImGuiCol_DockingEmptyBg] = ImVec4(0.0f, 0.0f, 0.0f, 0.0f);
}

// the green or the amber palette
void flatColours(int const palette, float const opacity)
{
	auto const editor{palette == amber};
	// palette shared with the MaSzyna starter: flat dark panels, thin borders, green accents; the one of the editor
	// has amber accents on cooler grey panels
	int const panel{editor ? 0x1f2226 : 0x1e2327}; // window background
	int const base{editor ? 0x1b1d21 : 0x15171b}; // darker background, between panels
	int const header{editor ? 0x2c3036 : 0x2a3036}; // section headers, hovered items
	int const border{editor ? 0x3a3f47 : 0x3a424a};
	int const field{editor ? 0x15171a : 0x121517}; // input fields, combos
	int const accent{editor ? 0xb07a1c : 0x177f00}; // selection, active elements
	int const accentbright{editor ? 0xe5a73a : 0x41c400}; // marks: checkmarks, active tab underline
	int const accentdim{editor ? 0x5a4319 : 0x164b0e};

	ImVec4 *colors = ImGui::GetStyle().Colors;

	colors[ImGuiCol_Text] = Colour(editor ? 0xe6e8eb : 0xffffff);
	colors[ImGuiCol_TextDisabled] = Colour(editor ? 0x8a929c : 0xa0a0a2);
	colors[ImGuiCol_WindowBg] = Colour(panel, opacity); // ui.bg.opacity from config file
	colors[ImGuiCol_ChildBg] = ImVec4(0.00f, 0.00f, 0.00f, 0.00f);
	colors[ImGuiCol_PopupBg] = Colour(base, 0.98f);
	colors[ImGuiCol_Border] = Colour(border);
	colors[ImGuiCol_BorderShadow] = ImVec4(0.00f, 0.00f, 0.00f, 0.00f);
	colors[ImGuiCol_FrameBg] = Colour(field);
	colors[ImGuiCol_FrameBgHovered] = Colour(header);
	colors[ImGuiCol_FrameBgActive] = Colour(border);
	colors[ImGuiCol_TitleBg] = Colour(base);
	colors[ImGuiCol_TitleBgActive] = Colour(header);
	colors[ImGuiCol_TitleBgCollapsed] = Colour(base, 0.75f);
	colors[ImGuiCol_MenuBarBg] = Colour(panel);
	colors[ImGuiCol_ScrollbarBg] = Colour(base, 0.60f);
	colors[ImGuiCol_ScrollbarGrab] = Colour(border);
	colors[ImGuiCol_ScrollbarGrabHovered] = Colour(0x5a636c);
	colors[ImGuiCol_ScrollbarGrabActive] = Colour(0x858585);
	colors[ImGuiCol_CheckMark] = Colour(accentbright);
	colors[ImGuiCol_SliderGrab] = Colour(accent);
	colors[ImGuiCol_SliderGrabActive] = Colour(accentbright);
	colors[ImGuiCol_Button] = Colour(header);
	colors[ImGuiCol_ButtonHovered] = Colour(border);
	colors[ImGuiCol_ButtonActive] = Colour(accent);
	// shared by section headers and selected list items
	colors[ImGuiCol_Header] = Colour(header);
	colors[ImGuiCol_HeaderHovered] = Colour(accentdim);
	colors[ImGuiCol_HeaderActive] = Colour(accent);
	colors[ImGuiCol_Separator] = Colour(border);
	colors[ImGuiCol_SeparatorHovered] = Colour(accent);
	colors[ImGuiCol_SeparatorActive] = Colour(accentbright);
	colors[ImGuiCol_ResizeGrip] = Colour(border, 0.50f);
	colors[ImGuiCol_ResizeGripHovered] = Colour(accent);
	colors[ImGuiCol_ResizeGripActive] = Colour(accentbright);
	colors[ImGuiCol_Tab] = Colour(header);
	colors[ImGuiCol_TabHovered] = Colour(border);
	colors[ImGuiCol_TabActive] = Colour(accent); // also the line under the tab bar
	colors[ImGuiCol_TabUnfocused] = Colour(header);
	colors[ImGuiCol_TabUnfocusedActive] = Colour(accentdim);
	// imgui 1.90+ marks the selected tab with a line over it as well, in the same colours
	colors[ImGuiCol_TabSelectedOverline] = Colour(accent);
	colors[ImGuiCol_TabDimmedSelectedOverline] = Colour(accentdim);
	colors[ImGuiCol_PlotLines] = ImVec4(0.61f, 0.61f, 0.61f, 1.00f);
	colors[ImGuiCol_PlotLinesHovered] = ImVec4(1.00f, 0.43f, 0.35f, 1.00f);
	colors[ImGuiCol_PlotHistogram] = ImVec4(0.90f, 0.70f, 0.00f, 1.00f);
	colors[ImGuiCol_PlotHistogramHovered] = ImVec4(1.00f, 0.60f, 0.00f, 1.00f);
	colors[ImGuiCol_TextSelectedBg] = Colour(accent, 0.60f);
	colors[ImGuiCol_DragDropTarget] = Colour(accentbright, 0.90f);
	colors[ImGuiCol_NavHighlight] = Colour(accentbright);
	colors[ImGuiCol_NavWindowingHighlight] = ImVec4(1.00f, 1.00f, 1.00f, 0.70f);
	colors[ImGuiCol_NavWindowingDimBg] = ImVec4(0.80f, 0.80f, 0.80f, 0.20f);
	colors[ImGuiCol_ModalWindowDimBg] = Colour(base, 0.60f);
	// where a dragged window would be docked, and an empty dock node
	colors[ImGuiCol_DockingPreview] = Colour(accentbright, 0.70f);
	colors[ImGuiCol_DockingEmptyBg] = Colour(base);
}

} // namespace

ImVec4 Colour(int const rgb, float const alpha)
{
	return ImVec4(((rgb >> 16) & 0xff) / 255.0f, ((rgb >> 8) & 0xff) / 255.0f, (rgb & 0xff) / 255.0f, alpha);
}

ImVec4 Ink(ImVec4 const &colour)
{
	auto const luminance = [](ImVec4 const &of) { return 0.2126f * std::pow(of.x, 2.2f) + 0.7152f * std::pow(of.y, 2.2f) + 0.0722f * std::pow(of.z, 2.2f); };
	auto const behind{luminance(ImGui::GetStyle().Colors[ImGuiCol_WindowBg])};
	// the contrast of 4.5 : 1 a text of this size is read at
	auto const most{(behind + 0.05f) / 4.5f - 0.05f};
	auto const own{luminance(colour)};
	if (behind < 0.5f || own <= most)
		return colour;
	auto const darker{std::pow(most / own, 1.0f / 2.2f)};
	return {colour.x * darker, colour.y * darker, colour.z * darker, colour.w};
}

void SetGeometry(bool const rounded, float const scale)
{
	auto &style = ImGui::GetStyle();
	// the sizes start again from those of imgui, they are scaled below
	std::array<ImVec4, ImGuiCol_COUNT> colors{};
	std::ranges::copy(style.Colors, colors.begin());
	style = ImGuiStyle();
	std::ranges::copy(colors, std::begin(style.Colors));
	if (rounded)
	{
		style.WindowRounding = 12.0f;
		style.ChildRounding = 10.0f;
		style.FrameRounding = 7.0f;
		style.PopupRounding = 10.0f;
		style.ScrollbarRounding = 12.0f;
		style.GrabRounding = 7.0f;
		style.TabRounding = 7.0f;
		style.WindowBorderSize = 1.0f;
		style.ChildBorderSize = 0.0f;
		style.PopupBorderSize = 1.0f;
		style.FrameBorderSize = 0.0f;
		style.TabBorderSize = 0.0f;
		style.TabBarBorderSize = 0.0f;
		style.WindowPadding = ImVec2(12.0f, 12.0f);
		style.FramePadding = ImVec2(9.0f, 5.0f);
		style.ItemSpacing = ImVec2(8.0f, 7.0f);
		style.ItemInnerSpacing = ImVec2(6.0f, 5.0f);
		style.CellPadding = ImVec2(6.0f, 4.0f);
		style.IndentSpacing = 18.0f;
		style.ScrollbarSize = 12.0f;
		style.GrabMinSize = 12.0f;
		style.SeparatorTextBorderSize = 1.0f;
		style.DockingSeparatorSize = 4.0f;
	}
	else
	{
		style.WindowRounding = 0.0f;
		style.ChildRounding = 0.0f;
		style.FrameRounding = 0.0f;
		style.PopupRounding = 0.0f;
		style.ScrollbarRounding = 0.0f;
		style.GrabRounding = 0.0f;
		style.TabRounding = 0.0f;
		style.WindowBorderSize = 1.0f;
		style.ChildBorderSize = 1.0f;
		style.PopupBorderSize = 1.0f;
		style.FrameBorderSize = 1.0f;
		style.TabBorderSize = 0.0f;
	}
	style.ScaleAllSizes(scale);
}

void SetColours(int const palette, int const accent, float const opacity)
{
	if (Rounded(palette))
		roundedColours(palette == dark, accent, opacity);
	else
		flatColours(palette, opacity);
}

void DrawShadow(ImDrawList &list, ImVec2 const position, ImVec2 const size, float const rounding, float const scale, bool const darkPanels)
{
	// a few rounded rectangles, wider and fainter
	constexpr int layers{6};
	for (int layer = layers; layer > 0; --layer)
	{
		auto const spread{static_cast<float>(layer) * 2.5f * scale};
		auto const drop{static_cast<float>(layer) * 1.2f * scale};
		auto const alpha{static_cast<int>((darkPanels ? 34.0f : 16.0f) * (1.0f - static_cast<float>(layer - 1) / layers))};
		list.AddRectFilled(ImVec2(position.x - spread, position.y - spread + drop), ImVec2(position.x + size.x + spread, position.y + size.y + spread + drop), IM_COL32(10, 14, 22, alpha), rounding + spread);
	}
}

void IslandHeading(char const *kind, char const *name, ImFont *const bold)
{
	ImGui::TextDisabled("%s", kind);
	if (name == nullptr || *name == 0)
	{
		ImGui::Spacing();
		return;
	}
	if (bold != nullptr)
	{
		ImGui::PushFont(bold);
		ImGui::TextUnformatted(name);
		ImGui::PopFont();
	}
	else
		ImGui::TextUnformatted(name);
	ImGui::Spacing();
}

void DrawHistoryArrow(ImDrawList &list, ImVec2 const centre, float const radius, bool const redo, ImU32 const colour, float const scale)
{
	auto const direction{redo ? -1.0f : 1.0f};
	ImVec2 const from{centre.x + direction * radius, centre.y + radius * 0.9f};
	ImVec2 const to{centre.x - direction * radius * 0.2f, centre.y - radius * 0.55f};
	list.AddBezierCubic(from, ImVec2(centre.x + direction * radius * 1.6f, centre.y + radius * 0.2f), ImVec2(centre.x + direction * radius * 1.2f, centre.y - radius * 0.6f), to, colour, 1.8f * scale);
	list.AddLine(to, ImVec2(to.x - direction * radius * 0.9f, to.y), colour, 1.8f * scale);
	list.AddTriangleFilled(ImVec2(to.x - direction * radius * 1.45f, to.y), ImVec2(to.x - direction * radius * 0.75f, to.y - radius * 0.5f), ImVec2(to.x - direction * radius * 0.75f, to.y + radius * 0.5f), colour);
}

float DrawKeyCap(ImDrawList &list, ImVec2 const position, char const *key, ImU32 const colour, float const scale)
{
	auto const text{ImGui::CalcTextSize(key)};
	auto const padx{4.0f * scale};
	auto const pady{1.0f * scale};
	ImVec2 const min{position.x, position.y - text.y * 0.5f - pady};
	ImVec2 const max{position.x + text.x + 2.0f * padx, position.y + text.y * 0.5f + pady + 1.0f * scale};
	list.AddRect(min, max, (colour & ~IM_COL32_A_MASK) | IM_COL32(0, 0, 0, 90), 4.0f * scale, 0, 1.0f * scale);
	list.AddText(ImVec2(min.x + padx, min.y + pady), colour, key);
	return max.x - min.x;
}

float KeyCapWidth(char const *key, float const scale)
{
	return ImGui::CalcTextSize(key).x + 8.0f * scale;
}

} // namespace ui_style
