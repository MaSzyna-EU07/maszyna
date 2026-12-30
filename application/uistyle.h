/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include "imgui/imgui.h"

// the look of the user interface on Dear ImGui alone, without the settings and the rest of the game: the palettes, the sizes of the
// elements and the small pictures drawn by hand. shared by the interface of the game and the editor (ui_layer, editor_ui) and by
// eu07-package (tools/package), which both hand it the opacity, the accent and the scale
namespace ui_style
{

// the palettes, by the numbers the settings keep: the green one shared with the starter, the amber one of the editor, both flat, and
// the light and the dark one of the editor with rounded, padded elements and an accent
inline constexpr int green{0};
inline constexpr int amber{1};
inline constexpr int light{2};
inline constexpr int dark{3};

constexpr bool Rounded(int const palette)
{
	return palette == light || palette == dark;
}

// an accent as 0xRRGGBB, on the light panels and, brighter, on the dark ones
struct Accent
{
	int onLight;
	int onDark;

	constexpr int On(bool const darkPanels) const
	{
		return darkPanels ? onDark : onLight;
	}
};
// the accents of the work modes of the editor
inline constexpr Accent teal{0x12866a, 0x2bc49b};
inline constexpr Accent blue{0x2a55e5, 0x5b82ff};
inline constexpr Accent orange{0xe0601a, 0xff8a45};
inline constexpr Accent leaf{0x4f8a1f, 0x86c447};
inline constexpr Accent violet{0x7447d1, 0xb48cff};
inline constexpr Accent gold{0xb08300, 0xf2c230};
inline constexpr Accent sky{0x0b7fa6, 0x45c4ee};
inline constexpr Accent pink{0xc2185b, 0xf06292};

// 0xRRGGBB as a colour of imgui
ImVec4 Colour(int rgb, float alpha = 1.0f);

// a colour of a text picked for the dark panels, dark enough to be read on the background of the windows in use; on the dark ones as it is
ImVec4 Ink(ImVec4 const &colour);

// the sizes of the elements in the style of the current context: flat and square with thin borders, or rounded, padded and without
// borders. they start from those of imgui, so the scale applies once; the colours stay
void SetGeometry(bool rounded, float scale);

// the colours of the palette in the style of the current context. accent: of the rounded palettes as 0xRRGGBB, below 0 their own;
// opacity: of the background of the windows, of the rounded palettes 0.9 at the least
void SetColours(int palette, int accent, float opacity);

// the soft shadow of an island (a window or a panel floating over what is behind it), drawn before it into the list behind it
void DrawShadow(ImDrawList &list, ImVec2 position, ImVec2 size, float rounding, float scale, bool darkPanels);

// what an island holds, small and faint, over its name in the bold font, if there is one; no name for a null or an empty one
void IslandHeading(char const *kind, char const *name, ImFont *bold);

// a hook of an arrow: back to the left for undo, on to the right for redo, radius its size from the centre
void DrawHistoryArrow(ImDrawList &list, ImVec2 centre, float radius, bool redo, ImU32 colour, float scale);

// a key of the keyboard as a small cap with its name, its left edge at the point, centred on its line; returns its width
float DrawKeyCap(ImDrawList &list, ImVec2 position, char const *key, ImU32 colour, float scale);
float KeyCapWidth(char const *key, float scale);

} // namespace ui_style
