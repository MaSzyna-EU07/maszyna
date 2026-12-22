/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <filesystem>
#include <optional>

#include "imgui/imgui.h"

// the look of eu07-package's window: the light or the dark palette of the scenery editor (application/uistyle.h), its fonts and its
// scale, and the choice of the palette, kept in a file of the tool's own
namespace package_tool {

// the palette chosen: the editor's (the dark one where the editor has none of the rounded ones, or no settings), or one of the tool's
enum class Palette { asEditor, dark, light };

// the choice kept in the file, the editor's palette for no file or a word this build doesn't know; false if it can't be written
Palette ReadPalette(std::filesystem::path const &file);
bool WritePalette(std::filesystem::path const &file, Palette palette);
// whether the window is dark with the choice, the editor having the palette given (none for no settings of the editor)
bool DarkPanels(Palette palette, std::optional<int> editorPalette);

struct Look {
	Palette palette{Palette::asEditor};
	// the palette of the editor (editorSettings::palette()), none where it has no settings
	std::optional<int> editorPalette;
	// of the interface, as the monitor scales the window
	float scale{1.f};
	// the font of the interface is the first of the atlas; the bold one of the headings and the one of the statements and the hashes,
	// nullptr for the first
	ImFont *bold{nullptr};
	ImFont *mono{nullptr};

	bool Dark() const { return DarkPanels(palette, editorPalette); }
};

} // namespace package_tool
