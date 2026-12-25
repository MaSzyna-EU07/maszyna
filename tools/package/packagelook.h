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
#include <iosfwd>
#include <optional>
#include <string>

#include "imgui/imgui.h"

// the look of eu07-package's window: the light or the dark palette of the scenery editor (application/uistyle.h), its fonts and its
// scale, and the choice of the palette and of the language, kept in a file of the tool's own
namespace package_tool {

// the palette chosen: the editor's (the dark one where the editor has none of the rounded ones, or no settings), or one of the tool's
enum class Palette { asEditor, dark, light };

// the language chosen: the game's (that of the system where the game has no settings), or one of the tool's
enum class Language { asGame, polish, english };

// what the tool keeps in a file of its own
struct Settings {
	Palette palette{Palette::asEditor};
	Language language{Language::asGame};
	friend bool operator==(Settings const &, Settings const &) = default;
};
// the choices kept in the file, the first of each for no file or a word this build doesn't know; false if it can't be written
Settings ReadSettings(std::filesystem::path const &file);
bool WriteSettings(std::filesystem::path const &file, Settings const &settings);
// the lang of an eu07.ini read from the stream, empty for none
std::string LanguageIn(std::istream &settings);
// whether the window is dark with the choice, the editor having the palette given (none for no settings of the editor)
bool DarkPanels(Palette palette, std::optional<int> editorPalette);

struct Look {
	Settings settings;
	// the palette of the editor (editorSettings::palette()), none where it has no settings
	std::optional<int> editorPalette;
	// whether the game, or the system without it, speaks Polish
	bool gamePolish{false};
	// of the interface, as the monitor scales the window
	float scale{1.f};
	// the font of the interface is the first of the atlas; the bold one of the headings and the one of the statements and the hashes,
	// nullptr for the first
	ImFont *bold{nullptr};
	ImFont *mono{nullptr};

	bool Dark() const { return DarkPanels(settings.palette, editorPalette); }
	bool Polish() const { return settings.language == Language::asGame ? gamePolish : settings.language == Language::polish; }
};

} // namespace package_tool
