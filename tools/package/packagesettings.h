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

// the settings eu07-package shares with the scenery editor, in the folder of the settings of the game. apart from main.cpp, whose
// OpenGL is the one of GLFW and not of the game's headers
namespace package_tool {

// the palette of the scenery editor (editorSettings::palette()), none where it has no settings yet
std::optional<int> EditorPalette();
// the file of the tool's own settings (ReadPalette()), beside those of the editor; empty for no such folder
std::filesystem::path SettingsFile();

} // namespace package_tool
