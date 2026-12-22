/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "tools/package/packagelook.h"

#include <algorithm>
#include <array>
#include <fstream>
#include <string>
#include <string_view>
#include <system_error>
#include <utility>

#include "application/uistyle.h"

namespace package_tool {

namespace {

// the words of the choices in the file
constexpr std::array<std::pair<Palette, std::string_view>, 3> words{{{Palette::asEditor, "editor"}, {Palette::dark, "dark"}, {Palette::light, "light"}}};

} // namespace

Palette ReadPalette(std::filesystem::path const &file) {
	std::ifstream stream{file};
	std::string key;
	std::string value;
	while (stream >> key >> value) {
		if (key != "colours")
			continue;
		auto const found{std::ranges::find(words, std::string_view{value}, &std::pair<Palette, std::string_view>::second)};
		return found == words.end() ? Palette::asEditor : found->first;
	}
	return Palette::asEditor;
}

bool WritePalette(std::filesystem::path const &file, Palette const palette) {
	std::error_code error;
	std::filesystem::create_directories(file.parent_path(), error);
	std::ofstream stream{file, std::ios::trunc};
	stream << "colours " << std::ranges::find(words, palette, &std::pair<Palette, std::string_view>::first)->second << "\n";
	stream.flush();
	return stream.good();
}

bool DarkPanels(Palette const palette, std::optional<int> const editorPalette) {
	if (palette == Palette::asEditor)
		return editorPalette != ui_style::light;
	return palette == Palette::dark;
}

} // namespace package_tool
