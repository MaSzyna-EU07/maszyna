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
#include <sstream>
#include <string>
#include <string_view>
#include <system_error>
#include <utility>

#include "application/uistyle.h"

namespace package_tool {

namespace {

// the words of the choices in the file
constexpr std::array<std::pair<Palette, std::string_view>, 3> paletteWords{{{Palette::asEditor, "editor"}, {Palette::dark, "dark"}, {Palette::light, "light"}}};
constexpr std::array<std::pair<Language, std::string_view>, 3> languageWords{{{Language::asGame, "game"}, {Language::polish, "pl"}, {Language::english, "en"}}};

template <typename Choice_, std::size_t Count_> Choice_ choiceOf(std::array<std::pair<Choice_, std::string_view>, Count_> const &words, std::string_view const word) {
	auto const found{std::ranges::find(words, word, &std::pair<Choice_, std::string_view>::second)};
	return found == words.end() ? words.front().first : found->first;
}

template <typename Choice_, std::size_t Count_> std::string_view wordOf(std::array<std::pair<Choice_, std::string_view>, Count_> const &words, Choice_ const choice) {
	return std::ranges::find(words, choice, &std::pair<Choice_, std::string_view>::first)->second;
}

} // namespace

Settings ReadSettings(std::filesystem::path const &file) {
	Settings settings;
	std::ifstream stream{file};
	std::string key;
	std::string value;
	while (stream >> key >> value) {
		if (key == "colours")
			settings.palette = choiceOf(paletteWords, value);
		else if (key == "language")
			settings.language = choiceOf(languageWords, value);
	}
	return settings;
}

bool WriteSettings(std::filesystem::path const &file, Settings const &settings) {
	std::error_code error;
	std::filesystem::create_directories(file.parent_path(), error);
	std::ofstream stream{file, std::ios::trunc};
	stream << "colours " << wordOf(paletteWords, settings.palette) << "\nlanguage " << wordOf(languageWords, settings.language) << "\n";
	stream.flush();
	return stream.good();
}

std::string LanguageIn(std::istream &settings) {
	std::string line;
	while (std::getline(settings, line)) {
		std::istringstream words{line.substr(0, line.find("//"))};
		std::string key;
		std::string value;
		if (words >> key >> value && key == "lang") {
			std::erase(value, ';');
			return value;
		}
	}
	return {};
}

bool DarkPanels(Palette const palette, std::optional<int> const editorPalette) {
	if (palette == Palette::asEditor)
		return editorPalette != ui_style::light;
	return palette == Palette::dark;
}

} // namespace package_tool
