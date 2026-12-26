/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "tools/package/packagesettings.h"

#include <cstdlib>
#include <fstream>
#include <string_view>

#include "editor/editorSettings.hpp"
#include "tools/package/packagelook.h"
#include "utilities/utilities.h"

namespace package_tool {

namespace {

bool systemPolish() {
#ifdef _WIN32
	return PRIMARYLANGID(GetUserDefaultUILanguage()) == LANG_POLISH;
#else
	for (auto const *const name : {"LC_ALL", "LC_MESSAGES", "LANG"}) {
		if (auto const *const value{std::getenv(name)}; value != nullptr && *value != '\0')
			return std::string_view{value}.starts_with("pl");
	}
	return false;
#endif
}

} // namespace

std::optional<int> EditorPalette() {
	editorSettings settings;
	return settings.load() ? std::optional{settings.palette()} : std::nullopt;
}

bool GamePolish(std::filesystem::path const &programFolder) {
	for (auto const &file : {user_config_path("eu07.ini"), programFolder / "eu07.ini"}) {
		std::ifstream settings{file};
		if (false == settings.is_open())
			continue;
		auto const language{LanguageIn(settings)};
		return language.empty() || language.starts_with("pl");
	}
	return systemPolish();
}

std::filesystem::path SettingsFile() {
	return user_config_path("eu07_package.ini");
}

} // namespace package_tool
