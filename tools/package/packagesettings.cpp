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

#include "editor/editorSettings.hpp"
#include "utilities/utilities.h"

namespace package_tool {

std::optional<int> EditorPalette() {
	editorSettings settings;
	return settings.load() ? std::optional{settings.palette()} : std::nullopt;
}

std::filesystem::path SettingsFile() {
	return user_config_path("eu07_package.ini");
}

} // namespace package_tool
