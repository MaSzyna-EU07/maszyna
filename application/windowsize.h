/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <algorithm>

#include <glm/vec2.hpp>

// the size of the main window of a game whose settings give none, as without eu07.ini
inline glm::ivec2 const default_window_size{1280, 720};

// the size to make the main window with: the one of the settings, if both its width and its height are over zero. otherwise that of the
// Screen in full screen, or the default one in a window, no larger than the Screen ({0, 0}: a computer without one)
inline glm::ivec2 MainWindowSize(glm::ivec2 const &Set, glm::ivec2 const &Screen, bool const Fullscreen)
{
	if (Set.x > 0 && Set.y > 0)
	{
		return Set;
	}
	if (Screen.x <= 0 || Screen.y <= 0)
	{
		return default_window_size;
	}
	return Fullscreen ? Screen : glm::ivec2{std::min(default_window_size.x, Screen.x), std::min(default_window_size.y, Screen.y)};
}
