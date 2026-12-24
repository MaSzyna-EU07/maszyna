/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <vector>

#include "world/RailProfileFile.h"

// the preview of a profile of the rails (world/RailProfileFile.h) in eu07-package: its outline across, the rail and the blade of a switch
// (the first and the second half of the points, as the game takes them), with the normals, drawn to scale into the height given
namespace package_tool {

void DrawRailProfile(std::vector<rail_profile::Point> const &points, float height);

} // namespace package_tool
