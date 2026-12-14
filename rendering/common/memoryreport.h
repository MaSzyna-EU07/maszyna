/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

// what the process and its parts keep in memory, in lines of text: the process as the system counts it, the copies of the textures
// and of the geometry kept in the process, the models, the scenery, the sounds, and with debug.memorystats what the program took
// with new and the places which took the large blocks. for the self-test (memory) of both renderers

#include <string>
#include <vector>

class texture_bank;

namespace gfx {

class geometrybank_manager;

std::vector<std::string> memory_report( texture_bank const *Textures, geometrybank_manager const &Geometry );
// the shapes of the scenery in the compact layout (gfx.geometry.compact) and those of them taken from the cache of the shapes, none
// when no shape is
std::vector<std::string> CompactShapeLines();

} // namespace gfx
