/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <array>
#include <cstdint>

#include "rendering/common/blockcompression.h"

namespace gfx
{

// the texels of a block as a bc7 block, for the maps of values (normals, occlusion with roughness and metalness, specular with gloss).
// two of the modes of the format are used: 6, a line of 16 steps through the values of all the channels, and where it isn't close
// enough 5, with a line for three of the channels and one of its own for the fourth, which may be any of them
std::array<std::uint8_t, 16> EncodeBc7Block(TexelBlock const &Texels);

} // namespace gfx
