/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

namespace gfx
{

// a bias of the depth as the rasterizer adds it: Constant in units of the depth, Slope in slopes of the depth of the triangle. the
// depth is reversed, so a negative one takes the surface farther from the camera
struct DepthBias
{
	float constant{0.f};
	float slope{0.f};
};

// how much farther than it lies the vulkan renderer draws the depth of the opaque scene before its colour. the colour pass tests the
// true depth against it, so this is all it lets through: enough for what the programs of the two passes may work out apart (the
// position is invariant in both), and no more than that, because a surface this little behind another one passes as well, and the one
// drawn last covers the other where the colour pass doesn't write the depth. a whole slope is a pixel's worth of the surface: a sticker
// a millimetre off the body of a vehicle was lost under it a few metres away, a road five centimetres over the ground under the
// ground some eighty metres away
constexpr DepthBias prepassBias{-2.f, -1.f / 16.f};

} // namespace gfx
