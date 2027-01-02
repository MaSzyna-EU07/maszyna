/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <limits>

#include <glm/glm.hpp>

namespace gfx
{

// how many times more detail along one axis than along the other the filtering of the textures takes at most (anisotropicfiltering): where
// a texture is stretched more than that along one of them, as on a wire, the card takes a smaller level than that axis alone would want
constexpr float largestAnisotropy{16.f};
// how many times longer than the other one a side of a texture may be for the levels of it to be left out
constexpr float largestAspect{8.f};

// the metres one repeat of a texture takes on a mesh along each axis of the texture, where it's stretched the most (a hundredth of
// the area left out: single faces mapped to a spot of the texture stretch it without end), no more than largestAnisotropy times what
// it takes along the other axis there
struct TextureSpan
{
	float u{0.f};
	float v{0.f};
	// the same for a texture with that side the longer one, up to largestAspect times: as many times more
	float longu{0.f};
	float longv{0.f};

	void Widen(TextureSpan const &Other, float Scale = 1.f);
	TextureSpan Scaled(float Scale) const;
};

// how much smaller a texture may be when it's seen from no nearer than this: the margin for the camera coming closer, for the edges
// of the view, and for what draws it sharper than the screen does (the shadow maps near by)
constexpr float textureLevelMargin{2.f};
// no texture goes below this many texels across
constexpr int smallestTextureLevel{128};

// what a mesh shows of its texture, and the box around it
struct MeshSpan
{
	TextureSpan texture;
	glm::vec3 low{std::numeric_limits<float>::max()};
	glm::vec3 high{std::numeric_limits<float>::lowest()};
};

// how far Point is from the box, in the world Placement puts both in; no more than it is where that stretches the axes unevenly
float DistanceToBox(glm::vec3 const &Point, glm::vec3 const &Low, glm::vec3 const &High, glm::mat3 const &Placement);

// the levels of a texture of Width x Height texels, the largest ones, which aren't needed where a repeat of it takes Pixels at most
int SpareTextureLevels(int Width, int Height, TextureSpan const &Pixels);

} // namespace gfx
