/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/


#include "stdafx.h"
#include "rendering/common/texturelevels.h"

#include <algorithm>

void gfx::TextureSpan::Widen(TextureSpan const &Other, float const Scale)
{
	u = std::max(u, Other.u * Scale);
	v = std::max(v, Other.v * Scale);
	longu = std::max(longu, Other.longu * Scale);
	longv = std::max(longv, Other.longv * Scale);
}

gfx::TextureSpan gfx::TextureSpan::Scaled(float const Scale) const
{
	return {.u = u * Scale, .v = v * Scale, .longu = longu * Scale, .longv = longv * Scale};
}

float gfx::DistanceToBox(glm::vec3 const &Point, glm::vec3 const &Low, glm::vec3 const &High, glm::mat3 const &Placement)
{
	auto const sides{glm::vec3{glm::length(Placement[0]), glm::length(Placement[1]), glm::length(Placement[2])}};
	auto const longest{std::max({sides.x, sides.y, sides.z})};
	auto const shortest{std::min({sides.x, sides.y, sides.z})};
	if (false == (longest > 0.f))
	{
		return 0.f;
	}
	// the point of the box nearest to it, which is the nearest in the world too unless the axes are stretched unevenly
	auto const nearest{glm::clamp(Point, Low, High)};
	return glm::length(Placement * (nearest - Point)) * shortest / longest;
}

int gfx::SpareTextureLevels(int const Width, int const Height, TextureSpan const &Pixels)
{
	auto const width{static_cast<float>(Width)};
	auto const height{static_cast<float>(Height)};
	if ((Width <= 0) || (Height <= 0) || (width > height * largestAspect) || (height > width * largestAspect))
	{
		return 0;
	}
	// of the axis which needs the more detail
	auto const across{Width > Height ? Pixels.longu : Pixels.u};
	auto const up{Height > Width ? Pixels.longv : Pixels.v};
	auto const ratio{std::min(width / std::max(across * textureLevelMargin, 1.f), height / std::max(up * textureLevelMargin, 1.f))};
	auto levels{0};
	while ((static_cast<float>(2 << levels) <= ratio) && ((std::max(Width, Height) >> (levels + 1)) >= smallestTextureLevel))
	{
		++levels;
	}
	return levels;
}
