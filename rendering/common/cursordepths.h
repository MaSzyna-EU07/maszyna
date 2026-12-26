/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <glm/glm.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>

namespace gfx
{

// the depths read back around the cursor of the editor, 0 outside the block
struct CursorDepths
{
	std::array<float, 9> depths{};
	glm::ivec2 size{0};

	float at(glm::ivec2 const Pixel) const
	{
		if ((Pixel.x < 0) || (Pixel.y < 0) || (Pixel.x >= size.x) || (Pixel.y >= size.y))
		{
			return 0.f;
		}
		return depths[static_cast<std::size_t>(Pixel.y * size.x + Pixel.x)];
	}
	// the slope of the depth along Step at Centre, whose depth is Pointdepth: of the two sides the smaller, 0 with none
	float slope(glm::ivec2 const Centre, float const Pointdepth, glm::ivec2 const Step) const
	{
		auto result{-1.f};
		for (auto const side : {-1, 1})
		{
			auto const other{at(Centre + Step * side)};
			if (other > 0.f)
			{
				auto const difference{std::abs(other - Pointdepth)};
				result = (result < 0.f ? difference : std::min(result, difference));
			}
		}
		return std::max(result, 0.f);
	}
};

} // namespace gfx
