#pragma once

#include <algorithm>
#include <cstdint>

namespace vk14
{

// what decides how much of a texture goes to the gpu when its memory runs short
struct TextureBudget
{
	// the device memory in use and what the driver allows (VK_EXT_memory_budget); a budget of 0: not known
	std::uint64_t usage{0};
	std::uint64_t budget{0};
	// the bytes of the image with all the levels the file gives, the levels and the size of the first one
	std::uint64_t bytes{0};
	std::uint32_t levels{1};
	std::uint32_t width{1};
	std::uint32_t height{1};
};

// the share of the budget the textures fill up to with their whole levels
inline constexpr std::uint64_t textureBudgetPercent{90};
// the smaller side of a texture left out levels don't go below
inline constexpr std::uint32_t textureBudgetMinSide{128};

// how many of the first (largest) levels of a texture are left out so that it stays within the budget of the device memory: each one
// left out takes three quarters of the bytes away. at least one level stays, and the smaller side doesn't go below
// textureBudgetMinSide (unless the texture is smaller than that already)
inline std::uint32_t TextureLevelsSkipped(TextureBudget const &Texture, std::uint32_t const AtLeast = 0)
{
	auto const limit{Texture.budget / 100 * textureBudgetPercent};
	auto bytes{Texture.bytes};
	std::uint32_t skipped{0};
	auto const fits = [&Texture, limit](std::uint64_t const Bytes) { return (Texture.budget == 0) || (Texture.usage + Bytes <= limit); };
	while ((skipped < AtLeast) || (false == fits(bytes)))
	{
		auto const side{std::min(Texture.width, Texture.height) >> (skipped + 1)};
		if ((skipped + 1 >= Texture.levels) || (side < textureBudgetMinSide))
		{
			break;
		}
		++skipped;
		bytes /= 4;
	}
	return skipped;
}

} // namespace vk14
