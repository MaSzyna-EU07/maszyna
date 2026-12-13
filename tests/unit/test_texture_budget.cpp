#include "stdafx.h"

#include "doctest.h"

#include "rendering/vulkan14/vulkan14texturebudget.h"

namespace
{

constexpr std::uint64_t mib{1024ull * 1024};

// a 2048x2048 bc1 texture with its whole chain: 2 MiB and a third
vk14::TextureBudget bc1_2048(std::uint64_t const Usage, std::uint64_t const Budget)
{
	return vk14::TextureBudget{Usage, Budget, 2796200, 12, 2048, 2048};
}

} // namespace

TEST_CASE("texture budget: the whole texture while the memory lasts")
{
	CHECK(vk14::TextureLevelsSkipped(bc1_2048(500 * mib, 2000 * mib)) == 0);
	// no budget from the driver: as before
	CHECK(vk14::TextureLevelsSkipped(bc1_2048(5000 * mib, 0)) == 0);
}

TEST_CASE("texture budget: the first levels left out once it would go past the budget")
{
	// 90% of 2000 MiB is 1800 MiB: 1799 MiB in use leaves room for a quarter of the texture
	CHECK(vk14::TextureLevelsSkipped(bc1_2048(1799 * mib, 2000 * mib)) == 1);
	// past the budget already: as small as it may go, not below 128 texels
	CHECK(vk14::TextureLevelsSkipped(bc1_2048(1900 * mib, 2000 * mib)) == 4);
}

TEST_CASE("texture budget: a texture without its levels or small already stays whole")
{
	CHECK(vk14::TextureLevelsSkipped(vk14::TextureBudget{1900 * mib, 2000 * mib, 16 * mib, 1, 2048, 2048}) == 0);
	CHECK(vk14::TextureLevelsSkipped(vk14::TextureBudget{1900 * mib, 2000 * mib, 21800, 8, 128, 128}) == 0);
	CHECK(vk14::TextureLevelsSkipped(vk14::TextureBudget{1900 * mib, 2000 * mib, 87380, 9, 512, 128}) == 0);
}

TEST_CASE("texture budget: an image which couldn't be made is tried smaller")
{
	// the memory looked enough, the allocation failed: one level more each try
	CHECK(vk14::TextureLevelsSkipped(bc1_2048(100 * mib, 2000 * mib), 1) == 1);
	CHECK(vk14::TextureLevelsSkipped(bc1_2048(100 * mib, 2000 * mib), 3) == 3);
	CHECK(vk14::TextureLevelsSkipped(bc1_2048(100 * mib, 2000 * mib), 9) == 4);
}
