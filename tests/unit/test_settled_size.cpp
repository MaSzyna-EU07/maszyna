#include "stdafx.h"

#include "doctest.h"

#include "rendering/common/settledsize.h"

// the images of a view made anew for another size of its window (followed by both renderers)

namespace
{

std::chrono::steady_clock::time_point at(int const Milliseconds)
{
	return std::chrono::steady_clock::time_point{} + std::chrono::hours{1} + std::chrono::milliseconds{Milliseconds};
}

} // namespace

TEST_CASE("settled size: a new size is taken once it has stayed the same for the wait")
{
	gfx::SettledSize size;
	glm::ivec2 const current{1280, 720};
	glm::ivec2 const wanted{1920, 1080};
	CHECK_FALSE(size.Settled(current, current, at(0)));
	CHECK_FALSE(size.Settled(wanted, current, at(1000)));
	CHECK_FALSE(size.Settled(wanted, current, at(1249)));
	CHECK(size.Settled(wanted, current, at(1250)));
	// asked again until the images have it
	CHECK(size.Settled(wanted, current, at(1300)));
	CHECK_FALSE(size.Settled(wanted, wanted, at(1310)));
}

TEST_CASE("settled size: the steps of a window being dragged aren't taken")
{
	gfx::SettledSize size;
	glm::ivec2 const current{1280, 720};
	for (int step = 0; step < 100; ++step)
	{
		CHECK_FALSE(size.Settled({1281 + step, 720}, current, at(step * 100)));
	}
	CHECK(size.Settled({1380, 720}, current, at(99 * 100 + 250)));
}

TEST_CASE("settled size: a window back at its size or minimised changes nothing")
{
	gfx::SettledSize size;
	glm::ivec2 const current{1280, 720};
	CHECK_FALSE(size.Settled({1920, 1080}, current, at(0)));
	CHECK_FALSE(size.Settled(current, current, at(100)));
	CHECK_FALSE(size.Settled(current, current, at(1000)));
	CHECK_FALSE(size.Settled({0, 0}, current, at(1100)));
	CHECK_FALSE(size.Settled({0, 0}, current, at(5000)));
	CHECK_FALSE(size.Settled({1920, 0}, current, at(6000)));
	CHECK_FALSE(size.Settled({1920, 0}, current, at(9000)));
	// restored with another size: the wait begins then
	CHECK_FALSE(size.Settled({1920, 1080}, current, at(10000)));
	CHECK(size.Settled({1920, 1080}, current, at(10250)));
}
