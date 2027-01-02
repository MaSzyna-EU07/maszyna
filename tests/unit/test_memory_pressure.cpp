#include "stdafx.h"

#include "doctest.h"

#include "rendering/common/memorypressure.h"

namespace
{

constexpr std::uint64_t mib{1024 * 1024};

std::vector<gfx::UnusedResource> textures()
{
	using std::chrono::seconds;
	return {{1, 10 * mib, seconds{30}}, {2, 20 * mib, seconds{0}}, {3, 40 * mib, seconds{300}}, {4, 5 * mib, seconds{12}}, {5, 80 * mib, seconds{2}}};
}

} // namespace

TEST_CASE("memory pressure: nothing goes while the memory lasts")
{
	CHECK(gfx::BytesToRelease({1000 * mib, 8000 * mib}, 0) == 0);
	CHECK(gfx::BytesToRelease({7000 * mib, 8000 * mib}, 0) == 0);
	// no budget from the driver
	CHECK(gfx::BytesToRelease({7999 * mib, 0}, 0) == 0);
	CHECK(gfx::LongestUnused(textures(), 0, std::chrono::seconds{10}).empty());
}

TEST_CASE("memory pressure: near the budget it goes down to a level from which it doesn't start again")
{
	auto const bytes{gfx::BytesToRelease({7600 * mib, 8000 * mib}, 0)};
	CHECK(bytes == doctest::Approx(1200.0 * mib));
	CHECK(gfx::BytesToRelease({7600 * mib - bytes, 8000 * mib}, 0) == 0);
	// a tenth of what was let go of made again doesn't start it either
	CHECK(gfx::BytesToRelease({7600 * mib - bytes + bytes / 10, 8000 * mib}, 0) == 0);
}

TEST_CASE("memory pressure: what couldn't be allocated is made room for, whatever the budget")
{
	CHECK(gfx::BytesToRelease({1000 * mib, 8000 * mib}, 64 * mib) == 64 * mib);
	CHECK(gfx::BytesToRelease({0, 0}, 64 * mib) == 64 * mib);
	CHECK(gfx::BytesToRelease({7600 * mib, 8000 * mib}, 2000 * mib) == 2000 * mib);
}

TEST_CASE("memory pressure: while letting go doesn't help, it's done ever more rarely")
{
	using std::chrono::seconds;
	gfx::PressureRelief relief;
	gfx::DeviceMemory const full{950 * mib, 1000 * mib};
	auto const start{gfx::PressureRelief::time_point{} + seconds{1000}};
	auto asked{0};
	for (int second = 0; second < 60; ++second)
	{
		auto const now{start + seconds{second}};
		auto const bytes{relief.Wanted(full, 0, now)};
		asked += (bytes > 0 ? 1 : 0);
		relief.Released(bytes, now);
	}
	// at 0, 5, 15 and 35 s
	CHECK(asked == 4);
	// what couldn't be allocated doesn't wait
	CHECK(relief.Wanted(full, 3 * mib, start + seconds{60}) == 3 * mib);
	// it helped: the next time there's no waiting
	CHECK(relief.Wanted({500 * mib, 1000 * mib}, 0, start + seconds{61}) == 0);
	CHECK(relief.Wanted(full, 0, start + seconds{62}) == 150 * mib);
}

TEST_CASE("memory pressure: where nothing could go, it's asked for again at once")
{
	using std::chrono::seconds;
	gfx::PressureRelief relief;
	gfx::DeviceMemory const full{950 * mib, 1000 * mib};
	auto const start{gfx::PressureRelief::time_point{} + seconds{1000}};
	// a train standing with everything in view
	for (int second = 0; second < 600; ++second)
	{
		REQUIRE(relief.Wanted(full, 0, start + seconds{second}) == 150 * mib);
		relief.Released(0, start + seconds{second});
	}
	// it leaves: the textures go, and only then there's a pause, the shortest one
	CHECK(relief.Wanted(full, 0, start + seconds{600}) == 150 * mib);
	relief.Released(20 * mib, start + seconds{600});
	CHECK(relief.Wanted(full, 0, start + seconds{604}) == 0);
	// what goes for a missing allocation meanwhile doesn't make the pause longer
	CHECK(relief.Wanted(full, 3 * mib, start + seconds{604}) == 3 * mib);
	relief.Released(3 * mib, start + seconds{604});
	CHECK(relief.Wanted(full, 0, start + seconds{605}) == 150 * mib);
}

TEST_CASE("memory pressure: the longest unused go first, as many as it takes")
{
	using indices = std::vector<std::size_t>;
	CHECK(gfx::LongestUnused(textures(), 1, std::chrono::seconds{10}) == indices{3});
	CHECK(gfx::LongestUnused(textures(), 41 * mib, std::chrono::seconds{10}) == indices{3, 1});
}

TEST_CASE("memory pressure: what was used a moment ago stays, however much is asked for")
{
	using indices = std::vector<std::size_t>;
	CHECK(gfx::LongestUnused(textures(), 10000 * mib, std::chrono::seconds{10}) == indices{3, 1, 4});
	CHECK(gfx::LongestUnused(textures(), 10000 * mib, std::chrono::seconds{400}).empty());
}

TEST_CASE("textures left behind: a minute after they were last within reach or drawn")
{
	using std::chrono::seconds;
	using time_point = std::chrono::steady_clock::time_point;
	auto const start{time_point{} + seconds{1000}};
	// loaded at the start and never drawn
	CHECK_FALSE(gfx::LeftBehind(start, time_point{}, start + seconds{59}));
	CHECK(gfx::LeftBehind(start, time_point{}, start + seconds{60}));
	// within reach, out of view for ten minutes
	CHECK_FALSE(gfx::LeftBehind(start + seconds{595}, start, start + seconds{600}));
	// out of reach, and still drawn by something else
	CHECK_FALSE(gfx::LeftBehind(start, start + seconds{590}, start + seconds{600}));
	// never of the scenery, as the pictures of the panels: not for this rule
	CHECK_FALSE(gfx::LeftBehind(time_point{}, start, start + seconds{600}));
	CHECK_FALSE(gfx::LeftBehind(time_point{}, time_point{}, start));
}
