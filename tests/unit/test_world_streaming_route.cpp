#include "stdafx.h"
#include "doctest.h"

#include "scene/routeprefetch.h"

#include <array>
#include <vector>

// world.streaming, S4 (docs/world-streaming.md): the sections of the route ahead of the train are asked for in the order the train
// reaches them, without those the ring around the camera holds, and only a few of those not made at once
namespace {

using Hit = scene::route_prefetch::Hit<int>;

std::vector<int const *> sectionsOf(std::vector<Hit> const &Hits) {
	std::vector<int const *> sections;
	for (auto const &hit : Hits) {
		sections.push_back(hit.section);
	}
	return sections;
}

} // namespace

TEST_CASE("world.streaming route: the reach grows with the speed, none while the train stands") {
	CHECK(scene::route_prefetch::Reach(0.0) == 0.0);
	CHECK(scene::route_prefetch::Reach(-5.0) == 0.0);
	CHECK(scene::route_prefetch::Reach(300.0 / 3.6) == doctest::Approx(300.0 / 3.6 * scene::route_prefetch::horizon));
	CHECK(scene::route_prefetch::Reach(160.0 / 3.6) < scene::route_prefetch::Reach(300.0 / 3.6));
}

TEST_CASE("world.streaming route: the sections in the order the train reaches them, each once where it's met first") {
	std::array<int, 3> sections{};
	std::vector<Hit> hits{
		{&sections[2], 2500.0, false, false}, {&sections[0], 300.0, false, false}, {&sections[1], 1200.0, false, false}, {&sections[0], 900.0, false, false}};
	auto const requests{scene::route_prefetch::Requests(hits, 8)};
	CHECK(sectionsOf(requests) == std::vector<int const *>{&sections[0], &sections[1], &sections[2]});
	REQUIRE(requests.size() == 3);
	CHECK(requests[0].distance == 300.0);
}

TEST_CASE("world.streaming route: the sections the ring holds are left to it") {
	std::array<int, 3> sections{};
	std::vector<Hit> hits{{&sections[0], 100.0, true, false}, {&sections[1], 2000.0, false, false}, {&sections[2], 4000.0, false, true}};
	CHECK(sectionsOf(scene::route_prefetch::Requests(hits, 8)) == std::vector<int const *>{&sections[1], &sections[2]});
}

TEST_CASE("world.streaming route: only the first few not made are asked for, the made ones are all kept") {
	std::array<int, 6> sections{};
	std::vector<Hit> hits;
	for (std::size_t index = 0; index < sections.size(); ++index) {
		// every other section made already
		hits.emplace_back(&sections[index], 1000.0 * static_cast<double>(index), false, index % 2 == 1);
	}
	auto const requests{scene::route_prefetch::Requests(hits, 2)};
	// the not made 0 and 2 asked for, 4 waits for them; 1, 3 and 5 kept
	CHECK(sectionsOf(requests) == std::vector<int const *>{&sections[0], &sections[1], &sections[2], &sections[3], &sections[5]});
}

TEST_CASE("world.streaming route: a section met at the same distance twice keeps the order the route met them in") {
	std::array<int, 2> sections{};
	std::vector<Hit> hits{{&sections[1], 500.0, false, false}, {&sections[0], 500.0, false, false}};
	CHECK(sectionsOf(scene::route_prefetch::Requests(hits, 8)) == std::vector<int const *>{&sections[1], &sections[0]});
}
