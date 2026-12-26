#include "stdafx.h"
#include "doctest.h"
#include "rendering/common/walkrules.h"

#include <array>
#include <cstdint>
#include <random>
#include <string>
#include <vector>

// the rules of the walk of the scene which stand on their own (rendering/common/walkrules.h), as they were in scenewalk.cpp

namespace {

using cell = scene::basic_cell;

cell::instance_record record(glm::vec3 const &Position, float const Radius, std::uint32_t const Flags = cell::instance_visible) {
	cell::instance_record made;
	made.position = packed_vec3{Position};
	made.radius = Radius;
	made.flags = Flags;
	return made;
}

} // namespace

TEST_CASE("walk rules: the crossfade of the levels of a band") {
	using enum gfx::lod_fade_side;
	std::array const bounds{100.f, 400.f};
	auto const faded{[&bounds](std::size_t const Band, bool const Fades = true) { return gfx::Band_Lod_Fade(Band, bounds, Fades); }};
	// the bands of the instances themselves: each fades out at its upper bound, the last has none
	CHECK(faded(0).side == out);
	CHECK(faded(0).bound == 100.f);
	CHECK(faded(1).side == out);
	CHECK(faded(1).bound == 400.f);
	CHECK(faded(2).side == none);
	// and those of the instances fading in before a bound
	CHECK(faded(3).side == in);
	CHECK(faded(3).bound == 100.f);
	CHECK(faded(4).side == in);
	CHECK(faded(4).bound == 400.f);
	CHECK(faded(5).side == none);
	CHECK(faded(0, false).side == none);
	CHECK(faded(3, false).side == none);
	CHECK(gfx::Band_Lod_Fade(0, {}, true).side == none);
}

TEST_CASE("walk rules: the bounds of a bucket hold its visible instances") {
	glm::dvec3 const origin{1.0e5, 100.0, -2.0e5};
	cell::instance_bucket_cache cache;
	cache.records = {record({0.f, 0.f, 0.f}, 2.f), record({10.f, 0.f, 0.f}, 1.f), record({500.f, 0.f, 0.f}, 50.f, cell::instance_instanceable)};
	gfx::BoundRecords(cache, origin);
	// the hidden one doesn't count
	CHECK(cache.recordcenter == origin + glm::dvec3{5.0, 0.0, 0.0});
	CHECK(cache.recordlocationradius == 5.f);
	CHECK(cache.recordradius == 7.f);
	CHECK(cache.recordradiusmax == 2.f);
	CHECK_FALSE(cache.recordkeepsmall);

	cache.records.push_back(record({0.f, 0.f, 0.f}, 0.1f, cell::instance_visible | cell::instance_keep_small));
	gfx::BoundRecords(cache, origin);
	CHECK(cache.recordkeepsmall);

	// none visible: a negative radius, which leaves the bucket out
	cache.records = {record({1.f, 2.f, 3.f}, 4.f, cell::instance_keep_small)};
	gfx::BoundRecords(cache, origin);
	CHECK(cache.recordcenter == origin);
	CHECK(cache.recordradius == -1.f);
	CHECK(cache.recordradiusmax == 0.f);
	CHECK_FALSE(cache.recordkeepsmall);
}

TEST_CASE("walk rules: no visible instance reaches out of the bounds of its bucket") {
	std::mt19937 random{20261226}; // NOSONAR(cpp:S2245) seeded on purpose, the same draws in every run; nothing secret
	auto const number{[&random](int const Range) { return static_cast<float>(static_cast<int>(random() % (2 * Range + 1)) - Range) / 8.f; }};
	glm::dvec3 const origin{-3000.0, 50.0, 12000.0};
	for (int run = 0; run < 50; ++run) {
		cell::instance_bucket_cache cache;
		for (auto count{random() % 20 + 1}; count > 0; --count) {
			cache.records.push_back(record({number(2000), number(200), number(2000)}, std::abs(number(100)), random() % 4 != 0 ? cell::instance_visible : 0u));
		}
		gfx::BoundRecords(cache, origin);
		for (auto const &instance : cache.records) {
			if ((instance.flags & cell::instance_visible) == 0) {
				continue;
			}
			auto const distance{glm::length(origin + glm::dvec3{instance.position} - cache.recordcenter)};
			CHECK(distance <= cache.recordlocationradius + 0.001);
			CHECK(distance + instance.radius <= cache.recordradius + 0.001);
			CHECK(instance.radius <= cache.recordradiusmax);
		}
	}
}

TEST_CASE("walk rules: the glows of the lamps told by the names of their textures") {
	CHECK(gfx::GlowName("Textures\\Lampy\\Poswiata.DDS") == "lampy/poswiata");
	CHECK(gfx::GlowName("l.61/glow") == "l.61/glow");
	CHECK(gfx::IsListedGlow("lampy/poswiata", "halo|Poswiata.tga"));
	CHECK(gfx::IsListedGlow("poswiata", "poswiata"));
	CHECK_FALSE(gfx::IsListedGlow("lampy/duzaposwiata", "poswiata"));
	CHECK_FALSE(gfx::IsListedGlow("lampy/poswiata", ""));
	CHECK_FALSE(gfx::IsListedGlow("lampy/poswiata", "|"));
}
