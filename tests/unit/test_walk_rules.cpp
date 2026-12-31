#include "stdafx.h"
#include "doctest.h"
#include "light_stubs.h"
#include "rendering/common/walkrules.h"
#include "utilities/Globals.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <numeric>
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

TEST_CASE("walk rules: the rails buried in the snow") {
	auto const all{[](double) { return true; }};
	auto const lying{[](double const Depth) { return [Depth](double) { return Depth; }; }};
	CHECK(gfx::RailsBuried(100.0, false, lying(0.18), all));
	CHECK_FALSE(gfx::RailsBuried(100.0, false, lying(0.17), all));
	CHECK_FALSE(gfx::RailsBuried(100.0, false, lying(0.0), all));
	// a train is in the middle of a long track, what's behind it is cleared
	auto const halfway{[](double const Distance) { return Distance < 500.0 ? 0.0 : 0.3; }};
	auto const buried{[&halfway](auto const &Seen) { return gfx::RailsBuried(1000.0, true, halfway, Seen); }};
	CHECK(buried([](double const Distance) { return Distance > 520.0; }));
	CHECK_FALSE(buried([](double const Distance) { return Distance < 480.0; }));
	CHECK_FALSE(buried(all));
	CHECK_FALSE(buried([](double) { return false; }));
	// a track of no length has its ends
	CHECK(gfx::RailsBuried(0.0, true, lying(0.3), all));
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

namespace {

enum class pass_kind { colour, shadow, reflection };

gfx::InstanceLimits limits_of(pass_kind const Kind, float const Drawrange) {
	using enum pass_kind;
	return {.reflections = Kind == reflection, .lightpoints = Kind == colour, .viewer = {600000.0, 10.0, -300000.0}, .drawrange = Drawrange, .castersize = Kind == shadow ? 0.25f : 0.f};
}

// an instance as the tests of a pass take it
struct instance_kind {
	float radius{5.f};
	double rangemax{1.0e12};
	double rangemin{0.0};
	bool lightpoints{false};
};
bool drawn(gfx::InstanceLimits const &Limits, instance_kind const &Kind, double const Distance) {
	auto const squared{Limits.SquareDistance(Limits.viewer + glm::dvec3{Distance, 0.0, 0.0})};
	return squared.has_value() && Limits.InRange(*squared, Kind.rangemin, Kind.rangemax) && Limits.LargeEnough(*squared, Kind.radius, Kind.lightpoints);
}
// the farthest metre it's drawn at, -1 where it isn't at 1 m
int farthest(gfx::InstanceLimits const &Limits, instance_kind const &Kind) {
	int within{0};
	int beyond{1 << 22};
	while (beyond - within > 1) {
		auto const middle{std::midpoint(within, beyond)};
		(drawn(Limits, Kind, middle) ? within : beyond) = middle;
	}
	return within > 0 ? within : -1;
}

// how many of the buckets tried were left out and how many weren't
struct tally {
	int left_out{0};
	int kept{0};
};
// buckets of instances at random in the pass: one left out holds none which would be drawn
void try_cells(pass_kind const Pass, std::mt19937 &Random, tally &Met) {
	auto const number{[&Random](double const From, double const To) { return From + (To - From) * static_cast<double>(Random() % 100001) / 100000.0; }};
	for (int run = 0; run < 300; ++run) {
		auto const limits{limits_of(Pass, static_cast<float>(number(200.0, 3000.0)))};
		auto const origin{limits.viewer + glm::dvec3{std::pow(10.0, number(0.0, 4.5)), number(-50.0, 50.0), 0.0}};
		cell::instance_bucket_cache cache;
		cache.recordorigin = origin;
		cache.rangesquared = 0.f;
		for (int count{0}; count < 8; ++count) {
			auto made{record(glm::vec3{number(-150.0, 150.0), number(-5.0, 5.0), number(-150.0, 150.0)}, static_cast<float>(std::pow(10.0, number(-1.5, 1.5))),
			                 cell::instance_visible | (Random() % 20 == 0 ? cell::instance_keep_small : 0u) | (Random() % 20 == 0 ? cell::instance_lightpoints : 0u))};
			made.rangesquaredmax = static_cast<float>(std::pow(10.0, number(3.0, 8.0)));
			cache.rangesquared = std::max(cache.rangesquared, made.rangesquaredmax);
			cache.recordlightpoints = cache.recordlightpoints || ((made.flags & cell::instance_lightpoints) != 0);
			cache.records.push_back(made);
		}
		gfx::BoundRecords(cache, origin);
		auto const any{std::ranges::any_of(cache.records, [&](cell::instance_record const &Record) {
			auto const squared{limits.SquareDistance(origin + glm::dvec3{Record.position})};
			return squared.has_value() && limits.InRange(*squared, 0.0, Record.rangesquaredmax) &&
			       (((Record.flags & cell::instance_keep_small) != 0) || limits.LargeEnough(*squared, Record.radius, (Record.flags & cell::instance_lightpoints) != 0));
		})};
		auto const culled{limits.BucketCulled(cache)};
		CHECK_FALSE((culled && any));
		++(culled ? Met.left_out : Met.kept);
	}
}

} // namespace

TEST_CASE("walk rules: how far an instance is drawn, by the distance factor, the zoom and the pass") {
	// the metres scene_walk gave before the rules were taken out of it: of an instance as large as a house, a small one of 0.5 m, one with
	// a range of 300 m, and a small one with light points
	struct row {
		float factor;
		float zoom;
		pass_kind pass;
		int house;
		int post;
		int ranged;
		int lamp;
	};
	using enum pass_kind;
	std::array const rows{
	    row{0.5f, 1.f, colour, 1250, 117, 212, 1250},
	    row{0.5f, 1.f, shadow, 1250, 117, 212, 117},
	    row{0.5f, 1.f, reflection, 750, -1, 165, -1},
	    row{0.5f, 4.f, colour, 5000, 942, 848, 5000},
	    row{0.5f, 4.f, shadow, 5000, 942, 848, 942},
	    row{0.5f, 4.f, reflection, 750, 220, 165, 220},
	    row{1.0f, 1.f, colour, 1250, 166, 299, 1250},
	    row{1.0f, 1.f, shadow, 1250, 166, 299, 166},
	    row{1.0f, 1.f, reflection, 750, -1, 165, -1},
	    row{1.0f, 4.f, colour, 5000, 1333, 1199, 5000},
	    row{1.0f, 4.f, shadow, 5000, 1333, 1199, 1333},
	    row{1.0f, 4.f, reflection, 750, 220, 165, 220},
	    row{3.0f, 1.f, colour, 1250, 288, 519, 1250},
	    row{3.0f, 1.f, shadow, 1250, 288, 519, 288},
	    row{3.0f, 1.f, reflection, 750, -1, 165, -1},
	    row{3.0f, 4.f, colour, 5000, 2309, 2078, 5000},
	    row{3.0f, 4.f, shadow, 5000, 2309, 2078, 2309},
	    row{3.0f, 4.f, reflection, 750, 220, 165, 220},
	};
	for (auto const &[factor, zoom, pass, house, post, ranged, lamp] : rows) {
		CAPTURE(factor);
		CAPTURE(zoom);
		CAPTURE(static_cast<int>(pass));
		test::setting const distancefactor{Global.fDistanceFactor, factor};
		test::setting const zoomfactor{Global.ZoomFactor, zoom};
		auto const limits{limits_of(pass, 1000.f)};
		CHECK(farthest(limits, {.radius = 50.f}) == house);
		CHECK(farthest(limits, {.radius = 0.5f}) == post);
		CHECK(farthest(limits, {.radius = 50.f, .rangemax = 300.0 * 300.0}) == ranged);
		CHECK(farthest(limits, {.radius = 0.5f, .lightpoints = true}) == lamp);
	}
}

TEST_CASE("walk rules: an instance isn't drawn closer than its range begins, nor in the shadows when smaller than their texels") {
	test::setting const distancefactor{Global.fDistanceFactor, 1.f};
	test::setting const zoomfactor{Global.ZoomFactor, 1.f};
	instance_kind const far_level{.radius = 5.f, .rangemax = 1.0e12, .rangemin = 100.0 * 100.0};
	auto const colour{limits_of(pass_kind::colour, 1000.f)};
	CHECK_FALSE(drawn(colour, far_level, 99.0));
	CHECK(drawn(colour, far_level, 100.0));
	// the reflections show the levels of things 250 m farther
	CHECK(drawn(limits_of(pass_kind::reflection, 1000.f), far_level, 1.0));
	CHECK(drawn(colour, {.radius = 0.2f}, 10.0));
	CHECK_FALSE(drawn(limits_of(pass_kind::shadow, 1000.f), {.radius = 0.2f}, 10.0));
	CHECK(drawn(limits_of(pass_kind::shadow, 1000.f), {.radius = 0.25f}, 10.0));
}

TEST_CASE("walk rules: a bucket left out holds no instance which would be drawn") {
	std::mt19937 random{20261227}; // NOSONAR(cpp:S2245) seeded on purpose, the same draws in every run; nothing secret
	tally met;
	for (auto const factor : {0.5f, 1.f, 3.f}) {
		for (auto const zoom : {1.f, 4.f}) {
			test::setting const distancefactor{Global.fDistanceFactor, factor};
			test::setting const zoomfactor{Global.ZoomFactor, zoom};
			using enum pass_kind;
			for (auto const pass : {colour, shadow, reflection}) {
				try_cells(pass, random, met);
			}
		}
	}
	// both kinds were met
	CHECK(met.left_out > 500);
	CHECK(met.kept > 500);
}
