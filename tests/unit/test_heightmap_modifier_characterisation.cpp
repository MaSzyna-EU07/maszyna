// characterisation of the formation and the slopes a corridor modifier cuts into the terrain (heightmap::modifier_shape::evaluate):
// the nearest stretch of the axis, the open ends, the rounding of the slopes, the natural wander and roughness. The heights over
// a grid of points are compared bit for bit through a hash, and a few points in full.

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <format>
#include <optional>
#include <string>
#include <vector>

#include "stdafx.h"
#include "doctest.h"

#include "scene/heightmapterrain.h"

namespace {

heightmap::modifier makeModifier(int const Kind) {
	heightmap::modifier modifier;
	modifier.points = {{{0.0, 0.0}, 10.0, 3.5}, {{40.0, 5.0}, 12.0, 4.0}, {{80.0, 40.0}, 9.0, 5.0}, {{120.0, 45.0}, 9.5, 3.0}};
	switch (Kind) {
	case 1:
		modifier.open_start = true;
		modifier.open_end = true;
		break;
	case 2:
		modifier.rounding = 0.0;
		modifier.slope = 0.05;
		break;
	case 3:
		modifier.rounding = 6.0;
		modifier.slope = 2.5;
		modifier.reach = 25.0;
		break;
	case 4:
		modifier.natural = {.wander = 2.0, .scale = 12.0, .gentler = 0.3, .soften = 0.4, .roughness = 0.5};
		break;
	case 5:
		modifier.natural = {.wander = 1.0, .scale = 20.0, .gentler = 0.0, .soften = 0.0, .roughness = 0.0};
		modifier.open_start = true;
		break;
	case 6:
		modifier.points = {{{0.0, 0.0}, 5.0, 2.0}, {{0.0, 0.0}, 5.0, 2.0}};
		break;
	default:
		break;
	}
	return modifier;
}

void mix(std::uint64_t &Hash, double const Value) {
	Hash ^= static_cast<std::uint64_t>(std::llround(Value * 1e5)); // rounded, so as not to depend on the last bit of a compiler
	Hash *= 1099511628211ULL;
}

std::string sampled(int const Kind) {
	auto const modifier{makeModifier(Kind)};
	heightmap::modifier_shape const shape{modifier};
	std::uint64_t hash{1469598103934665603ULL};
	int found{0};
	double x = -80.0;
	for (int xi = 0; xi < 39; ++xi, x += 7.3) {
		double z = -80.0;
		for (int zi = 0; zi < 35; ++zi, z += 6.1) {
			for (double ground : {2.0, 9.7, 10.0, 11.5, 30.0}) {
				auto const result{shape.evaluate(x, z, ground)};
				if (result) {
					++found;
					mix(hash, result->height);
					mix(hash, result->outside);
					mix(hash, result->distance);
				}
				float height{static_cast<float>(ground)};
				mix(hash, shape.apply(x, z, height) ? static_cast<double>(height) : -1.0);
			}
		}
	}
	return std::format("found={} hash={}", found, hash);
}

} // namespace

TEST_CASE("modifier shape: the heights over a grid") {
	std::vector<std::string> const expected{"found=3435 hash=14401886570211564182", "found=2350 hash=8430318391988957180", "found=3435 hash=17819950502629873010",
	                                        "found=1225 hash=13404065309219455510", "found=3435 hash=10396021175551178853", "found=2905 hash=5356186972202585410",
	                                        "found=1370 hash=3547625243755838897"};
	for (int kind = 0; kind <= 6; ++kind)
		CHECK(sampled(kind) == expected[kind]);
}

TEST_CASE("modifier shape: single points") {
	auto const plain{makeModifier(0)};
	heightmap::modifier_shape const shape{plain};
	auto const on{shape.evaluate(20.0, 2.5, 20.0)};
	REQUIRE(on.has_value());
	CHECK(std::format("{:.9f} {:.9f} {:.9f}", on->height, on->outside, on->distance) == "11.000000000 -3.750000000 0.000000000");
	auto const beside{shape.evaluate(20.0, 12.0, 3.0)};
	REQUIRE(beside.has_value());
	CHECK(std::format("{:.9f} {:.9f} {:.9f}", beside->height, beside->outside, beside->distance) == "7.783778576 5.662024444 9.426639829");
	CHECK_FALSE(shape.evaluate(20.0, 100.0, 3.0).has_value());
	CHECK_FALSE(shape.evaluate(-100.0, 0.0, 3.0).has_value());
	CHECK(shape.reaches({-10.0, -10.0}, {10.0, 10.0}));
	CHECK_FALSE(shape.reaches({500.0, 500.0}, {510.0, 510.0}));
}

namespace {

// how far out of the edge SlopeKeptAlong() finds the slope of a straight modifier 3 m above (or below) flat ground at 0, sampled from
// evaluate() along a ray square to the axis, every 0.5 m to 20 m. Placed: with the place of each probe, as the cut of the track bed
// gives it, so the noise of the natural shape is the one there
double keptOnFlat(heightmap::modifier const &Modifier, bool const Fill, bool const Placed = false) {
	heightmap::modifier_shape const shape{Modifier};
	auto const &point{Modifier.points.front()};
	auto const probe = [&shape, &point, Placed](double const Offset) -> std::optional<heightmap::SlopeProbe> {
		glm::dvec2 const at{50.0, point.half_width + Offset};
		if (auto const found{shape.evaluate(at.x, at.y, 0.0)}; found.has_value())
			return heightmap::SlopeProbe{found->height, Placed ? std::optional{at} : std::nullopt};
		return std::nullopt;
	};
	return heightmap::SlopeKeptAlong(Modifier, point.formation, Fill, 0.15, 40, 0.5, probe);
}

heightmap::modifier straightModifier(double const Formation) {
	heightmap::modifier modifier;
	modifier.points = {{{0.0, 0.0}, Formation, 3.5}, {{100.0, 0.0}, Formation, 3.5}};
	return modifier;
}

// the first probe out of the edge, every 0.5 m as keptOnFlat() samples, at which the shaped ground of a straight modifier over flat
// ground at 0 is back at that ground within the tolerance of 0.15 m: the foot of its slope, as modifier_shape::evaluate() puts it
double footOnFlat(heightmap::modifier const &Modifier) {
	heightmap::modifier_shape const shape{Modifier};
	auto const &point{Modifier.points.front()};
	for (int step = 1; step <= 40; ++step) {
		auto const found{shape.evaluate(50.0, point.half_width + 0.5 * step, 0.0)};
		if (found.has_value() && std::abs(found->height) <= 0.15)
			return 0.5 * step;
	}
	return 20.0;
}

// as keptOnFlat() with the place of each probe, along the ray at X, but the ground read as the cut of the track bed reads it: from
// a grid of 2 m, each of its quads cut into two triangles as chunk_data::height_in() cuts it, which can't follow the 3 m wave of the
// bumps
double keptOnGrid(heightmap::modifier const &Modifier, double const X) {
	heightmap::modifier_shape const shape{Modifier};
	auto const &point{Modifier.points.front()};
	auto const ground = [&shape](double const Gx, double const Gz) {
		auto const found{shape.evaluate(Gx, Gz, 0.0)};
		return found.has_value() ? found->height : 0.0;
	};
	auto const probe = [&ground, &point, X](double const Offset) -> std::optional<heightmap::SlopeProbe> {
		glm::dvec2 const at{X, point.half_width + Offset};
		auto const x0{2.0 * std::floor(at.x / 2.0)};
		auto const z0{2.0 * std::floor(at.y / 2.0)};
		auto const tx{(at.x - x0) / 2.0};
		auto const tz{(at.y - z0) / 2.0};
		if (tx + tz <= 1.0) {
			auto const h00{ground(x0, z0)};
			return heightmap::SlopeProbe{h00 + tx * (ground(x0 + 2.0, z0) - h00) + tz * (ground(x0, z0 + 2.0) - h00), at};
		}
		auto const h11{ground(x0 + 2.0, z0 + 2.0)};
		return heightmap::SlopeProbe{h11 + (1.0 - tx) * (ground(x0, z0 + 2.0) - h11) + (1.0 - tz) * (ground(x0 + 2.0, z0) - h11), at};
	};
	return heightmap::SlopeKeptAlong(Modifier, point.formation, true, 0.15, 40, 0.5, probe);
}

} // namespace

TEST_CASE("modifier shape: the bumps of a slope read from the grid of the ground are allowed for at any place") {
	// roughness on a 3 m wave: between the points of the 2 m grid the ground is the interpolation of the bumps beside the probe,
	// not the bump at it, so the tolerance can't be the bump at the probe alone. With it, 0.5 m of roughness ended the slope at the
	// first probe in places, and 0.3 m a metre before the slope with no place given (eu07/maszyna#967)
	for (double const roughness : {0.3, 0.5}) {
		auto designed{straightModifier(3.0)};
		designed.natural = {.wander = 0.0, .scale = 12.0, .gentler = 0.0, .soften = 0.0, .roughness = roughness};
		auto const unplaced{keptOnFlat(designed, true)};
		for (int step = 0; step < 400; ++step) {
			auto const x{5.0 + 0.225 * step};
			CAPTURE(roughness);
			CAPTURE(x);
			auto const kept{keptOnGrid(designed, x)};
			CHECK(kept >= unplaced - 0.5);
			// the slope is designed to meet the ground 5.25 m out of the edge; the bumps may carry it a metre further, not more
			CHECK(kept <= 5.25 + 1.0);
		}
	}
}

TEST_CASE("modifier shape: the slope is followed out to its foot, its rounding and its natural shape allowed for") {
	// 3 m at 1:1.5 with the bend of 1.5 m eased in: the slope meets the ground 5.25 m out of the edge, its foot rounded off before
	// that. Taking the slope as straight from the edge, the ground was off by 0.28 m at the first 0.5 m and the slope ended there
	auto designed{straightModifier(3.0)};
	CHECK(keptOnFlat(designed, true) >= 4.0);
	CHECK(keptOnFlat(designed, true) <= 5.25);
	auto cut{straightModifier(-3.0)};
	CHECK(keptOnFlat(cut, false) == doctest::Approx(keptOnFlat(designed, true)));
	// the natural shape moves the foot and makes the slope gentler: still followed, as far as its foot goes. With the place of the
	// probes the noise there is known, so the slope ends at the foot the ground has there, not at the worst of the natural shape
	designed.natural = {.wander = 1.0, .scale = 12.0, .gentler = 0.3, .soften = 0.0, .roughness = 0.1};
	CHECK(keptOnFlat(designed, true) >= 4.0);
	auto const placed{keptOnFlat(designed, true, true)};
	CHECK(placed >= 4.0);
	// at most the probe of the foot and the next one, which the tolerance may still take for the slope
	CHECK(placed <= footOnFlat(designed) + 0.5);
	CHECK(placed <= keptOnFlat(designed, true));
	// no rounding: straight from the edge
	designed.natural = {};
	designed.rounding = 0.0;
	CHECK(keptOnFlat(designed, true) >= 4.0);
}

TEST_CASE("modifier shape: a soft foot is allowed for") {
	// 3 m at 1:1.5, the bend of 1.5 m and the soft foot of 0.5 m a metre of height (1.5 m more): the ground rises above the slope
	// by up to a quarter of the whole bend of 2.5 m where the slope meets it, 5.25 m out of the edge. A slope taken as sharp ended
	// at about 3.25 m, so the piece cut from it (half a metre and half the rounding further) stopped short of that; with the bend
	// allowed for the slope is followed further, and never past the foot evaluate() gives, where the soft toe is back at the ground
	auto designed{straightModifier(3.0)};
	designed.natural = {.wander = 0.0, .scale = 12.0, .gentler = 0.0, .soften = 0.5, .roughness = 0.0};
	auto const kept{keptOnFlat(designed, true)};
	CHECK(kept >= 4.0);
	CHECK(kept <= footOnFlat(designed) + 0.5);
}
