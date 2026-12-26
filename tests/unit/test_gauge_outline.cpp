// characterisation of the structure gauges of the editor (editor/editorGauge.hpp): the outlines it comes with and their file, the
// outline laid across the track with the widening of the curve and the cant, and how far a point reaches into it

#include "stdafx.h"
#include "doctest.h"

#include "scratch.h"

#include "editor/editorGauge.hpp"

#include <cmath>
#include <string>
#include <vector>

namespace {

void checkPlace(gauge::place const &Is, double const Lateral, double const Height) {
	CAPTURE(Is.lateral);
	CAPTURE(Is.height);
	CHECK(std::abs(Is.lateral - Lateral) < 1e-6);
	CHECK(std::abs(Is.height - Height) < 1e-6);
}

// a route with a point every metre: straight for 100 m, then a curve to the left
struct Route {
	explicit Route(double const Radius, double const Cant) {
		for (int i = 0; i <= 200; ++i) {
			chainage.push_back(i);
			curvature.push_back(i < 100 ? 0.0 : 1.0 / Radius);
			cant.push_back(i < 100 ? 0.0 : Cant);
		}
	}
	std::vector<gauge::section> sections(gauge::kind const Kind) const { return gauge::sections(Kind, chainage, curvature, cant); }

	std::vector<double> chainage;
	std::vector<double> curvature;
	std::vector<double> cant;
};

} // namespace

TEST_CASE("gauge outline: the outlines the editor comes with") {
	auto const profiles{gauge::default_profiles()};
	REQUIRE(profiles.size() == 16);
	CHECK(profiles.front().name == "GPL-1");
	CHECK(gauge::widest(profiles.front()) == doctest::Approx(2.0));
	CHECK(gauge::widest(profiles.back()) == doctest::Approx(0.5));
	for (std::size_t i = 0; i < profiles.size(); ++i) {
		auto const &profile{profiles[i]};
		CAPTURE(profile.name);
		auto expected{gauge::kind::installation};
		if (i < 4)
			expected = gauge::kind::unified;
		else if (i >= 14)
			expected = gauge::kind::road;
		CHECK(profile.kind == expected);
		// from the bottom up, past the flangeway, and closed over the axis of the track
		for (std::size_t j = 2; j < profile.outline.size(); ++j)
			CHECK(profile.outline[j].height >= profile.outline[j - 1].height);
		if (profile.kind != gauge::kind::road)
			CHECK(profile.outline.back().half_width == 0.0);
	}
}

TEST_CASE("gauge outline: the outline is chosen by the category of the path") {
	auto const profiles{gauge::default_profiles()};
	gauge::choice const choice{&profiles.front(), &profiles.back()};
	CHECK(choice.of(1) == &profiles.front());
	CHECK(choice.of(2) == &profiles.back());
	CHECK(choice.of(3) == &profiles.front());
	CHECK(choice.of(4) == nullptr);
	CHECK(gauge::choice{}.of(1) == nullptr);
}

TEST_CASE("gauge outline: the file gives back what was saved") {
	test::scratch_folder const folder{"gauge_outline"};
	auto const file{folder.path("gauges.txt")};
	std::vector<gauge::profile> saved{gauge::default_profiles()[1]};
	saved.push_back({"own, \"narrow\"", gauge::kind::road, {{0.25, 0.0}, {0.25, 3.5}}});
	gauge::save_profiles(file, saved);
	auto const loaded{gauge::load_profiles(file)};
	REQUIRE(loaded.size() == saved.size());
	for (std::size_t i = 0; i < saved.size(); ++i) {
		CHECK(loaded[i].name == saved[i].name);
		CHECK(loaded[i].kind == saved[i].kind);
		REQUIRE(loaded[i].outline.size() == saved[i].outline.size());
		for (std::size_t j = 0; j < saved[i].outline.size(); ++j) {
			CHECK(loaded[i].outline[j].half_width == doctest::Approx(saved[i].outline[j].half_width));
			CHECK(loaded[i].outline[j].height == doctest::Approx(saved[i].outline[j].height));
		}
	}
}

TEST_CASE("gauge outline: lines of the file which make no outline are passed over") {
	test::scratch_folder const folder{"gauge_outline_lines"};
	folder.write("some.txt", "nonsense\n"
	                         "\n"
	                         "\"no such kind\" tunnel 1 0 1 2\n"
	                         "\"one point\" road 1 0\n"
	                         "\"own\" installation 2 0 2 4 0\n");
	auto const profiles{gauge::load_profiles(folder.path("some.txt"))};
	REQUIRE(profiles.size() == 1);
	CHECK(profiles[0].name == "own");
	CHECK(profiles[0].kind == gauge::kind::installation);
	CHECK(profiles[0].outline.size() == 2); // half a point at the end isn't one

	// with no outline at all, or no file, those the editor comes with
	folder.write("none.txt", "nonsense\n");
	CHECK(gauge::load_profiles(folder.path("none.txt")).size() == 16);
	CHECK(gauge::load_profiles(folder.path("missing.txt")).size() == 16);
}

TEST_CASE("gauge outline: across a straight track it is even on both sides") {
	gauge::profile const profile{"", gauge::kind::unified, {{1.5, 0.5}, {2.0, 4.0}}};
	std::vector<gauge::place> ring{{9.0, 9.0}}; // what was there goes
	gauge::ring(profile, {}, ring);
	REQUIRE(ring.size() == 4);
	checkPlace(ring[0], -1.5, 0.5); // the right side up, the left one down
	checkPlace(ring[1], -2.0, 4.0);
	checkPlace(ring[2], 2.0, 4.0);
	checkPlace(ring[3], 1.5, 0.5);

	// by a road it's reckoned from the edge of the carriageway
	gauge::section edge;
	edge.base = 3.0;
	gauge::ring({"", gauge::kind::road, {{0.5, 0.0}, {0.5, 4.5}}}, edge, ring);
	checkPlace(ring[0], -3.5, 0.0);
	checkPlace(ring[2], 3.5, 4.5);
}

TEST_CASE("gauge outline: the widening of each side, the wheels left where they are") {
	gauge::profile const profile{"", gauge::kind::unified, {{0.7175, 0.0}, {1.5, 0.5}, {1.675, 1.17}, {2.0, 1.17}, {2.0, 4.5}}};
	gauge::section section;
	section.lower = {0.1, 0.2};
	section.upper = {0.3, 0.4};
	section.cant = {-0.15, 0.15};
	std::vector<gauge::place> ring;
	gauge::ring(profile, section, ring);
	REQUIRE(ring.size() == 10);
	checkPlace(ring[0], -0.7175, 0.0);
	checkPlace(ring[1], -1.6, 0.5);
	checkPlace(ring[2], -1.775, 1.17); // the step on top of the lower part belongs to it from below
	checkPlace(ring[3], -(2.3 - 0.117), 1.17);
	checkPlace(ring[4], -(2.3 - 0.45), 4.5); // the cars lean away from this side, the more the higher
	checkPlace(ring[5], 2.4 + 0.45, 4.5);
	checkPlace(ring[6], 2.4 + 0.117, 1.17);
	checkPlace(ring[7], 1.875, 1.17);
	checkPlace(ring[8], 1.7, 0.5);
	checkPlace(ring[9], 0.7175, 0.0);
}

TEST_CASE("gauge outline: the lower part tilts with the rails about the lower one") {
	gauge::profile const profile{"", gauge::kind::unified, {{1.5, 0.5}, {2.0, 4.0}}};
	auto const cosine{std::sqrt(1.0 - 0.01)};
	std::vector<gauge::place> ring;
	gauge::section section;
	section.tilt = 0.1; // the left rail raised
	gauge::ring(profile, section, ring);
	checkPlace(ring[0], -0.75 - 0.75 * cosine - 0.05, -0.075 + 0.5 * cosine);
	checkPlace(ring[3], -0.75 + 2.25 * cosine - 0.05, 0.225 + 0.5 * cosine);
	checkPlace(ring[1], -2.0, 4.0);
	section.tilt = -0.1; // the mirror of it
	auto const before{ring};
	gauge::ring(profile, section, ring);
	checkPlace(ring[0], -before[3].lateral, before[3].height);
	checkPlace(ring[3], -before[0].lateral, before[0].height);
}

TEST_CASE("gauge outline: how far a point is inside or outside of it") {
	std::vector<gauge::place> const ring{{-2.0, 0.0}, {-2.0, 4.0}, {2.0, 4.0}, {2.0, 0.0}};
	CHECK(gauge::intrusion(ring, {0.0, 2.0}) == doctest::Approx(2.0));
	CHECK(gauge::intrusion(ring, {1.5, 2.0}) == doctest::Approx(0.5));
	CHECK(gauge::intrusion(ring, {0.0, 3.9}) == doctest::Approx(0.1));
	CHECK(gauge::intrusion(ring, {-3.0, 2.0}) == doctest::Approx(-1.0));
	CHECK(gauge::intrusion(ring, {3.0, 5.0}) == doctest::Approx(-std::sqrt(2.0)));
	CHECK(gauge::intrusion({{0.0, 0.0}, {1.0, 1.0}}, {0.5, 0.5}) == 0.0);
}

TEST_CASE("gauge outline: the widening by the radius and the cant") {
	CHECK(gauge::curve_widening(200.0, true) == doctest::Approx(50.0 / 200.0 - 0.185));
	CHECK(gauge::curve_widening(200.0, false) == doctest::Approx(60.0 / 200.0 - 0.225));
	CHECK(gauge::curve_widening(250.0, true) == 0.0);
	CHECK(gauge::curve_widening(30.0, true) == gauge::curve_widening(50.0, true)); // no wider for the sharpest ones
	CHECK(gauge::curve_widening(0.0, false) == 0.0);
	CHECK(gauge::cant_widening(-0.15, 3.0) == doctest::Approx(0.3));
}

TEST_CASE("gauge outline: along a route the widening comes ahead of the curve") {
	Route const route{200.0, 0.15};
	auto const sections{route.sections(gauge::kind::unified)};
	REQUIRE(sections.size() == 201);
	// in the curve to the left the left side is the inner one
	auto const &curve{sections[150]};
	CHECK(curve.upper[1] == doctest::Approx(0.065));
	CHECK(curve.upper[0] == doctest::Approx(0.075));
	CHECK(curve.lower[1] == doctest::Approx(0.065));
	CHECK(curve.cant[1] == doctest::Approx(0.15));
	CHECK(curve.cant[0] == doctest::Approx(-0.15));
	CHECK(curve.tilt == doctest::Approx(-0.1)); // the right rail raised
	// the inner side from 20 m before it on, the outer one from 26 m to 6 m before it
	CHECK(std::abs(sections[79].upper[1]) < 1e-9);
	CHECK(sections[85].upper[1] > 0.001);
	CHECK(sections[85].upper[1] < 0.064);
	CHECK(sections[100].upper[1] == doctest::Approx(0.065));
	CHECK(std::abs(sections[73].upper[0]) < 1e-9);
	CHECK(sections[79].upper[0] > 0.001);
	CHECK(sections[94].upper[0] == doctest::Approx(0.075));
	CHECK(sections[50].tilt == 0.0);
}

TEST_CASE("gauge outline: a gentle curve widens the installation gauge at every height, the unified one only below") {
	Route const route{500.0, 0.0};
	auto const installation{route.sections(gauge::kind::installation)[150]};
	CHECK(installation.upper[0] == doctest::Approx(0.0075));
	CHECK(installation.upper[1] == doctest::Approx(0.0075));
	CHECK(installation.lower[0] == doctest::Approx(0.0075));
	auto const unified{route.sections(gauge::kind::unified)[150]};
	CHECK(std::abs(unified.upper[0]) < 1e-12);
	CHECK(unified.lower[0] == doctest::Approx(0.0075));
	// a road has none, and a route of no points no sections
	auto const road{route.sections(gauge::kind::road)};
	REQUIRE(road.size() == 201);
	CHECK(road[150].lower[0] == 0.0);
	CHECK(gauge::sections(gauge::kind::unified, {}, {}, {}).empty());
}
