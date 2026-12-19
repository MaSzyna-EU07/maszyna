#include "stdafx.h"
#include "doctest.h"
#include "vehicle/continuousload.h"

#include <algorithm>
#include <cmath>
#include <numbers>
#include <vector>

// a load longer than one wagon, long rails on a row of flat wagons, laid along the row (vehicle/continuousload.h)

namespace {

double constexpr rs_length{19.9}; // Rs over the buffers
double constexpr rs_support{7.3}; // its bogie pivots from the centre

// a row of Rs wagons on straight track along +z, buffers touching
std::vector<continuous_load::wagon> straight_row(std::size_t const Count) {
	std::vector<continuous_load::wagon> row;
	for (std::size_t i = 0; i < Count; ++i) {
		continuous_load::wagon wagon;
		wagon.centre = {0.0, 0.0, -(static_cast<double>(i) + 0.5) * rs_length};
		wagon.front = {0.0, 0.0, 1.0};
		wagon.length = rs_length;
		wagon.support = rs_support;
		row.push_back(wagon);
	}
	return row;
}

// a row of Rs wagons on a curve of the radius given, centred at the origin: the bogie pivots on the circle, the body a chord
std::vector<continuous_load::wagon> curved_row(std::size_t const Count, double const Radius) {
	std::vector<continuous_load::wagon> row;
	auto const on_circle = [Radius](double const Arc) { return glm::dvec3{Radius * std::cos(Arc / Radius), 0.0, Radius * std::sin(Arc / Radius)}; };
	for (std::size_t i = 0; i < Count; ++i) {
		auto const centrearc{(static_cast<double>(i) + 0.5) * rs_length};
		auto const a{on_circle(centrearc - rs_support)};
		auto const b{on_circle(centrearc + rs_support)};
		continuous_load::wagon wagon;
		wagon.centre = 0.5 * (a + b);
		wagon.front = glm::normalize(a - b);
		wagon.length = rs_length;
		wagon.support = 0.5 * glm::length(b - a);
		row.push_back(wagon);
	}
	return row;
}

double laid_length(std::vector<continuous_load::piece> const &Pieces) {
	double length{0.0};
	for (auto const &piece : Pieces) {
		length += glm::length(piece.end - piece.start);
	}
	return length;
}

} // namespace

TEST_CASE("continuous load: the bundle length a load name asks for") {
	CHECK(continuous_load::bundle_length_of("szyny_dlugie_120") == doctest::Approx(120.0));
	CHECK(continuous_load::bundle_length_of("szyny_400") == doctest::Approx(400.0));
	CHECK(continuous_load::bundle_length_of("szyny_dlugie") == 0.0);
	CHECK(continuous_load::bundle_length_of("kontener_20ft") == 0.0);
	CHECK(continuous_load::bundle_length_of("szyny_") == 0.0);
	CHECK(continuous_load::bundle_length_of("szyny") == 0.0);
	CHECK(continuous_load::piece_name(0) == "ciagly_00");
	CHECK(continuous_load::piece_name(12) == "ciagly_12");
	CHECK(continuous_load::far_piece_name(3) == "ciagly_03_daleko");
}

TEST_CASE("continuous load: on straight track one bundle covers the row, short of its ends by the margin") {
	auto const row{straight_row(5)};
	continuous_load::settings settings;
	auto const pieces{continuous_load::lay_out(row, settings)};
	auto const expected{5 * rs_length - 2.0 * settings.margin};
	REQUIRE(pieces.size() == static_cast<std::size_t>(std::ceil(expected / settings.piece_length)));
	CHECK(laid_length(pieces) == doctest::Approx(expected).epsilon(1e-6));
	// from 0.3 m inside the front buffers of the first wagon, backwards along -z
	CHECK(pieces.front().start.z == doctest::Approx(-settings.margin));
	CHECK(pieces.back().end.z == doctest::Approx(-(5 * rs_length - settings.margin)));
	for (std::size_t i = 0; i < pieces.size(); ++i) {
		auto const &piece{pieces[i]};
		CHECK(piece.start.x == doctest::Approx(0.0));
		CHECK(piece.start.y == doctest::Approx(0.0));
		CHECK(piece.up.y == doctest::Approx(1.0));
		if (i > 0) {
			// end to end, no gaps
			CHECK(glm::length(piece.start - pieces[i - 1].end) < 1e-9);
			CHECK(piece.wagon >= pieces[i - 1].wagon);
		}
		// the wagon it lies on draws it
		auto const middle{0.5 * (piece.start.z + piece.end.z)};
		CHECK(middle <= -(static_cast<double>(piece.wagon) * rs_length) + 1e-9);
		CHECK(middle >= -(static_cast<double>(piece.wagon) + 1.0) * rs_length - 1e-9);
	}
	CHECK(pieces.back().fraction < 1.0);
	CHECK(pieces.back().fraction > 0.0);
}

TEST_CASE("continuous load: a wagon turned round lays the load the same") {
	auto row{straight_row(6)};
	auto const before{continuous_load::lay_out(row, {})};
	row[2].front = -row[2].front;
	row[5].front = -row[5].front;
	auto const after{continuous_load::lay_out(row, {})};
	REQUIRE(before.size() == after.size());
	for (std::size_t i = 0; i < before.size(); ++i) {
		CHECK(glm::length(before[i].start - after[i].start) < 1e-9);
		CHECK(before[i].wagon == after[i].wagon);
	}
}

TEST_CASE("continuous load: in a curve the rails bend with the track and keep their length") {
	double constexpr radius{300.0};
	auto const row{curved_row(20, radius)};
	continuous_load::settings settings;
	auto const pieces{continuous_load::lay_out(row, settings)};
	REQUIRE_FALSE(pieces.empty());
	// the rails lie over the track, within a few centimetres of the circle the bogies run on; past the outer supports of
	// the row (on the end wagons) they stick out straight, as a bundle held at its supports does
	auto worst{0.0};
	for (auto const &piece : pieces) {
		if (piece.wagon == 0 || piece.wagon + 1 == row.size()) {
			continue;
		}
		worst = std::max(worst, std::abs(glm::length(piece.start) - radius));
		worst = std::max(worst, std::abs(glm::length(piece.end) - radius));
	}
	CHECK(worst < 0.01);
	// the bundle doesn't stretch in the curve: the chords of the pieces are shorter than the arc by a hair
	CHECK(laid_length(pieces) == doctest::Approx(20 * rs_length - 2.0 * settings.margin).epsilon(1e-3));
	// the joints of the pieces bend the bundle by the curve's angle only
	for (std::size_t i = 1; i < pieces.size(); ++i) {
		auto const a{glm::normalize(pieces[i - 1].end - pieces[i - 1].start)};
		auto const b{glm::normalize(pieces[i].end - pieces[i].start)};
		CHECK(std::acos(std::clamp(glm::dot(a, b), -1.0, 1.0)) < 2.0 * settings.piece_length / radius);
	}
}

TEST_CASE("continuous load: the bundle is tied to its middle wagon, the ends slide") {
	double constexpr radius{250.0};
	auto const straight{continuous_load::lay_out(straight_row(9), {})};
	auto const curved{continuous_load::lay_out(curved_row(9, radius), {})};
	REQUIRE(straight.size() == curved.size());
	// the pieces over the middle wagon stay on it, those at the ends move to the wagons' ends, whichever these are
	std::size_t onmiddle_straight{0};
	std::size_t onmiddle_curved{0};
	for (std::size_t i = 0; i < straight.size(); ++i) {
		onmiddle_straight += straight[i].wagon == 4 ? 1 : 0;
		onmiddle_curved += curved[i].wagon == 4 ? 1 : 0;
	}
	CHECK(onmiddle_straight == onmiddle_curved);
}

TEST_CASE("continuous load: bundles of a set length are cut along a long row") {
	continuous_load::settings settings;
	settings.bundle_length = 100.0;
	auto const pieces{continuous_load::lay_out(straight_row(20), settings)};
	// 100 m of rails and the margins need six wagons of 19.9 m: three bundles, and a short one on the last two wagons
	auto const perbundle{static_cast<std::size_t>(std::ceil(100.0 / settings.piece_length))};
	auto const lastbundle{static_cast<std::size_t>(std::ceil((2 * rs_length - 2.0 * settings.margin) / settings.piece_length))};
	CHECK(pieces.size() == 3 * perbundle + lastbundle);
	CHECK(laid_length(pieces) == doctest::Approx(300.0 + 2 * rs_length - 2.0 * settings.margin).epsilon(1e-6));
	// between the bundles a gap, where the wagons of one end and those of the next begin
	auto const gap{glm::length(pieces[perbundle].start - pieces[perbundle - 1].end)};
	CHECK(gap == doctest::Approx(6 * rs_length - 100.0));
}

TEST_CASE("continuous load: each bundle knows its first and its last piece") {
	continuous_load::settings settings;
	settings.bundle_length = 100.0;
	auto const pieces{continuous_load::lay_out(straight_row(20), settings)};
	auto const perbundle{static_cast<std::size_t>(std::ceil(100.0 / settings.piece_length))};
	CHECK(std::ranges::count_if(pieces, &continuous_load::piece::first) == 4);
	CHECK(std::ranges::count_if(pieces, &continuous_load::piece::last) == 4);
	CHECK(pieces.front().first);
	CHECK(pieces[perbundle - 1].last);
	CHECK(pieces[perbundle].first);
	CHECK(pieces.back().last);
	CHECK_FALSE(pieces[1].first);
	CHECK_FALSE(pieces[1].last);
}

TEST_CASE("continuous load: in a curve a piece reaches across the joint, so its bundle shows no gap on the outside") {
	double constexpr radius{300.0};
	double constexpr reach{2.0};
	auto const row{curved_row(10, radius)};
	continuous_load::settings settings;
	settings.bundle_length = 100.0;
	auto const plain{continuous_load::lay_out(row, settings)};
	settings.reach = reach;
	auto const pieces{continuous_load::lay_out(row, settings)};
	REQUIRE(pieces.size() == plain.size());
	for (std::size_t k = 0; k < pieces.size(); ++k) {
		// only the end moves, and only where another piece of the bundle follows
		CHECK(glm::length(pieces[k].start - plain[k].start) < 1e-9);
		if (pieces[k].last) {
			CHECK(glm::length(pieces[k].end - plain[k].end) < 1e-9);
			continue;
		}
		auto const here{glm::normalize(plain[k].end - plain[k].start)};
		auto const next{glm::normalize(plain[k + 1].end - plain[k + 1].start)};
		// the outside of the bend: aside, away from the way the next piece turns
		auto const outside{glm::normalize(here * glm::dot(next, here) - next)};
		// the corner of the end of the piece as far out as the load reaches gets to the end of the next piece
		auto const corner{pieces[k].end + outside * reach};
		CHECK(glm::dot(corner - pieces[k + 1].start, next) >= -1e-9);
		// by no more than that
		CHECK(glm::length(pieces[k].end - plain[k].end) < 1.01 * reach * 2.0 * settings.piece_length / radius);
	}
	// on straight track nothing to reach across
	auto const straight{continuous_load::lay_out(straight_row(10), settings)};
	settings.reach = 0.0;
	auto const straightplain{continuous_load::lay_out(straight_row(10), settings)};
	for (std::size_t k = 0; k < straight.size(); ++k) {
		CHECK(glm::length(straight[k].end - straightplain[k].end) < 1e-9);
	}
}

TEST_CASE("continuous load: a single wagon carries its own piece of rails") {
	auto const pieces{continuous_load::lay_out(straight_row(1), {})};
	CHECK(laid_length(pieces) == doctest::Approx(rs_length - 0.6));
	for (auto const &piece : pieces) {
		CHECK(piece.wagon == 0);
	}
	CHECK(continuous_load::lay_out({}, {}).empty());
}
