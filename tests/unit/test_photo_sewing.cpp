// the tracks found on the aerial photo square by square sewn into whole ones (editor/editorPhotoSewing.hpp)

#include "stdafx.h"
#include "doctest.h"
#include "editor/editorPhotoSewing.hpp"
#include "utilities/stepped.h"

#include <algorithm>
#include <cmath>
#include <functional>
#include <numbers>
#include <vector>

namespace {

using photo_line_search::grid;
using photo_line_search::sewing;
using photo_line_search::square;

using line = std::function<glm::dvec2(double)>;

// the part of the line the search of the square tells: with the margin around it, every 5 m; Shift: where the first point lies
photo_auto::track seen(grid const &Grid, square const &Square, line const &Line, double const Length, bool const Backwards, double const Shift) {
	auto const area{Grid.searched(Square)};
	photo_auto::track result;
	for (auto const at : stepped(Shift, Length, 5.0)) {
		if (auto const point{Line(at)}; area.holds(point)) {
			photo_follow::point one;
			one.position = point;
			one.direction = glm::normalize(Line(at + 0.01) - Line(at - 0.01));
			result.axis.push_back(one);
		}
	}
	if (Backwards) {
		std::ranges::reverse(result.axis);
		for (auto &point : result.axis) {
			point.direction = -point.direction;
		}
	}
	for (std::size_t i = 1; i < result.axis.size(); ++i) {
		result.axis[i].along = result.axis[i - 1].along + glm::distance(result.axis[i - 1].position, result.axis[i].position);
	}
	return result;
}

// the tracks seen in one square, the ones longer than a point; Count: how many squares were searched before
photo_lay::found seen_in(grid const &Grid, square const &Square, std::vector<std::pair<line, double>> const &Lines, int const Count) {
	photo_lay::found found;
	for (auto const &[track, length] : Lines) {
		if (auto part{seen(Grid, Square, track, length, Count % 2 == 1, 1.7 * (Count % 3))}; part.axis.size() > 1) {
			found.tracks.push_back(std::move(part));
		}
	}
	return found;
}

// the squares gone through from the one given till none is left; each second one tells its tracks the other way about
struct searched {
	sewing sewn;
	int squares{0};
};
searched search(grid const &Grid, square const &First, std::vector<std::pair<line, double>> const &Lines) {
	searched result{sewing{Grid}};
	std::vector<square> next{First};
	while (false == next.empty() && result.squares < 200) {
		for (auto const &one : next) {
			result.sewn.add(one, seen_in(Grid, one, Lines, result.squares));
			++result.squares;
		}
		next = result.sewn.next();
	}
	return result;
}

// each point of the track goes on from the one before it, the way it's told to run
void check_runs_on(photo_auto::track const &Track) {
	for (std::size_t i = 1; i < Track.axis.size(); ++i) {
		auto const step{Track.axis[i].position - Track.axis[i - 1].position};
		CAPTURE(i);
		CHECK(glm::length(step) < 14.5);
		CHECK(glm::dot(step, Track.axis[i - 1].direction) > 0.9);
		CHECK(Track.axis[i].along > Track.axis[i - 1].along);
	}
}

} // namespace

TEST_CASE("photo sewing: a track over many squares is one, whichever way it was found in each, and the search stops at its ends") {
	grid const squares;
	line const straight{[](double const At) { return glm::dvec2{100.0 + 0.8 * At, 200.0 + 0.6 * At}; }};
	auto const [sewn, count]{search(squares, squares.at(straight(3000.0)), {{straight, 6000.0}})};
	auto const found{sewn.result()};
	REQUIRE(found.tracks.size() == 1);
	CHECK(found.tracks.front().length() == doctest::Approx(6000.0).epsilon(0.002));
	check_runs_on(found.tracks.front());
	// the squares it runs through and no others
	CHECK(count < 12);
	CHECK(sewn.next().empty());
	// and with the points far apart: each part ends well before the border
	line const level{[](double const At) { return glm::dvec2{2.0 * At, 300.0}; }};
	auto const [sparse, squares_gone]{search(squares, {0, 0}, {{level, 2500.0}})};
	CHECK(sparse.result().tracks.size() == 1);
}

TEST_CASE("photo sewing: a square is searched from where the tracks of the ones done run into it") {
	grid const squares;
	line const straight{[](double const At) { return glm::dvec2{At, 500.0}; }};
	sewing sewn{squares};
	photo_lay::found found;
	found.tracks.push_back(seen(squares, {1, 0}, straight, 5000.0, true, 0.0));
	sewn.add({1, 0}, found);
	auto const right{sewn.seeds({2, 0})};
	REQUIRE(right.size() == 1);
	CHECK(squares.searched({2, 0}).holds(right.front().point));
	CHECK(right.front().way.x == doctest::Approx(1.0));
	auto const left{sewn.seeds({0, 0})};
	REQUIRE(left.size() == 1);
	CHECK(squares.searched({0, 0}).holds(left.front().point));
	CHECK(left.front().way.x == doctest::Approx(-1.0));
	CHECK(sewn.seeds({1, 1}).empty());
}

TEST_CASE("photo sewing: two tracks 4 m apart stay two, along a curve and over the corner of the squares") {
	grid const squares;
	auto const arc = [](double const Radius) {
		return line{[Radius](double const At) { return glm::dvec2{Radius * std::cos(At / Radius), Radius * std::sin(At / Radius)}; }};
	};
	double constexpr quarter{0.5 * std::numbers::pi};
	auto const [sewn, count]{search(squares, squares.at(arc(2000.0)(500.0)), {{arc(2000.0), 2000.0 * quarter}, {arc(2004.0), 2004.0 * quarter}})};
	auto const found{sewn.result()};
	REQUIRE(found.tracks.size() == 2);
	for (auto const &track : found.tracks) {
		check_runs_on(track);
		auto const radius{glm::length(track.axis.front().position)};
		for (auto const &point : track.axis) {
			CHECK(glm::length(point.position) == doctest::Approx(radius).epsilon(1e-6));
		}
	}
}

TEST_CASE("photo sewing: a ring is sewn once around and ends") {
	grid const squares;
	line const ring{[](double const At) { return glm::dvec2{1200.0 * std::cos(At / 1200.0), 1200.0 * std::sin(At / 1200.0)}; }};
	auto const length{2.0 * std::numbers::pi * 1200.0};
	auto const [sewn, count]{search(squares, squares.at(ring(100.0)), {{ring, length}})};
	double total{0.0};
	for (auto const &track : sewn.result().tracks) {
		check_runs_on(track);
		total += track.length();
	}
	CHECK(total == doctest::Approx(length).epsilon(0.01));
}

TEST_CASE("photo sewing: a turnout is told once, on the tracks sewn, the way it runs along them") {
	grid const squares;
	line const main{[](double const At) { return glm::dvec2{At, 500.0}; }};
	// by the border at 1024: its blades before it, its end past it
	photo_auto::turnout turnout;
	turnout.tip = {990.0, 500.0};
	for (auto const past : {5.0, 40.0}) {
		CAPTURE(past);
		sewing sewn{squares};
		line const leaving{[past](double const At) { return glm::dvec2{1024.0 + past + At, 501.8 + 0.11 * At}; }};
		turnout.end = leaving(0.0);
		for (auto const &[one, back] : {std::pair{square{1, 0}, true}, std::pair{square{0, 0}, false}, std::pair{square{2, 0}, false}}) {
			photo_lay::found found;
			found.tracks = {seen(squares, one, main, 2900.0, back, 0.0), seen(squares, one, leaving, 1500.0, false, 0.0)};
			auto own{turnout};
			own.main = 0;
			own.branch = 1;
			own.branch_start = true;
			own.direction = back ? -1 : 1;
			if (one.first < 2) {
				found.turnouts.push_back(own);
			}
			sewn.add(one, found);
		}
		auto const found{sewn.result()};
		REQUIRE(found.tracks.size() == 2);
		REQUIRE(found.turnouts.size() == 1);
		auto const &told{found.turnouts.front()};
		auto const &on{found.tracks[told.main]};
		CHECK(found.tracks[told.branch].length() < on.length());
		// where it starts, and that it runs toward +x
		auto const at{std::ranges::min_element(on.axis, {}, [&told](photo_follow::point const &Each) { return std::abs(Each.along - told.start); })};
		CHECK(glm::distance(at->position, turnout.tip) < 5.0);
		CHECK(at->direction.x * told.direction > 0.0);
		auto const &off{found.tracks[told.branch]};
		CHECK(glm::distance(told.branch_start ? off.axis.front().position : off.axis.back().position, turnout.end) < 1.0);
	}
}

TEST_CASE("photo sewing: a square without tracks ends the search, one done isn't taken again") {
	grid const squares;
	sewing sewn{squares};
	sewn.add({3, 4}, {});
	CHECK(sewn.next().empty());
	CHECK(sewn.result().tracks.empty());
	CHECK(squares.at({-1.0, 1024.0}) == square{-1, 1});
	CHECK(squares.core({-1, 1}).low == glm::dvec2{-1024.0, 1024.0});
}

TEST_CASE("a turnout by the border of two squares which can't be laid is told once") {
	photo_lay::left_out turnout;
	turnout.main = 0;
	turnout.branch = 1;
	turnout.place = {1020.0, 300.0};
	auto beside{turnout}; // two in one square, close to each other: both are there
	beside.place.y += 1.0;
	std::vector<photo_lay::left_out> told;
	photo_line_search::tell_once(told, {turnout, beside});
	CHECK(told.size() == 2);
	// seen again from the square beside, a little aside, its tracks numbered otherwise there
	auto again{turnout};
	again.main = 4;
	again.branch = 2;
	again.place.x += 0.4;
	auto slip{turnout}; // a slip there is another thing
	slip.branch = -1;
	auto other{turnout};
	other.place.x += 200.0;
	photo_line_search::tell_once(told, {again, slip, other});
	REQUIRE(told.size() == 4);
	CHECK(told[2].branch == -1);
	CHECK(told[3].place == other.place);
}

TEST_CASE("a turnout reaching past the end of its main track isn't lost") {
	grid const squares;
	photo_lay::found found;
	found.tracks.push_back(seen(squares, {0, 0}, [](double const At) { return glm::dvec2{200.0 + At, 500.0}; }, 300.0, false, 0.0));
	found.tracks.push_back(seen(squares, {0, 0}, [](double const At) { return glm::dvec2{495.0 + At, 500.5 + At / 9.0}; }, 200.0, false, 0.0));
	photo_auto::turnout turnout;
	turnout.main = 0;
	turnout.branch = 1;
	turnout.tip = {492.0, 500.0};
	turnout.end = {525.0, 503.8};
	found.turnouts = {turnout};
	sewing sewn{squares};
	sewn.add({0, 0}, found);
	auto const all{sewn.result()};
	REQUIRE(all.turnouts.size() == 1);
	CHECK(all.turnouts.front().main != all.turnouts.front().branch);
	CHECK(all.turnouts.front().main >= 0);
}
