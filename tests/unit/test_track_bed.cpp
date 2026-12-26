#include "stdafx.h"

#include "doctest.h"

#include "editor/editorTrackBed.hpp"

#include <array>
#include <cmath>
#include <cstddef>
#include <limits>
#include <numbers>
#include <string>
#include <vector>

// the track bed and the slopes cut out along the formation modifiers (editor/editorTrackBed.cpp), which F5 Terrain, Fields makes
// its painted surfaces of (application/editormodetrackbed_cut.cpp)

namespace
{

// a straight axis along +x from the origin, length metres long, sampled every step metres
track_bed::Axis straight(double const length, double const step, double const halfWidth = 3.0, double const y = 0.0)
{
	std::vector<track_bed::AxisPoint> points;
	points.emplace_back(glm::dvec2{0.0, y}, 10.0, halfWidth);
	points.emplace_back(glm::dvec2{length, y}, 10.0, halfWidth);
	return track_bed::Resampled(points, step);
}

// a profile of the axis with the track bed to its half width and the given kinds, the slopes ending outer metres out
track_bed::SideProfile profileOf(track_bed::Axis const &line, std::vector<int> const &kinds, double const outer)
{
	track_bed::SideProfile profile;
	profile.edge = line.halfWidth;
	profile.kind = kinds;
	for (std::size_t k = 0; k < kinds.size(); ++k)
		profile.outer.push_back(kinds[k] == 0 ? line.halfWidth[k] : line.halfWidth[k] + outer);
	return profile;
}

std::vector<double> unlimited(std::size_t const count)
{
	return std::vector<double>(count, std::numeric_limits<double>::infinity());
}

} // namespace

TEST_CASE("track bed: the axis is resampled every step at most, the ends kept, the normals to the right")
{
	auto const line{straight(100.0, 7.0)};
	REQUIRE(line.Size() == 16); // 100 / 7 -> 15 steps of 6.67 m
	CHECK(line.station.front() == doctest::Approx(0.0));
	CHECK(line.station.back() == doctest::Approx(100.0));
	CHECK(line.points.back().x == doctest::Approx(100.0));
	CHECK(line.station[1] == doctest::Approx(100.0 / 15.0));
	// along x, to the west: the right is +z, the north
	CHECK(line.right[5].x == doctest::Approx(0.0));
	CHECK(line.right[5].y == doctest::Approx(1.0));
	CHECK(line.Aside(5, 0, 2.0).y == doctest::Approx(2.0));
	CHECK(line.Aside(5, 1, 2.0).y == doctest::Approx(-2.0));
}

TEST_CASE("track bed: a gap of up to 3 samples between the same slope is filled, a longer one or between two kinds isn't")
{
	auto const line{straight(45.0, 5.0)}; // 10 samples
	auto profile{profileOf(line, {1, 1, 0, 0, 0, 1, 1, 0, 0, -1}, 4.0)};
	track_bed::FillGaps(profile, line, unlimited(line.Size()));
	CHECK(profile.kind == std::vector<int>{1, 1, 1, 1, 1, 1, 1, 0, 0, -1});
	CHECK(profile.outer[3] == doctest::Approx(7.0));

	auto longer{profileOf(line, {1, 0, 0, 0, 0, 1, 1, 1, 1, 1}, 4.0)};
	track_bed::FillGaps(longer, line, unlimited(line.Size()));
	CHECK(longer.kind[2] == 0);
}

TEST_CASE("track bed: a gap where a track beside cuts the track bed short stays a gap")
{
	auto const line{straight(45.0, 5.0)};
	auto profile{profileOf(line, {1, 1, 0, 0, 1, 1, 1, 1, 1, 1}, 4.0)};
	profile.edge[2] = 1.0; // narrower than the half width: a track beside
	track_bed::FillGaps(profile, line, unlimited(line.Size()));
	CHECK(profile.kind[2] == 0);
	CHECK(profile.kind[3] == 0);
}

TEST_CASE("track bed: slopes shorter than 3 samples are dropped back to the edge")
{
	auto const line{straight(35.0, 5.0)}; // 8 samples
	auto profile{profileOf(line, {0, 1, 1, 0, -1, -1, -1, 0}, 4.0)};
	track_bed::DropShort(profile);
	CHECK(profile.kind == std::vector<int>{0, 0, 0, 0, -1, -1, -1, 0});
	CHECK(profile.outer[1] == doctest::Approx(profile.edge[1]));
	CHECK(profile.outer[5] == doctest::Approx(7.0));
}

TEST_CASE("track bed: the end of a slope is the median of 5 samples, within the limit and the least slope")
{
	auto const line{straight(30.0, 5.0)}; // 7 samples
	auto profile{profileOf(line, {1, 1, 1, 1, 1, 1, 1}, 4.0)};
	profile.outer[3] = 50.0; // one sample off: the median drops it
	auto limit{unlimited(line.Size())};
	limit[5] = 5.0;
	track_bed::SmoothEnds(profile, line, limit, 0.5);
	CHECK(profile.outer[3] == doctest::Approx(7.0));
	CHECK(profile.outer[5] == doctest::Approx(5.0));

	auto narrow{profileOf(line, {1, 1, 1, 1, 1, 1, 1}, 0.1)};
	track_bed::SmoothEnds(narrow, line, unlimited(line.Size()), 0.5);
	CHECK(narrow.outer[3] == doctest::Approx(3.5));
}

TEST_CASE("track bed: a piece is placed by the km of the line where they're known, else by the metres along its modifier")
{
	auto line{straight(250.0, 5.0)};
	line.label = "zmiana 7";
	CHECK(track_bed::Span(line, 0, 20) == "zmiana 7 m 0000-0100");
	line.km = [](std::size_t const k) { return 12.3 + 0.005 * static_cast<double>(k); };
	CHECK(track_bed::Span(line, 0, 20) == "km 012.300-012.400");
	line.km = [](std::size_t const k) { return k == 0 ? std::numeric_limits<double>::quiet_NaN() : 12.4; };
	CHECK(track_bed::Span(line, 0, 20) == "zmiana 7 m 0000-0100");
}

TEST_CASE("track bed: the track bed comes in pieces of the longest length, named, each outlined along one edge and back the other")
{
	auto line{straight(250.0, 5.0)};
	line.label = "zmiana 7";
	std::array<track_bed::SideProfile, 2> const sides{profileOf(line, std::vector<int>(line.Size(), 0), 0.0), profileOf(line, std::vector<int>(line.Size(), 0), 0.0)};
	std::vector<track_bed::Piece> pieces;
	track_bed::BedPieces(line, sides, "L132 t1", 100.0, pieces);
	REQUIRE(pieces.size() == 3);
	CHECK(pieces[0].name == "L132 t1 torowisko zmiana 7 m 0000-0100");
	CHECK(pieces[2].name == "L132 t1 torowisko zmiana 7 m 0200-0250");
	CHECK(pieces[0].bed);
	REQUIRE(pieces[0].outline.size() == 42);
	CHECK(pieces[0].outline.front().y == doctest::Approx(3.0));
	CHECK(pieces[0].outline.back().y == doctest::Approx(-3.0));
	CHECK(track_bed::CutAlongTracks(pieces[0].name));
}

TEST_CASE("track bed: the slopes are pieces of each run, embankment or cutting, left or right")
{
	auto line{straight(45.0, 5.0)};
	line.km = [](std::size_t const k) { return 0.005 * static_cast<double>(k); };
	std::array<track_bed::SideProfile, 2> const sides{profileOf(line, {1, 1, 1, 1, 0, 0, 0, 0, 0, 0}, 4.0), profileOf(line, {0, 0, 0, 0, 0, -1, -1, -1, -1, -1}, 4.0)};
	std::vector<track_bed::Piece> pieces;
	track_bed::SlopePieces(line, sides, "L1", 100.0, pieces);
	REQUIRE(pieces.size() == 2);
	CHECK(pieces[0].name == "L1 nasyp P km 000.000-000.015");
	CHECK(pieces[1].name == "L1 przekop L km 000.025-000.045");
	CHECK_FALSE(pieces[0].bed);
	CHECK(pieces[0].outline.front().y == doctest::Approx(3.0));
	CHECK(pieces[0].outline.back().y == doctest::Approx(7.0));
}

TEST_CASE("track bed: only the names the cut gives count as its pieces")
{
	CHECK(track_bed::CutAlongTracks("L132 t1 torowisko km 012.300-012.400"));
	CHECK(track_bed::CutAlongTracks("L132 t1 nasyp L zmiana 7 m 0000-0100"));
	CHECK(track_bed::CutAlongTracks("L132 t1 przekop P km 012.300-012.400"));
	CHECK_FALSE(track_bed::CutAlongTracks("torowisko przy stacji"));
	CHECK_FALSE(track_bed::CutAlongTracks("L132 t1 km 012.300"));
}

TEST_CASE("track bed: the middle of a piece on a bend stays on its axis")
{
	// a bend of 300 m radius round the origin, the track bed of a piece 100 m long
	std::vector<track_bed::AxisPoint> points;
	for (int degree = 0; degree <= 20; ++degree)
	{
		auto const angle{static_cast<double>(degree) * std::numbers::pi / 180.0};
		points.emplace_back(glm::dvec2{300.0 * std::sin(angle), 300.0 * std::cos(angle)}, 10.0, 3.0);
	}
	auto const line{track_bed::Resampled(points, 5.0)};
	std::array<track_bed::SideProfile, 2> const sides{profileOf(line, std::vector<int>(line.Size(), 0), 0.0), profileOf(line, std::vector<int>(line.Size(), 0), 0.0)};
	std::vector<track_bed::Piece> pieces;
	track_bed::BedPieces(line, sides, "L1", 100.0, pieces);
	REQUIRE_FALSE(pieces.empty());
	auto const middle{track_bed::PieceMiddle(pieces[0].outline)};
	CHECK(glm::length(middle) == doctest::Approx(300.0).epsilon(0.001));
	// the middle of the outline itself lies inside the bend, a couple of metres towards a track beside
	glm::dvec2 mean{0.0};
	for (auto const &point : pieces[0].outline)
		mean += point / static_cast<double>(pieces[0].outline.size());
	CHECK(glm::length(mean) < 299.0);
}

TEST_CASE("track bed: the axes beside limit the track bed halfway, and a point is known by the axis nearest to it")
{
	track_bed::AxisGrid grid;
	auto const first{straight(100.0, 1.0, 3.0, 0.0)};
	auto const second{straight(100.0, 1.0, 3.0, 4.0)};
	grid.Add(first, 0);
	grid.Add(second, 1);
	auto const limits{grid.Limits(first, 50, 0, 20.0)};
	CHECK(limits[0] == doctest::Approx(2.0));
	CHECK(std::isinf(limits[1]));
	auto const nearest{grid.NearestOwner({50.0, 3.5}, 10.0)};
	REQUIRE(nearest.has_value());
	CHECK(nearest->first == 1);
	CHECK(nearest->second == doctest::Approx(0.5));
	CHECK_FALSE(grid.NearestOwner({50.0, 30.0}, 10.0).has_value());
}

TEST_CASE("track bed: the line of a track is named without its number")
{
	CHECK(track_bed::LineName("L132_t1_00491") == "L132 t1");
	CHECK(track_bed::LineName("zw0001_lacz_00000") == "zw0001 lacz");
}

TEST_CASE("track bed: an axis of fewer than two points resamples to nothing")
{
	CHECK(track_bed::Resampled({}, 5.0).Size() == 0);
	std::vector<track_bed::AxisPoint> one;
	one.emplace_back(glm::dvec2{10.0, 20.0}, 10.0, 3.0);
	CHECK(track_bed::Resampled(one, 5.0).Size() == 0);
}
