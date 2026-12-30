#include "stdafx.h"
#include "doctest.h"
#include "scenery_stubs.h"

#include "utilities/Globals.h"
#include "world/Segment.h"
#include "world/SleeperGeometry.h"
#include "world/SleeperLayout.h"
#include "world/SleeperLines.h"
#include "world/SleeperPaths.h"
#include "world/SleeperRules.h"
#include "world/Track.h"

// the files under test need of the tracks little but their paths. the tests link none of them, so they're taken in here
#include "../../world/SleeperPaths.cpp" // NOSONAR(cpp:S5536) see above
#include "../../world/SleeperFeatures.cpp" // NOSONAR(cpp:S5536) see above
#include "../../world/SleeperLines.cpp" // NOSONAR(cpp:S5536) see above
#include "../../world/SleeperLayout.cpp" // NOSONAR(cpp:S5536) see above

#include <array>
#include <cmath>
#include <memory>
#include <numbers>
#include <string>
#include <string_view>
#include <vector>

// where the sleepers and the timbers go under the tracks, as it's worked out today (world/Sleeper*.cpp): the paths they're laid along,
// the frogs and the crossings they turn to, the beams on a line across the tracks, and the beams of a few tracks laid together. the
// numbers are worked out for straight tracks, with sleepers of 2.6 m and rails 20 cm high

// what the files under test take of the parts of the tracks drawn
float TTrack::rail_height() const { return 0.2f; }

// the same as the game's, in scene/scenenode.cpp
float scene::basic_node::radius() const { return m_area.radius == -1.f ? radius_() : m_area.radius; }

namespace track_sleepers {

double plain_length(TTrack const &) { return 2.6; }
bool bedded(TTrack const &) { return true; }
bool lays(TTrack const &) { return true; }

} // namespace track_sleepers

namespace {

namespace sleepers = track_sleepers;

using std::numbers::pi;

void check_point(glm::dvec3 const &Point, glm::dvec3 const &Expected, double const Tolerance = 1e-4) {
	CAPTURE(Point.x);
	CAPTURE(Point.y);
	CAPTURE(Point.z);
	CAPTURE(Expected.x);
	CAPTURE(Expected.y);
	CAPTURE(Expected.z);
	CHECK(glm::length(Point - Expected) < Tolerance);
}

void check_plan(glm::dvec2 const &Point, glm::dvec2 const &Expected, double const Tolerance = 1e-4) {
	CAPTURE(Point.x);
	CAPTURE(Point.y);
	CAPTURE(Expected.x);
	CAPTURE(Expected.y);
	CHECK(glm::length(Point - Expected) < Tolerance);
}

std::unique_ptr<TTrack> straight(std::string_view const Name, glm::dvec3 const &From, glm::dvec3 const &To) {
	scene::node_data data;
	data.name = Name;
	auto track{std::make_unique<TTrack>(data)};
	track->eType = tt_Normal;
	track->Segment = std::make_shared<TSegment>(track.get());
	track->Segment->Init(From, To, 20.0);
	return track;
}

// a track along z, so far to the side and so high
std::unique_ptr<TTrack> along(std::string_view const Name, double const Side = 0.0, double const Height = 1.0, double const Length = 10.2) {
	return straight(Name, {Side, Height, 0.0}, {Side, Height, Length});
}

// a stretch of rails on a line of beams, square to its track
sleepers::band rails_at(double const Across, bool const Carried = true) {
	static sleepers::sampled_path const plain;
	return sleepers::band_of(plain, Across, 1.0, {0.0, 1.0}, Carried);
}

std::vector<sleepers::piece> pieces_of(std::vector<sleepers::band> &Bands, bool const Whole = false) {
	std::vector<sleepers::piece> pieces;
	sleepers::emit_line(Bands, pieces, Whole);
	return pieces;
}

std::vector<double> stations_of(sleepers::anchor const &From, sleepers::anchor const &To) {
	std::vector<double> stations;
	sleepers::spread(From, To, stations);
	return stations;
}

void check_stations(std::vector<double> const &Stations, std::size_t const Count, double const First, double const Step) {
	REQUIRE(Stations.size() == Count);
	for (std::size_t index{0}; index < Count; ++index) {
		CAPTURE(index);
		CHECK(Stations[index] == doctest::Approx(First + Step * static_cast<double>(index)));
	}
}

// the paths crossing the line of a beam square to the first one, 5 m along it
std::vector<sleepers::crossing> crossings_of(std::vector<sleepers::sampled_path> const &Paths) {
	std::vector<sleepers::crossing> crossings;
	sleepers::find_crossings(Paths.front(), {0.0, 1.0, 5.0}, {0.0, 1.0}, {-1.0, 0.0}, 5.55, Paths, crossings);
	return crossings;
}

} // namespace

TEST_CASE("sleepers: directions and beams in the plan") {
	CHECK(sleepers::angle_between({0.0, 1.0}, {1.0, 0.0}) == doctest::Approx(pi / 2.0));
	// either way along them
	CHECK(sleepers::angle_between({0.0, 1.0}, {0.0, -1.0}) == doctest::Approx(0.0));
	check_plan(sleepers::rotated({1.0, 0.0}, pi / 2.0), {0.0, 1.0});
	auto const turned{sleepers::rotated({0.0, 1.0}, 0.1)};
	CHECK(sleepers::turn_off({0.0, 1.0}, turned) == doctest::Approx(0.1));
	CHECK(sleepers::turn_off({0.0, 1.0}, -turned) == doctest::Approx(0.1));

	// beams of 2.6 m along x, taken as 24 cm wide with each other
	auto const box = [](double const X, double const Z) { return sleepers::beam_box{{X, Z}, {1.0, 0.0}, 1.3}; };
	CHECK(sleepers::apart(box(0.0, 0.0), box(0.0, 0.3)));
	CHECK_FALSE(sleepers::apart(box(0.0, 0.0), box(0.0, 0.2)));
	CHECK(sleepers::apart(box(0.0, 0.0), box(2.7, 0.0)));
	CHECK_FALSE(sleepers::apart(box(0.0, 0.0), box(2.5, 0.0)));
	// and 26 cm wide under a point
	CHECK(sleepers::holds(box(0.0, 0.0), {1.2, 0.12}));
	CHECK_FALSE(sleepers::holds(box(0.0, 0.0), {1.4, 0.0}));
	CHECK_FALSE(sleepers::holds(box(0.0, 0.0), {0.0, 0.14}));

	auto const laid{sleepers::box_of({{1.0, 5.0, 2.0}, {4.0, 5.0, 6.0}, {0.0, 0.0, 1.0}})};
	check_plan(laid.centre, {2.5, 4.0});
	check_plan(laid.axis, {0.6, 0.8});
	CHECK(laid.half == doctest::Approx(2.5));
}

TEST_CASE("sleepers: values are found by the cells of the grid their squares reach into") {
	sleepers::plan_grid<int> grid{2.0};
	grid.insert({1.0, 1.0}, 0.5, 7);
	grid.insert({2.0, 1.0}, 0.5, 8);
	CHECK(grid.cells().size() == 2);
	REQUIRE(grid.at({0.1, 0.1}) != nullptr);
	CHECK(*grid.at({0.1, 0.1}) == std::vector<int>{7, 8});
	REQUIRE(grid.at({3.9, 1.9}) != nullptr);
	CHECK(*grid.at({3.9, 1.9}) == std::vector<int>{8});
	CHECK(grid.at({-0.1, 1.0}) == nullptr);
	auto const below = [](int const Value) { return Value < 8; };
	CHECK_FALSE(grid.all_about({1.0, 1.0}, 0.5, below));
	CHECK(grid.all_about({9.0, 9.0}, 0.5, below));
}

TEST_CASE("sleepers: a path is sampled at steps of up to half a metre") {
	auto const track{along("a")};
	auto const path{sleepers::sample(*track, 0)};
	CHECK(path.track == track.get());
	CHECK(path.segment == track->Segment.get());
	CHECK(path.length == doctest::Approx(10.2));
	CHECK(path.gauge == doctest::Approx(1.435));
	CHECK(path.rails == doctest::Approx(0.829));
	CHECK(path.reach == doctest::Approx(1.3));
	CHECK(path.half == doctest::Approx(1.3));
	CHECK(path.line == doctest::Approx(10.2));
	REQUIRE(path.points.size() == 22);
	REQUIRE(path.distances.size() == 22);
	check_point(path.points.front(), {0.0, 1.0, 0.0});
	check_point(path.points.back(), {0.0, 1.0, 10.2});
	check_plan(path.low, {0.0, 0.0});
	check_plan(path.high, {0.0, 10.2});
	// the feet of the rails are the height of a rail below its path
	CHECK(path.level);
	CHECK(path.feet == doctest::Approx(0.8));
	CHECK_FALSE(sleepers::sample(*straight("up", {0.0, 0.0, 0.0}, {0.0, 0.1, 10.0}), 0).level);
	check_plan(sleepers::heading(path, 5.0), {0.0, 1.0});
	check_plan(sleepers::heading(sleepers::sample(*straight("aside", {0.0, 0.0, 0.0}, {-3.0, 0.0, 4.0}), 0), 50.0), {-0.6, 0.8});

	// a track with no path has no samples
	TTrack const none{scene::node_data{}};
	CHECK(sleepers::sample(none, 0).points.empty());
}

TEST_CASE("sleepers: the line of a track goes on through the tracks joined to it") {
	auto const first{along("first")};
	auto const second{straight("second", {0.0, 1.0, 10.2}, {0.0, 1.0, 30.5})};
	auto const third{straight("third", {0.0, 1.0, 35.5}, {0.0, 1.0, 30.5})};
	first->trNext = second.get();
	second->trPrev = first.get();
	second->trNext = third.get();
	// laid the other way round
	third->trNext = second.get();
	for (auto const *track : {first.get(), second.get(), third.get()}) {
		CAPTURE(track->name());
		CHECK(sleepers::sample(*track, 0).line == doctest::Approx(35.5));
	}
	// not through one of another kind
	third->eType = tt_Cross;
	CHECK(sleepers::sample(*first, 0).line == doctest::Approx(30.5));
}

TEST_CASE("sleepers: which of two paths lays the beams") {
	auto const shorter{along("a")};
	auto const longer{along("b", 3.0, 1.0, 20.3)};
	auto const same{along("c", 6.0)};
	auto const a{sleepers::sample(*shorter, 0)};
	auto const b{sleepers::sample(*longer, 0)};
	auto const c{sleepers::sample(*same, 0)};
	CHECK(sleepers::before(b, a));
	CHECK_FALSE(sleepers::before(a, b));
	// as long as each other: by the name
	CHECK(sleepers::before(a, c));
	CHECK_FALSE(sleepers::before(c, a));
	// a switch goes first, its main path before the diverging one
	same->eType = tt_Switch;
	CHECK(sleepers::before(c, b));
	auto diverging{c};
	diverging.path = 1;
	CHECK(sleepers::before(c, diverging));
	CHECK_FALSE(sleepers::before(diverging, c));
}

TEST_CASE("sleepers: a point beside a path, and the place of the path nearest to it") {
	auto const track{along("a")};
	auto const path{sleepers::sample(*track, 0)};
	CHECK(sleepers::near_bounds(path, {1.0, 0.0, 12.0}, 2.0));
	CHECK_FALSE(sleepers::near_bounds(path, {3.0, 0.0, 5.0}, 2.0));

	auto gap{0.0};
	glm::dvec2 direction{0.0};
	REQUIRE(sleepers::beside(path, {1.5, 1.0, 5.0}, 3.0, gap, direction));
	CHECK(gap == doctest::Approx(1.5));
	check_plan(direction, {0.0, 1.0});
	// past the end of the path, further than asked and on another level it isn't beside it
	CHECK_FALSE(sleepers::beside(path, {1.5, 1.0, -1.0}, 3.0, gap, direction));
	CHECK_FALSE(sleepers::beside(path, {2.0, 1.0, 5.0}, 1.5, gap, direction));
	CHECK_FALSE(sleepers::beside(path, {1.5, 2.5, 5.0}, 3.0, gap, direction));

	glm::dvec2 position{0.0};
	CHECK(sleepers::nearest_on(path, {2.0, 4.0}, position, direction) == doctest::Approx(4.0));
	check_plan(position, {0.0, 4.0});
	check_plan(direction, {0.0, 1.0});
	CHECK(sleepers::nearest_on(path, {2.0, -3.0}, position, direction) == doctest::Approx(0.0));
	CHECK(sleepers::nearest_on(path, {2.0, 50.0}, position, direction) == doctest::Approx(10.2));
}

TEST_CASE("sleepers: the feet of the rails, and how far they stand off the plane of others") {
	auto const track{along("a")};
	auto const path{sleepers::sample(*track, 0)};
	glm::dvec3 middle;
	glm::dvec3 across;
	glm::dvec3 forward;
	sleepers::rail_frame(path, 5.0, middle, across, forward);
	check_point(middle, {0.0, 0.8, 5.0});
	check_point(across, {-1.0, 0.0, 0.0});
	check_point(forward, {0.0, 0.0, 1.0});

	auto const raised{along("raised", 4.0, 1.1)};
	auto const above{sleepers::sample(*raised, 0)};
	CHECK(sleepers::off_plane(path, {0.0, 1.0, 5.0}, above) == doctest::Approx(0.1));

	// one climbing by 10 cm on 10.2 m is 5 cm higher in its middle
	auto const climbing{straight("climbing", {4.0, 1.0, 0.0}, {4.0, 1.1, 10.2})};
	CHECK(sleepers::off_plane(sleepers::sample(*climbing, 0), {4.0, 1.05, 5.1}, path) == doctest::Approx(0.05).epsilon(1e-3));
}

TEST_CASE("sleepers: the cant tilts the vector across the rails") {
	auto const before{Global.bRollFix};
	Global.bRollFix = false;
	auto const track{along("a")};
	track->Segment->Init({0.0, 1.0, 0.0}, {0.0, 1.0, 10.2}, 20.0, 10.0, 10.0);
	Global.bRollFix = before;
	auto const path{sleepers::sample(*track, 0)};
	CHECK_FALSE(path.level);
	glm::dvec3 middle;
	glm::dvec3 across;
	glm::dvec3 forward;
	sleepers::rail_frame(path, 5.0, middle, across, forward);
	check_point(across, {-std::cos(glm::radians(10.0)), -std::sin(glm::radians(10.0)), 0.0});
}

TEST_CASE("sleepers: how close two paths share their timbers") {
	auto const track{along("a")};
	auto const path{sleepers::sample(*track, 0)};
	CHECK(sleepers::touch_spacing(path, path, 0.0) == doctest::Approx(2.65));
	CHECK(sleepers::touch_spacing(path, path, pi / 2.0) == doctest::Approx(1.48));
	CHECK(sleepers::shared_spacing(path, path) == doctest::Approx(2.208));

	auto const shares = [&path](double const Side, double const Height) {
		auto const other{along("b", Side, Height)};
		return sleepers::shares_with(sleepers::sample(*other, 0), {Side, Height, 5.0}, {0.0, 1.0}, path);
	};
	CHECK(shares(2.6, 1.0));
	CHECK_FALSE(shares(2.7, 1.0));
	// out of one plane only where they can't be parted
	CHECK_FALSE(shares(2.6, 1.1));
	CHECK(shares(2.1, 1.1));

	// one crossing it square leaves out the sleepers meeting the timbers of the other
	auto const crossing{straight("c", {-5.1, 1.0, 5.0}, {5.1, 1.0, 5.0})};
	auto const square{sleepers::sample(*crossing, 0)};
	CHECK(sleepers::shares_with(square, {1.4, 1.0, 5.0}, {1.0, 0.0}, path));
	CHECK_FALSE(sleepers::shares_with(square, {1.5, 1.0, 5.0}, {1.0, 0.0}, path));
}

TEST_CASE("sleepers: the stretches of a path where something holds, narrowed down to a millimetre") {
	auto const track{along("a")};
	auto const path{sleepers::sample(*track, 0)};
	CHECK(sleepers::stretch_steps(path) == 41);
	auto const middle{sleepers::stretches_where(path, [](glm::dvec3 const &Point, glm::dvec2 const &) { return Point.z > 3.0 && Point.z < 7.0; })};
	REQUIRE(middle.size() == 1);
	check_plan(middle.front(), {3.0, 7.0}, 1.5e-3);
	auto const ends{sleepers::stretches_where(path, [](glm::dvec3 const &Point, glm::dvec2 const &) { return Point.z < 2.0 || Point.z > 8.0; })};
	REQUIRE(ends.size() == 2);
	check_plan(ends.front(), {0.0, 2.0}, 1.5e-3);
	check_plan(ends.back(), {8.0, 10.2}, 1.5e-3);
	auto const all{sleepers::stretches_where(path, [](glm::dvec3 const &, glm::dvec2 const &) { return true; })};
	REQUIRE(all.size() == 1);
	check_plan(all.front(), {0.0, 10.2});
	CHECK(sleepers::stretches_where(path, [](glm::dvec3 const &, glm::dvec2 const &) { return false; }).empty());

	// the stretches left without others, the short ones dropped
	auto const left{sleepers::without({{0.0, 10.0}}, {{2.0, 3.0}, {9.8, 12.0}, {3.2, 4.0}}, 0.3)};
	REQUIRE(left.size() == 2);
	check_plan(left.front(), {0.0, 2.0});
	check_plan(left.back(), {4.0, 9.8});
}

TEST_CASE("sleepers: the beams between two anchors are spread about 60 cm apart") {
	// free ends: half a step from each
	check_stations(stations_of({0.0, 0.5}, {6.0, 0.5}), 10, 0.3, 0.6);
	// pins: a beam at the first one, the last one left to the next stretch
	check_stations(stations_of({0.0, 0.0}, {6.0, 0.0}), 10, 0.0, 0.6);
	// timbers of other paths: a step from each
	check_stations(stations_of({0.0, 1.0}, {6.0, 1.0}), 9, 0.6, 0.6);
	// a track too short for a beam gets one, and no two are further apart than 64.8 cm
	check_stations(stations_of({0.0, 0.5}, {0.2, 0.5}), 1, 0.1, 0.0);
	check_stations(stations_of({0.0, 0.5}, {0.95, 0.5}), 2, 0.2375, 0.475);
	check_stations(stations_of({0.0, 0.5}, {0.89, 0.5}), 2, 0.2225, 0.445);
	// two pins close by, and two timbers with no room between them
	check_stations(stations_of({3.0, 0.0}, {3.2, 0.0}), 1, 3.0, 0.0);
	CHECK(stations_of({0.0, 1.0}, {0.5, 1.0}).empty());
	CHECK(stations_of({5.0, 0.5}, {5.0, 0.5}).empty());
}

TEST_CASE("sleepers: the paths crossing the line of a beam") {
	auto const own{along("own")};
	auto const close{along("close", 4.5)};
	auto const distant{along("distant", 6.0)};
	auto const bridge{along("bridge", 3.0, 3.0)};
	auto const oblique{straight("oblique", {-5.0, 1.0, 0.0}, {5.3, 1.0, 10.3})};
	std::vector const paths{sleepers::sample(*own, 0), sleepers::sample(*close, 0), sleepers::sample(*distant, 0), sleepers::sample(*bridge, 0), sleepers::sample(*oblique, 0)};
	auto const crossings{crossings_of(paths)};
	REQUIRE(crossings.size() == 2);
	CHECK(crossings[0].path == &paths[1]);
	check_point(crossings[0].point, {4.5, 1.0, 5.0});
	check_plan(crossings[0].direction, {0.0, 1.0});
	CHECK(crossings[0].at == doctest::Approx(5.0));
	CHECK(crossings[0].across == doctest::Approx(-4.5));
	CHECK(crossings[0].sine == doctest::Approx(1.0));
	CHECK_FALSE(crossings[0].carried);
	CHECK(crossings[1].path == &paths[4]);
	CHECK(crossings[1].at == doctest::Approx(5.0 * std::sqrt(2.0)));
	CHECK(crossings[1].across == doctest::Approx(0.0));
	CHECK(crossings[1].sine == doctest::Approx(std::sqrt(0.5)));
}

TEST_CASE("sleepers: a line takes the rails of the paths whose sleepers would meet") {
	// the tracks beside one at the zero, by their distance from it and height
	struct placed {
		double side;
		double height;
		bool carried;
	};
	auto const check = [](std::vector<placed> const &Beside, bool const Tight, std::size_t const Offplane) {
		std::vector<std::unique_ptr<TTrack>> tracks;
		tracks.push_back(along("own"));
		for (auto const &other : Beside) {
			tracks.push_back(along("other", other.side, other.height));
		}
		std::vector<sleepers::sampled_path> paths;
		for (auto const &track : tracks) {
			paths.push_back(sleepers::sample(*track, 0));
		}
		auto crossings{crossings_of(paths)};
		REQUIRE(crossings.size() == Beside.size());
		auto const counted{sleepers::faults().offplane.load()};
		sleepers::carry(paths.front(), {0.0, 1.0}, {0.0, 1.0}, crossings, Tight);
		for (std::size_t index{0}; index < Beside.size(); ++index) {
			CAPTURE(index);
			CHECK(crossings[index].carried == Beside[index].carried);
		}
		CHECK(sleepers::faults().offplane.load() - counted == Offplane);
	};
	// the second one meets the first one, not the track laying the line
	check({{2.4, 1.0, true}, {4.8, 1.0, true}}, false, 0);
	check({{2.7, 1.0, false}}, false, 0);
	// tight: only those too close to have sleepers of their own cut short
	check({{2.4, 1.0, false}}, true, 0);
	check({{2.1, 1.0, true}}, true, 0);
	// out of the plane only the ones too close to be parted, which is a fault
	check({{2.4, 1.1, false}}, false, 0);
	check({{2.1, 1.1, true}}, false, 1);
	// too close to one the line takes, however far from the one laying it, as the main track of a scissors crossing past the diverging ones
	check({{2.1, 1.0, true}, {4.2, 1.1, true}}, false, 1);
	check({{2.1, 1.0, true}, {4.5, 1.1, false}}, false, 0);
	// not one past a track the line doesn't take, on the same side
	check({{2.3, 1.1, false}, {2.4, 1.0, false}}, false, 0);
	check({{2.3, 1.1, false}, {-2.4, 1.0, true}}, false, 0);
}

TEST_CASE("sleepers: the rails of a path on a line at an angle to it") {
	sleepers::sampled_path const plain;
	auto const band{sleepers::band_of(plain, 2.0, 0.5, {0.0, 1.0}, false)};
	CHECK(band.from == doctest::Approx(0.342));
	CHECK(band.to == doctest::Approx(3.658));
	CHECK(band.overhang == doctest::Approx(0.942));
	CHECK(band.overhangmin == doctest::Approx(0.5));
	CHECK_FALSE(band.carried);
	CHECK(band.path == &plain);
	CHECK(band.centre == doctest::Approx(2.0));
}

TEST_CASE("sleepers: the beams on a line, apart where there's room between the rails") {
	auto const check = [](sleepers::piece const &Piece, double const From, double const To, bool const Clipped) {
		CHECK(Piece.from == doctest::Approx(From));
		CHECK(Piece.to == doctest::Approx(To));
		CHECK(Piece.clipped == Clipped);
	};
	{
		std::vector bands{rails_at(0.0)};
		auto const pieces{pieces_of(bands)};
		REQUIRE(pieces.size() == 1);
		check(pieces[0], -1.3, 1.3, false);
		CHECK(pieces[0].corefrom == doctest::Approx(-0.829));
		CHECK(pieces[0].coreto == doctest::Approx(0.829));
		CHECK(pieces[0].single == &bands[0]);
	}
	{
		// in whatever order they're given
		std::vector bands{rails_at(4.5), rails_at(0.0)};
		auto const pieces{pieces_of(bands)};
		REQUIRE(pieces.size() == 2);
		check(pieces[0], -1.3, 1.3, false);
		check(pieces[1], 3.2, 5.8, false);
	}
	{
		// less room than two whole ends take: shared between them
		std::vector bands{rails_at(0.0), rails_at(2.4)};
		auto const pieces{pieces_of(bands)};
		REQUIRE(pieces.size() == 2);
		check(pieces[0], -1.3, 1.175, true);
		check(pieces[1], 1.225, 3.7, true);
		auto const whole{pieces_of(bands, true)};
		REQUIRE(whole.size() == 1);
		check(whole[0], -1.3, 3.7, false);
		CHECK(whole[0].single == nullptr);
		CHECK(whole[0].coreto == doctest::Approx(3.229));
	}
	{
		std::vector bands{rails_at(0.0), rails_at(2.0)};
		auto const pieces{pieces_of(bands)};
		REQUIRE(pieces.size() == 1);
		check(pieces[0], -1.3, 3.3, false);
		CHECK(pieces[0].single == nullptr);
	}
}

TEST_CASE("sleepers: a beam ends short of the rails its line doesn't carry") {
	auto const check = [](double const Fence, double const From, double const To, std::size_t const Faults) {
		CAPTURE(Fence);
		std::vector bands{rails_at(0.0), rails_at(Fence, false)};
		auto const counted{sleepers::faults().clipped.load()};
		auto const pieces{pieces_of(bands)};
		REQUIRE(pieces.size() == 1);
		CHECK(pieces[0].from == doctest::Approx(From));
		CHECK(pieces[0].to == doctest::Approx(To));
		CHECK(pieces[0].clipped);
		CHECK(sleepers::faults().clipped.load() - counted == Faults);
	};
	check(2.0, -1.3, 1.079, 0);
	check(-2.0, -1.079, 1.3, 0);
	// closer the end is cut to less than the least overhang, which is a fault
	check(1.8, -1.3, 0.921, 1);
	check(-1.8, -0.921, 1.3, 1);
}

TEST_CASE("sleepers: a timber longer than 8.5 m is cut at the widest gap of the rails") {
	std::vector bands{rails_at(0.0), rails_at(3.0), rails_at(8.0)};
	auto pieces{pieces_of(bands, true)};
	REQUIRE(pieces.size() == 1);
	CHECK(pieces[0].to - pieces[0].from == doctest::Approx(10.6));
	sleepers::cut_long(bands, pieces);
	REQUIRE(pieces.size() == 2);
	CHECK(pieces[0].from == doctest::Approx(-1.3));
	CHECK(pieces[0].to == doctest::Approx(4.3));
	CHECK(pieces[0].coreto == doctest::Approx(3.829));
	CHECK(pieces[1].from == doctest::Approx(6.7));
	CHECK(pieces[1].corefrom == doctest::Approx(7.171));
	CHECK(pieces[1].to == doctest::Approx(9.3));
	CHECK(pieces[1].coreto == doctest::Approx(8.829));

	// one short enough stays
	std::vector two{rails_at(0.0), rails_at(5.0)};
	auto kept{pieces_of(two, true)};
	sleepers::cut_long(two, kept);
	CHECK(kept.size() == 1);
}

TEST_CASE("sleepers: tracks crossing square lay their beams as a grid") {
	auto const first{straight("first", {0.0, 1.0, -10.1}, {0.0, 1.0, 10.1})};
	auto const second{straight("second", {-10.1, 1.0, 0.0}, {10.1, 1.0, 0.0})};
	std::vector const paths{sleepers::sample(*first, 0), sleepers::sample(*second, 0)};
	auto const features{sleepers::find_features(paths)};
	REQUIRE(features.size() == 1);
	auto const &crossing{features.front()};
	check_plan(crossing.point, {0.0, 0.0});
	check_plan(crossing.bisector, {std::sqrt(0.5), std::sqrt(0.5)});
	CHECK(crossing.grid);
	CHECK_FALSE(crossing.frog);
	CHECK(crossing.at[0] == doctest::Approx(10.1));
	CHECK(crossing.at[1] == doctest::Approx(10.1));
	auto const until{1.48 / std::sqrt(2.0)};
	CHECK(crossing.until == doctest::Approx(until));
	CHECK(crossing.full == doctest::Approx(-until));
	CHECK(crossing.back == doctest::Approx(until + 2.4));
	CHECK(crossing.from == doctest::Approx(-until - 2.4));
	// the beams of a grid keep square to their own track
	check_plan(sleepers::beam_direction({0.0, 1.0, 0.0}, {0.0, 1.0}, features), {0.0, 1.0});
}

TEST_CASE("sleepers: the timbers of a diamond lie square to the middle between its tracks") {
	auto const angle{0.2};
	auto const first{straight("first", {0.0, 1.0, -10.1}, {0.0, 1.0, 10.1})};
	glm::dvec3 const end{10.1 * std::sin(angle), 0.0, 10.1 * std::cos(angle)};
	glm::dvec3 const height{0.0, 1.0, 0.0};
	auto const second{straight("second", height - end, height + end)};
	std::vector const paths{sleepers::sample(*first, 0), sleepers::sample(*second, 0)};
	auto const features{sleepers::find_features(paths)};
	REQUIRE(features.size() == 1);
	auto const &crossing{features.front()};
	glm::dvec2 const bisector{std::sin(angle / 2.0), std::cos(angle / 2.0)};
	check_plan(crossing.point, {0.0, 0.0});
	check_plan(crossing.bisector, bisector);
	CHECK(crossing.sine == doctest::Approx(std::sin(angle / 2.0)));
	CHECK_FALSE(crossing.grid);
	// the sleepers would meet for 13 m, the tracks end before with nothing going on from them
	auto const until{10.1 * std::cos(angle / 2.0)};
	CHECK(crossing.until == doctest::Approx(until));
	CHECK(crossing.full == doctest::Approx(-until));
	CHECK(crossing.back == doctest::Approx(until + 0.03));
	CHECK(crossing.from == doctest::Approx(-until - 0.03));

	check_plan(sleepers::beam_direction({0.0, 1.0, 0.0}, {0.0, 1.0}, features), bisector);
	// either way along the track
	check_plan(sleepers::beam_direction({0.0, 1.0, 0.0}, {0.0, -1.0}, features), -bisector);
	// not past the crossing, nor under a track beside it
	check_plan(sleepers::beam_direction({0.0, 1.0, 20.0}, {0.0, 1.0}, features), {0.0, 1.0});
	check_plan(sleepers::beam_direction({3.0, 1.0, 0.0}, {0.0, 1.0}, features), {0.0, 1.0});
}

TEST_CASE("sleepers: tracks joined end to end or on two levels don't cross") {
	auto const first{along("first")};
	auto const joined{straight("joined", {0.0, 1.0, 10.2}, {5.0, 1.0, 15.0})};
	auto const above{straight("above", {-5.1, 3.0, 5.0}, {5.1, 3.0, 5.0})};
	std::vector const paths{sleepers::sample(*first, 0), sleepers::sample(*joined, 0), sleepers::sample(*above, 0)};
	CHECK(sleepers::find_features(paths).empty());
}

TEST_CASE("sleepers: the frog of a switch is where its paths are a gauge apart") {
	auto const angle{0.1};
	auto const main{straight("main", {0.0, 0.0, 0.0}, {0.0, 0.0, 30.1})};
	auto const diverging{straight("diverging", {0.0, 0.0, 0.0}, {30.0 * std::sin(angle), 0.0, 30.0 * std::cos(angle)})};
	std::vector paths{sleepers::sample(*main, 0), sleepers::sample(*diverging, 0)};
	// both the paths of one switch
	main->eType = tt_Switch;
	paths[1].track = main.get();
	paths[1].path = 1;
	auto const features{sleepers::find_features(paths)};
	REQUIRE(features.size() == 1);
	auto const &frog{features.front()};
	auto const gauge{1.435};
	auto const at{gauge / std::sin(angle)};
	CHECK(frog.frog);
	CHECK_FALSE(frog.crossover);
	CHECK(frog.at[0] == doctest::Approx(at * std::cos(angle)));
	CHECK(frog.at[1] == doctest::Approx(at));
	check_plan(frog.point, {gauge / 2.0, at * std::cos(angle)});
	check_plan(frog.bisector, {std::sin(angle / 2.0), std::cos(angle / 2.0)});
	CHECK(frog.spacing == doctest::Approx(gauge));
	CHECK(frog.from == doctest::Approx(-3.6));
	CHECK(frog.full == doctest::Approx(0.0));
	// till the plain sleepers of both wouldn't touch
	auto const until{(2.65 - gauge) / (2.0 * std::sin(angle / 2.0))};
	CHECK(frog.until == doctest::Approx(until));
	CHECK(frog.back == doctest::Approx(until + 0.03));
}

TEST_CASE("sleepers: a track alone lies on plain sleepers") {
	test::scenery_scope const scenery;
	auto const track{along("a", 0.0, 1.0, 100.2)};
	CHECK(sleepers::cluster_of(*track) == std::vector<TTrack const *>{track.get()});
	std::array<TTrack const *, 1> const tracks{track.get()};
	auto const laid{sleepers::lay_out(tracks, 5)};
	REQUIRE(laid != nullptr);
	CHECK(laid->epoch == 5);
	auto const &beams{laid->beams.at(track.get())};
	REQUIRE(beams.size() == 167);
	for (std::size_t index{0}; index < beams.size(); ++index) {
		CAPTURE(index);
		auto const &beam{beams[index]};
		auto const z{0.3 + 0.6 * static_cast<double>(index)};
		check_point(beam.from, {1.3, 0.8, z});
		check_point(beam.to, {-1.3, 0.8, z});
		check_point(beam.along, {0.0, 0.0, 1.0});
		CHECK(beam.plain);
		CHECK(beam.corefrom == doctest::Approx(0.471));
		CHECK(beam.coreto == doctest::Approx(2.129));
		CHECK(beam.panel == nullptr);
	}
}

TEST_CASE("sleepers: two tracks laid together share timbers only where they're too close") {
	test::scenery_scope const scenery;
	auto const first{along("a", 0.0, 1.0, 100.2)};
	SUBCASE("4.5 m apart each has its own") {
		auto const second{along("b", 4.5, 1.0, 100.2)};
		std::array<TTrack const *, 2> const tracks{first.get(), second.get()};
		auto const laid{sleepers::lay_out(tracks, 1)};
		for (auto const *track : tracks) {
			CAPTURE(track->name());
			auto const &beams{laid->beams.at(track)};
			CHECK(beams.size() == 167);
			CHECK(std::ranges::all_of(beams, [](sleepers::beam const &Beam) { return Beam.plain; }));
		}
	}
	SUBCASE("2 m apart one timber lies under both, laid with the first by the name") {
		auto const second{along("b", 2.0, 1.0, 100.2)};
		std::array<TTrack const *, 2> const tracks{second.get(), first.get()};
		auto const laid{sleepers::lay_out(tracks, 1)};
		CHECK(laid->beams.at(second.get()).empty());
		auto const &beams{laid->beams.at(first.get())};
		REQUIRE(beams.size() == 167);
		for (std::size_t index{0}; index < beams.size(); ++index) {
			CAPTURE(index);
			auto const z{0.3 + 0.6 * static_cast<double>(index)};
			check_point(beams[index].from, {3.3, 0.8, z}, 1e-3);
			check_point(beams[index].to, {-1.3, 0.8, z}, 1e-3);
			CHECK_FALSE(beams[index].plain);
		}
	}
}

TEST_CASE("sleepers: the tracks behind a switch with a model of timbers go on with its timbers") {
	test::scenery_scope scenery;
	auto const path = [](glm::dvec3 const &From, glm::dvec3 const &To) {
		segment_data data;
		data.points[segment_data::point::start] = From;
		data.points[segment_data::point::end] = To;
		return data;
	};
	auto const laid = [&scenery, &path](std::string_view const Name, glm::dvec3 const &From, glm::dvec3 const &To) -> TTrack & {
		auto &track{scenery.track({path(From, To)})};
		track.m_name = Name;
		track.Segment = std::make_shared<TSegment>(&track);
		track.Segment->Init(From, To, 20.0);
		return track;
	};
	// 1:9 apart, 1.8 m at the end of the switch
	auto const apart = [](double const Along) { return glm::dvec3{Along / 9.0, 1.0, Along}; };
	auto &panel{scenery.track({path({0.0, 1.0, 0.0}, {0.0, 1.0, 16.2}), path({0.0, 1.0, 0.0}, apart(16.2))}, tt_Switch)};
	panel.m_name = "switch";
	panel.SwitchExtension = std::make_shared<TSwitchExtension>(&panel, 2);
	for (int index{0}; index < 2; ++index) {
		panel.SwitchExtension->Segments[index] = std::make_shared<TSegment>(&panel);
		panel.SwitchExtension->Segments[index]->Init({0.0, 1.0, 0.0}, index == 0 ? glm::dvec3{0.0, 1.0, 16.2} : apart(16.2), 20.0);
	}
	auto const &main{laid("main", {0.0, 1.0, 16.2}, {0.0, 1.0, 60.0})};
	auto const &diverging{laid("diverging", apart(16.2), apart(60.0))};
	auto const &before{laid("before", {0.0, 1.0, -40.0}, {0.0, 1.0, 0.0})};
	auto const &beside{laid("beside", {-4.5, 1.0, -40.0}, {-4.5, 1.0, 60.0})};

	// a switch with no model of its own gives none
	CHECK(sleepers::panel_by(main) == nullptr);
	panel.m_timber_model_name = "timbers";
	CHECK(sleepers::panel_by(main) == &panel);
	CHECK(sleepers::panel_by(diverging) == &panel);
	// the sleepers of these meet those of no other track
	CHECK(sleepers::panel_by(before) == nullptr);
	CHECK(sleepers::panel_by(beside) == nullptr);
	CHECK(sleepers::panel_by(panel) == nullptr);

	// laid together, no beam lies over another, and past the switch timbers carry both
	auto const cluster{sleepers::cluster_of(main)};
	CHECK(cluster.size() == 3);
	auto const beams{sleepers::lay_out(cluster, 1)};
	std::vector<sleepers::beam_box> boxes;
	auto shared{0};
	for (auto const &[track, placed] : beams->beams)
		for (auto const &beam : placed) {
			auto const box{sleepers::box_of(beam)};
			CHECK(std::ranges::all_of(boxes, [&box](sleepers::beam_box const &Other) { return sleepers::apart(Other, box); }));
			boxes.push_back(box);
			if (box.centre.y > 16.5 && box.half > 1.6)
				++shared;
		}
	CHECK(shared >= 4);

	// further than the timbers of a switch reach
	auto const &distant{laid("far", {0.0, 1.0, 100.0}, {0.0, 1.0, 140.0})};
	auto const &parallel{laid("close", {2.0, 1.0, 100.0}, {2.0, 1.0, 140.0})};
	CHECK(sleepers::panel_by(distant) == nullptr);
	CHECK(sleepers::panel_by(parallel) == nullptr);
}

TEST_CASE("The ballast goes down under the timbers of a track with sleepers of its own, no further than they need")
{
	namespace sleepers = track_sleepers;
	// a plain track: its ballast is already moved by the shift set for its sleepers
	CHECK(sleepers::lowering_left(0.0, 0.0) == doctest::Approx(sleepers::bed_drop));
	CHECK(sleepers::lowering_left(-0.02, -0.02) == doctest::Approx(sleepers::bed_drop - 0.02));
	CHECK(sleepers::lowering_left(-0.1, -0.1) == doctest::Approx(0.0));
	CHECK(sleepers::lowering_left(0.05, 0.05) == doctest::Approx(sleepers::bed_drop + 0.05));
	// a switch: its ballast isn't moved by the shift, so it goes all the way
	CHECK(sleepers::lowering_left(0.0, -0.1) == doctest::Approx(0.1));
	CHECK(sleepers::lowering_left(0.0, 0.0) == doctest::Approx(sleepers::bed_drop));
}
