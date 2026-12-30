// characterisation of the shapes the editor gives the tracks (editor/editorTrackShape.cpp): a path made longer or shorter at an end,
// the layouts of a new track, the link of a diverging track to the end it joins, the ease out of a curve and the small rules around
// them. the expected places come from the geometry of the circle and the straight, not from the code

#include "stdafx.h"
#include "doctest.h"

#include "scenery_stubs.h"

#include "editor/editorGeometry.hpp"
#include "editor/editorTrack.hpp"
#include "utilities/Globals.h"

#include <cmath>
#include <vector>

namespace {

using enum segment_data::point;
using kind = editor_track::point_kind;
using reference = editor_track::point_ref;

glm::dvec2 const ahead{0.0, 1.0}; // along z
glm::dvec2 const left{-1.0, 0.0}; // the side a positive turn goes to

segment_data line(glm::dvec3 const &From, glm::dvec3 const &To, float const Roll0 = 0.f, float const Roll1 = 0.f) {
	segment_data path;
	path.points[start] = From;
	path.points[end] = To;
	path.rolls = {Roll0, Roll1};
	return path;
}

segment_data arc(double const Radius, double const Angle, int const Side = 1) { return geometry::arc_pieces({0.0, 0.0, 0.0}, ahead, 0.0, Radius, Angle, Side).front(); }

// where an arc of the radius ends in the plan after a turn by the angle, begun along z from the origin
glm::dvec2 arcEnd(double const Radius, double const Angle) { return ahead * (Radius * std::sin(Angle)) + left * (Radius * (1.0 - std::cos(Angle))); }

double lengthOf(std::vector<segment_data> const &Pieces) {
	double length{0.0};
	for (auto const &piece : Pieces)
		length += geometry::bezier{piece}.plan_length();
	return length;
}

void checkPoint(glm::dvec3 const &Is, glm::dvec3 const &Expected, double const Within = 1e-6) {
	CAPTURE(Is.x);
	CAPTURE(Is.y);
	CAPTURE(Is.z);
	CHECK(glm::distance(Is, Expected) <= Within);
}

void checkPlan(glm::dvec3 const &Is, glm::dvec2 const &Expected, double const Within = 1e-3) {
	CAPTURE(Is.x);
	CAPTURE(Is.z);
	CHECK(glm::distance(geometry::plan_of(Is), Expected) <= Within);
}

// each piece starts where the one before ends, going the same way
void checkSmooth(std::vector<segment_data> const &Pieces) {
	for (std::size_t i = 1; i < Pieces.size(); ++i) {
		CAPTURE(i);
		checkPoint(Pieces[i].points[start], Pieces[i - 1].points[end], 1e-6);
		auto const before{glm::normalize(geometry::plan_of(geometry::bezier{Pieces[i - 1]}.first(1.0)))};
		auto const after{glm::normalize(geometry::plan_of(geometry::bezier{Pieces[i]}.first(0.0)))};
		CHECK(std::abs(geometry::signed_angle(before, after)) < 1e-3);
	}
}

editor_track::branch_end endAt(glm::dvec2 const &Place, glm::dvec2 const &Direction) {
	editor_track::branch_end result;
	result.position = {Place.x, 0.0, Place.y};
	result.direction = Direction;
	return result;
}

} // namespace

TEST_CASE("track shape: a straight stretched at its end keeps its grade") {
	auto const path{line({0.0, 0.0, 0.0}, {0.0, 1.0, 100.0}, 2.f, 6.f)};
	SUBCASE("longer: the roll stays that of the end") {
		auto const pieces{editor_track::stretched(path, true, 150.0)};
		REQUIRE(pieces.size() == 1);
		checkPoint(pieces[0].points[start], {0.0, 0.0, 0.0});
		checkPoint(pieces[0].points[end], {0.0, 1.5, 150.0});
		CHECK(pieces[0].rolls[0] == doctest::Approx(2.0));
		CHECK(pieces[0].rolls[1] == doctest::Approx(6.0));
	}
	SUBCASE("shorter: the roll is the one the path had there") {
		auto const pieces{editor_track::stretched(path, true, 50.0)};
		REQUIRE(pieces.size() == 1);
		checkPoint(pieces[0].points[end], {0.0, 0.5, 50.0});
		CHECK(pieces[0].rolls[1] == doctest::Approx(4.0));
	}
	SUBCASE("at the start: the end stays") {
		auto const pieces{editor_track::stretched(path, false, 150.0)};
		REQUIRE(pieces.size() == 1);
		checkPoint(pieces[0].points[start], {0.0, -0.5, -50.0});
		checkPoint(pieces[0].points[end], {0.0, 1.0, 100.0});
		CHECK(pieces[0].rolls[0] == doctest::Approx(2.0));
		CHECK(pieces[0].rolls[1] == doctest::Approx(6.0));
	}
	SUBCASE("to less than half a metre: nothing is left") { CHECK(editor_track::stretched(path, true, 0.4).empty()); }
}

TEST_CASE("track shape: a path without a length can't be stretched") {
	CHECK(editor_track::stretched(line({1.0, 2.0, 3.0}, {1.0, 2.0, 3.0}), true, 50.0).empty());
}

TEST_CASE("track shape: an arc stretched stays on its circle") {
	auto const path{arc(300.0, 0.2)};
	SUBCASE("at its end") {
		auto const pieces{editor_track::stretched(path, true, 90.0)};
		REQUIRE(pieces.size() == 1);
		checkPlan(pieces[0].points[start], {0.0, 0.0});
		checkPlan(pieces[0].points[end], arcEnd(300.0, 0.3), 0.01);
		CHECK(pieces[0].radius == doctest::Approx(300.0));
	}
	SUBCASE("at its start") {
		auto const pieces{editor_track::stretched(path, false, 90.0)};
		REQUIRE(pieces.size() == 1);
		checkPlan(pieces[0].points[start], arcEnd(300.0, -0.1), 0.01);
		checkPlan(pieces[0].points[end], arcEnd(300.0, 0.2), 0.01);
	}
	SUBCASE("far on: up to 330 degrees, in pieces of up to 90") {
		auto const pieces{editor_track::stretched(path, true, 2000.0)};
		CHECK(pieces.size() == 4);
		checkSmooth(pieces);
		CHECK(lengthOf(pieces) == doctest::Approx(300.0 * glm::radians(330.0)).epsilon(1e-3));
	}
}

TEST_CASE("track shape: a curve which is no arc is scaled as a whole") {
	auto path{line({0.0, 0.0, 0.0}, {-5.0, 0.0, 60.0})};
	path.points[control1] = {0.0, 0.0, 20.0};
	path.points[control2] = {4.0, 0.0, -19.6};
	path.radius = 400.f;
	auto const original{geometry::bezier{path}.plan_length()};
	for (auto const atend : {true, false}) {
		CAPTURE(atend);
		auto const pieces{editor_track::stretched(path, atend, original * 0.5)};
		REQUIRE(pieces.size() == 1);
		auto const &piece{pieces[0]};
		checkPoint(piece.points[atend ? start : end], path.points[atend ? start : end]);
		checkPoint(piece.points[atend ? end : start], glm::dvec3{-2.5, 0.0, 30.0});
		checkPoint(piece.points[control1], path.points[control1] * 0.5);
		checkPoint(piece.points[control2], path.points[control2] * 0.5);
		CHECK(piece.radius == doctest::Approx(200.0));
	}
}

TEST_CASE("track shape: the point taken stays the same one when its path falls into pieces") {
	// the path 1 of the track became three
	auto const moved = [](int const Path, kind const Kind) { return editor_track::stretch_remap({Path, Kind}, 1, 3); };
	CHECK(moved(0, kind::end) == reference{0, kind::end});
	CHECK(moved(1, kind::start) == reference{1, kind::start});
	CHECK(moved(1, kind::control1) == reference{1, kind::control1});
	CHECK(moved(1, kind::control2) == reference{3, kind::control2});
	CHECK(moved(1, kind::end) == reference{3, kind::end});
	CHECK(moved(2, kind::start) == reference{4, kind::start});
	CHECK_FALSE(moved(-1, kind::end).valid());
}

TEST_CASE("track shape: the axis at an end points out of the path") {
	auto const path{line({0.0, 0.0, 10.0}, {0.0, 0.0, 30.0})};
	auto const [last, onward]{editor_track::end_axis(path, true)};
	checkPoint(last, {0.0, 0.0, 30.0});
	checkPoint(onward, {0.0, 0.0, 1.0});
	auto const [first, back]{editor_track::end_axis(path, false)};
	checkPoint(first, {0.0, 0.0, 10.0});
	checkPoint(back, {0.0, 0.0, -1.0});
	checkPoint(editor_track::end_axis(line({}, {}), true).second, {0.0, 0.0, 0.0});
}

TEST_CASE("track shape: the paths driven and the middle of a track") {
	test::scenery_scope scenery{false};
	std::vector const paths{line({0.0, 0.0, 0.0}, {0.0, 0.0, 30.0}), line({0.0, 0.0, 30.0}, {0.0, 0.0, 40.0})};
	auto const &track{scenery.track(paths)};
	CHECK(editor_track::driven_paths(track) == 2);
	auto const middle{editor_track::middle(track)};
	CHECK(middle.chainage == doctest::Approx(20.0));
	checkPoint(middle.point, {0.0, 0.0, 20.0});
	CHECK(middle.tangent.z > 0.0);

	// of a switch only its main track counts
	auto const &switchtrack{scenery.track(paths, tt_Switch)};
	CHECK(editor_track::driven_paths(switchtrack) == 1);
	checkPoint(editor_track::middle(switchtrack).point, {0.0, 0.0, 15.0});
	CHECK(editor_track::driven_paths(scenery.track({}, tt_Switch)) == 0);
}

TEST_CASE("track shape: the roll at a joint is told as seen from the track out") {
	test::scenery_scope scenery{false};
	auto const &track{scenery.track({line({0.0, 0.0, 0.0}, {0.0, 0.0, 30.0}, 3.f, 5.f)})};
	CHECK(editor_track::joint_roll(track, {0, kind::start}) == doctest::Approx(3.0));
	CHECK(editor_track::joint_roll(track, {0, kind::end}) == doctest::Approx(-5.0));
	CHECK(editor_track::joint_roll(track, {1, kind::end}) == 0.0);
	CHECK(editor_track::joint_roll(track, {}) == 0.0);

	// the neighbour takes it so that both read the same going on
	auto &onward{scenery.track({line({0.0, 0.0, 30.0}, {0.0, 0.0, 60.0})})};
	auto &towards{scenery.track({line({0.0, 0.0, 60.0}, {0.0, 0.0, 30.0})})};
	editor_track::joint tostart;
	tostart.own = {0, kind::end};
	tostart.other = &onward;
	tostart.theirs = {0, kind::start};
	auto toend{tostart};
	toend.other = &towards;
	toend.theirs = {0, kind::end};
	auto stale{tostart}; // of a path the neighbour has no more
	stale.theirs = {4, kind::start};
	editor_track::match_rolls(track, {tostart, toend, stale});
	CHECK(onward.m_paths[0].rolls[0] == doctest::Approx(5.0));
	CHECK(onward.m_paths[0].rolls[1] == doctest::Approx(0.0));
	CHECK(towards.m_paths[0].rolls[1] == doctest::Approx(-5.0));
}

TEST_CASE("track shape: a point of a switch goes to its main track") {
	test::scenery_scope scenery{false};
	std::vector const paths{line({0.0, 0.0, 0.0}, {0.0, 0.0, 30.0}), line({0.0, 0.0, 0.0}, {-2.0, 0.0, 30.0})};
	auto const &switchtrack{scenery.track(paths, tt_Switch)};
	auto const &track{scenery.track(paths)};
	CHECK(editor_track::switch_main(switchtrack, {1, kind::start}) == reference{0, kind::start});
	CHECK(editor_track::switch_main(track, {1, kind::start}) == reference{1, kind::start});
	CHECK_FALSE(editor_track::switch_main(switchtrack, {}).valid());
	CHECK(editor_track::outward(track, {0, kind::start}).z < 0.0);
	CHECK(editor_track::outward(track, {0, kind::end}).z > 0.0);
}

TEST_CASE("track shape: the tip of the blade is the first short piece of the diverging track") {
	auto diverging{line({0.0, 0.0, 0.0}, {-2.0, 0.0, 30.0})};
	CHECK(editor_track::blade_tip_of(diverging) == 0.0);
	diverging.pieces = {line({0.0, 0.0, 0.0}, {0.0, 0.0, 1.2}), line({0.0, 0.0, 1.2}, {-2.0, 0.0, 30.0})};
	CHECK(editor_track::blade_tip_of(diverging) == doctest::Approx(1.2));
	diverging.pieces[0] = line({0.0, 0.0, 0.0}, {0.0, 0.0, 5.5});
	CHECK(editor_track::blade_tip_of(diverging) == 0.0);
}

TEST_CASE("track shape: the drive of a switch stands by the tips of its blades") {
	test::scenery_scope scenery{false};
	auto main{line({0.0, 2.0, 0.0}, {0.0, 2.0, 27.0})};
	auto diverging{line({0.0, 2.0, 0.0}, {-1.5, 2.0, 27.0})};
	diverging.pieces = {line({0.0, 2.0, 0.0}, {0.0, 2.0, 1.35}), line({0.0, 2.0, 1.35}, {-1.5, 2.0, 27.0})};
	SUBCASE("a level switch") {
		auto const spot{editor_track::drive_spot_of(scenery.track({main, diverging}, tt_Switch))};
		REQUIRE(spot.has_value());
		checkPoint(spot->location, {0.0, 2.0, 1.35}, 1e-3);
		CHECK(spot->yaw == doctest::Approx(0.0));
		CHECK(spot->rightswitch);
		CHECK(std::abs(spot->tilt.x) < 1e-9);
		CHECK(std::abs(spot->tilt.y) < 1e-9);
	}
	SUBCASE("a drive goes with its bay over the one between two timbers past the tips of the blades, wherever its zero is") {
		auto const &track{scenery.track({main, diverging}, tt_Switch)};
		// across the switch as it goes, given from either end; the tips are 1.35 m from the joint
		auto const timbers_at = [](std::vector<double> const &Stations) {
			std::vector<track_sleepers::beam> timbers;
			for (auto const at : Stations) {
				timbers.push_back({{timbers.size() % 2 == 0 ? -1.3 : 1.3, 2.0, at}, {timbers.size() % 2 == 0 ? 1.3 : -1.3, 2.0, at}, {0.0, 0.0, 1.0}});
			}
			return timbers;
		};
		// for a drive on the right, 0 without a bay
		auto const middle_of = [&track](std::vector<track_sleepers::beam> const &Timbers) { return editor_track::timber_bay(track, Timbers, 1.15).value_or(0.0); };
		auto const bay{editor_track::timber_bay(track, timbers_at({2.1, 0.3, 0.9, 1.5, 2.7}), 1.15)};
		REQUIRE(bay.has_value());
		CHECK(*bay == doctest::Approx(1.8));
		// the rods don't go by the tips themselves, nor where a timber is missing, nor far from them
		CHECK(middle_of(timbers_at({1.1, 1.7, 2.3})) == doctest::Approx(2.0));
		CHECK(middle_of(timbers_at({0.3, 0.9, 2.1})) == 0.0);
		CHECK(middle_of(timbers_at({3.0, 3.6})) == 0.0);
		CHECK(middle_of({}) == 0.0);
		// a timber which ends before the plates, one of a track beside: not the ones it's screwed to
		auto others{timbers_at({0.3, 0.9, 1.5, 2.1, 2.7})};
		others.push_back({{2.0, 2.0, 1.8}, {4.6, 2.0, 1.8}, {0.0, 0.0, 1.0}});
		others.push_back({{-0.9, 2.0, 1.8}, {0.9, 2.0, 1.8}, {0.0, 0.0, 1.0}});
		CHECK(middle_of(others) == doctest::Approx(1.8));
		// timbers turned to the switch, as in a slip: the drive stays square to the track, its plates over the timbers where they lie on its side
		auto const turn{0.055};
		std::vector<track_sleepers::beam> turned;
		for (auto const at : {0.3, 0.9, 1.5, 2.1, 2.7}) {
			turned.push_back({{-1.3 * std::cos(turn), 2.0, at - 1.3 * std::sin(turn)}, {1.3 * std::cos(turn), 2.0, at + 1.3 * std::sin(turn)}, {0.0, 0.0, 1.0}});
		}
		for (auto const across : {1.15, 1.0, -1.15}) {
			CAPTURE(across);
			auto const middle{1.8 - across * std::tan(turn)};
			auto const found{editor_track::timber_bay(track, turned, across)};
			REQUIRE(found.has_value());
			CHECK(*found == doctest::Approx(middle));
			auto const spot{editor_track::drive_spot_of(track, {1.79}, found)};
			REQUIRE(spot.has_value());
			CHECK(spot->yaw == doctest::Approx(0.0));
			checkPoint(spot->location + glm::dvec3{0.0, 0.0, 1.79}, {0.0, 2.0, middle}, 1e-3);
		}
		for (auto const middle : {0.57, 0.325, 0.0, 1.79}) {
			CAPTURE(middle);
			auto const spot{editor_track::drive_spot_of(track, {middle}, bay)};
			REQUIRE(spot.has_value());
			checkPoint(spot->location + glm::dvec3{0.0, 0.0, middle}, {0.0, 2.0, 1.8}, 1e-3);
			auto const alone{editor_track::drive_spot_of(track, {middle})};
			REQUIRE(alone.has_value());
			checkPoint(alone->location + glm::dvec3{0.0, 0.0, middle}, {0.0, 2.0, 1.675}, 1e-3);
		}
		// one which doesn't say goes by the tips, timbers or not
		auto const old{editor_track::drive_spot_of(track, {}, bay)};
		REQUIRE(old.has_value());
		checkPoint(old->location, {0.0, 2.0, 1.35}, 1e-3);
		// the height over the points of the track
		auto const lifted{editor_track::drive_spot_of(track, {0.57, 0.05})};
		REQUIRE(lifted.has_value());
		CHECK(lifted->location.y == doctest::Approx(2.05));
	}
	SUBCASE("the other hand") {
		diverging.points[end].x = 1.5;
		auto const spot{editor_track::drive_spot_of(scenery.track({main, diverging}, tt_Switch))};
		REQUIRE(spot.has_value());
		CHECK_FALSE(spot->rightswitch);
	}
	SUBCASE("towards -x: the yaw is between 0 and 360") {
		main.points[end] = {-27.0, 2.0, 0.0};
		auto const spot{editor_track::drive_spot_of(scenery.track({main, diverging}, tt_Switch))};
		REQUIRE(spot.has_value());
		CHECK(spot->yaw == doctest::Approx(270.0));
	}
	SUBCASE("uphill and canted") {
		main.points[end].y = 2.27;
		main.rolls = {4.f, 4.f};
		auto const rollfix{Global.bRollFix};
		Global.bRollFix = false;
		auto const &track{scenery.track({main, diverging}, tt_Switch)};
		auto const plain{editor_track::drive_spot_of(track)};
		Global.bRollFix = true;
		auto const lifted{editor_track::drive_spot_of(track)};
		Global.bRollFix = rollfix;
		REQUIRE(plain.has_value());
		REQUIRE(lifted.has_value());
		CHECK(plain->tilt.x == doctest::Approx(-glm::degrees(std::atan(0.01))));
		CHECK(plain->tilt.y == doctest::Approx(4.0));
		CHECK(lifted->location.y - plain->location.y == doctest::Approx(0.75 * std::sin(glm::radians(4.0))));
	}
	SUBCASE("no switch, or one which isn't whole") {
		CHECK_FALSE(editor_track::drive_spot_of(scenery.track({main, diverging})).has_value());
		CHECK_FALSE(editor_track::drive_spot_of(scenery.track({main}, tt_Switch)).has_value());
		main.points[end] = main.points[start];
		CHECK_FALSE(editor_track::drive_spot_of(scenery.track({main, diverging}, tt_Switch)).has_value());
	}
}

TEST_CASE("track shape: the axis of the main track and a switch slid along it") {
	test::scenery_scope scenery{false};
	std::vector const paths{line({1.0, 0.0, 2.0}, {1.0, 0.27, 29.0}), line({1.0, 0.0, 2.0}, {-1.0, 0.0, 29.0})};
	auto const &track{scenery.track(paths, tt_Switch)};
	auto const axis{editor_track::main_axis(track)};
	REQUIRE(axis.has_value());
	CHECK(axis->length == doctest::Approx(27.0));
	CHECK(axis->along({7.0, 50.0, 12.0}) == doctest::Approx(10.0));
	CHECK(axis->lateral({7.0, 50.0, 12.0}) == doctest::Approx(6.0));
	CHECK(axis->lateral({-5.0, 0.0, 12.0}) == doctest::Approx(6.0));

	auto const moved{editor_track::slid(track, 10.0)};
	REQUIRE(moved.size() == 2);
	checkPoint(moved[0].points[start], {1.0, 0.1, 12.0});
	checkPoint(moved[1].points[end], {-1.0, 0.1, 39.0});

	auto const &empty{scenery.track({}, tt_Switch)};
	CHECK_FALSE(editor_track::main_axis(empty).has_value());
	CHECK(editor_track::slid(empty, 10.0).empty());
	auto const &point{scenery.track({line({1.0, 0.0, 2.0}, {1.0, 5.0, 2.0})}, tt_Switch)};
	CHECK_FALSE(editor_track::main_axis(point).has_value());
	CHECK(editor_track::slid(point, 10.0).empty());
}

TEST_CASE("track shape: the radius of a diverging track") {
	auto path{arc(300.0, 0.1)};
	CHECK(editor_track::branch_radius(path) == doctest::Approx(300.0));
	path.radius = -190.f;
	CHECK(editor_track::branch_radius(path) == doctest::Approx(190.0));
	path.radius = 0.f; // told by the turn over the length
	CHECK(editor_track::branch_radius(path) == doctest::Approx(300.0).epsilon(1e-4));
	CHECK(editor_track::branch_radius(line({}, {0.0, 0.0, 30.0})) == 0.0);
	CHECK(editor_track::branch_radius(line({}, {})) == 0.0);
}

TEST_CASE("track shape: the straight between reverse curves and the speed over a diverging track") {
	CHECK(editor_track::reverse_insert(40.0) == doctest::Approx(6.0));
	CHECK(editor_track::reverse_insert(60.0) == doctest::Approx(6.0));
	CHECK(editor_track::reverse_insert(80.0) == doctest::Approx(12.0));
	CHECK(editor_track::reverse_insert(100.0) == doctest::Approx(15.0));
	CHECK(editor_track::reverse_insert(120.0) == doctest::Approx(30.0));
	CHECK(editor_track::diverging_speed(190.0) == 40.0);
	CHECK(editor_track::diverging_speed(300.0) == 50.0);
	CHECK(editor_track::diverging_speed(500.0) == 60.0);
	CHECK(editor_track::diverging_speed(760.0) == 80.0);
	CHECK(editor_track::diverging_speed(1200.0) == 100.0);
	CHECK(editor_track::diverging_speed(2500.0) == 130.0);
}

TEST_CASE("track shape: how far a switch slides for its diverging track to meet an end") {
	double constexpr kink{0.001};
	auto const from{endAt({0.0, 0.0}, ahead)};
	SUBCASE("the ends run alike: the slide only takes the offset away") {
		auto const shift{editor_track::branch_shift(from, {1.0, 0.0}, 190.0, endAt({3.0, 5.0}, ahead), kink)};
		REQUIRE(shift.has_value());
		CHECK(*shift == doctest::Approx(3.0));
		CHECK_FALSE(editor_track::branch_shift(from, ahead, 190.0, endAt({3.0, 5.0}, ahead), kink).has_value());
	}
	auto const into{geometry::turned(ahead, 0.1)};
	SUBCASE("a turn: the arc of the radius ends on the line of the end") {
		// made of a slide by 12 m, the arc and 25 m of the straight it ends on
		auto const to{endAt(ahead * 12.0 + arcEnd(190.0, 0.1) + into * 25.0, into)};
		auto const shift{editor_track::branch_shift(from, ahead, 190.0, to, kink)};
		REQUIRE(shift.has_value());
		CHECK(*shift == doctest::Approx(12.0));
		CHECK_FALSE(editor_track::branch_shift(from, ahead, 0.5, to, kink).has_value());
	}
	SUBCASE("a slide along the end itself: what is left goes before the arc") {
		auto const to{endAt(into * 12.0 + ahead * 8.0 + arcEnd(190.0, 0.1), into)};
		auto const shift{editor_track::branch_shift(from, into, 190.0, to, kink)};
		REQUIRE(shift.has_value());
		CHECK(*shift == doctest::Approx(12.0));
		auto const behind{endAt(into * 12.0 - ahead * 8.0 + arcEnd(190.0, 0.1), into)};
		CHECK_FALSE(editor_track::branch_shift(from, into, 190.0, behind, kink).has_value());
	}
	SUBCASE("ends facing each other or without a direction") {
		CHECK_FALSE(editor_track::branch_shift(from, ahead, 190.0, endAt({0.0, 50.0}, -ahead), kink).has_value());
		CHECK_FALSE(editor_track::branch_shift(from, {0.0, 0.0}, 190.0, endAt({0.0, 50.0}, ahead), kink).has_value());
		CHECK_FALSE(editor_track::branch_shift(from, ahead, 190.0, endAt({0.0, 50.0}, {0.0, 0.0}), kink).has_value());
	}
}

TEST_CASE("track shape: a link straight on") {
	double constexpr kink{0.001};
	auto const from{endAt({0.0, 0.0}, ahead)};
	SUBCASE("one straight up to the end") {
		auto const link{editor_track::link_branch(from, 190.0, endAt({0.0, 40.0}, ahead), kink, 6.0, false)};
		REQUIRE(link.valid);
		REQUIRE(link.pieces.size() == 1);
		CHECK(link.after == doctest::Approx(40.0));
		CHECK(link.trim == 0.0);
		CHECK_FALSE(link.reverse);
		checkPlan(link.landing, {0.0, 40.0});
	}
	SUBCASE("the other track is stretched instead") {
		auto const link{editor_track::link_branch(from, 190.0, endAt({0.0, 40.0}, ahead), kink, 6.0, true)};
		REQUIRE(link.valid);
		CHECK(link.pieces.empty());
		CHECK(link.trim == doctest::Approx(-40.0));
		checkPlan(link.landing, {0.0, 0.0});
	}
	SUBCASE("the other track reaches too far: it is trimmed") {
		auto const link{editor_track::link_branch(from, 190.0, endAt({0.0, -5.0}, ahead), kink, 6.0, false)};
		REQUIRE(link.valid);
		CHECK(link.pieces.empty());
		CHECK(link.trim == doctest::Approx(5.0));
	}
}

TEST_CASE("track shape: a link with one arc") {
	auto const into{geometry::turned(ahead, 0.1)};
	auto from{endAt({0.0, 0.0}, ahead)};
	auto to{endAt(ahead * 12.0 + arcEnd(190.0, 0.1) + into * 25.0, into)};
	from.roll = 2.0;
	to.roll = -4.0;
	auto const link{editor_track::link_branch(from, 190.0, to, 0.001, 6.0, false)};
	REQUIRE(link.valid);
	REQUIRE(link.pieces.size() == 3);
	CHECK(link.radius == doctest::Approx(190.0));
	CHECK(link.before == doctest::Approx(12.0));
	CHECK(link.after == doctest::Approx(25.0));
	CHECK_FALSE(link.reverse);
	CHECK(link.pieces[1].radius == doctest::Approx(190.0));
	checkSmooth(link.pieces);
	checkPlan(link.landing, geometry::plan_of(to.position));
	for (auto const &piece : link.pieces)
		CHECK(std::abs(piece.points[end].y) < 1e-6);
	CHECK(link.pieces.front().rolls[0] == doctest::Approx(2.0));
	CHECK(link.pieces.back().rolls[1] == doctest::Approx(-4.0));
	CHECK(link.pieces[0].rolls[1] == link.pieces[1].rolls[0]);

	// stretched, the other track takes the straight after the arc over
	auto const stretched{editor_track::link_branch(from, 190.0, to, 0.001, 6.0, true)};
	REQUIRE(stretched.valid);
	CHECK(stretched.pieces.size() == 2);
	CHECK(stretched.trim == doctest::Approx(-25.0));
	checkPlan(stretched.landing, ahead * 12.0 + arcEnd(190.0, 0.1));
}

TEST_CASE("track shape: a link to a parallel track with two arcs") {
	auto const from{endAt({0.0, 0.0}, ahead)};
	SUBCASE("gentle ones follow each other at once") {
		// two alike: 2 R sin a = 60 and 2 R (1 - cos a) = 3, so tan(a / 2) = 0.05
		auto const link{editor_track::link_branch(from, 190.0, endAt({-3.0, 60.0}, ahead), 0.001, 10.0, false)};
		REQUIRE(link.valid);
		CHECK(link.reverse);
		CHECK(link.insert == 0.0);
		CHECK(link.radius == doctest::Approx(300.75).epsilon(1e-4));
		REQUIRE(link.pieces.size() == 2);
		checkSmooth(link.pieces);
		checkPlan(link.landing, {-3.0, 60.0});
	}
	SUBCASE("tight ones have a straight between them") {
		auto const link{editor_track::link_branch(from, 190.0, endAt({-3.0, 20.0}, ahead), 0.001, 10.0, false)};
		REQUIRE(link.valid);
		CHECK(link.reverse);
		CHECK(link.insert == doctest::Approx(10.0));
		CHECK(link.radius < 34.0); // tighter than the 34.08 m without the straight
		REQUIRE(link.pieces.size() == 3);
		CHECK(geometry::chord_length(link.pieces[1]) == doctest::Approx(10.0));
		checkSmooth(link.pieces);
		checkPlan(link.landing, {-3.0, 20.0});
	}
}

TEST_CASE("track shape: ends no link joins") {
	auto const from{endAt({0.0, 0.0}, ahead)};
	CHECK_FALSE(editor_track::link_branch(from, 190.0, endAt({0.0, 50.0}, -ahead), 0.001, 6.0, false).valid);
	CHECK_FALSE(editor_track::link_branch(from, 0.5, endAt({0.0, 50.0}, ahead), 0.001, 6.0, false).valid);
	CHECK_FALSE(editor_track::link_branch(from, 190.0, endAt({0.0, 50.0}, {0.0, 0.0}), 0.001, 6.0, false).valid);
	CHECK_FALSE(editor_track::link_branch(endAt({0.0, 0.0}, {0.0, 0.0}), 190.0, endAt({0.0, 50.0}, ahead), 0.001, 6.0, false).valid);
}

TEST_CASE("track shape: the layouts of a new track") {
	using enum editor_track::layout;
	auto const lay = [](editor_track::layout const Kind, glm::dvec2 const &Target, double const Radius) {
		return editor_track::layout_pieces(Kind, {0.0, 0.0, 0.0}, ahead, 0.01, {Target.x, 0.0, Target.y}, Radius);
	};
	SUBCASE("a straight keeps its direction, whatever the side of the target") {
		auto const pieces{lay(straight, {-3.0, 50.0}, 100.0)};
		REQUIRE(pieces.size() == 1);
		checkPoint(pieces[0].points[end], {0.0, 0.5, 50.0});
	}
	SUBCASE("a target too near or behind") {
		CHECK(lay(straight, {0.0, 0.4}, 100.0).empty());
		CHECK(lay(editor_track::layout::arc, {-3.0, -50.0}, 100.0).empty());
	}
	SUBCASE("an arc through the target") {
		auto const pieces{lay(editor_track::layout::arc, {-10.0, 80.0}, 100.0)};
		REQUIRE(pieces.size() == 1);
		checkPlan(pieces[0].points[end], {-10.0, 80.0});
		CHECK(pieces[0].radius == doctest::Approx(325.0)); // chord^2 / (2 offset)
	}
	SUBCASE("nearly ahead: a straight, whatever was asked for") {
		for (auto const kind : {arc_straight, straight_arc, editor_track::layout::arc}) {
			auto const pieces{lay(kind, {-0.1, 50.0}, 100.0)};
			REQUIRE(pieces.size() == 1);
			CHECK_FALSE(geometry::has_controls(pieces[0]));
		}
	}
	SUBCASE("an arc and a straight") {
		for (auto const side : {-1.0, 1.0}) {
			CAPTURE(side);
			auto const pieces{lay(arc_straight, {side * 10.0, 80.0}, 100.0)};
			REQUIRE(pieces.size() == 2);
			CHECK(pieces[0].radius == doctest::Approx(100.0));
			CHECK_FALSE(geometry::has_controls(pieces[1]));
			checkSmooth(pieces);
			checkPlan(pieces[1].points[end], {side * 10.0, 80.0});
		}
	}
	SUBCASE("a straight and an arc") {
		auto const pieces{lay(straight_arc, {-10.0, 80.0}, 100.0)};
		REQUIRE(pieces.size() == 2);
		CHECK(geometry::chord_length(pieces[0]) == doctest::Approx(80.0 - std::sqrt(1900.0)));
		CHECK(pieces[1].radius == doctest::Approx(100.0));
		checkSmooth(pieces);
		checkPlan(pieces[1].points[end], {-10.0, 80.0});
	}
	SUBCASE("a radius which leaves no room for the straight: one arc") {
		for (auto const kind : {arc_straight, straight_arc}) {
			auto const pieces{lay(kind, {-10.0, 80.0}, 400.0)};
			REQUIRE(pieces.size() == 1);
			CHECK(pieces[0].radius == doctest::Approx(325.0));
		}
		auto const close{lay(straight_arc, {-10.0, 20.0}, 24.9)};
		REQUIRE(close.size() == 1);
		CHECK(close[0].radius == doctest::Approx(25.0));
	}
	SUBCASE("a target further aside than the arc reaches: one arc") {
		auto const pieces{lay(straight_arc, {-30.0, 40.0}, 10.0)};
		REQUIRE_FALSE(pieces.empty());
		CHECK(pieces[0].radius == doctest::Approx(2500.0 / 60.0));
		checkPlan(pieces.back().points[end], {-30.0, 40.0});
	}
}

TEST_CASE("track shape: the bend a track ends with, as it goes on beyond the joint") {
	test::scenery_scope scenery{false};
	auto path{arc(300.0, 0.2)};
	path.rolls = {3.f, 5.f};
	auto const &track{scenery.track({path})};
	auto const atend{editor_track::bend_at(track, path.points[end])};
	REQUIRE(atend.has_value());
	CHECK(atend->curvature == doctest::Approx(1.0 / 300.0).epsilon(1e-3));
	CHECK(atend->roll == doctest::Approx(5.0));
	CHECK(glm::distance(atend->direction, geometry::turned(ahead, 0.2)) < 1e-6);
	auto const atstart{editor_track::bend_at(track, path.points[start])};
	REQUIRE(atstart.has_value());
	CHECK(atstart->curvature == doctest::Approx(-1.0 / 300.0).epsilon(1e-3));
	CHECK(atstart->roll == doctest::Approx(-3.0));
	CHECK(glm::distance(atstart->direction, -ahead) < 1e-6);
	CHECK_FALSE(editor_track::bend_at(track, {50.0, 0.0, 50.0}).has_value());

	auto const &straighttrack{scenery.track({line({0.0, 0.0, 0.0}, {0.0, 0.0, 30.0})})};
	auto const straightbend{editor_track::bend_at(straighttrack, {0.0, 0.0, 30.0})};
	REQUIRE(straightbend.has_value());
	CHECK(straightbend->curvature == 0.0);
	CHECK(glm::distance(straightbend->direction, ahead) < 1e-9);
	CHECK_FALSE(editor_track::bend_at(scenery.track({line({}, {})}), {}).has_value());
}

TEST_CASE("track shape: a transition eases out of the curve of the neighbour") {
	test::scenery_scope scenery{false};
	auto path{arc(300.0, 0.2)};
	path.rolls = {5.f, 5.f};
	auto const joint{path.points[end]};
	alignment::limits const limits;
	auto const out{editor_track::ease_out_of(scenery.track({path}), joint, 0.01, 80.0, limits)};
	CHECK(out.length >= 20.0);
	CHECK(out.pieces.size() == static_cast<std::size_t>(std::ceil(out.length / 10.0)));
	checkSmooth(out.pieces);
	checkPoint(out.pieces.front().points[start], joint);
	checkPoint(out.pieces.back().points[end], out.end);
	CHECK(out.end.y - joint.y == doctest::Approx(0.01 * out.length));
	CHECK(lengthOf(out.pieces) == doctest::Approx(out.length).epsilon(1e-3));
	CHECK(out.pieces.front().rolls[0] == doctest::Approx(5.0));
	CHECK(std::abs(out.pieces.back().rolls[1]) < 1e-5f);
	// the curvature falls evenly to none, so the direction turns by half of what the arc would
	CHECK(glm::distance(out.direction, geometry::turned(ahead, 0.2 + out.curvature * out.length * 0.5)) < 1e-6);

	// a switch without a cant is run slower, its transition is no longer
	auto const ofswitch{editor_track::ease_out_of(scenery.track({path}, tt_Switch), joint, 0.01, 80.0, limits)};
	CHECK(ofswitch.length >= 20.0);
	CHECK(ofswitch.length < out.length);

	// nothing to ease out of a straight, or without a track there
	auto const &straighttrack{scenery.track({line({0.0, 0.0, 0.0}, {0.0, 0.0, 30.0})})};
	CHECK(editor_track::ease_out_of(straighttrack, {0.0, 0.0, 30.0}, 0.0, 80.0, limits).pieces.empty());
	CHECK(editor_track::ease_out_of(straighttrack, {9.0, 0.0, 30.0}, 0.0, 80.0, limits).pieces.empty());
}

TEST_CASE("track shape: the transitions at both ends and what is between them") {
	editor_track::easing in;
	in.length = 20.0;
	in.end = {0.0, 0.0, 20.0};
	in.direction = ahead;
	in.pieces = {line({0.0, 0.0, 0.0}, {0.0, 0.0, 20.0}, 1.f, 2.f)};
	editor_track::easing out;
	out.length = 30.0;
	out.end = {0.0, 0.0, 70.0};
	out.direction = -ahead;
	out.pieces = {line({0.0, 0.0, 100.0}, {0.0, 0.0, 85.0}, 3.f, 4.f), line({0.0, 0.0, 85.0}, {0.0, 0.0, 70.0}, 5.f, 6.f)};
	editor_track::easing const none;

	auto const pieces{editor_track::eased_pieces(in, {line({0.0, 0.0, 20.0}, {0.0, 0.0, 70.0})}, out)};
	REQUIRE(pieces.size() == 4);
	checkSmooth(pieces);
	checkPoint(pieces.back().points[end], {0.0, 0.0, 100.0});
	CHECK(pieces[2].rolls[0] == -6.f);
	CHECK(pieces[2].rolls[1] == -5.f);
	CHECK(pieces[3].rolls[1] == -3.f);
	CHECK(editor_track::eased_length(in, 50.0, out) == doctest::Approx(100.0));
	CHECK(editor_track::eased_length(in, 50.0, none) == doctest::Approx(70.0));
	CHECK(editor_track::eased_length(none, 50.0, none) == doctest::Approx(50.0));

	glm::dvec3 const from{0.0, 0.0, 0.0};
	glm::dvec3 const to{0.0, 0.0, 100.0};
	CHECK(editor_track::eases_room(in, out, from, ahead, to, ahead));
	CHECK(editor_track::eases_room(none, none, from, ahead, to, ahead));
	CHECK_FALSE(editor_track::eases_room(none, none, from, -ahead, to, ahead));
	CHECK_FALSE(editor_track::eases_room(none, none, from, ahead, to, -ahead));
	// the transitions pass each other, or leave less than 5 m
	out.end.z = 15.0;
	CHECK_FALSE(editor_track::eases_room(in, out, from, ahead, to, ahead));
	out.end.z = 24.0;
	CHECK_FALSE(editor_track::eases_room(in, out, from, ahead, to, ahead));
}
