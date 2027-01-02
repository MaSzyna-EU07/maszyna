// the tracks of an aerial photo found and laid (editor/editorPhotoSearch, editorPhotoLine, editorPhotoLay): the line of a plan between
// turnouts, tracks with a turnout laid on a network of the model and taken over as one step, two tracks found on a photo drawn here
#include "stdafx.h"
#include "doctest.h"
#include "editor/editorPhotoLay.hpp"
#include "editor/editorPhotoLine.hpp"
#include "editor/editorPhotoSearch.hpp"
#include "editor/layout/layoutCommands.hpp"
#include "editor/layout/layoutTurnout.hpp"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <numbers>
#include <optional>
#include <utility>
#include <vector>

namespace
{

// the points of a line, 5 m apart, as the finder gives them
std::vector<photo_follow::point> axis_through(std::vector<glm::dvec2> const &Line)
{
	std::vector<photo_follow::point> result;
	auto along{0.0};
	for (std::size_t i = 0; i < Line.size(); ++i)
	{
		photo_follow::point point;
		point.position = Line[i];
		auto const before{Line[i == 0 ? 0 : i - 1]};
		auto const after{Line[std::min(i + 1, Line.size() - 1)]};
		point.direction = glm::normalize(after - before);
		along += glm::distance(before, Line[i]);
		point.along = along;
		result.push_back(point);
	}
	return result;
}

std::vector<glm::dvec2> straight_points(glm::dvec2 const &From, glm::dvec2 const &Way, double const Length)
{
	std::vector<glm::dvec2> result;
	for (int i = 0; i * 5.0 <= Length; ++i)
		result.push_back(From + Way * (i * 5.0));
	return result;
}

photo_plan::straight straight_of(glm::dvec2 const &Origin, glm::dvec2 const &Way, double const Length)
{
	photo_plan::straight result;
	result.origin = Origin;
	result.direction = Way;
	result.to = Length;
	return result;
}

// a main track of 600 m to the north and a turnout 190 1:9 on it at 200 m, its branch going on straight for 200 m
photo_lay::found with_turnout()
{
	photo_lay::found result;
	photo_auto::track main;
	main.axis = axis_through(straight_points({0.0, 0.0}, {0.0, 1.0}, 600.0));
	auto const type{*layout::turnout_type_of("Rz 60E1-190-1:9")};
	auto const angle{std::atan(1.0 / 9.0)};
	glm::dvec2 const centre{0.0, 200.0 + type.a};
	glm::dvec2 const way{std::sin(angle), std::cos(angle)};
	photo_auto::track branch;
	branch.axis = axis_through(straight_points(centre + way * 8.0, way, 200.0));
	branch.from = 0;
	result.tracks = {main, branch};
	photo_auto::turnout turnout;
	turnout.main = 0;
	turnout.branch = 1;
	turnout.shape = 0;
	turnout.start = 200.0;
	turnout.length = type.a + type.b;
	turnout.tip = {0.0, 200.0};
	turnout.end = centre + way * type.b;
	turnout.heading = way;
	result.turnouts = {turnout};
	return result;
}

// the same, the branch curving back with the radius to run on that far beside the main track
photo_lay::found curving_back(double const Radius, double const Beside)
{
	auto found{with_turnout()};
	auto &branch{found.tracks.back()};
	auto const &turnout{found.turnouts.front()};
	// straight on from the turnout till the curve brings it in line that far from the main track
	auto const angle{std::atan(1.0 / 9.0)};
	auto const bend{turnout.end + turnout.heading * ((Beside - Radius * (1.0 - std::cos(angle)) - turnout.end.x) / turnout.heading.x)};
	auto points{straight_points(branch.axis.front().position, turnout.heading, glm::distance(branch.axis.front().position, bend))};
	glm::dvec2 const centre{bend + glm::dvec2{-turnout.heading.y, turnout.heading.x} * Radius};
	for (int i = 1; i * 5.0 < Radius * angle; ++i)
		points.push_back(centre + glm::dvec2{std::cos(angle - i * 5.0 / Radius), -std::sin(angle - i * 5.0 / Radius)} * Radius);
	for (auto const &point : straight_points(centre + glm::dvec2{Radius, 0.0}, {0.0, 1.0}, 300.0))
		points.push_back(point);
	branch.axis = axis_through(points);
	return found;
}

// tracks running north at the offsets, as a photo of 6.25 cm a pixel shows them: ballast, sleepers 0.6 m apart, two rails
photo_follow::photo_source photo_of(std::vector<double> const &Offsets)
{
	auto const grey = [Offsets](double const X, double const Z) {
		for (auto const offset : Offsets)
		{
			auto const across{std::abs(X - offset)};
			if (across > 2.2)
				continue;
			if (std::abs(across - 0.75) < 0.05)
				return 60.0;
			if (across < 1.3 && std::fmod(Z + 1000.0, 0.6) < 0.25)
				return 170.0;
			return 120.0;
		}
		return 95.0 + 12.0 * std::sin(X * 0.31 + 0.4) * std::cos(Z * 0.23) + 6.0 * std::sin(X * 1.7 + Z * 1.3);
	};
	return [grey](glm::dvec2 const &Centre, double const Half) {
		photo_snap::raster photo;
		photo.step = 0.0625;
		photo.origin = glm::floor((Centre - glm::dvec2{Half}) / photo.step) * photo.step;
		photo.width = static_cast<int>(std::ceil(2.0 * Half / photo.step)) + 2;
		photo.height = photo.width;
		photo.values.resize(static_cast<std::size_t>(photo.width) * photo.height);
		for (int row = 0; row < photo.height; ++row)
			for (int column = 0; column < photo.width; ++column)
				photo.at(column, row) = static_cast<float>(grey(photo.origin.x + column * photo.step, photo.origin.y + row * photo.step));
		return photo;
	};
}

// how far the point is from the line laid nearest to it, m; at most 1000
double off_lines(layout::network const &Network, glm::dvec2 const &Point)
{
	auto off{1000.0};
	for (auto const &[id, line] : Network.lines())
		off = std::min(off, glm::distance(line.solved.position(line.solved.nearest(Point)), Point));
	return off;
}

} // namespace

TEST_CASE("a plan of two straights and a curve is a line with one vertex")
{
	photo_plan::plan plan;
	glm::dvec2 const north{0.0, 1.0};
	glm::dvec2 const turned{std::sin(0.2), std::cos(0.2)};
	plan.straights = {straight_of({0.0, 0.0}, north, 200.0), straight_of(glm::dvec2{0.0, 300.0} + turned * 100.0, turned, 200.0)};
	photo_plan::curve curve;
	curve.radius = 602.0;
	curve.transition = 41.0;
	plan.curves = {curve};
	plan.start = {0.0, 0.0};
	plan.end = glm::dvec2{0.0, 300.0} + turned * 300.0;
	auto const draft{photo_line::draft_of(plan, std::nullopt, std::nullopt, {})};
	REQUIRE(draft.vertices.size() == 1);
	CHECK(glm::distance(draft.vertices.front().point, glm::dvec2{0.0, 300.0}) < 1e-6);
	CHECK(draft.vertices.front().radius == doctest::Approx(602.0));
	auto const round{photo_line::rounded(draft)};
	CHECK(round.front().radius == doctest::Approx(600.0));
	CHECK(round.front().transition_in == doctest::Approx(40.0));
}

TEST_CASE("no curve of a line reaches into a turnout on it")
{
	photo_plan::plan plan;
	glm::dvec2 const north{0.0, 1.0};
	glm::dvec2 const turned{std::sin(0.02), std::cos(0.02)};
	plan.straights = {straight_of({0.0, 0.0}, north, 200.0), straight_of(glm::dvec2{0.0, 230.0} + turned * 30.0, turned, 200.0)};
	photo_plan::curve curve;
	curve.radius = 3000.0;
	plan.curves = {curve};
	plan.end = glm::dvec2{0.0, 230.0} + turned * 230.0;
	auto const free{photo_line::draft_of(plan, std::nullopt, std::nullopt, {})};
	auto const beside{photo_line::draft_of(plan, std::nullopt, std::nullopt, {{{0.0, 180.0}, {0.0, 207.0}}})};
	REQUIRE(free.vertices.size() == 1);
	REQUIRE(beside.vertices.size() == 1);
	CHECK(free.vertices.front().radius * std::tan(0.01) > 23.0);
	CHECK(beside.vertices.front().radius * std::tan(0.01) <= 23.0 + 1e-6);
}

TEST_CASE("every shape laid is a type of the catalogue")
{
	CHECK(photo_lay::shapes().size() == 11);
	for (auto const *name : {"Rz 60E1-300-1:9", "Rz 60E1-190-1:9", "Rz 60E1-500-1:12", "Rz 60E1-760-1:14", "Rz 60E1-1200-1:18,5", "Rz 49E1-190-1:7,5"})
		CHECK(layout::turnout_type_of(name).has_value());
}

TEST_CASE("a track with a turnout is laid where it was found, on the plane given")
{
	auto const height = [](glm::dvec2 const &Point) { return 150.0 + 0.001 * Point.y; };
	auto const made{photo_lay::lay({}, with_turnout(), height)};
	CHECK_FALSE(made.told.stopped);
	CHECK(made.told.laid == 2);
	CHECK(made.told.turnouts_laid == 1);
	CHECK(made.told.left.empty());
	REQUIRE(made.network.turnouts().size() == 1);
	auto const &turnout{made.network.turnouts().begin()->second};
	CHECK(turnout.type == "Rz 60E1-190-1:9");
	auto const &start{made.network.find(turnout.start)->position};
	CHECK(std::hypot(start.x, start.z - 200.0) < 0.5);
	CHECK(start.y == doctest::Approx(150.2).epsilon(0.0005));
	// the branch goes on from the end of the turnout: the node there holds both
	CHECK(made.network.find(turnout.diverging_end)->ends.size() == 2);
}

TEST_CASE("laying is stopped when asked to, nothing laid")
{
	auto const made{photo_lay::lay({}, with_turnout(), {}, [](double) { return false; })};
	CHECK(made.told.stopped);
	CHECK(made.network.lines().empty());
}

TEST_CASE("a track of no points is none, its turnouts with it")
{
	auto found{with_turnout()};
	found.tracks[1].axis.clear();
	auto const made{photo_lay::lay({}, found)};
	CHECK(made.told.laid == 1);
	CHECK(made.network.turnouts().empty());
}

TEST_CASE("a network worked out beside is taken over as one step")
{
	layout::model model;
	layout::create_line line;
	line.start = {100.0, 0.0, 0.0};
	line.end = {100.0, 0.0, 300.0};
	REQUIRE(model.execute(line).done);
	auto const before{model.state().lines().size()};
	auto const made{photo_lay::lay(model.state(), with_turnout())};
	REQUIRE(model.adopt("tracks of the photo", made.network));
	CHECK(model.undoable() == 2);
	CHECK(model.state().lines().size() > before + 2);
	CHECK(model.state().handed() == made.network.handed());
	CHECK(model.undo());
	CHECK(model.state().lines().size() == before);
	CHECK(model.state().turnouts().empty());
	CHECK(model.redo());
	CHECK(model.state().turnouts().size() == 1);
	// the same network again is no step
	CHECK_FALSE(model.adopt("tracks of the photo", made.network));
	CHECK(model.undoable() == 2);
}

TEST_CASE("two tracks of a photo are found, and nothing beside them")
{
	photo_search::area const area{{-60.0, 0.0}, {60.0, 260.0}};
	photo_search::settings settings;
	settings.threads = 2;
	auto last{0.0};
	auto const found{photo_search::find(photo_of({-10.0, -5.5}), area, settings, [&last](double const Done) {
		CHECK(Done >= last);
		last = Done;
		return true;
	})};
	CHECK(last == doctest::Approx(1.0));
	REQUIRE(found.tracks.size() == 2);
	CHECK(found.turnouts.empty());
	for (auto const &track : found.tracks)
	{
		CHECK(track.length() > 200.0);
		CHECK(std::ranges::all_of(track.axis, [](photo_follow::point const &Point) { return std::min(std::abs(Point.position.x + 10.0), std::abs(Point.position.x + 5.5)) < 0.1; }));
	}
	CHECK(photo_search::find(photo_of({0.0}), area, settings, [](double) { return false; }).tracks.empty());
}

TEST_CASE("a search stopped ends at once, not at the end of its pass")
{
	photo_search::area const area{{-60.0, 0.0}, {60.0, 260.0}};
	std::atomic<int> asked{0};
	auto const counted = [&asked, photo = photo_of({-10.0, -5.5})](glm::dvec2 const &Centre, double const Half) {
		++asked;
		return photo(Centre, Half);
	};
	photo_search::settings settings;
	settings.threads = 2;
	// in the first pass, which asks for the photo hundreds of times
	settings.stopped = [&asked] { return asked >= 20; };
	CHECK(photo_search::find(counted, area, settings).tracks.empty());
	CHECK(asked < 30);
}

TEST_CASE("a turnout goes onto the tracks laid with it, not onto a line which was there")
{
	layout::model model;
	layout::create_line beside;
	beside.start = {0.6, 0.0, 0.0};
	beside.end = {0.6, 0.0, 600.0};
	REQUIRE(model.execute(beside).done);
	auto const before{model.state()};
	auto found{with_turnout()};
	// seen half a metre aside, nearer to the line there than to its own track
	found.turnouts.front().tip.x = 0.5;
	auto const laid{photo_lay::lay(before, found)};
	CHECK(laid.told.laid == 2);
	for (auto const &[id, line] : before.lines())
	{
		REQUIRE(laid.network.find(id) != nullptr);
		CHECK(*laid.network.find(id) == line);
	}
}

TEST_CASE("a turnout laid is joined to its track, however soon that curves back beside the main one")
{
	for (auto const radius : {190.0, 250.0, 300.0})
		for (auto const beside : {4.0, 4.5, 4.75, 6.0})
		{
			CAPTURE(radius);
			CAPTURE(beside);
			auto const found{curving_back(radius, beside)};
			auto const made{photo_lay::lay({}, found)};
			REQUIRE(made.network.turnouts().size() == 1);
			CHECK(made.network.find(made.network.turnouts().begin()->second.diverging_end)->ends.size() == 2);
			// and it lies where the track was found
			auto worst{0.0};
			for (auto const &point : found.tracks.back().axis)
				worst = std::max(worst, off_lines(made.network, point.position));
			CHECK(worst < 1.0);
		}
}

TEST_CASE("a slip which can't be laid is told with its place and why")
{
	auto found{with_turnout()};
	photo_auto::slip slip;
	slip.main = 0;
	slip.middle = {40.0, 400.0}; // no track runs there
	slip.pattern = {9.0, 190.0, 17.0};
	SUBCASE("the track crossing there found") { slip.before = 1; }
	SUBCASE("none found") { /* as the slip is made: no track before it, nor after */ }
	found.slips = {slip};
	auto const told{photo_lay::lay({}, found).told};
	CHECK(told.slips == 1);
	CHECK(told.slips_laid == 0);
	CHECK(told.turnouts_laid == 1);
	REQUIRE(told.left.size() == 1);
	CHECK(told.left.front().place == slip.middle);
	CHECK_FALSE(told.left.front().why.empty());
}

TEST_CASE("a crossover joins two tracks which are parallel but for some seconds of arc")
{
	auto const type{*layout::turnout_type_of("Rz 60E1-190-1:9")};
	auto const angle{std::atan(1.0 / 9.0)};
	glm::dvec2 const way{std::sin(angle), std::cos(angle)};
	for (auto const turned : {0.0, 2e-5, -7e-5})
		for (auto const beside : {4.0, 4.5, 6.5})
		{
			CAPTURE(turned);
			CAPTURE(beside);
			photo_lay::found found;
			found.tracks.resize(3);
			found.tracks[0].axis = axis_through(straight_points({0.0, 0.0}, {0.0, 1.0}, 1000.0));
			found.tracks[1].axis = axis_through(straight_points({beside, 50.0}, {std::sin(turned), std::cos(turned)}, 900.0));
			glm::dvec2 const first{0.0, 400.0 + type.a};
			glm::dvec2 const last{beside + turned * 400.0, first.y + beside / std::tan(angle)};
			found.tracks[2].axis = axis_through(straight_points(first + way * 8.0, way, glm::distance(first, last) - 16.0));
			found.tracks[2].from = 0;
			found.tracks[2].into = 1;
			photo_auto::turnout turnout;
			turnout.main = 0;
			turnout.branch = 2;
			turnout.shape = 0;
			turnout.start = 400.0;
			turnout.length = type.a + type.b;
			turnout.tip = {0.0, 400.0};
			turnout.end = first + way * type.b;
			turnout.heading = way;
			found.turnouts.push_back(turnout);
			turnout.main = 1;
			turnout.branch_start = false;
			turnout.start = last.y + type.a - 50.0;
			turnout.direction = -1;
			turnout.tip = {last.x, last.y + type.a};
			turnout.end = last - way * type.b;
			turnout.heading = -way;
			found.turnouts.push_back(turnout);
			auto const made{photo_lay::lay({}, found)};
			REQUIRE(made.network.turnouts().size() == 2);
			for (auto const &[id, one] : made.network.turnouts())
				CHECK(made.network.find(one.diverging_end)->ends.size() == 2);
		}
}

TEST_CASE("laying is stopped while the turnouts are joined to their tracks too")
{
	// every track of the first of three rounds laid: what's asked then comes from the joining
	auto const made{photo_lay::lay({}, curving_back(190.0, 4.0), {}, [](double const Done) { return Done < 0.333; })};
	CHECK(made.told.stopped);
	CHECK(made.network.lines().empty());
}

TEST_CASE("the tracks and the slips beyond a slip go with the part of the crossing track they lie on")
{
	photo_auto::finder finder{[](glm::dvec2 const &, double) { return photo_snap::raster{}; }, 1.5};
	auto const add = [&finder](glm::dvec2 const &From, glm::dvec2 const &Way, double const Length, int const Off) {
		photo_auto::track track;
		track.axis = axis_through(straight_points(From, glm::normalize(Way), Length));
		track.from = Off;
		finder.add(track);
	};
	add({-450.0, 0.0}, {1.0, 0.0}, 900.0, -1); // the main track
	add({0.0, -300.0}, {0.0, 1.0}, 600.0, -1); // the one crossing it, one track on both sides
	add({2.5, 230.0}, {1.0, 9.0}, 60.0, 1);    // branches of that beyond the slip and before it
	add({2.5, -170.0}, {1.0, 9.0}, 60.0, 1);
	add({-200.0, 150.0}, {1.0, 0.0}, 400.0, -1); // and one crossing it further on
	photo_auto::slip slip;
	slip.main = 0;
	slip.way = {1.0, 0.0};
	slip.across = {0.0, 1.0};
	auto further{slip};
	further.main = 1;
	further.middle = {0.0, 150.0};
	further.way = {0.0, 1.0};
	further.across = {1.0, 0.0};
	auto const slips{finder.cut_at({slip, further})};
	REQUIRE(slips.size() == 2);
	auto const &tracks{finder.tracks()};
	REQUIRE(slips[0].before >= 0);
	REQUIRE(slips[0].after >= 0);
	REQUIRE(slips[0].before != slips[0].after);
	CHECK(tracks[slips[0].before].axis.back().position.y < 0.0);
	CHECK(tracks[slips[0].after].axis.back().position.y > 0.0);
	CHECK(tracks[2].from == slips[0].after);
	CHECK(tracks[3].from == slips[0].before);
	CHECK(slips[1].main == slips[0].after);
}

TEST_CASE("the straight track goes on through a turnout which begins before the first point of the one turning off")
{
	// a turnout 190 1:9 from y = 0 on: the track turning off at it is told from 0.4 m on, the straight one from beyond the frog
	auto const turned_off = [](double const Along) {
		constexpr double kRadius{190.0};
		constexpr double kCurve{21.0};
		return Along < kCurve ? Along * Along / (2.0 * kRadius) : kCurve * (Along - 0.5 * kCurve) / kRadius;
	};
	std::vector<glm::dvec2> turning;
	for (auto i = 0; i < 50; ++i)
		turning.emplace_back(turned_off(0.4 + 3.0 * i), 0.4 + 3.0 * i);
	std::vector<glm::dvec2> straight;
	for (auto i = 0; i < 60; ++i)
		straight.emplace_back(0.0, 15.0 + 3.0 * i);
	bool backwards{false};
	SUBCASE("told from the turnout on")
	{
		// as it lies above
	}
	SUBCASE("told towards it") { backwards = true; }
	photo_auto::track main;
	photo_auto::track branch;
	if (backwards)
		std::ranges::reverse(turning);
	main.axis = axis_through(turning);
	branch.axis = axis_through(straight);
	branch.from = 0;
	photo_auto::finder finder{[](glm::dvec2 const &, double) { return photo_snap::raster{}; }, 1.5};
	finder.add(main);
	finder.add(branch);
	auto const shapes{photo_lay::shapes()};
	auto const told{finder.turnouts(shapes, 1)};
	REQUIRE(told.size() == 1);
	// it does begin before the first point
	REQUIRE((backwards ? main.length() - told.front().start : told.front().start) < 0.0);
	REQUIRE(finder.straighten(shapes, 1) == 1);
	auto const &through{finder.tracks()[0]};
	auto const &aside{finder.tracks()[1]};
	CHECK(through.axis.front().position.y == doctest::Approx(0.4));
	CHECK(through.axis.back().position.y == doctest::Approx(192.0));
	CHECK(std::ranges::all_of(through.axis, [](photo_follow::point const &Point) { return std::abs(Point.position.x) < 0.01; }));
	CHECK(aside.from == 0);
	CHECK(aside.axis.back().position.x > 10.0);
}

TEST_CASE("a curve going on beyond the line has the same cant at its start and at its end")
{
	layout::vertex curve;
	curve.radius = 400.0;
	curve.transition_in = 40.0;
	std::vector at_end{curve};
	std::swap(curve.transition_in, curve.transition_out);
	std::vector at_start{curve};
	photo_line::cant(at_end, {1}, 80.0);
	photo_line::cant(at_start, {1}, 80.0);
	CHECK(at_end.front().cant > 0.0);
	CHECK(at_start.front().cant == at_end.front().cant);
}

TEST_CASE("a straight held under a turnout stays held in the longer one it goes into")
{
	// the rails of the turnout bend the axis seen before it and after it
	std::vector<glm::dvec2> points;
	for (int i = 0; i <= 200; ++i)
	{
		auto const along{i * 2.0};
		auto const disturbed{(along > 150.0 && along < 170.0) || (along > 200.0 && along < 220.0)};
		points.emplace_back(disturbed ? 0.4 * std::sin((along - 150.0) * std::numbers::pi / 10.0) : 0.0, along);
	}
	photo_plan::settings settings;
	settings.turnouts = {{171.0, 199.0}};
	auto const plan{photo_plan::plan_of(axis_through(points), settings)};
	auto const held{std::ranges::find_if(plan.straights, &photo_plan::straight::held)};
	REQUIRE(held != plan.straights.end());
	CHECK(held->length() > 300.0);
	CHECK(held->held_from == doctest::Approx(171.0).epsilon(0.02));
	CHECK(held->held_to == doctest::Approx(199.0).epsilon(0.02));
}
