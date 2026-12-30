#include "stdafx.h"
#include "doctest.h"
#include "logcapture.h"

#include "rendering/geometrybank.h"
#include "utilities/Globals.h"
#include "world/Segment.h"
#include "world/Track.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <memory>
#include <numbers>
#include <optional>
#include <string>
#include <utility>
#include <vector>

// TSegment (world/Segment.cpp), the path of a track as it works today: its length and its division, the place and the way along it, its
// cant, a path made of several, and the profiles lofted along it. the numbers are worked out from straights and from a quarter of a
// circle, on the plane

namespace {

using std::numbers::pi;

// whether the track is raised by its cant, put back at the end
struct rollfix_guard {
	explicit rollfix_guard(bool const Fix) { Global.bRollFix = Fix; }
	~rollfix_guard() { Global.bRollFix = before; }
	rollfix_guard(rollfix_guard const &) = delete;
	rollfix_guard &operator=(rollfix_guard const &) = delete;
	bool before{Global.bRollFix};
};

void check_point(glm::dvec3 const &Point, glm::dvec3 const &Expected, double const Tolerance = 1e-4) {
	CAPTURE(Point.x);
	CAPTURE(Point.y);
	CAPTURE(Point.z);
	CAPTURE(Expected.x);
	CAPTURE(Expected.y);
	CAPTURE(Expected.z);
	CHECK(glm::length(Point - Expected) < Tolerance);
}

// a path of 100 m along z, in four parts of 25 m
struct straight {
	straight() { segment.Init({0.0, 0.0, 0.0}, {0.0, 0.0, 100.0}, 30.0); }
	TTrack track{scene::node_data{}};
	TSegment segment{&track};
};

double constexpr radius{100.0};

// a quarter of a circle of 100 m, from the zero along z and to the side of x, in 16 parts
void make_quarter(TSegment &Segment) {
	auto const control{4.0 / 3.0 * std::tan(pi / 8.0) * radius};
	Segment.Init({0.0, 0.0, 0.0}, {0.0, 0.0, control}, {radius - control, 0.0, radius}, {radius, 0.0, radius}, 10.0);
}

struct quarter {
	quarter() { make_quarter(segment); }
	TTrack track{scene::node_data{}};
	TSegment segment{&track};
};

// a point of a profile: how far to the side, how high, its texture across; facing up
gfx::basic_vertex profile_point(float const Side, float const Height, float const Texture) { return {glm::vec3{Side, Height, 0.f}, glm::vec3{0.f, 1.f, 0.f}, glm::vec2{Texture, 0.f}}; }

} // namespace

TEST_CASE("segment: a straight is divided into parts no longer than the step") {
	straight const path;
	CHECK(path.segment.GetLength() == doctest::Approx(100.0));
	CHECK(path.segment.ComputeLength() == doctest::Approx(100.0));
	CHECK(path.segment.RaSegCount() == 4);
	CHECK(path.segment.PieceCount() == 0);
	check_point(path.segment.FastGetPoint_0(), {0.0, 0.0, 0.0});
	check_point(path.segment.FastGetPoint_1(), {0.0, 0.0, 100.0});
	check_point(path.segment.FastGetPoint(0.25), {0.0, 0.0, 25.0});

	TTrack track{scene::node_data{}};
	TSegment one{&track};
	// a path never made is one part
	CHECK(one.RaSegCount() == 1);
	// a step longer than the path, and none at all: one part
	one.Init({0.0, 0.0, 0.0}, {0.0, 0.0, 100.0}, 200.0);
	CHECK(one.RaSegCount() == 1);
	one.Init({0.0, 0.0, 0.0}, {0.0, 0.0, 100.0}, 0.0);
	CHECK(one.RaSegCount() == 1);
	one.Init({0.0, 0.0, 0.0}, {0.0, 0.0, 100.0}, -5.0);
	CHECK(one.RaSegCount() == 1);
}

TEST_CASE("segment: a path of a switch has the same count of parts whatever its length and step") {
	TTrack track{scene::node_data{}};
	track.eType = tt_Switch;
	auto const parts{static_cast<int>(6 * Global.SplineFidelity)};
	for (double const length : {10.0, 34.0, 200.0}) {
		CAPTURE(length);
		TSegment path{&track};
		path.Init({0.0, 0.0, 0.0}, {0.0, 0.0, length}, 5.0);
		CHECK(path.RaSegCount() == parts);
		CHECK(path.GetLength() == doctest::Approx(length));
	}
}

TEST_CASE("segment: a path of no length is told of and made a centimetre long") {
	TTrack track{scene::node_data{}};
	TSegment path{&track};
	test::log_capture const log;
	CHECK(path.Init({3.0, 1.0, 2.0}, {3.0, 1.0, 2.0}, 10.0));
	CHECK(path.GetLength() == doctest::Approx(0.01));
	CHECK(path.RaSegCount() == 1);
	auto const lines{log.lines()};
	CHECK(std::ranges::any_of(lines, [](std::string const &Line) { return Line.find("Bad track: zero length spline") != std::string::npos; }));
}

TEST_CASE("segment: the place and the way along a straight") {
	straight const path;
	glm::dvec3 position;
	glm::vec3 rotation;
	path.segment.RaPositionGet(25.0, position, rotation);
	check_point(position, {0.0, 0.0, 25.0});
	CHECK(rotation.x == doctest::Approx(0.0));
	CHECK(rotation.y == doctest::Approx(0.0));
	CHECK(rotation.z == doctest::Approx(0.0));
	// before the start and past the end straight on
	path.segment.RaPositionGet(-5.0, position, rotation);
	check_point(position, {0.0, 0.0, -5.0});
	path.segment.RaPositionGet(110.0, position, rotation);
	check_point(position, {0.0, 0.0, 110.0});

	// the direction in the plan is counted from z, the way of x below zero
	TTrack track{scene::node_data{}};
	TSegment aside{&track};
	aside.Init({10.0, 0.0, 10.0}, {40.0, 0.0, 50.0}, 20.0);
	aside.RaPositionGet(25.0, position, rotation);
	check_point(position, {25.0, 0.0, 30.0});
	CHECK(rotation.z == doctest::Approx(-std::atan2(3.0, 4.0)));
}

TEST_CASE("segment: the place and the way along a quarter of a circle") {
	quarter const path;
	CHECK(path.segment.GetLength() == doctest::Approx(0.5 * pi * radius).epsilon(1e-3));
	CHECK(path.segment.RaSegCount() == 16);
	glm::dvec3 position;
	glm::vec3 rotation;
	path.segment.RaPositionGet(0.0, position, rotation);
	check_point(position, {0.0, 0.0, 0.0}, 2e-3);
	CHECK(rotation.z == doctest::Approx(0.0).epsilon(1e-3));
	// in the middle of the curve, which passes through the middle of the arc
	auto const middle{path.segment.GetLength() / 2.0};
	path.segment.RaPositionGet(middle, position, rotation);
	check_point(position, {radius * (1.0 - std::cos(pi / 4.0)), 0.0, radius * std::sin(pi / 4.0)}, 1e-2);
	CHECK(rotation.z == doctest::Approx(-pi / 4.0).epsilon(1e-3));
	path.segment.RaPositionGet(path.segment.GetLength(), position, rotation);
	check_point(position, {radius, 0.0, radius}, 2e-3);
	CHECK(rotation.z == doctest::Approx(-pi / 2.0).epsilon(1e-3));
	// each point of the path is about as far along it as asked, and at the radius
	auto const places{static_cast<int>(std::ceil((path.segment.GetLength() - 5.0) / 7.0))};
	for (int place{0}; place < places; ++place) {
		auto const distance{5.0 + 7.0 * place};
		CAPTURE(distance);
		path.segment.RaPositionGet(distance, position, rotation);
		CHECK(glm::length(position - glm::dvec3{radius, 0.0, 0.0}) == doctest::Approx(radius).epsilon(1e-3));
		CHECK(-rotation.z == doctest::Approx(distance / radius).epsilon(5e-3));
	}
}

TEST_CASE("segment: the ways out of the ends, and the frame across the path") {
	quarter const path;
	auto const control{4.0 / 3.0 * std::tan(pi / 8.0) * radius};
	check_point(path.segment.GetDirection1(), {0.0, 0.0, control});
	check_point(path.segment.GetDirection2(), {-control, 0.0, 0.0});
	// by the parameter of the curve: along the control points at the ends, a chord between them
	check_point(path.segment.FastGetDirection(0.0, 0.01), {0.0, 0.0, control});
	check_point(path.segment.FastGetDirection(1.0, 0.01), {control, 0.0, 0.0});
	auto const chord{path.segment.FastGetDirection(0.5, 0.01)};
	CHECK(chord.x == doctest::Approx(chord.z));
	CHECK(chord.x > 0.0);

	// across the path, to the right rail profile: x below zero for a path along z
	glm::dvec3 point;
	glm::dvec3 across;
	path.segment.plan_frame(0.0, point, across);
	check_point(point, {0.0, 0.0, 0.0});
	check_point(across, {-1.0, 0.0, 0.0});
	check_point(path.segment.across_at(path.segment.GetLength()), {0.0, 0.0, 1.0});
	// a distance past the ends is the one of the end
	path.segment.plan_frame(1000.0, point, across);
	check_point(point, {radius, 0.0, radius});

	// a path never made has no way across it
	TTrack track{scene::node_data{}};
	TSegment const none{&track};
	check_point(none.across_at(0.0), {0.0, 0.0, 0.0}, 1e-12);
}

TEST_CASE("segment: the cant goes evenly from one end to the other") {
	rollfix_guard const flat{false};
	TTrack track{scene::node_data{}};
	TSegment path{&track};
	path.Init({0.0, 0.0, 0.0}, {0.0, 0.0, 100.0}, 30.0, 2.0, 6.0);
	CHECK(path.GetRoll(0.0) == doctest::Approx(glm::radians(2.0)));
	CHECK(path.GetRoll(50.0) == doctest::Approx(glm::radians(4.0)));
	CHECK(path.GetRoll(100.0) == doctest::Approx(glm::radians(6.0)));
	CHECK(path.design_roll(0) == doctest::Approx(glm::radians(2.0)));
	CHECK(path.design_roll(1) == doctest::Approx(glm::radians(6.0)));
	float first{0.f};
	float second{0.f};
	path.GetRolls(first, second);
	CHECK(first == doctest::Approx(glm::radians(2.0)));
	CHECK(second == doctest::Approx(glm::radians(6.0)));
	glm::dvec3 position;
	glm::vec3 rotation;
	path.RaPositionGet(25.0, position, rotation);
	CHECK(rotation.x == doctest::Approx(glm::radians(3.0)));
	check_point(position, {0.0, 0.0, 25.0});
}

TEST_CASE("segment: an end with a cant is raised, to whichever side it leans") {
	TTrack track{scene::node_data{}};
	TSegment path{&track};
	auto const lift{0.75 * std::sin(glm::radians(6.0))};
	{
		rollfix_guard const raised{true};
		path.Init({0.0, 0.0, 0.0}, {0.0, 0.0, 100.0}, 30.0, 0.0, 6.0);
		check_point(path.FastGetPoint_0(), {0.0, 0.0, 0.0});
		check_point(path.FastGetPoint_1(), {0.0, lift, 100.0});
		path.Init({0.0, 0.0, 0.0}, {0.0, 0.0, 100.0}, 30.0, -6.0, 0.0);
		check_point(path.FastGetPoint_0(), {0.0, lift, 0.0});
		check_point(path.FastGetPoint_1(), {0.0, 0.0, 100.0});
	}
	rollfix_guard const flat{false};
	path.Init({0.0, 0.0, 0.0}, {0.0, 0.0, 100.0}, 30.0, 0.0, 6.0);
	check_point(path.FastGetPoint_1(), {0.0, 0.0, 100.0});
}

TEST_CASE("segment: the place on the path nearest to a point, as a share of it") {
	straight const line;
	CHECK(line.segment.find_nearest_point({5.0, 0.0, 30.0}) == doctest::Approx(0.3));
	CHECK(line.segment.find_nearest_point({5.0, 0.0, -30.0}) == doctest::Approx(0.0));
	CHECK(line.segment.find_nearest_point({5.0, 0.0, 130.0}) == doctest::Approx(1.0));

	TTrack track{scene::node_data{}};
	TSegment one{&track};
	one.Init({0.0, 0.0, 0.0}, {0.0, 0.0, 100.0}, 200.0);
	CHECK(one.find_nearest_point({5.0, 0.0, 30.0}) == doctest::Approx(0.3));

	quarter const curve;
	auto const side{radius * std::sin(pi / 4.0)};
	// within the curve and beyond it, over the same place of it
	for (double const away : {0.8, 1.0, 1.2}) {
		CAPTURE(away);
		CHECK(curve.segment.find_nearest_point({radius - away * side, 0.0, away * side}) == doctest::Approx(0.5).epsilon(1e-2));
	}
	CHECK(curve.segment.find_nearest_point({0.0, 0.0, -10.0}) == doctest::Approx(0.0));
	CHECK(curve.segment.find_nearest_point({110.0, 0.0, radius}) == doctest::Approx(1.0));

	// the distance to it, from the end the way begins at
	CHECK(line.segment.DistanceToNearestPoint({5.0, 0.0, 30.0}, 1.0) == doctest::Approx(30.0));
	CHECK(line.segment.DistanceToNearestPoint({5.0, 0.0, 30.0}, -1.0) == doctest::Approx(70.0));
	CHECK(line.segment.DistanceToNearestPoint({5.0, 0.0, 130.0}, -1.0) == doctest::Approx(0.0));
	CHECK(curve.segment.DistanceToNearestPoint({0.0, 0.0, -10.0}, -1.0) == doctest::Approx(curve.segment.GetLength()));
}

TEST_CASE("segment: a path made of a straight and a curve goes on from one to the other") {
	TTrack track{scene::node_data{}};
	auto const line{std::make_shared<TSegment>(&track)};
	line->Init({0.0, 0.0, -50.0}, {0.0, 0.0, 0.0}, 20.0);
	auto const curve{std::make_shared<TSegment>(&track)};
	make_quarter(*curve);
	TSegment path{&track};
	CHECK_FALSE(path.InitChain({}));
	REQUIRE(path.InitChain({line, curve}));
	auto const length{50.0 + curve->GetLength()};
	CHECK(path.PieceCount() == 2);
	CHECK(path.PieceStart(0) == doctest::Approx(0.0));
	CHECK(path.PieceStart(1) == doctest::Approx(50.0));
	CHECK(path.GetLength() == doctest::Approx(length));
	CHECK(path.ComputeLength() == doctest::Approx(length));
	CHECK(path.RaSegCount() == 3 + 16);
	check_point(path.FastGetPoint_0(), {0.0, 0.0, -50.0});
	check_point(path.FastGetPoint_1(), {radius, 0.0, radius});

	glm::dvec3 position;
	glm::vec3 rotation;
	path.RaPositionGet(20.0, position, rotation);
	check_point(position, {0.0, 0.0, -30.0});
	path.RaPositionGet(50.0 + curve->GetLength() / 2.0, position, rotation);
	check_point(position, {radius * (1.0 - std::cos(pi / 4.0)), 0.0, radius * std::sin(pi / 4.0)}, 1e-2);
	CHECK(rotation.z == doctest::Approx(-pi / 4.0).epsilon(1e-3));
	// the parameter of such a path is the share of its length
	check_point(path.FastGetPoint(20.0 / length), {0.0, 0.0, -30.0});

	// made anew as a plain one, it's of one piece again
	path.Init({0.0, 0.0, 0.0}, {0.0, 0.0, 100.0}, 30.0);
	CHECK(path.PieceCount() == 0);
	CHECK(path.GetLength() == doctest::Approx(100.0));
}

TEST_CASE("segment: the cant of a path of a few pieces is the one of the piece at the place") {
	rollfix_guard const flat{false};
	TTrack track{scene::node_data{}};
	auto const first{std::make_shared<TSegment>(&track)};
	first->Init({0.0, 0.0, 0.0}, {0.0, 0.0, 50.0}, 30.0, 0.0, 6.0);
	auto const second{std::make_shared<TSegment>(&track)};
	second->Init({0.0, 0.0, 50.0}, {0.0, 0.0, 150.0}, 30.0, 6.0, 4.0);
	TSegment path{&track};
	REQUIRE(path.InitChain({first, second}));
	CHECK(path.GetRoll(25.0) == doctest::Approx(glm::radians(3.0)));
	CHECK(path.GetRoll(100.0) == doctest::Approx(glm::radians(5.0)));
	CHECK(path.design_roll(0) == doctest::Approx(0.0));
	CHECK(path.design_roll(1) == doctest::Approx(glm::radians(4.0)));
}

TEST_CASE("segment: the lines of a path on the map") {
	straight const path;
	std::vector<gfx::basic_vertex> lines;
	path.segment.render_lines(lines);
	// a line for each part, then one from the end to the end
	REQUIRE(lines.size() == 10);
	for (std::size_t part{0}; part < 4; ++part) {
		CAPTURE(part);
		check_point(glm::dvec3{lines[2 * part].position}, {0.0, 0.0, 25.0 * static_cast<double>(part)}, 1e-3);
		check_point(glm::dvec3{lines[2 * part + 1].position}, {0.0, 0.0, 25.0 * static_cast<double>(part + 1)}, 1e-3);
	}
	check_point(glm::dvec3{lines[8].position}, {0.0, 0.0, 100.0}, 1e-3);
	check_point(glm::dvec3{lines[9].position}, {0.0, 0.0, 100.0}, 1e-3);
	// twice as dense
	lines.clear();
	path.segment.render_lines(lines, 2.f);
	CHECK(lines.size() == 18);
}

TEST_CASE("segment: a profile lofted along a path") {
	straight path;
	gfx::vertex_array const profile{profile_point(1.f, 0.f, 0.f), profile_point(-1.f, 0.5f, 1.f)};
	gfx::vertex_array mesh;
	REQUIRE(path.segment.RenderLoft(mesh, {0.0, 0.0, 0.0}, profile, false, 4.0));
	// for each part each point of the profile at its start and at its end
	REQUIRE(mesh.size() == 16);
	check_point(glm::dvec3{mesh[0].position}, {-1.0, 0.0, 0.0});
	check_point(glm::dvec3{mesh[1].position}, {-1.0, 0.0, 25.0}, 1e-3);
	check_point(glm::dvec3{mesh[2].position}, {1.0, 0.5, 0.0});
	check_point(glm::dvec3{mesh[3].position}, {1.0, 0.5, 25.0}, 1e-3);
	check_point(glm::dvec3{mesh[15].position}, {1.0, 0.5, 100.0}, 1e-3);
	CHECK(mesh[0].normal.y == doctest::Approx(1.f));
	// the texture goes down by the length of the part, begun anew within 0 to 1 with each
	CHECK(mesh[0].texture.x == doctest::Approx(0.f));
	CHECK(mesh[2].texture.x == doctest::Approx(1.f));
	CHECK(mesh[0].texture.y == doctest::Approx(0.f));
	CHECK(mesh[1].texture.y == doctest::Approx(-6.25f).epsilon(1e-3));
	CHECK(mesh[4].texture.y == doctest::Approx(0.75f).epsilon(1e-3));
	CHECK(mesh[5].texture.y == doctest::Approx(-5.5f).epsilon(1e-3));

	// a part of the path, from an origin of its own
	mesh.clear();
	REQUIRE(path.segment.RenderLoft(mesh, {0.0, 0.0, 50.0}, profile, false, 4.0, 1.0, 1, 3));
	REQUIRE(mesh.size() == 8);
	check_point(glm::dvec3{mesh.front().position}, {-1.0, 0.0, -25.0}, 1e-3);
	check_point(glm::dvec3{mesh.back().position}, {1.0, 0.5, 25.0}, 1e-3);

	// a path never made has nothing to loft along
	TTrack track{scene::node_data{}};
	TSegment never{&track};
	mesh.clear();
	CHECK_FALSE(never.RenderLoft(mesh, {0.0, 0.0, 0.0}, profile, false, 4.0));
	CHECK(mesh.empty());
}

TEST_CASE("segment: a profile passing into another one along the path") {
	straight path;
	// the profile at the start, then the one at the end
	gfx::vertex_array const profiles{profile_point(1.f, 0.f, 0.f), profile_point(-1.f, 0.f, 1.f), profile_point(2.f, 1.f, 0.f), profile_point(-2.f, 1.f, 1.f)};
	gfx::vertex_array mesh;
	// the edge of the road is kept: the first point of the profile at every joint of the parts
	std::array<glm::vec3, 5> edge{};
	auto *next{edge.data()};
	REQUIRE(path.segment.RenderLoft(mesh, {0.0, 0.0, 0.0}, profiles, true, 4.0, 1.0, 0, 0, {0.f, 0.f}, &next));
	REQUIRE(mesh.size() == 16);
	CHECK(next == edge.data() + edge.size());
	for (std::size_t joint{0}; joint < edge.size(); ++joint) {
		CAPTURE(joint);
		auto const share{0.25 * static_cast<double>(joint)};
		check_point(glm::dvec3{edge[joint]}, {-(1.0 + share), share, 100.0 * share}, 1e-3);
	}
	check_point(glm::dvec3{mesh[5].position}, {-1.5, 0.5, 50.0}, 1e-3);

	// only the edge, without the mesh
	mesh.clear();
	next = edge.data();
	REQUIRE(path.segment.RenderLoft(mesh, {0.0, 0.0, 0.0}, profiles, true, 4.0, 1.0, 0, 0, {0.f, 0.f}, &next, false));
	CHECK(mesh.empty());
	CHECK(next == edge.data() + edge.size());

	// in as many parts as asked, whatever the division of the path
	REQUIRE(path.segment.RenderLoftSteps(mesh, {0.0, 0.0, 0.0}, profiles, 4.0, 2));
	REQUIRE(mesh.size() == 8);
	check_point(glm::dvec3{mesh[0].position}, {-1.0, 0.0, 0.0}, 1e-3);
	check_point(glm::dvec3{mesh[1].position}, {-1.5, 0.5, 50.0}, 1e-3);
	check_point(glm::dvec3{mesh[7].position}, {2.0, 1.0, 100.0}, 1e-3);
	CHECK(mesh[1].texture.y == doctest::Approx(-12.5f).epsilon(1e-3));
	CHECK(mesh[4].texture.y == doctest::Approx(0.5f).epsilon(1e-3));
	mesh.clear();
	CHECK_FALSE(path.segment.RenderLoftSteps(mesh, {0.0, 0.0, 0.0}, profiles, 4.0, 0));
	CHECK(mesh.empty());
}

TEST_CASE("segment: a loft begins and ends at the joints with the next paths") {
	straight path;
	path.segment.set_joint(0, std::pair{glm::dvec3{0.0, 0.1, -0.5}, glm::dvec3{-1.0, 0.0, 0.0}}, 0.f);
	path.segment.set_joint(1, std::pair{glm::dvec3{0.0, 0.2, 100.5}, glm::dvec3{-1.0, 0.0, 0.0}}, 0.f);
	gfx::vertex_array const profile{profile_point(1.f, 0.f, 0.f)};
	gfx::vertex_array mesh;
	REQUIRE(path.segment.RenderLoft(mesh, {0.0, 0.0, 0.0}, profile, false, 4.0));
	REQUIRE(mesh.size() == 8);
	check_point(glm::dvec3{mesh.front().position}, {-1.0, 0.1, -0.5}, 1e-3);
	check_point(glm::dvec3{mesh[1].position}, {-1.0, 0.0, 25.0}, 1e-3);
	check_point(glm::dvec3{mesh.back().position}, {-1.0, 0.2, 100.5}, 1e-3);
	// the path itself stays where it was
	check_point(path.segment.FastGetPoint_0(), {0.0, 0.0, 0.0});
}

TEST_CASE("segment: a loft made at a cant of its own is turned to the one of the path") {
	rollfix_guard const flat{false};
	TTrack track{scene::node_data{}};
	TSegment path{&track};
	path.Init({0.0, 0.0, 0.0}, {0.0, 0.0, 100.0}, 30.0, 10.0, 10.0);
	gfx::vertex_array const profile{profile_point(1.f, 0.f, 0.f)};
	gfx::vertex_array mesh;
	auto const angle{glm::radians(10.0)};
	// a plain path has the cant in its profile already
	path.RenderLoft(mesh, {0.0, 0.0, 0.0}, profile, false, 4.0);
	check_point(glm::dvec3{mesh.front().position}, {-1.0, 0.0, 0.0});
	mesh.clear();
	path.set_baked_roll(0.f);
	path.RenderLoft(mesh, {0.0, 0.0, 0.0}, profile, false, 4.0);
	check_point(glm::dvec3{mesh.front().position}, {-std::cos(angle), -std::sin(angle), 0.0});
	CHECK(mesh.front().normal.y == doctest::Approx(std::cos(angle)));
	CHECK(mesh.front().normal.x == doctest::Approx(-std::sin(angle)));
	mesh.clear();
	path.set_baked_roll(static_cast<float>(angle));
	path.RenderLoft(mesh, {0.0, 0.0, 0.0}, profile, false, 4.0);
	check_point(glm::dvec3{mesh.front().position}, {-1.0, 0.0, 0.0});
}

TEST_CASE("segment: a rail lofted along a part of the path") {
	straight const path;
	// the head of a rail: the gauge line and a point 7 cm further out and 10 cm higher
	gfx::vertex_array const profile{profile_point(0.7175f, 0.f, 0.f), profile_point(0.7875f, 0.1f, 1.f)};
	loft_span span;
	span.halfwidth = 0.7175f;
	span.texturelength = 4.0;
	span.from = 10.0;
	span.to = 40.0;
	gfx::vertex_array mesh;
	REQUIRE(path.segment.RenderLoftSpan(mesh, {0.0, 0.0, 0.0}, profile, span));
	// from 10 m to the joint of the parts at 25 m, then to 40 m
	REQUIRE(mesh.size() == 8);
	check_point(glm::dvec3{mesh[0].position}, {-0.7175, 0.0, 10.0}, 1e-3);
	check_point(glm::dvec3{mesh[1].position}, {-0.7175, 0.0, 25.0}, 1e-3);
	check_point(glm::dvec3{mesh[2].position}, {-0.7875, 0.1, 10.0}, 1e-3);
	check_point(glm::dvec3{mesh[7].position}, {-0.7875, 0.1, 40.0}, 1e-3);
	CHECK(mesh[0].texture.y == doctest::Approx(0.5f).epsilon(1e-3));
	CHECK(mesh[1].texture.y == doctest::Approx(-3.25f).epsilon(1e-3));

	SUBCASE("moved outwards by the knots of its offsets, which make a joint of their own") {
		span.offsets = {{10.0, 0.0}, {20.0, 0.0}, {40.0, 0.2}};
		mesh.clear();
		REQUIRE(path.segment.RenderLoftSpan(mesh, {0.0, 0.0, 0.0}, profile, span));
		REQUIRE(mesh.size() == 12);
		check_point(glm::dvec3{mesh[1].position}, {-0.7175, 0.0, 20.0}, 1e-3);
		check_point(glm::dvec3{mesh[5].position}, {-0.7675, 0.0, 25.0}, 1e-3);
		check_point(glm::dvec3{mesh[9].position}, {-0.9175, 0.0, 40.0}, 1e-3);
	}
	SUBCASE("cut on its outer side, at the height the profile has there") {
		span.extents = {{10.0, 0.035}, {40.0, 0.035}};
		mesh.clear();
		REQUIRE(path.segment.RenderLoftSpan(mesh, {0.0, 0.0, 0.0}, profile, span));
		REQUIRE(mesh.size() == 8);
		check_point(glm::dvec3{mesh[0].position}, {-0.7175, 0.0, 10.0}, 1e-3);
		check_point(glm::dvec3{mesh[2].position}, {-0.7525, 0.05, 10.0}, 1e-3);
		CHECK(mesh[2].texture.x == doctest::Approx(0.5f).epsilon(1e-3));
	}
	SUBCASE("the wear of each point goes beside the mesh") {
		gfx::userdata_array wear;
		span.userdata = &wear;
		mesh.clear();
		REQUIRE(path.segment.RenderLoftSpan(mesh, {0.0, 0.0, 0.0}, profile, span));
		REQUIRE(wear.size() == mesh.size());
		CHECK(std::ranges::all_of(wear, [](gfx::vertex_userdata const &Point) { return Point.data.x == 1.f; }));
	}
	SUBCASE("no span, and no profile: nothing") {
		mesh.clear();
		CHECK_FALSE(path.segment.RenderLoftSpan(mesh, {0.0, 0.0, 0.0}, {}, span));
		span.to = span.from;
		CHECK_FALSE(path.segment.RenderLoftSpan(mesh, {0.0, 0.0, 0.0}, profile, span));
		CHECK(mesh.empty());
	}
}

TEST_CASE("segment: the data of a path moved and turned with all of its pieces") {
	segment_data path;
	path.points = {glm::dvec3{1.0, 2.0, 3.0}, glm::dvec3{0.0, 0.0, 5.0}, glm::dvec3{0.0, 0.0, -5.0}, glm::dvec3{1.0, 2.0, 18.0}};
	auto const piece{path};
	path.pieces.push_back(piece);
	path.translate({10.0, 0.0, -1.0});
	for (auto const *each : {&path, &path.pieces.front()}) {
		check_point(each->points[segment_data::start], {11.0, 2.0, 2.0});
		check_point(each->points[segment_data::end], {11.0, 2.0, 17.0});
		// the control vectors are counted from the ends
		check_point(each->points[segment_data::control1], {0.0, 0.0, 5.0});
		check_point(each->points[segment_data::control2], {0.0, 0.0, -5.0});
	}
	path.transform([](glm::dvec3 const &Point) { return Point + glm::dvec3{0.0, 1.0, 0.0}; }, [](glm::dvec3 const &Vector) { return -Vector; });
	for (auto const *each : {&path, &path.pieces.front()}) {
		check_point(each->points[segment_data::start], {11.0, 3.0, 2.0});
		check_point(each->points[segment_data::end], {11.0, 3.0, 17.0});
		check_point(each->points[segment_data::control1], {0.0, 0.0, -5.0});
		check_point(each->points[segment_data::control2], {0.0, 0.0, 5.0});
	}
}
