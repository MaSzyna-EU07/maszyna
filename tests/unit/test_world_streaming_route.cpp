#include "stdafx.h"
#include "doctest.h"

#include "scene/routeprefetch.h"
#include "scene/sectiongrid.h"

#include <algorithm>
#include <array>
#include <memory>
#include <vector>

// world.streaming, S4 (docs/world-streaming.md): the sections of the route ahead of the train are asked for in the order the train
// reaches them, without those the ring around the camera holds, and only a few of those not made at once
namespace {

using Hit = scene::route_prefetch::Hit<int>;

std::vector<int const *> sectionsOf(std::vector<Hit> const &Hits) {
	std::vector<int const *> sections;
	for (auto const &hit : Hits) {
		sections.push_back(hit.section);
	}
	return sections;
}

} // namespace

TEST_CASE("world.streaming route: the reach grows with the speed, none while the train stands") {
	CHECK(scene::route_prefetch::Reach(0.0) == 0.0);
	CHECK(scene::route_prefetch::Reach(-5.0) == 0.0);
	CHECK(scene::route_prefetch::Reach(300.0 / 3.6) == doctest::Approx(300.0 / 3.6 * scene::route_prefetch::horizon));
	CHECK(scene::route_prefetch::Reach(160.0 / 3.6) < scene::route_prefetch::Reach(300.0 / 3.6));
}

TEST_CASE("world.streaming route: the sections in the order the train reaches them, each once where it's met first") {
	std::array<int, 3> sections{};
	std::vector<Hit> hits{
		{&sections[2], 2500.0, false, false}, {&sections[0], 300.0, false, false}, {&sections[1], 1200.0, false, false}, {&sections[0], 900.0, false, false}};
	auto const requests{scene::route_prefetch::Requests(hits, 8)};
	CHECK(sectionsOf(requests) == std::vector<int const *>{&sections[0], &sections[1], &sections[2]});
	REQUIRE(requests.size() == 3);
	CHECK(requests[0].distance == 300.0);
}

TEST_CASE("world.streaming route: the sections the ring holds are left to it") {
	std::array<int, 3> sections{};
	std::vector<Hit> hits{{&sections[0], 100.0, true, false}, {&sections[1], 2000.0, false, false}, {&sections[2], 4000.0, false, true}};
	CHECK(sectionsOf(scene::route_prefetch::Requests(hits, 8)) == std::vector<int const *>{&sections[1], &sections[2]});
}

TEST_CASE("world.streaming route: only the first few not made are asked for, the made ones are all kept") {
	std::array<int, 6> sections{};
	std::vector<Hit> hits;
	for (std::size_t index = 0; index < sections.size(); ++index) {
		// every other section made already
		hits.emplace_back(&sections[index], 1000.0 * static_cast<double>(index), false, index % 2 == 1);
	}
	auto const requests{scene::route_prefetch::Requests(hits, 2)};
	// the not made 0 and 2 asked for, 4 waits for them; 1, 3 and 5 kept
	CHECK(sectionsOf(requests) == std::vector<int const *>{&sections[0], &sections[1], &sections[2], &sections[3], &sections[5]});
}

TEST_CASE("world.streaming route: a section met at the same distance twice keeps the order the route met them in") {
	std::array<int, 2> sections{};
	std::vector<Hit> hits{{&sections[1], 500.0, false, false}, {&sections[0], 500.0, false, false}};
	CHECK(sectionsOf(scene::route_prefetch::Requests(hits, 8)) == std::vector<int const *>{&sections[1], &sections[0]});
}

namespace {

// a straight piece of track from From to To, as the route reads a segment
struct FakeSegment {
	glm::dvec3 from;
	glm::dvec3 to;
	glm::dvec3 FastGetPoint(double const T) const { return glm::mix(from, to, T); }
};

// a track as RouteAhead() follows it: its path, the track joined at its end (Point2, the next) and at its start (Point1, the previous).
// a switch is a track whose next is the branch it's set to; entered from a branch (trailing), it leads to its previous
struct FakeTrack {
	FakeSegment segment;
	FakeTrack *previous{nullptr};
	FakeTrack *next{nullptr};
	FakeSegment const *CurrentSegment() const { return &segment; }
	FakeTrack *CurrentNext() const { return next; }
	FakeTrack *CurrentPrev() const { return previous; }
	double ActiveLength() const { return glm::length(segment.to - segment.from); }
	FakeTrack *Next(FakeTrack const *From) const { return (From == previous) ? next : previous; }
};

// tracks of Length metres one after another along x from X, joined end to start
std::vector<std::unique_ptr<FakeTrack>> line(int const Count, double const Length, double const X = 0.0) {
	std::vector<std::unique_ptr<FakeTrack>> tracks;
	for (int index = 0; index < Count; ++index) {
		auto const &track{tracks.emplace_back(std::make_unique<FakeTrack>())};
		track->segment = {{X + index * Length, 0.0, 0.0}, {X + (index + 1) * Length, 0.0, 0.0}};
		if (index > 0) {
			track->previous = tracks[index - 1].get();
			tracks[index - 1]->next = track.get();
		}
	}
	return tracks;
}

glm::dvec3 const east{1.0, 0.0, 0.0};
glm::dvec3 const west{-1.0, 0.0, 0.0};

} // namespace

TEST_CASE("world.streaming route: the route follows the tracks the way the train moves, a point every step metres, as far as the reach") {
	auto const tracks{line(10, 500.0)};
	auto const route{scene::route_prefetch::Follow(tracks[0].get(), glm::dvec3{250.0, 0.0, 0.0}, east, 2000.0)};
	REQUIRE(route.size() >= 2);
	CHECK(route.front().position == glm::dvec3{250.0, 0.0, 0.0});
	CHECK(route.front().distance == 0.0);
	for (std::size_t index = 1; index < route.size(); ++index) {
		CAPTURE(index);
		// along the line, further each time, the distance being how far along it from the train
		CHECK(route[index].position.x > route[index - 1].position.x);
		CHECK(route[index].distance == doctest::Approx(route[index].position.x - 250.0));
		CHECK(route[index].position.y == 0.0);
	}
	// the tracks are gone along whole: past the reach, but not a track further
	CHECK(route.back().distance >= 2000.0 - 2.0 * scene::route_prefetch::step);
	CHECK(route.back().position.x <= 2500.0);
	// a point every step metres at least, kept at the ends of the pieces the tracks are gone along in
	for (std::size_t index = 1; index < route.size(); ++index) {
		CHECK(route[index].distance - route[index - 1].distance >= scene::route_prefetch::step);
		// the first counted from the train, the rest from the point before: two pieces of step metres at most
		if (index > 1) {
			CHECK(route[index].distance - route[index - 1].distance <= 2.0 * scene::route_prefetch::step);
		}
	}
}

TEST_CASE("world.streaming route: the way the first track runs against the heading, the route goes back along it") {
	auto const tracks{line(4, 500.0)};
	// on the third track, moving west: through the second and the first, then the line ends
	auto const route{scene::route_prefetch::Follow(tracks[2].get(), glm::dvec3{1200.0, 0.0, 0.0}, west, 10'000.0)};
	REQUIRE(route.size() >= 2);
	for (std::size_t index = 1; index < route.size(); ++index) {
		CHECK(route[index].position.x < route[index - 1].position.x);
	}
	// the end of the track: no further than the start of the line
	CHECK(route.back().position.x >= 0.0);
	CHECK(route.back().distance <= 1200.0);
	// the track the train is on ending the line: the point of the train alone
	CHECK(scene::route_prefetch::Follow(tracks[0].get(), glm::dvec3{100.0, 0.0, 0.0}, west, 10'000.0).size() == 1);
}

TEST_CASE("world.streaming route: a facing switch leads the route along the branch it's set to, a trailing one along its trunk") {
	auto trunk{line(1, 500.0)};
	FakeTrack points;
	points.segment = {{500.0, 0.0, 0.0}, {600.0, 0.0, 0.0}};
	auto straight{line(3, 500.0, 600.0)};
	FakeTrack diverging;
	diverging.segment = {{600.0, 0.0, 0.0}, {1100.0, 500.0, 0.0}};
	auto beyond{line(2, 500.0, 0.0)};
	// beyond the diverging branch, a line parallel to the straight one
	for (auto const &track : beyond) {
		track->segment.from += glm::dvec3{1100.0, 500.0, 0.0};
		track->segment.to += glm::dvec3{1100.0, 500.0, 0.0};
	}
	diverging.next = beyond[0].get();
	beyond[0]->previous = &diverging;
	trunk[0]->next = &points;
	points.previous = trunk[0].get();
	straight[0]->previous = &points;
	diverging.previous = &points;
	auto const ahead = [&trunk]() { return scene::route_prefetch::Follow(trunk[0].get(), glm::dvec3{100.0, 0.0, 0.0}, east, 1500.0); };
	// set straight: along y = 0
	points.next = straight[0].get();
	auto const alongStraight{ahead()};
	CHECK(std::ranges::all_of(alongStraight, [](scene::route_prefetch::RoutePoint const &Point) { return Point.position.y == 0.0; }));
	// set to the branch: the route turns off
	points.next = &diverging;
	auto const alongBranch{ahead()};
	CHECK(alongBranch.back().position.y == doctest::Approx(500.0));
	// trailing: from the diverging branch, moving back, through the switch onto the trunk whatever it's set to
	points.next = straight[0].get();
	auto const trailing{scene::route_prefetch::Follow(beyond[0].get(), glm::dvec3{1300.0, 500.0, 0.0}, west, 1500.0)};
	CHECK(trailing.back().position.y == doctest::Approx(0.0));
	CHECK(trailing.back().position.x < 500.0);
}

TEST_CASE("world.streaming route: a loop shorter than the reach is gone round till the reach, and the route ends") {
	// a square of four tracks of 500 m
	std::array<FakeTrack, 4> loop;
	std::array<glm::dvec3, 4> const corners{{{0.0, 0.0, 0.0}, {500.0, 0.0, 0.0}, {500.0, 500.0, 0.0}, {0.0, 500.0, 0.0}}};
	for (std::size_t index = 0; index < loop.size(); ++index) {
		loop[index].segment = {corners[index], corners[(index + 1) % 4]};
		loop[index].next = &loop[(index + 1) % 4];
		loop[index].previous = &loop[(index + 3) % 4];
	}
	auto const route{scene::route_prefetch::Follow(&loop[0], glm::dvec3{100.0, 0.0, 0.0}, east, 5000.0)};
	CHECK(route.back().distance >= 5000.0 - 2.0 * scene::route_prefetch::step);
	CHECK(route.back().distance < 5000.0 + 500.0);
	// and with a reach far beyond what the tracks give, it still ends
	auto const endless{scene::route_prefetch::Follow(&loop[0], glm::dvec3{100.0, 0.0, 0.0}, east, 1e12)};
	CHECK(endless.size() > route.size());
	CHECK(endless.size() < 10000 * 3 + 2);
}

TEST_CASE("world.streaming route: the heading is the way the vehicle went since it was asked last, none till it went a metre or for another vehicle") {
	int const first{0};
	int const second{0};
	scene::route_prefetch::Heading<int> heading;
	CHECK(heading.Update(&first, {0.0, 0.0, 0.0}) == glm::dvec3{0.0});
	CHECK(heading.Update(&first, {0.5, 0.0, 0.0}) == glm::dvec3{0.0});
	CHECK(heading.Update(&first, {2.0, 0.0, 0.0}) == glm::dvec3{1.0, 0.0, 0.0});
	// standing: the way it last went
	CHECK(heading.Update(&first, {2.0, 0.0, 0.0}) == glm::dvec3{1.0, 0.0, 0.0});
	// reversing
	CHECK(heading.Update(&first, {-1.0, 0.0, 0.0}) == glm::dvec3{-1.0, 0.0, 0.0});
	// another vehicle, or the same after none: anew
	CHECK(heading.Update(&second, {50.0, 0.0, 0.0}) == glm::dvec3{0.0});
	heading.Reset();
	CHECK(heading.Update(&second, {60.0, 0.0, 0.0}) == glm::dvec3{0.0});
}

TEST_CASE("world.streaming ring: the square of the ring holds the square the walks of the main view go through, at the edges of the sections and of the region") {
	constexpr int size{1000};
	constexpr int side{500};
	auto const edge{static_cast<double>(size) * side / 2.0};
	std::vector places{0.0, 1.0, 499.5, -0.001, 0.001, 999.999, 1000.0, 1000.001, 123456.789, -98765.4321, edge - 0.001, -edge + 0.001, edge - 1000.0};
	for (int k = -5; k <= 5; ++k) {
		places.push_back(k * 1000.0 + 1e-4);
		places.push_back(k * 1000.0 - 1e-4);
		// far from the origin the single precision of the walks rounds the position to a few millimetres
		places.push_back(200'000.0 + k * 1000.0 + 0.003);
		places.push_back(200'000.0 + k * 1000.0 - 0.003);
	}
	for (auto const range : {100.f, 999.9f, 1000.f, 1000.1f, 2500.f, 3500.f, 7500.f}) {
		for (auto const x : places) {
			for (auto const z : {0.0, x, -x}) {
				CAPTURE(range);
				CAPTURE(x);
				CAPTURE(z);
				auto const walk{scene::WalkSquare(glm::vec3{glm::dvec3{x, 0.0, z}}, range, size, side)};
				auto const ring{scene::RingSquare(glm::dvec3{x, 0.0, z}, range, size, side)};
				CHECK(ring.Holds(walk));
				// a section further on every side, not more
				CHECK(ring.columnLast - ring.columnFirst == walk.columnLast - walk.columnFirst + 2);
				CHECK(ring.rowLast - ring.rowFirst == walk.rowLast - walk.rowFirst + 2);
			}
		}
	}
}
