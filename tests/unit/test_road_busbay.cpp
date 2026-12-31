#include "stdafx.h"
#include "doctest.h"
#include "world/RoadBusBay.h"
#include "world/RoadBusService.h"

#include <array>
#include <cstddef>
#include <utility>
#include <vector>

// the bays for the buses beside a road: their entry in a scenery, what's left of them when the pieces of the road are cut, joined and
// turned around, and how far they lead the edge of the surface away

namespace {

using road_busbay::entry;
using road_busbay::side;

// 10 m in, 20 m along, 5 m out, 3 m deep
entry bay(side const Side, float const At) {
	entry result;
	result.where = Side;
	result.at = At;
	result.start = 10.f;
	result.length = 20.f;
	result.end = 5.f;
	return result;
}

}

TEST_CASE("road bus bay: an entry is read back the way it was written") {
	auto written{bay(side::left, 41.5f)};
	written.depth = 3.25f;
	written.gap = 1.75f;
	written.shelter = "busshelter_3";
	CHECK(road_busbay::format(written) == "left:41.5:10:20:5:3.25:1.75:busshelter_3");
	entry read;
	REQUIRE(road_busbay::parse(road_busbay::format(written), read));
	CHECK(read == written);
}

TEST_CASE("road bus bay: a text which isn't an entry is refused and changes nothing") {
	auto const before{bay(side::left, 7.f)};
	for (auto const *text : {"", "left", "middle:1:2:3:4:5:6:none", "left:1:2:3:4:5:none", "left:1:2:3:4:5:6:7:none", "left:x:2:3:4:5:6:none", "left:nan:2:3:4:5:6:none", "left:1:2:3:4:5:6:",
	                         "left:1:2:3:4:5:6m:none"}) {
		auto read{before};
		CAPTURE(text);
		CHECK_FALSE(road_busbay::parse(text, read));
		CHECK(read == before);
	}
}

TEST_CASE("road bus bay: values out of their limits are brought within them, and doing it again changes nothing") {
	entry read;
	REQUIRE(road_busbay::parse("right:500:0:0:-3:99:-1:none", read));
	std::vector bays{read};
	road_busbay::normalize(bays, 100.0);
	CHECK(bays[0].at == 100.f);
	CHECK(bays[0].start == 1.f);
	CHECK(bays[0].length == 5.f);
	CHECK(bays[0].end == 1.f);
	CHECK(bays[0].depth == 10.f);
	CHECK(bays[0].gap == 0.f);
	auto const once{bays};
	road_busbay::normalize(bays, 100.0);
	CHECK(bays == once);
}

TEST_CASE("road bus bay: the edge is led away, along and back, on the side of the bay alone") {
	std::vector const spans{road_busbay::placed(bay(side::right, 50.f))};
	auto const push = [&spans](double const Station) { return road_busbay::push(spans, false, Station); };
	CHECK(push(30.0) == 0.0);
	CHECK(push(35.0) == doctest::Approx(1.5));
	CHECK(push(40.0) == doctest::Approx(3.0));
	CHECK(push(60.0) == doctest::Approx(3.0));
	CHECK(push(62.5) == doctest::Approx(1.5));
	CHECK(push(65.0) == 0.0);
	CHECK(road_busbay::push(spans, true, 50.0) == 0.0);
}

TEST_CASE("road bus bay: the sections of the road are cut at the bends of the edge") {
	std::vector const spans{road_busbay::placed(bay(side::left, 50.f))};
	std::vector stations{0.0, 40.0, 55.0};
	road_busbay::add_bends(stations, spans, 0.0, 55.0);
	CHECK(stations == std::vector{0.0, 30.0, 40.0, 55.0});
}

TEST_CASE("road bus bay: a bay along the next piece is the same bay, whichever way that piece is laid out") {
	auto const own{road_busbay::placed(bay(side::right, 95.f))};
	// the next piece starts 100 m along the first one, and is 40 m long
	auto const ahead{road_busbay::moved(own, road_busbay::shift_past(true, 100.0, 40.0, false), false)};
	auto const turned{road_busbay::moved(own, road_busbay::shift_past(true, 100.0, 40.0, true), true)};
	CHECK_FALSE(ahead.onleft);
	CHECK(turned.onleft);
	for (auto const station : {75.0, 80.0, 100.0, 107.0, 109.0, 120.0}) {
		CAPTURE(station);
		auto const expected{road_busbay::push({own}, false, station)};
		CHECK(road_busbay::push({ahead}, false, station - 100.0) == doctest::Approx(expected));
		CHECK(road_busbay::push({turned}, true, 140.0 - station) == doctest::Approx(expected));
	}
}

TEST_CASE("road bus bay: a piece cut in two and made one again has the bays it had") {
	using enum side;
	std::vector const bays{bay(left, 0.f), bay(right, 40.f), bay(left, 70.f)};
	for (auto const cut : {10.0, 40.0, 69.0}) {
		CAPTURE(cut);
		auto const first{road_busbay::part(bays, 100.0, 0.0, cut)};
		auto const second{road_busbay::part(bays, 100.0, cut, 100.0)};
		CHECK(first.size() + second.size() == bays.size());
		CHECK(road_busbay::joined(first, cut, second, 100.0) == bays);
	}
}

TEST_CASE("road bus bay: turned around twice the bays are what they were") {
	std::vector const bays{bay(side::left, 20.f), bay(side::right, 65.f)};
	auto const turned{road_busbay::flipped(bays, 100.0)};
	CHECK(turned[0].where == side::right);
	CHECK(turned[0].at == 80.f);
	CHECK(turned[0].start == 5.f);
	CHECK(turned[0].end == 10.f);
	CHECK(road_busbay::flipped(turned, 100.0) == bays);
}

TEST_CASE("road bus bay: a bay along the piece before is the same bay, whichever way that piece is laid out") {
	auto const own{road_busbay::placed(bay(side::right, 5.f))};
	// the piece before is 40 m long, so it goes from -40 to 0 m of this one
	auto const behind{road_busbay::moved(own, road_busbay::shift_past(false, 0.0, 40.0, false), false)};
	auto const turned{road_busbay::moved(own, road_busbay::shift_past(false, 0.0, 40.0, true), true)};
	for (auto const station : {-14.0, -10.0, -7.0, -2.0}) {
		CAPTURE(station);
		auto const expected{road_busbay::push({own}, false, station)};
		CHECK(expected > 0.0);
		CHECK(road_busbay::push({behind}, false, station + 40.0) == doctest::Approx(expected));
		CHECK(road_busbay::push({turned}, true, -station) == doctest::Approx(expected));
	}
}

TEST_CASE("road bus bay: the line along the edge is whole without a bay and dashed along one, on its side alone") {
	std::vector<std::pair<double, double>> const whole{{0.0, 100.0}};
	CHECK(road_busbay::line_parts({}, true, 100.0) == whole);
	// the bay is from 30 to 65 m, so it gets 18 dashes
	std::vector const spans{road_busbay::placed(bay(side::left, 50.f))};
	CHECK(road_busbay::line_parts(spans, false, 100.0) == whole);
	auto const parts{road_busbay::line_parts(spans, true, 100.0)};
	REQUIRE(parts.size() == 20);
	CHECK(parts.front() == std::pair{0.0, 30.0});
	CHECK(parts.back() == std::pair{65.0, 100.0});
	double painted{0.0};
	for (std::size_t idx = 1; idx + 1 < parts.size(); ++idx) {
		CHECK(parts[idx].first > parts[idx - 1].second);
		painted += parts[idx].second - parts[idx].first;
	}
	CHECK(painted == doctest::Approx(17.5));
	// nothing is painted past the ends of the piece
	for (auto const &[from, to] : road_busbay::line_parts(spans, true, 40.0)) {
		CHECK(from >= 0.0);
		CHECK(to <= 40.0);
	}
}

TEST_CASE("road bus bay: a barrier is broken along the bays on its side") {
	using parts = std::vector<std::pair<double, double>>;
	// from 30 to 65 m, and from 85 to 120 m, past the end of the piece
	std::vector const spans{road_busbay::placed(bay(side::left, 105.f)), road_busbay::placed(bay(side::left, 50.f))};
	std::pair const whole{0.0, 100.0};
	CHECK(road_busbay::clear_parts(spans, true, whole) == parts{{0.0, 30.0}, {65.0, 85.0}});
	CHECK(road_busbay::clear_parts(spans, false, whole) == parts{whole});
	CHECK(road_busbay::clear_parts(spans, true, {35.0, 60.0}).empty());
	CHECK(road_busbay::clear_parts(spans, true, {40.0, 80.0}) == parts{{65.0, 80.0}});
	CHECK(road_busbay::first_clear(spans, true, whole, false) == 30.0);
	CHECK(road_busbay::first_clear(spans, true, whole, true) == 0.0);
	CHECK(road_busbay::first_clear(spans, true, {0.0, 80.0}, true) == 15.0);
	CHECK(road_busbay::first_clear(spans, false, whole, true) == 100.0);
	CHECK(road_busbay::first_clear(spans, true, {35.0, 60.0}, false) == 0.0);
}

TEST_CASE("road bus bay: a new bay is tried where the others leave room for it") {
	using enum side;
	auto const added{bay(left, 0.f)};
	CHECK(road_busbay::places(added, {}, 200.0).front() == 100.f);
	std::vector const present{road_busbay::placed(bay(left, 100.f)), road_busbay::placed(bay(right, 20.f))};
	auto const places{road_busbay::places(added, present, 200.0)};
	REQUIRE(places.size() > 3);
	CHECK(road_busbay::overlaps(present, road_busbay::placed(bay(left, places[0]))));
	CHECK_FALSE(road_busbay::overlaps(present, road_busbay::placed(bay(left, places[1]))));
	CHECK_FALSE(road_busbay::overlaps(present, road_busbay::placed(bay(left, places[2]))));
	// all of them are on the piece
	for (auto const place : road_busbay::places(added, {road_busbay::placed(bay(left, 20.f))}, 42.0)) {
		CHECK(place >= 0.f);
		CHECK(place <= 42.f);
	}
}

namespace {

// pieces of a road one after another, each 40 m long
struct piece {
	int place;
	bool turned; // laid out the other way
};

struct chain {
	std::vector<piece> pieces;
	bool closed{false};

	road_busbay::next_piece<piece> operator()(piece const &At, bool const Atend) const {
		auto const count{static_cast<int>(pieces.size())};
		auto next{At.place + (Atend != At.turned ? 1 : -1)};
		if (closed)
			next = (next + count) % count;
		if (next < 0 || next >= count)
			return {};
		auto const &found{pieces[static_cast<std::size_t>(next)]};
		return {&found, (Atend != At.turned) == found.turned, 40.0};
	}
};

// at every place of the piece the edge is where the bay itself has it, on the same side of the road
void check_edge(road_busbay::span const &Span, road_busbay::place<piece> const &Place, bool const Ownturned) {
	auto const moved{road_busbay::moved(Span, Place.shift, Place.turned)};
	for (auto const along : {1.0, 12.0, 34.0, 39.0}) {
		auto const road_place{40.0 * Place.piece->place + (Place.piece->turned ? 40.0 - along : along)};
		auto const own_place{Ownturned ? 80.0 - road_place : road_place - 40.0};
		CAPTURE(road_place);
		CHECK(road_busbay::push({moved}, Place.piece->turned != Ownturned, along) == doctest::Approx(road_busbay::push({Span}, false, own_place)));
	}
}

}

TEST_CASE("road bus bay: a bay longer than its piece goes on along the pieces past both ends of it") {
	for (auto const ownturned : {false, true}) {
		for (auto const nextturned : {false, true}) {
			CAPTURE(ownturned);
			CAPTURE(nextturned);
			chain const road{{{0, nextturned}, {1, ownturned}, {2, nextturned}, {3, false}}};
			auto const &own{road.pieces[1]};
			auto item{bay(side::right, 20.f)};
			item.length = 100.f; // from -40 to 75 m of its piece
			auto const span{road_busbay::placed(item)};
			std::vector<road_busbay::place<piece>> places;
			auto before{-span.from};
			auto after{span.to() - 40.0};
			road_busbay::follow(own, 40.0, false, before, places, road);
			road_busbay::follow(own, 40.0, true, after, places, road);
			CHECK(before <= 0.0);
			CHECK(after <= 0.0);
			REQUIRE(places.size() == 2);
			for (auto const &place : places)
				check_edge(span, place, ownturned);
		}
	}
}

TEST_CASE("road bus bay: what lies past the end of the road is told, and a road closed into a ring is gone round once") {
	chain road{{{0, false}, {1, false}}};
	std::vector<road_busbay::place<piece>> places;
	auto excess{50.0};
	road_busbay::follow(road.pieces[0], 40.0, true, excess, places, road);
	CHECK(places.size() == 1);
	CHECK(excess == doctest::Approx(10.0));
	road.closed = true;
	places.clear();
	excess = 500.0;
	road_busbay::follow(road.pieces[0], 40.0, true, excess, places, road);
	CHECK(places.size() == 1);
	CHECK(excess == doctest::Approx(460.0));
}

TEST_CASE("road bus bay: the word which keeps the buses out is read and written, a bay without it is written as before") {
	auto written{bay(side::right, 40.f)};
	CHECK(road_busbay::format(written) == "right:40:10:20:5:3:2.5:none");
	written.stops = false;
	CHECK(road_busbay::format(written) == "right:40:10:20:5:3:2.5:none:nostop");
	entry read;
	REQUIRE(road_busbay::parse(road_busbay::format(written), read));
	CHECK(read == written);
	// a shelter which has the name of the word stays a shelter
	REQUIRE(road_busbay::parse("right:40:10:20:5:3:2.5:nostop", read));
	CHECK(read.shelter == "nostop");
	CHECK(read.stops);
	CHECK_FALSE(road_busbay::parse("right:40:10:20:5:3:2.5:none:stop", read));
}

namespace {

// 24 m in, 20 m along, 12 m out: from At - 34 to At + 22
entry usual(side const Side, float const At) {
	entry result;
	result.where = Side;
	result.at = At;
	return result;
}

}

TEST_CASE("road bus bay: a way leaves the outermost lane of its side, in the order of the traffic") {
	auto left{usual(side::left, 60.f)};
	std::swap(left.start, left.end);
	auto const ways{road_busbay::ways({usual(side::right, 60.f), left}, 2, 1, 120.0)};
	REQUIRE(ways.size() == 2);
	CHECK(ways[0].bay == 1);
	CHECK(ways[0].lane == 0);
	CHECK_FALSE(ways[0].along);
	CHECK(ways[0].stations == std::array{94.0, 70.0, 50.0, 38.0});
	CHECK(ways[1].bay == 0);
	CHECK(ways[1].lane == 1);
	CHECK(ways[1].along);
	CHECK(ways[1].stations == std::array{26.0, 50.0, 70.0, 82.0});
}

TEST_CASE("road bus bay: there's no way through a bay which is too small, off the piece, passed by or across from another") {
	auto const count = [](std::vector<entry> const &Entries, std::size_t const Lanes, int const Backward) { return road_busbay::ways(Entries, Lanes, Backward, 120.0).size(); };
	CHECK(count({usual(side::right, 60.f)}, 2, 1) == 1);
	auto changed{usual(side::right, 60.f)};
	changed.stops = false;
	CHECK(count({changed}, 2, 1) == 0);
	changed = usual(side::right, 60.f);
	changed.depth = 2.f;
	CHECK(count({changed}, 2, 1) == 0);
	changed = usual(side::right, 60.f);
	changed.length = 8.f;
	CHECK(count({changed}, 2, 1) == 0);
	changed = usual(side::right, 60.f);
	changed.end = 6.f;
	CHECK(count({changed}, 2, 1) == 0);
	CHECK(count({usual(side::right, 34.5f)}, 2, 1) == 0);
	CHECK(count({usual(side::right, 98.f)}, 2, 1) == 0);
	CHECK(count({usual(side::right, 60.f)}, 0, 0) == 0);
	// both bays beside the only lane: the bus can't be in two of them
	CHECK(count({usual(side::right, 60.f), usual(side::left, 62.f)}, 1, 0) == 1);
	// one bay after another: a bus can stop between them
	auto const first{usual(side::right, 60.f)};
	auto const taken{first.start + first.length + first.end};
	auto const after = [&first, taken](float const Left) { return road_busbay::ways({first, usual(side::right, 60.f + taken + Left)}, 2, 1, 300.0).size(); };
	CHECK(after(19.f) == 1);
	CHECK(after(21.f) == 2);
}

TEST_CASE("road bus bay: a bus stands for its time with the doors open, then waits for a gap") {
	road_busstop::service service;
	int const place{0};
	auto const *bus{reinterpret_cast<TDynamicObject const *>(&place)}; // only told apart from another
	road_busstop::sight sight;
	auto const run = [&service, &sight](double const Seconds) {
		for (int step = 0; step < static_cast<int>(Seconds * 10.0 + 0.5); ++step) {
			service.step(sight, 0.1);
		}
	};
	run(5.0);
	CHECK_FALSE(service.doors());
	sight.bus = bus;
	run(5.0);
	CHECK_FALSE(service.doors());
	// on its way to its place it's told to stop once it has to brake for it
	CHECK_FALSE(service.holds());
	sight.braking = true;
	run(0.1);
	CHECK(service.holds());
	sight.still = true;
	sight.placed = true;
	sight.gap = true;
	run(56.0);
	CHECK(service.doors());
	CHECK_FALSE(service.released());
	run(2.0);
	CHECK_FALSE(service.doors());
	CHECK_FALSE(service.released());
	run(1.8);
	CHECK_FALSE(service.released());
	run(0.6);
	CHECK(service.released());
	CHECK(service.lane() == road_busstop::traffic::stopped);
	// on its way out nobody comes by, and the next one waits for its own time
	int const next{0};
	sight = {reinterpret_cast<TDynamicObject const *>(&next), true, true, true, true, true, false};
	run(30.0);
	CHECK_FALSE(service.released());
	CHECK(service.lane() == road_busstop::traffic::stopped);
	sight.leaving = false;
	run(1.0);
	CHECK(service.lane() == road_busstop::traffic::free);
}

TEST_CASE("road bus bay: the traffic slows down for a bus which waits for long, and lets it in") {
	road_busstop::service service;
	int const place{0};
	auto const *bus{reinterpret_cast<TDynamicObject const *>(&place)}; // only told apart from another
	road_busstop::sight sight{bus, true, false, false, false, true, false};
	auto const run = [&service, &sight](double const Seconds) {
		for (int step = 0; step < static_cast<int>(Seconds * 10.0 + 0.5); ++step) {
			service.step(sight, 0.1);
		}
	};
	run(65.0);
	CHECK(service.lane() == road_busstop::traffic::free);
	run(5.0);
	CHECK(service.lane() == road_busstop::traffic::slowed);
	CHECK_FALSE(service.released());
	run(20.0);
	CHECK(service.lane() == road_busstop::traffic::stopped);
	CHECK_FALSE(service.released());
	sight.held = true;
	run(0.2);
	CHECK(service.released());
	// it doesn't go: the traffic isn't kept for it forever
	run(11.0);
	CHECK_FALSE(service.released());
	CHECK(service.lane() == road_busstop::traffic::free);
	CHECK_FALSE(service.stranded());
	// a gap there all the time doesn't close the lane again at once, and each next time it's longer until it does
	sight.gap = true;
	auto stopped{0};
	for (int idx = 0; idx < 6000; ++idx)
	{
		service.step(sight, 0.1);
		stopped += (service.lane() == road_busstop::traffic::stopped ? 1 : 0);
	}
	CHECK(service.stranded());
	CHECK(stopped > 0);
	CHECK(stopped < 6000 / 8);
}

TEST_CASE("road bus bay: a stop put back as it was goes on as the one it was taken from")
{
	int const place{0};
	auto const *bus{static_cast<TDynamicObject const *>(static_cast<void const *>(&place))}; // only told apart from another
	// a bus with no gap, let out later and never going: each phase, the pauses among them
	auto const seen = [bus](int const Step) { return road_busstop::sight{bus, true, false, Step > 950, false, true, false}; };
	for (auto const saved : {30, 400, 620, 700, 900, 960, 1100, 1500})
	{
		CAPTURE(saved);
		road_busstop::service first;
		for (int step = 0; step < saved; ++step)
			first.step(seen(step), 0.1);
		road_busstop::service second;
		second.restore(first.bus(), first.remembered());
		auto same{true};
		for (int step = saved; step < 3000; ++step)
		{
			first.step(seen(step), 0.1);
			second.step(seen(step), 0.1);
			same = same && first.doors() == second.doors() && first.holds() == second.holds() && first.released() == second.released() && first.lane() == second.lane() &&
			       first.stranded() == second.stranded() && first.remembered() == second.remembered();
		}
		CHECK(same);
	}
	// another bus in the bay than the one of the saved game has its own time
	int const other{0};
	road_busstop::service service;
	service.restore(bus, {.now = road_busstop::phase::standing, .stood = 59.0});
	service.step({static_cast<TDynamicObject const *>(static_cast<void const *>(&other)), true, true, false, false, true, false}, 0.1);
	CHECK(service.remembered().stood == 0.0);
}

TEST_CASE("road bus bay: a bay is made shorter for the buses on a short piece")
{
	road_busbay::entry const bay;
	CHECK(road_busbay::shortened(bay, 100.0) == bay);
	// the longest piece the road tool makes
	auto fitted{road_busbay::shortened(bay, 50.0)};
	CHECK(fitted.start + fitted.length + fitted.end < 48.0f);
	CHECK(fitted.length > 12.0f);
	fitted.at = 0.0f;
	fitted.at = road_busbay::kept_inside(fitted, 50.0);
	CHECK(road_busbay::ways({fitted}, 2, 1, 50.0).size() == 1);
	// there's no making it short enough for this one
	CHECK(road_busbay::shortened(bay, 30.0) == bay);
	CHECK(road_busbay::kept_inside(bay, 30.0) == bay.at);
}

TEST_CASE("road bus bay: a bus which has to stand short of its place moves up to it, unless it can't") {
	int const place{0};
	auto const *bus{reinterpret_cast<TDynamicObject const *>(&place)}; // only told apart from another
	road_busstop::service service;
	road_busstop::sight sight{bus, true, false, false, false, false, false};
	auto const run = [&service, &sight](double const Seconds) {
		for (int step = 0; step < static_cast<int>(Seconds * 10.0 + 0.5); ++step) {
			service.step(sight, 0.1);
		}
	};
	run(3.0);
	CHECK_FALSE(service.holds());
	CHECK_FALSE(service.doors());
	// it moves up, and the time to do so starts anew
	sight.still = false;
	run(1.0);
	sight.still = true;
	run(4.0);
	CHECK_FALSE(service.doors());
	// something keeps it there: it's served where it is
	run(2.0);
	CHECK(service.holds());
	CHECK(service.doors());
	// it leaves the bay for good, and nobody is held
	sight = {};
	run(0.1);
	CHECK_FALSE(service.holds());
	CHECK_FALSE(service.doors());
}
