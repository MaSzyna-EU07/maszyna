#include "stdafx.h"
#include "doctest.h"
#include "editor/editorDownload.hpp"

#include <algorithm>
#include <vector>

namespace {

using namespace editor_download;

std::vector<square> grid(int const Side) {
	std::vector<square> result;
	for (int y = 0; y < Side; ++y)
		for (int x = 0; x < Side; ++x)
			result.emplace_back(x, y);
	return result;
}

void fail(queue &Queue, ticket const &Ticket, double const Now) {
	for (auto const &key : Ticket.squares)
		Queue.report(Ticket, key, outcome::failed, Now, "WinHTTP error 12002");
	Queue.request_failed(Ticket, Now);
}

} // namespace

TEST_CASE("download area: blocks of the grid, the nearest to the camera first") {
	queue squares;
	squares.set(grid(4));
	auto const first{squares.take({3, 3}, 2, 0.0)};
	CHECK(first.squares == std::vector<square>{{2, 2}, {3, 2}, {2, 3}, {3, 3}});
	// the camera moved meanwhile: the next one is near it now
	CHECK(squares.take({0, 0}, 2, 0.0).squares == std::vector<square>{{0, 0}, {1, 0}, {0, 1}, {1, 1}});
	CHECK(squares.state(0.0).running == 8);
	CHECK(squares.state(0.0).total == 16);
}

TEST_CASE("download area: blocks lie on the grid west and south of its origin too") {
	CHECK(queue::block_of({-1, -4}, 4) == square{-4, -4});
	CHECK(queue::block_of({-5, 3}, 4) == square{-8, 0});
	CHECK(queue::block_of({7, 8}, 4) == square{4, 8});
}

TEST_CASE("download area: another area drawn, what was fetched for the one before doesn't count") {
	queue squares;
	squares.set(grid(2));
	auto const old{squares.take({0, 0}, 2, 0.0)};
	squares.set({{0, 0}, {9, 9}});
	CHECK(old.generation != squares.generation());
	squares.report(old, {0, 0}, outcome::stored, 1.0);
	fail(squares, old, 1.0);
	auto const state{squares.state(1.0)};
	CHECK(state.total == 2);
	CHECK(state.stored == 0);
	CHECK(state.failed == 0);
	CHECK(state.error.empty());
	CHECK(squares.ready(1.0));
}

TEST_CASE("download area: no area, nothing to fetch") {
	queue squares;
	squares.set(grid(2));
	squares.set({});
	CHECK_FALSE(squares.ready(0.0));
	CHECK(squares.take({0, 0}, 2, 0.0).squares.empty());
}

TEST_CASE("download area: a square which failed is asked for again by itself, alone and later each time") {
	queue squares;
	squares.set(grid(2));
	auto const block{squares.take({0, 0}, 2, 0.0)};
	fail(squares, block, 0.0);
	CHECK(squares.state(0.0).failed == 4);
	CHECK(squares.state(0.0).error == "WinHTTP error 12002");
	CHECK(squares.state(10.0).retry_in == doctest::Approx(20.0));
	CHECK_FALSE(squares.ready(29.0));
	REQUIRE(squares.ready(30.0));
	auto const alone{squares.take({0, 0}, 2, 30.0)};
	REQUIRE(alone.squares.size() == 1);
	squares.report(alone, alone.squares.front(), outcome::failed, 30.0, "HTTP 500");
	// the other three are due already, this one in 60 s
	for (int i = 0; i < 3; ++i) {
		auto const next{squares.take({0, 0}, 2, 31.0)};
		REQUIRE(next.squares.size() == 1);
		squares.report(next, next.squares.front(), outcome::stored, 31.0);
	}
	CHECK_FALSE(squares.ready(89.0));
	CHECK(squares.ready(90.0));
	CHECK(squares.state(89.0).stored == 3);
}

TEST_CASE("download area: trying again at once") {
	queue squares;
	squares.set(grid(2));
	fail(squares, squares.take({0, 0}, 2, 0.0), 0.0);
	squares.retry();
	CHECK(squares.state(0.0).failed == 0);
	CHECK(squares.take({0, 0}, 2, 0.0).squares.size() == 4);
}

TEST_CASE("download area: a service which doesn't answer is left alone for a while") {
	queue squares;
	squares.set(grid(8));
	for (int i = 0; i < queue::failures_to_hold; ++i) {
		CHECK(squares.ready(0.0));
		fail(squares, squares.take({0, 0}, 2, 0.0), 0.0);
	}
	CHECK_FALSE(squares.ready(0.0));
	auto const state{squares.state(15.0)};
	CHECK(state.held);
	CHECK(state.retry_in == doctest::Approx(45.0));
	CHECK(squares.ready(60.0));
	// the button of the user doesn't wait
	squares.retry();
	CHECK(squares.ready(15.0));
}

TEST_CASE("download area: something which came clears the error") {
	queue squares;
	squares.set(grid(2));
	auto const block{squares.take({0, 0}, 2, 0.0)};
	squares.report(block, {0, 0}, outcome::failed, 0.0, "HTTP 500");
	squares.report(block, {1, 0}, outcome::stored, 0.0);
	squares.report(block, {0, 1}, outcome::nothing, 0.0);
	squares.report(block, {1, 1}, outcome::stored, 0.0);
	auto const state{squares.state(0.0)};
	CHECK(state.error.empty());
	CHECK(state.stored == 3);
	CHECK(state.nothing == 1);
	CHECK(state.failed == 1);
	CHECK(squares.failed() == std::vector<square>{{0, 0}});
}

TEST_CASE("download area: a tile which came around the camera counts and isn't asked for again") {
	queue squares;
	squares.set(grid(2));
	squares.found({0, 0});
	squares.found({9, 9});
	CHECK(squares.state(0.0).stored == 1);
	CHECK(squares.take({0, 0}, 2, 0.0).squares.size() == 3);
	squares.found({1, 1}); // on its way: told by the one fetching it
	CHECK(squares.state(0.0).stored == 1);
}

TEST_CASE("download area: grown, it keeps what's known of the squares there were") {
	queue squares;
	squares.set({{0, 0}, {1, 0}, {5, 5}});
	auto const first{squares.take({0, 0}, 1, 0.0)};
	squares.report(first, {0, 0}, outcome::failed, 0.0, "HTTP 503");
	squares.report(squares.take({1, 0}, 1, 0.0), {1, 0}, outcome::stored, 0.0);
	auto const running{squares.take({5, 5}, 1, 0.0)};
	REQUIRE(running.squares.size() == 1);
	squares.resize({{0, 0}, {1, 0}, {5, 5}, {6, 5}});
	auto const state{squares.state(1.0)};
	CHECK(state.total == 4);
	CHECK(state.stored == 1);
	CHECK(state.failed == 1);
	CHECK(state.running == 0);
	// what was on its way is given up and asked for again, the one which failed waits for its time
	squares.report(running, {5, 5}, outcome::stored, 1.0);
	CHECK(squares.state(1.0).stored == 1);
	CHECK(squares.take({5, 5}, 1, 1.0).squares == std::vector<square>{{5, 5}});
	CHECK(squares.take({5, 5}, 1, 1.0).squares == std::vector<square>{{6, 5}});
	CHECK_FALSE(squares.ready(queue::first_wait - 1.0));
	CHECK(squares.ready(queue::first_wait + 1.0));
	// an area elsewhere begins anew
	squares.resize({{20, 20}});
	CHECK(squares.state(1.0).failed == 0);
	CHECK(squares.ready(1.0));
}

TEST_CASE("download area: what the user is told") {
	progress some;
	some.total = 4;
	some.stored = 1;
	CHECK(condition_of({false, true, true, true}, some) == condition::no_client);
	CHECK(condition_of({true, false, false, false}, some) == condition::switched_off);
	CHECK(condition_of({true, true, false, false}, {}) == condition::no_place);
	CHECK(condition_of({true, true, true, false}, {}) == condition::no_area);
	CHECK(condition_of({}, {}) == condition::outside);
	CHECK(condition_of({}, some) == condition::downloading);
	some.failed = 3;
	CHECK(condition_of({}, some) == condition::retrying);
	some.held = true;
	CHECK(condition_of({}, some) == condition::held);
	some.stored = 4;
	CHECK(condition_of({}, some) == condition::complete);
}

TEST_CASE("download area: why a request failed") {
	CHECK(fault_of("") == fault::none);
	CHECK(fault_of("WinHTTP error 12002") == fault::timeout);
	CHECK(fault_of("Timeout was reached") == fault::timeout);
	CHECK(fault_of("WinHTTP error 12007") == fault::connection);
	CHECK(fault_of("Could not resolve hostname") == fault::connection);
	CHECK(fault_of(not_written) == fault::disk);
	CHECK(fault_of("HTTP 503") == fault::service);
	CHECK(fault_of("unexpected response: <ServiceException>") == fault::service);
}
