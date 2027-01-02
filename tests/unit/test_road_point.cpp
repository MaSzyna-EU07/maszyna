#include "stdafx.h"
#include "doctest.h"
#include "utilities/Globals.h"
#include "world/RoadPoint.h"
#include <algorithm>
#include <ranges>
#include <vector>

// the faults of the points of the road traffic which each step of the simulation finds again (world/RoadPoint.h)

TEST_CASE("a spawn point with no lane: told once, not in each step of the simulation, and again once it's tied to the lanes anew") {
	// conditions: a spawn point no lane is under
	FaultReport noLane;
	// action: a second of the simulation, each step of which finds the fault again
	int told{0};
	for (int step = 0; step < 50; ++step) {
		if (noLane.Due()) {
			++told;
		}
	}
	// outcome: one line of the log, not fifty
	CHECK(told == 1);
	// the point tied to the lanes anew (the roads changed) and still with none under it tells it once more
	noLane.Reset();
	CHECK(noLane.Due());
	CHECK_FALSE(noLane.Due());
}

TEST_CASE("a spawn point draws the same numbers as its scenery loads again, and goes on with the ones which were to come") {
	auto const seed{Global.random_seed};
	Global.random_seed = 4242;
	auto const take = [](SpawnDraws &Draws, std::string_view const Name) {
		std::vector<double> numbers;
		for (int count = 0; count < 200; ++count) {
			numbers.emplace_back(Draws.Next(Name, 10.0));
		}
		return numbers;
	};
	SpawnDraws first;
	auto const numbers{take(first, "spawn_5")};
	CHECK(std::ranges::all_of(numbers, [](double const Number) { return Number >= 0.0 && Number < 10.0; }));
	// all over the span, not in a part of it
	for (int part = 0; part < 10; ++part) {
		CHECK(std::ranges::any_of(numbers, [part](double const Number) { return static_cast<int>(Number) == part; }));
	}
	// the scenery loaded again
	SpawnDraws again;
	CHECK(take(again, "spawn_5") == numbers);
	// a saved game: the numbers from the hundredth one on
	SpawnDraws saved;
	saved.Resume(100);
	auto const rest{take(saved, "spawn_5")};
	CHECK(std::ranges::equal(rest | std::views::take(100), numbers | std::views::drop(100)));
	CHECK(saved.Taken() == 300);
	// another point, and another game
	SpawnDraws other;
	CHECK(take(other, "spawn_6") != numbers);
	Global.random_seed = 4243;
	SpawnDraws anew;
	CHECK(take(anew, "spawn_5") != numbers);
	Global.random_seed = seed;
}
