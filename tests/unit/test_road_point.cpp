#include "stdafx.h"
#include "doctest.h"
#include "world/RoadPoint.h"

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
