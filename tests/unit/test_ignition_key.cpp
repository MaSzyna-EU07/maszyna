#include "stdafx.h"
#include "doctest.h"

#include "vehicle/ignitionkey.h"

using ignition_key::follow;
using ignition_key::holds_starter;
using ignition_key::position;

TEST_CASE("ignition key: turned by itself it follows the engine and never holds the starter") {
	auto key{follow(position{}, false)};
	CHECK_FALSE(key.turned);
	key = follow(key, true);
	CHECK(key.turned);
	CHECK_FALSE(holds_starter(key));
	key = follow(key, true);
	CHECK(key.turned);
	CHECK_FALSE(holds_starter(key));
	// the engine stopped by something else than the stop button
	key = follow(key, false);
	CHECK_FALSE(key.turned);
	CHECK_FALSE(holds_starter(key));
}

TEST_CASE("ignition key: held by the player it holds the starter, whatever the engine does") {
	position key{true, false};
	for (auto const engineatwork : {false, true, false}) {
		key = follow(key, engineatwork);
		CHECK(key.turned);
		CHECK(holds_starter(key));
	}
	// let go with the engine at work, it shows the engine
	key = follow(position{}, true);
	CHECK(key.turned);
	CHECK_FALSE(holds_starter(key));
}
