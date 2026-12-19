#include "stdafx.h"
#include "doctest.h"

// the defaults of the keys of the world format (utilities/Globals.h): world.terrain on since #772, which the scenario tests set
// explicitly on and off (the *_terrain_on and *_terrain_off cases), as the runs of the unit tests in the CI load no scenery

#include "utilities/Globals.h"

#include <memory>

TEST_CASE("world format: world.binary and world.terrain are on by default, the height layer and the source packages off") {
	auto const settings{std::make_unique<global_settings>()};
	CHECK(settings->world_binary);
	CHECK(settings->world_terrain);
	CHECK_FALSE(settings->world_terrain_heights);
	CHECK_FALSE(settings->world_source);
}
