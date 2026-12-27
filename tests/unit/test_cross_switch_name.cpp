#include "stdafx.h"
#include "doctest.h"

#include "scene/crossswitchname.h"

#include <cstddef>
#include <string_view>

// the events set off by the event of a cross switch (zw5ac and the like), which tell the map how the four tracks of the switch lie.
// one with a name shorter than that of the switch used to throw out of std::string::substr at the end of the load

namespace {

void checkThrow(std::string_view const Event, std::string_view const Switch, std::size_t const Part, char const State) {
	CAPTURE(Event);
	auto const thrown{scene::throw_of(Event, Switch)};
	REQUIRE(thrown.has_value());
	CHECK(thrown->part == Part);
	CHECK(thrown->state == State);
}

} // namespace

TEST_CASE("cross switch: the letter past the name of the switch is the track, the digit is its state") {
	checkThrow("zw5a0", "zw5", 0, '0');
	checkThrow("zw5b1", "zw5", 1, '1');
	checkThrow("zw5_c0", "zw5", 2, '0');
	checkThrow("zw5:d1", "zw5", 3, '1');
}

TEST_CASE("cross switch: the last letter and the last digit count") {
	checkThrow("zw5ab", "zw5", 1, '1');
	checkThrow("zw5a10", "zw5", 0, '0');
	checkThrow("zw5a01", "zw5", 0, '1');
}

TEST_CASE("cross switch: with no letter it is the last track, with no digit the state 1") {
	checkThrow("zw5+", "zw5", 3, '1');
	checkThrow("zw5", "zw5", 3, '1');
}

TEST_CASE("cross switch: an event with a name shorter than that of the switch isn't a throw of it") {
	CHECK_FALSE(scene::throw_of("zw", "zw5").has_value());
	CHECK_FALSE(scene::throw_of("", "zw5").has_value());
	CHECK_FALSE(scene::throw_of("signal", "station_zw5").has_value());
}

TEST_CASE("cross switch: an event with more than four characters past the name isn't a throw either") {
	checkThrow("zw5__a0", "zw5", 0, '0');
	CHECK_FALSE(scene::throw_of("zw5___a0", "zw5").has_value());
}
