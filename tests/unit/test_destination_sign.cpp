#include "stdafx.h"
#include "doctest.h"

#include "vehicle/destinationsign.h"

// the kinds of the destination signs of vehicles (eu07/maszyna#638)

using namespace destination_sign;

TEST_CASE("destination sign: the kind given in the .mmd") {
	CHECK(electronic_from("electronic") == std::optional<bool>{true});
	CHECK(electronic_from("printed") == std::optional<bool>{false});
	// any other word leaves the kind to the light of the submodel
	CHECK_FALSE(electronic_from("lcd").has_value());
	CHECK_FALSE(electronic_from("").has_value());
}

TEST_CASE("destination sign: an electronic one goes blank without power, a printed one doesn't") {
	CHECK(shows_destination(true, true, true));
	CHECK_FALSE(shows_destination(true, false, true));
	// a carriage without an engine, left on a siding
	CHECK_FALSE(shows_destination(true, true, false));
	CHECK(shows_destination(false, true, true));
	CHECK(shows_destination(false, false, true));
	CHECK(shows_destination(false, false, false));
}
