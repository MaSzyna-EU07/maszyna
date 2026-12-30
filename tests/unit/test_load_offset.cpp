#include "stdafx.h"
#include "doctest.h"
#include "vehicle.h"

#include "vehicle/loadoffset.h"

// how far the model of a load is moved by its amount (LoadMinOffset), and that the next kind of load doesn't get the offset of the
// one before (eu07/maszyna#684): the planks loaded after the coal lay up to a metre too low in the 401zl

using test::definition;
using test::vehicle;

namespace {

// coal, moved a metre down when there's next to none of it, and planks, not moved
definition two_loads() {
	return definition::load("wagon").set("Load", "MaxLoad", 60).set("Load", "LoadAccepted", "coal,planks").set("Load", "LoadMinOffset", "-1.0,0");
}

float offset_of(vehicle &Vehicle) {
	return load_offset(Vehicle.physics());
}

} // namespace

TEST_CASE("load offset: the less of a load, the more it's moved") {
	vehicle wagon{two_loads()};
	REQUIRE(wagon->MaxLoad() > 0.f);
	REQUIRE(wagon->AssignLoad("coal", wagon->MaxLoad()));
	CHECK(offset_of(wagon) == doctest::Approx(0.f));
	wagon->SetLoadAmount(0.25f * wagon->MaxLoad());
	CHECK(offset_of(wagon) == doctest::Approx(-0.75f));
	wagon->SetLoadAmount(0.f);
	CHECK(offset_of(wagon) == doctest::Approx(-1.f));
	// overloaded, it goes no higher than a full load
	wagon->SetLoadAmount(1.5f * wagon->MaxLoad());
	CHECK(offset_of(wagon) == doctest::Approx(0.f));
}

TEST_CASE("load offset: a load without one isn't moved, whatever the vehicle carried before") {
	vehicle wagon{two_loads()};
	REQUIRE(wagon->AssignLoad("coal", 0.1f * wagon->MaxLoad()));
	REQUIRE(offset_of(wagon) == doctest::Approx(-0.9f));
	REQUIRE(wagon->AssignLoad(""));
	CHECK(offset_of(wagon) == 0.f);
	REQUIRE(wagon->AssignLoad("planks", 0.1f * wagon->MaxLoad()));
	CHECK(offset_of(wagon) == 0.f);
}
