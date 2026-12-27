#include "stdafx.h"
#include "doctest.h"

#include "model/smokesource.h"

// the submodels smoke comes from, told by their names: TSubModel::find_smoke_sources() used to miss the names with capitals, which
// TSubModel::is_emitter() took for sources

TEST_CASE("smoke source: the name in any case") {
	CHECK(NamesSmokeSource("smokesource_chimney"));
	CHECK(NamesSmokeSource("SmokeSource_Chimney"));
	CHECK(NamesSmokeSource("SMOKESOURCE_1"));
}

TEST_CASE("smoke source: the name begins with it") {
	CHECK_FALSE(NamesSmokeSource(""));
	CHECK_FALSE(NamesSmokeSource("smokesource"));
	CHECK_FALSE(NamesSmokeSource("chimney_smokesource_1"));
	CHECK_FALSE(NamesSmokeSource("Smoke_Source_1"));
}
