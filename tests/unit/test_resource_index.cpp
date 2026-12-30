#include "stdafx.h"
#include "doctest.h"

// the textures and the materials found again by their names and traits (model/resourceindex.h)

#include "model/resourceindex.h"

TEST_CASE("resource index: a file asked for with other traits isn't the one made before")
{
	resource_index index;
	index.add("textures/rails", "", 1);
	index.add("textures/rails", "s", 2);
	index.add("textures/rails", "st", 3);
	CHECK(index.find("textures/rails", "") == 1u);
	CHECK(index.find("textures/rails", "s") == 2u);
	CHECK(index.find("textures/rails", "st") == 3u);
	CHECK_FALSE(index.find("textures/rails", "t").has_value());
	CHECK_FALSE(index.find("textures/road", "s").has_value());
}

TEST_CASE("resource index: the same traits in another order, or given twice, are the same")
{
	resource_index index;
	index.add("textures/rails", "ts", 3);
	CHECK(index.find("textures/rails", "st") == 3u);
	CHECK(index.find("textures/rails", "sts") == 3u);
	// the first one made stays
	index.add("textures/rails", "st", 4);
	CHECK(index.find("textures/rails", "ts") == 3u);
}

TEST_CASE("resource index: the traits in a name")
{
	CHECK(resource_index::traits("rails").empty());
	CHECK(resource_index::traits("rails:").empty());
	CHECK(resource_index::traits("tor/rails.dds:st") == "st");
	CHECK(resource_index::traits("tor/rails:r") == "r");
}
