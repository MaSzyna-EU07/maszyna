// a command deletes only the models which one put in

#include "stdafx.h"
#include "doctest.h"

#include "input/commandmodels.h"

TEST_CASE("command models: a model of the scenery isn't taken out by a command")
{
	int scenery{0};
	int obstacle{0};
	command_models<int> models;
	CHECK(models.take_out("house", &scenery) == nullptr);
	models.put_in("obstacle", &obstacle);
	CHECK(models.take_out("house", &scenery) == nullptr);
	CHECK(models.take_out("", &scenery) == nullptr);
	CHECK(models.take_out("obstacle", &obstacle) == &obstacle);
	// once
	CHECK(models.take_out("obstacle", &obstacle) == nullptr);
}

TEST_CASE("command models: a name which leads to another model by now, or to none, takes out nothing")
{
	int obstacle{0};
	int other{0};
	command_models<int> models;
	models.put_in("obstacle", &obstacle);
	CHECK(models.take_out("obstacle", &other) == nullptr);
	// the entry is gone with it
	CHECK(models.take_out("obstacle", &obstacle) == nullptr);
	models.put_in("obstacle", &obstacle);
	CHECK(models.take_out("obstacle", nullptr) == nullptr);
	// put in again under the same name
	models.put_in("obstacle", &obstacle);
	models.put_in("obstacle", &other);
	CHECK(models.take_out("obstacle", &other) == &other);
}
