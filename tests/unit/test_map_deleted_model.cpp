#include "stdafx.h"
#include "doctest.h"

#include "model/AnimModel.h"
#include "scene/scenenode.h"
#include "widgets/map_objects.h"

#include <memory>
#include <vector>

// a model deleted in the editor (state_manager::delete_model()) leaves the semaphores of the map: pointing at the semaphore on the map
// reads the names and the lights of its models, and read the memory of the deleted one

TEST_CASE("map: a deleted model leaves the semaphore it was a part of, the others stay") {
	TAnimModel const mast{scene::node_data{}};
	TAnimModel head{scene::node_data{}};
	TAnimModel shield{scene::node_data{}};
	TAnimModel other{scene::node_data{}};
	auto const signal{std::make_shared<map::semaphore>()};
	signal->models = {&head, &shield};
	auto const second{std::make_shared<map::semaphore>()};
	second->models = {&other, &head};
	map::objects objects;
	objects.entries = {signal, std::make_shared<map::launcher>(), second};

	objects.forget(&head);
	CHECK(signal->models == std::vector<TAnimModel *>{&shield});
	CHECK(second->models == std::vector<TAnimModel *>{&other});
	CHECK(objects.entries.size() == 3);

	// a model of no semaphore changes nothing
	objects.forget(&mast);
	CHECK(signal->models.size() == 1);
	CHECK(second->models.size() == 1);
}
