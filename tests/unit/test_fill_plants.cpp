#include "stdafx.h"

#include "doctest.h"

#include "editor/editorFillPlants.hpp"

#include <map>
#include <optional>
#include <sstream>
#include <string>
#include <vector>

// the models of an area planted one by one (editor/editorFillPlants.cpp)

namespace
{

std::vector<fill_store::Plant> somePlants()
{
	return {{.number = 4, .model = 1, .turn = 0.25, .size = 0.5, .yaw = 90.0f, .scale = 1.25f}, {.number = 7, .yaw = 10.5f, .gone = true}, {.number = 8, .model = 2}};
}

} // namespace

TEST_CASE("fill plants: written and read")
{
	std::istringstream line{fill_store::WritePlants("verge3", somePlants())};
	auto const read{fill_store::ReadPlants(line)};
	CHECK(read.strip == "verge3");
	CHECK(read.plants == somePlants());

	std::istringstream cut{"verge3 5 4 1 0.25 0.5 90 1.25 0 7 0"};
	CHECK(fill_store::ReadPlants(cut).plants.size() == 1);
	std::istringstream none{""};
	CHECK(fill_store::ReadPlants(none).plants.empty());
}

TEST_CASE("fill plants: a new set of models leaves the plants there the ones they are")
{
	std::vector<std::string> templates{"bush a", "bush b", "bush c"};
	auto plants{somePlants()};
	fill_store::ChangeTemplates(templates, plants, {"tree a", "bush c"});
	// the new ones first, to be drawn from, then what the plants need besides
	CHECK(templates == std::vector<std::string>{"tree a", "bush c", "bush b"});
	CHECK(templates[plants[0].model] == "bush b");
	CHECK(templates[plants[2].model] == "bush c");
	fill_store::ChangeTemplates(templates, plants, {"tree b"});
	CHECK(templates == std::vector<std::string>{"tree b", "bush b", "bush c"});
	CHECK(templates[plants[0].model] == "bush b");
	CHECK(templates[plants[2].model] == "bush c");
	plants.clear();
	fill_store::ChangeTemplates(templates, plants, {"tree b"});
	CHECK(templates.size() == 1);
}

TEST_CASE("fill plants: those moved, turned, scaled or removed by hand are told from the others")
{
	std::vector<fill_store::Plant> plants;
	std::vector<glm::dvec3> outline;
	std::map<std::size_t, fill_store::Pose> standing;
	for (std::size_t i = 0; i < 7; ++i)
	{
		plants.push_back({.number = i, .yaw = 359.9f, .scale = 1.5f});
		outline.emplace_back(10.0 * static_cast<double>(i), 0.0, 5.0);
		standing[i] = {outline.back(), {0.0f, 359.9f, 0.0f}, glm::vec3{1.5f}};
	}
	standing[0].angles.y = -0.1f; // the same turn told another way
	standing[1].position.x += 1.0;
	standing[2].angles.y = 20.0f;
	standing[3].scale.x = 1.0f;
	standing[4].angles.x = 5.0f;
	standing.erase(5);
	auto const pose = [&standing](std::size_t const number) {
		auto const there{standing.find(number)};
		return there != standing.end() ? std::optional{there->second} : std::nullopt;
	};
	auto const left{fill_store::ChangedByHand(outline, plants, true, pose)};
	REQUIRE(left.plants.size() == 5);
	for (std::size_t i = 0; i < left.plants.size(); ++i)
	{
		CHECK(left.plants[i].number == i + 1);
		CHECK(left.outline[i] == outline[i + 1]);
		CHECK(left.plants[i].gone == (i + 1 == 5));
	}
}
