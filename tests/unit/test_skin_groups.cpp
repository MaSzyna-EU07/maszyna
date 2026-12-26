#include "stdafx.h"
#include "doctest.h"
#include "launcher/textures_scanner.h"

#include <algorithm>
#include <filesystem>
#include <format>
#include <functional>
#include <memory>
#include <vector>

// the vehicles of a texture group (launcher/textures_scanner.h), whose skins the picker of the launcher lists one vehicle after another

TEST_CASE("the vehicles of a texture group go by their paths, wherever in memory they are")
{
	std::vector<std::shared_ptr<ui::vehicle_desc>> vehicles(8);
	std::ranges::generate(vehicles, [] { return std::make_shared<ui::vehicle_desc>(); });
	// the paths the other way round than the addresses
	std::ranges::sort(vehicles, std::greater{}, [](auto const &Vehicle) { return Vehicle.get(); });
	for (std::size_t i = 0; i < vehicles.size(); ++i)
		vehicles[i]->path = std::format("pkp/wagon{}", i);

	ui::vehicles_bank bank;
	auto &group{bank.group_map["wagon"]};
	// a vehicle comes once for each of its skins
	group.insert(vehicles.begin(), vehicles.end());
	group.insert(vehicles.begin(), vehicles.end());

	std::vector<std::filesystem::path> paths;
	for (auto const &vehicle : group)
		paths.push_back(vehicle->path);

	CHECK(paths.size() == vehicles.size());
	CHECK(std::ranges::is_sorted(paths));
}
