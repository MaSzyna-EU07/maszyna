/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/


#include "stdafx.h"
#include "network/mp_names.h"

#include <algorithm>
#include <format>
#include <utility>

namespace network
{

void SceneryNames::Read(std::vector<SceneryVehicle> vehicles)
{
	Clear();
	std::ranges::stable_sort(vehicles, {}, &SceneryVehicle::order);
	std::unordered_map<std::string, int> count;
	for (auto &vehicle : vehicles)
	{
		if (vehicle.name.empty())
		{
			vehicle.name = "none"; // as the scenery writes it
		}
		++count[vehicle.name];
	}
	auto const isOwn{[&count](SceneryVehicle const &vehicle) { return vehicle.name != "none" && count.at(vehicle.name) == 1; }};
	// first, so that a number given below doesn't make a name one of them has
	for (auto const &vehicle : vehicles)
	{
		if (isOwn(vehicle))
		{
			give(vehicle.vehicle, vehicle.name);
		}
	}
	std::unordered_map<std::string, int> given;
	for (auto const &vehicle : vehicles)
	{
		if (isOwn(vehicle))
		{
			continue;
		}
		auto name{std::format("{}#{}", vehicle.name, ++given[vehicle.name])};
		while (byName.contains(name))
		{
			name += '#';
		}
		give(vehicle.vehicle, name);
	}
}

void SceneryNames::give(TDynamicObject *vehicle, std::string const &name)
{
	byName.try_emplace(name, vehicle);
	names.try_emplace(vehicle, name);
}

void SceneryNames::Clear()
{
	byName.clear();
	names.clear();
}

std::string SceneryNames::NameOf(TDynamicObject const *vehicle) const
{
	auto const found{names.find(vehicle)};
	return found != names.end() ? found->second : std::string{};
}

TDynamicObject *SceneryNames::Find(std::string const &name) const
{
	auto const found{byName.find(name)};
	return found != byName.end() ? found->second : nullptr;
}

} // namespace network
