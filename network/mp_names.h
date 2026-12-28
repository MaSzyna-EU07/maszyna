/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/


// the names the vehicles of the scenery go by between the games of a session. the names of a scenery aren't enough: it may have the same
// one in several trains, and vehicles without any

#pragma once

#include <cstdint>
#include <string>
#include <unordered_map>
#include <vector>

class TDynamicObject;

namespace network
{

struct SceneryVehicle
{
	TDynamicObject *vehicle{nullptr};
	std::string name; // as it's sent, in UTF-8
	std::uint64_t order{0}; // of its statement in the scenery, the same in every game
};

// a name only one vehicle has stays as it is; the others get their number among those of the name, in the order of the scenery
class SceneryNames
{
public:
	void Read(std::vector<SceneryVehicle> vehicles);
	void Clear();
	bool Empty() const { return byName.empty(); }
	// empty for a vehicle which wasn't in the scenery
	std::string NameOf(TDynamicObject const *vehicle) const;
	// null when there's none
	TDynamicObject *Find(std::string const &name) const;

private:
	void give(TDynamicObject *vehicle, std::string const &name);

	std::unordered_map<std::string, TDynamicObject *> byName;
	std::unordered_map<TDynamicObject const *, std::string> names;
};

} // namespace network
