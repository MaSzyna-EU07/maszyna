/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "simulation/keptmodels.h"

#include <algorithm>
#include <functional>
#include <unordered_map>
#include <unordered_set>

#include "utilities/transparenthash.h"

namespace simulation::kept_models {

namespace {

struct store {
	std::unordered_set<std::string, transparent_string_hash, std::equal_to<>> expected;
	std::unordered_map<std::string, State, transparent_string_hash, std::equal_to<>> kept;
};

store &theStore() {
	static store models;
	return models;
}

State::Pose &poseOf(std::vector<State::Pose> &Poses, std::string_view const Part) {
	if (auto const found{std::ranges::find(Poses, Part, &State::Pose::part)}; found != Poses.end())
		return *found;
	return Poses.emplace_back(std::string{Part});
}

} // namespace

void State::Light(std::size_t const Index, float const Value) {
	if (lights.size() <= Index)
		lights.resize(Index + 1);
	lights[Index] = Value;
}

void State::Rotate(std::string_view const Part, glm::vec3 const &Angles) {
	auto &pose{poseOf(poses, Part)};
	pose.angles = Angles;
	pose.kinds |= 1;
}

void State::Translate(std::string_view const Part, glm::dvec3 const &Shift) {
	auto &pose{poseOf(poses, Part)};
	pose.shift = Shift;
	pose.kinds |= 2;
}

void State::Skin(int const Index, int const Material) {
	if (Index >= 1 && Index <= static_cast<int>(skins.size()))
		skins[static_cast<std::size_t>(Index - 1)] = Material;
}

void Expect(std::string_view const Name) {
	theStore().expected.emplace(Name);
}

void Unexpect(std::string_view const Name) {
	auto &expected{theStore().expected};
	if (auto const found{expected.find(Name)}; found != expected.end())
		expected.erase(found);
}

bool Expected(std::string_view const Name) {
	auto const &expected{theStore().expected};
	return false == expected.empty() && expected.contains(Name);
}

State &For(std::string_view const Name) {
	auto &kept{theStore().kept};
	if (auto const found{kept.find(Name)}; found != kept.end())
		return found->second;
	return kept.emplace(std::string{Name}, State{}).first->second;
}

State const *Of(std::string_view const Name) {
	auto const &kept{theStore().kept};
	auto const found{kept.find(Name)};
	return found == kept.end() ? nullptr : &found->second;
}

void Clear() {
	theStore() = {};
}

std::optional<State> Take(std::string_view const Name) {
	auto &kept{theStore().kept};
	auto const found{kept.find(Name)};
	if (found == kept.end())
		return std::nullopt;
	auto state{std::move(found->second)};
	kept.erase(found);
	return state;
}

} // namespace simulation::kept_models
