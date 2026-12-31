/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "simulation/simulationsnapshotmodel.h"

#include <algorithm>
#include <cmath>
#include <format>
#include <span>

namespace simulation::snapshot {

namespace {

// the most degrees a part is turned by: its whole turns are taken off one by one (TAnimContainer::UpdateModel())
constexpr double most_degrees{1e9};
constexpr std::size_t motion_numbers{15};
// the most metres a traverser is shifted by along an axis, and the fastest a track is run over [km/h]
constexpr double most_shift{1e5};
constexpr double most_velocity{1e6};

std::string motion_text(part_motion const &Motion)
{
	return numbers_text(std::array<double, motion_numbers>{
	    static_cast<double>(Motion.kinds), Motion.angles.x, Motion.angles.y, Motion.angles.z, Motion.angles_to.x, Motion.angles_to.y, Motion.angles_to.z, Motion.turn_speed,
	    Motion.shift.x, Motion.shift.y, Motion.shift.z, Motion.shift_to.x, Motion.shift_to.y, Motion.shift_to.z, Motion.shift_speed});
}

glm::dvec3 vector_at(std::span<double const> const Numbers, std::size_t const Index)
{
	return {Numbers[Index], Numbers[Index + 1], Numbers[Index + 2]};
}

std::optional<part_motion> read_motion(std::string const &Text)
{
	auto const numbers{text_numbers(Text)};
	if (numbers.size() != motion_numbers || false == std::ranges::all_of(numbers, [](double const Number) { return std::isfinite(Number); }))
		return std::nullopt;
	auto const kinds{whole_number(numbers[0], 0, 3)};
	if (auto const angles{std::span{numbers}.subspan(1, 6)}; false == kinds.has_value() || std::ranges::any_of(angles, [](double const Angle) { return std::abs(Angle) > most_degrees; }))
		return std::nullopt;
	return part_motion{*kinds, glm::vec3{vector_at(numbers, 1)}, glm::vec3{vector_at(numbers, 4)}, numbers[7], vector_at(numbers, 8), vector_at(numbers, 11), numbers[14]};
}

} // namespace

bool model_state::empty() const
{
	return parts.empty() && std::ranges::none_of(skins, [](auto const &Skin) { return Skin.has_value(); });
}

void set_model_state(record &Entry, model_state const &State)
{
	if (false == State.parts.empty())
		Entry.set("parts", State.parts.size());
	for (std::size_t index{0}; index < State.parts.size(); ++index)
	{
		Entry.set(std::format("part{}", index), State.parts[index].name);
		Entry.set(std::format("part{}motion", index), motion_text(State.parts[index].motion));
	}
	for (std::size_t skin{0}; skin < State.skins.size(); ++skin)
	{
		if (State.skins[skin].has_value())
			Entry.set(std::format("skin{}", skin + 1), *State.skins[skin]);
	}
}

model_state read_model_state(record const &Entry)
{
	model_state state;
	auto const parts{read_count(Entry, "parts").value_or(0)};
	for (std::size_t index{0}; index < parts; ++index)
	{
		auto const key{std::format("part{}", index)};
		auto name{Entry.text(key)};
		auto const motion{read_motion(Entry.text(key + "motion"))};
		if (name.empty() || false == motion.has_value())
		{
			Entry.refuse(key, "the part has no name or its motion can't be read");
			continue;
		}
		state.parts.emplace_back(std::move(name), *motion);
	}
	for (std::size_t skin{0}; skin < state.skins.size(); ++skin)
	{
		if (auto const *name{Entry.find(std::format("skin{}", skin + 1))}; name != nullptr)
			state.skins[skin] = *name;
	}
	return state;
}

void set_turntable_state(record &Entry, turntable_state const &State)
{
	Entry.set("state", State.locked ? 0 : 1).set("velocity", State.velocity);
	Entry.set_numbers("lies", std::array<double, 4>{State.angle, State.shift.x, State.shift.y, State.shift.z});
	model_state model;
	model.parts = State.parts;
	set_model_state(Entry, model);
}

std::optional<turntable_state> read_turntable_state(record const &Entry)
{
	auto released{0};
	turntable_state state;
	if (false == Entry.get("state", released, 0, 1) || false == Entry.get("velocity", state.velocity, -most_velocity, most_velocity))
		return std::nullopt;
	auto const lies{Entry.numbers("lies")};
	if (lies.size() != 4 || std::abs(lies[0]) > most_degrees || std::ranges::any_of(std::span{lies}.subspan(1), [](double const Shift) { return std::abs(Shift) > most_shift; }))
	{
		Entry.refuse("lies", "it isn't the angle and the shift of a turntable");
		return std::nullopt;
	}
	state.locked = released == 0;
	state.angle = static_cast<float>(lies[0]);
	state.shift = vector_at(lies, 1);
	state.parts = read_model_state(Entry).parts;
	return state;
}

} // namespace simulation::snapshot
