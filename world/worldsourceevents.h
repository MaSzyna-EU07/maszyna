/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <cstddef>
#include <cstdint>
#include <optional>

#include "world/worldcache.h"
#include "world/worldsourcerecord.h"

// the first types of the records of the source packages (docs/world-format-eu07.md, section 13, "Records"): the events (event ...
// endevent, world/Event.cpp) and the memory cells (node ... memcell ... endmemcell, world/MemCell.cpp), their fields as the game's
// parsers read them
namespace world_source_events {

inline constexpr std::uint32_t event_tag{world_cache::four_cc('E', 'V', 'N', 'T')};
inline constexpr std::uint32_t memory_cell_tag{world_cache::four_cc('M', 'E', 'M', 'C')};

// the forms of an event, in the order of Event().forms
enum class EventForm : std::uint32_t {
	updateValues,
	addValues,
	copyValues,
	getValues,
	putValues,
	whois,
	logValues,
	multiple,
	switchTrack,
	trackVelocity,
	trackBuckle,
	disconnector,
	sound,
	texture,
	animationRotate,
	animationTranslate,
	animationDigital,
	animationClip,
	animationChannel,
	animationFile,
	lights,
	voltage,
	visible,
	friction,
	message
};

// what the choice of a group of these types makes of a member of it (world_source_record::UseOf()); none for another group
std::optional<world_source_record::MemberUse> MemberUse(world_source_record::Field const &group, world_source_record::Group const &values, std::size_t member);

world_source_record::Type const &EventType();
world_source_record::Type const &MemoryCellType();

} // namespace world_source_events
