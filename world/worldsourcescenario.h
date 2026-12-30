/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <cstdint>

#include "world/worldcache.h"
#include "world/worldsourcerecord.h"

// the types of the records of the statements of a scenario (docs/world-format-eu07.md, section 13, "Records", step 4): config, atmo,
// time, sky, FirstInit, lua, camera, the legacy light, description and test, the trainsets with their vehicles, a vehicle placed alone,
// and the include directives, their fields as the loader reads them (simulation/simulationstateserializer.cpp). a stored scenario keeps
// them as records, and so does a package where its runs have them
namespace world_source_scenario {

inline constexpr std::uint32_t config_tag{world_cache::four_cc('C', 'O', 'N', 'F')};
inline constexpr std::uint32_t atmo_tag{world_cache::four_cc('A', 'T', 'M', 'O')};
inline constexpr std::uint32_t time_tag{world_cache::four_cc('T', 'I', 'M', 'E')};
inline constexpr std::uint32_t sky_tag{world_cache::four_cc('S', 'K', 'Y', 'M')};
inline constexpr std::uint32_t first_init_tag{world_cache::four_cc('F', 'I', 'N', 'I')};
inline constexpr std::uint32_t lua_tag{world_cache::four_cc('L', 'U', 'A', 'S')};
inline constexpr std::uint32_t camera_tag{world_cache::four_cc('C', 'A', 'M', 'R')};
inline constexpr std::uint32_t light_tag{world_cache::four_cc('L', 'G', 'H', 'T')};
inline constexpr std::uint32_t description_tag{world_cache::four_cc('D', 'E', 'S', 'C')};
inline constexpr std::uint32_t test_tag{world_cache::four_cc('T', 'E', 'S', 'T')};
inline constexpr std::uint32_t trainset_tag{world_cache::four_cc('T', 'R', 'N', 'S')};
inline constexpr std::uint32_t trainset_end_tag{world_cache::four_cc('E', 'N', 'D', 'T')};
inline constexpr std::uint32_t vehicle_tag{world_cache::four_cc('D', 'Y', 'N', 'C')};
inline constexpr std::uint32_t include_tag{world_cache::four_cc('I', 'N', 'C', 'L')};

// the places of the fields of a trainset and of each of its vehicles, in the order of their forms
enum class TrainsetField : std::uint32_t { name, track, offset, velocity, reversed, reversedLead, vehicles, assignmentLead, assignment, endLead };
enum class VehicleField : std::uint32_t {
	lead,
	rangeMax,
	rangeMin,
	name,
	folder,
	skin,
	mmd,
	offset,
	driver,
	coupling,
	parameters,
	loadCount,
	loadType,
	destination
};

world_source_record::Type const &ConfigType();
world_source_record::Type const &AtmoType();
world_source_record::Type const &TimeType();
world_source_record::Type const &SkyType();
world_source_record::Type const &FirstInitType();
// an endtrainset with no trainset of its own ahead of it, which the loader reads alone (state_serializer::deserialize_endtrainset())
world_source_record::Type const &TrainsetEndType();
world_source_record::Type const &LuaType();
world_source_record::Type const &CameraType();
world_source_record::Type const &LightType();
world_source_record::Type const &DescriptionType();
world_source_record::Type const &TestType();
world_source_record::Type const &TrainsetType();
world_source_record::Type const &VehicleType();
world_source_record::Type const &IncludeType();

// the include directives of a text which holds nothing else (the text a package stands for, world/worldsource.h: from its first
// directive to the end of its last), each with the text ahead of it as its lead: true where they give back the text byte for byte
bool IncludeRecords(std::string_view text, std::vector<world_source_record::Record> &records);
// the text of such records, one after another
std::string IncludesText(std::vector<world_source_record::Record> const &records);

} // namespace world_source_scenario
