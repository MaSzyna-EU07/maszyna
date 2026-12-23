/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the readers of the records of the types (world/worldload.h), one line each in readers(): with the game, not with the core, as what
// they make goes through the serializer

#include "stdafx.h"
#include "world/worldload.h"

#include "scene/scenenodegroups.h"
#include "simulation/simulationstateserializer.h"
#include "world/worldloadscenario.h"
#include "world/worldsourcescenario.h"
#include "world/worldsourcescenery.h"

#include <algorithm>
#include <array>
#include <span>

namespace world_load {

namespace {

// the placement of what follows (world_source_scenery::PlacementType()): origin, endorigin, rotate, scale, endscale, group, endgroup
class placement_statement final : public Statement {
public:
	placement_statement(Origin const &Where, std::uint32_t const Form, glm::dvec3 const &Values) : Statement{Where}, form{Form}, values{Values} {}

	void Make(Context &Load) override {
		auto const place{[this]() { return Where().Text(); }};
		switch (form) {
		case 0:
			Load.serializer.LoadOrigin(values, Load.scratchpad);
			break;
		case 1:
			Load.serializer.LoadEndOrigin(Load.scratchpad, place);
			break;
		case 2:
			Load.serializer.LoadRotate(glm::vec3{values}, Load.scratchpad);
			break;
		case 3:
			Load.serializer.LoadScale(glm::vec3{values}, Load.scratchpad, place);
			break;
		case 4:
			Load.serializer.LoadEndScale(Load.scratchpad, place);
			break;
		case 5:
			scene::Groups.create(true);
			break;
		default:
			scene::Groups.close();
			break;
		}
	}

private:
	std::uint32_t form{0};
	// the shift as doubles; the turn and the scale, which the text way reads as floats, as the floats they read as
	glm::dvec3 values{0.0};
};

std::unique_ptr<Statement> readPlacement(std::uint32_t const Form, std::uint32_t const Version, Fields &Values, Origin const &Where) {
	if (Version != 1 || Form > 6)
		return nullptr;
	glm::dvec3 values{0.0};
	if (Form == 0) {
		auto const x{Values.Real()};
		auto const y{Values.Real()};
		auto const z{Values.Real()};
		values = {x, y, z};
	}
	else if (Form == 2 || Form == 3) {
		// read one after another: the order of the arguments of a constructor isn't that of their evaluation
		auto const x{Values.Float()};
		auto const y{Values.Float()};
		auto const z{Values.Float()};
		values = {x, y, z};
	}
	return std::make_unique<placement_statement>(Where, Form, values);
}

struct listed_reader {
	std::uint32_t tag{0};
	Reader read{nullptr};
};

std::span<listed_reader const> readers() {
	static std::array const listed{
	    listed_reader{world_source_scenery::placement_tag, &readPlacement},
	    listed_reader{world_source_scenario::atmo_tag, &ReadAtmoRecord},
	    listed_reader{world_source_scenario::camera_tag, &ReadCameraRecord},
	    listed_reader{world_source_scenario::sky_tag, &ReadSkyRecord},
	    listed_reader{world_source_scenario::time_tag, &ReadTimeRecord},
	    listed_reader{world_source_scenario::lua_tag, &ReadLuaRecord},
	    listed_reader{world_source_scenario::first_init_tag, &ReadFirstInitRecord},
	    listed_reader{world_source_scenario::config_tag, &ReadConfigRecord},
	    listed_reader{world_source_scenario::light_tag, &ReadOldRecord},
	    listed_reader{world_source_scenario::description_tag, &ReadOldRecord},
	    listed_reader{world_source_scenario::test_tag, &ReadOldRecord},
	    listed_reader{world_source_scenario::trainset_tag, &ReadTrainsetRecord},
	    listed_reader{world_source_scenario::trainset_end_tag, &ReadTrainsetEndRecord},
	    listed_reader{world_source_scenario::vehicle_tag, &ReadVehicleRecord},
	};
	return listed;
}

} // namespace

Reader ReaderOf(std::uint32_t const Tag) {
	auto const listed{readers()};
	auto const found{std::ranges::find(listed, Tag, &listed_reader::tag)};
	return found == listed.end() ? nullptr : found->read;
}

} // namespace world_load
