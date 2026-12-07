#pragma once

#include "simulation/simulation.h"
#include "world/Event.h"
#include "scene/scene.h"
#include "world/MemCell.h"
#include <cstdint>

namespace map
{

struct map_object
{
	std::string name;
	glm::vec3 location; // in the plan the map is drawn in (world_geometry::plan_point)

	virtual ~map_object() = default;
};

using object_list = std::vector<std::shared_ptr<map_object>>;
using sorted_object_list = std::map<float, std::shared_ptr<map_object>>;

// semaphore description (only for minimap purposes)
struct semaphore : map_object
{
	std::vector<TAnimModel *> models;
	std::vector<basic_event *> events;
	TMemCell *memcell = nullptr;
	bool shunting { false };
	bool shaped { false };
};

// event launcher description (only for minimap purposes)
struct launcher : map_object
{
	basic_event *first_event = nullptr;
	basic_event *second_event = nullptr;

	enum type_e {
		track_switch,
		level_crossing
	};
	type_e type;
};

// switch description (only for minimap purposes)
struct track_switch : map_object
{
    std::array<basic_event*, 4> action = { nullptr };
    std::array<char[4], 4> preview;
    std::array<TTrack*, 4> track = { nullptr };
};

struct track_indicator : map_object
{
	enum class type
	{
		w4,
		w5,
		z1
	};

	type indicator_type { type::w4 };
	glm::vec2 direction_to_track {};
};

// training obstacle description
struct obstacle : map_object
{
	std::string model_name;
};

struct vehicle : map_object
{
	TDynamicObject *dynobj = nullptr;
};

struct objects
{
	struct prepared_section_geometry
	{
		glm::dvec2 minimum;
		glm::dvec2 maximum;
		gfx::geometrybank_handle geometry;
	};

	object_list entries;
	gfx::geometrybank_handle geometry_bank;
	std::vector<prepared_section_geometry> section_geometry;
	std::vector<prepared_section_geometry> road_geometry;
	std::size_t revision { 0 }; // counted up each time the objects are gathered anew
	sorted_object_list find_in_range(glm::vec3 from, float distance) const;
};

// the objects of the scenery shown on the map, gathered once it's loaded
void prepare();
// the lines of the tracks and the roads, made the first time the map is drawn
void prepare_geometry();

extern objects Objects;

} // namespace map
