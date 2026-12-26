#include "stdafx.h"
#include "widgets/map_objects.h"
#include "simulation/simulation.h"
#include "vehicle/DynObj.h"
#include "world/worldgeometry.h"

map::objects map::Objects;

map::sorted_object_list map::objects::find_in_range(glm::vec3 from, float distance) const
{
	sorted_object_list items;

	float max_distance2 = distance * distance;

	for (auto const entry : entries)
	{
		glm::vec3 entry_location = entry->location;
		glm::vec3 search_point = from;

		if (glm::isnan(from.y))
		{
			entry_location.y = 0.0f;
			search_point.y = 0.0f;
		}

		float dist = glm::distance2(entry_location, search_point);
		if (dist < max_distance2)
		{
			items.try_emplace(dist, entry);
		}
	}

	for (TDynamicObject *dynobj : simulation::Vehicles.sequence()) {
		if (!dynobj->Controller || dynobj->Prev())
			continue;

		glm::vec3 entry_location = world_geometry::plan_point(dynobj->GetPosition());
		glm::vec3 search_point = from;

		if (glm::isnan(from.y))
		{
			entry_location.y = 0.0f;
			search_point.y = 0.0f;
		}

		float dist = glm::distance2(entry_location, search_point);
		if (dist < max_distance2)
		{
			auto entry = std::make_shared<map::vehicle>();
			entry->dynobj = dynobj;
			entry->name = dynobj->name();
			items.try_emplace(dist, std::move(entry));
		}
	}

	return items;
}
