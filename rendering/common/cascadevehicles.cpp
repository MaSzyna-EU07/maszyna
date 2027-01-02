/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "rendering/common/suncascades.h"

#include "rendering/openglcamera.h"
#include "simulation/simulation.h"
#include "vehicle/DynObj.h"

#include <algorithm>
#include <iterator>

namespace gfx
{

std::vector<TDynamicObject *> MovingVehicles()
{
	std::vector<TDynamicObject *> moving;
	// one taken off the road stays in the table where it was, at the speed it had
	std::ranges::copy_if(simulation::Vehicles.sequence(), std::back_inserter(moving), [](TDynamicObject const *Vehicle) { return Vehicle->bEnabled && Vehicle->GetVelocity() != 0.0; });
	std::ranges::sort(moving);
	return moving;
}

CascadeVehicles::CascadeVehicles(std::vector<TDynamicObject *> const &Vehicles, opengl_camera const &Light, int const Mapsize)
{
	auto const matrix{Light.projection() * glm::mat4{glm::mat3{Light.modelview()}}};
	// looked for among the vehicles there are: one of an earlier frame may be gone
	for (auto *vehicle : simulation::Vehicles.sequence())
	{
		if (false == std::ranges::binary_search(Vehicles, vehicle))
			continue;
		// what is coupled on, the load and the raised pantographs may stick out of the radius
		auto const place{SphereArea(matrix, glm::vec3{vehicle->GetPosition() - Light.position()}, static_cast<float>(vehicle->radius()) + 3.f, Mapsize)};
		if (place.Empty())
			continue;
		vehicles.emplace_back(vehicle);
		area = area.With(place);
	}
}

} // namespace gfx
