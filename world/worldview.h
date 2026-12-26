/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <vector>

#include "rendering/renderer.h"
#include "world/worldgeometry.h"

// the meshes made in the view of this thread (world_geometry::view_scope) handed to the renderer turned back into the axes of the
// world. without a view they go as they are, the very calls made before; with one, a turned copy goes, so the caller keeps its own
namespace world_geometry {

// the vertices, their offsets from the origin of the view, turned from its axes into those of the world
inline void turn_to_world(gfx::vertex_array &Vertices) {
	auto const *view{current_view()};
	if (view == nullptr)
		return;
	glm::mat3 const turn{glm::transpose(view->frame)};
	for (auto &vertex : Vertices) {
		vertex.position = turn * vertex.position;
		vertex.normal = turn * vertex.normal;
		vertex.tangent = glm::vec4{turn * glm::vec3{vertex.tangent}, vertex.tangent.w};
	}
}

// a transform of an instance, relative to the origin of the view, turned from its axes into those of the world
inline glm::mat4 transform_to_world(glm::mat4 const &Transform) {
	auto const *view{current_view()};
	if (view == nullptr)
		return Transform;
	return glm::mat4{glm::mat3{glm::transpose(view->frame)}} * Transform;
}

// an offset from the origin of the view, turned into the axes of the world
inline glm::vec3 offset_to_world(glm::vec3 const &Offset) {
	auto const *view{current_view()};
	if (view == nullptr)
		return Offset;
	return glm::mat3{glm::transpose(view->frame)} * Offset;
}

inline gfx::geometry_handle insert_in_world(gfx::vertex_array &Vertices, gfx::userdata_array &Userdata, gfx::geometrybank_handle const &Bank, int const Type) {
	if (current_view() == nullptr)
		return GfxRenderer->Insert(Vertices, Userdata, Bank, Type);
	auto vertices{Vertices};
	turn_to_world(vertices);
	return GfxRenderer->Insert(vertices, Userdata, Bank, Type);
}

inline bool replace_in_world(gfx::vertex_array &Vertices, gfx::userdata_array &Userdata, gfx::geometry_handle const &Geometry, int const Type, std::size_t const Offset = 0) {
	if (current_view() == nullptr)
		return GfxRenderer->Replace(Vertices, Userdata, Geometry, Type, Offset);
	auto vertices{Vertices};
	turn_to_world(vertices);
	return GfxRenderer->Replace(vertices, Userdata, Geometry, Type, Offset);
}

} // namespace world_geometry
