/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

namespace gfx
{

// the space the maps of the occlusion of the sky are laid out in (sky_occlusion): on a curved body the local axes of the body at the
// anchor (rows west, up, north) about the anchor, on the plane the world space
struct sky_occlusion_space
{
	bool curved{false};
	glm::dvec3 anchor{0.0};
	glm::dmat3 frame{1.0};

	// a point and a direction of the world in the map space, and a point of the map space in the world
	glm::dvec3 to_map(glm::dvec3 const &World) const
	{
		if (false == curved)
			return World;
		return frame * (World - anchor);
	}
	glm::dvec3 to_map_direction(glm::dvec3 const &World) const
	{
		if (false == curved)
			return World;
		return frame * World;
	}
	glm::dvec3 from_map(glm::dvec3 const &Map) const
	{
		if (false == curved)
			return Map;
		return glm::transpose(frame) * Map + anchor;
	}
	// the world space to the map space, for the places of the models
	glm::dmat4 transform() const
	{
		if (false == curved)
			return glm::dmat4{1.0};
		glm::dmat4 matrix{frame};
		matrix[3] = glm::dvec4{-(frame * anchor), 1.0};
		return matrix;
	}
};

} // namespace gfx
