/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <glm/glm.hpp>

#include <vector>

class opengl_camera;

namespace gfx
{

// a vertex of a particle of the smoke simulated on the cpu (gfx.smoke.gpu off), as the vertex buffers of both renderers hold it
struct SmokeVertex
{
	glm::vec3 position;
	glm::vec4 color;
	glm::vec2 texture;
};
static_assert(sizeof(SmokeVertex) == 36, "the layout of the vertices of the particles");

inline constexpr std::size_t smokeVerticesPerParticle{6};

// the quads of the particles seen by Camera, two triangles each, relative to it: over the cap on the particles of a view those of the
// nearest sources (particle_cap). none without the smoke (Global.Smoke)
void SmokeBillboards(opengl_camera const &Camera, std::vector<SmokeVertex> &Vertices);

} // namespace gfx
