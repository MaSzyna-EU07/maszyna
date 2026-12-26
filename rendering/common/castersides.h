/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <algorithm>
#include <cstddef>
#include <span>
#include <vector>

namespace gfx
{

// the casters of a cascade of the sun shadows whose shadows can't fall on the part of the view the cascade serves are left out by
// planes along the light (cFrustum::sides()): the sides of the outline across the light of the view from the camera to the far end
// of the cascade. the map of a cascade is read only by the points seen (calc_shadow_map(), the fog, the particles), the ray traced
// reflections take a ray of their own for the points they find out of the view

// the planes along the light around Receivers (the corners of the view, around Camera in world axes), facing in, in world
// coordinates, moved out by Margin metres. Lightrotation: world to the space of the light, x and y across it. none when the outline
// has more than Most sides
std::vector<glm::vec4> CasterSides(std::span<glm::vec4 const> Receivers, glm::dvec3 const &Camera, glm::mat3 const &Lightrotation, float Margin, std::size_t Most);
// how far out of the outline the sides lie: the filter of the shadows reads the map a few texels around a point (light_common.glsl).
// Drawnsize: the size of the map across the light in metres, Mapsize: in texels
inline float CasterMargin(float const Drawnsize, float const Mapsize)
{
	return 8.f * Drawnsize / std::max(Mapsize, 1.f) + 0.5f;
}
// whether Sides hold Receivers (around Camera) Reach metres within them: a map drawn with them holds the casters of their shadows
bool SidesHold(std::span<glm::vec4 const> Sides, std::span<glm::vec4 const> Receivers, glm::dvec3 const &Camera, float Reach);

} // namespace gfx
