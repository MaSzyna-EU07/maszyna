/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include "vehicle/Camera.h"

#include <glm/glm.hpp>

class opengl_camera;

// the projections of the passes, which both renderers draw with: reverse z with the range 1..0, the far plane of the perspective ones
// at infinity
namespace gfx
{

// the projection of a view through the screen Screen (https://csc.lsu.edu/~kooima/articles/genperspective/index.html). Frustum: the
// usual projection of the same view with its far plane at Far, for the frustum the view is culled by
glm::mat4 PerspectiveProjection(viewport_proj_config const &Screen, float Near, float Far, glm::mat4 &Frustum);
// the one straight ahead. Fieldofview: up and down, in radians
glm::mat4 PerspectiveProjection(float Fieldofview, float Aspect, float Near);
glm::mat4 OrthoProjection(float Left, float Right, float Bottom, float Top, float Near, float Far);
// the usual orthographic projection of the same view, for the frustum
glm::mat4 OrthoFrustum(float Left, float Right, float Bottom, float Top, float Near, float Far);
// the main viewport of the editor in the orthographic view (Global.EditorOrtho) has this in place of its perspective projection;
// any other view keeps what it has
void EditorOrthoProjection(bool Main, float Far, glm::mat4 &Projection, glm::mat4 &Frustum);

// the screen of a window of Size, seen from its middle with the field of view Fieldofview (up and down, in radians). a minimised
// window has no size: its projection would be made of nothing but NaN, so it's taken for one of a pixel
viewport_proj_config WindowScreen(glm::ivec2 const &Size, float Fieldofview);

// whether the distance of a surface can be worked out from its depth as near / depth: a perspective projection with the far plane at
// infinity, not the orthographic view of the editor
bool DepthGivesDistance(glm::mat4 const &Projection);

// from the space of the view Camera draws (its rotation taken back, the camera in the origin) to the texture of a shadow map drawn
// from Place in the world, turned by Rotation, with Projection
glm::mat4 ShadowMapMatrix(glm::mat4 const &Projection, glm::mat3 const &Rotation, glm::dvec3 const &Place, opengl_camera const &Camera);

} // namespace gfx
