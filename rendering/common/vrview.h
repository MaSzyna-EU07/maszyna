/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the views of a vr headset (vr/vr_interface.h) which both renderers set up alike

#pragma once

#include "vehicle/Camera.h"

#include <glm/glm.hpp>

#include <span>

namespace gfx
{

// the view the controls are picked along with a vr headset: along the pointer of the controller, a narrow frustum a short way
// ahead, the control picked in its middle
struct vr_pick_view
{
	viewport_proj_config projection{};
	float znear{0.f};
	float zfar{0.f};
};

// the pick view of the controller at Transform (vr_interface::get_pick_transform(), in the axes of the head): Position and View,
// those of the camera, moved and turned to the controller
vr_pick_view VrPickView(glm::mat4 const &Transform, glm::dvec3 &Position, glm::dmat4 &View);

// the part of the picture of an eye shown in the window: the largest one of the proportions of the window (Aspect: its width over its
// height) around where the eye looks straight ahead, without the area the headset hides. a perspective view as any other, not
// stretched. Fov: the tangents of the angles the eye sees to the left, down, right and up (left and down negative); Hidden: the
// triangles of the hidden area. they and the part (left, bottom, right, top) are in the picture, from 0 to 1 from the left and up
glm::vec4 VrWindowPart(glm::vec4 const &Fov, float Aspect, std::span<glm::vec2 const> Hidden);

} // namespace gfx
