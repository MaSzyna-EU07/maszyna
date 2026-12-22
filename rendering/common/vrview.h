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

} // namespace gfx
