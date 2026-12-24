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
#include <glm/gtc/quaternion.hpp>

#include <optional>
#include <span>
#include <vector>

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

// a perspective projection as seen from its eye, for what is too far to look different from beside it: the sky. the projection of an
// eye of a headset holds the place of the eye beside the middle of the head, some centimetres, which would turn a direction taken
// through the near plane by many degrees, the other way for each eye. any other projection comes back as it is
glm::mat4 ProjectionFromEye(glm::mat4 const &Projection);

// the part of the picture of an eye shown in the window: the largest one of the proportions of the window (Aspect: its width over its
// height) around where the eye looks straight ahead, without the area the headset hides. a perspective view as any other, not
// stretched. Fov: the tangents of the angles the eye sees to the left, down, right and up (left and down negative); Hidden: the
// triangles of the hidden area. they and the part (left, bottom, right, top) are in the picture, from 0 to 1 from the left and up
glm::vec4 VrWindowPart(glm::vec4 const &Fov, float Aspect, std::span<glm::vec2 const> Hidden);

// the view in the window which follows the head smoothly, without its tremble: the picture of the eye turned by as much as the view
// lags behind the head. nothing is drawn for it, so it's a little narrower, to have what to show at its edges, and it never lags so
// far that it would show what the eye doesn't see
class vr_window
{
  public:
	// what the eye sees (VrWindowPart()), from now on
	void Eye(glm::vec4 const &Fov, std::vector<glm::vec2> const &Hidden);
	// the view in a window of the proportions Aspect with the eye turned as Orientation, Passed seconds after the last one. Smoothing:
	// how long the view takes to follow, s; 0: it's the middle of the eye. returns what takes a place in the window, from 0 to 1 from
	// the left and up, with 1 as the third coordinate, to the place in the picture, to be divided by the third one
	glm::mat3 View(float Aspect, glm::quat const &Orientation, float Passed, float Smoothing);

  private:
	bool seen(glm::mat3 const &View) const;

	glm::vec4 fov{-1.f, -1.f, 1.f, 1.f};
	std::vector<glm::vec2> hidden;
	float aspect{0.f}; // the proportions half is for, 0: none yet
	glm::vec2 half{1.f}; // of the view, the tangents of its angles
	std::optional<glm::quat> shown;
};

} // namespace gfx
