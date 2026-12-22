/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "rendering/common/vrview.h"

gfx::vr_pick_view gfx::VrPickView(glm::mat4 const &Transform, glm::dvec3 &Position, glm::dmat4 &View)
{
	Position += glm::vec3(Transform[3]) * glm::mat3(View);
	View = glm::dmat4(glm::inverse(glm::mat3(Transform))) * View;

	vr_pick_view pick;
	pick.znear = 0.01f;
	pick.zfar = 10.0f;
	float const fovy = glm::radians(3.0f);
	glm::vec2 const screen_h = glm::vec2(1000.0f, 1000.0f) / 2.0f;
	float const dist = screen_h.y / glm::tan(fovy / 2.0f);
	pick.projection.pa = glm::vec3(-screen_h.x, -screen_h.y, -dist);
	pick.projection.pb = glm::vec3(screen_h.x, -screen_h.y, -dist);
	pick.projection.pc = glm::vec3(-screen_h.x, screen_h.y, -dist);
	pick.projection.pe = glm::vec3(0.0f, 0.0f, 0.0f);
	return pick;
}
