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

#include "rendering/common/snowwakefield.h"

namespace gfx
{

// what the main view of a frame can show of the haze of the snow the vehicles throw up (gfx.snow.wake), for the renderers to
// give to their map of it (gfx::SnowWakeField::Update()) and to the weather block
struct SnowWakeView
{
	SnowWakeField::Sight sight;
	// the vehicle the camera is in, whose air is clear of the haze (gl::weather_ubs::snow_wake_clear); zero: it is in none
	glm::mat4 clearBox{0.f};
};
// the view of the frame, from the camera, the window and the vehicle of the cab as they are now. Level: of gfx.snow.wake;
// Fogrange: of the fog of the frame, m (gfx::weather_state::fog_range(); things show up to twice it); Allaround: the frame has views whose
// directions aren't those of the camera (a headset, more viewports), so the haze is worked out all around
SnowWakeView SnowWakeViewOf(int const Level, double const Visibility, bool const Allaround);

} // namespace gfx
