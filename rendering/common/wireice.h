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
#include <cmath>

#include <glm/glm.hpp>

namespace gfx
{

// the ice on the wires, m (its radial thickness), from which their lines begin to show wider than a pixel, and the ice with which
// they're a whole pixel wider. between the two the second pixel comes in by its opacity, so the wires don't jump from one width to
// the other on the frame the ice passes a threshold. the colour of the ice starts to show at 0.3 mm (traction.frag)
inline constexpr float WIRE_ICE_WIDER_FROM{0.0015f};
inline constexpr float WIRE_ICE_WIDER_FULL{0.0025f};

// what the draw of a span of the catenary is told of the ice on its wires
struct wire_ice_state
{
	// the weather in the physics (physics.weather): without it the wires are drawn as they were before there was any ice, whatever
	// ice the snow cover keeps (it grows in every weather mode, so that the weather turned on later has the ice of the hours before)
	bool weather{false};
	// the ice on the wires, m, and each of its kinds, m (the glaze, the hard rime, the soft rime, the wet snow)
	float ice{0.f};
	glm::vec4 kinds{0.f};
	// the pass draws the colours of the main view. the shadows, the reflections (a wire is less than a pixel of their target) and
	// the other passes draw the wires once
	bool colour_pass{false};
	// the span has a horizontal across it (TTraction::sway_axis(); none for one shorter than a centimetre): the second draw is moved
	// along it, and without it would land on the first and only make the line more opaque
	bool across{false};
	// |projection[1][1]| of the pass and the height of what it draws to, pixels: the size of a pixel of the target, not of the window
	// (gfx.buffer.percent, global_settings::gfx_buffer_size())
	float projection_y{0.f};
	int target_height{0};
};

// how a span is drawn for it
struct wire_ice_draw
{
	// param[1].w of the first draw and of the solids of the wires up close: the ice they grow by, m. 0 without the weather
	float thickness{0.f};
	// param[2]: the kinds of the ice, mm, which colour the wires. 0 without the weather
	glm::vec4 kinds_mm{0.f};
	// the lines drawn a second time a pixel aside (wire_pixel() of wire_sway.glsl): param[1].w of that draw, minus the size of a pixel
	// at a unit of the depth, and the share of the opacity of the lines it's drawn with, 0..1
	bool wider{false};
	float pixel{0.f};
	float opacity{0.f};
};

// param[1].xyz of the draw of a span: the world x and z of the unit across it (TTraction::sway_axis()) and how far the middle of the
// span is blown along it (TTraction::sway()). the shader works the y of the unit out of the x and z (wire_sway_axis() of
// wire_sway.glsl), so the unit is turned to the side of a y not below zero, and the sway with it: the same blow. on the plane the
// unit is level and nothing changes; a span put onto a body (world.planet) is blown across it and level in the plan there, whatever
// the world y of that. none of it for a span without a unit across it
inline glm::vec3 WireSwayParam(glm::dvec3 const &Axis, double const Sway)
{
	if (Axis == glm::dvec3{0.0})
		return glm::vec3{0.f};
	auto const side{Axis.y < 0.0 ? -1.0 : 1.0};
	return glm::vec3{glm::dvec3{Axis.x * side, Axis.z * side, Sway * side}};
}

// the weather and the ice of the wires as they are now (physics.weather, the snow cover of the weather); the pass and the span are
// for the draw to fill in. the only reader of the ice of the wires in the renderers
wire_ice_state wire_ice_now();

// the one place that decides how the ice on the wires is drawn (scene_walk::Render_Alpha(TTraction *)): every value the draw takes
// comes from here, so none of them can miss the switch
inline wire_ice_draw wire_ice_plan(wire_ice_state const &State)
{
	wire_ice_draw draw;
	if ((false == State.weather) || !(State.ice > 0.f))
		return draw;
	draw.thickness = State.ice;
	draw.kinds_mm = glm::max(State.kinds, glm::vec4{0.f}) * 1000.f;
	if ((false == State.colour_pass) || (false == State.across))
		return draw;
	auto const scale{std::abs(State.projection_y) * static_cast<float>(std::max(State.target_height, 1))};
	if (!(scale > 0.f))
		return draw;
	auto const share{std::clamp((State.ice - WIRE_ICE_WIDER_FROM) / (WIRE_ICE_WIDER_FULL - WIRE_ICE_WIDER_FROM), 0.f, 1.f)};
	// eased at both ends
	auto const opacity{share * share * (3.f - 2.f * share)};
	if (!(opacity > 0.f))
		return draw;
	draw.wider = true;
	draw.pixel = -2.f / scale;
	draw.opacity = opacity;
	return draw;
}

} // namespace gfx
