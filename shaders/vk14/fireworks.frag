#version 460 core
#define STAGE_FRAGMENT 1
#include "common.glsl"
// the light of the fireworks (fireworks.vert), added to what is behind them, what the fog lets through of it

layout(location = 2) in vec2 f_coord;
layout(location = 3) in vec4 f_pos;
layout(location = 13) in vec4 f_color;

layout(location = 0) out vec4 out_color;
#ifdef NO_MOTION_OUTPUT
// a pass without the velocity target: the writes go nowhere
vec4 out_motion;
#else
layout(location = 1) out vec4 out_motion;
#endif

#include "tonemapping.glsl"
#include "apply_fog.glsl"

void main()
{
	// a trail fades to its sides and past its rounded end (y below 0), the flash all around
	vec2 off = vec2(f_coord.x, (f_color.a > 0.5) ? f_coord.y : min(f_coord.y, 0.0));
	float glow = max(exp(-4.5 * dot(off, off)) - 0.011, 0.0);
	vec4 color = vec4(f_color.rgb * (glow * fog_at_fragment().a), 1.0);
	out_color = POSTFX_ENABLED ? color : tonemap(color);
	if (MOTIONBLUR_ENABLED)
	{
		// blended by its alpha: the velocity of what is behind stays
		out_motion = vec4(0.0);
	}
}
