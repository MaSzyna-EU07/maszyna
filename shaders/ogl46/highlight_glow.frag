#version 460 core
#define STAGE_FRAGMENT 1
#include "common.glsl"
layout(location = 14) in vec2 f_coords;

layout(location = 0) out vec4 out_color;

#pragma texture(mask, 0, R)
layout(binding = 0) uniform sampler2D mask;
#pragma texture(spread, 1, R)
layout(binding = 1) uniform sampler2D spread;

#include "highlight.glsl"

// as it is on the screen, which is drawn with the encoding of the framebuffer off, as the user interface
const vec3 HIGHLIGHT_COLOUR = vec3(1.0, 0.81, 0.1);

void main()
{
	if (highlight_outside(f_coords))
		discard;
	float glow = highlight_glow(mask, spread, f_coords);
	out_color = vec4(HIGHLIGHT_COLOUR, glow);
}
