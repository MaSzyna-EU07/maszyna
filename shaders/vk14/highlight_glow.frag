#version 460 core
#define STAGE_FRAGMENT 1
#define LAYOUT_POST 1
#include "common.glsl"
layout(location = 14) in vec2 f_coords;

layout(location = 0) out vec4 out_color;

#pragma texture(mask, 0, R)
layout(set = POST_SET, binding = POST_TEXTURE_FIRST + 0) uniform sampler2D mask;
#pragma texture(spread, 1, R)
layout(set = POST_SET, binding = POST_TEXTURE_FIRST + 1) uniform sampler2D spread;

#include "highlight.glsl"

// as it is on the screen
const vec3 HIGHLIGHT_COLOUR = vec3(1.0, 0.81, 0.1);

// how bright what the glow is over is taken to be, as it is on the screen: the mixing is exact for it, and near for the others
const float BEHIND = 0.65;

// into the space the target is blended in: linear for an srgb one
vec3 linear(vec3 colour)
{
	return OUTPUT_GAMMA ? colour : pow(colour, vec3(2.2));
}

// mixed as on the screen, by a pass which dims what is there and one which adds the light (param[2].x)
void main()
{
	if (highlight_outside(f_coords))
		discard;
	float glow = highlight_glow(mask, spread, f_coords);
	vec3 added = linear(HIGHLIGHT_COLOUR * glow);
	if (param[2].x > 0.5)
		out_color = vec4(added, 1.0);
	else
		out_color = vec4((linear(HIGHLIGHT_COLOUR * glow + BEHIND * (1.0 - glow)) - added) / linear(vec3(BEHIND)), 1.0);
}
