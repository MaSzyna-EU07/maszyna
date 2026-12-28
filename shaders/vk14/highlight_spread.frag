#version 460 core
#define STAGE_FRAGMENT 1
#define LAYOUT_POST 1
#include "common.glsl"
layout(location = 14) in vec2 f_coords;

layout(location = 0) out vec4 out_color;

#pragma texture(mask, 0, R)
layout(set = POST_SET, binding = POST_TEXTURE_FIRST + 0) uniform sampler2D mask;

#include "highlight.glsl"

// the distance along the rows to the element drawn in the mask
void main()
{
	out_color = vec4(highlight_outside(f_coords) ? 1.0 : highlight_spread(mask, f_coords));
}
