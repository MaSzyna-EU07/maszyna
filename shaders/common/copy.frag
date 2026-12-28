#version 460 core
#define STAGE_FRAGMENT 1
#define LAYOUT_POST 1
#include "bindings.glsl"
layout(location = 14) in vec2 f_coords;

#pragma texture(tex1, 0, sRGB)
layout(POST_TEXTURE(0)) uniform sampler2D tex1;

layout(location = 0) out vec4 out_color;

void main()
{
	out_color = texture(tex1, f_coords);
}
