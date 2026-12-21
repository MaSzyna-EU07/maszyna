#version 460 core
#define STAGE_FRAGMENT 1
#define LAYOUT_POST 1
#include "common.glsl"
// a window of python.displaywindows (with quad.vert): the part of the texture of a python screen set by python.viewport, as
// ogl46/texturewindow.vert/.frag show it. param[0].xy: the offset, param[0].zw: the scale of the coordinates. the texture has the rows
// in the memory order of opengl, the bottom of the picture first, so the picture is turned as present.frag turns it
layout(location = 14) in vec2 f_coords;

layout(set = POST_SET, binding = POST_TEXTURE_FIRST + 0) uniform sampler2D tex1;

layout(location = 0) out vec4 out_color;

void main()
{
	vec2 texcoord = (vec2(f_coords.x, 1.0 - f_coords.y) + param[0].xy) / param[0].zw;
	out_color = FBOUT(vec4(texture(tex1, texcoord).rgb, 1.0));
}
