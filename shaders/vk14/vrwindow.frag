#version 460 core
#define STAGE_FRAGMENT 1
#define LAYOUT_POST 1
#include "common.glsl"
// the window with a vr headset: the picture of the left eye as the smoothed view shows it (gfx::vr_window, rendering/common/vrview.h).
// param[0..2].xyz: the columns of the matrix from the window to the picture. the picture has the rows in the memory order of opengl, the
// bottom first, so it's turned as present.frag turns it
layout(location = 14) in vec2 f_coords;

layout(set = POST_SET, binding = POST_TEXTURE_FIRST + 0) uniform sampler2D tex1;

layout(location = 0) out vec4 out_color;

void main()
{
	vec3 place = mat3(param[0].xyz, param[1].xyz, param[2].xyz) * vec3(f_coords.x, 1.0 - f_coords.y, 1.0);
	out_color = FBOUT(vec4(texture(tex1, place.xy / place.z).rgb, 1.0));
}
