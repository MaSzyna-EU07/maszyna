#version 460 core
#define STAGE_VERTEX 1
#include "common.glsl"
// the area of an eye the vr headset doesn't show (vr_interface::get_hiddenarea_mesh()), in the coordinates of the image from 0 to 1,
// as the opengl renderer places it
layout(location = 0) in vec3 v_vert;

void main()
{
	gl_Position = vec4(v_vert.xy * 2.0f - 1.0f, 0.5f, 1.0f);
}
