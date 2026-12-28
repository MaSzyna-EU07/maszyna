#version 460 core
#define STAGE_FRAGMENT 1
#include "bindings.glsl"
// the area of an eye the vr headset doesn't show: black, nearer than anything else (the depth is reversed), without velocity
#include "common.glsl"

layout(location = 0) out vec4 out_color;
#include "motion_output.glsl"

void main()
{
	out_color = vec4(vec3(0.0f), 1.0f);
	if (MOTIONBLUR_ENABLED)
	{
		out_motion = vec4(0.0f);
	}
	gl_FragDepth = 1.0f;
}
