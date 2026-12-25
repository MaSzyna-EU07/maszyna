#version 460 core
#define STAGE_FRAGMENT 1
#include "common.glsl"
// the area of an eye the vr headset doesn't show: black, nearer than anything else (the depth is reversed), without velocity

layout(location = 0) out vec4 out_color;
#ifdef NO_MOTION_OUTPUT
// a pass without the velocity target: the writes go nowhere
vec4 out_motion;
#else
layout(location = 1) out vec4 out_motion;
#endif

void main()
{
	out_color = vec4(vec3(0.0f), 1.0f);
	if (MOTIONBLUR_ENABLED)
	{
		out_motion = vec4(0.0f);
	}
	gl_FragDepth = 1.0f;
}
