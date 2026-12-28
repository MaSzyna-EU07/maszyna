#version 460 core
#define STAGE_VERTEX 1
#include "bindings.glsl"
layout(location = 0) in vec3 v_vert;
#ifndef COMPACT_VERTEX
// not read; the compact layout has no normal at this location
layout(location = 1) in vec3 v_normal;
#endif
layout(location = 2) in vec2 v_coord;

#include "common.glsl"

layout(location = 3) out vec4 f_pos;
layout(location = 4) out vec4 f_clip_pos;
layout(location = 5) out vec4 f_clip_future_pos;

void main()
{
	f_pos = modelview * vec4(v_vert, 1.0);
	f_clip_pos = (projection * modelview) * vec4(v_vert, 1.0f);
	f_clip_future_pos = (projection * future * modelview) * vec4(v_vert, 1.0f);
	
	gl_Position = f_clip_pos;
	gl_PointSize = param[1].x;
}
