#version 460 core
// the shadow of a span of the catenary: simpleuv.vert with the wires blown aside by the wind as they are drawn (wire_sway.glsl)
#define STAGE_VERTEX 1
#include "common.glsl"
layout(location = 0) in vec3 v_vert;
#ifndef COMPACT_VERTEX
layout(location = 1) in vec3 v_normal;
#endif
layout(location = 2) in vec2 v_coord;

layout(location = 2) out vec2 f_coord;


#include "wire_sway.glsl"

void main()
{
#ifdef COMPACT_VERTEX
	// the compact layout has its normal in the tangent frame
	vec3 vertex_normal;
	vec4 vertex_tangent;
	compact_frame(vertex_normal, vertex_tangent);
#else
	vec3 vertex_normal = v_normal;
#endif
	gl_Position = (projection * effective_modelview()) * vec4(wire_sway(v_vert, vertex_normal, v_coord), 1.0f);
	f_coord = v_coord;
#ifdef MODEL_DRAWS
	// which block of the multi draw the fragments read (common.glsl)
	f_model_draw = MODEL_DRAW;
#endif
}
