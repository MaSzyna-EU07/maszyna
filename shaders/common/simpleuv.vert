#version 460 core
#define STAGE_VERTEX 1
#include "bindings.glsl"
layout(location = 0) in vec3 v_vert;
layout(location = 2) in vec2 v_coord;
layout(location = 4) in vec4 v_userdata;

layout(location = 2) out vec2 f_coord;

#include "common.glsl"
#include "tree_sway.glsl"

void main()
{
	// the trees of TreeGenX sway in the shadows of the sun as in the colour pass (tree_sway.glsl)
	mat4 mv = effective_modelview();
	gl_Position = projection * (mv * vec4(v_vert, 1.0f) + vec4(tree_sway(v_userdata, mv), 0.0));
	f_coord = v_coord;
#ifdef MODEL_DRAWS
	f_model_draw = uint(MODEL_DRAW);
#endif
}
