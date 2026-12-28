#version 460 core
#define STAGE_VERTEX 1
#include "bindings.glsl"
layout(location = 0) in vec3 v_vert;
#ifndef COMPACT_VERTEX
layout(location = 1) in vec3 v_normal;
layout(location = 3) in vec4 v_tangent;
#endif
layout(location = 2) in vec2 v_coord;
layout(location = 4) in vec4 v_userdata;

#include "common.glsl"
#include "lod_fade.glsl"
#include "tree_sway.glsl"

// the depth prepass (depthprepass.vert) works the position out the same way, and has to get the same depth
invariant gl_Position;

layout(location = 0) out vec3 f_normal;
layout(location = 1) flat out vec3 f_normal_raw;
layout(location = 2) out vec2 f_coord;
layout(location = 3) out vec4 f_pos;
layout(location = 8) out mat3 f_tbn;

layout(location = 4) out vec4 f_clip_pos;
layout(location = 5) out vec4 f_clip_future_pos;

//out vec3 TangentLightPos;
//out vec3 TangentViewPos;
layout(location = 6) out vec3 TangentFragPos;
layout(location = 7) out vec4 UserData;
// the rails of the pole of a part of the catenary, for the dust (dust.glsl): instance_dust_rail() in common.glsl
layout(location = 22) flat out vec2 f_dust_rail;

void main()
{
	lod_fade_pass();
	mat4 mv = effective_modelview();
	mat3 mvn = effective_modelviewnormal();

#ifdef COMPACT_VERTEX
	vec3 vertex_normal;
	vec4 vertex_tangent;
	compact_frame(vertex_normal, vertex_tangent);
#else
	vec3 vertex_normal = v_normal;
	vec4 vertex_tangent = v_tangent;
#endif
	f_normal = normalize(mvn * vertex_normal);
	f_normal_raw = vertex_normal;
	f_coord = v_coord;
	f_pos = mv * vec4(v_vert, 1.0) + vec4(tree_sway(v_userdata, mv), 0.0);
	f_clip_pos = projection * f_pos;
	// the velocity takes the vertex to where it swayed in the frame the future points to (tree_wind_past)
	f_clip_future_pos = (projection * future) * (mv * vec4(v_vert, 1.0) + vec4(tree_sway_at(v_userdata, mv, tree_wind_past, wind_gust.zw), 0.0));

	gl_Position = f_clip_pos;
	gl_PointSize = param[1].x;

	vec3 N = f_normal;
	vec3 T = mvn * vertex_tangent.xyz;
	T = normalize(T - N * dot(N, T));
	// w is -1 where the texture is mirrored (calculate_tangents()), the bitangent turns with it
	vec3 B = cross(N, T) * (vertex_tangent.w < 0.0 ? -1.0 : 1.0);
	f_tbn = mat3(T, B, N);

	mat3 TBN = transpose(f_tbn);
//	TangentLightPos = TBN * f_light_pos.xyz;
//	TangentViewPos = TBN * vec3(0.0, 0.0, 0.0);
	TangentFragPos = TBN * f_pos.xyz;
	UserData = v_userdata;
	// a leaf of a tree in more detail: the shade of its tree for the fragment, w below 0 telling it (mat_default.glsl)
	if (tree_leaf(v_userdata))
		UserData = vec4(tree_tint(mv), -1.0);
	f_dust_rail = instance_dust_rail();
#ifdef MODEL_DRAWS
	// which model block of the multi draw the fragments read (common.glsl)
	f_model_draw = uint(MODEL_DRAW);
#endif
}
