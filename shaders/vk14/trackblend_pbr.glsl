// a track of a pbr_parallax material (mat_pbr_parallax.frag) drawn with the textures of the tracks joined at its ends blended in near
// them (world/TrackBlend.h), as trackblend.glsl does it for the older materials. the including shader declares the textures and sets
//   TRACKBLEND_COLOUR  the colours of up to three others alone (diffuse1..3); without it all the textures of a single one (joined_*)
// a ballast that emits light isn't blended, so there's no emissive texture and its parameter holds the roughness of the other one
layout(location = 0) in vec3 f_normal;
layout(location = 2) in vec2 f_coord;
layout(location = 3) in vec4 f_pos;
layout(location = 8) in mat3 f_tbn;

layout(location = 4) in vec4 f_clip_pos;
layout(location = 5) in vec4 f_clip_future_pos;
layout(location = 6) in vec3 TangentFragPos;

layout(location = 0) out vec4 out_color;
#ifdef NO_MOTION_OUTPUT
// a pass without the velocity target: the writes go nowhere
vec4 out_motion;
#else
layout(location = 1) out vec4 out_motion;
#endif

#pragma param(color, 0, 0, 4, diffuse)
#pragma param(diffuse, 1, 0, 1, diffuse)
#pragma param(specular, 1, 1, 1, one)
#pragma param(reflection, 1, 2, 1, one)
#pragma param(emissive, 1, 3, 1, one)
#pragma param(roughness, 2, 0, 1, one)
#pragma param(height_scale, 2, 1, 1, zero)
#pragma param(joined_height_scale, 2, 2, 1, zero)

#define PBR_SURFACE
#include "light_common.glsl"
#include "apply_fog.glsl"
#include "tonemapping.glsl"
#include "trackblend_weights.glsl"

#define PBR_PARALLAX
#define PBR_TRACKBLEND
#include "mat_pbr_surface.glsl"
