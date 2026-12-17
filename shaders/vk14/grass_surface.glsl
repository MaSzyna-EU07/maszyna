#ifndef GRASS_SURFACE_GLSL
#define GRASS_SURFACE_GLSL
#include "common.glsl"
// grass of the heightmap terrain (opengl46_grass, grass.vert): the blades lit like the rest of the scene, the crops with their
// canopy (grass_canopy.glsl). the body of grass.frag and of grass_pbr.frag, which lights them as the pbr materials (gfx.grass.light)

layout(location = 0) in vec3 f_normal;
layout(location = 3) in vec4 f_pos;
layout(location = 12) in vec3 f_albedo;
layout(location = 4) in vec4 f_clip_pos;
layout(location = 5) in vec4 f_clip_future_pos;

#include "common.glsl"

layout(location = 0) out vec4 out_color;
#ifdef NO_MOTION_OUTPUT
// a pass without the velocity target: the writes go nowhere
vec4 out_motion;
#else
layout(location = 1) out vec4 out_motion;
#endif

#include "light_common.glsl"
#include "apply_fog.glsl"
#include "tonemapping.glsl"
#include "grass_canopy.glsl"

void main()
{
	vec3 fragnormal = normalize(f_normal);
	glossiness = phong_glossiness(6.0);
	metalic = 0.0;
	vec3 albedo = canopy_albedo(f_albedo);
#ifdef PBR_SURFACE
	// gfx.grass.light (grass_pbr.frag): a leaf lit as the pbr materials are, a rough dielectric reflecting 4% head on; the deeper
	// down the blade (f_canopy.z), the less of the sky reaches it between the others
	pbr_roughness = 0.6;
	pbr_occlusion = mix(1.0, 0.35, f_canopy.z);
	float specular = 0.5;
#else
	float specular = 0.2;
#endif
	vec3 fragcolor = apply_lights(ambient, fragnormal, albedo, 0.0, specular, shadow_tone);
	fragcolor += canopy_light(fragnormal, albedo);

	vec4 color = vec4(apply_fog(fragcolor), 1.0);
	if (POSTFX_ENABLED)
	{
		out_color = color;
	}
	else
	{
		out_color = tonemap(color);
	}
	if (MOTIONBLUR_ENABLED)
	{
		vec2 a = (f_clip_future_pos.xy / f_clip_future_pos.w) * 0.5 + 0.5;
		vec2 b = (f_clip_pos.xy / f_clip_pos.w) * 0.5 + 0.5;

		out_motion = vec4(a - b, 0.0f, 0.0f);
	}
}

#endif
