#ifndef GRASS_SURFACE_GLSL
#define GRASS_SURFACE_GLSL

#include "bindings.glsl"

// grass of the heightmap terrain (grass.vert): the blades lit like the rest of the scene, the crops with their
// canopy (grass_canopy.glsl). the body of grass.frag and of grass_pbr.frag, which lights them as the pbr materials (gfx.grass.light)

layout(location = 0) in vec3 f_normal;
layout(location = 3) in vec4 f_pos;
layout(location = 12) in vec3 f_albedo;
layout(location = 4) in vec4 f_clip_pos;
layout(location = 5) in vec4 f_clip_future_pos;
#ifdef PBR_SURFACE
layout(location = 13) in vec4 f_blade;
#endif

#include "common.glsl"

layout(location = 0) out vec4 out_color;
#include "motion_output.glsl"

#include "light_common.glsl"
#include "apply_fog.glsl"
#include "tonemapping.glsl"
#include "grass_canopy.glsl"

void main()
{
	vec3 fragnormal = normalize(f_normal);
	// buried by the surface of the drifts or cut by the depth of the snow (snow_over() of grass_plant.glsl); the blades over it keep
	// their colour
	snow_receiver = false;
	glossiness = phong_glossiness(6.0);
	metalic = 0.0;
	vec3 albedo = canopy_albedo(f_albedo);
#ifdef PBR_SURFACE
	// gfx.grass.light (grass_pbr.frag): a dielectric (metallic 0, specular 0.5: 4% head on). a blade is a leaf, as the foliage
	// of the pbr engines has it: the light through the leaf and its sheen are canopy_light(); the sward hides much of the sky
	// from a blade, the more the deeper down it (f_canopy.z): the occlusion of its ambient light, and as a cavity of its
	// reflections too; rough 0.8, as a blade is seen mostly at grazing angles, where a smoother one reflects a good share of the
	// blue sky whatever its colour (the fresnel of the environment). the crops keep the shade of their own canopy
	bool leaf = (f_canopy.w < -0.5);
	if (leaf && dot(f_blade.xyz, f_blade.xyz) > 1e-6)
	{
		// the normal: the leaf folded along its midrib, its halves turned up to it, and the fine veins beside it where a pixel is
		// narrower than them
		vec3 tangent = normalize(f_blade.xyz - fragnormal * dot(f_blade.xyz, fragnormal));
		float u = f_blade.w;
		float veins = sin(u * 18.85) * (1.0 - smoothstep(0.3, 0.8, fwidth(u) * 6.0));
		fragnormal = normalize(fragnormal - tangent * (0.35 * sign(u) * smoothstep(0.0, 0.2, abs(u)) - 0.1 * veins));
	}
	pbr_roughness = leaf ? 0.8 : 0.6;
	pbr_occlusion = leaf ? mix(0.75, 0.25, f_canopy.z) : 1.0;
	if (f_canopy.w < -1.5)
		pbr_occlusion = mix(0.95, 0.35, f_canopy.z * clamp((-2.0 - f_canopy.w) / 3.0, 0.0, 1.0));
	float specular = 0.5 * pbr_occlusion;
	// gfx.grass.natural: a blade of the sward is seen at grazing angles all over a meadow, where the reflection of the sky bleaches it;
	// the less so the drier it is (f_canopy.x, natural_plant())
	if (f_canopy.w < -1.5)
	{
		pbr_roughness = 0.9;
		specular *= clamp(f_canopy.x, 0.0, 1.0);
	}
#else
	float specular = 0.2;
#endif
	// gfx.grass.shade: a blade of the sward (grass_plant.glsl) has no highlight of its own, the blades lit as the ground under
	// them would shine together as one sheet
	if (f_canopy.x < -0.5)
		matte = true;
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
