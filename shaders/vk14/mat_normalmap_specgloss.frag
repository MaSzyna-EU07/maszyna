#version 460 core
#define STAGE_FRAGMENT 1
#include "common.glsl"
layout(location = 0) in vec3 f_normal;
layout(location = 2) in vec2 f_coord;
layout(location = 3) in vec4 f_pos;
layout(location = 8) in mat3 f_tbn;
layout(location = 22) flat in vec2 f_dust_rail;

layout(location = 4) in vec4 f_clip_pos;
layout(location = 5) in vec4 f_clip_future_pos;


layout(location = 0) out vec4 out_color;
#ifdef NO_MOTION_OUTPUT
// a pass without the velocity target: the writes go nowhere
vec4 out_motion;
#else
layout(location = 1) out vec4 out_motion;
#endif

#pragma param(color, 0, 0, 4, diffuse)
#pragma param(diffuse, 1, 0, 1, diffuse)
#pragma param(specular, 1, 1, 1, specular)
#pragma param(reflection, 1, 2, 1, one)
#pragma param(glossiness, 1, 3, 1, glossiness)
// the dust of the catenary (dust.glsl, world/catenary_dust.h): how much of it the material takes. 0 (not given): the parts of the
// catenary (with the rails of their pole) 1, the rest none; a negative value: none
#pragma param(dust, 2, 0, 1, zero)

#pragma texture(diffuse, 0, sRGB_A)
layout(set = MATERIAL_SET, binding = MATERIAL_TEXTURE_FIRST + 0) uniform sampler2D diffuse;

#pragma texture(normalmap, 1, RGBA)
layout(set = MATERIAL_SET, binding = MATERIAL_TEXTURE_FIRST + 1) uniform sampler2D normalmap;

#pragma texture(specgloss, 2, RGBA)
layout(set = MATERIAL_SET, binding = MATERIAL_TEXTURE_FIRST + 2) uniform sampler2D specgloss;


#define NORMALMAP
#include "light_common.glsl"
#include "apply_fog.glsl"
#include "dust.glsl"
#include "tonemapping.glsl"

void main()
{
	vec4 tex_color = surface_texture(diffuse, f_coord);

	bool alphatestfail = ( opacity >= 0.0 ? (tex_color.a < opacity) : (tex_color.a >= -opacity) );
	if(alphatestfail)
		discard;
	snow_foliage_from(diffuse, f_coord);
//	if (tex_color.a < opacity)
//		discard;

	vec3 fragcolor = ambient;

	vec3 normal;
	normal.xy = (texture(normalmap, f_coord).rg * 2.0 - 1.0);
	normal.z = sqrt(1.0 - clamp((dot(normal.xy, normal.xy)), 0.0, 1.0));
	vec3 fragnormal = normalize(f_tbn * normalize(normal.xyz));
	float reflectivity = param[1].z * texture(normalmap, f_coord).a;
	float specularity = texture(specgloss, f_coord).r;
	glossiness = texture(specgloss, f_coord).g * abs(param[1].w);
	metalic = texture(specgloss, f_coord).b;

	// the dust of the catenary over the texture: duller, less metal, less of the surroundings reflected
	float dust = dust_amount(f_pos.xyz, fragnormal, f_dust_rail, param[2].x);
	if (dust > 0.0)
	{
		tex_color.rgb = mix(tex_color.rgb, dust_color.rgb, dust);
		glossiness *= 1.0 - dust * dust_params2.x;
		metalic *= 1.0 - dust * dust_params2.y;
		reflectivity *= 1.0 - dust * dust_params2.z;
	}
	// the snow on them in winter, over the dust
	// bend of the surface for the snow (1 / radius, from the screen derivatives - only here, dust.glsl goes into every stage)
	// from the normal of the mesh, not of the normal map: close up its detail changes from pixel to pixel and looked like a thin rod,
	// so the snow went away up close (Jan 2026-12-05: "białe znika")
	vec3 snow_up = normalize(mat3(inv_view) * normalize(f_normal));
	vec3 snow_world = mat3(inv_view) * f_pos.xyz;
	float snow_bend = length(fwidth(snow_up)) / max(length(fwidth(snow_world)), 1e-4);
	float snow = snow_amount(f_pos.xyz, normalize(f_normal), f_dust_rail, param[2].x, snow_bend);
	if (snow > 0.0)
	{
		tex_color.rgb = mix(tex_color.rgb, snow_color.rgb, snow);
		// snow is rough and lit diffusely: the highlights of the metal go with the gloss (Jan 2026-12-05: still shone through)
		glossiness *= 1.0 - snow * snow_params2.x;
		specularity *= 1.0 - snow * snow_params2.x;
		metalic *= 1.0 - snow * snow_params2.y;
		reflectivity *= 1.0 - snow * snow_params2.z;
	}
	// the snow has its own relief: it covers the detail of the normal map and its lumps bend the normal (surface gradient from the
	// screen derivatives of its height - outside the if, the derivatives need all the fragments of the quad)
	float snow_h = snow_height(f_pos.xyz, snow);
	vec3 snow_dx = dFdx(f_pos.xyz);
	vec3 snow_dy = dFdy(f_pos.xyz);
	float snow_hx = dFdx(snow_h);
	float snow_hy = dFdy(snow_h);
	if (snow > 0.0)
	{
		vec3 snow_base = normalize(mix(fragnormal, normalize(f_normal), snow));
		vec3 snow_r1 = cross(snow_dy, snow_base);
		vec3 snow_r2 = cross(snow_base, snow_dx);
		float snow_det = dot(snow_dx, snow_r1);
		vec3 snow_grad = sign(snow_det) * (snow_hx * snow_r1 + snow_hy * snow_r2);
		if (abs(snow_det) > 1e-12)
			snow_base = normalize(abs(snow_det) * snow_base - snow_grad);
		fragnormal = snow_base;
	}

	fragcolor = apply_lights(fragcolor, fragnormal, tex_color.rgb, reflectivity, specularity, shadow_tone);

	vec4 color = vec4(apply_fog(fragcolor), tex_color.a * alpha_mult);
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
        vec2 a = (f_clip_future_pos.xy / f_clip_future_pos.w) * 0.5 + 0.5;;
        vec2 b = (f_clip_pos.xy / f_clip_pos.w) * 0.5 + 0.5;;
        
        out_motion = vec4(a - b, 0.0f, 0.0f);
	}
}
