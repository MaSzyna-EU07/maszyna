#version 460 core
#define STAGE_FRAGMENT 1
#include "common.glsl"
// butterflies and flies over the grass (insects.vert): the wings from the atlas fx/butterflies (rgb, a magenta background keyed
// out), the flies drawn here; and the moths at the lamps (moths.vert), the texture of their material at the same unit. lit like
// the rest of the scene

layout(location = 0) in vec3 f_normal;
layout(location = 2) in vec2 f_coord;
layout(location = 3) in vec4 f_pos;
layout(location = 4) in vec4 f_clip_pos;
layout(location = 5) in vec4 f_clip_future_pos;
layout(location = 18) flat in vec4 f_insect;

layout(set = MATERIAL_SET, binding = MATERIAL_TEXTURE_FIRST + 4) uniform sampler2D butterflies;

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

// the background of the atlas, keyed out (the atlas has no alpha)
const vec3 KEY = vec3(1.0, 0.0, 1.0);

void main()
{
	vec3 albedo;
	float specular = 0.15;
	if (f_insect.x > 1.5)
	{
		// a moth (moths.vert): the diffuse texture of animals/cmy, as its material has it, no gloss (Specular: 0 0 0)
		albedo = texture(butterflies, f_coord).rgb;
		specular = 0.0;
	}
	else if (f_insect.x < 0.5)
	{
		// a wing of a butterfly: its picture, the magenta around it left out; along the edges the picture is a blend with the
		// magenta (the filtering), taken out of the colour
		vec3 c = texture(butterflies, f_coord, -0.5).rgb;
		float key = clamp(min(c.r, c.b) - c.g, 0.0, 1.0);
		if (key > 0.5)
			discard;
		albedo = clamp((c - KEY * key) / (1.0 - key), vec3(0.0), vec3(1.0));
	}
	else
	{
		// a fly: a dark body and its two wings, a blur of grey
		vec2 p = f_coord;
		float body = length(p * vec2(1.8, 1.0));
		float wings = min(length((p - vec2(0.45, 0.25)) * vec2(1.0, 1.6)), length((p - vec2(-0.45, 0.25)) * vec2(1.0, 1.6)));
		if (body < 0.55)
			albedo = vec3(0.018, 0.017, 0.015);
		else if (wings < 0.42)
			albedo = vec3(0.16, 0.17, 0.17);
		else
			discard;
	}
	vec3 fragnormal = normalize(f_normal);
	glossiness = phong_glossiness(12.0);
	metalic = 0.0;
	vec3 fragcolor = apply_lights(ambient, fragnormal, albedo, 0.0, specular, shadow_tone);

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
