#version 460 core
#define STAGE_FRAGMENT 1
#include "common.glsl"
// rain and snow of the gpu (gfx::gpu_particles, particles_precipitation.vert): a streak rounded at its ends, fainter towards
// its tail, in the colour the compute pass lit it with, faded in front of the scene, fogged

layout(location = 3) in vec4 f_pos;
layout(location = 13) in vec4 f_color;
layout(location = 17) in vec4 f_streak;
layout(location = 16) in float f_soft;
layout(location = 18) in float f_flake;

layout(location = 4) in vec4 f_clip_pos;
layout(location = 5) in vec4 f_clip_future_pos;

#include "common.glsl"
#include "apply_fog.glsl"
#include "tonemapping.glsl"
#include "particle_soft.glsl"

layout(location = 0) out vec4 out_color;
#ifdef NO_MOTION_OUTPUT
// a pass without the velocity target: the writes go nowhere
vec4 out_motion;
#else
layout(location = 1) out vec4 out_motion;
#endif

// the random numbers of a flake, 0..1, by its number and a layer
vec4 flake_random(float number, float layer)
{
	return fract(sin(vec4(number * 12.9898 + layer * 78.233, number * 39.346 + layer * 11.135, number * 73.156 + layer * 52.235,
	                      number * 94.673 + layer * 31.913)) * 43758.5453);
}

// how much of a flake covers a place of it (P: in its radii from its middle, Soft: the width of its edge, in its radii): not a round
// dot but a loose clump of a few crystals, each with six arms and the lace between them thinner, the clump turned its own way
float flake_cover(vec2 p, float number, float soft)
{
	vec4 turn = flake_random(number, 0.0);
	float angle = turn.x * 6.2831853;
	p = mat2(cos(angle), sin(angle), -sin(angle), cos(angle)) * p;
	float clear = 1.0;
	for (int i = 0; i < 4; ++i)
	{
		vec4 r = flake_random(number, float(i + 1));
		vec2 centre = (r.xy * 2.0 - 1.0) * 0.38;
		float size = mix(0.28, 0.5, r.z);
		vec2 d = p - centre;
		float dist = length(d);
		// atan(0, 0) is undefined (NaN on some drivers): a pixel of NaN the post-processing smears over the screen
		float theta = ((dist > 1e-6) ? atan(d.y, d.x) : 0.0) + r.w * 6.2831853;
		// the six arms: the outline reaches further along them, and they hold more of the ice than the lace between
		float arms = pow(abs(cos(3.0 * theta)), 6.0);
		float rim = size * (0.72 + 0.28 * arms);
		float body = 1.0 - smoothstep(rim - soft, rim + soft, dist);
		float lace = mix(0.35, 1.0, max(arms, 1.0 - smoothstep(0.0, 0.45 * size, dist)));
		clear *= 1.0 - body * lace * mix(0.7, 1.0, turn.y);
	}
	return 1.0 - clear;
}

void main()
{
	// the place from the axis of the streak, in its radii
	float along = clamp(f_streak.y, 0.0, f_streak.w);
	vec2 local = vec2(f_streak.x, f_streak.y - along) / max(f_streak.z, 1e-6);
	float offaxis = length(local);
	float cover = 1.0 - smoothstep(0.35, 1.0, offaxis);
	// a flake big enough on the screen to be seen (its radius in pixels) is drawn as one, its edge a pixel wide; a drop and a far
	// flake stay a round streak
	float pixels = f_streak.z / max(fwidth(f_streak.x), 1e-6);
	if ((f_flake > 0.5) && (pixels > 3.0))
		cover = mix(cover, flake_cover(local, f_flake, max(1.5 / pixels, 0.02)), smoothstep(3.0, 8.0, pixels));
	float alpha = f_color.a * cover;
	alpha *= mix(1.0, 0.4, along / max(f_streak.w, 1e-6));
	alpha *= particle_soft_fade(f_soft, -f_pos.z);
	// written as "not above zero", so a NaN is left out too
	if (!(alpha > 0.0))
		discard;
	vec4 color = vec4(apply_fog(f_color.rgb), alpha);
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

		out_motion = vec4(a - b, 0.0f, alpha * alpha_mult);
	}
}
