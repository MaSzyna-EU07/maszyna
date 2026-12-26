// the crossfade of the levels of detail of a tree of TreeGenX (treegenx.lodfade, trees::lod_fade() in world/trees/treepool.h):
// before a bound between two levels the instances are drawn twice, by the level ending there and by the level starting there, and
// each pixel is shown by exactly one of them. which of the two a draw is of, the walk tells by the swaying of the model block
// (gfx::scene_walk::Lod_Fade()): 2 the level ending at the bound, 3 the level starting there; how far the instance is through the
// fade, 0 to 1, by the element [2][3] of its matrix (instance_lod_fade() in common.glsl). the same in shaders/ogl46 and shaders/vk14
#ifndef LOD_FADE_GLSL
#define LOD_FADE_GLSL

#if defined(STAGE_VERTEX)
layout(location = 23) flat out float f_lod_fade;

// every vertex shader of the materials writes it: positive the share of the pixels a level ending at the bound leaves, negative
// the share a level starting there shows, 0 for every other draw
void lod_fade_pass()
{
	float through = (swaying > 1.5) ? instance_lod_fade() : 0.0;
	f_lod_fade = (swaying > 2.5) ? -through : through;
}
#elif defined(STAGE_FRAGMENT)
layout(location = 23) flat in float f_lod_fade;

// the pixels the level of the draw doesn't show in the fade are left out, before anything is sampled. the noise is the interleaved
// gradient noise of the pixel (Jimenez 2014), the same for both levels, so where one leaves a pixel the other shows it
void lod_fade_test()
{
	if (f_lod_fade == 0.0)
		return;
	float noise = fract(52.9829189 * fract(dot(gl_FragCoord.xy, vec2(0.06711056, 0.00583715))));
	if ((f_lod_fade > 0.0) == (noise < abs(f_lod_fade)))
		discard;
}
#endif

#endif
