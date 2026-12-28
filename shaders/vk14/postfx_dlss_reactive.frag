#version 460 core
#define STAGE_FRAGMENT 1
#define LAYOUT_POST 1
#include "common.glsl"
// the mask of what is drawn without a velocity and a depth of its own (the smoke, the rain, the glass, the glow of the lamps, the
// water), for dlss and fsr (gfx.upscaler.reactivemask): the more the translucent parts changed the colour of a pixel, the more of the
// frame and the less of the history it takes. param is pc.data of the push constants: param[0].x 1 where the opaque parts of the cab
// were drawn over the rain, .y 1 if the automatic exposure is applied (exposure_ssbo of common.glsl), .z the fixed exposure multiplier
layout(location = 0) out vec4 out_reactive;

// the finished colour of the scene
#pragma texture(color_tex, 0, RGB)
layout(set = POST_SET, binding = POST_TEXTURE_FIRST + 0) uniform sampler2D color_tex;
// the colour before the translucent parts
#pragma texture(opaque_tex, 1, RGB)
layout(set = POST_SET, binding = POST_TEXTURE_FIRST + 1) uniform sampler2D opaque_tex;
// the colour before the opaque parts of the cab and after them, with param[0].x
#pragma texture(outside_tex, 2, RGB)
layout(set = POST_SET, binding = POST_TEXTURE_FIRST + 2) uniform sampler2D outside_tex;
#pragma texture(cab_tex, 3, RGB)
layout(set = POST_SET, binding = POST_TEXTURE_FIRST + 3) uniform sampler2D cab_tex;

// a pixel never takes the frame alone (the guide of the fsr upscaler), and a change below the first of these isn't counted: a clear
// pane would take the anti-aliasing from the whole of the view through it
const float MOST_REACTIVE = 0.9;
const float LEAST_CHANGE = 0.1;
// the changes in the darkness are measured against this much of the white of the display
const float DARKNESS = 0.01;

float largest(vec3 c)
{
	return max(c.r, max(c.g, c.b));
}

float reactive(vec3 before, vec3 after)
{
	float scale = param[0].z;
	if (param[0].y > 0.5 && exposure > 0.0)
		scale *= exposure;
	float change = scale * largest(abs(after - before)) / max(scale * max(largest(before), largest(after)), DARKNESS);
	// written as "above", so a NaN is left out too
	return (change > LEAST_CHANGE) ? MOST_REACTIVE * smoothstep(LEAST_CHANGE, 1.0, change) : 0.0;
}

void main()
{
	ivec2 pixel = ivec2(gl_FragCoord.xy);
	vec3 color = texelFetch(color_tex, pixel, 0).rgb;
	vec3 opaque = texelFetch(opaque_tex, pixel, 0).rgb;
	float result = 0.0;
	if (param[0].x > 0.5)
	{
		// the cab hides the rain where it was drawn, and what came after it is its own glass
		vec3 outside = texelFetch(outside_tex, pixel, 0).rgb;
		vec3 cab = texelFetch(cab_tex, pixel, 0).rgb;
		result = reactive(cab, color);
		if (outside == cab)
			result = max(result, reactive(opaque, outside));
	}
	else
	{
		result = reactive(opaque, color);
	}
	out_reactive = vec4(result, 0.0, 0.0, 1.0);
}
