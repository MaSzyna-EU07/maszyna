#version 460 core
#define STAGE_FRAGMENT 1
#include "bindings.glsl"
// laid over the sky after the dome, the stars, the sun and the moon (the weather of the renderer): the clouds (clouds_march.comp)
// and the fog in front of them, which hides the sky and the clouds towards the horizon. blended with (1, source alpha): the colour is
// what the clouds and the fog add, the alpha what they let through of the sky behind.
// mode 0: no clouds, 1: the clouds of the main view (an image over the screen), 2: the panorama of the clouds around the camera

layout(location = 14) in vec2 f_coords;

#include "common.glsl"
#include "fog_volume.glsl"
#include "tonemapping.glsl"

// the clouds of the view or the panorama. inverse_projection: the clip space to the view space of the camera of the pass,
// view_to_world: the view space to world axes
#ifdef RENDERER_VULKAN
layout(MATERIAL_TEXTURE(0)) uniform sampler2D clouds;
#define inverse_projection mat4(pc.data[0], pc.data[1], pc.data[2], pc.data[3])
#define view_to_world inv_view
#define mode int(pc.data[4].x)
#else
layout(binding = CLOUD_TEX) uniform sampler2D clouds;
layout(location = 0) uniform mat4 inverse_projection;
layout(location = 1) uniform mat4 view_to_world;
layout(location = 2) uniform int mode;
#endif

layout(location = 0) out vec4 out_color;
#include "motion_output.glsl"

// as in clouds_march.comp
const float PANORAMA_LOW = -0.1;

void main()
{
	vec4 near = inverse_projection * vec4(f_coords * 2.0 - 1.0, 1.0, 1.0);
	vec3 direction = normalize(mat3(view_to_world) * normalize(near.xyz / near.w));
	vec4 cloud = vec4(0.0, 0.0, 0.0, 1.0);
	if (mode == 1)
		cloud = textureLod(clouds, f_coords, 0.0);
	else if (mode == 2)
	{
		// the panorama is made in the local axes of the body at the camera (gl::scene_ubs::world_frame)
		vec3 local = mat3(world_frame) * direction;
		float elevation = asin(clamp(local.y, -1.0, 1.0));
		float v = sqrt(clamp((elevation - PANORAMA_LOW) / (0.5 * WEATHER_PI - PANORAMA_LOW), 0.0, 1.0));
		float u = atan(local.x, local.z) / (2.0 * WEATHER_PI);
		cloud = textureLod(clouds, vec2(fract(u), v), 0.0);
	}
	// the sky and the clouds are far: the fog all the way, without the haze the atmosphere has already (the clouds got it)
	vec4 fog = fog_sky(near.xyz / near.w, gl_FragCoord.xy);
	vec3 color = fog.rgb + fog.a * cloud.rgb;
	float through = fog.a * cloud.a;
	if (POSTFX_ENABLED)
	{
		out_color = vec4(color, through);
	}
	else
	{
		out_color = vec4(tonemap(vec4(color, 1.0)).rgb, through);
	}
	if (MOTIONBLUR_ENABLED)
	{
		out_motion = vec4(0.0);
	}
}
