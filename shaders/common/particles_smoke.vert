#version 460 core
#define STAGE_VERTEX 1
#include "bindings.glsl"
// the smoke of the gpu (gfx::gpu_particles): a billboard per particle the compute pass added to the draw, turned about the
// axis of the view by the rotation of the particle (as the particles of the cpu are built)

layout(location = 0) in vec4 v_place; // xyz: metres from the camera (world axes), w: size
layout(location = 1) in vec4 v_shape; // x: rotation, radians, yzw: velocity, m/s (world axes)
layout(location = 2) in vec4 v_color; // rgb: lit colour, a: opacity

layout(location = 3) out vec4 f_pos;
layout(location = 13) out vec4 f_color;
layout(location = 2) out vec2 f_coord;
// metres in front of the scene the particle fades out over, see particle_soft.glsl
layout(location = 16) out float f_soft;

layout(location = 4) out vec4 f_clip_pos;
layout(location = 5) out vec4 f_clip_future_pos;

#include "common.glsl"

// x: share of the size of the particle it fades out over in front of the scene (gfx.particles.soft), 0: none
#ifdef RENDERER_VULKAN
#define particle_soft pc.data[0]
#else
layout(location = 0) uniform vec4 particle_soft;
#endif

void main()
{
	// a triangle strip of four corners
	vec2 corner = vec2(float(VERTEX_INDEX & 1), float(VERTEX_INDEX >> 1)) - 0.5;
	float c = cos(v_shape.x);
	float s = sin(v_shape.x);
	vec2 offset = vec2(c * corner.x - s * corner.y, s * corner.x + c * corner.y) * v_place.w;
	f_pos = modelview * vec4(v_place.xyz, 1.0) + vec4(offset, 0.0, 0.0);
	f_clip_pos = projection * f_pos;
	// where the particle was in the frame the velocities point to. a faint one keeps to the motion of the world: what shows through it
	// takes most of the pixel, and its history is not to be looked for beside its place
	vec3 moved = mat3(modelview) * v_shape.yzw * (velocity_step() * smoothstep(0.1, 0.5, v_color.a));
	f_clip_future_pos = (projection * future) * (f_pos - vec4(moved, 0.0));

	gl_Position = f_clip_pos;
	f_coord = corner + 0.5;
	f_color = v_color;
	f_soft = particle_soft.x * 0.5 * v_place.w;
}
