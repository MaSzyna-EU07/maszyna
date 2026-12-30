// the parameters of the culling of the instances (common/instance_cull.comp), for the vulkan 1.4 renderer: a block of the kernel, which has the planes along the
// light of a cascade as well (INSTANCE_CULL_SIDES)
#define INSTANCE_CULL_SIDES 1
// the parameters of the kernel (a block of the ring of the frame: more of them than the push constants hold)
layout(std140, set = COMPUTE_SET, binding = 7) uniform kernel_block
{
	// rotation of the view of the pass: the instances are placed relative to its camera
	mat4 view;
	// planes of the frustum of the pass, relative to its camera
	vec4 planes[6];
	// x: scale of the squared distance, y: added to it past the range test, z: range of the scaled distance before the
	// addition (reflections), w: squared draw range
	vec4 distance_params;
	// x: zoom factor, y: 1 when instances of models with light points are kept however small in the view
	vec4 size_params;
	// occlusion test: projection of the pass, x: on, y: levels of the pyramid, zw: size of its first level
	mat4 hiz_projection;
	ivec4 hiz_params;
	// xy: size of the depth the pyramid was made from, pixels
	vec4 hiz_screen;
	// x: two phases, stage 1 takes only the instances seen in the previous frame
	uvec4 phases;
	// planes along the light of a cascade of the sun shadows (cFrustum::sides()), relative to the camera; the ones not used
	// leave nothing out
	vec4 sides[8];
};
// the parameters which change from stage to stage (push constants). x: jobs, y: records in all jobs, z: entries, w: stage
layout(push_constant) uniform kernel_constants
{
	uvec4 counts;
};

// depth pyramid, farthest (smallest, reversed) depth per texel
layout(set = COMPUTE_SET, binding = 6) uniform sampler2D hiz;
