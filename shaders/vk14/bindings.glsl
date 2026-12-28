// how the files of shaders/common/ declare what they take from the renderer, for the vulkan 1.4 renderer: ogl46/bindings.glsl gives the
// same names for the other one. a shader of shaders/common/ includes it right after the defines of its stage and layout
// (LAYOUT_*, see common.glsl, which has the sets and the bindings)
#ifndef BINDINGS_GLSL
#define BINDINGS_GLSL

#include "common.glsl"

// for the few places where the parameters of a draw come another way than in the opengl renderer
#define RENDERER_VULKAN 1

// the place of a resource, inside of a layout():
// a texture of the material (the unit of its #pragma texture), a texture of a pass of the post-processing
#define MATERIAL_TEXTURE(unit) set = MATERIAL_SET, binding = MATERIAL_TEXTURE_FIRST + unit
#define POST_TEXTURE(unit) set = POST_SET, binding = POST_TEXTURE_FIRST + unit
// what the passes share: the constants *_TEX, *_UBO and *_SSBO of the renderer
#define PASS_BINDING(place) set = PASS_SET, binding = place
// what a compute kernel is given: its binding in the set of the kernel (vulkan), its binding point or unit (opengl)
#define KERNEL_BINDING(setbinding, unit) set = COMPUTE_SET, binding = setbinding

// the parameters of a compute kernel, KERNEL_CONSTANT(location, type, name) each: the push constants here, or a block at a
// binding of the set of the kernel where they are more than those hold (KERNEL_BLOCK_BEGIN), and loose uniforms in opengl. the
// block is laid out in their order, so the order is as much a part of the interface as the locations
#define KERNEL_CONSTANTS_BEGIN layout(push_constant) uniform kernel_constants {
#define KERNEL_BLOCK_BEGIN(setbinding) layout(std140, set = COMPUTE_SET, binding = setbinding) uniform kernel_block {
#define KERNEL_CONSTANT(place, type, name) type name;
#define KERNEL_CONSTANTS_END };

#define VERTEX_INDEX gl_VertexIndex

#endif
