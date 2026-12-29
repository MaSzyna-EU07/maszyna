// how the files of shaders/common/ declare what they take from the renderer, for the opengl 4.6 renderer: vk14/bindings.glsl gives the
// same names for the other one. a shader of shaders/common/ includes it right after the defines of its stage and layout
// (only macros here: what reads the blocks of the scene, of the draw or the settings includes common.glsl or settings.glsl too)
#ifndef BINDINGS_GLSL
#define BINDINGS_GLSL

// the place of a resource, inside of a layout():
// a texture of the material (the unit of its #pragma texture), a texture of a pass of the post-processing
#define MATERIAL_TEXTURE(unit) binding = unit
#define POST_TEXTURE(unit) binding = unit
// what the passes share: the constants *_TEX, *_UBO and *_SSBO of the renderer
#define PASS_BINDING(place) binding = place
// what a compute kernel is given: its binding in the set of the kernel (vulkan), its binding point or unit (opengl)
#define KERNEL_BINDING(setbinding, unit) binding = unit

// the parameters of a compute kernel, KERNEL_CONSTANT(location, type, name) each: loose uniforms here, the push constants of
// vulkan, or a block at a binding of the set of the kernel where they are more than those hold (KERNEL_BLOCK_BEGIN). the block
// is laid out in their order, so the order is as much a part of the interface as the locations
#define KERNEL_CONSTANTS_BEGIN
#define KERNEL_BLOCK_BEGIN(setbinding)
#define KERNEL_CONSTANT(place, type, name) layout(location = place) uniform type name;
#define KERNEL_CONSTANTS_END

#define VERTEX_INDEX gl_VertexID

// the names of the bindings of the blocks as the vulkan renderer has them
#define ATMOSPHERE_UBO ATMOSPHERE_UBO_BINDING
#define WEATHER_UBO WEATHER_UBO_BINDING
#define EXPOSURE_SSBO EXPOSURE_SSBO_BINDING
#define WATER_SSBO WATER_SSBO_BINDING
#define RAIN_CELLS_SSBO RAIN_CELLS_SSBO_BINDING

#endif
