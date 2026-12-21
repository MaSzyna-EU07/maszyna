#version 460 core
// a depth copied to another one by drawing it (gfx.vulkan.depthcopydraw), in place of the copy commands: some drivers spoil a depth
// image written by a copy. every texel goes as it is, so the copy holds the very same values as the one of the copy commands.
// with COPY_DEPTH_LAYERS the six faces of a cube at once (multiview): the face of the view read from the layer of the same number
#ifdef COPY_DEPTH_LAYERS
#extension GL_EXT_multiview : require
#endif
#define STAGE_FRAGMENT 1
#define LAYOUT_POST 1
#include "common.glsl"
layout(location = 14) in vec2 f_coords;

#ifdef COPY_DEPTH_LAYERS
layout(set = POST_SET, binding = POST_TEXTURE_FIRST + 0) uniform sampler2DArray source_depth;
#else
layout(set = POST_SET, binding = POST_TEXTURE_FIRST + 0) uniform sampler2D source_depth;
#endif

void main()
{
#ifdef COPY_DEPTH_LAYERS
    gl_FragDepth = texelFetch(source_depth, ivec3(ivec2(gl_FragCoord.xy), int(gl_ViewIndex)), 0).r;
#else
    gl_FragDepth = texelFetch(source_depth, ivec2(gl_FragCoord.xy), 0).r;
#endif
}
