#version 460 core
#define STAGE_FRAGMENT 1
#include "common.glsl"
// the ballast of a track of a pbr_parallax material faded into those of the tracks joined at its ends, of several materials or of
// other kinds: their colours alone, over the relief of the track, see trackblend_pbr.glsl
#define TRACKBLEND_COLOUR
#pragma texture(diffuse, 0, sRGB_A)
layout(set = MATERIAL_SET, binding = MATERIAL_TEXTURE_FIRST + 0) uniform sampler2D diffuse;
#pragma texture(normalmap, 1, RGBA)
layout(set = MATERIAL_SET, binding = MATERIAL_TEXTURE_FIRST + 1) uniform sampler2D normalmap;
#pragma texture(orm, 2, RGBA)
layout(set = MATERIAL_SET, binding = MATERIAL_TEXTURE_FIRST + 2) uniform sampler2D orm;
#pragma texture(heightmap, 3, R)
layout(set = MATERIAL_SET, binding = MATERIAL_TEXTURE_FIRST + 3) uniform sampler2D heightmap;
#pragma texture(diffuse1, 4, sRGB_A)
layout(set = MATERIAL_SET, binding = MATERIAL_TEXTURE_FIRST + 4) uniform sampler2D diffuse1;
#pragma texture(diffuse2, 5, sRGB_A)
layout(set = MATERIAL_SET, binding = MATERIAL_TEXTURE_FIRST + 5) uniform sampler2D diffuse2;
#pragma texture(diffuse3, 6, sRGB_A)
layout(set = MATERIAL_SET, binding = MATERIAL_TEXTURE_FIRST + 6) uniform sampler2D diffuse3;
#include "trackblend_pbr.glsl"
