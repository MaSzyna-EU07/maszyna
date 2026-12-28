#version 460 core
#define STAGE_FRAGMENT 1
#include "bindings.glsl"
// the ballast of a track of a pbr_parallax material faded into that of the tracks joined at its ends, all of them of one other
// pbr_parallax material (joined_*), see trackblend_pbr.glsl
#pragma texture(diffuse, 0, sRGB_A)
layout(MATERIAL_TEXTURE(0)) uniform sampler2D diffuse;
#pragma texture(normalmap, 1, RGBA)
layout(MATERIAL_TEXTURE(1)) uniform sampler2D normalmap;
#pragma texture(orm, 2, RGBA)
layout(MATERIAL_TEXTURE(2)) uniform sampler2D orm;
#pragma texture(heightmap, 3, R)
layout(MATERIAL_TEXTURE(3)) uniform sampler2D heightmap;
#pragma texture(joined_diffuse, 4, sRGB_A)
layout(MATERIAL_TEXTURE(4)) uniform sampler2D joined_diffuse;
#pragma texture(joined_normalmap, 5, RGBA)
layout(MATERIAL_TEXTURE(5)) uniform sampler2D joined_normalmap;
#pragma texture(joined_orm, 6, RGBA)
layout(MATERIAL_TEXTURE(6)) uniform sampler2D joined_orm;
#pragma texture(joined_heightmap, 7, R)
layout(MATERIAL_TEXTURE(7)) uniform sampler2D joined_heightmap;
#include "trackblend_pbr.glsl"
