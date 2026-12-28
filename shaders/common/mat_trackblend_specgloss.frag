#version 460 core
#define STAGE_FRAGMENT 1
#include "bindings.glsl"
// the rails and the ballast of a track of a material with normal and specgloss maps faded into those of the tracks joined at its ends, see trackblend.glsl
#define TRACKBLEND_NORMALMAP 1
#define TRACKBLEND_SPECGLOSS 1
#pragma texture(diffuse, 0, sRGB_A)
layout(MATERIAL_TEXTURE(0)) uniform sampler2D diffuse;
#pragma texture(diffuse1, 1, sRGB_A)
layout(MATERIAL_TEXTURE(1)) uniform sampler2D diffuse1;
#pragma texture(diffuse2, 2, sRGB_A)
layout(MATERIAL_TEXTURE(2)) uniform sampler2D diffuse2;
#pragma texture(normalmap, 3, RGBA)
layout(MATERIAL_TEXTURE(3)) uniform sampler2D normalmap;
#pragma texture(normalmap1, 4, RGBA)
layout(MATERIAL_TEXTURE(4)) uniform sampler2D normalmap1;
#pragma texture(normalmap2, 5, RGBA)
layout(MATERIAL_TEXTURE(5)) uniform sampler2D normalmap2;
#pragma texture(specgloss, 6, RGBA)
layout(MATERIAL_TEXTURE(6)) uniform sampler2D specgloss;
#include "trackblend.glsl"
