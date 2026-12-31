#version 460 core
#define STAGE_FRAGMENT 1
// gfx.grass.light: the blades of grass.frag lit by the light of the pbr materials (light_common.glsl): the sun without the
// sharpened terminator, the roughness itself, the occlusion of the sky down in the sward
#define PBR_SURFACE 1
#define PBR_FULL_GRAZING 1
#include "grass_surface.glsl"
