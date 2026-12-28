// gfx.grass.light (gl::scene_ubs::vegetation): the grass and the plants of the scenery, the materials of shadowlessnormalmap and
// sunlessnormalmap, in shades by their place, so a meadow of the same tufts isn't one green. smooth in the place, with no edges a
// tuft could flicker across as the camera moves; the waves a few metres long, yellower or bluer, lighter or darker
#ifndef PLANT_SHADE_GLSL
#define PLANT_SHADE_GLSL

// the colour the texture of the plant is multiplied by; ViewPos: the place of the fragment in the space of the view, Colour: of the
// texture. the shift goes with how coloured the texture is, so the white bark of a birch and the snow of the winter textures keep
// theirs
vec3 plant_shade(vec3 viewpos, vec3 colour)
{
	if (vegetation.x < 0.5)
		return vec3(1.0);
	vec2 at = camera_hi.xz + (camera_lo.xyz + mat3(inv_view) * viewpos).xz;
	float light = 1.0 + 0.12 * sin(dot(at, vec2(0.53, 0.21)) + 2.0 * sin(dot(at, vec2(-0.17, 0.47))));
	float hue = sin(dot(at, vec2(0.23, -0.51)) + 2.0 * sin(dot(at, vec2(0.41, 0.13))));
	float top = max(colour.r, max(colour.g, colour.b));
	float saturation = (top - min(colour.r, min(colour.g, colour.b))) / max(top, 1e-3);
	return mix(vec3(1.0), light * vec3(1.0 + 0.14 * hue, 1.0 + 0.04 * hue, 1.0 - 0.2 * hue), clamp(saturation * 2.0, 0.0, 1.0));
}

#endif
