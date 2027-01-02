// the edge of the bed of a track breaking up into the ground beside it (world/SunkenTrackBed.h): Mark, the first of the user data of its
// vertices, goes from 0 where the bed is whole to -1 where nothing of it is left; 0 and more: any other surface. the edge is drawn
// blended over the ground, and its opacity goes by grains of soil laid on the surface (Coord, of its texture), so it neither ends in a
// line nor in a haze. the lit materials multiply their alpha_mult by it
#ifndef BED_FADE_GLSL
#define BED_FADE_GLSL

float bed_opacity = 1.0;

float bed_grain(vec2 place)
{
	return fract(sin(dot(place, vec2(127.1, 311.7))) * 43758.5453);
}

float bed_noise(vec2 place)
{
	vec2 cell = floor(place);
	vec2 share = fract(place);
	share = share * share * (3.0 - 2.0 * share);
	return mix(mix(bed_grain(cell), bed_grain(cell + vec2(1.0, 0.0)), share.x),
		mix(bed_grain(cell + vec2(0.0, 1.0)), bed_grain(cell + vec2(1.0, 1.0)), share.x), share.y);
}

// how much of the relief of its texture (the parallax mapping) the edge keeps: it's levelled before most of the edge is gone, as working it
// out is most of the cost of the pixels, and the ground under them is drawn too. of the ground of a sunk track and beside it
// (gl::model_ubs::SUNK_BED), uneven by itself, it goes with the distance as well, m, by where it would be about a pixel
float bed_relief(float mark, float distance)
{
	float near = (abs(cab_interior - 0.25) < 0.1) ? 1.0 - smoothstep(15.0, 30.0, distance) : 1.0;
	return near * (1.0 - smoothstep(0.1, 0.45, -mark));
}

void bed_fade(float mark, vec2 coord)
{
	if (mark > -0.004)
		return;
	vec2 step = max(abs(dFdx(coord)), abs(dFdy(coord)));
	float pixel = max(step.x, step.y);
	// grains finer than the pixel go to their mean
	vec3 shown = 1.0 - smoothstep(vec3(0.3), vec3(1.0), pixel * vec3(23.0, 71.0, 211.0));
	vec3 grains = mix(vec3(0.5), vec3(bed_noise(coord * 23.0), bed_noise(coord * 71.0), bed_noise(coord * 211.0)), shown);
	float grain = dot(grains, vec3(0.45, 0.33, 0.22));
	const float soft = 0.24;
	bed_opacity = 1.0 - smoothstep(-soft, soft, -mark - mix(soft, 1.0 - soft, grain));
	// nothing of it to see, so nothing to light
	if (bed_opacity < 0.01)
		discard;
}

// the opacity of the draw with it, for the materials
float bed_alpha_mult()
{
	return alpha_mult * bed_opacity;
}
#undef alpha_mult
#define alpha_mult bed_alpha_mult()
#endif
