// the water on the windscreens (gfx::windscreen_water, gl::WATER_* in gl/ubo.h): what the passes of the simulation (water_*.comp)
// keep and the glasses (mat_rain_windscreen.frag) read. a glass is a material of mat_rain_windscreen in the cab of the train, a
// slot of the storage; its drops lie in the coordinates of its texture (uv), as its mask of the wipers does, so they stay where
// they lie on the glass whatever the vehicle and the camera do. the map of the glass tells what a step of the uv is along the
// glass (metres, in the space of the model of the cab) and where the blades go over it; the drops are looked up through a grid
// of cells over the uv, each listing the drops which reach into it; the wetted paths are marked on a map of their own with the
// time the water went there

#ifndef WATER_GLSL
#define WATER_GLSL

#include "bindings.glsl"

struct water_drop_s
{
	// xy: the place, uv; z: the water, mm3 (0: no drop there); w: seconds it lies on the glass
	vec4 place;
	// xy: the velocity, uv per second; z: random 0 .. 1, its shape; w: 0 .. 1 how far it melted from a flake of snow (1: water)
	vec4 motion;
};

// the storage of the water, two views of the same whole buffer: as words and, for the passes, as vectors. what it holds and where
// is said by gl/ubo.h (gl::WATER_*_WORD, gl::WATER_*_VECTOR: the first word or vector of a part), a part is only ever reached
// through one of the views in a program. the arrays have no size on purpose: with the parts declared as arrays of their sizes
// (hundreds of thousands of elements) the NVIDIA driver took 15 to 45 s to link each of the programs, 4.5 minutes for all of them
// at the first start of a new version
//
// the vectors:
// - WATER_HEADER_VECTOR, one of every glass: x 1 when it's simulated, y seconds its simulation runs (the time of the wetted
//   paths), z 1 when there's a map of its snow, w the latest of the maps
// - WATER_DROPS_VECTOR, two of every drop: water_drop_s
// - WATER_AXES_VECTOR, two of every texel of the map: xyz the step along the glass for a step of u (metres), w 1 on the glass, 0.5
//   next to it (the edges spread out, for the filtering), 0 elsewhere; xyz the same for v, w 1 when the cross product of the two
//   points out of the cab, -1 when it points in
// - WATER_BLADES_VECTOR, one of every texel of the map: the mask of the wipers baked into it, the place of a blade over its sweep
//   at which it goes over the texel, 0 where it doesn't reach
// - WATER_EXTRA_VECTOR, one of every drop: x the way it went since it left a droplet behind, metres; y the way it goes on before
//   it leaves the next one, metres
// the words:
// - WATER_COUNTS_WORD, four of every glass: the first the drops on it, the others unused
// - WATER_STATE_WORD, one of every drop: 0 the place is free, else bit 0 set, bits 1 .. 3 the blade carrying it (1 + its number, 0
//   none), bit 4 set when the blade carries it towards the far end of its sweep
// - WATER_TARGET_WORD, one of every drop: the drop it flows into (itself when none)
// - WATER_GATHER_WORD, four (signed) of every drop: what flowed into it, the water (1e-4 mm3) and the moment of the places of the
//   drops about its own (1e-6 uv mm3)
// - WATER_CELLS_WORD: the grids of the glasses, WATER_GRID x WATER_GRID cells each: the counts of the drops of the cells, then the
//   drops of each cell (WATER_CELL_DROPS for a cell, the ones over the count aren't there)
// - WATER_TRAIL_WORD: the wetted paths of the glasses, WATER_TRAIL x WATER_TRAIL each: in the upper 24 bits 1 + the time the water
//   went over the texel last, 1/2 s (0: never), in the lower 8 how near the middle of the path the texel is, 0 .. 255 (filtered
//   between the texels the edges of the paths come out smooth wherever they go across the texels; the time is coarse, so a drop
//   going along leaves the nearness of its whole passage, not of the step which happened to come last)
// - WATER_SNOW_WORD, WATER_LAYER_INFO_WORD, WATER_LAYER_WORD: the snow, see below
#if defined(STAGE_COMPUTE)
layout(std430, KERNEL_BINDING(0, WATER_SSBO_BINDING)) buffer water_ssbo
{
	uint water_words[];
};
layout(std430, KERNEL_BINDING(2, WATER_VECTORS_SSBO_BINDING)) buffer water_vectors_ssbo
{
	vec4 water_vectors[];
};

vec4 water_vector(uint index)
{
	return water_vectors[index];
}
#else
layout(std430, PASS_BINDING(WATER_SSBO)) readonly buffer water_ssbo
{
	uint water_words[];
};

// the glasses read few vectors, so they put them together from the words and need no binding for the other view
vec4 water_vector(uint index)
{
	uint word = index * 4u;
	return uintBitsToFloat(uvec4(water_words[word], water_words[word + 1u], water_words[word + 2u], water_words[word + 3u]));
}
#endif

// the snow on a glass of the snow (water_snow.comp, mat_snow_windscreen.frag): two maps of WATER_MAP x WATER_MAP texels, two uint a texel (halves: x the snow, mm, y the water, mm, z how packed the snow is 0 .. 1, w random
// 0 .. 1, the shape of its flakes); a step reads one and writes the other, the header of the glass says which one is the latest
// (z 1 when there's a map of the snow, w the map)
uint water_snow_base(uint slot, uint map)
{
	return WATER_SNOW_WORD + (map * uint(WATER_SLOTS) + slot) * uint(WATER_MAP * WATER_MAP * 2);
}

// a texel of a map of the snow, nothing outside the map
vec4 water_snow_texel(uint slot, uint map, ivec2 texel)
{
	if (any(lessThan(texel, ivec2(0))) || any(greaterThanEqual(texel, ivec2(WATER_MAP))))
		return vec4(0.0);
	uint index = water_snow_base(slot, map) + 2u * uint(texel.y * WATER_MAP + texel.x);
	return vec4(unpackHalf2x16(water_words[index]), unpackHalf2x16(water_words[index + 1u]));
}

// the snow of a glass laid together (water_snowlayer.comp, read by mat_snow_windscreen.frag), after the maps of the snow: eight
// uint of every glass (the rectangle of its uv the layer takes: the corner and the size, floats; the texels of the layer across
// and down, 0 when the glass has no layer: the cab has one, for its first glass of the snow), then the layer, WATER_LAYER_TEXELS
// texels of four uint each: the sprites of the snow coming within the texel, in the order they are laid (snow_sprites.glsl,
// snList)
void water_layer_rect(uint slot, out vec4 rect, out uvec2 size)
{
	uint info = WATER_LAYER_INFO_WORD + slot * 8u;
	rect = uintBitsToFloat(uvec4(water_words[info], water_words[info + 1u], water_words[info + 2u], water_words[info + 3u]));
	size = uvec2(water_words[info + 4u], water_words[info + 5u]);
}

uint water_layer_base()
{
	return WATER_LAYER_WORD;
}

// whether the glass has the layer of the snow
bool water_layer_of(uint slot)
{
	vec4 rect;
	uvec2 size;
	water_layer_rect(slot, rect, size);
	return (size.x > 0u) && (size.y > 0u) && all(greaterThan(rect.zw, vec2(0.0)));
}

// the sprites of the snow of a glass at UV, as its layer holds them for the texel there (Refs, see snow_sprites.glsl), and the
// centre of that texel (CentreUV); false outside the layer
bool water_layer_refs(uint slot, vec2 uv, out uvec4 refs, out vec2 centreUV)
{
	refs = uvec4(0u);
	centreUV = uv;
	vec4 rect;
	uvec2 size;
	water_layer_rect(slot, rect, size);
	if ((size.x == 0u) || (size.y == 0u) || any(lessThanEqual(rect.zw, vec2(0.0))))
		return false;
	ivec2 t = ivec2(floor((uv - rect.xy) / rect.zw * vec2(size)));
	if (any(lessThan(t, ivec2(0))) || any(greaterThanEqual(t, ivec2(size))))
		return false;
	centreUV = rect.xy + (vec2(t) + 0.5) / vec2(size) * rect.zw;
	uint index = water_layer_base() + 4u * (uint(t.y) * size.x + uint(t.x));
	refs = uvec4(water_words[index], water_words[index + 1u], water_words[index + 2u], water_words[index + 3u]);
	return true;
}

// the latest map of the snow of a glass; false when there's none yet
bool water_snow_map(uint slot, out uint map)
{
	vec4 header = water_vector(WATER_HEADER_VECTOR + slot);
	map = (header.w > 0.5) ? 1u : 0u;
	return header.z > 0.5;
}

// the latest map of the snow filtered between the texels at a place of the glass
vec4 water_snow_at(uint slot, uint map, vec2 uv)
{
	vec2 p = uv * float(WATER_MAP) - 0.5;
	ivec2 i = ivec2(floor(p));
	vec2 f = p - vec2(i);
	vec4 a = water_snow_texel(slot, map, i);
	vec4 b = water_snow_texel(slot, map, i + ivec2(1, 0));
	vec4 c = water_snow_texel(slot, map, i + ivec2(0, 1));
	vec4 d = water_snow_texel(slot, map, i + ivec2(1, 1));
	return mix(mix(a, b, f.x), mix(c, d, f.x), f.y);
}

// the radius of the footprint of a drop holding Volume mm3 of water, metres: a cap of a sphere meeting the glass at 40 degrees
float water_radius(float volume)
{
	return 0.001 * pow(1.675 * max(volume, 0.0), 1.0 / 3.0);
}

// the diameter of a flake of snow holding Volume mm3 of water, metres
float water_flake(float volume)
{
	return 0.006 * pow(max(volume, 0.0), 1.0 / 3.0);
}

// where the grid of a glass begins in water_words: the count of a cell at the base + the cell, its drops from the base +
// WATER_GRID * WATER_GRID + the cell * WATER_CELL_DROPS
uint water_grid_base(uint slot)
{
	return WATER_CELLS_WORD + slot * uint(WATER_GRID * WATER_GRID * (1 + WATER_CELL_DROPS));
}

uint water_trail_base(uint slot)
{
	return WATER_TRAIL_WORD + slot * uint(WATER_TRAIL * WATER_TRAIL);
}

// the cell of the grid holding a place of the glass
uint water_cell(vec2 uv)
{
	ivec2 cell = clamp(ivec2(floor(uv * float(WATER_GRID))), ivec2(0), ivec2(WATER_GRID - 1));
	return uint(cell.y * WATER_GRID + cell.x);
}

// how fresh the wetted path is at a texel of the map of the paths, 1 just wetted in its middle .. 0 dry long ago or never; Now:
// seconds the simulation of the glass runs, Lasting: seconds in which the freshness falls to 1/e
float water_wetted(uint slot, ivec2 texel, float now, float lasting)
{
	texel = clamp(texel, ivec2(0), ivec2(WATER_TRAIL - 1));
	uint value = water_words[water_trail_base(slot) + uint(texel.y * WATER_TRAIL + texel.x)];
	uint stamp = value >> 8u;
	if (stamp == 0u)
		return 0.0;
	float age = max(now - float(stamp - 1u) / 2.0, 0.0);
	return exp(-age / lasting) * (float(value & 255u) / 255.0);
}

// the same filtered between the texels at a place of the glass
float water_wetted_at(uint slot, vec2 uv, float now, float lasting)
{
	vec2 p = uv * float(WATER_TRAIL) - 0.5;
	ivec2 i = ivec2(floor(p));
	vec2 f = p - vec2(i);
	float a = water_wetted(slot, i, now, lasting);
	float b = water_wetted(slot, i + ivec2(1, 0), now, lasting);
	float c = water_wetted(slot, i + ivec2(0, 1), now, lasting);
	float d = water_wetted(slot, i + ivec2(1, 1), now, lasting);
	return mix(mix(a, b, f.x), mix(c, d, f.x), f.y);
}

#endif
