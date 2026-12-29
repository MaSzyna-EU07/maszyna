// the puddles a downpour leaves on the ploughed and the harrowed fields (gfx.puddles, environment/fieldpuddles.h), in light_common.glsl
// of both renderers. sky_model.z: how much of the hollows of the soil is under water, 0..1
// needs common.glsl, weather_common.glsl and snow.glsl (its noise)
#ifndef PUDDLES_GLSL
#define PUDDLES_GLSL

// the bare soil of a field in the surface, 0..1: the terrain sets it by its layers, the materials with FIELD_SOIL say it by their
// second param (opengl_material::finalize())
float field_soil = 0.0;

// how deep the place is in a hollow, 0..1: x how wet the soil is, y the water. At: the place in the world, m, x and z; Pixel: how much
// of it a pixel covers, m, which softens the edges; where it covers more than a puddle, their average stays
vec2 field_puddle(vec2 at, float pixel)
{
	float hollow = snow_noise(at / 6.0) * 0.75 + snow_noise(at / 2.1 + vec2(17.1, 5.3)) * 0.25;
	float level = clamp(sky_model.z, 0.0, 1.0);
	float edge = mix(0.95, 0.72, level);
	float soft = clamp(pixel * 0.1, 0.02, 0.1);
	vec2 puddle = vec2(smoothstep(edge - 0.12 - soft, edge, hollow), smoothstep(edge - soft, edge + soft, hollow));
	return mix(puddle, vec2(0.3, 0.1) * level * level, smoothstep(2.0, 6.0, pixel));
}

#endif
