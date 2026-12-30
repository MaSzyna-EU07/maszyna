// where the surface of the drifts (snow_surface.vert, snow_surface.frag) is drawn over the ground, which the grass (grass_plant.glsl) goes by as well. a
// place is relative to the camera of the pass, m across the ground, in the axes of the maps. needs common.glsl
// and snow.glsl (its noise)

// how much of the snow the surface lies on: towards the edge of the maps it sinks into the ground, and the thin snow is left to the
// surfaces under it the farther the more, so the two don't fight over the depth
float snow_edge(vec2 place)
{
	return 1.0 - smoothstep(sky_occlusion_params.z * 0.85, sky_occlusion_params.z, max(abs(place.x - sky_occlusion_center.x), abs(place.y - sky_occlusion_center.y)));
}

// the least height of the surface over the ground a vertex of it is drawn with, m. snow_thin() cuts more away
float snow_least(vec2 place)
{
	return 0.04 + length(place) * 0.0006;
}

// the noise the thin edges of the surface break up into patches by, 0..1. Stable: the place in the world, m
float snow_edge_noise(vec2 stable)
{
	return snow_fbm(stable * 1.3);
}

// the least depth of the snow the surface is left with in its fragments, m, at the noise Edge
float snow_thin(float edge)
{
	return 0.05 + 0.08 * edge;
}
