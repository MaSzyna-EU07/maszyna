// the light of the clouds, for clouds_march.comp: included after clouds_common.glsl
#ifndef CLOUDS_LIGHT_GLSL
#define CLOUDS_LIGHT_GLSL

// lowest elevation of the panorama (radians); its rows go with the square of the height, denser at the horizon
const float PANORAMA_LOW = -0.1;
// scales of the light of the clouds against the shading of the surfaces (light_common.glsl: SUN_DIFFUSE_SCALE, AMBIENT_SCALE),
// times the tuning of the debug window (weather_sun_color.w, weather_ambient.w). the sunlight three times that of the sunlit faces,
// set by eye in the simulator: the sunlit sides of real cumulus are several times brighter than the sky around them. the sky light
// about as the shaded faces get it: more of it greys the shaded sides of the clouds into a flat pastel
const float CLOUD_SUN_SCALE = 4.5;
const float CLOUD_AMBIENT_SCALE = 0.6;
// the ground under the clouds lights their bases back with this share of the light falling on it
const float CLOUD_GROUND_ALBEDO = 0.2;
// how fast the light of the sky fades into a cloud, per optical depth of the cloud below a point, or above it past CLOUD_SKY_REACH
const float CLOUD_AMBIENT_FADE = 0.05;
// the part of the cloud over a point looked at for the sky light held back (cloud_sky_depth), metres, how fast the light fades
// per optical depth there (less than the extinction: the light scattered many times gets through further), and the share left
// in the darkest places
const float CLOUD_SKY_REACH = 400.0;
const float CLOUD_SKY_FADE = 0.25;
const float CLOUD_SKY_FLOOR = 0.15;
// how dense a cloud has to be to scatter the sunlight back at full: the thin edges and wisps of the side lit by the sun, seen with the
// sun behind, are darker than its bulk (the "powder" effect: the light takes a few scatterings to turn back towards the view)
const float CLOUD_POWDER = 6.0;
// how many of the nearest steps towards the sun see the detail noise
const int CLOUD_LIGHT_DETAIL_STEPS = 1;
// orders of the scattering the sunlight is followed through (cloud_sunlight): the higher ones reach deep into a thick cloud, so its
// shaded sides and its inside are lit through the cloud too, not only by the sky, and a big cloud close by is not a flat grey
const int CLOUD_SCATTER_OCTAVES = 6;
// how much longer every next step towards the sun is than the one before: 1 + this / steps², so the first step is short where the
// light falls off fastest (about a 30th of the reach at 4 steps) and the steps get close to even when there are many of them
const float CLOUD_LIGHT_GROWTH = 24.0;

// the phase of the view for each order of the scattering (cloud_sunlight): the same for every sample of a ray, worked out once
float cloud_scatter_phase[CLOUD_SCATTER_OCTAVES];

float henyey_greenstein(float cosangle, float g)
{
	// times 4 pi: 1 for an even scattering
	float g2 = g * g;
	return (1.0 - g2) / pow(max(1.0 + g2 - 2.0 * g * cosangle, 1e-4), 1.5);
}

float cloud_phase(float cosangle, float scale)
{
	return mix(henyey_greenstein(cosangle, 0.8 * scale), henyey_greenstein(cosangle, -0.25 * scale), 0.3);
}

// the light of the sky a face looking straight up (Up 1) or down (-1) gets: the uniform ambient light and the directional part of
// the sky light (sky_ambient_sh, light_common.glsl: sky_ambient_directional) along the vertical. with the physical atmosphere it is bluer
// and brighter from above than from the sides, so the shaded sides of the clouds take the colour of the sky above them
vec3 cloud_sky_light(float up)
{
	vec3 directional = sky_ambient_sh[1].rgb * (0.488603 * up) - sky_ambient_sh[6].rgb * 0.315392 - sky_ambient_sh[8].rgb * 0.546274;
	return max(weather_ambient.rgb + directional * 1.3, vec3(0.0)) * (CLOUD_AMBIENT_SCALE * weather_ambient.w);
}

// light of the sun reaching a point inside a layer through the cloud towards it, with the light scattered many times
// (octaves after Wrenninge), and the phase of the view (cloud_scatter_phase)
float cloud_sunlight(int index, vec3 position, int steps, float powder, bool detail)
{
	vec3 sun = weather_sun_direction.xyz;
	cloud_layer_s layer = cloud_layers[index];
	float thickness = layer.heights.y - layer.heights.x;
	float reach = min(thickness, 1500.0);
	float depth = 0.0;
	float travelled = 0.0;
	// steps growing geometrically: near the point the shape matters, far only the bulk. with steps growing evenly the first one was a
	// tenth of the reach at 4 steps, and the light fell off the smooth sides of the clouds in visible bands
	float growth = 1.0 + CLOUD_LIGHT_GROWTH / float(steps * steps);
	float step = reach * (growth - 1.0) / (pow(growth, float(steps)) - 1.0);
	for (int s = 0; s < steps; s++)
	{
		vec3 point = position + sun * (travelled + 0.5 * step);
		travelled += step;
		// the nearest steps with the detail noise: the small billows shade one another, lit on top and grey beneath
		depth += cloud_layer_density(index, point, cloud_height(point), detail && (s < CLOUD_LIGHT_DETAIL_STEPS)) * step;
		step *= growth;
	}
	float light = 0.0;
	float amount = 1.0;
	float fade = 1.0;
	for (int octave = 0; octave < CLOUD_SCATTER_OCTAVES; octave++)
	{
		light += amount * exp(-depth * fade) * cloud_scatter_phase[octave] * (octave == 0 ? powder : 1.0);
		amount *= 0.5;
		fade *= 0.5;
	}
	return light;
}

// the height the cloud of a layer reaches at a place: the top of its area there (cloud_layer_density(): the clouds deeper in their
// area are the taller), without the lumps its shape cuts off it and without the anvil
float cloud_local_top(int index, vec3 position)
{
	cloud_layer_s layer = cloud_layers[index];
	vec2 shift;
	vec2 coverage = cloud_coverage(layer, position.xz, shift);
	float bottom = layer.heights.x + shift.x;
	return bottom + mix(1.0 - layer.profile.z, 1.0, coverage.y) * max(layer.heights.y + shift.y - bottom, 1.0);
}

// optical depth of the cloud over a point up to Reach above it, from Samples of the coarse density: under a lump and deep in a
// thick cloud the sky light is held back, at the tops and the thin edges it is not, so the shaded sides take the form of the cloud
float cloud_sky_depth(int index, vec3 position, float height, float reach, int samples)
{
	float depth = 0.0;
	for (int s = 0; s < samples; s++)
	{
		// up along the vertical: the height grows by the same distance (cloud_height bends only with the horizontal distance)
		float up = reach * (float(s) + 0.5) / float(samples);
		depth += cloud_layer_density(index, position + vec3(0.0, up, 0.0), height + up, false);
	}
	return depth * reach / float(samples);
}

#endif
