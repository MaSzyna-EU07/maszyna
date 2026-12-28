// physically based sky after S. Hillaire, "A Scalable and Production Ready Sky and Atmosphere Rendering Technique"
// (EGSR 2020): transmittance, multiple scattering and sky-view look-up tables. distances in kilometres, coefficients per
// kilometre. the planet is centred at the origin; the look-up tables are worked out in a frame with z up at the observer,
// the world (y up) is mapped to it by the callers. radiance is that of a sun of irradiance 1 at each of the four wavelengths
#include "bindings.glsl"

layout(std140, PASS_BINDING(ATMOSPHERE_UBO)) uniform atmosphere_ubo
{
	// scattering and absorption per kilometre at four wavelengths, x: 630, y: 560, z: 490, w: 430 nm (the light is worked out
	// at them and turned to rgb with atmo_to_rgb: the colours of the twilight need more than the three channels of rgb)
	vec4 atmo_rayleigh;
	vec4 atmo_mie_scattering;
	vec4 atmo_mie_extinction;
	vec4 atmo_ozone;
	// x: rayleigh scale height, y: mie scale height, z: altitude of the middle of the ozone layer, w: its half width
	vec4 atmo_heights;
	// x: albedo of the ground, y: asymmetry of the mie phase function, z: 1 with the spectral atmosphere. without it the first
	// three wavelengths are the red, the green and the blue of the light, and the night sky is black
	vec4 atmo_ground;
	// world space direction towards the sun (y up)
	vec4 atmo_sun_direction;
	float atmo_bottom_radius;
	float atmo_top_radius;
	// distance of the observer from the centre of the planet
	float atmo_observer_radius;
	// the sky-view table holds the radiance times this (kept near 1 from the day to the deep twilight, for the 16 bit floats)
	float atmo_skyview_exposure;
	// xyz: world space direction towards the moon, w: average brightness of the sky it lights, as drawn (0 when it is down)
	vec4 atmo_moon;
	// rgb: the night sky without the moon at the zenith, as drawn (airglow and starlight)
	vec4 atmo_night;
	// rows of the matrix from the four wavelengths (a sun of irradiance 1 at each) to linear rgb, with the colour of the sun
	vec4 atmo_spectral_r;
	vec4 atmo_spectral_g;
	vec4 atmo_spectral_b;
};

const float ATMO_PI = 3.14159265359;

// light at the four wavelengths of the atmosphere to linear rgb
vec3 atmo_to_rgb(vec4 spectral)
{
	return vec3(dot(atmo_spectral_r, spectral), dot(atmo_spectral_g, spectral), dot(atmo_spectral_b, spectral));
}

struct atmo_medium_s
{
	vec4 scattering;
	vec4 extinction;
	vec4 rayleigh_scattering;
	vec4 mie_scattering;
};

atmo_medium_s atmo_sample_medium(float radius)
{
	float height = max(radius - atmo_bottom_radius, 0.0);
	float rayleighdensity = exp(-height / atmo_heights.x);
	float miedensity = exp(-height / atmo_heights.y);
	float ozonedensity = max(0.0, 1.0 - abs(height - atmo_heights.z) / atmo_heights.w);

	atmo_medium_s medium;
	medium.rayleigh_scattering = atmo_rayleigh * rayleighdensity;
	medium.mie_scattering = atmo_mie_scattering * miedensity;
	medium.scattering = medium.rayleigh_scattering + medium.mie_scattering;
	medium.extinction = medium.rayleigh_scattering + atmo_mie_extinction * miedensity + atmo_ozone * ozonedensity;
	return medium;
}

// distance along a ray (unit direction) to the nearest point ahead of the origin where it meets the sphere, -1 if it does not
float atmo_ray_sphere_nearest(vec3 origin, vec3 direction, float radius)
{
	float b = dot(origin, direction);
	float c = dot(origin, origin) - radius * radius;
	float discriminant = b * b - c;
	if (discriminant < 0.0)
		return -1.0;
	float root = sqrt(discriminant);
	float t0 = -b - root;
	float t1 = -b + root;
	if (t0 < 0.0 && t1 < 0.0)
		return -1.0;
	if (t0 < 0.0)
		return t1;
	if (t1 < 0.0)
		return t0;
	return min(t0, t1);
}

float atmo_rayleigh_phase(float cosangle)
{
	return 3.0 / (16.0 * ATMO_PI) * (1.0 + cosangle * cosangle);
}

// Cornette-Shanks
float atmo_mie_phase(float cosangle)
{
	float g = atmo_ground.y;
	float k = 3.0 / (8.0 * ATMO_PI) * (1.0 - g * g) / (2.0 + g * g);
	return k * (1.0 + cosangle * cosangle) / pow(max(1.0 + g * g - 2.0 * g * cosangle, 1e-4), 1.5);
}

// texel centres of a table of the given resolution span [0, 1] of the parameter
float atmo_unit_to_sub_uv(float u, float resolution)
{
	return (u + 0.5 / resolution) * (resolution / (resolution + 1.0));
}

float atmo_sub_uv_to_unit(float u, float resolution)
{
	return (u - 0.5 / resolution) * (resolution / (resolution - 1.0));
}

// transmittance table: x the distance to the top of the atmosphere along the view, y the height
vec2 atmo_transmittance_uv(float radius, float cosviewzenith)
{
	float H = sqrt(max(0.0, atmo_top_radius * atmo_top_radius - atmo_bottom_radius * atmo_bottom_radius));
	float rho = sqrt(max(0.0, radius * radius - atmo_bottom_radius * atmo_bottom_radius));
	float discriminant = radius * radius * (cosviewzenith * cosviewzenith - 1.0) + atmo_top_radius * atmo_top_radius;
	float d = max(0.0, -radius * cosviewzenith + sqrt(max(discriminant, 0.0)));
	float dmin = atmo_top_radius - radius;
	float dmax = rho + H;
	return vec2((d - dmin) / max(dmax - dmin, 1e-6), rho / H);
}

void atmo_transmittance_params(vec2 uv, out float radius, out float cosviewzenith)
{
	float H = sqrt(max(0.0, atmo_top_radius * atmo_top_radius - atmo_bottom_radius * atmo_bottom_radius));
	float rho = H * uv.y;
	radius = sqrt(rho * rho + atmo_bottom_radius * atmo_bottom_radius);
	float dmin = atmo_top_radius - radius;
	float dmax = rho + H;
	float d = dmin + uv.x * (dmax - dmin);
	cosviewzenith = (d == 0.0) ? 1.0 : (H * H - rho * rho - d * d) / (2.0 * radius * d);
	cosviewzenith = clamp(cosviewzenith, -1.0, 1.0);
}

// multiple scattering table: x the cosine of the sun zenith angle, y the height
vec2 atmo_multiscattering_uv(float radius, float cossunzenith)
{
	vec2 uv = vec2(cossunzenith * 0.5 + 0.5, (radius - atmo_bottom_radius) / (atmo_top_radius - atmo_bottom_radius));
	return clamp(vec2(atmo_unit_to_sub_uv(uv.x, float(ATMOSPHERE_MULTISCATTERING_SIZE)), atmo_unit_to_sub_uv(uv.y, float(ATMOSPHERE_MULTISCATTERING_SIZE))), 0.0, 1.0);
}

// sky-view table: x the angle between the view and the sun around the zenith (sqrt spaced), y the angle of the view from
// the zenith, packed towards the horizon, which splits the table in the sky (lower half) and the ground (upper half)
vec2 atmo_skyview_uv(bool intersectsground, float cosviewzenith, float coslightview, float radius)
{
	float vhorizon = sqrt(max(radius * radius - atmo_bottom_radius * atmo_bottom_radius, 0.0));
	float cosbeta = vhorizon / radius;
	float beta = acos(clamp(cosbeta, -1.0, 1.0));
	float zenithhorizonangle = ATMO_PI - beta;

	vec2 uv;
	if (!intersectsground)
	{
		float coord = acos(clamp(cosviewzenith, -1.0, 1.0)) / zenithhorizonangle;
		coord = 1.0 - coord;
		coord = sqrt(max(coord, 0.0));
		coord = 1.0 - coord;
		uv.y = coord * 0.5;
	}
	else
	{
		float coord = (acos(clamp(cosviewzenith, -1.0, 1.0)) - zenithhorizonangle) / max(beta, 1e-6);
		coord = sqrt(max(coord, 0.0));
		uv.y = coord * 0.5 + 0.5;
	}
	uv.x = sqrt(clamp(-coslightview * 0.5 + 0.5, 0.0, 1.0));
	return vec2(atmo_unit_to_sub_uv(uv.x, float(ATMOSPHERE_SKYVIEW_WIDTH)), atmo_unit_to_sub_uv(uv.y, float(ATMOSPHERE_SKYVIEW_HEIGHT)));
}

void atmo_skyview_params(vec2 uv, float radius, out float cosviewzenith, out float coslightview)
{
	uv = vec2(atmo_sub_uv_to_unit(uv.x, float(ATMOSPHERE_SKYVIEW_WIDTH)), atmo_sub_uv_to_unit(uv.y, float(ATMOSPHERE_SKYVIEW_HEIGHT)));
	uv = clamp(uv, 0.0, 1.0);

	float vhorizon = sqrt(max(radius * radius - atmo_bottom_radius * atmo_bottom_radius, 0.0));
	float cosbeta = vhorizon / radius;
	float beta = acos(clamp(cosbeta, -1.0, 1.0));
	float zenithhorizonangle = ATMO_PI - beta;

	if (uv.y < 0.5)
	{
		float coord = 2.0 * uv.y;
		coord = 1.0 - coord;
		coord *= coord;
		coord = 1.0 - coord;
		cosviewzenith = cos(zenithhorizonangle * coord);
	}
	else
	{
		float coord = uv.y * 2.0 - 1.0;
		coord *= coord;
		cosviewzenith = cos(zenithhorizonangle + beta * coord);
	}
	float coord = uv.x * uv.x;
	coslightview = -(coord * 2.0 - 1.0);
}

// the same mapping for a world space view direction and sun direction (y up), as seen by the observer
vec2 atmo_skyview_uv_world(vec3 viewdirection, vec3 sundirection)
{
	float radius = atmo_observer_radius;
	vec3 origin = vec3(0.0, 0.0, radius);
	float cosviewzenith = viewdirection.y;
	// angle between the view and the sun around the zenith
	vec2 viewflat = viewdirection.xz;
	vec2 sunflat = sundirection.xz;
	float lengths = length(viewflat) * length(sunflat);
	float coslightview = (lengths > 1e-6) ? clamp(dot(viewflat, sunflat) / lengths, -1.0, 1.0) : 1.0;
	vec3 localview = vec3(sqrt(max(1.0 - cosviewzenith * cosviewzenith, 0.0)), 0.0, cosviewzenith);
	bool intersectsground = atmo_ray_sphere_nearest(origin, localview, atmo_bottom_radius) >= 0.0;
	return atmo_skyview_uv(intersectsground, cosviewzenith, coslightview, radius);
}

// the sky of the night as drawn, added to the light of the sun the sky-view table gives: the airglow and the starlight, brighter
// towards the horizon where the line of sight runs longer through the glowing layer (van Rhijn), and the light of the moon
// scattered in the air, the day sky's colour and shape at a brightness the eye adapted to the dark sees (the moonlit sky is
// blue: it is the sunlight scattered twice). the brightnesses come from the cpu (gfx::sky_light) already as drawn
vec3 atmo_night_sky(vec3 direction)
{
	float up = clamp(direction.y, 0.0, 1.0);
	// van Rhijn for a layer about 90 km up, tempered: at the horizon about 3 times the zenith
	float rhijn = inversesqrt(max(1.0 - 0.9 * (1.0 - up * up), 0.1));
	vec3 night = atmo_night.rgb * rhijn;
	if (atmo_moon.w > 0.0)
	{
		vec3 moon = normalize(atmo_moon.xyz);
		float cosangle = dot(direction, moon);
		// rayleigh scattering around the moon, brighter towards the horizon, and the aureole of the haze close to the disc
		float shape = 0.75 * (1.0 + cosangle * cosangle) * (0.55 + 0.9 * (1.0 - up) * (1.0 - up));
		float aureole = 0.06 / pow(max(1.0001 - cosangle, 1e-4), 0.75);
		// the colour of the day sky, normalized to luminance 1
		const vec3 moonsky = vec3(0.50, 0.74, 1.00) / 0.6869;
		night += atmo_moon.w * moonsky * (shape + aureole);
	}
	return night;
}
