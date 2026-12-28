// the cells of the fog and the light of the sun and of the lamps in them, for fog_inject.comp: included after its parameters and
// the shadow maps
#ifndef FOG_LIGHT_GLSL
#define FOG_LIGHT_GLSL

// ray of the view space through a point of the view (0-1), one metre of the depth long
vec3 view_ray(vec2 coords)
{
	vec4 near = inverse_projection * vec4(coords * 2.0 - 1.0, 1.0, 1.0);
	vec3 ray = near.xyz / near.w;
	return ray / -ray.z;
}

// view depth at a place along the slices: slice number and the part of the slice
float slice_depth(float slice)
{
	return (slicing.x + FOG_VOLUME_BIAS) * exp(slice / slicing.z) - FOG_VOLUME_BIAS;
}

// where in the cell it is sampled this frame, 0-1 on each axis: the point of the sequence of the frames moved by a value of
// the cell's own (pcg3d hash), the middle without the blending
vec3 cell_offset(ivec3 cell)
{
	if (options.x >= 1.0)
		return vec3(0.5);
	uvec3 v = uvec3(cell) * 1664525U + 1013904223U;
	v.x += v.y * v.z;
	v.y += v.z * v.x;
	v.z += v.x * v.y;
	v ^= v >> 16U;
	v.x += v.y * v.z;
	v.y += v.z * v.x;
	v.z += v.x * v.y;
	return fract(vec3(jitter, slicing.w) + vec3(v >> 8U) * (1.0 / 16777216.0));
}

float henyey_greenstein(float cosangle, float g)
{
	float g2 = g * g;
	return (1.0 - g2) / pow(max(1.0 + g2 - 2.0 * g * cosangle, 1e-4), 1.5);
}

// share of the sunlight the shadow map holds back at a point of the view space, one comparison
float sun_shadow(vec3 position)
{
	if (SHADOWMAP_ENABLED)
	{
		float span_distance = dot(position, position);
		uint cascade;
		for (cascade = 0U; cascade < MAX_CASCADES; cascade++)
			if (span_distance <= cascade_end[cascade])
				break;
		for (; cascade < MAX_CASCADES; cascade++)
		{
			vec4 lightpos = lightview[cascade] * vec4(position, 1.0);
			vec3 coords = lightpos.xyz / lightpos.w;
			if (all(greaterThanEqual(coords.xy, vec2(0.0))) && all(lessThanEqual(coords.xy, vec2(1.0))))
			{
				if (coords.z < 0.0)
					return 0.0;
				return texture(shadowmap, vec4(coords.xy, float(cascade), coords.z + 0.0001 * float(cascade + 1U)));
			}
			// outside the map: lit, unless the cascades are fitted to the depth of the view (gfx.shadow.sdsm), whose maps cover
			// only the area of the surfaces seen; then the first further cascade whose map holds the point
			if (shadow_fit.x <= 0.0)
				return 0.0;
		}
		return 0.0;
	}
	else
	{
		return 0.0;
	}
}

// light of a lamp or of the beam of headlights at a point of the view space, before the phase
vec3 lamp_light(light_s light, vec3 position)
{
	if (light.type == LIGHT_HEADLIGHTS)
	{
		vec4 projected = light.headlight_projection * vec4(position, 1.0);
		vec3 coords = projected.xyz / projected.w;
		if (coords.z < 0.0 || coords.z > 1.0 || any(lessThan(coords.xy, vec2(0.0))) || any(greaterThan(coords.xy, vec2(1.0))))
			return vec3(0.0);
		float span_distance = length(light.pos - position);
		float atten = 1.0 / (1.0 + light.linear * span_distance + light.quadratic * span_distance * span_distance);
		atten *= mix(1.0, 0.0, clamp((coords.z - 0.998) * 500.0, 0.0, 1.0));
		vec3 beam = textureLod(headlightmap, coords.xy, 1.0).rgb * light.headlight_weights.rgb;
		float intensity = max(max(beam.r, beam.g), beam.b);
		if ((options.w > 0.5) && (light.headlight_weights.w > 0.5) && (intensity > 0.0))
		{
			// the shadow map of the beam, as in light_common.glsl without the offset along a normal
			uint map = uint(light.headlight_weights.w - 0.5);
			vec4 shadowpos = headlight_shadow[map] * vec4(position, 1.0);
			if (shadowpos.w > 0.0)
			{
				vec2 shadowcoords = shadowpos.xy / shadowpos.w;
				if (all(greaterThanEqual(shadowcoords, vec2(0.0))) && all(lessThanEqual(shadowcoords, vec2(1.0))))
				{
					float texel = headlight_shadow_params[map].x * shadowpos.w;
					float reference = shadowpos.z / max(shadowpos.w - texel * 1.5, 1e-3);
					intensity *= 1.0 - texture(headlight_shadowmap, vec4(shadowcoords, float(map), reference));
				}
			}
		}
		return light.color * (atten * intensity * light.intensity);
	}
	vec3 tolight = light.pos - position;
	float distance2 = dot(tolight, tolight);
	float edge = clamp(1.0 - distance2 * distance2 * (light.quadratic * light.quadratic), 0.0, 1.0);
	float atten = edge * edge * lamp_falloff(light, distance2);
	if (light.type == LIGHT_SPOT)
		atten *= smoothstep(light.out_cutoff, light.in_cutoff, dot(-tolight * inversesqrt(max(distance2, 1e-8)), normalize(light.dir)));
	return light.color * (atten * light.intensity);
}

// light of a lamp or of the beam of headlights scattered towards the camera, the average per metre along a segment of the ray
// of a cell (start, unit direction, length; view space). point samples of a lamp next to the ray change many times over with
// where in the cell they fall (the light falls off with the square of the distance), so the falloff of a lamp is integrated
// along the segment and only the rest of its light (the cone, the edge of its reach, the phase) is sampled, at two points the
// integral spreads by itself (equi-angular sampling, Kulla & Fajardo 2012). next to the lamp the light is spread over the size
// of a cell: the distance of the lamp from the ray grows by the width of the cell there, and the cone of a spot light starts
// that far behind the lamp. the point sampled moves within the cell from frame to frame, and the ray of the cell would pass at
// almost no distance from the lamp in one frame and a cell away in the next, above the tip of the cone and below it. Part:
// where between the two halves of the segment the points are (0-1)
vec3 lamp_segment(light_s lamp, light_s cone, vec3 start, vec3 direction, float span, float width, float part);
vec3 lamp_scattering(light_s lamp, vec3 start, vec3 direction, float span, float cellwidth, float part)
{
	vec3 sum = vec3(0.0);
	if (lamp.type == LIGHT_HEADLIGHTS)
	{
		// the beam falls off slowly, two points spread evenly along the segment
		for (int i = 0; i < 2; i++)
		{
			vec3 position = start + direction * (span * (float(i) + part) * 0.5);
			sum += lamp_light(lamp, position) * henyey_greenstein(dot(normalize(position - lamp.pos), -direction), 0.4);
		}
		return sum * 0.5;
	}
	float closest = dot(lamp.pos - start, direction);
	vec3 nearest = start + direction * closest;
	float width = max(cellwidth * max(-nearest.z, 0.0), 1e-3);
	light_s cone = lamp;
	if (lamp.type == LIGHT_SPOT)
		cone.pos -= normalize(lamp.dir) * width;
	if (dot(lamp.pos - nearest, lamp.pos - nearest) < 9.0 * width * width)
	{
		// a lamp within a few cells of the ray: the light of the cell is taken along four rays spread over the cell, so it
		// doesn't depend on which side of the lamp the ray of this frame passes, and the points along the rays are staggered,
		// eight along the cell, where the cone changes the most (its tip)
		vec3 across = normalize(cross(direction, vec3(0.0, 1.0, 0.0) + vec3(1e-4, 0.0, 0.0)));
		vec3 up = cross(across, direction);
		for (int k = 0; k < 4; k++)
		{
			vec2 shift = (vec2(float(k & 1), float(k >> 1)) - 0.5) * 0.5 * width;
			sum += lamp_segment(lamp, cone, start + across * shift.x + up * shift.y, direction, span, width, fract(part + 0.25 * float(k)));
		}
		return sum * 0.25;
	}
	return lamp_segment(lamp, cone, start, direction, span, width, part);
}

// lamp_scattering() along one ray: Cone the lamp with the tip of its cone moved behind it, Width the width of the cell at the lamp
vec3 lamp_segment(light_s lamp, light_s cone, vec3 start, vec3 direction, float span, float width, float part)
{
	vec3 sum = vec3(0.0);
	float closest = dot(lamp.pos - start, direction);
	vec3 nearest = start + direction * closest;
	// the sphere of a lamp with a radius spreads its light as the width of the cell does
	float reach = sqrt(dot(lamp.pos - nearest, lamp.pos - nearest) + width * width + lamp.ambient * lamp.ambient);
	float first = atan(-closest, reach);
	float last = atan(span - closest, reach);
	for (int i = 0; i < 2; i++)
	{
		vec3 position = start + direction * (closest + reach * tan(mix(first, last, (float(i) + part) * 0.5)));
		vec3 tolight = cone.pos - position;
		// the light without its falloff, which the integral holds
		vec3 fromlamp = position - lamp.pos;
		sum += lamp_light(cone, position) / lamp_falloff(cone, dot(tolight, tolight)) * henyey_greenstein(dot(fromlamp, -direction) * inversesqrt(max(dot(fromlamp, fromlamp), 1e-8)), 0.4);
	}
	return sum * (0.5 * (last - first) / (reach * max(span, 1e-4)));
}

#endif
