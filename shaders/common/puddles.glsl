// the puddles a downpour leaves on the ploughed and the harrowed fields (gfx.puddles, environment/fieldpuddles.h), in light_common.glsl
// of both renderers, which has what else it uses. sky_model.z: how much of the hollows of the soil is under water, 0..1
// needs common.glsl, weather_common.glsl and snow.glsl (its noise)
#ifndef PUDDLES_GLSL
#define PUDDLES_GLSL

// the bare soil of a field in the surface, 0..1: the terrain sets it by its layers, the materials of the shaders with FIELD_SOIL say it
// by FIELD_MARK in param[2].x (opengl_material::finalize()), where these have the colour of the tint, which is never negative. a shader
// with a param of its own there (vat_speed of mat_vat) must not have FIELD_SOIL
float field_soil = 0.0;
const float FIELD_MARK = -1.0;

// how deep the place is in a hollow, 0..1: x how wet the soil is, y the water. At: the place in the world, m, x and z; Pixel: how much
// of it a pixel covers, m, which softens the edges; where it covers more than a puddle, their average stays
vec2 field_puddle(vec2 at, float pixel)
{
	float hollow = snow_noise(at / 6.0) * 0.75 + snow_noise(at / 2.1 + vec2(17.1, 5.3)) * 0.25;
	float level = clamp(sky_model.z, 0.0, 1.0);
	float edge = mix(0.95, 0.72, level);
	float soft = clamp(pixel * 0.1, 0.02, 0.1);
	vec2 puddle = vec2(smoothstep(edge - 0.12 - soft, edge, hollow), smoothstep(edge - soft, edge + soft, hollow));
	// the first of the hollows come up slowly, not all at once
	return mix(puddle * smoothstep(0.0, 0.1, level), vec2(0.3, 0.1) * level * level, smoothstep(2.0, 6.0, pixel));
}

// the puddles on the soil of a field: flat dark water which reflects the sky, wet soil around it. none on a slope, under a roof or a
// bridge, nor under the snow lying (Snow: how much of it covers the surface). Across: m a pixel covers across the view
void apply_puddles(float snow, float across, inout vec3 fragnormal, inout vec3 texturecolor, inout float reflectivity, inout float specularity)
{
	vec3 up = local_up();
	vec3 world = mat3(inv_view) * f_pos.xyz;
	vec3 ground = normalize(mat3(inv_view) * f_normal);
	float level = smoothstep(0.95, 0.985, dot(ground, up)) * field_soil * (1.0 - clamp(snow, 0.0, 1.0));
	if (level <= 0.0)
		return;
	level *= 1.0 - sky_occlusion_cover(world + ground * 0.05);
	// on the ground a pixel is stretched the more, the lower the ground is seen
	float pixel = across / sqrt(max(abs(dot(normalize(world), up)), 0.02));
	vec2 puddle = field_puddle(camera_hi.xz + (camera_lo.xyz + world).xz, pixel) * level;
	if (puddle.x <= 0.001)
		return;
	texturecolor *= mix(1.0, 0.6, puddle.x);
	texturecolor = mix(texturecolor, texturecolor * 0.6 + vec3(0.012, 0.010, 0.007), puddle.y);
	if (puddle.y <= 0.001)
		return;
	matte = false;
	fragnormal = normalize(mix(fragnormal, transpose(mat3(inv_view)) * up, puddle.y));
	float roughness = clamp(1.0 - glossiness / max(abs(param[1].w), 1.0), 0.04, 1.0);
	glossiness = (1.0 - mix(roughness, 0.06, puddle.y)) * max(abs(param[1].w), 1.0);
	specularity = mix(specularity, 0.5, puddle.y);
	metalic *= 1.0 - puddle.y;
	reflectivity = mix(reflectivity, 1.0, puddle.y);
}

#endif
