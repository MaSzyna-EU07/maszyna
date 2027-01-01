#include "bindings.glsl"
layout(location = 0) in vec3 f_normal;
layout(location = 2) in vec2 f_coord;
layout(location = 3) in vec4 f_pos;
layout(location = 8) in mat3 f_tbn;

layout(location = 4) in vec4 f_clip_pos;
layout(location = 5) in vec4 f_clip_future_pos;

#include "common.glsl"

layout(location = 0) out vec4 out_color;
#include "motion_output.glsl"

// heightmap terrain: up to 8 materials (layers) painted over a chunk, blended by their weights.
// the textures of all layers of the terrain are kept in texture arrays; the table of the chunk tells which layers it has:
//   row 0, per layer: index in the arrays, 1 / metres the textures repeat at, has normal map, its third map: 1 specular/gloss,
//   2 occlusion/roughness/metalness (a material of shader: pbr)
//   row 1, per layer: reflection, cosine and sine of the angle the textures are turned by, 1 for the bare soil of a field
// f_coord holds metres from the corner of the pack of chunks, along x and -z

#pragma param(color, 0, 0, 4, diffuse)
#pragma param(diffuse, 1, 0, 1, diffuse)
#pragma param(specular, 1, 1, 1, specular)
#pragma param(reflection, 1, 2, 1, one)
#pragma param(glossiness, 1, 3, 1, glossiness)
// corner of the chunk (x, z) in texture coordinates, 1 / size of the chunk, paint samples along a side less one
#pragma param(placement, 2, 0, 4, zero)

#pragma texture(opaque, 0, RGBA)
layout(MATERIAL_TEXTURE(0)) uniform sampler2D opaque;
#pragma texture(weights0, 1, RGBA)
layout(MATERIAL_TEXTURE(1)) uniform sampler2D weights0;
#pragma texture(weights1, 2, RGBA)
layout(MATERIAL_TEXTURE(2)) uniform sampler2D weights1;
#pragma texture(layerdiffuse, 3, sRGB_A)
layout(MATERIAL_TEXTURE(3)) uniform sampler2DArray layerdiffuse;
#pragma texture(layernormal, 4, RGBA)
layout(MATERIAL_TEXTURE(4)) uniform sampler2DArray layernormal;
#pragma texture(layerspecgloss, 5, RGBA)
layout(MATERIAL_TEXTURE(5)) uniform sampler2DArray layerspecgloss;
#pragma texture(layertable, 6, RGBA)
layout(MATERIAL_TEXTURE(6)) uniform sampler2D layertable;

#define NORMALMAP
// param[2] holds the placement of the chunk, not the weathering
#define NO_WEATHERING
#include "light_common.glsl"
#include "apply_fog.glsl"
#include "tonemapping.glsl"

// the far grass (gfx.grass.far, terrain_materials): under the two rows of the layers, the table of a chunk with grass has a row
// of the colours of its kinds (a: whether the kind is drawn), a row of the distances the ground takes them over at (x: where the
// blades start to fade, y: where they end, z: how thick they are against a kind of the default density; x of its fifth texel:
// the samples along a side) and the densities of the kinds
const int FAR_GRASS_ROWS = 4;
// metres, the side of a pack of chunks: f_coord starts anew in every pack, the clumps go on across them
const float FAR_GRASS_PERIOD = 4000.0;
// the litter under a sward, as dark as its shade leaves it
const vec3 FAR_GRASS_LITTER = vec3(0.045, 0.042, 0.018);

float far_grass_hash(vec2 cell, float period)
{
	vec3 p = fract(vec3(mod(cell, period).xyx) * 0.1031);
	p += dot(p, p.yzx + 33.33);
	return fract((p.x + p.y) * p.z);
}

// value noise of cells of Size metres (a divisor of the period), 0..1
float far_grass_noise(vec2 point, float size)
{
	vec2 at = point / size;
	vec2 cell = floor(at);
	vec2 t = at - cell;
	t = t * t * (3.0 - 2.0 * t);
	float period = FAR_GRASS_PERIOD / size;
	return mix(mix(far_grass_hash(cell, period), far_grass_hash(cell + vec2(1.0, 0.0), period), t.x),
	           mix(far_grass_hash(cell + vec2(0.0, 1.0), period), far_grass_hash(cell + vec2(1.0, 1.0), period), t.x), t.y);
}

// the share of the ground a field of grass covers, by the sine of the angle it's seen at: the lower the view, the more of the
// ground the blades hide. measured against the blades where they end, from 25 m up (0.13) and from a cab (0.52)
float far_grass_cover(float elevation)
{
	return min(1.0, 0.066 * pow(max(elevation, 0.01), -0.63));
}

vec4 far_grass_density(ivec2 point)
{
	return texelFetch(layertable, ivec2(point.x, FAR_GRASS_ROWS + point.y), 0);
}

// the albedo of the ground with the grass painted on it as a field of it looks from afar, where the blades fade out and beyond
// them, in clumps. Local: the place within the chunk, 0..1; Distance: from the camera, as the blades have it; Footprint: metres
// a pixel covers; Elevation: the sine of the angle the ground is seen at
vec3 far_grass(vec3 albedo, vec2 local, float distance, float footprint, float elevation)
{
	if (textureSize(layertable, 0).y <= FAR_GRASS_ROWS)
		return albedo;
	float side = texelFetch(layertable, ivec2(4, 3), 0).x;
	vec2 at = local * (side - 1.0);
	ivec2 base = ivec2(min(floor(at), vec2(side - 2.0)));
	vec2 t = at - vec2(base);
	vec4 density = mix(mix(far_grass_density(base), far_grass_density(base + ivec2(1, 0)), t.x),
	                   mix(far_grass_density(base + ivec2(0, 1)), far_grass_density(base + ivec2(1, 1)), t.x), t.y);
	// gfx.grass.natural: under the blades there is old litter in the shade
	bool natural = texelFetch(layertable, ivec2(4, 3), 0).y > 0.5;
	float under = 0.0;
	float swardcover = 0.0; // what of the cover is the sward's, the crops cover the ground as they always did
	vec3 floorcolour = vec3(0.0);
	vec3 colour = vec3(0.0);
	float cover = 0.0;
	for (int kind = 0; kind < 4; ++kind)
	{
		vec4 kindcolour = texelFetch(layertable, ivec2(kind, 2), 0);
		// a kind not drawn (or none) has no distances
		if (kindcolour.a < 0.5)
			continue;
		vec4 reach = texelFetch(layertable, ivec2(kind, 3), 0);
		float share = density[kind] * reach.z * smoothstep(reach.x, reach.y, distance);
		colour += kindcolour.rgb * share;
		cover += share;
		if (reach.a < 0.0)
			continue;
		swardcover += share;
		float below = density[kind] * (1.0 - smoothstep(reach.x, reach.y, distance));
		under += below;
		floorcolour += mix(kindcolour.rgb, FAR_GRASS_LITTER, reach.a) * below;
	}
	if (natural)
		albedo = mix(albedo, floorcolour / max(under, 1e-3), 0.75 * smoothstep(0.1, 0.8, under));
	if (cover < 0.004)
		return albedo;
	colour /= cover;
	// clumps: the patches of a few metres go where a pixel covers them, so they don't shimmer; the larger ones stay
	float fine = (far_grass_noise(f_coord, 4.0) - 0.5) * (1.0 - smoothstep(0.5, 1.5, footprint));
	float coarse = far_grass_noise(f_coord, 16.0) - 0.5;
	colour *= 1.0 + 0.3 * fine + 0.2 * coarse;
	return mix(albedo, colour, min(1.0, min(cover, 1.0) * mix(far_grass_cover(elevation), 0.95, natural ? swardcover / cover : 0.0) * (1.0 + 0.6 * coarse)));
}

void main()
{
	// place within the chunk, 0..1 along x and z, and the paint samples around it
	vec2 local = clamp(vec2(f_coord.x - param[2].x, -f_coord.y - param[2].y) * param[2].z, 0.0, 1.0);
#if TERRAIN_HOLES
	// the openings cut in the ground (mat_terrain_holes.frag): the mask led between its samples, cut over the half.
	// discarded at the end, the neighbours of the fragment still need it for their derivatives
	float holeside = float(textureSize(holes, 0).x);
	bool cut = (texture(holes, (local * (holeside - 1.0) + 0.5) / holeside).r > 0.5);
#endif
	float samples = param[2].w;
	vec2 paintcoord = (local * samples + 0.5) / (samples + 1.0);
	vec4 w0 = texture(weights0, paintcoord);
	vec4 w1 = texture(weights1, paintcoord);
	float weights[8] = float[8](w0.r, w0.g, w0.b, w0.a, w1.r, w1.g, w1.b, w1.a);
	float painted = dot(w0, vec4(1.0)) + dot(w1, vec4(1.0));

	// the layers are sampled only where they're painted, so the gradients are taken here, where every pixel gets them
	vec2 coorddx = dFdx(f_coord);
	vec2 coorddy = dFdy(f_coord);

	vec3 albedo = vec3(0.0);
	vec3 normal = vec3(0.0);
	float reflectivity = 0.0;
	float specularity = 0.0;
	float gloss = 0.0;
	float metal = 0.0;
	float soil = 0.0;
	float total = 0.0;
	for (int i = 0; i < 8; ++i)
	{
		// a chunk without weights shows its first layer
		float weight = (painted < 0.004 ? (i == 0 ? 1.0 : 0.0) : weights[i]);
		if (weight < 0.004)
			continue;
		vec4 info = texelFetch(layertable, ivec2(i, 0), 0);
		vec4 extra = texelFetch(layertable, ivec2(i, 1), 0);
		// turned counterclockwise seen from above; f_coord runs along x and -z, so that's clockwise in it
		vec2 turn = (extra.y == 0.0 && extra.z == 0.0) ? vec2(1.0, 0.0) : extra.yz;
		mat2 rotation = mat2(turn.x, -turn.y, turn.y, turn.x);
		vec3 coord = vec3(rotation * f_coord * info.y, info.x);
		vec2 dx = rotation * coorddx * info.y;
		vec2 dy = rotation * coorddy * info.y;
		vec3 layeralbedo = textureGrad(layerdiffuse, coord, dx, dy).rgb;
		vec3 layernormal_ts = vec3(0.0, 0.0, 1.0);
		float layerreflection = extra.x;
		if (info.z > 0.5)
		{
			vec4 normalmap = textureGrad(layernormal, coord, dx, dy);
			layernormal_ts.xy = normalmap.rg * 2.0 - 1.0;
			layernormal_ts.z = sqrt(1.0 - clamp(dot(layernormal_ts.xy, layernormal_ts.xy), 0.0, 1.0));
			// the normal map leans along the turned texture; turned back to the axes of the terrain
			layernormal_ts.xy = layernormal_ts.xy * rotation;
			layerreflection *= normalmap.a;
		}
		normal += layernormal_ts * weight;
		if (info.w > 1.5)
		{
			// a physically based material: a dielectric (0.5: 4% head on) of the roughness of its map, its occlusion darkens the
			// colour, as the cavities of the ground hold the light back
			vec4 orm = textureGrad(layerspecgloss, coord, dx, dy);
			layeralbedo *= orm.r;
			specularity += 0.5 * weight;
			gloss += (1.0 - orm.g) * weight;
			metal += orm.b * weight;
		}
		else if (info.w > 0.5)
		{
			vec4 specgloss = textureGrad(layerspecgloss, coord, dx, dy);
			specularity += specgloss.r * weight;
			gloss += specgloss.g * weight;
			metal += specgloss.b * weight;
		}
		else
		{
			// a layer without a specgloss map: a dielectric of the glossiness: of the material (a blinn-phong exponent)
			specularity += 0.5 * weight;
			gloss += (1.0 - phong_roughness(abs(param[1].w))) * weight;
		}
		albedo += layeralbedo * weight;
		reflectivity += layerreflection * weight;
		soil += extra.w * weight;
		total += weight;
	}
	total = max(total, 0.004);
	albedo /= total;
	albedo = far_grass(albedo, local, length(f_pos.xyz), max(length(coorddx), length(coorddy)), abs(dot(normalize(f_pos.xyz), normalize(f_normal))));
	specularity /= total;
	metal /= total;
	reflectivity = param[1].z * reflectivity / total;
	glossiness = (gloss / total) * abs(param[1].w);
	metalic = metal;
	field_soil = soil / total;

	vec3 fragnormal = normalize(f_tbn * normalize(normal));
	vec3 fragcolor = ambient;
	fragcolor = apply_lights(fragcolor, fragnormal, albedo, reflectivity, specularity, shadow_tone);

#if TERRAIN_HOLES
	if (cut)
		discard;
#endif
	vec4 color = vec4(apply_fog(fragcolor), alpha_mult);
	if (POSTFX_ENABLED)
	{
		out_color = color;
	}
	else
	{
		out_color = tonemap(color);
	}
	if (MOTIONBLUR_ENABLED)
	{
		vec2 a = (f_clip_future_pos.xy / f_clip_future_pos.w) * 0.5 + 0.5;
		vec2 b = (f_clip_pos.xy / f_clip_pos.w) * 0.5 + 0.5;

		out_motion = vec4(a - b, 0.0f, 0.0f);
	}
}
