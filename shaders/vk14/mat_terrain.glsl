layout(location = 0) in vec3 f_normal;
layout(location = 2) in vec2 f_coord;
layout(location = 3) in vec4 f_pos;
layout(location = 8) in mat3 f_tbn;

layout(location = 4) in vec4 f_clip_pos;
layout(location = 5) in vec4 f_clip_future_pos;

#include "common.glsl"

layout(location = 0) out vec4 out_color;
#ifdef NO_MOTION_OUTPUT
// a pass without the velocity target: the writes go nowhere
vec4 out_motion;
#else
layout(location = 1) out vec4 out_motion;
#endif

// heightmap terrain: up to 8 materials (layers) painted over a chunk, blended by their weights.
// the textures of all layers of the terrain are kept in texture arrays; the table of the chunk tells which layers it has:
//   row 0, per layer: index in the arrays, 1 / metres the textures repeat at, has normal map, has specular/gloss map
//   row 1, per layer: reflection, cosine and sine of the angle the textures are turned by
// f_coord holds metres from the corner of the pack of chunks, along x and -z

#pragma param(color, 0, 0, 4, diffuse)
#pragma param(diffuse, 1, 0, 1, diffuse)
#pragma param(specular, 1, 1, 1, specular)
#pragma param(reflection, 1, 2, 1, one)
#pragma param(glossiness, 1, 3, 1, glossiness)
// corner of the chunk (x, z) in texture coordinates, 1 / size of the chunk, paint samples along a side less one
#pragma param(placement, 2, 0, 4, zero)

#pragma texture(opaque, 0, RGBA)
layout(set = MATERIAL_SET, binding = MATERIAL_TEXTURE_FIRST + 0) uniform sampler2D opaque;
#pragma texture(weights0, 1, RGBA)
layout(set = MATERIAL_SET, binding = MATERIAL_TEXTURE_FIRST + 1) uniform sampler2D weights0;
#pragma texture(weights1, 2, RGBA)
layout(set = MATERIAL_SET, binding = MATERIAL_TEXTURE_FIRST + 2) uniform sampler2D weights1;
#pragma texture(layerdiffuse, 3, sRGB_A)
layout(set = MATERIAL_SET, binding = MATERIAL_TEXTURE_FIRST + 3) uniform sampler2DArray layerdiffuse;
#pragma texture(layernormal, 4, RGBA)
layout(set = MATERIAL_SET, binding = MATERIAL_TEXTURE_FIRST + 4) uniform sampler2DArray layernormal;
#pragma texture(layerspecgloss, 5, RGBA)
layout(set = MATERIAL_SET, binding = MATERIAL_TEXTURE_FIRST + 5) uniform sampler2DArray layerspecgloss;
#pragma texture(layertable, 6, RGBA)
layout(set = MATERIAL_SET, binding = MATERIAL_TEXTURE_FIRST + 6) uniform sampler2D layertable;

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

// gfx.grass.light: the ground among the blades, where they're drawn, isn't the bare paint of the layers but the lower blades of the
// sward, the colour of the field in their shade, lighter and darker in patches of half a metre (where a pixel covers them), of
// two and of eight metres; Grass: the colour of the field, Cover: its share
vec3 among_grass(vec3 albedo, vec3 grass, float cover, float footprint)
{
	float patches = (far_grass_noise(f_coord, 0.5) - 0.5) * (1.0 - smoothstep(0.1, 0.4, footprint));
	float broad = far_grass_noise(f_coord, 2.0) - 0.5;
	float wide = far_grass_noise(f_coord, 8.0) - 0.5;
	vec3 sward = grass * 0.62 * (1.0 + 0.7 * patches + 0.5 * broad + 0.35 * wide);
	// a little more saturated than the blades above, as the lower leaves in their shade
	sward = mix(vec3(dot(sward, vec3(0.3, 0.59, 0.11))), sward, 1.2);
	return mix(albedo, sward, 0.9 * cover);
}

// the albedo of the ground with the grass painted on it as a field of it looks from afar, where the blades fade out and beyond
// them, in clumps. Local: the place within the chunk, 0..1; Distance: from the camera, as the blades have it; Footprint: metres
// a pixel covers; Elevation: the sine of the angle the ground is seen at
vec3 far_grass(vec3 albedo, vec2 local, float distance, float footprint, float elevation)
{
	if (textureSize(layertable, 0).y <= FAR_GRASS_ROWS)
		return albedo;
	// x: the samples along a side, y: the ground among the blades (gfx.grass.light), z: the far grass (gfx.grass.far)
	vec4 flags = texelFetch(layertable, ivec2(4, 3), 0);
	float side = flags.x;
	vec2 at = local * (side - 1.0);
	ivec2 base = ivec2(min(floor(at), vec2(side - 2.0)));
	vec2 t = at - vec2(base);
	vec4 density = mix(mix(far_grass_density(base), far_grass_density(base + ivec2(1, 0)), t.x),
	                   mix(far_grass_density(base + ivec2(0, 1)), far_grass_density(base + ivec2(1, 1)), t.x), t.y);
	vec3 colour = vec3(0.0);
	float cover = 0.0;
	vec3 among = vec3(0.0);
	float amongcover = 0.0;
	for (int kind = 0; kind < 4; ++kind)
	{
		vec4 kindcolour = texelFetch(layertable, ivec2(kind, 2), 0);
		// with gfx.grass.light the blades reflect their colours as picked by the eye (sRGB), so does the ground they cover
		if (flags.y > 0.5)
			kindcolour.rgb = pow(kindcolour.rgb, vec3(2.2));
		// a kind not drawn (or none) has no distances
		if (kindcolour.a < 0.5)
			continue;
		vec4 reach = texelFetch(layertable, ivec2(kind, 3), 0);
		float share = density[kind] * reach.z * smoothstep(reach.x, reach.y, distance) * flags.z;
		colour += kindcolour.rgb * share;
		cover += share;
		float ground = density[kind] * min(reach.z, 1.0) * (1.0 - smoothstep(reach.x, reach.y, distance));
		among += kindcolour.rgb * ground;
		amongcover += ground;
	}
	if (flags.y > 0.5 && amongcover > 0.004)
		albedo = among_grass(albedo, among / amongcover, min(amongcover, 1.0), footprint);
	if (cover < 0.004)
		return albedo;
	colour /= cover;
	// clumps: the patches of a few metres go where a pixel covers them, so they don't shimmer; the larger ones stay
	float fine = (far_grass_noise(f_coord, 4.0) - 0.5) * (1.0 - smoothstep(0.5, 1.5, footprint));
	float coarse = far_grass_noise(f_coord, 16.0) - 0.5;
	colour *= 1.0 + 0.3 * fine + 0.2 * coarse;
	return mix(albedo, colour, min(1.0, min(cover, 1.0) * far_grass_cover(elevation) * (1.0 + 0.6 * coarse)));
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
		albedo += textureGrad(layerdiffuse, coord, dx, dy).rgb * weight;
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
		if (info.w > 0.5)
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
		reflectivity += layerreflection * weight;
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
