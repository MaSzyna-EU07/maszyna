#version 460 core
#define STAGE_VERTEX 1
// a swarm of moths at a lit lamp (gfx::moths): the mesh of the model animals/cmy (ten moths, two wings each, a fan of four
// triangles a side of a wing, 480 vertices drawn without buffers, the corners made of their numbers) moved by the frames of its
// animation baked into the textures of its material (animals/cmy: vatpos_hi, vatpos_lo, vatnormal, as mat_vat.vert reads them),
// the moment and the clip of the swarm by its place (the seed gfx::moths gives, the one mat_vat.vert took from the place of the
// model). the modelview puts the light point at the origin of the mesh; the picture of the wings comes from insects.frag
// (f_insect.x 2, the diffuse texture of the material at its unit 4)

#include "common.glsl"

#define VERTEX_INDEX gl_VertexIndex
// the seed of the swarm
#define MOTH_SEED pc.flags

layout(set = MATERIAL_SET, binding = MATERIAL_TEXTURE_FIRST + 1) uniform sampler2D vatpos_hi;
layout(set = MATERIAL_SET, binding = MATERIAL_TEXTURE_FIRST + 2) uniform sampler2D vatpos_lo;
layout(set = MATERIAL_SET, binding = MATERIAL_TEXTURE_FIRST + 3) uniform sampler2D vatnormal;

layout(location = 0) out vec3 f_normal;
layout(location = 2) out vec2 f_coord;
layout(location = 3) out vec4 f_pos;
layout(location = 4) out vec4 f_clip_pos;
layout(location = 5) out vec4 f_clip_future_pos;
// x: 2 a moth (insects.frag)
layout(location = 18) flat out vec4 f_insect;

// the corners of a wing (a fan of six vertices) on the texture, and the quarter of the texture each moth takes (bit 0: u + 0.5,
// bit 1: v - 0.5), as the mesh of animals/cmy has them
const vec2 WING[6] = vec2[6](vec2(0.02920, 0.85893), vec2(0.02920, 0.65257), vec2(0.25000, 0.58667), vec2(0.44320, 0.60939), vec2(0.44320, 0.89644), vec2(0.25000, 0.92482));
const int QUARTER[10] = int[10](0, 1, 1, 2, 1, 1, 1, 3, 3, 2);
const int MOTHS = 10;

// the header of the textures (mat_vat.vert): Flipped when the image came upside down
struct vat_header
{
	bool valid;
	bool flipped;
	int height;
	vec3 lower;
	vec3 size;
	int vertices;
	int frames;
	int rows;
	float fps;
	int clips;
	bool dense;
};

ivec4 vat_bytes(ivec2 texel)
{
	return ivec4(round(texelFetch(vatpos_hi, texel, 0) * 255.0));
}

vat_header vat_read_header()
{
	vat_header h;
	ivec2 size = textureSize(vatpos_hi, 0);
	h.height = size.y;
	ivec4 mark = vat_bytes(ivec2(0, 0));
	h.valid = (mark.x == 86) && (mark.y == 65) && (mark.z == 84) && ((mark.w == 1) || (mark.w == 2));
	h.flipped = (mark.w == 2);
	int row = 0;
	ivec4 p1 = vat_bytes(ivec2(1, row));
	ivec4 p2 = vat_bytes(ivec2(2, row));
	ivec4 p3 = vat_bytes(ivec2(3, row));
	ivec4 p4 = vat_bytes(ivec2(4, row));
	ivec4 p5 = vat_bytes(ivec2(5, row));
	ivec4 p6 = vat_bytes(ivec2(6, row));
	h.lower = (vec3(p1.x * 256 + p1.y, p1.z * 256 + p1.w, p2.x * 256 + p2.y) - 32768.0) * 0.001;
	h.size = vec3(p2.z * 256 + p2.w, p3.x * 256 + p3.y, p3.z * 256 + p3.w) * 0.001;
	h.vertices = p4.x * 256 + p4.y;
	h.frames = max(p4.z * 256 + p4.w, 1);
	h.rows = max(p5.x * 256 + p5.y, 1);
	h.fps = float(p5.z * 256 + p5.w) * 0.01;
	h.clips = clamp(p6.x * 256 + p6.y, 1, h.frames);
	h.dense = (p6.z & 1) != 0;
	return h;
}

// the texel of vertex Vertex in frame Frame
ivec2 vat_texel(vat_header h, int vertex, int frame, int width)
{
	int ix = h.dense ? frame * h.vertices + vertex : frame * h.rows * width + vertex;
	int row = 1 + ix / width;
	if (h.flipped)
		row = h.height - 1 - row;
	return ivec2(ix % width, row);
}

vec3 vat_position(vat_header h, ivec2 texel)
{
	vec3 high = round(texelFetch(vatpos_hi, texel, 0).rgb * 255.0);
	vec3 low = round(texelFetch(vatpos_lo, texel, 0).rgb * 255.0);
	return h.lower + h.size * ((high * 256.0 + low) / 65535.0);
}

vec3 vat_normal(ivec2 texel)
{
	return texelFetch(vatnormal, texel, 0).rgb * 2.0 - 1.0;
}

void collapse()
{
	gl_Position = vec4(2.0, 2.0, 2.0, 1.0);
	f_normal = vec3(0.0, 1.0, 0.0);
	f_coord = vec2(0.0);
	f_pos = vec4(0.0);
	f_clip_pos = gl_Position;
	f_clip_future_pos = gl_Position;
	f_insect = vec4(2.0, 0.0, 0.0, 0.0);
}

void main()
{
	// the vertex of the mesh: the fans go a side of a wing each, the front ones (even) one way round, the back ones the other
	int triangle = VERTEX_INDEX / 3;
	int corner = VERTEX_INDEX % 3;
	int fan = triangle / 4;
	int step = triangle % 4;
	int local = (corner == 0) ? 0 : (((fan % 2) == 0) == (corner == 1)) ? step + 1 : step + 2;
	int vertex = fan * 6 + local;
	int moth = vertex / 24;
	if (moth >= MOTHS)
	{
		collapse();
		return;
	}
	vat_header h = vat_read_header();
	if ((false == h.valid) || (vertex >= h.vertices))
	{
		collapse();
		return;
	}
	int width = textureSize(vatpos_hi, 0).x;
	// the moment and the clip of the swarm, as mat_vat.vert picks them for a model (vat_random 1, vat_speed 1)
	uint seed = MOTH_SEED;
	float phase = float(seed & 0xffffu) / 65536.0;
	float pick = float(seed >> 16) / 65536.0;
	int clipframes = max(h.frames / h.clips, 1);
	int clip = min(int(pick * float(h.clips)), h.clips - 1);
	float t = (time * h.fps) + phase * float(clipframes);
	float f = mod(t, float(clipframes));
	int f0 = clip * clipframes + int(floor(f)) % clipframes;
	int f1 = clip * clipframes + (int(floor(f)) + 1) % clipframes;
	float a = fract(f);
	ivec2 t0 = vat_texel(h, vertex, f0, width);
	ivec2 t1 = vat_texel(h, vertex, f1, width);
	vec3 position = mix(vat_position(h, t0), vat_position(h, t1), a);
	vec3 n = mix(vat_normal(t0), vat_normal(t1), a);
	vec3 normal = (dot(n, n) > 1e-6) ? normalize(n) : vec3(0.0, 1.0, 0.0);

	int quarter = QUARTER[moth];
	f_coord = WING[local] + vec2(((quarter & 1) != 0) ? 0.5 : 0.0, ((quarter & 2) != 0) ? -0.5 : 0.0);
	f_pos = modelview * vec4(position, 1.0);
	f_normal = normalize(modelviewnormal * normal);
	f_clip_pos = projection * f_pos;
	f_clip_future_pos = (projection * future) * f_pos;
	gl_Position = f_clip_pos;
	f_insect = vec4(2.0, 0.0, 0.0, 0.0);
}
