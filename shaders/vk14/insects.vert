#version 460 core
#define STAGE_VERTEX 1
// butterflies and flies over the grass of the heightmap terrain (gfx::field_insects): drawn with the tiles of the grass seen
// (grass.vert), in those near the camera, made of the numbers of their vertices and their instances.
//
// the first instances of a tile are butterflies: each has its place in the tile, over the grass painted there (the denser
// it is, the likelier), and flies about it in circles of its own, its wings beating (two quads hinged at the body, the
// pictures of the atlas fx/butterflies: rusalka pawik, latolistek cytrynek, rusalka admiral). the rest are flies, in swarms
// of a few dancing about a place over the grass, a quad turned to the camera each. an instance without a place collapses
// into a point outside the view

#include "common.glsl"

#define VERTEX_INDEX gl_VertexIndex
#define INSTANCE_INDEX gl_InstanceIndex
// the parameters of the tile and of the frame in the push constants, as grass.vert has them
#define grass_tile pc.data[0]
#define grass_part pc.data[1]
#define grass_camera pc.data[2]
#define grass_wind pc.data[4]
// the butterflies of a tile (the first instances), and how far from the camera the insects are drawn, centimetres
#define INSECT_BUTTERFLIES float(pc.flags)
#define INSECT_REACH (float(pc.pad1) * 0.01)

layout(set = MATERIAL_SET, binding = MATERIAL_TEXTURE_FIRST + 0) uniform sampler2D grass_heights; // heights of the grid points, R32F
layout(set = MATERIAL_SET, binding = MATERIAL_TEXTURE_FIRST + 1) uniform sampler2D grass_density; // densities of the kinds, RGBA8
layout(set = MATERIAL_SET, binding = MATERIAL_TEXTURE_FIRST + 2) uniform sampler2D grass_holes; // holes cut in the ground, R8
layout(set = MATERIAL_SET, binding = MATERIAL_TEXTURE_FIRST + 3) uniform sampler2D grass_kinds; // the table of the chunk (grass.vert)

vec4 grass_share;
vec4 grass_chunk;

void read_chunk()
{
	grass_share = texelFetch(grass_kinds, ivec2(0, 4), 0);
	grass_chunk = texelFetch(grass_kinds, ivec2(1, 4), 0);
}

layout(location = 0) out vec3 f_normal;
layout(location = 2) out vec2 f_coord;
layout(location = 3) out vec4 f_pos;
layout(location = 4) out vec4 f_clip_pos;
layout(location = 5) out vec4 f_clip_future_pos;
// x: 0 a butterfly, 1 a fly; y: the tile of the atlas (butterflies: its column + 4 x its row)
layout(location = 18) flat out vec4 f_insect;

const float PI2 = 6.2831853;
const int FLIES_PER_SWARM = 8;
const float BUTTERFLY_REACH_SHARE = 1.0; // butterflies to the whole reach
const float FLY_REACH = 12.0;           // flies are seen to this many metres only (a few millimetres each)

uint hash(uint x)
{
	x ^= x >> 16;
	x *= 0x7feb352dU;
	x ^= x >> 15;
	x *= 0x846ca68bU;
	x ^= x >> 16;
	return x;
}

float random(inout uint state)
{
	state = hash(state);
	return float(state >> 8) * (1.0 / 16777216.0);
}

// height of the ground at a point of the chunk, the way the full grid is triangulated (as grass.vert)
float ground(vec2 point)
{
	float cells = grass_chunk.y;
	float spacing = grass_chunk.x / cells;
	vec2 place = clamp(point / spacing, vec2(0.0), vec2(cells));
	ivec2 cell = min(ivec2(place), ivec2(int(cells) - 1));
	vec2 t = place - vec2(cell);
	float h00 = texelFetch(grass_heights, cell, 0).r;
	float h10 = texelFetch(grass_heights, cell + ivec2(1, 0), 0).r;
	float h01 = texelFetch(grass_heights, cell + ivec2(0, 1), 0).r;
	float h11 = texelFetch(grass_heights, cell + ivec2(1, 1), 0).r;
	if (t.x + t.y <= 1.0)
		return h00 + t.x * (h10 - h00) + t.y * (h01 - h00);
	return h11 + (1.0 - t.x) * (h01 - h11) + (1.0 - t.y) * (h10 - h11);
}

// how much grass is painted at a point of the chunk (0 none .. 1), none in the holes
float grassy(vec2 point)
{
	vec2 local = point / grass_chunk.x;
	float samples = grass_chunk.z;
	vec4 density = texture(grass_density, (local * samples + 0.5) / (samples + 1.0));
	float holeside = float(textureSize(grass_holes, 0).x);
	float hole = texture(grass_holes, (local * (holeside - 1.0) + 0.5) / holeside).r;
	return (hole > 0.5) ? 0.0 : clamp(dot(density, vec4(1.0)), 0.0, 1.0);
}

void collapse()
{
	gl_Position = vec4(2.0, 2.0, 2.0, 1.0);
	f_normal = vec3(0.0, 1.0, 0.0);
	f_coord = vec2(0.0);
	f_pos = vec4(0.0);
	f_clip_pos = gl_Position;
	f_clip_future_pos = gl_Position;
	f_insect = vec4(0.0);
}

void emit(vec3 position, vec3 normal, vec2 coord, vec4 data)
{
	f_pos = modelview * vec4(position, 1.0);
	f_normal = normalize(modelviewnormal * normal);
	f_coord = coord;
	f_clip_pos = projection * f_pos;
	f_clip_future_pos = (projection * future) * f_pos;
	gl_Position = f_clip_pos;
	f_insect = data;
}

// a corner of a quad of two triangles (6 vertices): x across 0 .. 1, y along 0 .. 1
vec2 quad_corner(int vertex)
{
	int c = vertex % 6;
	if (c == 0 || c == 3)
		return vec2(0.0, 0.0);
	if (c == 1)
		return vec2(1.0, 0.0);
	if (c == 2 || c == 4)
		return vec2(1.0, 1.0);
	return vec2(0.0, 1.0);
}

// the place of the instance in the tile: none (false) off the chunk, where no grass is painted, or past the reach
bool home(inout uint state, float reach, out vec2 point, out float distance)
{
	point = grass_tile.xy + vec2(random(state), random(state)) * grass_tile.z;
	distance = 1e9;
	if (any(lessThan(point, vec2(0.0))) || any(greaterThanEqual(point, vec2(grass_chunk.x))))
		return false;
	distance = length(point - grass_camera.xz);
	if (distance > reach)
		return false;
	// over the grass only, the more of it the likelier
	return random(state) < grassy(point);
}

void butterfly(int index, float reach)
{
	uint state = hash(uint(index) * 0x9E3779B9U ^ hash(uint(int(grass_part.z)) * 0x85EBCA6BU ^ hash(uint(int(grass_part.w)) + 0xB5297A4DU)));
	vec2 centre;
	float distance;
	if (false == home(state, reach, centre, distance))
	{
		collapse();
		return;
	}
	float time = grass_wind.w;
	// the kind: rusalka pawik, latolistek cytrynek (the male, lemon yellow, and the female, greenish white), rusalka admiral
	float pick = random(state);
	int kind = (pick < 0.35) ? 0 : (pick < 0.6) ? 1 : (pick < 0.8) ? 2 : 3;
	float halfspan = mix(0.026, 0.033, random(state)) * ((kind == 2) ? 1.08 : 1.0);
	// the flight about its place: two circles of their own sizes and speeds, the height rising and falling
	float r1 = mix(1.2, 3.5, random(state));
	float r2 = mix(0.3, 1.2, random(state));
	float w1 = mix(0.12, 0.3, random(state)) * ((random(state) < 0.5) ? -1.0 : 1.0);
	float w2 = mix(0.5, 1.3, random(state));
	float p1 = random(state) * PI2;
	float p2 = random(state) * PI2;
	float wh = mix(0.25, 0.6, random(state));
	float ph = random(state) * PI2;
	float flapfrequency = mix(7.0, 11.0, random(state));
	float flapphase = random(state) * PI2;
	float glidephase = random(state) * PI2;
	vec2 offset = vec2(r1 * cos(w1 * time + p1) + r2 * cos(w2 * time + p2), r1 * sin(w1 * time + p1) + r2 * sin(w2 * 1.3 * time + p2));
	vec2 velocity = vec2(-r1 * w1 * sin(w1 * time + p1) - r2 * w2 * sin(w2 * time + p2), r1 * w1 * cos(w1 * time + p1) + r2 * w2 * 1.3 * cos(w2 * 1.3 * time + p2));
	vec2 place = centre + offset;
	float height = 0.35 + 0.9 * (0.5 + 0.5 * sin(wh * time + ph));
	float climb = 0.45 * wh * cos(wh * time + ph);
	// the wings: beating, now and then a glide with them held up a little; the body bobs with the beats
	float glide = smoothstep(0.55, 0.85, sin(0.7 * time + glidephase));
	float beat = 0.5 + 0.5 * sin(PI2 * flapfrequency * time + flapphase);
	float angle = mix(mix(radians(-20.0), radians(80.0), beat), radians(12.0), glide);
	vec3 body = vec3(place.x, ground(clamp(place, vec2(0.0), vec2(grass_chunk.x))) + height + 0.012 * (beat - 0.5) * (1.0 - glide), place.y);

	vec3 up = vec3(0.0, 1.0, 0.0);
	vec3 forward = vec3(velocity.x, climb * 0.3, velocity.y);
	forward = (dot(forward, forward) > 1e-6) ? normalize(forward) : vec3(1.0, 0.0, 0.0);
	vec3 right = normalize(cross(forward, up));
	vec3 lift = cross(right, forward);

	int wing = VERTEX_INDEX / 6;               // 0 the left one, 1 the right one
	float side = (wing == 0) ? -1.0 : 1.0;
	vec2 corner = quad_corner(VERTEX_INDEX);   // x: out from the body to the tip, y: from the back to the head
	vec3 out_ = right * (side * cos(angle)) + lift * sin(angle);
	vec3 position = body + forward * ((corner.y - 0.5) * 2.0 * halfspan) + out_ * (corner.x * halfspan);
	// the side of the wing seen: the upper one when the camera is above its plane
	vec3 normal = lift * cos(angle) - right * (side * sin(angle));
	vec3 tocamera = grass_camera.xyz - (body + out_ * (0.5 * halfspan));
	float upper = (dot(normal, tocamera) >= 0.0) ? 1.0 : 0.0;
	// the tile: its column the kind, its row the side; the picture's rows counted from its top, the v of the texture from its bottom
	int row = (upper > 0.5) ? 0 : 1;
	vec2 origin = vec2(float(kind), float(3 - row)) * 0.25;
	vec2 coord = origin + vec2(0.5 + side * 0.5 * corner.x, corner.y) * 0.25;
	// smaller near the end of the reach, then gone
	if (distance > reach * 0.85)
		position = mix(position, body, smoothstep(reach * 0.85, reach, distance));
	emit(position, (upper > 0.5) ? normal : -normal, coord, vec4(0.0, float(kind + 4 * row), 0.0, 0.0));
}

void fly(int index, float reach)
{
	int swarm = index / FLIES_PER_SWARM;
	int member = index % FLIES_PER_SWARM;
	uint state = hash(uint(swarm) * 0x9E3779B9U ^ hash(uint(int(grass_part.z)) * 0x85EBCA6BU ^ hash(uint(int(grass_part.w)) + 0x68E31DA4U)));
	vec2 centre;
	float distance;
	if ((VERTEX_INDEX >= 6) || (false == home(state, min(reach, FLY_REACH), centre, distance)))
	{
		collapse();
		return;
	}
	float time = grass_wind.w;
	int members = 3 + int(random(state) * float(FLIES_PER_SWARM - 2));
	if (member >= members)
	{
		collapse();
		return;
	}
	float swarmheight = mix(0.7, 1.8, random(state));
	float drift = random(state) * PI2;
	uint own = hash(state ^ uint(member) * 0x27D4EB2FU);
	float radius = mix(0.15, 0.5, random(own));
	vec3 speeds = vec3(mix(2.5, 6.0, random(own)), mix(2.0, 5.0, random(own)), mix(3.0, 7.0, random(own)));
	vec3 phases = vec3(random(own), random(own), random(own)) * PI2;
	vec2 place = centre + 0.4 * vec2(sin(0.3 * time + drift), cos(0.23 * time + drift));
	vec3 around = vec3(sin(speeds.x * time + phases.x), 0.6 * sin(speeds.y * time + phases.y), cos(speeds.z * time + phases.z)) * radius;
	// a dart now and then
	around += 0.08 * vec3(sin(17.0 * time + phases.y), sin(13.0 * time + phases.z), sin(19.0 * time + phases.x));
	vec3 body = vec3(place.x, ground(clamp(place, vec2(0.0), vec2(grass_chunk.x))) + swarmheight, place.y) + around;
	// a little quad turned to the camera, the fly drawn in it by insects.frag
	vec3 tocamera = normalize(grass_camera.xyz - body);
	vec3 across = normalize(cross(vec3(0.0, 1.0, 0.0), tocamera));
	vec3 upward = cross(tocamera, across);
	vec2 corner = quad_corner(VERTEX_INDEX) * 2.0 - 1.0;
	float size = 0.007 * (1.0 - smoothstep(min(reach, FLY_REACH) * 0.8, min(reach, FLY_REACH), distance));
	vec3 position = body + (across * corner.x + upward * corner.y) * size;
	emit(position, tocamera, corner, vec4(1.0, 0.0, 0.0, 0.0));
}

void main()
{
	read_chunk();
	float reach = INSECT_REACH;
	int butterflies = int(INSECT_BUTTERFLIES);
	int index = INSTANCE_INDEX;
	if (index < butterflies)
		butterfly(index, reach * BUTTERFLY_REACH_SHARE);
	else
		fly(index - butterflies, reach);
}
