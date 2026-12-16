#version 460 core
#define STAGE_VERTEX 1
// butterflies and flies (gfx::FieldInsects): over the grass of the heightmap terrain, drawn with the tiles of the grass seen
// (grass.vert) near the camera, and at the places of the classic terrain painted with grass or water near it
// (gfx::InsectPlaces), made of the numbers of their vertices and their instances.
//
// the first instances of a tile or a place are butterflies, in clusters of a few of the same kind: each cluster has its place
// (in a tile over the grass painted there, the denser it is the likelier), each butterfly flies about a place of its own near
// it in circles of its own, its wings beating (two quads hinged at the body, the pictures of the atlas fx/butterflies: thirteen
// kinds of Poland, from rusalka pawik to czerwonczyk dukacik). the rest are flies, in swarms of a few dancing about a place, more of them over
// water, a quad turned to the camera each. an instance without a place collapses into a point outside the view

#include "common.glsl"

#define VERTEX_INDEX gl_VertexIndex
#define INSTANCE_INDEX gl_InstanceIndex
// the parameters of the tile and of the frame in the push constants, as grass.vert has them
#define grass_tile pc.data[0]
#define grass_part pc.data[1]
#define grass_camera pc.data[2]
#define grass_wind pc.data[4]
// the butterflies of a tile or a place (the first instances), how far from the camera the insects are drawn (centimetres), and
// whether a place is drawn: data[0] its point relative to the camera and its number, data[1] the normal of the ground there
// and whether it's water, the camera at the origin
#define INSECT_BUTTERFLIES float(pc.flags)
#define INSECT_REACH (float(pc.pad1) * 0.01)
#define INSECT_PLACE (pc.pad0 != 0u)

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
// read by light_common.glsl: Metal (MoltenVK) makes no pipeline whose fragment stage reads an output the vertex stage lacks
layout(location = 7) out vec4 UserData;
// x: 0 a butterfly, 1 a fly; y: the tile of the atlas (butterflies: the kind + 16 x its row)
layout(location = 18) flat out vec4 f_insect;

const float PI2 = 6.2831853;
// the clock of the insects starts anew every hour (gfx::InsectPlaces::Time(), as the grass sways by): every speed of a turn is a
// whole number of turns an hour, so nothing jumps when it does
const float CLOCK = 3600.0;
float cyclic(float speed)
{
	return round(speed * (CLOCK / PI2)) * (PI2 / CLOCK);
}
const int BUTTERFLIES_PER_CLUSTER = 6; // the instances of a cluster of butterflies, 3 .. 6 of them fly (fieldinsects.h)
const int FLIES_PER_SWARM = 8;
const float FLY_REACH = 20.0;          // flies are seen to this many metres only (a few centimetres each)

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

// the height of the ground under a point: of the chunk for a tile, of the plane of the place for a place
float ground_at(vec2 point)
{
	if (INSECT_PLACE)
	{
		vec3 normal = grass_part.xyz;
		return grass_tile.y - dot(normal.xz, point - grass_tile.xz) / max(normal.y, 0.5);
	}
	return ground(clamp(point, vec2(0.0), vec2(grass_chunk.x)));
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

// a number of the tile (its place in the world) or of the place, the same in every frame
uint seed_of(uint salt)
{
	if (INSECT_PLACE)
		return hash(uint(grass_tile.w) * 0x85EBCA6BU + salt);
	return hash(uint(int(grass_part.z)) * 0x85EBCA6BU ^ hash(uint(int(grass_part.w)) + salt));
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

// the place of a cluster or a swarm: none (false) past the reach; in a tile also off the chunk and where no grass is painted
// (the more of it the likelier), at a place a little about it
bool home(inout uint state, float reach, out vec2 point, out float distance)
{
	if (INSECT_PLACE)
	{
		point = grass_tile.xz + (vec2(random(state), random(state)) * 2.0 - 1.0) * 2.0;
		distance = length(point - grass_camera.xz);
		return distance <= reach;
	}
	point = grass_tile.xy + vec2(random(state), random(state)) * grass_tile.z;
	distance = 1e9;
	if (any(lessThan(point, vec2(0.0))) || any(greaterThanEqual(point, vec2(grass_chunk.x))))
		return false;
	distance = length(point - grass_camera.xz);
	if (distance > reach)
		return false;
	return random(state) < grassy(point);
}

// a butterfly of a cluster of a few of the same kind, each flying about a place of its own near the others
void butterfly(int index, float reach)
{
	int cluster = index / BUTTERFLIES_PER_CLUSTER;
	int member = index % BUTTERFLIES_PER_CLUSTER;
	uint state = hash(uint(cluster) * 0x9E3779B9U ^ seed_of(0xB5297A4DU));
	vec2 middle;
	float distance;
	if (false == home(state, reach, middle, distance))
	{
		collapse();
		return;
	}
	int members = 3 + min(int(random(state) * 4.0), 3);
	if (member >= members)
	{
		collapse();
		return;
	}
	// the kind of the cluster, the common ones the likelier (the columns of the atlas fx/butterflies): 0 rusalka pawik,
	// 1 / 3 latolistek cytrynek (males, lemon yellow, and females, greenish white), 2 rusalka admiral, 4 paz krolowej, 5 paz
	// zeglarz, 6 rusalka pokrzywnik, 7 mieniak teczowiec, 8 modraszek arion, 9 rusalka zalobnik, 10 niepylak apollo, 11 rusalka
	// ceik, 12 czerwonczyk dukacik
	float pick = random(state);
	int species = (pick < 0.16) ? 0 : (pick < 0.34) ? 1 : (pick < 0.44) ? 2 : (pick < 0.51) ? 4 : (pick < 0.54) ? 5 : (pick < 0.70) ? 6 :
	              (pick < 0.74) ? 7 : (pick < 0.79) ? 8 : (pick < 0.83) ? 9 : (pick < 0.84) ? 10 : (pick < 0.92) ? 11 : 12;
	float spread = mix(1.5, 3.0, random(state));
	state = hash(state ^ (uint(member) + 1U) * 0x27D4EB2FU);
	int kind = (species == 1) ? ((random(state) < 0.6) ? 1 : 3) : species;
	float around = random(state) * PI2;
	vec2 centre = middle + spread * sqrt(random(state)) * vec2(cos(around), sin(around));
	float time = grass_wind.w;
	// the swallowtails bigger, the blue and the copper smaller
	float size = (kind == 4 || kind == 5) ? 1.2 : (kind == 7 || kind == 9 || kind == 10) ? 1.1 : (kind == 8 || kind == 12) ? 0.75 : (kind == 2) ? 1.08 : 1.0;
	float halfspan = mix(0.06, 0.07, random(state)) * size;
	// the flight about its place: two circles of their own sizes and speeds, the height rising and falling
	float r1 = mix(0.6, 1.8, random(state));
	float r2 = mix(0.2, 0.7, random(state));
	float w1 = mix(0.15, 0.35, random(state)) * ((random(state) < 0.5) ? -1.0 : 1.0);
	float w2 = mix(0.5, 1.3, random(state));
	float p1 = random(state) * PI2;
	float p2 = random(state) * PI2;
	float wh = mix(0.25, 0.6, random(state));
	float ph = random(state) * PI2;
	float flapfrequency = mix(7.0, 11.0, random(state));
	float flapphase = random(state) * PI2;
	float glidephase = random(state) * PI2;
	w1 = cyclic(w1);
	w2 = cyclic(w2);
	float w3 = cyclic(w2 * 1.3);
	wh = cyclic(wh);
	float wglide = cyclic(0.7);
	float wflap = cyclic(PI2 * flapfrequency);
	vec2 offset = vec2(r1 * cos(w1 * time + p1) + r2 * cos(w2 * time + p2), r1 * sin(w1 * time + p1) + r2 * sin(w3 * time + p2));
	vec2 velocity = vec2(-r1 * w1 * sin(w1 * time + p1) - r2 * w2 * sin(w2 * time + p2), r1 * w1 * cos(w1 * time + p1) + r2 * w3 * cos(w3 * time + p2));
	vec2 place = centre + offset;
	float height = 0.9 + 1.2 * (0.5 + 0.5 * sin(wh * time + ph));
	float climb = 0.45 * wh * cos(wh * time + ph);
	// the wings: beating, now and then a glide with them held up a little; the body bobs with the beats
	float glide = smoothstep(0.55, 0.85, sin(wglide * time + glidephase));
	float beat = 0.5 + 0.5 * sin(wflap * time + flapphase);
	float angle = mix(mix(radians(-20.0), radians(80.0), beat), radians(12.0), glide);
	vec3 body = vec3(place.x, ground_at(place) + height + 0.02 * (beat - 0.5) * (1.0 - glide), place.y);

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
	// the atlas: 8 x 4 tiles, kind k in column k % 8, its upper side in row 2 * (k / 8) (from the top), its underside below
	int row = 2 * (kind / 8) + ((upper > 0.5) ? 0 : 1);
	vec2 tilesize = vec2(0.125, 0.25);
	vec2 origin = vec2(float(kind % 8), float(3 - row)) * tilesize;
	vec2 coord = origin + vec2(0.5 + side * 0.5 * corner.x, corner.y) * tilesize;
	// smaller near the end of the reach, then gone
	if (distance > reach * 0.85)
		position = mix(position, body, smoothstep(reach * 0.85, reach, distance));
	emit(position, (upper > 0.5) ? normal : -normal, coord, vec4(0.0, float(kind + 16 * row), 0.0, 0.0));
}

// a fly of a swarm dancing about a place, more of them and lower over water
void fly(int index, float reach)
{
	int swarm = index / FLIES_PER_SWARM;
	int member = index % FLIES_PER_SWARM;
	uint state = hash(uint(swarm) * 0x9E3779B9U ^ seed_of(0x68E31DA4U));
	vec2 centre;
	float distance;
	float flyreach = min(reach, FLY_REACH);
	if ((VERTEX_INDEX >= 6) || (false == home(state, flyreach, centre, distance)))
	{
		collapse();
		return;
	}
	bool water = INSECT_PLACE && (grass_part.w > 0.5);
	float time = grass_wind.w;
	int fewest = 5;
	int members = fewest + min(int(random(state) * float(FLIES_PER_SWARM - fewest + 1)), FLIES_PER_SWARM - fewest);
	if (member >= members)
	{
		collapse();
		return;
	}
	float swarmheight = water ? mix(0.4, 1.3, random(state)) : mix(1.1, 2.2, random(state));
	float drift = random(state) * PI2;
	uint own = hash(state ^ uint(member) * 0x27D4EB2FU);
	float radius = mix(0.15, 0.5, random(own));
	vec3 speeds = vec3(mix(2.5, 6.0, random(own)), mix(2.0, 5.0, random(own)), mix(3.0, 7.0, random(own)));
	speeds = vec3(cyclic(speeds.x), cyclic(speeds.y), cyclic(speeds.z));
	vec3 phases = vec3(random(own), random(own), random(own)) * PI2;
	vec2 place = centre + 0.4 * vec2(sin(cyclic(0.3) * time + drift), cos(cyclic(0.23) * time + drift));
	vec3 around = vec3(sin(speeds.x * time + phases.x), 0.6 * sin(speeds.y * time + phases.y), cos(speeds.z * time + phases.z)) * radius;
	// a dart now and then
	around += 0.08 * vec3(sin(cyclic(17.0) * time + phases.y), sin(cyclic(13.0) * time + phases.z), sin(cyclic(19.0) * time + phases.x));
	vec3 body = vec3(place.x, ground_at(place) + swarmheight, place.y) + around;
	// a little quad turned to the camera, the fly drawn in it by insects.frag
	vec3 tocamera = normalize(grass_camera.xyz - body);
	vec3 across = normalize(cross(vec3(0.0, 1.0, 0.0), tocamera));
	vec3 upward = cross(tocamera, across);
	vec2 corner = quad_corner(VERTEX_INDEX) * 2.0 - 1.0;
	float size = 0.02 * (1.0 - smoothstep(flyreach * 0.8, flyreach, distance));
	vec3 position = body + (across * corner.x + upward * corner.y) * size;
	emit(position, tocamera, corner, vec4(1.0, 0.0, 0.0, 0.0));
}

void main()
{
	UserData = vec4(0.0);
	if (false == INSECT_PLACE)
		read_chunk();
	float reach = INSECT_REACH;
	int butterflies = int(INSECT_BUTTERFLIES);
	int index = INSTANCE_INDEX;
	if (index < butterflies)
		butterfly(index, reach);
	else
		fly(index - butterflies, reach);
}
