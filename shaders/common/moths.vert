#version 460 core
#define STAGE_VERTEX 1
#include "bindings.glsl"
// a swarm of moths at a lit lamp (gfx::moths): ten moths flying about it, a little under it, circling it and wandering quick and
// jerky, their wings beating fast (two quads hinged at the body, the pictures of the moths of the atlas fx/butterflies, its tiles
// 13 .. 15), all of it worked out here of the time and the seed of the swarm (its place, gfx::moths): no buffers, no textures of
// an animation. the modelview puts the light point at the origin, the axes as the world's; the wings drawn by insects.frag
// (f_insect.x 2: the picture keyed out as a butterfly's, no gloss)

#include "common.glsl"

// the seed of the swarm, and the clock of the insects (gfx::InsectPlaces::Time())
#ifdef RENDERER_VULKAN
#define MOTH_SEED pc.flags
#define MOTH_TIME pc.data[0].x
#else
layout(location = 0) uniform uint moth_seed;
#define MOTH_SEED moth_seed
layout(location = 1) uniform float moth_time;
#define MOTH_TIME moth_time
#endif

layout(location = 0) out vec3 f_normal;
layout(location = 2) out vec2 f_coord;
layout(location = 3) out vec4 f_pos;
layout(location = 4) out vec4 f_clip_pos;
layout(location = 5) out vec4 f_clip_future_pos;
// read by light_common.glsl: a driver that checks the stages (NVIDIA; Metal under MoltenVK) links no program whose fragment
// stage reads an input the vertex stage doesn't write
layout(location = 7) out vec4 UserData;
// x: 2 a moth (insects.frag); y: the tile of the atlas (the kind + 16 x its row)
layout(location = 18) flat out vec4 f_insect;

const int MOTHS = 10;      // of a swarm
const int VERTICES = 12;   // of a moth: its two wings, a quad each
const float PI2 = 6.28318530718;
// the clock of the insects starts anew every hour (gfx::InsectPlaces::Time(), as insects.vert): every speed of a turn is a whole
// number of turns an hour, so nothing jumps when it does, and the time stays small (the beats of the wings smooth however long
// the game runs)
const float CLOCK = 3600.0;
float cyclic(float speed)
{
	return round(speed * (CLOCK / PI2)) * (PI2 / CLOCK);
}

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

// a wander along an axis: two sines of their own sizes and speeds, and a quick dart; its value and how fast it changes
vec2 wander(inout uint state, float time, float big, float small)
{
	float w1 = cyclic(mix(4.0, 7.0, random(state)));
	float w2 = cyclic(mix(9.0, 13.0, random(state)));
	float w3 = cyclic(mix(18.0, 26.0, random(state)));
	float p1 = random(state) * PI2;
	float p2 = random(state) * PI2;
	float p3 = random(state) * PI2;
	float a3 = 0.022;
	return vec2(big * sin(w1 * time + p1) + small * sin(w2 * time + p2) + a3 * sin(w3 * time + p3),
	            big * w1 * cos(w1 * time + p1) + small * w2 * cos(w2 * time + p2) + a3 * w3 * cos(w3 * time + p3));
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

// a corner of the wings of a moth
struct moth_corner_s
{
	vec3 position;
	vec3 normal;
	int kind;
	vec2 across; // over the picture of the kind, 0 .. 1
};

// the corner (one of the VERTICES) of the moth at the time t
moth_corner_s moth_corner(int moth, int local, float t)
{
	uint state = hash(MOTH_SEED ^ hash(uint(moth) * 0x9E3779B9U + 0x632BE5ABU));
	// the kind (the tiles of the atlas): the pale ones the commonest, as the swarm of animals/cmy had them
	float pick = random(state);
	int kind = (pick < 0.5) ? 13 : (pick < 0.85) ? 14 : 15;
	float halfspan = mix(0.026, 0.032, random(state));
	// where it keeps about the lamp: a little under it, circling it at its own speed, one way or the other
	float a0 = random(state) * PI2;
	float r0 = mix(0.08, 0.28, random(state));
	float y0 = mix(-0.40, -0.12, random(state));
	float w0 = cyclic(mix(0.3, 2.5, random(state)) * ((random(state) < 0.5) ? -1.0 : 1.0));
	float flapfrequency = mix(12.0, 16.0, random(state));
	float flapphase = random(state) * PI2;
	float wflap = cyclic(PI2 * flapfrequency);
	// the flight: the circling, and the wander about it, quick and jerky as the moths' at a light (as the animation of animals/cmy
	// had it: about 1.4 m/s, a quarter of a metre about the lamp and under it)
	vec2 wx = wander(state, t, 0.16, 0.08);
	vec2 wy = wander(state, t, 0.11, 0.05);
	vec2 wz = wander(state, t, 0.16, 0.08);
	float angle0 = a0 + w0 * t;
	vec3 body = vec3(r0 * cos(angle0) + wx.x, y0 + wy.x, r0 * sin(angle0) + wz.x);
	vec3 velocity = vec3(-r0 * w0 * sin(angle0) + wx.y, wy.y, r0 * w0 * cos(angle0) + wz.y);
	// not into the lamp, nor far off it
	body.y = min(body.y, 0.03);
	float across = length(body.xz);
	if (across > 0.55)
		body.xz *= 0.55 / across;

	// the wings beating fast
	float beat = 0.5 + 0.5 * sin(wflap * t + flapphase);
	float angle = mix(radians(-25.0), radians(65.0), beat);
	vec3 up = vec3(0.0, 1.0, 0.0);
	vec3 forward = (dot(velocity, velocity) > 1e-6) ? normalize(velocity) : vec3(1.0, 0.0, 0.0);
	vec3 right = cross(forward, up);
	right = (dot(right, right) > 1e-6) ? normalize(right) : vec3(1.0, 0.0, 0.0);
	vec3 lift = cross(right, forward);

	int wing = local / 6;                      // 0 the left one, 1 the right one
	float side = (wing == 0) ? -1.0 : 1.0;
	vec2 corner = quad_corner(local);          // x: out from the body to the tip, y: from the back to the head
	vec3 out_ = right * (side * cos(angle)) + lift * sin(angle);
	vec3 position = body + forward * ((corner.y - 0.5) * 2.0 * halfspan) + out_ * (corner.x * halfspan);
	vec3 normal = lift * cos(angle) - right * (side * sin(angle));
	return moth_corner_s(position, normal, kind, vec2(0.5 + side * 0.5 * corner.x, corner.y));
}

void main()
{
	UserData = vec4(0.0);
	int moth = VERTEX_INDEX / VERTICES;
	int local = VERTEX_INDEX % VERTICES;
	if (moth >= MOTHS)
	{
		collapse();
		return;
	}
	moth_corner_s corner = moth_corner(moth, local, MOTH_TIME);
	int kind = corner.kind;
	f_pos = modelview * vec4(corner.position, 1.0);
	vec3 viewnormal = normalize(modelviewnormal * corner.normal);
	// the side of the wing seen: the upper one when the camera is above its plane
	bool upper = dot(viewnormal, -f_pos.xyz) >= 0.0;
	// the tile: its column the kind, its row the side (the atlas of 8 x 4 tiles, as insects.vert reads it)
	int row = 2 * (kind / 8) + (upper ? 0 : 1);
	vec2 tilesize = vec2(0.125, 0.25);
	vec2 origin = vec2(float(kind % 8), float(3 - row)) * tilesize;
	f_coord = origin + corner.across * tilesize;
	f_normal = upper ? viewnormal : -viewnormal;
	f_clip_pos = projection * f_pos;
	// where the corner was in the frame the velocities point to
	vec4 past = f_pos;
	float seconds = velocity_step();
	if (seconds > 0.0)
		past = modelview * vec4(moth_corner(moth, local, MOTH_TIME - seconds).position, 1.0);
	f_clip_future_pos = (projection * future) * past;
	gl_Position = f_clip_pos;
	f_insect = vec4(2.0, float(kind + 16 * row), 0.0, 0.0);
}
