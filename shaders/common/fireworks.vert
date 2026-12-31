#version 460 core
#define STAGE_VERTEX 1
#include "bindings.glsl"
// a shell of the fireworks of the New Year's Eve (simulation::FireworksShow): its trail as it rises, the flash of its burst and the
// sparks with their trails, all of it worked out here of the seed, the kind and the age of the shell: no buffers and no textures.
// the modelview puts the place it was let off at at the origin, up along +y. drawn by fireworks.frag, added to what is behind it

#include "common.glsl"

// the seed and the kind of the shell; its shape: x its age, y the time up to the burst, seconds, z the height of the burst, w its
// radius, metres; the size of a pixel a metre away from the camera, metres
#ifdef RENDERER_VULKAN
#define SHELL_SEED pc.flags
#define SHELL_KIND pc.pad0
#define SHELL_SHAPE pc.data[0]
#define SHELL_PIXEL pc.data[1].x
#else
layout(location = 0) uniform uint shell_seed;
#define SHELL_SEED shell_seed
layout(location = 1) uniform uint shell_kind;
#define SHELL_KIND shell_kind
layout(location = 2) uniform vec4 shell_shape;
#define SHELL_SHAPE shell_shape
layout(location = 3) uniform float shell_pixel;
#define SHELL_PIXEL shell_pixel
#endif

layout(location = 2) out vec2 f_coord;
layout(location = 3) out vec4 f_pos;
// rgb: the light, w: 1 the flash of the burst, a round spot; 0 a piece of a trail
layout(location = 13) out vec4 f_color;

// simulation::ShellKind
const uint PEONY = 0U;
const uint CHRYSANTHEMUM = 1U;
const uint WILLOW = 2U;
const uint RING = 3U;
const uint CRACKLE = 4U;
const uint PALM = 5U;

// the quads: the flash, the trail of the rising shell, then the pieces of the trails of the sparks (simulation::FireworksShow::
// Shell::Vertices())
const int PIECES = 4;    // of a trail
const int SPARKS = 140;
const float PI2 = 6.28318530718;
// how bright they are beside the night
const float BRIGHTNESS = 2.6;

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

vec3 random_direction(inout uint state)
{
	float y = random(state) * 2.0 - 1.0;
	float angle = random(state) * PI2;
	return vec3(cos(angle) * sqrt(1.0 - y * y), y, sin(angle) * sqrt(1.0 - y * y));
}

vec3 palette(float pick)
{
	int color = int(pick * 8.0);
	if (color == 0)
		return vec3(1.0, 0.03, 0.02);
	if (color == 1)
		return vec3(0.04, 0.85, 0.06);
	if (color == 2)
		return vec3(0.06, 0.14, 1.0);
	if (color == 3)
		return vec3(0.85, 0.88, 1.0);
	if (color == 4)
		return vec3(0.55, 0.04, 1.0);
	if (color == 5)
		return vec3(1.0, 0.20, 0.02);
	if (color == 6)
		return vec3(0.03, 0.75, 0.60);
	return vec3(1.0, 0.45, 0.09);
}

void collapse()
{
	gl_Position = vec4(2.0, 2.0, 2.0, 1.0);
	f_coord = vec2(0.0);
	f_pos = vec4(0.0);
	f_color = vec4(0.0);
}

// a corner of a quad of two triangles (6 vertices): x across -1 .. 1, y along 0 .. 1
vec2 quad_corner()
{
	int c = VERTEX_INDEX % 6;
	return vec2((c == 1 || c == 2 || c == 4) ? 1.0 : -1.0, (c == 2 || c == 4 || c == 5) ? 1.0 : 0.0);
}

// the half width of a point of the size Size at the distance: not under a pixel, or it would flicker
float half_width(float size, vec3 view)
{
	return max(size, 1.1 * SHELL_PIXEL * length(view));
}

// a piece of a trail from Head to Tail (relative to the place the shell was let off at), turned to the camera; First: the end of
// the trail, rounded
void trail_piece(vec3 head, vec3 tail, float size, bool first, vec3 headcolor, vec3 tailcolor)
{
	vec2 corner = quad_corner();
	vec3 a = (modelview * vec4(head, 1.0)).xyz;
	vec3 b = (modelview * vec4(tail, 1.0)).xyz;
	vec3 along = b - a;
	float reach = length(along);
	along = (reach > 1e-3) ? along / reach : vec3(0.0, -1.0, 0.0);
	vec3 side = cross(along, a);
	side = (dot(side, side) > 1e-6) ? normalize(side) : vec3(1.0, 0.0, 0.0);
	float width = half_width(size, a);
	float start = first ? -width : 0.0;
	float place = mix(start, reach, corner.y);
	f_pos = vec4(a + along * place + side * (corner.x * width), 1.0);
	f_coord = vec2(corner.x, place / width);
	f_color = vec4(mix(headcolor, tailcolor, corner.y) * BRIGHTNESS, 0.0);
	gl_Position = projection * f_pos;
}

// the round flash of the burst, lighting the smoke around it
void flash(vec3 center, float size, vec3 color)
{
	vec2 corner = vec2(quad_corner().x, quad_corner().y * 2.0 - 1.0);
	f_pos = modelview * vec4(center, 1.0);
	f_pos.xy += corner * half_width(size, f_pos.xyz);
	f_coord = corner;
	f_color = vec4(color * BRIGHTNESS, 1.0);
	gl_Position = projection * f_pos;
}

// where the rising shell is at an age: slower and slower up to the burst, swaying a little
vec3 rising(float age, float sway)
{
	float left = 1.0 - clamp(age / SHELL_SHAPE.y, 0.0, 1.0);
	return vec3(1.5 * sin(age * 7.0 + sway) * left, SHELL_SHAPE.z * (1.0 - left * left), 1.5 * cos(age * 6.0 + sway) * left);
}

// how a kind of the shell bursts
struct burst_s
{
	float drag;  // how fast the sparks are slowed down by the air, 1/s
	float fall;  // the speed they fall at in the end, m/s
	float trail; // the length of their trails, s
	float life0; // how long they burn, s
	float life1;
};

burst_s burst_of(uint kind)
{
	if (kind == CHRYSANTHEMUM)
		return burst_s(1.7, 5.0, 0.45, 1.6, 2.4);
	if (kind == WILLOW)
		return burst_s(1.2, 9.0, 1.1, 3.2, 4.8);
	if (kind == RING)
		return burst_s(2.0, 4.0, 0.12, 1.3, 1.7);
	if (kind == CRACKLE)
		return burst_s(1.8, 5.0, 0.15, 1.6, 3.0);
	if (kind == PALM)
		return burst_s(1.5, 8.0, 0.8, 2.0, 3.2);
	return burst_s(1.9, 5.0, 0.12, 1.3, 2.1);
}

// where a spark thrown out by Reach (metres it would come to without falling) is Time after the burst
vec3 spark_place(vec3 reach, burst_s burst, float time)
{
	float gone = 1.0 - exp(-burst.drag * time);
	return vec3(0.0, SHELL_SHAPE.z, 0.0) + reach * gone - vec3(0.0, burst.fall * (time - gone / burst.drag), 0.0);
}

// how far the spark is thrown out, as a share of the radius of the burst
vec3 spark_reach(int index, inout uint state)
{
	if (SHELL_KIND == RING)
	{
		// on a circle, the same way tilted for all the sparks
		uint tilt = hash(SHELL_SEED ^ 0x3C6EF372U);
		vec3 axis = random_direction(tilt);
		vec3 across = normalize(cross(axis, (abs(axis.y) < 0.9) ? vec3(0.0, 1.0, 0.0) : vec3(1.0, 0.0, 0.0)));
		float angle = PI2 * float(index) / float(SPARKS);
		return (across * cos(angle) + cross(axis, across) * sin(angle)) * mix(0.96, 1.0, random(state));
	}
	if (SHELL_KIND == PALM)
	{
		// the sparks of a branch go one after another
		uint branch = hash(SHELL_SEED ^ hash(uint(index % 12) + 0x9E3779B9U));
		vec3 direction = random_direction(branch);
		direction = normalize(vec3(direction.x, abs(direction.y) * 0.9 + 0.1, direction.z));
		return direction * mix(0.45, 1.0, random(state)) + random_direction(state) * 0.03;
	}
	// evenly over a ball
	float y = 1.0 - 2.0 * (float(index) + 0.5) / float(SPARKS);
	float angle = 2.39996323 * float(index) + float(SHELL_SEED & 1023U);
	vec3 direction = vec3(cos(angle) * sqrt(1.0 - y * y), y, sin(angle) * sqrt(1.0 - y * y));
	return normalize(direction + random_direction(state) * 0.12) * mix(0.85, 1.0, random(state));
}

void main()
{
	int quad = VERTEX_INDEX / 6;
	float time = SHELL_SHAPE.x - SHELL_SHAPE.y; // since the burst
	uint look = hash(SHELL_SEED);
	vec3 first = palette(random(look));
	vec3 second = palette(random(look));
	bool twocolors = random(look) < 0.45;
	float sway = random(look) * PI2;
	if (SHELL_KIND == WILLOW || SHELL_KIND == PALM)
	{
		first = vec3(1.0, 0.50, 0.14);
		twocolors = false;
	}

	if (quad == 0)
	{
		if (time < 0.0 || time > 0.7)
			collapse();
		else
			flash(vec3(0.0, SHELL_SHAPE.z, 0.0), SHELL_SHAPE.w * 0.6, mix(first, vec3(1.0), 0.35) * exp(-time * 9.0));
		return;
	}
	quad -= 1;
	if (quad < PIECES)
	{
		if (time >= 0.0)
		{
			collapse();
			return;
		}
		float share0 = float(quad) / float(PIECES);
		float share1 = float(quad + 1) / float(PIECES);
		vec3 ember = vec3(1.0, 0.55, 0.20) * 0.22;
		trail_piece(rising(max(SHELL_SHAPE.x - 0.35 * share0, 0.0), sway), rising(max(SHELL_SHAPE.x - 0.35 * share1, 0.0), sway), 0.25,
		            quad == 0, ember * (1.0 - share0), ember * (1.0 - share1));
		return;
	}
	quad -= PIECES;

	int index = quad / PIECES;
	int piece = quad % PIECES;
	uint state = hash(SHELL_SEED ^ hash(uint(index) * 0x9E3779B9U + 0x632BE5ABU));
	burst_s burst = burst_of(SHELL_KIND);
	// the great shells burn longer
	float life = mix(burst.life0, burst.life1, random(state)) * mix(0.8, 1.2, clamp((SHELL_SHAPE.w - 25.0) / 70.0, 0.0, 1.0));
	if (index >= SPARKS || time < 0.0 || time >= life)
	{
		collapse();
		return;
	}
	vec3 reach = spark_reach(index, state) * SHELL_SHAPE.w;
	vec3 color = first;
	if (twocolors && index % 4 == 0)
	{
		// the heart of the ball in another colour
		reach *= 0.45;
		color = second;
	}
	float burnt = time / life;
	float light = pow(1.0 - burnt, 1.3) * (1.0 + 2.0 * exp(-time * 6.0));
	color = mix(color, vec3(1.0, 0.95, 0.85), 0.7 * exp(-time * 9.0));
	if (SHELL_KIND == CRACKLE && burnt > 0.45)
	{
		// the sparks break up: each flashes now and then
		uint moment = hash(state ^ uint(time * 18.0));
		light = (random(moment) < 0.3) ? 2.2 * (1.0 - burnt) + 0.3 : 0.06;
		color = vec3(1.0, 0.85, 0.60);
	}
	float trail = min(burst.trail, time) / float(PIECES);
	float share0 = 1.0 - float(piece) / float(PIECES);
	float share1 = 1.0 - float(piece + 1) / float(PIECES);
	trail_piece(spark_place(reach, burst, time - trail * float(piece)), spark_place(reach, burst, time - trail * float(piece + 1)),
	            0.3 + 0.004 * SHELL_SHAPE.w, piece == 0, color * (light * share0 * share0), color * (light * share1 * share1));
}
