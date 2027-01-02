// gfx.grass.natural: the grass (not the crops) as a sward, the part of grass_plant.glsl which makes its plants. it has two kinds
// of draws, each with a layer of its own (grass_layer()): the blades, thin and bowed under their own weight, growing in tufts;
// and the flowering stems standing over them, with a loose head of spikelets. the sward is taller and lower by the patch, some
// of its blades are dead, and what is deep in it gets little of the sun (grass_canopy.glsl).
//
// fewer plants are drawn further away and each is as much wider, so the ground is covered the same at any distance
// (natural_thinning(), the same as in grass_field::addSward())

// the layers of the draws, in the segments of grass_part.y (grass_field::Layer)
const int GRASS_LAYER_BLADES = 1;
const int GRASS_LAYER_STEMS = 2;
const int GRASS_LAYER_STEP = 16;

// what of the colour of a kind, which is that of a blade seen in the sun, a leaf reflects; as grassNaturalAlbedo of fargrass.h
const float NATURAL_ALBEDO = 0.85;
// metres the blades are drawn whole up to; as grassNaturalWhole of fargrass.h
const float NATURAL_WHOLE = 6.0;
// blades of a tuft
const float NATURAL_TUFT = 14.0;
// leaf area over a square metre of ground painted fully
const float NATURAL_LEAVES = 4.5;
// what the light which comes through the blades about it does to the colour of a blade
const vec3 NATURAL_WARMTH = vec3(1.06, 1.03, 0.72);

int grass_layer()
{
	return int(grass_part.y) / GRASS_LAYER_STEP;
}

int natural_segments()
{
	return int(grass_part.y) % GRASS_LAYER_STEP;
}

// the spikelets of a stem of so many segments; as grass_field::Spikelets()
int natural_spikelets(int segments)
{
	return (segments >= 3) ? 30 : ((segments == 2) ? 10 : 2);
}

// the share of the plants drawn at a distance for speed
float natural_thinning(float distance, float whole)
{
	return min(1.0, whole / max(distance, 0.01));
}

// a plant bowing as an arc of a circle
struct arc_s
{
	vec2 way; // it leans
	float foot; // the angle from upright at the root, rad
	float turn; // and how much more of it at the tip
};

arc_s natural_arc(vec2 lean)
{
	arc_s arc;
	float angle = length(lean);
	arc.way = (angle > 1e-4) ? lean / angle : vec2(1.0, 0.0);
	angle = min(angle, 2.3);
	arc.foot = 0.25 * angle;
	arc.turn = 0.75 * angle;
	return arc;
}

// the place T up the arc of a plant of the length: along its way and up
vec2 arc_point(arc_s arc, float t, float len)
{
	if (arc.turn < 1e-3)
		return vec2(sin(arc.foot), cos(arc.foot)) * (t * len);
	float angle = arc.foot + arc.turn * t;
	return vec2(cos(arc.foot) - cos(angle), sin(angle) - sin(arc.foot)) * (len / arc.turn);
}

vec3 natural_point(vec3 root, arc_s arc, float t, float len)
{
	vec2 at = arc_point(arc, t, len);
	return root + vec3(arc.way.x * at.x, at.y - 0.015, arc.way.y * at.x);
}

// the kind a number 0..1 picks by the densities here; -1: none
int natural_kind(vec4 cover, float pick)
{
	float covered = cover.x + cover.y + cover.z + cover.w;
	if (covered > 1.0)
		cover /= covered;
	float sum = 0.0;
	for (int i = 0; i < 4; ++i)
	{
		sum += cover[i];
		if (pick < sum)
			return i;
	}
	return -1;
}

// two value noises of the ground at once, 0..1, smooth between the corners of the squares of side 1: a hash for a corner, as the
// sward asks for them at every vertex
vec2 corner_pair(vec2 corner)
{
	uint bits = hash((uint(int(corner.x)) * 0x8DA6B343U) ^ (uint(int(corner.y)) * 0xD8163841U));
	return vec2(float(bits & 0xFFFFU), float(bits >> 16)) * (1.0 / 65535.0);
}

vec2 pair_noise(vec2 p)
{
	vec2 cell = floor(p);
	vec2 f = p - cell;
	f = f * f * (3.0 - 2.0 * f);
	vec2 bottom = mix(corner_pair(cell), corner_pair(cell + vec2(1.0, 0.0)), f.x);
	vec2 top = mix(corner_pair(cell + vec2(0.0, 1.0)), corner_pair(cell + vec2(1.0, 1.0)), f.x);
	return mix(bottom, top, f.y);
}

// which way the sward lies at a place in the world and how far, rad: pressed down by the wind and the rain in patches
vec2 sward_lie(vec2 place)
{
	return (pair_noise(place / 2.1 + 5.0) - 0.5) * 1.3 + (pair_noise(place / 7.0 + 91.0) - 0.5) * 0.9;
}

// the dead sward of the winter, which the rain and the snow laid down: which way and how far, rad. the blades of a patch lie the
// same way, downhill on a slope, flatter in some places than in others, which leaves humps between them
const float WINTER_SLOPE = 5.0;
// metres a kind is no taller than to stay as a lawn does in the winter, and from which it's all straw
const float WINTER_LOW = 0.12;
const float WINTER_TALL = 0.3;
// how much of its colour the straw of the winter lost, and what's left of it. as in rendering/common/fargrass.h
const float WINTER_BLEACH = 0.45;
const vec3 WINTER_STRAW = vec3(1.16, 1.12, 1.00);
const vec3 WINTER_RUST = vec3(1.0, 0.8, 0.6);
vec2 winter_lie(vec2 place, vec2 downhill)
{
	vec2 way = (pair_noise(place / 6.3 + 37.0) - 0.5) * 2.0 + (pair_noise(place / 1.9 + 53.0) - 0.5) * 0.7 + downhill * WINTER_SLOPE;
	way /= max(length(way), 1e-3);
	return way * mix(0.75, 1.45, pair_noise(place / 1.3 + 17.0).x);
}

void natural_out(vec3 position, vec3 past, vec3 normal, vec3 albedo, vec4 canopy, vec4 bladeframe)
{
	f_pos = modelview * vec4(position, 1.0);
	f_normal = normalize(modelviewnormal * normal);
	f_albedo = albedo;
	f_blade = bladeframe;
	f_canopy = canopy;
	f_clip_pos = projection * f_pos;
	f_clip_future_pos = (projection * future) * (modelview * vec4(past, 1.0));
	gl_Position = f_clip_pos;
	UserData = vec4(0.0);
}

void natural_plant()
{
	int layer = grass_layer();
	int segments = natural_segments();
	bool stem = (layer == GRASS_LAYER_STEMS);

	int number = INSTANCE_ID;
	uint tileseed = hash(uint(int(grass_part.z)) * 0x85EBCA6BU ^ hash(uint(int(grass_part.w)) + 0x165667B1U + uint(layer) * 0x3C6EF372U));
	uint state = hash(uint(number) * 0x9E3779B9U ^ tileseed);
	uint shiftstate = tileseed;
	vec2 shift = vec2(random(shiftstate), 0.0);
	shift.y = random(shiftstate);
	float side = grass_tile.z;

	// the place: of a tuft by the R2 sequence in integers, and of the blade about its middle. the blades of all the tufts are
	// numbered in turn, so fewer blades thin every tuft out alike; some blades stand between the tufts
	float tufts = max(1.0, floor(grass_tile.w / NATURAL_TUFT));
	int tuft = stem ? number : (number % int(tufts));
	uint tuftstate = hash(uint(tuft) * 0xC2B2AE35U ^ tileseed ^ 0x5851F42DU);
	vec2 stride = vec2(uvec2(uint(tuft)) * uvec2(3242174889u, 2447445414u)) * (1.0 / 4294967296.0);
	vec2 tuftjitter = vec2(random(tuftstate), 0.0);
	tuftjitter.y = random(tuftstate);
	tuftjitter -= 0.5;
	float tuftheight = random(tuftstate);
	float tufthue = random(tuftstate) * 2.0 - 1.0;
	float tuftspread = mix(0.02, 0.085, random(tuftstate));
	float count = stem ? grass_tile.w : tufts;
	vec2 middle = grass_tile.xy + fract(shift + stride + tuftjitter * (1.3 / sqrt(count))) * side;
	float around = random(state) * 6.2831853;
	float away = sqrt(random(state));
	float loose = random(state);
	vec2 scattered = vec2(random(state), 0.0);
	scattered.y = random(state);
	vec2 outward = vec2(cos(around), sin(around));
	vec2 point = middle;
	if (false == stem)
		point = (loose < 0.35) ? grass_tile.xy + scattered * side : middle + outward * (away * tuftspread);

	// left out before anything is read: past the share drawn at the distance along the ground
	float whole = stem ? NATURAL_WHOLE * 1.5 : NATURAL_WHOLE;
	float rank = (float(number) + 0.5) / grass_tile.w;
	float flatdistance = length(point - grass_camera.xz);
	float fade = 1.0 - smoothstep(grass_lod.y, grass_lod.z, flatdistance);
	if (rank >= natural_thinning(flatdistance, whole) * fade)
	{
		collapse();
		return;
	}
	vec2 local = clamp(point / grass_chunk.x, vec2(0.0), vec2(1.0));
	vec4 density = texture(grass_density, (local * grass_chunk.z + 0.5) / (grass_chunk.z + 1.0));
	float holeside = float(textureSize(grass_holes, 0).x);
	float hole = texture(grass_holes, (local * (holeside - 1.0) + 0.5) / holeside).r;
	read_shares();
	vec4 shares = stem ? vec4(grass_light[0].w, grass_light[1].w, grass_light[2].w, grass_light[3].w) : vec4(grass_light[0].z, grass_light[1].z, grass_light[2].z, grass_light[3].z);
	int kind = natural_kind(density * shares / max(grass_part.x, 1e-3), random(state));
	if (kind < 0 || hole > 0.5)
	{
		collapse();
		return;
	}
	vec3 groundnormal;
	float groundheight = ground(point, groundnormal);
	vec3 root = vec3(point.x, groundheight, point.y);
	float distance = length(root - grass_camera.xyz);
	float share = natural_thinning(distance, whole) * fade;
	if (rank >= share)
	{
		collapse();
		return;
	}
	read_kind(kind);

	vec2 place = grass_part.zw * side + (point - grass_tile.xy);
	float seasonal = grass_dry[kind].a;
	float painted = clamp(density[kind] * 1.5, 0.0, 1.0);
	// how tall the sward stands here, against the height of its kind, and how yellow or blue it is by the patch
	vec2 broad = pair_noise(place / 5.3 + 11.0);
	float stands = 0.38 + 0.5 * broad.x + 0.62 * pair_noise(place / 0.9 + 73.0).x;
	// gfx.grass.winter: the tall kinds are dead and stay as long as they grew, they lie down instead (winter_lie()); the lawns
	// are as they were
	float dormant = grass_base[kind].a;
	float winter = clamp(dormant / max(seasonal, 0.05), 0.0, 1.0) * smoothstep(WINTER_LOW, WINTER_TALL, grass_shape[kind].x);
	float grown = mix(1.0, mix(grass_season.z, 1.0, winter), seasonal) * mix(0.45, 1.0, painted) * stands;
	// no meadow is the same all over: by the patch it's drier or greener, paler or darker, and in the winter laid down or left standing
	vec2 mixed = pair_noise(place / 3.7 + 29.0);
	vec2 mixedwide = pair_noise(place / 17.0 + 3.0);
	float sward = grass_shape[kind].x * grown;
	// the last of the plants drawn at the distance grow in
	float grows = 1.0 - smoothstep(share * 0.75, share, rank);
	float buried = snow_over(root);
	float heightrandom = random(state);
	float leanrandom = random(state);
	float shade = random(state);
	float phase = random(state);
	float early = random(state);
	float deadrandom = random(state);
	float bend = grass_shape[kind].w;
	float wider = 1.0 / natural_thinning(distance, whole);

	// a lawn is no canopy: hardly any shade in it, and nothing lies in it
	float tall = clamp(grass_shape[kind].x / 0.3, 0.1, 1.0);
	vec2 lie = sward_lie(place) * tall;
	bool dead = (false == stem) && (deadrandom < grass_tip[kind].a);
	bool lush = fract(shade * 31.7 + early * 17.3) < GRASS_LUSH * mix(1.0, mix(0.2, 2.6, mixedwide.x), winter);
	// hardly any of the stems last the winter
	if (stem && deadrandom < mix(0.55, 0.95, mixed.x) * winter)
	{
		collapse();
		return;
	}
	float len;
	vec2 lean;
	if (stem)
	{
		len = grass_lods[kind].w * mix(1.0, grown, 0.7) * mix(0.7, 1.25, heightrandom);
		// the heavier the head droops, the more its stem bows, and all of a patch the same way
		lean = outward * (bend * (0.2 + 0.9 * leanrandom * leanrandom)) + lie * (0.5 + 1.3 * grass_headshape[kind].z);
	}
	else
	{
		// many low blades under fewer tall ones
		len = sward * mix(0.85, 1.15, tuftheight) * mix(1.0 - grass_shape[kind].y, 1.0 + 0.5 * grass_shape[kind].y, sqrt(heightrandom)) * 1.15;
		lean = outward * (0.1 + bend * (0.5 + 3.4 * leanrandom * leanrandom)) + lie * (0.4 + 0.9 * leanrandom);
		if (dead)
		{
			len *= 0.8;
			lean *= 1.7;
		}
	}
	bool straw = stem || dead || false == lush;
	if (winter > 0.0 && straw)
		lean = mix(lean, winter_lie(place, groundnormal.xz) + outward * 0.12, winter * (0.7 + 0.3 * leanrandom) * mix(0.25, 1.0, smoothstep(0.25, 0.6, mixed.y)));
	if (false == straw)
		// what's green in the winter is the short growth under the dead blades
		len *= mix(1.0, mix(0.2, 0.5, mixedwide.x), winter);
	len = len * grows - buried;
	if (len < 0.015)
	{
		collapse();
		return;
	}
	// on a slope the plants stand upright, a little out of it
	lean += groundnormal.xz * 0.3;
	vec2 bent = lean + wind_sway(root, phase, grass_wind.w, wind_gust.xy) * 1.5;
	float step = velocity_step();
	vec2 bentpast = bent;
	if (step > 0.0)
		bentpast = lean + wind_sway(root, phase, grass_wind.w - step, wind_gust.zw) * 1.5;
	arc_s arc = natural_arc(bent);
	arc_s arcpast = natural_arc(bentpast);

	vec3 toview = normalize(grass_camera.xyz - root - vec3(0.0, len * 0.5, 0.0));
	vec2 acrossview = vec2(-toview.z, toview.x);
	acrossview /= max(length(acrossview), 1e-3);

	// the colours of the kind through the year, as the blades of grass_plant.glsl have them
	float dry = clamp(grass_season.x * seasonal * (0.6 + 0.8 * early), 0.0, 1.0);
	// patches dried out before the rest, of the kinds which have a canopy
	dry = clamp(dry + 0.7 * seasonal * tall * smoothstep(0.45, 0.8, mixedwide.y) * (0.3 + early), 0.0, 1.0);
	dry = mix(dry, 1.0, winter);
	vec3 bottom = mix(grass_base[kind].rgb, grass_dry[kind].rgb * 0.45, dry);
	vec3 top = mix(grass_tip[kind].rgb, grass_dry[kind].rgb, dry);
	top *= mix(vec3(1.0), GRASS_SPRING, grass_season.y * seasonal * (1.0 - dry));
	// the dead blades of a tall kind are straw, bleached by the weather, not the mud of a dormant lawn
	vec3 mud = mix(GRASS_MUD, vec3(1.0), winter);
	bottom = mix(bottom, lush ? grass_base[kind].rgb : bottom * mud, dormant);
	top = mix(top, lush ? grass_tip[kind].rgb * mix(vec3(1.0), GRASS_SPRING, GRASS_LUSH_FRESH) : top * mud, dormant);
	dry *= lush ? 1.0 - dormant : 1.0;
	if (dead)
	{
		top = grass_dry[kind].rgb * mix(0.55, 1.0, shade);
		bottom = top * 0.55;
		dry = 1.0;
	}
	// duller in some patches than in others: no kind is the one green of its colour all over
	float dull = mix(0.05, 0.4, pair_noise(place / 11.0 + 61.0).x) * tall;
	top = mix(top, vec3(dot(top, vec3(0.3, 0.6, 0.1))), dull);
	bottom = mix(bottom, vec3(dot(bottom, vec3(0.3, 0.6, 0.1))), dull);
	if (dead || false == lush)
	{
		float grey = dot(top, vec3(0.3, 0.6, 0.1));
		top = mix(top, vec3(grey) * WINTER_STRAW, clamp(WINTER_BLEACH * mix(0.2, 1.7, mixed.x), 0.0, 1.0) * winter);
		// rusty where it rots, and some of the blades dark with the wet
		top *= mix(vec3(1.0), WINTER_RUST, smoothstep(0.5, 0.85, mixedwide.y) * winter);
		top *= mix(1.0, 0.55, (fract(shade * 7.3 + mixed.y) < 0.22 ? 1.0 : 0.0) * winter);
		bottom = mix(bottom, top * 0.7, winter);
	}
	// yellower and bluer by the tuft and by the patch
	float clumps = broad.y * 2.0 - 1.0;
	float hue = 0.5 * clumps + 0.35 * tufthue + 0.3 * (fract(shade * 13.7) * 2.0 - 1.0);
	vec3 tint = vec3(1.0 + 0.26 * hue, 1.0 + 0.06 * hue, 1.0 - 0.26 * hue) * (0.79 + 0.42 * shade) * NATURAL_ALBEDO * mix(NATURAL_WARMTH, vec3(1.0), 0.6 * winter);
	// the low patches lie in the shade of the taller ones about them
	float open = mix(1.0, mix(0.55, 1.15, smoothstep(0.55, 1.25, stands)), tall);
	tint *= open * mix(1.0, mix(0.72, 1.16, mixed.y), tall);
	float lai = NATURAL_LEAVES * painted * tall;

	int stalk = 2 * (segments + 1);
	if (stem && VERTEX_ID > stalk)
	{
		// a spikelet: a kite hanging from its branch, the lower branches longer
		int cards = natural_spikelets(segments);
		int card = (VERTEX_ID - stalk - 1) / 6;
		int corner = clamp((VERTEX_ID - stalk - 1) % 6 - 1, 0, 3);
		vec4 head = grass_headshape[kind];
		uint cardstate = hash(state ^ uint(card) * 0x9E3779B9U);
		float turn = random(cardstate) * 6.2831853;
		float reach = random(cardstate);
		float along = (float(card) + 0.5 * random(cardstate)) / float(cards);
		float headlength = min(head.x, len * 0.6);
		float from = 1.0 - headlength * (1.0 - along) / len;
		vec3 radial = vec3(cos(turn), 0.0, sin(turn));
		vec3 way = vec3(arc.way.x, 0.0, arc.way.y);
		float angle = arc.foot + arc.turn * from;
		vec3 up = way * sin(angle) + vec3(0.0, cos(angle), 0.0);
		vec3 hang = normalize(radial * 0.28 + up * 1.0 + (way * 0.5 - vec3(0.0, 0.9, 0.0)) * (head.z * along));
		vec3 off = radial * (headlength * 0.09 * (1.0 - 0.7 * along) * reach) + (way * 0.45 - vec3(0.0, 0.35, 0.0)) * (head.z * headlength * along * along);
		// fewer spikelets stand for all of them further away
		float larger = sqrt(30.0 / float(cards));
		float size = (headlength * 0.24 + head.w) * mix(1.0, larger, 0.5) * mix(0.6, 1.2, reach);
		float halfwidth = head.y * 0.5 * larger * wider;
		vec3 across = cross(hang, toview);
		across = dot(across, across) > 1e-6 ? normalize(across) : radial;
		if (corner == 1 || corner == 2)
			off += hang * (size * 0.35) + across * (corner == 1 ? halfwidth : -halfwidth);
		else if (corner == 3)
			off += hang * size;
		vec3 position = natural_point(root, arc, from, len) + off;
		vec3 past = natural_point(root, arcpast, from, len) + off;
		vec3 normal = normalize(toview * 0.45 + radial * 0.35 + vec3(0.0, 0.6, 0.0));
		vec3 headcolour = grass_head[kind].rgb;
		headcolour = mix(headcolour, vec3(dot(headcolour, vec3(0.3, 0.6, 0.1))) * WINTER_STRAW, 0.7 * winter);
		vec3 colour = headcolour * (0.6 + 0.6 * random(cardstate)) * vec3(1.0 + 0.12 * hue, 1.0, 1.0 - 0.15 * hue) * mix(NATURAL_WARMTH, vec3(1.0), 0.6 * winter) * open;
		float depth = clamp(1.0 - (position.y - root.y) / max(sward, 0.05), 0.0, 1.0);
		natural_out(position, past, normal, colour, vec4(0.5, 0.15, depth, -2.0 - lai), vec4(0.0));
		return;
	}

	int index = min(VERTEX_ID, stem ? stalk - 1 : 2 * segments);
	int level = min(index / 2, segments);
	float edge = ((index & 1) == 0) ? -0.5 : 0.5;
	if ((false == stem) && index >= 2 * segments)
		edge = 0.0;
	float t = float(level) / float(segments);
	// a blade bows over its flat side, so it is as wide as it can be across the way it leans; further away it turns to the camera
	vec2 across = vec2(-arc.way.y, arc.way.x);
	across *= (dot(across, acrossview) < 0.0) ? -1.0 : 1.0;
	across = mix(across, acrossview, stem ? 1.0 : mix(0.3, 1.0, smoothstep(4.0, 16.0, distance)));
	across /= max(length(across), 1e-3);
	float width;
	if (stem)
		width = 0.0022 * wider * (1.0 - 0.5 * t);
	else
		width = (0.0022 + 0.12 * grass_shape[kind].z) * mix(0.55, 2.1, pow(fract(early * 7.9), 3.0)) * wider * mix(0.7, 1.0, smoothstep(0.0, 0.3, t)) * (1.0 - pow(t, 2.2));
	vec3 position = natural_point(root, arc, t, len);
	vec3 past = natural_point(root, arcpast, t, len);
	vec3 aside = vec3(across.x, 0.0, across.y) * (edge * width);

	// the upper side of the blade; further away more of the ground's, or a field of blades shimmers
	float angle = arc.foot + arc.turn * t;
	vec3 upper = vec3(-arc.way.x * cos(angle), sin(angle), -arc.way.y * cos(angle));
	upper *= (dot(upper, toview) < 0.0) ? -1.0 : 1.0;
	float near = 1.0 - smoothstep(5.0, 30.0, distance);
	vec3 normal = normalize(groundnormal * mix(1.1, 0.35, near) + upper * mix(0.3, 0.95, near) + vec3(across.x, 0.0, across.y) * (edge * 0.8 * near));

	vec3 colour = mix(bottom, top, smoothstep(0.0, 0.8, t));
	if (stem)
		colour = mix(mix(bottom, top, 0.6), grass_head[kind].rgb, 0.35 + 0.4 * t);
	else
	{
		// the tips of some of the blades dried out
		float tipdry = smoothstep(0.6, 1.0, t) * smoothstep(0.45, 1.0, early);
		colour = mix(colour, grass_dry[kind].rgb, 0.7 * tipdry);
	}
	colour *= tint;
	float depth = clamp(1.0 - (position.y - root.y) / max(sward, 0.05), 0.0, 1.0);
	vec4 bladeframe = stem ? vec4(0.0) : vec4(modelviewnormal * vec3(across.x, 0.0, across.y), edge * 2.0 * near);
	// a living blade lets some of the sun through and has a little gloss, a dry one is straw: matte and opaque (grass_surface.glsl)
	float living = 1.0 - 0.85 * dry;
	natural_out(position + aside, past + aside, normal, colour, vec4(0.6 * living, 0.3 * living, depth, -2.0 - lai), bladeframe);
}
