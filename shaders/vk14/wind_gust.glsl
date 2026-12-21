// the gusts of the wind over the land (gfx.wind.gusts): one field of them which the trees of TreeGenX (tree_sway.glsl) and the grass
// (grass_plant.glsl) both sway in, so a gust runs through a field and the crowns beside it at once. world/windgust.h is the same sum
// on the cpu: a change here is a change there. the field stands still in the air and the wind carries it: wind_gust (gl::scene_ubs)
// xy how far it has carried the gusts in this frame, zw in the frame the velocities of the colour pass point to, m in x and z of the
// world wrapped to 256 m (wind::Carried()); x below 0 with gfx.wind.gusts off, the trees and the grass then swaying each in its own
// gusts, as before
#ifndef WIND_GUST_GLSL
#define WIND_GUST_GLSL

bool wind_gusts()
{
	return wind_gust.x >= 0.0;
}

// the place in the world, x and z, less its whole 256 m, of a point given from the camera of the pass in the axes of the world: the
// field repeats every 256 m. camera_hi is whole 64 metres, which a float holds exactly, so what's left of it is exact
vec2 gust_place(vec3 fromcamera)
{
	return mod(camera_hi.xz, 256.0) + camera_lo.xz + fromcamera.xz;
}

// how much of a gust blows at Place (gust_place()) with the gusts carried as far as Scroll: 0 a lull .. 1 a gust (wind::Gust())
float wind_gust_at(vec2 place, vec2 scroll)
{
	const float turn = 6.2831853 / 256.0;
	vec2 at = place - scroll;
	float wave = 0.5 * sin(dot(at, vec2(3.0, 1.0) * turn))
	           + 0.3 * sin(dot(at, vec2(-2.0, 5.0) * turn) + 1.3)
	           + 0.2 * sin(dot(at, vec2(7.0, -4.0) * turn) + 4.1);
	return smoothstep(-0.3, 0.7, wave);
}

#endif
