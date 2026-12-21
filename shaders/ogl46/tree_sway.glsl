// the wind swaying a tree of TreeGenX. the generator writes how each vertex goes in the wind into the userdata of the model
// (world/trees/treeexport.cpp, sway_of()): x m it goes along a wind of 10 m/s, the crown bending the more the higher it is; y m its
// leaves and twigs flutter; z the phase of the flutter, 0..1. what sways is told by the draw, not by the vertices: swaying of the model
// block is 1 only while a tree of TreeGenX is drawn (TModel3d::sways()). the userdata of other geometry hold other things (the
// blending of the tracks: the distances from their ends, w passing 2 and y 10000 at a switch), and a mark in the vertices met them:
// a switch flew kilometres across the view.
// tree_wind (gl::scene_ubs): xyz the wind in the world, m/s, none with treegenx.wind off; w the time, s, wrapped where every
// motion below is at the beginning of its cycle; tree_wind_past the same for the frame the velocities of the colour pass point to
// (the last one with the temporal anti-aliasing). set once a frame: each pass turns the sway into the space of its own view with
// inv_view, which every pass drawing the scenery sets together with the place of its camera (camera_hi, camera_lo), so the colour
// pass, its depth prepass and the shadows of the sun and of the headlights sway the vertices alike and the depths and the shadows
// meet. trees::sway_shift() (world/trees/treeexport.cpp) is the same sum on the cpu: the bounds the trees are culled with are as
// much larger as it can reach (trees::sway_reach()), so a change here is a change there
#ifndef TREE_SWAY_GLSL
#define TREE_SWAY_GLSL

#include "wind_gust.glsl"

// the displacement of a vertex in the space of the view, m. Userdata: the userdata of the vertex; Mv: the modelview of its instance;
// Wind: tree_wind, or tree_wind_past for where the vertex was in the frame the velocities point to; Scroll: the gusts carried as far
// as in that frame (wind_gust.glsl)
vec3 tree_sway_at(vec4 userdata, mat4 mv, vec4 wind, vec2 scroll)
{
	if ((swaying < 0.5) || (userdata.x + userdata.y <= 0.0))
		return vec3(0.0);
	float speed = length(wind.xyz);
	if (speed < 0.05)
		return vec3(0.0);
	vec3 along = wind.xyz / speed;
	// the vertical: +y of the local axes of the body at the camera in the world (gl::scene_ubs::world_frame), (0, 1, 0) on the
	// plane; the wind comes in the world axes. trees::sway_shift() keeps the plane's form, its reach is the same
	vec3 up = vec3(0.0, 1.0, 0.0) * mat3(world_frame);
	float time = wind.w;
	// the trees apart, by where each stands in the world: the place of the instance, less the whole 64 m of the place of the camera.
	// the waves below repeat every 64 m, so those drop out and the numbers stay small wherever the scenery is; and they go smoothly
	// from place to place, so the last bits of a place, which change as the camera moves, never make a tree jump in its sway
	vec3 place = camera_lo.xyz + mat3(inv_view) * mv[3].xyz;
	const float turn = 6.2831853 / 64.0;
	float apart = dot(place.xz, vec2(17.0, 23.0) * turn) + 1.7 * sin(dot(place.xz, vec2(-29.0, 13.0) * turn));
	float pace = dot(place.xz, vec2(11.0, -31.0) * turn);
	// the crown leans with the wind, the more the stronger it blows (as the square of the speed, up to 1.6 times the lean at 10 m/s),
	// and swings about the lean, slowly, with the gusts, each tree hurrying and tarrying in its own time
	float strength = min(speed * speed / 100.0, 1.6);
	// with gfx.wind.gusts in the gusts of the field the grass sways in too (wind_gust.glsl): a lull bends the crown a third as
	// far as a gust, a gust no further than the tree's own gusts did (trees::sway_reach())
	bool infield = wind_gusts();
	float gust = infield ? 0.3 + 0.7 * wind_gust_at(mod(camera_hi.xz, 256.0) + place.xz, scroll) : 0.8 + 0.2 * sin(time * 0.31 + apart);
	float swing = sin(time * 1.4 + apart + 0.9 * sin(time * 0.23 + pace));
	vec3 shift = along * (userdata.x * strength * gust * (0.6 + 0.4 * swing));
	// the leaves and the twigs flutter fast, across the wind and up and down, each in its own phase; at most 1.5 times the flutter
	// at 8 m/s
	vec3 side = cross(up, along);
	float flutter = userdata.y * min(speed / 8.0, 1.5) * sin(time * 7.0 + 18.849556 * userdata.z + apart);
	// a gust of the field shakes the leaves harder
	if (infield)
		flutter *= gust;
	shift += (side * 0.6 + up * 0.8) * flutter;
	// a branch swings on its own (treegenx.detail), faster than the crown, each in its own phase: w of the userdata above its 2 the
	// whole centimetres it swings the vertex at 10 m/s and its phase after the point (trees::BranchSway()); none at a w of 2
	float coded = max(userdata.w - 2.0, 0.0);
	float centimetres = floor(coded);
	shift += (along * 0.7 + side * 0.4 + up * 0.25) * (centimetres * 0.01 * strength * gust * sin(time * 3.1 + 6.2831853 * (coded - centimetres) + apart));
	// out of the world into the view of the pass: inv_view is a rotation, its transpose the rotation back
	return transpose(mat3(inv_view)) * shift;
}

// the displacement of a vertex in this frame
vec3 tree_sway(vec4 userdata, mat4 mv)
{
	return tree_sway_at(userdata, mv, tree_wind, wind_gust.xy);
}

// true for a leaf of a tree in more detail (treegenx.detail): the generator adds 2 to the phase of its flutter, whole turns of it
// (world/trees/treemesh.h, leaf_mark)
bool tree_leaf(vec4 userdata)
{
	return (swaying > 0.5) && (userdata.z >= 1.5);
}

// the shade of a tree, which its leaves take: each a little lighter or darker, yellower or bluer than the next, as the trees of
// one species are, told by where the tree stands in the world
vec3 tree_tint(mat4 mv)
{
	vec3 place = camera_lo.xyz + mat3(inv_view) * mv[3].xyz;
	// smooth in the place, with no edges a tree standing on one could flicker across as the camera moves; its waves a few metres
	// long, so trees as far apart as they grow differ
	vec2 at = camera_hi.xz + place.xz;
	float light = 1.0 + 0.22 * sin(dot(at, vec2(0.91, 0.37)) + 2.0 * sin(dot(at, vec2(-0.29, 0.83))));
	float hue = sin(dot(at, vec2(0.43, -0.97)) + 2.0 * sin(dot(at, vec2(0.77, 0.21))));
	return light * vec3(1.0 + 0.22 * hue, 1.0 + 0.06 * hue, 1.0 - 0.28 * hue);
}

#endif
