// the wind swaying a tree of TreeGenX. the generator writes how each vertex goes in the wind into the userdata of the model
// (world/trees/treeexport.cpp, sway_of()): x m it goes along a wind of 10 m/s, the crown bending the more the higher it is; y m its
// leaves and twigs flutter; z the phase of the flutter, 0..1; w 2 for a tree. every other model stays still: one without userdata
// reads the default of the attribute, (0, 0, 0, 1), which is why the mark is 2 and not 1.
// tree_wind (gl::scene_ubs): xyz the wind in the space of the view of the pass, m/s, none with treegenx.wind off; w the time, s.
// the colour pass, its depth prepass and the passes of the sun shadows sway the vertices alike, so the depths and the shadows meet
#ifndef TREE_SWAY_GLSL
#define TREE_SWAY_GLSL

// the displacement of a vertex in the space of the view, m. Userdata: the userdata of the vertex; Mv: the modelview of its instance
vec3 tree_sway(vec4 userdata, mat4 mv)
{
	if ((abs(userdata.w - 2.0) > 0.5) || (userdata.x + userdata.y <= 0.0))
		return vec3(0.0);
	float speed = length(tree_wind.xyz);
	if (speed < 0.05)
		return vec3(0.0);
	vec3 along = tree_wind.xyz / speed;
	float time = tree_wind.w;
	// the trees apart: an instance of a variant is scaled a little on its own (the scale of its node), which the view doesn't change
	float apart = fract(length(mv[0].xyz) * 37.0 + length(mv[1].xyz) * 91.0);
	float phase = 6.2831853 * (userdata.z + apart);
	// the crown leans with the wind, the more the stronger it blows (as the square of the speed, up to 1.6 times the lean at 10 m/s),
	// and swings about the lean, slowly, with the gusts
	float strength = min(speed * speed / 100.0, 1.6);
	float gust = 0.8 + 0.2 * sin(time * 0.31 + apart * 6.2831853);
	float swing = sin(time * (1.4 + 0.6 * apart) + apart * 6.2831853);
	vec3 bend = along * (userdata.x * strength * gust * (0.6 + 0.4 * swing));
	// the leaves and the twigs flutter fast, across the wind and up and down, each in its own phase
	// a submodel scaled down to nothing has no up: it stays where it is (normalize() of nothing would put it at infinity)
	float tall = length(mv[1].xyz);
	if (tall < 1e-6)
		return vec3(0.0);
	vec3 up = mv[1].xyz / tall;
	vec3 side = cross(up, along);
	float flutter = userdata.y * min(speed / 8.0, 1.5) * sin(time * 7.0 + phase * 3.0);
	return bend + (side * 0.6 + up * 0.8) * flutter;
}

#endif
