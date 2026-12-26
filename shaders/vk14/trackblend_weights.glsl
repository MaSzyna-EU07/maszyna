// how much of the textures of the tracks joined at the ends p1, p2 and p4 of a switch shows at the fragment, from how far it is
// into the track from them, in the lengths of their blending (track_blend::blending::weigh()): from -100 down where the track
// joined there doesn't blend back and its texture goes all the way to the joint, 10000 where nothing's blended at the end. their
// sum is 1 at the most. the same file for the opengl and the vulkan renderer
vec3 trackblend_weights(vec3 along)
{
	vec3 single = vec3(lessThan(along, vec3(-50.0)));
	vec3 fraction = mix(along, -100.0 - along, single);
	vec3 weights = mix(vec3(0.5), vec3(1.0), single) * clamp(1.0 - fraction, 0.0, 1.0);
	return weights / max(weights.x + weights.y + weights.z, 1.0);
}
