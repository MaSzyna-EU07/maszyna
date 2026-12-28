// the velocity target of the passes of the colour
#ifdef NO_MOTION_OUTPUT
// a pass without it (the vulkan renderer makes such a variant): the writes go nowhere
vec4 out_motion;
#else
layout(location = 1) out vec4 out_motion;
#endif
