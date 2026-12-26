#version 460 core
#define STAGE_FRAGMENT 1
// the window with a vr headset: the picture of the left eye as the smoothed view shows it (gfx::vr_window, rendering/common/vrview.h)
layout(location = 14) in vec2 f_coords;

#pragma texture(tex1, 0, sRGB)
layout(binding = 0) uniform sampler2D tex1;

// from the window to the picture
layout(location = 0) uniform mat3 view;

layout(location = 0) out vec4 out_color;

void main()
{
	vec3 place = view * vec3(f_coords, 1.0);
	out_color = texture(tex1, place.xy / place.z);
}
