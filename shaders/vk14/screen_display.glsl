// the script screens drawn as displays, see screen_display_color()
#include "tonemapping.glsl"

// the exposure worked out by exposure_average.comp, gl::exposure_data
layout(std430, set = PASS_SET, binding = EXPOSURE_SSBO) readonly buffer screen_exposure_ssbo
{
    uint screen_histogram[EXPOSURE_HISTOGRAM_BINS];
    float screen_adapted_luminance;
    float screen_exposure;
    float screen_average_luminance;
    uint screen_exposure_valid;
};

// the colour of a lit script screen drawn as a display (screens.display), whose image (linear, as sampled, by its light) is Image:
// the one the tonemapping turns into that image on the monitor, whatever light falls on the screen and whatever exposure the
// picture has. InverseAgX() of tonemapping.glsl, then the white balance, the exposure and the share of the bloom of the tonemapping
// divided out (gl::scene_ubs::screen_display, screen_white_balance). the bloom the image gets from its surroundings stays
vec3 screen_display_color(vec3 image)
{
    vec3 hdr = InverseAgX(clamp(image, vec3(0.0), vec3(1.0)));
    if (screen_white_balance.x > 0.0)
        hdr = white_balance(hdr, 1.0 / screen_white_balance.xyz);
    float exposurescale = screen_display.y;
    if ((screen_display.z > 0.5) && (screen_exposure > 0.0))
        exposurescale *= screen_exposure;
    // at most ten times: with a bloom of the whole image (gfx.postfx.bloom.intensity 1) nothing of its own is left to make up for
    return hdr / (max(exposurescale, 1e-6) * max(1.0 - screen_display.w, 0.1));
}
