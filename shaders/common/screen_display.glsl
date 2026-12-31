// the script screens drawn as displays, see screen_display_color()
#include "bindings.glsl"
#include "tonemapping.glsl"

// the exposure worked out by exposure_average.comp, gl::exposure_data
layout(std430, PASS_BINDING(EXPOSURE_SSBO)) readonly buffer screen_exposure_ssbo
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

// the image of a lit script screen drawn as a display (screens.display), sampled at Coord: four samples of the mipmap one level
// finer than the pixel needs, spread over the pixel on a rotated grid. the small text of the scripts keeps its edges where the one
// sample of the coarser mipmap blurs them, without the jagged edges of a single sharper sample
vec4 screen_display_sample(sampler2D image, vec2 coord)
{
    vec2 dx = dFdx(coord);
    vec2 dy = dFdy(coord);
    vec2 halfdx = 0.5 * dx;
    vec2 halfdy = 0.5 * dy;
    vec4 sum = textureGrad(image, coord + 0.125 * dx + 0.375 * dy, halfdx, halfdy);
    sum += textureGrad(image, coord + 0.375 * dx - 0.125 * dy, halfdx, halfdy);
    sum += textureGrad(image, coord - 0.125 * dx - 0.375 * dy, halfdx, halfdy);
    sum += textureGrad(image, coord - 0.375 * dx + 0.125 * dy, halfdx, halfdy);
    return 0.25 * sum;
}

// the diffuse texture of a lit surface at Coord: the filter of screen_display_sample() where the surface is a display, the
// texture as it is everywhere else. every lit material samples its diffuse texture through it, so a script screen looks the same
// whatever its material
vec4 surface_texture(sampler2D image, vec2 coord)
{
    bed_fade(UserData.x, coord);
    if (display_surface)
        return screen_display_sample(image, coord);
    return texture(image, coord);
}
