// the script screens drawn as displays (screens.display)

// the colour of a lit script screen drawn as a display, whose image (linear, as sampled, by its light) is Image: the one the ACES
// curve of tonemap() turns into that image on the monitor, whatever light falls on the screen. the inverse of ACESFilm() of
// tonemapping.glsl, from its quadratic (a - c y) x^2 + (b - d y) x - e y = 0
vec3 screen_display_color(vec3 image)
{
    const float a = 2.51;
    const float b = 0.03;
    const float c = 2.43;
    const float d = 0.59;
    const float e = 0.14;
    vec3 y = clamp(image, vec3(0.0), vec3(1.0));
    vec3 qa = a - c * y;
    vec3 qb = b - d * y;
    return (sqrt(qb * qb + 4.0 * qa * e * y) - qb) / (2.0 * qa);
}

// the image of a lit script screen drawn as a display, sampled at Coord: four samples of the mipmap one level finer than the pixel
// needs, spread over the pixel on a rotated grid. the small text of the scripts keeps its edges where the one sample of the coarser
// mipmap blurs them, without the jagged edges of a single sharper sample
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
    if (display_surface)
        return screen_display_sample(image, coord);
    return texture(image, coord);
}
