// the glow around an element of the cab the player is to find (rendering/common/highlight.h): it shines outwards from the outline of
// the element, which itself stays as it is. the same in ogl46/ and vk14/
// param[0].xy: a texel of the mask, param[0].z: how far the glow reaches, in texels of the mask, param[0].w: its strength
// param[1]: the part of the image it may reach, the lower left corner and the upper right one

const int HIGHLIGHT_STEPS = 48;

bool highlight_outside(vec2 uv)
{
	return any(lessThan(uv, param[1].xy)) || any(greaterThan(uv, param[1].zw));
}

int highlight_steps()
{
	return clamp(int(ceil(param[0].z)), 1, HIGHLIGHT_STEPS);
}

// how far along the row the element is, in reaches of the glow; 1: too far. looked for between the texels: what is a single texel wide
// is left out, as the edge of a part which lies level with the plate it sticks out of
float highlight_spread(sampler2D mask, vec2 uv)
{
	int steps = highlight_steps();
	float stride = param[0].z * param[0].x / float(steps);
	uv += 0.5 * param[0].xy;
	for (int i = 0; i <= steps; ++i)
	{
		vec2 offset = vec2(float(i) * stride, 0.0);
		if (max(texture(mask, uv + offset).r, texture(mask, uv - offset).r) > 0.6)
			return float(i) / float(steps);
	}
	return 1.0;
}

// how much of the place is covered by the element. the average evens out the outline and closes the gaps of a texel within it
float highlight_cover(sampler2D mask, vec2 uv)
{
	float cover = 0.0;
	for (int y = -1; y <= 1; ++y)
	{
		for (int x = -1; x <= 1; ++x)
			cover += texture(mask, uv + vec2(x, y) * param[0].xy).r;
	}
	return smoothstep(0.35, 0.65, cover / 9.0);
}

// the opacity of the glow, from the distance to the nearest place of the element: the rows of highlight_spread() put together
float highlight_glow(sampler2D mask, sampler2D spread, vec2 uv)
{
	int steps = highlight_steps();
	float stride = param[0].z * param[0].y / float(steps);
	float nearest = 1.0;
	for (int i = -steps; i <= steps; ++i)
	{
		float along = float(i) / float(steps);
		float across = texture(spread, uv + vec2(0.0, float(i) * stride)).r;
		if (across < 1.0)
			nearest = min(nearest, along * along + across * across);
	}
	return 0.92 * pow(1.0 - sqrt(nearest), 1.7) * (1.0 - highlight_cover(mask, uv)) * param[0].w;
}
