#include "stdafx.h"

#include "doctest.h"

#include "rendering/common/glarefade.h"

#include <cmath>
#include <limits>

// the glare of a light point following how much of its point is seen (gfx.lights.glare.fade)

TEST_CASE("glare fade: a point seen brings the glare up in the rise time, one hidden takes it down in the fall time")
{
	// 60 frames a second
	auto const frame{1.f / 60.f};
	auto shown{0.f};
	auto frames{0};
	while (shown < 1.f)
	{
		shown = gfx::glare_fade(shown, 1.f, frame);
		++frames;
	}
	CHECK(shown == 1.f);
	CHECK(frames >= 7); // 0.12 s is 7.2 frames
	CHECK(frames <= 8);
	frames = 0;
	while (shown > 0.f)
	{
		shown = gfx::glare_fade(shown, 0.f, frame);
		++frames;
	}
	CHECK(shown == 0.f);
	CHECK(frames >= 36); // 0.6 s
	CHECK(frames <= 37);
}

TEST_CASE("glare fade: a flake of snow hiding the point for two frames takes little of the glare, and it is back at once")
{
	auto const frame{1.f / 60.f};
	auto shown{1.f};
	shown = gfx::glare_fade(shown, 0.f, frame);
	shown = gfx::glare_fade(shown, 0.f, frame);
	// drawn by the query alone the glare would be gone for both frames
	CHECK(shown > 0.9f);
	shown = gfx::glare_fade(shown, 1.f, frame);
	CHECK(shown == 1.f);
}

TEST_CASE("glare fade: the glare stops at the part of the point seen, from either side")
{
	// a point half behind a mast: the glare goes to half, never past it
	CHECK(gfx::glare_fade(0.f, 0.5f, 10.f) == 0.5f);
	CHECK(gfx::glare_fade(1.f, 0.5f, 10.f) == 0.5f);
	CHECK(gfx::glare_fade(0.5f, 0.5f, 0.016f) == 0.5f);
	// a long frame doesn't take it out of 0..1
	CHECK(gfx::glare_fade(0.2f, 1.f, 100.f) == 1.f);
	CHECK(gfx::glare_fade(0.2f, 0.f, 100.f) == 0.f);
	// nor do numbers out of range coming in
	CHECK(gfx::glare_fade(3.f, 2.f, 0.016f) == 1.f);
	CHECK(gfx::glare_fade(-1.f, -2.f, 0.016f) == 0.f);
}

TEST_CASE("glare fade: time that isn't a positive number moves nothing")
{
	CHECK(gfx::glare_fade(0.3f, 1.f, 0.f) == 0.3f);
	CHECK(gfx::glare_fade(0.3f, 1.f, -1.f) == 0.3f);
	CHECK(gfx::glare_fade(0.3f, 0.f, std::numeric_limits<float>::quiet_NaN()) == 0.3f);
}
