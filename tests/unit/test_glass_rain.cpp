#include "stdafx.h"
#include "doctest.h"

#include "rendering/common/glassweather.h"

// the rain the glasses of the vehicle meet (gfx::GlassRain)

TEST_CASE("glass rain: the glass fills with the rain, faster at speed, up to full") {
	gfx::GlassRain standing;
	gfx::GlassRain driving;
	for (int second = 0; second < 10; ++second) {
		standing.Fall(1.0, 1.f, 0.0, true);
		driving.Fall(1.0, 1.f, -100.0 / 3.6, true);
	}
	CHECK(standing.Met() == doctest::Approx(10.0));
	CHECK(standing.Wet() == doctest::Approx(1.0 - std::exp(-3.0)));
	CHECK(driving.Met() == doctest::Approx(25.0));
	CHECK(driving.Wet() > standing.Wet());
	CHECK(driving.Wet() < 1.0);
}

TEST_CASE("glass rain: a frame of no time changes nothing, the end of the rain and the snow clear the glass at once") {
	gfx::GlassRain rain;
	rain.Fall(5.0, 0.5f, 0.0, true);
	auto const met{rain.Met()};
	auto const wet{rain.Wet()};
	rain.Fall(0.0, 0.5f, 0.0, true);
	CHECK(rain.Met() == met);
	CHECK(rain.Wet() == wet);
	rain.Fall(1.0, 0.5f, 0.0, false);
	CHECK(rain.Wet() == 0.0);
	CHECK(rain.Met() > met);
	rain.Fall(5.0, 0.5f, 0.0, true);
	rain.Fall(1.0, 0.f, 0.0, true);
	CHECK(rain.Wet() == 0.0);
}
