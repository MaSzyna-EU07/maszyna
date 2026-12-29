#include "stdafx.h"
#include "doctest.h"

// the puddles on the bare fields (environment/fieldpuddles.h, gfx.puddles)

#include "environment/fieldpuddles.h"

namespace {

snow_weather rain(float const Intensity, float const Temperature = 10.f) {
	snow_weather weather;
	weather.rainfall = Intensity;
	weather.temperature = Temperature;
	return weather;
}

} // namespace

TEST_CASE("field puddles: a downpour leaves them, a moderate rain doesn't") {
	CHECK(field_puddles::Standing(rain(0.f)) == 0.f);
	CHECK(field_puddles::Standing(rain(0.5f)) == 0.f);
	CHECK(field_puddles::Standing(rain(0.7f)) == doctest::Approx(0.5f));
	CHECK(field_puddles::Standing(rain(1.f)) == 1.f);
}

TEST_CASE("field puddles: they come up in a downpour and soak in after it") {
	field_puddles puddles;
	puddles.Update(600.0, rain(1.f));
	CHECK(puddles.Level() == doctest::Approx(0.632f).epsilon(0.01));
	puddles.Update(6000.0, rain(1.f));
	auto const full{puddles.Level()};
	CHECK(full > 0.99f);
	// no step, no change
	puddles.Update(0.0, rain(0.f));
	CHECK(puddles.Level() == full);
	// slower in the light rain after it than in the dry
	auto drizzle{puddles};
	drizzle.Update(3600.0, rain(0.3f));
	puddles.Update(3600.0, rain(0.f));
	CHECK(puddles.Level() < 0.4f);
	CHECK(drizzle.Level() > puddles.Level());
	// frozen where they are
	auto const left{puddles.Level()};
	puddles.Update(36000.0, rain(0.f, -5.f));
	CHECK(puddles.Level() == left);
	puddles.Reset();
	CHECK(puddles.Level() == 0.f);
}

TEST_CASE("field puddles: a step of any length comes to the same") {
	field_puddles one;
	field_puddles many;
	one.Update(1200.0, rain(0.8f));
	for (int step = 0; step < 1200; ++step)
		many.Update(1.0, rain(0.8f));
	CHECK(one.Level() == doctest::Approx(many.Level()).epsilon(0.001));
}

TEST_CASE("field puddles: a scenery starting in a downpour has them") {
	field_puddles puddles;
	puddles.Settle(rain(1.f));
	CHECK(puddles.Level() == 1.f);
	puddles.Settle(rain(0.4f));
	CHECK(puddles.Level() == 0.f);
}

TEST_CASE("field puddles: the bare fields by their texture") {
	for (auto const *name : {"uprawy/zaorane", "uprawy/zbronowane", "textures/farm02", "farm03", "farm08.dds", "field_plowed_01", "field_plowed_01:tr", "textures\\farm03.dds"}) {
		CAPTURE(name);
		CHECK(BareField(name));
	}
	for (auto const *name : {"", "farm00", "farm05", "farm022", "field", "uprawy/ozimina", "uprawy/sciernisko", "zaorane/grass", "zima/pole"}) {
		CAPTURE(name);
		CHECK_FALSE(BareField(name));
	}
}
