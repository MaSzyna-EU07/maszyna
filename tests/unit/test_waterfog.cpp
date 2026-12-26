#include "stdafx.h"
#include "doctest.h"

#include <array>
#include <cmath>

#include "environment/psychrometry.h"
#include "environment/waterfog.h"
#include "environment/weather.h"
#include "utilities/parser.h"

namespace {

using kind = water_ice::water_kind;

// air of a temperature and a relative humidity (0..1), in a light wind under a clear sky
water_fog::air air(float const Temperature, float const Humidity, float const Wind = 1.5f) {
	water_fog::air result;
	result.temperature = Temperature;
	result.dew_point = psychrometry::dew_point(Temperature, Humidity);
	result.wind = Wind;
	return result;
}

// open water of every kind at a temperature above zero
water_ice water_at(float const Temperature) {
	water_ice water;
	std::array const days{water_ice::day{Temperature, Temperature}};
	water.settle(days, 0.f);
	return water;
}

// Hours of the air given over the water, in steps of a minute
void run(water_fog &Fog, water_fog::air const &Air, water_ice const &Water, double const Hours) {
	auto const steps{static_cast<int>(Hours * 60.0)};
	for (int step = 0; step < steps; ++step)
		Fog.update(60.0, Air, Water);
}

} // namespace

TEST_CASE("water fog: no steam fog over water no warmer than the air") {
	CHECK(water_fog::steam_excess(10.f, 10.f, 10.f) == 0.f);
	CHECK(water_fog::steam_excess(10.f, 10.f, 4.f) == 0.f);
	CHECK(water_fog::steam_target(air(10.f, 1.f), 8.f) == 0.f);
}

TEST_CASE("water fog: saturated air steams over any warmer water") {
	CHECK(water_fog::steam_excess(2.f, 2.f, 3.f) > 0.f);
	CHECK(water_fog::steam_excess(-15.f, -15.f, 0.5f) > water_fog::steam_excess(2.f, 2.f, 3.f));
}

TEST_CASE("water fog: the drier the air, the warmer the water has to be than it") {
	// air of 2 degrees; the water this much warmer steams, and this much doesn't yet
	struct row { float humidity; float steams; float clear; };
	std::array const rows{row{0.95f, 5.5f, 3.5f}, row{0.90f, 7.f, 5.f}, row{0.80f, 9.5f, 7.5f}, row{0.70f, 11.f, 9.f}};
	for (auto const &entry : rows) {
		CAPTURE(entry.humidity);
		auto const dewpoint{psychrometry::dew_point(2.f, entry.humidity)};
		CHECK(water_fog::steam_excess(2.f, dewpoint, 2.f + entry.steams) > 0.f);
		CHECK(water_fog::steam_excess(2.f, dewpoint, 2.f + entry.clear) == 0.f);
	}
}

TEST_CASE("water fog: the excess matches the tangent of the saturation curve at the water") {
	// the line of the mixes runs over the curve just where it is less steep at the water than the curve. air of 0 degrees
	for (int degrees = 1; degrees < 20; ++degrees) {
		for (int percent = 50; percent < 100; percent += 10) {
			auto const water{static_cast<float>(degrees)};
			auto const dewpoint{psychrometry::dew_point(0.f, static_cast<float>(percent) / 100.f)};
			auto const slope{(psychrometry::saturation_pressure(water + 0.01f) - psychrometry::saturation_pressure(water - 0.01f)) / 0.02f};
			auto const chord{(psychrometry::saturation_pressure(water) - psychrometry::saturation_pressure(dewpoint)) / water};
			// right at the limit the sampled mixes may miss a sliver of the excess: those cases are left out
			if (std::abs(chord - slope) < 0.03f * slope)
				continue;
			CAPTURE(degrees);
			CAPTURE(percent);
			CHECK((water_fog::steam_excess(0.f, dewpoint, water) > 0.f) == (chord < slope));
		}
	}
}

TEST_CASE("water fog: an autumn dawn over a river still warm steams, the afternoon doesn't") {
	auto const water{water_at(13.f)};
	water_fog fog;
	// the air cooled to 6 degrees and its dew point
	run(fog, air(6.f, 1.f), water, 1.0);
	CHECK(fog.steam(kind::slow).strength > 0.5f);
	CHECK(fog.steam(kind::slow).thickness > 1.5f);
	CHECK(fog.steam(kind::slow).visibility < 2000.f);
	// the day warms it to 17 degrees
	run(fog, air(17.f, 0.5f), water, 1.0);
	CHECK(fog.steam(kind::slow).strength < 0.01f);
}

TEST_CASE("water fog: a strong wind leaves less of the steam fog, the ice none") {
	auto const calm{water_fog::steam_target(air(-8.f, 0.9f, 1.f), 2.f)};
	auto const windy{water_fog::steam_target(air(-8.f, 0.9f, 12.f), 2.f)};
	CHECK(calm > 0.f);
	CHECK(windy > 0.f);
	CHECK(windy < 0.5f * calm);

	water_ice frozen;
	frozen.set(0.1f, 0.f);
	water_fog fog;
	run(fog, air(-8.f, 0.9f), frozen, 2.0);
	CHECK(fog.steam(kind::still).strength == 0.f);
	CHECK(fog.steam(kind::still).visibility == 0.f);
}

TEST_CASE("water fog: the fog of the valley comes as a clear calm night cools the air past its dew point") {
	water_fog::air night;
	night.temperature = 5.f;
	night.dew_point = 7.f;
	night.wind = 1.5f;
	CHECK(water_fog::radiation_target(night) > 0.95f);
	// the afternoon, well over the dew point
	auto day{night};
	day.temperature = 16.f;
	CHECK(water_fog::radiation_target(day) == 0.f);
	// short of the dew point by half a degree: a mist
	auto mist{night};
	mist.temperature = 7.5f;
	CHECK(water_fog::radiation_target(mist) > 0.f);
	CHECK(water_fog::radiation_target(mist) < 0.3f);
}

TEST_CASE("water fog: the wind, the clouds and the rain keep the fog of the valley away") {
	water_fog::air night;
	night.temperature = 5.f;
	night.dew_point = 7.f;
	night.wind = 1.5f;
	auto windy{night};
	windy.wind = 6.f;
	CHECK(water_fog::radiation_target(windy) == 0.f);
	auto clouded{night};
	clouded.cloudiness = 0.9f;
	CHECK(water_fog::radiation_target(clouded) == 0.f);
	auto raining{night};
	raining.precipitation = 1.f;
	CHECK(water_fog::radiation_target(raining) == 0.f);
	// a dead calm leaves a shallower fog than a light wind
	auto still{night};
	still.wind = 0.f;
	CHECK(water_fog::radiation_target(still) > 0.f);
	CHECK(water_fog::radiation_target(still) < water_fog::radiation_target(night));
}

TEST_CASE("water fog: the fog of the valley takes its time to come and to go") {
	auto const water{water_at(10.f)};
	water_fog::air night;
	night.temperature = 5.f;
	night.dew_point = 7.f;
	night.wind = 1.5f;
	water_fog fog;
	run(fog, night, water, 0.25);
	auto const early{fog.radiation().strength};
	CHECK(early > 0.f);
	CHECK(early < 0.5f);
	run(fog, night, water, 4.0);
	CHECK(fog.radiation().strength > 0.95f);
	CHECK(fog.radiation().thickness > 30.f);
	CHECK(fog.radiation().visibility < 150.f);
	auto day{night};
	day.temperature = 16.f;
	run(fog, day, water, 0.25);
	CHECK(fog.radiation().strength > 0.3f);
	run(fog, day, water, 4.0);
	CHECK(fog.radiation().strength < 0.01f);
}

TEST_CASE("water fog: settled at once for the start, and gone with a reset") {
	auto const water{water_at(13.f)};
	water_fog fog;
	fog.settle(air(6.f, 1.f), water);
	CHECK(fog.steam(kind::slow).strength == doctest::Approx(water_fog::steam_target(air(6.f, 1.f), 13.f)));
	fog.set_time_scale(5.f);
	fog.reset();
	CHECK(fog.steam(kind::slow).strength == 0.f);
	CHECK(fog.radiation().strength == 0.f);
	CHECK(fog.time_scale() == 5.f);
}

TEST_CASE("water ice: the last days of the normals give the water of the warm months its temperature") {
	std::array<water_ice::day, 12> months;
	months.fill(water_ice::day{10.f, 20.f});
	// the middle of July: outside the season of the ice
	CHECK(water_ice::season_days(months, 196).empty());
	auto const days{water_ice::last_days(months, 196)};
	REQUIRE(days.size() == 20);
	water_ice water;
	water.settle(days, 0.f);
	CHECK(water.state(kind::slow).temperature == doctest::Approx(15.f).epsilon(0.05));
	CHECK(water.state(kind::slow).thickness == 0.f);
}

TEST_CASE("water fog: the fog of the start is the one of the wind the weather describes") {
	auto const steam_of = [](std::string const &Section) {
		world_weather weather;
		cParser input{Section, cParser::buffer_TEXT};
		weather.deserialize(input);
		weather.init();
		return weather.water_fog_state().steam(kind::fast).strength;
	};
	auto const calm{steam_of("temperature -15 humidity 95 ice 0 wind 270 0 endweather")};
	auto const windy{steam_of("temperature -15 humidity 95 ice 0 wind 270 12 endweather")};
	REQUIRE(calm > 0.f);
	CHECK(windy < calm);
}
