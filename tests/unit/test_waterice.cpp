#include "stdafx.h"
#include "doctest.h"
#include "environment/liveweather.h"
#include "environment/waterice.h"
#include "environment/weather.h"

namespace {

using kind = water_ice::water_kind;

// Hours of the weather given, in steps of Step seconds
void run(water_ice &Water, snow_weather const &Weather, double const Hours, double const Step = 60.0, float const Daylight = 0.f) {
	auto const steps{static_cast<int>(Hours * 3600.0 / Step)};
	for (int step = 0; step < steps; ++step)
		Water.update(Step, Weather, Daylight);
}

// a calm air of a temperature, nothing falling
snow_weather air(float const Temperature) {
	snow_weather weather;
	weather.temperature = Temperature;
	weather.wet_bulb = Temperature;
	return weather;
}

// the water of every kind at zero degrees, open
water_ice chilled() {
	water_ice water;
	water.set(0.f, 0.f);
	return water;
}

// the normals of a place with a real winter: frosty from December to February, mild before and after
std::array<water_ice::day, 12> winter_normals() {
	return {{{-9.f, -3.f}, {-8.f, -1.f}, {-3.f, 5.f}, {2.f, 12.f}, {7.f, 18.f}, {11.f, 21.f},
	         {13.f, 23.f}, {12.f, 23.f}, {8.f, 18.f}, {4.f, 12.f}, {0.f, 5.f}, {-6.f, -1.f}}};
}

} // namespace

TEST_CASE("water ice: a night of -5 degrees lays some 1.3 cm on water already at zero") {
	auto water{chilled()};
	run(water, air(-5.f), 12.0);
	auto const thickness{water.state(kind::still).thickness};
	CAPTURE(thickness);
	CHECK(thickness > 0.012f);
	CHECK(thickness < 0.015f);
}

TEST_CASE("water ice: ten days of -10 degrees make some 26 cm of bare ice, less than Stefan's 35") {
	auto water{chilled()};
	run(water, air(-10.f), 240.0);
	auto const thickness{water.state(kind::still).thickness};
	CAPTURE(thickness);
	CHECK(thickness > 0.24f);
	CHECK(thickness < 0.28f);
}

TEST_CASE("water ice: snow on the ice keeps the frost off it") {
	auto bare{chilled()};
	run(bare, air(-10.f), 240.0);
	water_ice covered;
	covered.set(0.01f, 0.05f);
	run(covered, air(-10.f), 240.0);
	auto const thickness{covered.state(kind::still).thickness};
	CAPTURE(thickness);
	CHECK(thickness > 0.10f);
	CHECK(thickness < 0.14f);
	CHECK(thickness < 0.55f * bare.state(kind::still).thickness);
	// nothing fell and nothing blew: the snow lies as it was laid
	CHECK(covered.state(kind::still).snow == doctest::Approx(0.05f));
}

TEST_CASE("water ice: warm water cools to zero before it freezes, a pond sooner than a river") {
	water_ice water;
	CHECK(water.state(kind::still).temperature == doctest::Approx(4.f));
	run(water, air(-10.f), 12.0);
	// half a day isn't enough for either
	CHECK(water.state(kind::still).thickness == 0.f);
	CHECK(water.state(kind::still).temperature > 0.f);
	run(water, air(-10.f), 12.0);
	// after a day the pond has its first ice, the river is still open
	CHECK(water.state(kind::still).thickness > 0.f);
	CHECK(water.state(kind::still).temperature == 0.f);
	CHECK(water.state(kind::slow).thickness == 0.f);
	CHECK(water.state(kind::slow).temperature > 0.f);
	run(water, air(-10.f), 48.0);
	CHECK(water.state(kind::slow).thickness > 0.f);
}

TEST_CASE("water ice: the flow slows the ice down") {
	auto water{chilled()};
	run(water, air(-10.f), 240.0);
	CHECK(water.state(kind::slow).thickness < water.state(kind::still).thickness);
	CHECK(water.state(kind::fast).thickness < water.state(kind::slow).thickness);
	CHECK(water.state(kind::fast).thickness > 0.f);
}

TEST_CASE("water ice: the result doesn't depend on the length of the steps") {
	auto fine{chilled()};
	auto coarse{chilled()};
	run(fine, air(-8.f), 48.0, 10.0);
	run(coarse, air(-8.f), 48.0, 3600.0);
	CHECK(coarse.state(kind::still).thickness == doctest::Approx(fine.state(kind::still).thickness).epsilon(0.01));
	CHECK(coarse.state(kind::fast).thickness == doctest::Approx(fine.state(kind::fast).thickness).epsilon(0.01));
	// and a step longer than the longest worked out at once is split, not lost
	auto whole{chilled()};
	whole.update(48.0 * 3600.0, air(-8.f), 0.f);
	CHECK(whole.state(kind::still).thickness == doctest::Approx(fine.state(kind::still).thickness).epsilon(0.01));
}

TEST_CASE("water ice: the time of the ice goes faster with its scale") {
	auto real{chilled()};
	auto fast{chilled()};
	fast.set_time_scale(60.f);
	run(real, air(-5.f), 12.0);
	run(fast, air(-5.f), 0.2);
	CHECK(fast.state(kind::still).thickness == doctest::Approx(real.state(kind::still).thickness).epsilon(0.01));
	fast.reset();
	CHECK(fast.time_scale() == doctest::Approx(60.f));
	CHECK(fast.state(kind::still).thickness == 0.f);
}

TEST_CASE("water ice: thick ice outlasts days of a thaw, and goes sooner in the rain and on a river") {
	water_ice water;
	water.set(0.2f, 0.f);
	auto const river{water.state(kind::slow).thickness};
	run(water, air(5.f), 24.0);
	auto const afterday{water.state(kind::still).thickness};
	CAPTURE(afterday);
	CHECK(afterday > 0.15f);
	CHECK(afterday < 0.2f);
	// the river lost more of what it had
	CHECK(river - water.state(kind::slow).thickness > 0.2f - afterday);
	CHECK(water.state(kind::still).melt > 0.5f);
	// in the rain
	water_ice rained;
	rained.set(0.2f, 0.f);
	auto rain{air(5.f)};
	rain.rainfall = 1.f;
	run(rained, rain, 24.0);
	CHECK(rained.state(kind::still).thickness < afterday);
	// two weeks of it and the ice is gone, the water warms again
	run(water, air(5.f), 14.0 * 24.0);
	CHECK(water.state(kind::still).thickness == 0.f);
	CHECK(water.state(kind::still).melt == 0.f);
	CHECK(water.state(kind::still).temperature > 1.f);
}

TEST_CASE("water ice: no ice above zero, whatever the month") {
	auto water{chilled()};
	run(water, air(1.f), 240.0);
	CHECK(water.state(kind::still).thickness == 0.f);
	CHECK(water.state(kind::slow).thickness == 0.f);
	CHECK(water.state(kind::still).slush < 0.01f);
}

TEST_CASE("water ice: the snow melts in warm water, makes slush in water at zero and lies on ice of a centimetre") {
	auto snowing{air(-3.f)};
	snowing.snowfall = 1.f;
	// warm water: nothing of it stays
	water_ice warm;
	run(warm, snowing, 1.0);
	CHECK(warm.state(kind::still).slush < 0.01f);
	CHECK(warm.state(kind::still).snow == 0.f);
	// water at zero: slush, no snow lying yet
	auto cold{chilled()};
	run(cold, snowing, 0.5);
	CHECK(cold.state(kind::still).slush > 0.3f);
	CHECK(cold.state(kind::still).snow == 0.f);
	// ice which bears it: the snow lies, and the slush is gone into the cover
	water_ice frozen;
	frozen.set(0.05f, 0.f);
	run(frozen, snowing, 1.0);
	CAPTURE(frozen.state(kind::still).snow);
	CHECK(frozen.state(kind::still).snow > 0.04f);
	CHECK(frozen.state(kind::still).snow < 0.08f);
	CHECK(frozen.state(kind::still).slush < 0.05f);
}

TEST_CASE("water ice: a strong wind sweeps the snow off the ice, a light one leaves it") {
	water_ice calm;
	calm.set(0.1f, 0.1f);
	auto light{air(-5.f)};
	light.wind = {2.f, 0.f};
	run(calm, light, 12.0);
	CHECK(calm.state(kind::still).snow == doctest::Approx(0.1f));
	water_ice windy;
	windy.set(0.1f, 0.1f);
	auto gale{air(-5.f)};
	gale.wind = {12.f, 0.f};
	run(windy, gale, 12.0);
	CHECK(windy.state(kind::still).snow < 0.01f);
}

TEST_CASE("water ice: a frost makes frazil in flowing water, none in a pond") {
	auto water{chilled()};
	run(water, air(-8.f), 0.2);
	CHECK(water.state(kind::fast).slush > 0.05f);
	CHECK(water.state(kind::still).slush == 0.f);
}

TEST_CASE("water ice: the ice set by hand is thinner on flowing water and bears the snow given") {
	water_ice water;
	water.set(0.2f, 0.06f);
	CHECK(water.state(kind::still).thickness == doctest::Approx(0.2f));
	CHECK(water.state(kind::slow).thickness == doctest::Approx(0.2f * std::sqrt(0.6f)));
	CHECK(water.state(kind::fast).thickness == doctest::Approx(0.2f * std::sqrt(0.3f)));
	CHECK(water.state(kind::still).snow == doctest::Approx(0.06f));
	CHECK(water.state(kind::still).temperature == 0.f);
	// too thin to bear snow
	water.set(0.005f, 0.06f);
	CHECK(water.state(kind::still).snow == 0.f);
}

TEST_CASE("water ice: the days of the season run from the first of October, none in the summer") {
	auto const months{winter_normals()};
	// the first of October alone
	CHECK(water_ice::season_days(months, 274).size() == 1);
	// the end of the year, and the middle of January over the turn of it
	CHECK(water_ice::season_days(months, 365).size() == 92);
	auto const january{water_ice::season_days(months, 15)};
	REQUIRE(january.size() == 107);
	// the middle of a month has the normals of the month
	CHECK(january.back().lowest == doctest::Approx(-9.f));
	CHECK(january.back().highest == doctest::Approx(-3.f));
	// the first of October lies between the middles of September and October
	CHECK(january.front().lowest < 8.f);
	CHECK(january.front().lowest > 4.f);
	// and the turn of the year between those of December and January
	auto const newyear{water_ice::season_days(months, 1)};
	CHECK(newyear.back().lowest < -6.f);
	CHECK(newyear.back().lowest > -9.f);
	// the summer
	CHECK(water_ice::season_days(months, 152).empty());
	CHECK(water_ice::season_days(months, 200).empty());
	CHECK(water_ice::season_days(months, 273).empty());
	CHECK(water_ice::season_days(months, 151).size() == 243);
}

TEST_CASE("water ice: a start in the middle of the winter has the ice of the weeks before") {
	auto const months{winter_normals()};
	water_ice water;
	water.settle(water_ice::season_days(months, 31), 0.f);
	auto const january{water.state(kind::still).thickness};
	CAPTURE(january);
	CHECK(january > 0.15f);
	CHECK(january < 0.6f);
	CHECK(water.state(kind::slow).thickness < january);
	CHECK(water.state(kind::slow).thickness > 0.f);
	CHECK(water.state(kind::still).temperature == 0.f);
	// the snow lying kept it thinner, and lies on it
	water_ice snowy;
	snowy.settle(water_ice::season_days(months, 31), 0.2f);
	CHECK(snowy.state(kind::still).thickness < january);
	CHECK(snowy.state(kind::still).snow == doctest::Approx(0.16f));
	// in the middle of October there's none yet, in the middle of April none any more
	water.settle(water_ice::season_days(months, 288), 0.f);
	CHECK(water.state(kind::still).thickness == 0.f);
	water.settle(water_ice::season_days(months, 105), 0.f);
	CHECK(water.state(kind::still).thickness == 0.f);
	// and no days at all is open water
	water.settle({}, 0.3f);
	CHECK(water.state(kind::still).thickness == 0.f);
	CHECK(water.state(kind::still).snow == 0.f);
}

TEST_CASE("water ice: the days just before the start are turned towards the weather of the start") {
	auto days{water_ice::season_days(winter_normals(), 15)};
	auto const before{days};
	water_ice::recent_days(days, {-20.f, -12.f});
	REQUIRE(days.size() == before.size());
	// the last day is as today, the ones before it nearer to their normals, the sixth from the end untouched
	CHECK(days.back().lowest == doctest::Approx(-20.f));
	CHECK(days.back().highest == doctest::Approx(-12.f));
	auto const last{days.size() - 1};
	CHECK(days[last - 2].lowest < before[last - 2].lowest);
	CHECK(days[last - 2].lowest > -20.f);
	CHECK(days[last - 5].lowest == doctest::Approx(before[last - 5].lowest));
	// a frost at the start means more ice than the normals alone give, a thaw less
	water_ice normal;
	normal.settle(before, 0.f);
	water_ice frosty;
	frosty.settle(days, 0.f);
	CHECK(frosty.state(kind::still).thickness > normal.state(kind::still).thickness);
	auto mild{before};
	water_ice::recent_days(mild, {4.f, 9.f});
	water_ice thawed;
	thawed.settle(mild, 0.f);
	CHECK(thawed.state(kind::still).thickness < normal.state(kind::still).thickness);
	// fewer days than asked for, and none: nothing breaks
	std::vector<water_ice::day> few{{1.f, 2.f}, {1.f, 2.f}};
	water_ice::recent_days(few, {-4.f, -2.f});
	CHECK(few.back().lowest == doctest::Approx(-4.f));
	CHECK(few.front().lowest == doctest::Approx(-1.5f));
	std::vector<water_ice::day> none;
	water_ice::recent_days(none, {-4.f, -2.f});
	CHECK(none.empty());
}

TEST_CASE("water ice: the live weather asks for the days before and reads them") {
	auto const url{live_weather::url({52.25, 21.0})};
	CHECK(url.find("&daily=temperature_2m_max,temperature_2m_min") != std::string::npos);
	CHECK(url.find("&past_days=92") != std::string::npos);
	CHECK(url.find("&timezone=auto") != std::string::npos);
	// the reports after the first one don't ask for the days again
	auto const later{live_weather::url({52.25, 21.0}, false)};
	CHECK(later.find("latitude=52.2500&longitude=21.0000") != std::string::npos);
	CHECK(later.find("daily") == std::string::npos);
	CHECK(later.find("past_days") == std::string::npos);
	CHECK(later.ends_with("&wind_speed_unit=ms"));
	// the current conditions with the days: a day missing a number is left out
	auto const report{live_weather::read(
	    R"({"current":{"temperature_2m":-6.0,"dew_point_2m":-8.0,"snow_depth":0.1},)"
	    R"("daily":{"time":["2026-01-10","2026-01-11","2026-01-12","2026-01-13"],)"
	    R"("temperature_2m_max":[-2.5,-4.0,null,-3.0],"temperature_2m_min":[-9.0,-12.5,-11.0,-8.0]}})",
	    {52.25, 21.0})};
	CHECK(report.error.empty());
	REQUIRE(report.past_days.size() == 3);
	CHECK(report.past_days[0].lowest == doctest::Approx(-9.f));
	CHECK(report.past_days[0].highest == doctest::Approx(-2.5f));
	CHECK(report.past_days[1].lowest == doctest::Approx(-12.5f));
	CHECK(report.past_days[2].highest == doctest::Approx(-3.f));
	// an answer without the days reads as before, with none
	auto const plain{live_weather::read(R"({"current":{"temperature_2m":3.0}})", {52.25, 21.0})};
	CHECK(plain.error.empty());
	CHECK(plain.past_days.empty());
	// and days which aren't lists are none, not an error
	auto const odd{live_weather::read(R"({"current":{"temperature_2m":3.0},"daily":{"temperature_2m_max":4,"temperature_2m_min":[1]}})", {52.25, 21.0})};
	CHECK(odd.error.empty());
	CHECK(odd.past_days.empty());
}

TEST_CASE("water ice: an ice entry without the snow has none, whatever the entry before it had") {
	world_weather weather;
	REQUIRE(weather.apply_text("ice 0.3 0.2", 0.f));
	CHECK(weather.water().state(kind::still).snow == doctest::Approx(0.2f));
	REQUIRE(weather.apply_text("ice 0.1", 0.f));
	CHECK(weather.water().state(kind::still).thickness == doctest::Approx(0.1f));
	CHECK(weather.water().state(kind::still).snow == 0.f);
}
