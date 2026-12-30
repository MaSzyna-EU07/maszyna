#include "stdafx.h"
#include "doctest.h"

#include "simulation/simulationsnapshotweather.h"
#include "utilities/Globals.h"

#include <limits>
#include <string>

// the weather changed since the start in a simulation snapshot (simulation/simulationsnapshotweather.cpp), through the text of the file

namespace {

namespace snapshot = simulation::snapshot;

template <typename Function_> snapshot::record through_text(Function_ const Fill)
{
	snapshot::document document;
	document.add("snapshot", "1");
	Fill(document.add("weatherstate", "sky"));
	auto const read{snapshot::parse(snapshot::to_text(document))};
	REQUIRE(read.problems.empty());
	REQUIRE(read.records.size() == 2);
	return read.records[1];
}

// the settings the weather writes, put back at the end of a test
struct globals_kept {
	float overcast{Global.Overcast};
	float fog{Global.fFogEnd};
	float temperature{Global.AirTemperature};

	globals_kept() = default;
	globals_kept(globals_kept const &) = delete;
	globals_kept &operator=(globals_kept const &) = delete;
	~globals_kept()
	{
		Global.Overcast = overcast;
		Global.fFogEnd = fog;
		Global.AirTemperature = temperature;
	}
};

weather_conditions clearing()
{
	weather_conditions weather;
	weather.clouds = {{cloud_type::cumulus, 0.25f, 900.f, 1700.f, 1.f}};
	weather.visibility = 20000.f;
	weather.dew_point = 3.1f;
	weather.location = glm::vec2{50.25f, 19.02f};
	return weather;
}

weather_conditions snowfall()
{
	weather_conditions weather;
	weather.clouds = {{cloud_type::nimbostratus, 1.f, 300.f, 2500.f, 1.2f}, {cloud_type::altostratus, 0.7f, 3000.f, 4000.f, 1.f}};
	weather.visibility = 1200.f;
	weather.groundfog_thickness = 30.f;
	weather.precipitation = precipitation_type::snow;
	weather.precipitation_intensity = 0.6f;
	weather.wind_described = true;
	weather.wind_direction = 350.f;
	weather.wind_speed = 7.3f;
	weather.wind_gust = 12.f;
	weather.seed = 4000000000u;
	weather.temperature_min = -9.f;
	weather.temperature_max = -2.5f;
	weather.dew_point = -4.f;
	return weather;
}

void steps(world_weather &Weather, int const Count)
{
	for (auto step{0}; step < Count; ++step)
		Weather.update(0.5, {0.0, 20.0, 0.0});
}

} // namespace

TEST_CASE("snapshot: a change of the weather under way goes on from where it was")
{
	globals_kept const kept;
	Global.AirTemperature = 4.f;
	world_weather first;
	first.apply(clearing(), 0.f, true);
	steps(first, 3);
	first.apply(snowfall(), 120.f, true);
	steps(first, 100);
	auto const saved{first.state()};
	REQUIRE(saved.sky.transition > 0.0);
	auto const overcast{Global.Overcast};
	auto const fog{Global.fFogEnd};
	auto const temperature{Global.AirTemperature};

	auto const entry{through_text([&saved](snapshot::record &Entry) { snapshot::set_sky(Entry, saved.sky); })};
	auto const snow{through_text([&saved](snapshot::record &Entry) { snapshot::set_snow(Entry, saved.snow); })};
	auto const rails{through_text([&saved](snapshot::record &Entry) { snapshot::set_rails(Entry, saved.rails); })};
	auto const ice{through_text([&saved](snapshot::record &Entry) { snapshot::set_ice(Entry, saved.ice); })};
	steps(first, 200);
	auto const goeson{first.state()};
	auto const goesonovercast{Global.Overcast};

	Global.Overcast = overcast;
	Global.fFogEnd = fog;
	Global.AirTemperature = temperature;
	world_weather second;
	second.restore(snapshot::read_sky(entry));
	second.snow().state(snapshot::read_snow(snow));
	auto const railhead{snapshot::read_rails(rails)};
	REQUIRE(railhead.has_value());
	second.rails().state() = *railhead;
	auto const water{snapshot::read_ice(ice)};
	REQUIRE(water.has_value());
	second.restore(*water);
	CHECK(second.described());
	CHECK(second.state().sky.from == saved.sky.from);
	CHECK(second.state().sky.target == saved.sky.target);
	CHECK(second.state().snow == saved.snow);
	CHECK(second.state().rails == saved.rails);
	CHECK(second.state().ice == saved.ice);
	CHECK(snapshot::take_refusals().empty());

	steps(second, 200);
	CHECK(second.conditions() == first.conditions());
	CHECK(second.state().sky.transition == 0.0);
	CHECK(second.cloud_offset() == first.cloud_offset());
	CHECK(second.state().snow == goeson.snow);
	CHECK(second.state().rails == goeson.rails);
	CHECK(second.state().ice == goeson.ice);
	CHECK(Global.Overcast == goesonovercast);
}

TEST_CASE("snapshot: the weather which stands as it began isn't in it")
{
	world_weather::kept const start;
	auto const none = [](snapshot::weather_changes const &Changes) { return false == (Changes.sky || Changes.snow || Changes.rails || Changes.ice); };
	CHECK(none(snapshot::changed_weather(start, start, false, true)));

	// the clouds go by, the water of a summer warms up, the ground dries
	auto now{start};
	now.sky.cloud_offset = {120.0, -30.0};
	now.sky.time = 600.0;
	now.sky.ground = 210.f;
	now.sky.target.visibility = 5000.f; // of the fog range, which the entry "weather" has
	now.snow.wetness = 0.4f;
	now.rails.dirt = 0.3f;
	now.ice[0].temperature = 18.f;
	CHECK(none(snapshot::changed_weather(now, start, false, false)));
	// all of it once the weather is one the player chose, and the dirt once the adhesion goes by it
	auto const chosen{snapshot::changed_weather(now, start, true, false)};
	CHECK((chosen.sky && chosen.snow && chosen.rails && chosen.ice));
	CHECK(snapshot::changed_weather(now, start, false, true).rails);

	now.sky.described_fog = true;
	now.snow.depth = 0.02f;
	now.rails.water = 0.5f;
	now.ice[1].slush = 0.1f;
	auto const changed{snapshot::changed_weather(now, start, false, false)};
	CHECK((changed.sky && changed.snow && changed.rails && changed.ice));
	// what lay at the start and is gone
	auto const gone{snapshot::changed_weather(start, now, false, false)};
	CHECK((gone.sky && gone.snow && gone.rails && gone.ice));
}

TEST_CASE("snapshot: what has no place in the weather is refused")
{
	snapshot::take_refusals();
	weather_progress sky;
	sky.described_clouds = true;
	sky.target = snowfall();
	auto damaged{through_text([&sky](snapshot::record &Entry) { snapshot::set_sky(Entry, sky); })};
	damaged.set("visibility", 0.f).set("fognoise", std::numeric_limits<float>::quiet_NaN()).set("cloud0", "99,1,300,2500,1").set("precipitation", 7);
	auto const read{snapshot::read_sky(damaged)};
	CHECK(read.target.visibility == weather_conditions{}.visibility);
	CHECK(read.target.fog_noise == weather_conditions{}.fog_noise);
	CHECK(read.target.precipitation == precipitation_type::automatic);
	REQUIRE(read.target.clouds.size() == 1);
	CHECK(read.target.clouds[0] == sky.target.clouds[1]);
	CHECK(read.transition == 0.0);
	CHECK(snapshot::take_refusals().size() == 4);

	snapshot::record snow{"weatherstate", "snow"};
	snow.set("depth", -1.f).set("density", 0.f).set("wireice", "0,0,0").set("driftwind", "1,inf");
	CHECK(snapshot::read_snow(snow) == snow_cover_state{});
	CHECK(snapshot::take_refusals().size() == 4);

	snapshot::record rails{"weatherstate", "rails"};
	CHECK_FALSE(snapshot::read_rails(rails).has_value());
	CHECK_FALSE(snapshot::read_rails(rails.set("state", "0.1,0.2,0.3,1.5")).has_value());
	snapshot::record ice{"weatherstate", "ice"};
	CHECK_FALSE(snapshot::read_ice(ice).has_value());
	ice.set("water0", "0,-0.1,0,0,0");
	CHECK_FALSE(snapshot::read_ice(ice).has_value());
	CHECK(snapshot::take_refusals().size() == 2);
}

TEST_CASE("snapshot: the stretches of the snow drawn on a track come back")
{
	DrawnSnow snow;
	snow.Clear(0.0, 300.0, 0.1);
	snow.Clear(20.5, 40.25, 0.3);
	auto const kept{through_text([&snow](snapshot::record &Entry) { snapshot::set_drawn_snow(Entry, snow); })};
	auto const read{snapshot::read_drawn_snow(kept)};
	REQUIRE(read.has_value());
	CHECK(read->Stretches().size() == 3);
	CHECK(read->Stretches() == snow.Stretches());
	auto const none{through_text([](snapshot::record &Entry) { snapshot::set_drawn_snow(Entry, DrawnSnow{}); })};
	CHECK_FALSE(snapshot::read_drawn_snow(none).has_value());
	CHECK(snapshot::take_refusals().empty());
	// two numbers of three, and one stretch over another
	for (auto const *numbers : {"1 2", "5 9 0.1 8 12 0.2"})
	{
		auto const broken{through_text([numbers](snapshot::record &Entry) { Entry.set("drawnsnow", std::string{numbers}); })};
		CHECK_FALSE(snapshot::read_drawn_snow(broken).has_value());
		CHECK(snapshot::take_refusals().size() == 1);
	}
}

TEST_CASE("snapshot: the snow cleared off a track and the wheels over it come back")
{
	track_snow const snow{0.05, 0.07, 12.5, 88.25, 431.6};
	track_wheels const wheels{-1.0, 12.5, 88.25, 431.6};
	auto const both{through_text([&snow, &wheels](snapshot::record &Entry) { snapshot::set_passages(Entry, snow, wheels); })};
	CHECK(snapshot::read_track_snow(both) == snow);
	CHECK(snapshot::read_track_wheels(both) == wheels);
	auto const one{through_text([&wheels](snapshot::record &Entry) { snapshot::set_passages(Entry, track_snow{}, wheels); })};
	CHECK_FALSE(snapshot::read_track_snow(one).has_value());
	CHECK(snapshot::read_track_wheels(one) == wheels);
	CHECK(snapshot::take_refusals().empty());
}
