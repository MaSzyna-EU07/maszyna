/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "simulation/simulationsnapshotweather.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <format>
#include <vector>

namespace simulation::snapshot {

namespace {

// a number of the weather with the values it can have
struct scalar {
	std::string_view key;
	float weather_conditions::*member;
	float least;
	float most;
};
constexpr std::array scalars{
    scalar{"visibility", &weather_conditions::visibility, 1.f, 1e6f},
    scalar{"haze", &weather_conditions::haze_height, 1.f, 1e5f},
    scalar{"groundfog", &weather_conditions::groundfog_thickness, 0.f, 1e4f},
    scalar{"groundfogvisibility", &weather_conditions::groundfog_visibility, 1.f, 1e6f},
    scalar{"fognoise", &weather_conditions::fog_noise, 0.f, 1.f},
    scalar{"intensity", &weather_conditions::precipitation_intensity, 0.f, 1.f},
    scalar{"cloudwinddirection", &weather_conditions::cloud_wind_direction, -1e6f, 1e6f},
    scalar{"cloudwindspeed", &weather_conditions::cloud_wind_speed, 0.f, 1e3f},
    scalar{"winddirection", &weather_conditions::wind_direction, -1e6f, 1e6f},
    scalar{"windspeed", &weather_conditions::wind_speed, 0.f, 1e3f},
    scalar{"windgust", &weather_conditions::wind_gust, 0.f, 1e3f},
};

// a temperature of the weather, degrees C, there or not
struct temperature {
	std::string_view key;
	std::optional<float> weather_conditions::*member;
};
constexpr std::array temperatures{
    temperature{"temperature", &weather_conditions::temperature},
    temperature{"temperaturemin", &weather_conditions::temperature_min},
    temperature{"temperaturemax", &weather_conditions::temperature_max},
    temperature{"dewpoint", &weather_conditions::dew_point},
};

constexpr std::size_t cloud_numbers{5};
// a time of the simulation or a way the wind made, past which a file is taken as damaged
constexpr double longest{1e9};

// the numbers of the key when there are Count of them, each between Least and Most; refused otherwise, unless the key isn't there
std::optional<std::vector<double>> read_numbers(record const &Entry, std::string_view const Key, std::size_t const Count, double const Least, double const Most)
{
	auto const *text{Entry.find(Key)};
	if (text == nullptr)
		return std::nullopt;
	// written so that not a number fails too
	if (auto numbers{text_numbers(*text)}; numbers.size() == Count && std::ranges::all_of(numbers, [Least, Most](double const Number) { return Number >= Least && Number <= Most; }))
		return numbers;
	Entry.refuse(Key, "its numbers can't be read or are out of their range");
	return std::nullopt;
}

template <std::size_t Count_> std::string text_of(std::array<double, Count_> const &Numbers)
{
	return numbers_text(Numbers);
}

std::optional<cloud_layer> read_cloud(record const &Entry, std::string_view const Key)
{
	auto const numbers{read_numbers(Entry, Key, cloud_numbers, 0.0, 1e5)};
	if (false == numbers.has_value())
		return std::nullopt;
	auto const type{whole_number((*numbers)[0], 0, static_cast<int>(cloud_type::count) - 1)};
	if (false == type.has_value() || (*numbers)[1] > 1.0)
	{
		Entry.refuse(Key, "there's no such layer of clouds");
		return std::nullopt;
	}
	return cloud_layer{static_cast<cloud_type>(*type), static_cast<float>((*numbers)[1]), static_cast<float>((*numbers)[2]), static_cast<float>((*numbers)[3]), static_cast<float>((*numbers)[4])};
}

// the weather with Prefix before each of its keys. the snow and the ice a description asks for are applied as it comes, and never
// stay in it
void set_conditions(record &Entry, std::string const &Prefix, weather_conditions const &Weather)
{
	Entry.set(Prefix + "clouds", Weather.clouds.size());
	for (std::size_t index{0}; index < Weather.clouds.size(); ++index)
	{
		auto const &layer{Weather.clouds[index]};
		Entry.set(std::format("{}cloud{}", Prefix, index), text_of(std::array<double, cloud_numbers>{static_cast<double>(layer.type), layer.coverage, layer.base, layer.top, layer.density}));
	}
	for (auto const &[key, member, least, most] : scalars)
		Entry.set(Prefix + std::string{key}, Weather.*member);
	Entry.set(Prefix + "precipitation", static_cast<int>(Weather.precipitation));
	Entry.set(Prefix + "winddescribed", Weather.wind_described ? 1 : 0);
	Entry.set(Prefix + "seed", Weather.seed);
	for (auto const &[key, member] : temperatures)
	{
		if (auto const &value{Weather.*member}; value.has_value())
			Entry.set(Prefix + std::string{key}, *value);
	}
	if (Weather.location.has_value())
		Entry.set(Prefix + "location", text_of(std::array<double, 2>{Weather.location->x, Weather.location->y}));
}

weather_conditions read_conditions(record const &Entry, std::string const &Prefix)
{
	weather_conditions weather;
	auto layers{read_count(Entry, Prefix + "clouds").value_or(0)};
	if (layers > weather_conditions::max_cloud_layers)
	{
		Entry.refuse(Prefix + "clouds", "there are more layers of clouds than the weather can have");
		layers = weather_conditions::max_cloud_layers;
	}
	for (std::size_t index{0}; index < layers; ++index)
	{
		if (auto const layer{read_cloud(Entry, std::format("{}cloud{}", Prefix, index))}; layer.has_value())
			weather.clouds.emplace_back(*layer);
	}
	for (auto const &[key, member, least, most] : scalars)
		Entry.get(Prefix + std::string{key}, weather.*member, least, most);
	weather.precipitation = static_cast<precipitation_type>(Entry.value(Prefix + "precipitation", 0, 0, static_cast<int>(precipitation_type::snow)));
	weather.wind_described = Entry.value(Prefix + "winddescribed", 0, 0, 1) == 1;
	Entry.get(Prefix + "seed", weather.seed);
	for (auto const &[key, member] : temperatures)
	{
		if (auto value{0.f}; Entry.get(Prefix + std::string{key}, value, -100.f, 100.f))
			weather.*member = value;
	}
	if (auto const place{read_numbers(Entry, Prefix + "location", 2, -180.0, 180.0)}; place.has_value())
		weather.location = glm::vec2{glm::dvec2{(*place)[0], (*place)[1]}};
	return weather;
}

bool frozen(water_ice::surfaces const &Ice)
{
	return std::ranges::any_of(Ice, [](water_ice::surface const &Water) { return Water.thickness > 0.f || Water.snow > 0.f || Water.slush > 0.f || Water.melt > 0.f; });
}

// described by the scenery, a script or a report, or on its way from one weather to another. the other weathers follow the overcast
// and the fog range, which the entry "weather" has
bool described(weather_progress const &Sky)
{
	return Sky.described_clouds || Sky.described_fog || Sky.transition > 0.0;
}

bool sky_changed(weather_progress const &Now, weather_progress const &Start)
{
	if (false == described(Now) && false == described(Start))
		return false;
	return Now.transition > 0.0 || Now.described_clouds != Start.described_clouds || Now.described_fog != Start.described_fog || Now.live_applied != Start.live_applied ||
	       false == (Now.target == Start.target);
}

} // namespace

weather_changes changed_weather(world_weather::kept const &Now, world_weather::kept const &Start, bool const Chosen, bool const Physics)
{
	if (Chosen)
		return {true, true, true, true};
	weather_changes changes;
	changes.sky = sky_changed(Now.sky, Start.sky);
	changes.snow = false == (Now.snow.bare() && Start.snow.bare()) && false == (Now.snow == Start.snow);
	changes.rails = Physics ? false == (Now.rails == Start.rails) : Now.rails.water != Start.rails.water || Now.rails.ice != Start.rails.ice;
	changes.ice = (frozen(Now.ice) || frozen(Start.ice)) && Now.ice != Start.ice;
	return changes;
}

void set_sky(record &Entry, weather_progress const &Sky)
{
	Entry.set("describedclouds", Sky.described_clouds ? 1 : 0).set("describedfog", Sky.described_fog ? 1 : 0);
	set_conditions(Entry, "", Sky.target);
	if (Sky.transition > 0.0)
	{
		Entry.set("transition", Sky.transition).set("transitiontime", Sky.transition_time);
		set_conditions(Entry, "from", Sky.from);
	}
	if (Sky.live_applied)
		Entry.set("live", 1);
	Entry.set("cloudoffset", text_of(std::array<double, 2>{Sky.cloud_offset.x, Sky.cloud_offset.y})).set("cloudtime", Sky.time);
	if (Sky.ground.has_value())
		Entry.set("ground", *Sky.ground);
}

weather_progress read_sky(record const &Entry)
{
	weather_progress sky;
	sky.described_clouds = Entry.value("describedclouds", 0, 0, 1) == 1;
	sky.described_fog = Entry.value("describedfog", 0, 0, 1) == 1;
	sky.target = read_conditions(Entry, "");
	Entry.get("transition", sky.transition, 0.0, longest);
	Entry.get("transitiontime", sky.transition_time, 0.0, longest);
	sky.from = sky.transition > 0.0 ? read_conditions(Entry, "from") : sky.target;
	sky.live_applied = Entry.value("live", 0, 0, 1) == 1;
	if (auto const offset{read_numbers(Entry, "cloudoffset", 2, -longest, longest)}; offset.has_value())
		sky.cloud_offset = {(*offset)[0], (*offset)[1]};
	Entry.get("cloudtime", sky.time, 0.0, longest);
	if (auto ground{0.f}; Entry.get("ground", ground, -1e5f, 1e5f))
		sky.ground = ground;
	return sky;
}

void set_snow(record &Entry, snow_cover_state const &Snow)
{
	Entry.set("depth", Snow.depth).set("density", Snow.density).set("brought", Snow.brought).set("fresh", Snow.fresh).set("wetness", Snow.wetness).set("drift", Snow.drift);
	Entry.set("driftwind", text_of(std::array<double, 2>{Snow.drift_wind.x, Snow.drift_wind.y}));
	Entry.set("blowing", Snow.blowing).set("falling", Snow.falling).set("plaster", Snow.plaster);
	Entry.set("plasterwind", text_of(std::array<double, 2>{Snow.plaster_wind.x, Snow.plaster_wind.y}));
	Entry.set("wireice", text_of(std::array<double, 4>{Snow.wire_ice[0], Snow.wire_ice[1], Snow.wire_ice[2], Snow.wire_ice[3]}));
}

snow_cover_state read_snow(record const &Entry)
{
	snow_cover_state snow;
	Entry.get("depth", snow.depth, 0.f, 3.f);
	Entry.get("density", snow.density, 50.f, 500.f);
	Entry.get("brought", snow.brought, 0.0, longest);
	for (auto const &[key, share] : {std::pair{"fresh", &snow.fresh}, std::pair{"wetness", &snow.wetness}, std::pair{"drift", &snow.drift}, std::pair{"blowing", &snow.blowing},
	                                 std::pair{"falling", &snow.falling}, std::pair{"plaster", &snow.plaster}})
		Entry.get(key, *share, 0.f, 1.f);
	for (auto const &[key, wind] : {std::pair{"driftwind", &snow.drift_wind}, std::pair{"plasterwind", &snow.plaster_wind}})
	{
		if (auto const numbers{read_numbers(Entry, key, 2, -1e3, 1e3)}; numbers.has_value())
			*wind = glm::vec2{glm::dvec2{(*numbers)[0], (*numbers)[1]}};
	}
	if (auto const ice{read_numbers(Entry, "wireice", snow.wire_ice.size(), 0.0, 1.0)}; ice.has_value())
		std::ranges::transform(*ice, snow.wire_ice.begin(), [](double const Value) { return static_cast<float>(Value); });
	return snow;
}

void set_rails(record &Entry, weather_physics::railhead const &Rails)
{
	Entry.set("state", text_of(std::array<double, 4>{Rails.water, Rails.dirt, Rails.ice, Rails.leaves}));
}

std::optional<weather_physics::railhead> read_rails(record const &Entry)
{
	auto const state{read_numbers(Entry, "state", 4, 0.0, 1.0)};
	if (false == state.has_value())
		return std::nullopt;
	return weather_physics::railhead{static_cast<float>((*state)[0]), static_cast<float>((*state)[1]), static_cast<float>((*state)[2]), static_cast<float>((*state)[3])};
}

void set_ice(record &Entry, water_ice::surfaces const &Ice)
{
	for (std::size_t kind{0}; kind < Ice.size(); ++kind)
	{
		auto const &water{Ice[kind]};
		Entry.set(std::format("water{}", kind), text_of(std::array<double, 5>{water.temperature, water.thickness, water.snow, water.slush, water.melt}));
	}
}

std::optional<water_ice::surfaces> read_ice(record const &Entry)
{
	water_ice::surfaces ice;
	for (std::size_t kind{0}; kind < ice.size(); ++kind)
	{
		auto const key{std::format("water{}", kind)};
		auto const water{read_numbers(Entry, key, 5, -100.0, 100.0)};
		if (false == water.has_value())
			return std::nullopt;
		if (std::ranges::any_of(water->begin() + 1, water->end(), [](double const Value) { return Value < 0.0; }))
		{
			Entry.refuse(key, "the ice is less than none");
			return std::nullopt;
		}
		ice[kind] = {static_cast<float>((*water)[0]), static_cast<float>((*water)[1]), static_cast<float>((*water)[2]), static_cast<float>((*water)[3]), static_cast<float>((*water)[4])};
	}
	return ice;
}

void set_passages(record &Entry, track_snow const &Snow, track_wheels const &Wheels)
{
	if (false == (Snow == track_snow{}))
		Entry.set("snow", text_of(std::array<double, 5>{Snow.before, Snow.now, Snow.from, Snow.to, Snow.touched}));
	if (false == (Wheels == track_wheels{}))
		Entry.set("wheels", text_of(std::array<double, 4>{Wheels.whole, Wheels.from, Wheels.to, Wheels.touched}));
}

// the stretches one after another, three numbers each
void set_drawn_snow(record &Entry, DrawnSnow const &Snow, std::string_view const Key)
{
	std::vector<double> numbers;
	for (auto const &stretch : Snow.Stretches())
		numbers.insert(numbers.end(), {stretch.from, stretch.to, stretch.brought});
	if (false == numbers.empty())
		Entry.set(std::string{Key}, numbers_text(numbers));
}

std::optional<DrawnSnow> read_drawn_snow(record const &Entry, std::string_view const Key)
{
	auto const *text{Entry.find(std::string{Key})};
	if (text == nullptr)
		return std::nullopt;
	auto const numbers{text_numbers(*text)};
	std::vector<DrawnSnow::Stretch> stretches;
	auto end{-longest};
	for (std::size_t index{0}; index + 2 < numbers.size(); index += 3)
	{
		DrawnSnow::Stretch const stretch{numbers[index], numbers[index + 1], numbers[index + 2]};
		// written so that not a number fails too
		if (false == (stretch.from >= end && stretch.to >= stretch.from && stretch.to <= longest && stretch.brought >= 0.0 && stretch.brought <= longest))
			break;
		end = stretch.to;
		stretches.push_back(stretch);
	}
	if (stretches.empty() || stretches.size() * 3 != numbers.size())
	{
		Entry.refuse(std::string{Key}, "its numbers can't be read or are out of their range");
		return std::nullopt;
	}
	DrawnSnow snow;
	snow.Restore(stretches);
	return snow;
}

std::optional<track_snow> read_track_snow(record const &Entry)
{
	auto const snow{read_numbers(Entry, "snow", 5, -longest, longest)};
	if (false == snow.has_value())
		return std::nullopt;
	return track_snow{(*snow)[0], (*snow)[1], (*snow)[2], (*snow)[3], (*snow)[4]};
}

std::optional<track_wheels> read_track_wheels(record const &Entry)
{
	auto const wheels{read_numbers(Entry, "wheels", 4, -longest, longest)};
	if (false == wheels.has_value())
		return std::nullopt;
	return track_wheels{(*wheels)[0], (*wheels)[1], (*wheels)[2], (*wheels)[3]};
}

} // namespace simulation::snapshot
