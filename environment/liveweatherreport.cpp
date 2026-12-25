/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the answer of Open-Meteo read into a weather report (environment/liveweather.h), apart from the fetching, for the tests

#include "stdafx.h"
#include "environment/liveweather.h"

#include <algorithm>
#include <cmath>
#include <format>
#include <sstream>
#include <vector>

#include <nlohmann/json.hpp>

namespace
{

// the variables of the "current" block asked for
char const *const CURRENT{
    "temperature_2m,relative_humidity_2m,dew_point_2m,weather_code,cloud_cover,cloud_cover_low,cloud_cover_mid,cloud_cover_high,"
    "wind_speed_10m,wind_direction_10m,wind_gusts_10m,visibility,snow_depth"};

// the days asked for: the last three months, which is as far back as the forecast goes, and today
constexpr int PAST_DAYS{92};

// a number of the block, nullopt where it's missing or null
std::optional<double> number(nlohmann::json const &Block, char const *Name)
{
	auto const item{Block.find(Name)};
	if ((item == Block.end()) || (false == item->is_number()))
		return std::nullopt;
	return item->get<double>();
}

// the strongest wind a report is taken with, m/s (the strongest gusts measured in Poland are about 70), and the air temperatures
constexpr double WIND_MAX{75.0};
constexpr double TEMPERATURE_MIN{-90.0};
constexpr double TEMPERATURE_MAX{60.0};

// a number of the answer kept within what it can be: the least for anything below it or not a number at all
double within(double const Value, double const Least, double const Most)
{
	if (!(Value >= Least))
		return Least;
	return std::min(Value, Most);
}

// the lowest and the highest temperatures of the days of the "daily" block, the days missing either left out
std::vector<water_ice::day> past_days(nlohmann::json const &Answer)
{
	std::vector<water_ice::day> days;
	auto const daily{Answer.find("daily")};
	if ((daily == Answer.end()) || (false == daily->is_object()))
		return days;
	auto const lowest{daily->find("temperature_2m_min")};
	auto const highest{daily->find("temperature_2m_max")};
	if ((lowest == daily->end()) || (highest == daily->end()) || (false == lowest->is_array()) || (false == highest->is_array()))
		return days;
	auto const count{std::min(lowest->size(), highest->size())};
	days.reserve(count);
	for (std::size_t index = 0; index < count; ++index)
	{
		auto const &low{lowest->at(index)};
		auto const &high{highest->at(index)};
		if (low.is_number() && high.is_number())
			days.emplace_back(low.get<float>(), high.get<float>());
	}
	return days;
}

// a temperature of a METAR: whole degrees, M for below zero
std::string temperature(double const Value)
{
	auto const whole{static_cast<int>(std::lround(Value))};
	return std::format("{}{:02}", whole < 0 ? "M" : "", std::abs(whole));
}

// the amount of a layer of clouds of a METAR by the share of the sky covered (%)
char const *cover_amount(double const Cover)
{
	if (Cover <= 25.0)
		return "FEW";
	if (Cover <= 50.0)
		return "SCT";
	if (Cover <= 87.0)
		return "BKN";
	return "OVC";
}

// a layer of clouds of a METAR: the amount by the share of the sky covered (%), the base in hundreds of feet; empty for too few
std::string layer(double const Cover, double const Base)
{
	if (Cover < 6.0)
		return {};
	auto const amount{cover_amount(Cover)};
	auto const hundreds{std::clamp(static_cast<int>(std::lround(Base / 30.48)), 1, 999)};
	return std::format("{}{:03}", amount, hundreds);
}

// the wind group of a METAR: the wind at 10 m, m/s, to the nearest ten degrees it blows from; the gusts where they're well over it.
// kept within what a wind can be (WIND_MAX) and a direction is: a number out of the range of an int can't be rounded to one,
// and an absurd wind would go on into the drag of the vehicles
std::string wind_group(nlohmann::json const &Block)
{
	auto const speed{within(number(Block, "wind_speed_10m").value_or(0.0), 0.0, WIND_MAX)};
	auto const gust{within(number(Block, "wind_gusts_10m").value_or(0.0), 0.0, WIND_MAX)};
	auto const direction{static_cast<int>(std::lround(within(number(Block, "wind_direction_10m").value_or(0.0), 0.0, 360.0) / 10.0) * 10) % 360};
	auto const metres{static_cast<int>(std::lround(speed))};
	auto windheading{0};
	if (metres > 0)
	{
		windheading = direction == 0 ? 360 : direction;
	}
	auto wind{std::format("{:03}{:02}", windheading, metres)};
	if (gust >= speed + 5.0)
		wind += std::format("G{:02}", static_cast<int>(std::lround(gust)));
	wind += "MPS";
	return wind;
}

// the cloud groups of a METAR: the low layer with its base the one given, the middle and the high ones at the heights of their
// levels, the heaped clouds of the showers and the storms on the first of them; the total only where the layers are missing
void add_clouds(std::vector<std::string> &Groups, nlohmann::json const &Block, int const Code, double const Lowbase)
{
	auto const shower{(Code >= 80) && (Code != 77)};
	auto clouds{0};
	for (auto const &[name, base] : {std::pair{"cloud_cover_low", Lowbase}, std::pair{"cloud_cover_mid", 3500.0}, std::pair{"cloud_cover_high", 7500.0}})
	{
		auto text{layer(number(Block, name).value_or(0.0), base)};
		if (text.empty())
			continue;
		if (shower && (clouds == 0))
			text += (Code >= 95 ? "CB" : "TCU");
		Groups.emplace_back(text);
		++clouds;
	}
	if (clouds != 0)
		return;
	if (auto const total{layer(number(Block, "cloud_cover").value_or(0.0), Lowbase)}; false == total.empty())
		Groups.emplace_back(total);
	else
		Groups.emplace_back("NSC");
}

} // namespace

std::string live_weather::url(glm::dvec2 const &Place, bool const Days)
{
	auto const days{Days ? std::format("&daily=temperature_2m_max,temperature_2m_min&past_days={}&forecast_days=1&timezone=auto", PAST_DAYS) : std::string{}};
	return std::format("https://api.open-meteo.com/v1/forecast?latitude={:.4f}&longitude={:.4f}&current={}&wind_speed_unit=ms{}", Place.x, Place.y, CURRENT, days);
}

std::string live_weather::present_weather(int const Code)
{
	switch (Code)
	{
	case 45: return "FG";
	case 48: return "FZFG"; // the fog leaving rime
	case 51: return "-DZ";
	case 53: return "DZ";
	case 55: return "+DZ";
	case 56: return "-FZDZ";
	case 57: return "+FZDZ";
	case 61: return "-RA";
	case 63: return "RA";
	case 65: return "+RA";
	case 66: return "-FZRA";
	case 67: return "+FZRA";
	case 71: return "-SN";
	case 73: return "SN";
	case 75: return "+SN";
	case 77: return "SG";
	case 80: return "-SHRA";
	case 81: return "SHRA";
	case 82: return "+SHRA";
	case 85: return "-SHSN";
	case 86: return "+SHSN";
	case 95: return "TSRA";
	case 96: return "TSRAGR";
	case 99: return "+TSRAGR";
	default: return {};
	}
}

live_weather::report live_weather::read(std::string const &Answer, glm::dvec2 const &Place)
{
	report result;
	result.place = Place;
	// "=", not braces: a json braced around a json is an array of it
	auto const answer = nlohmann::json::parse(Answer, nullptr, false);
	if (answer.is_discarded() || (false == answer.is_object()))
	{
		result.error = "the answer isn't json";
		return result;
	}
	if (auto const reason{answer.find("reason")}; (reason != answer.end()) && reason->is_string())
	{
		result.error = reason->get<std::string>();
		return result;
	}
	auto const current{answer.find("current")};
	if ((current == answer.end()) || (false == current->is_object()))
	{
		result.error = "no current conditions in the answer";
		return result;
	}
	auto const &block{*current};
	auto air{number(block, "temperature_2m")};
	if (false == air.has_value())
	{
		result.error = "no temperature in the answer";
		return result;
	}
	air = within(*air, TEMPERATURE_MIN, TEMPERATURE_MAX);
	auto const dew{within(number(block, "dew_point_2m").value_or(*air - 3.0), TEMPERATURE_MIN, TEMPERATURE_MAX)};
	std::vector<std::string> groups;
	groups.emplace_back(wind_group(block));
	// the visibility, m
	auto const visibility{std::clamp(number(block, "visibility").value_or(10000.0), 0.0, 9999.0)};
	groups.emplace_back(std::format("{:04}", static_cast<int>(std::lround(visibility))));
	// what falls, and a mist where the air is wet and the view short without anything else
	auto const code{static_cast<int>(within(number(block, "weather_code").value_or(0.0), 0.0, 99.0))};
	auto weather{present_weather(code)};
	if (weather.empty() && (visibility < 5000.0) && (number(block, "relative_humidity_2m").value_or(0.0) > 85.0))
		weather = "BR";
	if (false == weather.empty())
		groups.emplace_back(weather);
	// the clouds: the low ones with the base the spread of the temperature and the dew point gives (125 m a degree)
	auto const spread{std::max(*air - dew, 0.0)};
	auto const lowbase{std::clamp(125.0 * spread, 120.0, 1900.0)};
	add_clouds(groups, block, code, lowbase);
	groups.emplace_back(temperature(*air) + "/" + temperature(dew));
	std::ostringstream metar;
	for (std::size_t index = 0; index < groups.size(); ++index)
		metar << (index > 0 ? " " : "") << groups[index];
	result.metar = metar.str();
	if (auto const depth{number(block, "snow_depth")}; depth.has_value())
		result.snow_depth = static_cast<float>(within(*depth, 0.0, 10.0));
	result.past_days = past_days(answer);
	return result;
}

