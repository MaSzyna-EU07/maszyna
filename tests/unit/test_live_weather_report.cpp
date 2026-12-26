#include "stdafx.h"
#include "doctest.h"

#include "environment/liveweather.h"

#include <array>
#include <format>
#include <string>
#include <string_view>
#include <utility>

// the answer of Open-Meteo made into a weather report (environment/liveweatherreport.cpp), group by group, as it's made today

namespace {

std::string metar_of(std::string const &Block) { return live_weather::read(R"({"current":{"temperature_2m":10,"dew_point_2m":6)" + Block + "}}", {52.0, 21.0}).metar; }

} // namespace

TEST_CASE("live weather: the codes of the weather and the groups they go into") {
	std::array<std::pair<int, std::string_view>, 24> const codes{{
	    {45, "FG"},      {48, "FZFG"},   {51, "-DZ"},   {53, "DZ"},    {55, "+DZ"},  {56, "-FZDZ"}, {57, "+FZDZ"}, {61, "-RA"},
	    {63, "RA"},      {65, "+RA"},    {66, "-FZRA"}, {67, "+FZRA"}, {71, "-SN"},  {73, "SN"},    {75, "+SN"},   {77, "SG"},
	    {80, "-SHRA"},   {81, "SHRA"},   {82, "+SHRA"}, {85, "-SHSN"}, {86, "+SHSN"}, {95, "TSRA"},  {96, "TSRAGR"}, {99, "+TSRAGR"},
	}};
	auto known{codes.begin()};
	for (auto code{-1}; code <= 100; ++code) {
		CAPTURE(code);
		if (known != codes.end() && known->first == code) {
			CHECK(live_weather::present_weather(code) == known->second);
			++known;
		}
		else {
			CHECK(live_weather::present_weather(code).empty());
		}
	}
	CHECK(known == codes.end());
}

TEST_CASE("live weather: the wind to the nearest ten degrees, the gusts from 5 m/s over it") {
	auto const wind = [](std::string const &Speed, std::string const &Direction, std::string const &Gusts) {
		auto const metar{metar_of(R"(,"wind_speed_10m":)" + Speed + R"(,"wind_direction_10m":)" + Direction + R"(,"wind_gusts_10m":)" + Gusts)};
		return metar.substr(0, metar.find(' '));
	};
	CHECK(wind("5", "123", "0") == "12005MPS");
	CHECK(wind("5", "126", "0") == "13005MPS");
	// the north is 360, a calm has no direction
	CHECK(wind("5", "2", "0") == "36005MPS");
	CHECK(wind("5", "358", "0") == "36005MPS");
	CHECK(wind("0.4", "120", "0") == "00000MPS");
	CHECK(wind("5", "120", "9.9") == "12005MPS");
	CHECK(wind("5", "120", "10") == "12005G10MPS");
	CHECK(wind("0", "120", "6") == "00000G06MPS");
	// nothing said of the wind is a calm
	CHECK(metar_of("").starts_with("00000MPS "));
}

TEST_CASE("live weather: the view, and the mist where the air is wet") {
	auto const view = [](std::string const &Block) {
		auto const metar{metar_of(Block)};
		// between the wind and the clouds
		return metar.substr(9, metar.find(" NSC") - 9);
	};
	CHECK(view("") == "9999");
	CHECK(view(R"(,"visibility":24000)") == "9999");
	CHECK(view(R"(,"visibility":800,"relative_humidity_2m":80)") == "0800");
	CHECK(view(R"(,"visibility":800,"relative_humidity_2m":90)") == "0800 BR");
	CHECK(view(R"(,"visibility":5000,"relative_humidity_2m":90)") == "5000");
	// what falls is told rather than the mist
	CHECK(view(R"(,"visibility":800,"relative_humidity_2m":90,"weather_code":61)") == "0800 -RA");
}

TEST_CASE("live weather: the clouds by the share of the sky and the heights of their levels") {
	auto const clouds = [](std::string const &Block) {
		auto const metar{metar_of(Block)};
		// between the view and the temperatures
		auto const from{std::string_view{"00000MPS 9999 "}.size()};
		return metar.substr(from, metar.rfind(' ') - from);
	};
	CHECK(clouds("") == "NSC");
	// the base of the low ones by the spread of the temperature and the dew point: 4 degrees are 500 m, 1600 ft
	for (auto const &[cover, group] : {std::pair{5, "NSC"}, std::pair{6, "FEW016"}, std::pair{25, "FEW016"}, std::pair{26, "SCT016"}, std::pair{50, "SCT016"}, std::pair{51, "BKN016"},
	                                   std::pair{87, "BKN016"}, std::pair{88, "OVC016"}, std::pair{100, "OVC016"}}) {
		CAPTURE(cover);
		CHECK(clouds(std::format(R"(,"cloud_cover_low":{})", cover)) == group);
		// the total alone goes at the height of the low ones
		CHECK(clouds(std::format(R"(,"cloud_cover":{})", cover)) == group);
	}
	CHECK(clouds(R"(,"cloud_cover_low":10,"cloud_cover_mid":40,"cloud_cover_high":100,"cloud_cover":100)") == "FEW016 SCT115 OVC246");
	// the heaped clouds of the showers and the storms are the lowest ones there are
	CHECK(clouds(R"(,"cloud_cover_mid":40,"cloud_cover_high":60,"weather_code":80)") == "-SHRA SCT115TCU BKN246");
	CHECK(clouds(R"(,"cloud_cover_low":70,"cloud_cover_mid":40,"weather_code":95)") == "TSRA BKN016CB SCT115");
	// but not the total
	CHECK(clouds(R"(,"cloud_cover":70,"weather_code":80)") == "-SHRA BKN016");
}

TEST_CASE("live weather: the temperatures to whole degrees, a dew point which isn't told 3 degrees lower") {
	auto const temperatures = [](std::string const &Block) {
		auto const metar{live_weather::read(R"({"current":{)" + Block + "}}", {52.0, 21.0}).metar};
		return metar.substr(metar.rfind(' ') + 1);
	};
	CHECK(temperatures(R"("temperature_2m":10.4,"dew_point_2m":-0.6)") == "10/M01");
	CHECK(temperatures(R"("temperature_2m":-12.6,"dew_point_2m":-15.4)") == "M13/M15");
	CHECK(temperatures(R"("temperature_2m":2)") == "02/M01");
	CHECK(temperatures(R"("temperature_2m":-0.4,"dew_point_2m":-0.4)") == "00/00");
}

TEST_CASE("live weather: an answer without the conditions gives a reason and no report") {
	for (auto const &[answer, reason] : {std::pair{"", "the answer isn't json"}, std::pair{"<html>", "the answer isn't json"}, std::pair{"[1]", "the answer isn't json"},
	                                     std::pair{"{}", "no current conditions in the answer"}, std::pair{R"({"current":[]})", "no current conditions in the answer"},
	                                     std::pair{R"({"current":{}})", "no temperature in the answer"}, std::pair{R"({"current":{"temperature_2m":null}})", "no temperature in the answer"},
	                                     std::pair{R"({"reason":"too many"})", "too many"}}) {
		CAPTURE(answer);
		auto const report{live_weather::read(answer, {52.0, 21.0})};
		CHECK(report.error == reason);
		CHECK(report.metar.empty());
		CHECK(report.place.x == doctest::Approx(52.0));
		CHECK_FALSE(report.snow_depth.has_value());
	}
}
