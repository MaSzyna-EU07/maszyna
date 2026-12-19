#include "stdafx.h"
#include "doctest.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <format>
#include <iomanip>
#include <locale>
#include <map>
#include <optional>
#include <random>
#include <sstream>
#include <string>
#include <vector>

#include "environment/weather.h"
#include "utilities/Globals.h"

// characterisation of to_metar (environment/weather.cpp): the report of the conditions of a weather in the METAR form. Weathers
// are drawn round the limits the function decides by (the strength and the gusts of the wind, the visibility, the intensity of the
// precipitation and the kind of it by the temperature of the air, the fog, the coverage of the layers of clouds, the sign and the
// dew point of the temperature) and the report of each is compared with the one of a copy of the function, kept in the test as it
// was before it was split into parts, then all of them are kept as a hash

namespace legacy {

float const FEET{0.3048f};
float const KNOTS{0.514444f};

std::string to_metar(weather_conditions const &Conditions)
{
	std::ostringstream report;
	report.imbue(std::locale::classic());
	// the wind at the ground: the described one, or the one the clouds go with, slowed down
	auto const direction{Conditions.wind_described ? Conditions.wind_direction : Conditions.cloud_wind_direction};
	auto const knots{static_cast<int>(std::round((Conditions.wind_described ? Conditions.wind_speed : Conditions.cloud_wind_speed / 1.5f) / KNOTS))};
	auto const gust{static_cast<int>(std::round(Conditions.wind_gust / KNOTS))};
	report << std::setfill('0') << std::setw(3) << static_cast<int>(std::round(direction / 10.f) * 10.f) % 360 << std::setw(2) << std::min(knots, 99);
	if (Conditions.wind_described && (gust >= knots + 5))
		report << 'G' << std::setw(2) << std::min(gust, 99);
	report << "KT ";
	auto const fogged{Conditions.groundfog_thickness > 0.f};
	if (auto const visibility{fogged ? Conditions.groundfog_visibility : Conditions.visibility}; visibility >= 10000.f)
		report << "9999";
	else
		report << std::setw(4) << static_cast<int>(std::round(visibility / 50.f) * 50.f);
	if (Conditions.precipitation_intensity > 0.f && Conditions.precipitation != precipitation_type::none)
	{
		report << ' ' << (Conditions.precipitation_intensity < 0.4f ? "-" : Conditions.precipitation_intensity > 0.8f ? "+" : "");
		std::optional<bool> rain;
		if (Conditions.precipitation != precipitation_type::automatic)
			rain = (Conditions.precipitation == precipitation_type::rain);
		std::optional<float> wetbulb;
		if (Conditions.dew_point)
			wetbulb = psychrometry::wet_bulb(Global.AirTemperature, psychrometry::relative_humidity(Global.AirTemperature, *Conditions.dew_point));
		auto const kind{psychrometry::falling_kind(Global.AirTemperature, wetbulb, rain)};
		report << (kind == psychrometry::falling::freezing_rain ? "FZRA" : kind == psychrometry::falling::wet_snow ? "RASN" : psychrometry::is_snow(kind) ? "SN" : "RA");
	}
	if (fogged)
		report << ' ' << (Conditions.groundfog_thickness < 30.f ? "MIFG" : Conditions.groundfog_visibility < 1000.f ? "FG" : "BR");
	else if (Conditions.visibility < 5000.f)
		report << " BR";
	bool any{false};
	for (auto const &layer : Conditions.clouds)
	{
		if (layer.coverage < 0.03f)
			continue;
		auto const amount{layer.coverage <= 0.25f ? "FEW" : layer.coverage <= 0.5f ? "SCT" : layer.coverage < 0.95f ? "BKN" : "OVC"};
		report << ' ' << amount << std::setw(3) << std::clamp(static_cast<int>(std::round(layer.base / FEET / 100.f)), 0, 999);
		if (layer.type == cloud_type::cumulonimbus)
			report << "CB";
		else if (layer.type == cloud_type::towering_cumulus)
			report << "TCU";
		any = true;
	}
	if (!any)
		report << " NSC";
	if (Conditions.temperature)
	{
		auto const temperature{static_cast<int>(std::round(*Conditions.temperature))};
		report << ' ' << (temperature < 0 ? "M" : "") << std::setw(2) << std::abs(temperature) << '/';
		if (Conditions.dew_point)
		{
			auto const dewpoint{static_cast<int>(std::round(std::min(*Conditions.dew_point, *Conditions.temperature)))};
			report << (dewpoint < 0 ? "M" : "") << std::setw(2) << std::abs(dewpoint);
		}
	}
	return report.str();
}

} // namespace legacy

namespace {

std::uint64_t fnv( std::string const &Text, std::uint64_t Hash ) {
    for( auto const c : Text ) {
        Hash ^= static_cast<unsigned char>( c );
        Hash *= 1099511628211ULL;
    }
    return Hash;
}

struct draw {
    std::mt19937 generator { 20261220u }; // NOSONAR(cpp:S2245) seeded on purpose, the test draws the same inputs every run; nothing secret is drawn
    std::size_t pick( std::size_t const Bound ) { return static_cast<std::size_t>( generator() % static_cast<unsigned>( Bound ) ); }
    template <typename T> T one( std::vector<T> const &Values ) { return Values[ pick( Values.size() ) ]; }
};

cloud_layer draw_layer( draw &Draw ) {
    cloud_layer layer;
    layer.coverage = Draw.one<float>( { 0.f, 0.02f, 0.03f, 0.1f, 0.25f, 0.26f, 0.5f, 0.51f, 0.9f, 0.94f, 0.95f, 1.f } );
    layer.base = Draw.one<float>( { 0.f, 50.f, 300.f, 600.f, 1500.f, 3000.f, 30480.f, 400000.f } );
    layer.type = Draw.one<cloud_type>( { cloud_type::cumulus, cloud_type::towering_cumulus, cloud_type::cumulonimbus, cloud_type::stratus, cloud_type::altocumulus } );
    return layer;
}

weather_conditions draw_weather( draw &Draw ) {
    weather_conditions weather;
    weather.wind_described = Draw.pick( 2 ) == 0;
    weather.wind_direction = Draw.one<float>( { 0.f, 4.f, 5.f, 94.f, 270.f, 355.f, 357.f, 360.f } );
    weather.cloud_wind_direction = Draw.one<float>( { 0.f, 90.f, 183.f, 359.f } );
    weather.wind_speed = Draw.one<float>( { 0.f, 1.f, 5.f, 10.f, 30.f, 60.f, 100.f } );
    weather.cloud_wind_speed = Draw.one<float>( { 0.f, 3.f, 8.f, 15.f, 90.f, 300.f } );
    weather.wind_gust = Draw.one<float>( { 0.f, 2.f, 8.f, 12.f, 20.f, 60.f, 120.f } );
    weather.visibility = Draw.one<float>( { 100.f, 499.f, 800.f, 4999.f, 5000.f, 7000.f, 9999.f, 10000.f, 20000.f } );
    weather.groundfog_thickness = Draw.one<float>( { 0.f, 0.f, 10.f, 29.f, 30.f, 100.f } );
    weather.groundfog_visibility = Draw.one<float>( { 50.f, 300.f, 999.f, 1000.f, 9000.f, 12000.f } );
    weather.precipitation = Draw.one<precipitation_type>( { precipitation_type::automatic, precipitation_type::none, precipitation_type::rain, precipitation_type::snow } );
    weather.precipitation_intensity = Draw.one<float>( { 0.f, 0.1f, 0.39f, 0.4f, 0.6f, 0.8f, 0.81f, 1.f } );
    if( Draw.pick( 3 ) != 0 ) {
        weather.temperature = Draw.one<float>( { -20.f, -5.4f, -0.6f, -0.2f, 0.f, 0.4f, 3.f, 12.5f, 30.f } );
    }
    if( Draw.pick( 3 ) != 0 ) {
        weather.dew_point = Draw.one<float>( { -22.f, -6.f, -0.6f, 0.f, 2.f, 11.f, 14.f, 35.f } );
    }
    for( auto layers = Draw.pick( 5 ); layers > 0; --layers ) {
        weather.clouds.push_back( draw_layer( Draw ) );
    }
    return weather;
}

} // namespace

TEST_CASE( "weather: to_metar reports drawn conditions as it did" ) {
    draw drawn;
    std::uint64_t hash { 14695981039346656037ULL };
    std::size_t wind_gusts { 0 };
    std::size_t precipitating { 0 };
    std::size_t fogs { 0 };
    std::size_t without_clouds { 0 };
    std::size_t with_temperature { 0 };
    std::map<std::string, std::size_t> seen; // the groups of the reports, to see the drawn weathers reach every branch
    auto const saved { Global.AirTemperature };
    for( int round = 0; round < 20000; ++round ) {
        auto const weather { draw_weather( drawn ) };
        Global.AirTemperature = drawn.one<float>( { -15.f, -2.f, 0.f, 0.5f, 1.5f, 4.f, 12.f, 28.f } );
        auto const report { to_metar( weather ) };
        CAPTURE( round );
        CAPTURE( report );
        REQUIRE( report == legacy::to_metar( weather ) );
        hash = fnv( report, hash );
        wind_gusts += report.find( 'G' ) != std::string::npos;
        precipitating += ( report.find( "RA" ) != std::string::npos ) || ( report.find( "SN" ) != std::string::npos );
        fogs += ( report.find( "FG" ) != std::string::npos ) || ( report.find( "BR" ) != std::string::npos );
        without_clouds += report.find( "NSC" ) != std::string::npos;
        with_temperature += report.find( '/' ) != std::string::npos;
        for( auto const *group : { "FZRA", "RASN", " SN", " RA", " -", " +", "MIFG", " FG", " BR", "FEW", "SCT", "BKN", "OVC", "CB", "TCU", "/M", " M0", " M2", "9999" } ) {
            seen[ group ] += report.find( group ) != std::string::npos;
        }
    }
    Global.AirTemperature = saved;
    CHECK( wind_gusts > 500 );
    CHECK( precipitating > 2000 );
    CHECK( fogs > 5000 );
    CHECK( without_clouds > 500 );
    CHECK( with_temperature > 10000 );
    for( auto const &[ group, count ] : seen ) {
        CAPTURE( group );
        CHECK( count > 100 );
    }
    CHECK( seen.size() == 19 );
    CHECK( hash == 16338724398367992840ULL );
}
