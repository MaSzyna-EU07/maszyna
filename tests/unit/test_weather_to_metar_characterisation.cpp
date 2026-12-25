#include "stdafx.h"
#include "doctest.h"

#include <algorithm>
#include <cstdint>
#include <map>
#include <optional>
#include <random>
#include <string>
#include <vector>

#include "environment/weather.h"
#include "utilities/Globals.h"

// characterisation of to_metar (environment/weather.cpp): the report of the conditions of a weather in the METAR form. Weathers
// are drawn round the limits the function decides by (the strength and the gusts of the wind, the visibility, the intensity of the
// precipitation and the kind of it by the temperature of the air, the fog, the coverage of the layers of clouds, the sign and the
// dew point of the temperature) and the reports of all of them are kept as a hash, taken before the function was split into parts;
// the groups of the reports are counted to see that every branch was reached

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
    using enum cloud_type;
    cloud_layer layer;
    layer.coverage = Draw.one<float>( { 0.f, 0.02f, 0.03f, 0.1f, 0.25f, 0.26f, 0.5f, 0.51f, 0.9f, 0.94f, 0.95f, 1.f } );
    layer.base = Draw.one<float>( { 0.f, 50.f, 300.f, 600.f, 1500.f, 3000.f, 30480.f, 400000.f } );
    layer.type = Draw.one<cloud_type>( { cumulus, towering_cumulus, cumulonimbus, stratus, altocumulus } );
    return layer;
}

weather_conditions draw_weather( draw &Draw ) {
    using enum precipitation_type;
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
    weather.precipitation = Draw.one<precipitation_type>( { automatic, none, rain, snow } );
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
    std::map<std::string, std::size_t, std::less<>> seen; // the groups of the reports, to see the drawn weathers reach every branch
    auto const saved { Global.AirTemperature };
    for( int round = 0; round < 20000; ++round ) {
        auto const weather { draw_weather( drawn ) };
        Global.AirTemperature = drawn.one<float>( { -15.f, -2.f, 0.f, 0.5f, 1.5f, 4.f, 12.f, 28.f } );
        auto const report { to_metar( weather ) };
        CAPTURE( round );
        CAPTURE( report );
        hash = fnv( report, hash );
        wind_gusts += static_cast<std::size_t>( report.find( 'G' ) != std::string::npos );
        precipitating += static_cast<std::size_t>( ( report.find( "RA" ) != std::string::npos ) || ( report.find( "SN" ) != std::string::npos ) );
        fogs += static_cast<std::size_t>( ( report.find( "FG" ) != std::string::npos ) || ( report.find( "BR" ) != std::string::npos ) );
        without_clouds += static_cast<std::size_t>( report.find( "NSC" ) != std::string::npos );
        with_temperature += static_cast<std::size_t>( report.find( '/' ) != std::string::npos );
        for( auto const *group : { "FZRA", "RASN", " SN", " RA", " -", " +", "MIFG", " FG", " BR", "FEW", "SCT", "BKN", "OVC", "CB", "TCU", "/M", " M0", " M2", "9999" } ) {
            seen[ group ] += static_cast<std::size_t>( report.find( group ) != std::string::npos );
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

TEST_CASE( "weather: to_metar of a few weathers" ) {
    auto const saved { Global.AirTemperature };
    Global.AirTemperature = 10.f;
    weather_conditions weather;
    // the default weather: the wind of the clouds slowed down, 8 m/s over 1.5 is 10 knots
    CHECK( to_metar( weather ) == "27010KT 9999 NSC" );
    weather.wind_described = true;
    weather.wind_direction = 123.f;
    weather.wind_speed = 5.f;
    weather.wind_gust = 12.f;
    weather.visibility = 4000.f;
    weather.clouds.push_back( cloud_layer { cloud_type::cumulonimbus, 0.6f, 900.f, 5000.f, 1.f } );
    weather.temperature = -2.f;
    weather.dew_point = -3.f;
    CHECK( to_metar( weather ) == "12010G23KT 4000 BR BKN030CB M02/M03" );
    weather.precipitation_intensity = 0.9f;
    weather.precipitation = precipitation_type::rain;
    weather.groundfog_thickness = 10.f;
    CHECK( to_metar( weather ) == "12010G23KT 0300 +RA MIFG BKN030CB M02/M03" );
    Global.AirTemperature = saved;
}
