#include "stdafx.h"
#include "doctest.h"

#include <cstdint>
#include <cstdio>
#include <optional>
#include <random>
#include <string>
#include <vector>

#include "environment/weather.h"
#include "utilities/Globals.h"

// characterisation of world_weather::update (environment/weather.cpp): a change of the weather over some seconds, followed over
// steps of the simulation, with the old overcast and fog range changed by something on the way now and then. Weathers are drawn
// (the same layers of clouds of the two sides of a change, other ones, none; the wind described or not on both sides; the day
// between a lowest and a highest temperature); what the weather is after each step is read into a text with the old global state it
// writes, and the text of all of them is kept as a hash, taken before the function was split into parts

namespace {

std::string number( float const Value ) {
    char buffer[ 32 ];
    std::snprintf( buffer, sizeof buffer, "%.4g", static_cast<double>( Value ) );
    return buffer;
}

std::string number( std::optional<float> const &Value ) {
    return Value ? number( *Value ) : std::string{ "-" };
}

std::string describe( weather_conditions const &Weather ) {
    std::string out;
    for( auto const &layer : Weather.clouds ) {
        out += "cloud " + std::to_string( static_cast<int>( layer.type ) ) + " " + number( layer.coverage ) + " " + number( layer.base ) + " " + number( layer.top ) + " " + number( layer.density ) + "\n";
    }
    out += "visibility " + number( Weather.visibility ) + " haze " + number( Weather.haze_height ) + " fog " + number( Weather.groundfog_thickness ) + " " + number( Weather.groundfog_visibility ) + " " + number( Weather.fog_noise ) + "\n";
    out += "precipitation " + std::to_string( static_cast<int>( Weather.precipitation ) ) + " " + number( Weather.precipitation_intensity ) + "\n";
    out += "cloudwind " + number( Weather.cloud_wind_direction ) + " " + number( Weather.cloud_wind_speed ) + "\n";
    out += "wind " + std::to_string( Weather.wind_described ) + " " + number( Weather.wind_direction ) + " " + number( Weather.wind_speed ) + " " + number( Weather.wind_gust ) + "\n";
    out += "temperature " + number( Weather.temperature ) + " " + number( Weather.temperature_min ) + " " + number( Weather.temperature_max ) + " dew " + number( Weather.dew_point ) + "\n";
    return out;
}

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
    layer.type = Draw.one<cloud_type>( { cloud_type::cumulus, cloud_type::towering_cumulus, cloud_type::cumulonimbus, cloud_type::stratus, cloud_type::altocumulus } );
    layer.coverage = Draw.one<float>( { 0.f, 0.1f, 0.3f, 0.5f, 0.7f, 1.f } );
    layer.base = Draw.one<float>( { 300.f, 800.f, 1500.f, 3000.f } );
    layer.top = layer.base + Draw.one<float>( { 200.f, 800.f, 2000.f } );
    layer.density = Draw.one<float>( { 0.2f, 0.5f, 1.f } );
    return layer;
}

weather_conditions draw_weather( draw &Draw ) {
    weather_conditions weather;
    weather.visibility = Draw.one<float>( { 300.f, 2000.f, 8000.f, 20000.f } );
    weather.haze_height = Draw.one<float>( { 300.f, 800.f, 1500.f } );
    weather.groundfog_thickness = Draw.one<float>( { 0.f, 0.f, 40.f, 120.f } );
    weather.groundfog_visibility = Draw.one<float>( { 80.f, 300.f, 900.f } );
    weather.fog_noise = Draw.one<float>( { 0.f, 0.3f, 0.9f } );
    weather.precipitation = Draw.one<precipitation_type>( { precipitation_type::automatic, precipitation_type::none, precipitation_type::rain, precipitation_type::snow } );
    weather.precipitation_intensity = Draw.one<float>( { 0.f, 0.3f, 0.7f, 1.f } );
    weather.cloud_wind_direction = Draw.one<float>( { 0.f, 90.f, 170.f, 350.f } );
    weather.cloud_wind_speed = Draw.one<float>( { 2.f, 8.f, 20.f } );
    weather.wind_described = Draw.pick( 2 ) == 0;
    weather.wind_direction = Draw.one<float>( { 10.f, 180.f, 350.f } );
    weather.wind_speed = Draw.one<float>( { 0.f, 4.f, 12.f } );
    weather.wind_gust = Draw.one<float>( { 0.f, 6.f, 18.f } );
    if( Draw.pick( 2 ) == 0 ) {
        weather.dew_point = Draw.one<float>( { -8.f, 1.f, 9.f } );
    }
    if( Draw.pick( 2 ) == 0 ) {
        weather.temperature = Draw.one<float>( { -4.f, 6.f, 17.f } );
    }
    if( Draw.pick( 2 ) == 0 ) {
        weather.temperature_min = Draw.one<float>( { -9.f, 0.f, 8.f } );
        weather.temperature_max = *weather.temperature_min + Draw.one<float>( { 2.f, 7.f, 12.f } );
    }
    for( auto layers = Draw.pick( 4 ); layers > 0; --layers ) {
        weather.clouds.push_back( draw_layer( Draw ) );
    }
    return weather;
}

} // namespace

TEST_CASE( "weather: update follows a change of the weather as it did" ) {
    draw drawn;
    std::uint64_t hash { 14695981039346656037ULL };
    std::size_t changes { 0 };
    std::size_t finished { 0 };
    std::size_t refollowed { 0 };
    std::size_t same_layers { 0 };
    auto const saved_air { Global.AirTemperature };
    auto const saved_overcast { Global.Overcast };
    auto const saved_fog { Global.fFogEnd };
    for( int round = 0; round < 1500; ++round ) {
        auto const start { draw_weather( drawn ) };
        auto target { draw_weather( drawn ) };
        if( drawn.pick( 3 ) == 0 ) {
            // the same layers of clouds on both sides, only their sizes change
            target.clouds = start.clouds;
            for( auto &layer : target.clouds ) {
                layer.coverage = std::min( 1.f, layer.coverage + 0.3f );
                layer.base += 400.f;
            }
        }
        Global.random_engine.seed( 1u );
        Global.AirTemperature = 15.f;
        Global.Overcast = 0.f;
        Global.fFogEnd = 2000.f;
        world_weather weather;
        weather.apply( start, 0.f, true );
        weather.update( 0.0, glm::dvec3 { 0.0, 20.0, 0.0 } );
        weather.apply( target, drawn.one<float>( { 0.f, 30.f, 90.f, 600.f } ), true );
        std::string text;
        for( auto step = 0; step < 6; ++step ) {
            switch( drawn.pick( 6 ) ) {
                case 0: Global.Overcast += 0.4f; ++refollowed; break;
                case 1: Global.fFogEnd = Global.fFogEnd * 0.5f + 200.f; ++refollowed; break;
                default: break;
            }
            weather.update( drawn.one<double>( { 0.0, 5.0, 20.0, 45.0, 200.0, 1000.0 } ), glm::dvec3 { 0.0, 20.0, 0.0 } );
            text += describe( weather.conditions() ) + "target\n" + describe( weather.target() );
            text += "ground " + number( weather.ground() ) + " time " + number( static_cast<float>( weather.time() ) ) + " offset " + number( static_cast<float>( weather.cloud_offset().x ) ) + " " + number( static_cast<float>( weather.cloud_offset().y ) ) + "\n";
            text += "snow " + number( weather.snow().depth() ) + " air " + number( Global.AirTemperature ) + " overcast " + number( Global.Overcast ) + " fog " + number( Global.fFogEnd ) + "\n";
        }
        CAPTURE( round );
        CAPTURE( text );
        hash = fnv( text, hash );
        changes += weather.conditions() != start;
        finished += weather.conditions() == weather.target();
        same_layers += ( start.clouds.size() == target.clouds.size() ) && !start.clouds.empty();
    }
    Global.AirTemperature = saved_air;
    Global.Overcast = saved_overcast;
    Global.fFogEnd = saved_fog;
    CHECK( changes > 1000 );
    CHECK( finished > 200 );
    CHECK( refollowed > 2000 );
    CHECK( same_layers > 100 );
    CHECK( hash == 11811226457670299814ULL );
}
