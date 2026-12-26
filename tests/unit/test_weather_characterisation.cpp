#include "stdafx.h"
#include "doctest.h"

#include <array>
#include <cstdint>
#include <format>
#include <optional>
#include <random>
#include <string>
#include <string_view>
#include <vector>

#include "environment/weather.h"
#include "utilities/Globals.h"
#include "utilities/parser.h"
#include "world/worldgeometry.h"

// characterisation of parse_metar and of the text of a weather section (world_weather::apply_text, parse_section in
// environment/weather.cpp): texts drawn from the groups of a report and the entries of a section, the good ones and the ones which are
// not (a wrong length, letters in a number, entries cut short, unknown words), read into the weather with and without
// weather.scenerymodel, from the default weather and from one with a described day. What they make of them is read into a text, with
// the answer of the function and the old global state the weather writes; the text of all of them is kept as a hash, taken before the
// functions were split into parts, from a copy of them kept in the test for the comparison


namespace {

std::string number( float const Value ) {
    return std::format( "{:.4g}", static_cast<double>( Value ) );
}

std::string number( std::optional<float> const &Value ) {
    return Value ? number( *Value ) : std::string{ "-" };
}

std::string describe( weather_conditions const &Weather ) {
    std::string out;
    for( auto const &layer : Weather.clouds ) {
        out += std::format( "cloud {} {} {} {} {}\n", static_cast<int>( layer.type ), number( layer.coverage ), number( layer.base ), number( layer.top ), number( layer.density ) );
    }
    out += std::format( "visibility {} haze {} fog {} {} {}\n", number( Weather.visibility ), number( Weather.haze_height ), number( Weather.groundfog_thickness ), number( Weather.groundfog_visibility ), number( Weather.fog_noise ) );
    out += std::format( "precipitation {} {}\n", static_cast<int>( Weather.precipitation ), number( Weather.precipitation_intensity ) );
    out += std::format( "cloudwind {} {}\n", number( Weather.cloud_wind_direction ), number( Weather.cloud_wind_speed ) );
    out += std::format( "wind {} {} {} {}\n", static_cast<int>( Weather.wind_described ), number( Weather.wind_direction ), number( Weather.wind_speed ), number( Weather.wind_gust ) );
    out += std::format( "temperature {} {} {} dew {}\n", number( Weather.temperature ), number( Weather.temperature_min ), number( Weather.temperature_max ), number( Weather.dew_point ) );
    out += std::format( "snow {} {} {} {} seed {}\n", number( Weather.snow_depth ), number( Weather.snow_drift ), number( Weather.snow_fresh ), number( Weather.snow_tracks ), Weather.seed );
    out += std::format( "location {}\n", Weather.location ? std::format( "{} {}", number( Weather.location->x ), number( Weather.location->y ) ) : std::string{ "-" } );
    return out;
}

std::uint64_t fnv( std::string const &Text, std::uint64_t Hash ) {
    for( auto const c : Text ) {
        Hash ^= static_cast<unsigned char>( c );
        Hash *= 1099511628211ULL;
    }
    return Hash;
}

// the groups of a report: the ones the function reads, the ones it passes over and the ones it can't take
std::vector<char const *> const kGroups {
    "METAR", "SPECI", "AUTO", "COR", "NIL", "TEMPO", "BECMG", "RMK", "NOSIG", "TREND",
    "EPWA", "EPKK", "EP1A", "191200Z", "19120Z", "191200X",
    "27010KT", "27010G25KT", "VRB03KT", "18005MPS", "18005G10MPS", "09010KMH", "36020G30KMH", "123KT", "ABC10KT", "27010GXXKT", "27010G", "VRB", "00000KT", "KT", "27010MPS25",
    "240V300", "24A300", "R27/0800", "R/", "R", "Q1013", "A2992", "Q10", "A29921",
    "CAVOK", "9999", "0800", "0010", "5000", "0", "00", "12345", "1500NW", "1500SW", "1500XY", "1500", "15000NE",
    "P6SM", "10SM", "1/2SM", "M1/4SM", "1/0SM", "ABCSM", "SM", "99999999999SM", "1", "2", "3", "12", "123", "1/4SM", "3/4SM",
    "SKC", "CLR", "NSC", "NCD",
    "FEW020", "SCT040", "BKN015", "OVC008", "FEW030CB", "SCT045TCU", "BKN100", "OVC250", "FEW060", "BKN004", "SCT0XX", "OVCXXX", "FEW", "OVC12", "BKN070TCU", "FEW080CB", "SCT015", "BKN025",
    "VV002", "VV///", "VV010", "VV12", "VV",
    "15/10", "M05/M07", "M05/", "05/M02", "20/", "123/10", "//", "/10", "00/00", "M00/M01", "9/7", "M10/M12", "15/XX", "M/05",
    "-RA", "+RA", "RA", "-DZ", "DZ", "+SN", "SN", "-SN", "SHRA", "TSRA", "+TSRA", "FZRA", "FZDZ", "VCSH", "VCTS", "BR", "HZ", "FG", "MIFG", "BCFG", "PRFG", "FU", "DU", "SA", "VA", "-SG", "GR", "GS",
    "UP", "RASN", "SNRA", "XX", "RAXX", "R2", "-", "+", "DRSN", "BLSN", "-SHSN", "FGBR",
};

// the words after an entry of a section
std::vector<char const *> const kWords {
    "5", "0", "0.5", "1", "3", "12.5", "100", "250", "1500", "8000", "-3", "-12", "abc", "1x", "rain", "snow", "none", "auto", "automatic", "cumulus", "Cb", "TCu", "cirrus", "towering_cumulus", "bogus",
    "FEW", "sct", "BKN", "ovc", "random", "typical", "storm", "fog", "frost", "gale", "heat", "blizzard", "overcast", "fair", "nonsense", "visibility", "wind", "seed",
};

std::vector<char const *> const kEntries {
    "metar", "visibility", "haze", "groundfog", "fognoise", "noclouds", "clear", "clouds", "precipitation", "cloudwind", "temperature", "temperaturerange", "dewpoint", "humidity", "location", "climate",
    "elevation", "seed", "transition", "snowcover", "wind", "Clouds", "bogusentry",
};

// the text of a weather section drawn from the entries and the words, the draws in the order the test has always made them
template <typename Pick_> std::string section_text( Pick_ const &Pick ) {
    std::string text { "seed 7" };
    for( auto entries = 1 + Pick( 7 ); entries > 0; --entries ) {
        auto const entry { std::string { kEntries[ Pick( kEntries.size() ) ] } };
        text += " " + entry;
        if( entry == "metar" && Pick( 3 ) > 0 ) {
            // the quoted report is split up by the reading of the text
            text += " \"";
            for( auto groups = 1 + Pick( 5 ); groups > 0; --groups ) { text += std::string { kGroups[ Pick( kGroups.size() ) ] } + ( groups > 1 ? " " : "" ); }
            text += "\"";
            continue;
        }
        if( entry == "climate" ) {
            // the weather of a climate has no seed, and the next one without it would draw its own: a draw of the engine, which is not
            // the same on every compiler
            for( auto words = Pick( 2 ); words > 0; --words ) { text += std::string { " " } + kWords[ Pick( kWords.size() ) ]; }
            text += " seed 7";
            continue;
        }
        if( entry == "seed" ) {
            std::array<char const *, 3> const seeds { "7", "9", "123" };
            text += std::string { " " } + seeds[ Pick( 3 ) ];
            continue;
        }
        for( auto words = Pick( 5 ); words > 0; --words ) { text += std::string { " " } + kWords[ Pick( kWords.size() ) ]; }
    }
    return text;
}

struct weather_state {
    std::string text;
    bool taken;
};

// what a weather makes of a text, as a text: its conditions, its target, the snow it lies on and the old global state
template <typename Apply_> weather_state run_text( weather_conditions const &Start, std::string_view const Text, float const Transition, Apply_ const &Apply ) {
    world_weather weather;
    weather.apply( Start, 0.f, true );
    Global.random_engine.seed( 1u );
    Global.AirTemperature = 15.f;
    Global.Overcast = 0.f;
    Global.fFogEnd = 2000.f;
    auto const taken { Apply( weather, Text, Transition ) };
    auto text { std::string { taken ? "taken " : "refused " } };
    text += describe( weather.target() ) + "now\n" + describe( weather.conditions() );
    text += std::format( "snow {} air {} overcast {} fog {}\n", number( weather.snow().depth() ), number( Global.AirTemperature ), number( Global.Overcast ), number( Global.fFogEnd ) );
    return { text, taken };
}

template <typename Pick_> weather_conditions make_start( Pick_ const &Pick ) {
    weather_conditions start;
    if( Pick( 3 ) == 0 ) {
        start.clouds.push_back( cloud_layer { cloud_type::stratus, 0.5f, 400.f, 800.f, 1.f } );
        start.temperature = 12.f;
        start.temperature_min = 8.f;
        start.temperature_max = 16.f;
        start.dew_point = 4.f;
        start.wind_direction = 123.f;
        start.visibility = 7000.f;
        start.seed = 5;
    }
    return start;
}

} // namespace

TEST_CASE( "weather: parse_metar reads generated reports as it did" ) {
    std::mt19937 generator { 20261219u }; // NOSONAR(cpp:S2245) seeded on purpose, the test draws the same inputs every run; nothing secret is drawn
    auto const pick = [ &generator ]( std::size_t const Bound ) { return static_cast<std::size_t>( generator() % static_cast<unsigned>( Bound ) ); };
    std::uint64_t hash { 14695981039346656037ULL };
    std::size_t taken { 0 };
    std::size_t refused { 0 };
    auto const saved { Global.WeatherSceneryModel };
    for( int round = 0; round < 6000; ++round ) {
        std::string report;
        for( auto groups = 1 + pick( 9 ); groups > 0; --groups ) {
            if( false == report.empty() ) { report += ( pick( 12 ) == 0 ? "_" : " " ); }
            report += kGroups[ pick( kGroups.size() ) ];
        }
        auto const start { make_start( pick ) };
        Global.WeatherSceneryModel = ( round % 2 ) == 1;
        auto now { start };
        auto const understood { parse_metar( report, now ) };
        auto const text { std::string { understood ? "taken " : "refused " } + describe( now ) };
        CAPTURE( report );
        hash = fnv( text, hash );
        ( understood ? taken : refused ) += 1;
    }
    Global.WeatherSceneryModel = saved;
    CHECK( taken > 2000 );
    CHECK( refused > 200 );
    CHECK( hash == 11298367638105335101ULL );
}

TEST_CASE( "weather: the hail of a report doesn't make a storm a snowfall" ) {
    auto const falling = []( std::string const &Report ) {
        weather_conditions now;
        CAPTURE( Report );
        REQUIRE( parse_metar( Report, now ) );
        CHECK( now.precipitation_intensity > 0.f );
        return now.precipitation;
    };
    CHECK( falling( "24015KT 3000 +TSRAGR BKN030CB 24/18" ) == precipitation_type::rain );
    CHECK( falling( "24015KT 3000 TSGRRA BKN030CB 24/18" ) == precipitation_type::rain );
    CHECK( falling( "24015KT 3000 SHGS RA BKN030CB 12/08" ) == precipitation_type::rain );
    // alone: by the temperature
    CHECK( falling( "24015KT 3000 TSGR BKN030CB 24/18" ) == precipitation_type::automatic );
    CHECK( falling( "24015KT 3000 PL BKN030 M02/M03" ) == precipitation_type::automatic );
    CHECK( falling( "24015KT 3000 SNPL BKN030 M02/M03" ) == precipitation_type::snow );
    CHECK( falling( "24015KT 3000 GSSN BKN030 M02/M03" ) == precipitation_type::snow );
}

TEST_CASE( "weather: a text of a weather section or a report is applied as it was" ) {
    std::mt19937 generator { 20261220u }; // NOSONAR(cpp:S2245) seeded on purpose, the test draws the same inputs every run; nothing secret is drawn
    auto const pick = [ &generator ]( std::size_t const Bound ) { return static_cast<std::size_t>( generator() % static_cast<unsigned>( Bound ) ); };
    std::uint64_t hash { 14695981039346656037ULL };
    std::size_t taken { 0 };
    std::size_t refused { 0 };
    std::size_t sections { 0 };
    auto const saved { Global.WeatherSceneryModel };
    for( int round = 0; round < 3000; ++round ) {
        std::string text;
        if( pick( 5 ) == 0 ) {
            // a report alone, or a text which is none
            for( auto groups = pick( 6 ); groups > 0; --groups ) {
                text += ( text.empty() ? "" : " " ) + std::string { kGroups[ pick( kGroups.size() ) ] };
            }
        }
        else {
            text = section_text( pick );
            ++sections;
        }
        auto const transition { pick( 3 ) == 0 ? 30.f : 0.f };
        auto const start { make_start( pick ) };
        Global.WeatherSceneryModel = ( round % 2 ) == 1;
        auto const now { run_text( start, text, transition, []( world_weather &Weather, std::string_view const Text, float const Transition ) { return Weather.apply_text( Text, Transition ); } ) };
        CAPTURE( text );
        hash = fnv( now.text, hash );
        ( now.taken ? taken : refused ) += 1;
    }
    Global.WeatherSceneryModel = saved;
    CHECK( sections > 2000 );
    CHECK( taken > 2000 );
    CHECK( refused > 100 );
    CHECK( hash == 2709220458973627305ULL );
}

// the entries which have somewhere to go only when the weather section of a scenery is read: the height of the ground
TEST_CASE( "weather: the weather section of a scenery gives the height of the ground it is counted from" ) {
    auto const ground_of = []( std::string const &Section ) {
        world_weather weather;
        cParser input { Section, cParser::buffer_TEXT };
        weather.deserialize( input );
        weather.init();
        return weather.ground();
    };
    auto const nothing { ground_of( "endweather" ) };
    CHECK( ground_of( "elevation 123.5 endweather" ) == doctest::Approx( 123.5f ) );
    CHECK( ground_of( "visibility 5000 elevation 40 transition 10 endweather" ) == doctest::Approx( 40.f ) );
    // a number which isn't one leaves the ground as it was
    CHECK( ground_of( "elevation high endweather" ) == nothing );
    CHECK( ground_of( "elevation endweather" ) == nothing );
}

// on a curved body the y of the world isn't a height: the ground is the height above the body, of the elevation of the scenery taken
// at its zero, or of the camera less 3 m; on the plane y, as it was
TEST_CASE( "weather: the ground on a curved body is a height above it" ) {
    auto const earth { world_geometry::body::earth() };
    world_geometry::set_current_body( earth );
    auto const zero { world_geometry::to_cartesian( earth, { 0.9075712110370514, 0.3316125578789226, 150.0 } ) };
    world_geometry::set_plan_anchor( zero );
    {
        world_weather weather;
        cParser input { std::string { "elevation 12.5 endweather" }, cParser::buffer_TEXT };
        weather.deserialize( input );
        weather.init();
        CHECK( weather.ground() == doctest::Approx( 162.5f ) );
    }
    {
        world_weather weather;
        cParser input { std::string { "endweather" }, cParser::buffer_TEXT };
        weather.deserialize( input );
        weather.init();
        // 2 km east of the zero, 40 m above the body: the y of the world is millions of metres
        auto const camera { zero + 2000.0 * world_geometry::from_local( zero, glm::dvec3 { -1.0, 0.0, 0.0 } ) };
        auto const above { camera + ( 40.0 - world_geometry::height_above_body( camera ) ) * earth.up( camera ) };
        weather.update( 0.0, above );
        CHECK( weather.ground() == doctest::Approx( 37.f ).epsilon( 1e-4 ) );
    }
    world_geometry::clear_plan_anchor();
    world_geometry::set_current_body( world_geometry::body::plane() );
    world_weather weather;
    cParser input { std::string { "endweather" }, cParser::buffer_TEXT };
    weather.deserialize( input );
    weather.init();
    weather.update( 0.0, glm::dvec3 { 5.0, 123.25, -7.0 } );
    CHECK( weather.ground() == 120.25f );
}
