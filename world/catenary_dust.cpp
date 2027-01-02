/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/
#include "stdafx.h"
#include "world/catenary_dust.h"
#include "gl/ubo.h"
#include "utilities/Logs.h"
#include "utilities/globalgraphics.h"
#include <algorithm>
#include <cmath>
#include <format>
#include <fstream>
#include <locale>
#include <map>
#include <sstream>
#include <string>
#include <vector>

namespace catenary_dust {

namespace {

// colour from the file: #RRGGBB or three numbers 0-1, both sRGB; changed into a linear one
bool read_color( std::istringstream &Line, glm::vec3 &Color ) {
    std::string word;
    if( false == static_cast<bool>( Line >> word ) ) { return false; }
    glm::vec3 color;
    if( word[ 0 ] == '#' && word.size() == 7 ) {
        unsigned int value { 0 };
        if( std::istringstream hex { word.substr( 1 ) }; false == static_cast<bool>( hex >> std::hex >> value ) ) { return false; }
        color = glm::vec3 { ( value >> 16 ) & 0xff, ( value >> 8 ) & 0xff, value & 0xff } / 255.f;
    }
    else {
        std::istringstream first { word };
        first.imbue( std::locale::classic() );
        if( false == static_cast<bool>( first >> color.r ) || false == static_cast<bool>( Line >> color.g >> color.b ) ) { return false; }
    }
    Color = glm::pow( glm::clamp( color, glm::vec3 { 0.f }, glm::vec3 { 1.f } ), glm::vec3 { 2.2f } );
    return true;
}

// profile: height amount, height amount ... - from 2 to kProfilePoints pairs, the heights rising
bool read_profile( std::istringstream &Line, settings &Result ) {
    std::vector<glm::vec2> points;
    glm::vec2 point;
    while( Line >> point.x ) {
        if( false == static_cast<bool>( Line >> point.y ) ) { return false; }
        points.push_back( point );
    }
    if( points.size() < 2 || points.size() > static_cast<std::size_t>( kProfilePoints )
        || false == std::ranges::is_sorted( points, []( glm::vec2 const &Left, glm::vec2 const &Right ) { return Left.x < Right.x; } ) ) { return false; }
    // the missing points as the last one: the profile in the shader always has kProfilePoints points
    for( int index = 0; index < kProfilePoints; ++index ) {
        Result.profile[ index ] = points[ std::min<std::size_t>( index, points.size() - 1 ) ];
    }
    return true;
}

// values of a single key; false when the key is unknown or the values are wrong
bool read_key( std::string const &Key, std::istringstream &Line, std::map<std::string, float *, std::less<>> const &Numbers, settings &Result ) {
    if( auto const found { Numbers.find( Key ) }; found != Numbers.end() ) {
        float value;
        if( false == static_cast<bool>( Line >> value ) ) { return false; }
        *found->second = value;
        return true;
    }
    if( Key == "color" ) { return read_color( Line, Result.color ); }
    if( Key == "snow_color" ) { return read_color( Line, Result.snow_color ); }
    return Key == "profile" && read_profile( Line, Result );
}

settings load_settings() {
    settings result;
    std::string const filename { "data/traction_dust.txt" };
    std::ifstream file { filename };
    if( false == file.is_open() ) { return result; }
    std::map<std::string, float *, std::less<>> numbers {
        { "strength", &result.strength }, { "side", &result.side }, { "bottom", &result.bottom }, { "contrast", &result.contrast },
        { "gloss", &result.gloss }, { "metal", &result.metal }, { "reflection", &result.reflection }, { "no_rail", &result.no_rail },
        { "snow_strength", &result.snow_strength }, { "snow_top", &result.snow_top }, { "snow_side", &result.snow_side },
        { "snow_lee", &result.snow_lee }, { "snow_contrast", &result.snow_contrast }, { "snow_gloss", &result.snow_gloss },
        { "snow_metal", &result.snow_metal }, { "snow_reflection", &result.snow_reflection }, { "snow_region", &result.snow_region } };
    std::string text;
    int linenumber { 0 };
    while( std::getline( file, text ) ) {
        ++linenumber;
        if( auto const comment { text.find( "//" ) }; comment != std::string::npos ) { text.erase( comment ); }
        std::istringstream line { text };
        line.imbue( std::locale::classic() );
        std::string key;
        if( false == static_cast<bool>( line >> key ) ) { continue; }
        if( false == read_key( key, line, numbers, result ) ) {
            ErrorLog( std::format( R"(Bad file "{}" (line {}): unknown key or wrong values "{}")", filename, linenumber, text ) );
        }
    }
    return result;
}

} // namespace

settings const &parameters() {
    static settings const loaded { load_settings() };
    return loaded;
}

void setup_scene( gl::scene_ubs &Scene, glm::dvec3 const &Camera ) {
    auto const &set { parameters() };
    auto const wrap = []( double const Value ) {
        auto result { std::fmod( Value, kPeriod ) };
        if( result < 0.0 ) { result += kPeriod; }
        return static_cast<float>( result );
    };
    Scene.dust_origin = glm::vec4 { wrap( Camera.x ), wrap( Camera.y ), wrap( Camera.z ), ( set.strength > 0.f ? 1.f : 0.f ) };
    Scene.dust_color = glm::vec4 { set.color, set.strength };
    Scene.dust_params = glm::vec4 { set.side, set.bottom, set.contrast, set.no_rail };
    Scene.dust_params2 = glm::vec4 { set.gloss, set.metal, set.reflection, 0.f };
    for( int index = 0; index < kProfilePoints / 2; ++index ) {
        Scene.dust_profile[ index ] = glm::vec4 { set.profile[ 2 * index ], set.profile[ 2 * index + 1 ] };
    }
    // snow: with dust_origin.w = 0 (dust off) the shader puts nothing on anyway - the snow sits in the same pass
    Scene.snow_color = glm::vec4 { set.snow_color, snowing() ? set.snow_strength : 0.f };
    Scene.snow_params = glm::vec4 { set.snow_top, set.snow_side, set.snow_lee, set.snow_contrast };
    Scene.snow_params2 = glm::vec4 { set.snow_gloss, set.snow_metal, set.snow_reflection, std::max( set.snow_region, 50.f ) };
    // the dust is off and there is snow: the shader has to compute (with dust_color.a = 0 there won't be dust, but there will be snow)
    if( Scene.snow_color.w > 0.f ) { Scene.dust_origin.w = 1.f; }
}

bool snowing() {
    return Global.gfx_catenary_snow && Global.SeasonShown() == "winter:" && parameters().snow_strength > 0.f;
}

} // namespace catenary_dust
