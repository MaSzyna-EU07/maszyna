/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "world/catenary_arcing.h"
#include "world/Traction.h"
#include "utilities/globalgraphics.h"
#include "utilities/Logs.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <format>
#include <fstream>
#include <map>
#include <random>
#include <sstream>
#include <unordered_map>

namespace catenary_arcing {

namespace {

float constexpr kGravity { 9.81f };

struct pantograph_state {
    TTraction const *span { nullptr };
    std::string power;              // power supply of the span under the strip at the previous step
    double current { 0.0 };         // current at the previous step
    glm::dvec3 point { 0.0 };
    glm::dvec3 velocity { 0.0 };
    // arc which goes on
    float arctime { 0.f };          // how much longer, s
    float arcstrength { 0.f };      // 0-1
    float sparktime { 0.f };        // sparks fly as long as the arc goes on
    float sustain { 0.f };          // continuous weak arc (strong icing), brightness 0-1; set to zero when the strip isn't in contact
    bool touched { false };         // this pantograph was in contact at this step (removal of unused ones)
};

double constexpr kFullIce { 0.004 }; // m, this much is full icing (by eye)

struct arcing_state {
    std::unordered_map<void const *, pantograph_state> pantographs;
    std::vector<arc> arcs;
    std::vector<spark> sparks;
    std::size_t revision { 0 };
    double wireice { -1.0 };        // ice on the wires of the weather of the simulator (wire_ice), m; below zero - unknown
    std::mt19937 random { 0x1907u }; // NOSONAR(cpp:S2245) the sparks of a pantograph, not security
};
arcing_state &
Arcing() {
    static arcing_state instance;
    return instance;
}

float uniform( float const Low, float const High ) {
    return std::uniform_real_distribution<float>( Low, High )( Arcing().random );
}

// colour from the file: #RRGGBB (sRGB) or three numbers 0-1 (sRGB); Linear - changed into linear ones
bool read_color( std::istringstream &Line, glm::vec3 &Color, bool const Linear ) {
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
        if( false == static_cast<bool>( first >> color.r ) || false == static_cast<bool>( Line >> color.g >> color.b ) ) { return false; }
    }
    Color = ( Linear ? glm::pow( glm::max( color, glm::vec3 { 0.f } ), glm::vec3 { 2.2f } ) : color );
    return true;
}

// key -> numbers
using number_map = std::map<std::string, std::pair<float *, int>, std::less<>>;

// numbers of a single key; with wrong ones the former ones remain
bool read_numbers( std::istringstream &Line, std::pair<float *, int> const &Target ) {
    std::array<float, 3> values;
    auto good { true };
    for( int index = 0; index < Target.second; ++index ) { good = good && static_cast<bool>( Line >> values[ index ] ); }
    if( good ) { std::copy_n( values.begin(), Target.second, Target.first ); }
    return good;
}

// colour of the sparks or of the core of the arc: sRGB colour, brightness, alpha
bool read_spark_color( std::string const &Key, std::istringstream &Line, settings &Result ) {
    glm::vec3 color;
    float brightness { 1.f };
    float alpha { 1.f };
    auto const good { read_color( Line, color, false ) && static_cast<bool>( Line >> brightness >> alpha ) };
    auto *target { Key == "core_color" ? &Result.core_color : nullptr };
    if( Key.size() == 13 && Key[ 11 ] == '_' && Key[ 12 ] >= '1' && Key[ 12 ] <= '4' ) { target = &Result.spark_color[ Key[ 12 ] - '1' ]; }
    if( target == nullptr || false == good ) { return false; }
    *target = glm::vec4 { color * brightness, alpha };
    return true;
}

// values of a single key; false when the key is unknown or the values are wrong
bool read_key( std::string const &Key, std::istringstream &Line, number_map const &Numbers, settings &Result ) {
    if( auto const found { Numbers.find( Key ) }; found != Numbers.end() ) { return read_numbers( Line, found->second ); }
    if( Key == "arc_color" ) { return read_color( Line, Result.arc_color[ 0 ], true ) && read_color( Line, Result.arc_color[ 1 ], true ); }
    if( Key.compare( 0, 11, "spark_color" ) == 0 || Key == "core_color" ) { return read_spark_color( Key, Line, Result ); }
    return false;
}

settings load_settings() {
    settings result;
    std::ifstream file { "data/traction_arcing.txt" };
    if( false == file.is_open() ) { return result; }
    number_map numbers {
        { "icing_start", { &result.icing_start, 1 } }, { "icing_peak", { &result.icing_peak, 1 } },
        { "icing_cold_span", { &result.icing_cold_span, 1 } }, { "icing_cold_floor", { &result.icing_cold_floor, 1 } },
        { "icing_fog", { result.icing_fog.data(), 2 } }, { "icing_dry", { &result.icing_dry, 1 } }, { "icing_spread", { result.icing_spread.data(), 2 } },
        { "ice_rate", { &result.ice_rate, 1 } }, { "ice_speed", { &result.ice_speed, 1 } }, { "ice_current", { &result.ice_current, 1 } },
        { "ice_min_speed", { &result.ice_min_speed, 1 } }, { "ice_duration", { result.ice_duration.data(), 2 } },
        { "sustain_from", { &result.sustain_from, 1 } }, { "sustain_level", { &result.sustain_level, 1 } }, { "sustain_sparks", { &result.sustain_sparks, 1 } },
        { "section_current", { &result.section_current, 1 } }, { "section_reference", { &result.section_reference, 1 } },
        { "section_duration", { result.section_duration.data(), 2 } },
        { "release_current", { &result.release_current, 1 } }, { "release_reference", { &result.release_reference, 1 } },
        { "release_duration", { result.release_duration.data(), 2 } },
        { "touch_base", { &result.touch_base, 1 } }, { "touch_filter", { &result.touch_filter, 1 } }, { "touch_ice", { &result.touch_ice, 1 } },
        { "touch_current", { &result.touch_current, 1 } }, { "touch_duration", { result.touch_duration.data(), 2 } },
        { "arc_flicker", { &result.arc_flicker, 1 } }, { "arc_light", { &result.arc_light, 1 } }, { "arc_light_range", { &result.arc_light_range, 1 } },
        { "arc_core_size", { result.arc_core_size.data(), 2 } },
        { "sparks_rate", { result.sparks_rate.data(), 2 } }, { "sparks_spray", { result.sparks_spray.data(), 2 } }, { "sparks_carry", { result.sparks_carry.data(), 2 } },
        { "sparks_life", { result.sparks_life.data(), 3 } }, { "sparks_drag", { &result.sparks_drag, 1 } }, { "sparks_max", { &result.sparks_max, 1 } } };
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
            ErrorLog( std::format( R"(Bad file "data/traction_arcing.txt" (line {}): unknown key or wrong values "{}")", linenumber, text ) );
        }
    }
    return result;
}

// power supply of a span (limit of a section: another power supply)
std::string power_of( TTraction const *Span ) {
    return ( Span != nullptr ? Span->asPowerSupplyName : std::string() );
}

// icing of a span: common by the weather, each span a little different (sheltered, over water, in a cutting) - constant for a span
float span_icing( TTraction const *Span ) {
    auto const base { icing() };
    if( base <= 0.f || Span == nullptr ) { return base; }
    auto const key { static_cast<std::uint32_t>( reinterpret_cast<std::uintptr_t>( Span ) >> 4 ) * 2654435761u };
    auto const &set { parameters() };
    auto const spread { set.icing_spread[ 0 ] + ( set.icing_spread[ 1 ] - set.icing_spread[ 0 ] ) * static_cast<float>( key >> 8 ) / static_cast<float>( 0xffffffu ) };
    return std::clamp( base * spread, 0.f, 1.f );
}

// arc on a pantograph: strength 0-1, duration
void ignite( pantograph_state &State, float const Strength, float const Duration ) {
    State.arcstrength = std::max( State.arcstrength, std::clamp( Strength, 0.f, 1.f ) );
    State.arctime = std::max( State.arctime, Duration );
    State.sparktime = std::max( State.sparktime, Duration );
}

// sparks from the point of contact: they fly at the speed of the vehicle and spread (more backwards and sideways, a little upwards)
void emit( pantograph_state const &State, float const Strength, double const Dt, float const Rate = -1.f ) {
    auto const &set { parameters() };
    auto const scale { std::max( 0.f, Global.CatenaryArcingScale ) };
    auto const rate { ( Rate >= 0.f ? Rate : set.sparks_rate[ 0 ] + set.sparks_rate[ 1 ] * Strength ) * scale };   // sparks per second
    auto const limit { static_cast<std::size_t>( std::max( 10.f, set.sparks_max ) ) };
    auto count { static_cast<int>( rate * static_cast<float>( Dt ) ) };
    if( uniform( 0.f, 1.f ) < rate * static_cast<float>( Dt ) - static_cast<float>( count ) ) { ++count; }
    for( int index = 0; index < count; ++index ) {
        if( Arcing().sparks.size() >= limit ) { Arcing().sparks.erase( Arcing().sparks.begin(), Arcing().sparks.begin() + static_cast<std::ptrdiff_t>( limit / 10 ) ); }
        spark item;
        item.previous = State.point + glm::dvec3 { uniform( -0.05f, 0.05f ), uniform( -0.02f, 0.02f ), uniform( -0.05f, 0.05f ) };
        item.position = item.previous;
        auto const spray { set.sparks_spray[ 0 ] + set.sparks_spray[ 1 ] * Strength };
        item.velocity = glm::vec3 { State.velocity } * uniform( set.sparks_carry[ 0 ], std::max( set.sparks_carry[ 0 ], set.sparks_carry[ 1 ] ) )
            + glm::vec3 { uniform( -spray, spray ), uniform( -0.3f * spray, 0.8f * spray ), uniform( -spray, spray ) };
        item.life = uniform( set.sparks_life[ 0 ], std::max( set.sparks_life[ 0 ], set.sparks_life[ 1 ] + set.sparks_life[ 2 ] * Strength ) );
        item.heat = uniform( 0.7f, 1.f );
        Arcing().sparks.push_back( item );
    }
}

} // namespace

settings const &parameters() {
    static settings const loaded { load_settings() };
    return loaded;
}

float icing() {
    if( false == Global.CatenaryArcing ) { return 0.f; }
    if( Arcing().wireice >= 0.0 ) { return static_cast<float>( std::min( 1.0, Arcing().wireice / kFullIce ) ); }
    auto const &set { parameters() };
    auto const temperature { Global.AirTemperature };
    // rime and glaze: from icing_start down, the most at icing_peak, in hard frost the air is dry and there is less deposit
    float frost { 0.f };
    if( temperature < set.icing_start ) {
        frost = ( temperature > set.icing_peak ?
            ( set.icing_start - temperature ) / std::max( 0.1f, set.icing_start - set.icing_peak ) :
            std::max( set.icing_cold_floor, 1.f - ( set.icing_peak - temperature ) / std::max( 0.1f, set.icing_cold_span ) ) );
    }
    if( frost <= 0.f ) { return 0.f; }
    // moisture: fog, precipitation (overcast over 1); dry - frost alone gives little
    auto const fog { std::clamp( ( set.icing_fog[ 0 ] - Global.fFogEnd ) / std::max( 1.f, set.icing_fog[ 0 ] - set.icing_fog[ 1 ] ), 0.f, 1.f ) };
    auto const precipitation { std::clamp( Global.Overcast - 1.f, 0.f, 1.f ) };
    auto const moisture { std::clamp( set.icing_dry + ( 1.f - set.icing_dry ) * std::max( fog, precipitation ), 0.f, 1.f ) };
    return std::clamp( frost * moisture, 0.f, 1.f );
}

void wire_ice( double const Thickness ) { Arcing().wireice = Thickness; }

double touch_strength( bool const Filter, double const Current ) {
    auto const &set { parameters() };
    return set.touch_base + ( Filter ? set.touch_filter : 0.f ) + set.touch_ice * icing() + std::min( 0.4, std::abs( Current ) / std::max( 1.f, set.touch_current ) );
}

float contact( void const *Key, glm::dvec3 const &Point, glm::dvec3 const &Velocity, double const Current, TTraction const *Span, double const Dt ) {
    if( false == Global.CatenaryArcing || Key == nullptr || Dt <= 0.0 ) { return 0.f; }
    auto &state { Arcing().pantographs[ Key ] };
    // speed from the way of the point of contact (the given one is used when the pantograph is new or has jumped - teleport, new vehicle)
    auto velocity { Velocity };
    if( state.touched || state.span != nullptr ) {
        auto const moved { ( Point - state.point ) / Dt };
        if( glm::length( moved ) < 150.0 ) { velocity = glm::mix( state.velocity, moved, 0.3 ); }
    }
    state.point = Point;
    state.velocity = velocity;
    state.touched = true;
    auto const current { std::abs( Current ) };
    auto const speed { static_cast<float>( glm::length( velocity ) ) };
    auto const &set { parameters() };
    float started { 0.f };
    // passing onto a span of another section with a current: the strip joins or parts the sections (section insulator, insulated overlap)
    auto const power { power_of( Span ) };
    if( Span != state.span ) {
        if( state.span != nullptr && Span != nullptr && false == state.power.empty() && false == power.empty() && power != state.power && current > set.section_current ) {
            auto const strength { std::clamp( static_cast<float>( current / std::max( 1.f, set.section_reference ) ), 0.2f, 1.f ) };
            ignite( state, strength, uniform( set.section_duration[ 0 ], std::max( set.section_duration[ 0 ], set.section_duration[ 1 ] ) ) );
            started = std::max( started, strength );
        }
        state.span = Span;
        state.power = power;
    }
    // iced wire: the strip bounces off the ice every moment. The frequency rises with the speed and the current (with the current
    // of the auxiliaries alone the flashes are weak and rare); at a standstill the strip doesn't rub, so there is no arcing
    auto const ice { span_icing( Span ) };
    // strong icing: a continuous weak arc (it rises from sustain_from to full icing, with the current and the speed)
    state.sustain = 0.f;
    if( ice > set.sustain_from && speed > set.ice_min_speed && current > 5.0 ) {
        auto const level { ( ice - set.sustain_from ) / std::max( 0.01f, 1.f - set.sustain_from ) };
        auto const load { std::clamp( static_cast<float>( current / std::max( 1.f, set.ice_current ) ), 0.1f, 1.f ) };
        auto const pace { std::clamp( speed / std::max( 1.f, set.ice_speed ), 0.2f, 1.f ) };
        state.sustain = std::clamp( level * std::sqrt( load * pace ), 0.f, 1.f );
    }
    if( ice > 0.f && speed > set.ice_min_speed ) {
        auto const load { std::clamp( static_cast<float>( current / std::max( 1.f, set.ice_current ) ), 0.05f, 1.5f ) };
        auto const pace { std::clamp( speed / std::max( 1.f, set.ice_speed ), 0.f, 1.6f ) };
        auto const rate { set.ice_rate * ice * pace * std::sqrt( load ) * std::max( 0.f, Global.CatenaryArcingScale ) };   // arcs per second
        if( uniform( 0.f, 1.f ) < 1.f - std::exp( -rate * static_cast<float>( Dt ) ) ) {
            auto const strength { std::clamp( uniform( 0.2f, 1.f ) * std::sqrt( load ) * ( 0.5f + 0.5f * ice ), 0.05f, 1.f ) };
            ignite( state, strength, uniform( set.ice_duration[ 0 ], std::max( set.ice_duration[ 0 ], set.ice_duration[ 1 ] ) ) * ( 0.5f + strength ) );
            started = std::max( started, strength );
        }
    }
    state.current = current;
    return started;
}

float touch( void const *Key, glm::dvec3 const &Point, double const Strength ) {
    if( false == Global.CatenaryArcing || Key == nullptr || Strength <= 0.0 ) { return 0.f; }
    auto &state { Arcing().pantographs[ Key ] };
    state.point = Point;
    state.touched = true;
    auto const strength { std::clamp( static_cast<float>( Strength ), 0.f, 1.f ) };
    auto const &set { parameters() };
    ignite( state, strength, uniform( set.touch_duration[ 0 ], std::max( set.touch_duration[ 0 ], set.touch_duration[ 1 ] ) ) + 0.08f * strength );
    return strength;
}

float release( void const *Key, glm::dvec3 const &Point, glm::dvec3 const &Velocity, double const Current ) {
    if( false == Global.CatenaryArcing || Key == nullptr ) { return 0.f; }
    auto &state { Arcing().pantographs[ Key ] };
    state.point = Point;
    if( glm::length( Velocity ) > 0.0 ) { state.velocity = Velocity; }
    state.span = nullptr;
    state.power.clear();
    auto const current { std::max( std::abs( Current ), state.current ) };
    state.current = 0.0;
    auto const &set { parameters() };
    if( current < set.release_current ) { return 0.f; }
    // breaking away under load: the arc is drawn after the strip until it breaks
    auto const strength { std::clamp( static_cast<float>( current / std::max( 1.f, set.release_reference ) ), 0.25f, 1.f ) };
    ignite( state, strength, set.release_duration[ 0 ] + set.release_duration[ 1 ] * strength );
    return strength;
}

namespace {

// arc which goes on on a pantograph; Sustained - strength of the continuous weak arc
void burn( pantograph_state &state, float const sustained, double const Dt ) {
    auto const &set { parameters() };
    // the arc flickers: its brightness jumps from step to step
    auto const flicker { uniform( std::clamp( set.arc_flicker, 0.f, 1.f ), 1.f ) };
    arc item;
    item.position = state.point;
    item.intensity = std::max( state.arctime > 0.f ? state.arcstrength * flicker : 0.f, sustained * uniform( 0.2f, 1.f ) );
    // arc from blue to blue-white (Jan, 2026-10-30: more blue), each step another shade of the range
    item.color = glm::mix( set.arc_color[ 0 ], set.arc_color[ 1 ], uniform( 0.f, 1.f ) );
    Arcing().arcs.push_back( item );
    if( state.arctime > 0.f ) { emit( state, state.arcstrength, Dt ); }
    if( sustained > 0.f ) { emit( state, sustained, Dt, set.sustain_sparks * state.sustain ); }
    auto const dt { static_cast<float>( Dt ) };
    state.arctime -= dt;
    state.sparktime -= dt;
    if( state.arctime <= 0.f ) { state.arcstrength = 0.f; }
}

void update_pantographs( double const Dt ) {
    auto const &set { parameters() };
    for( auto entry { Arcing().pantographs.begin() }; entry != Arcing().pantographs.end(); ) {
        auto &state { entry->second };
        // continuous arc with strong icing: weak, flickers more than the flashes, throws a few sparks; lasts as long as the strip is in contact
        auto const sustained { state.touched ? state.sustain * std::clamp( set.sustain_level, 0.f, 1.f ) : 0.f };
        if( false == state.touched ) { state.sustain = 0.f; }
        if( state.arctime > 0.f || sustained > 0.f ) { burn( state, sustained, Dt ); }
        // pantograph which nobody has touched for long (vehicle removed): forgotten when nothing goes on on it any more
        if( false == state.touched && state.arctime <= 0.f ) { entry = Arcing().pantographs.erase( entry ); continue; }
        state.touched = false;
        ++entry;
    }
}

void update_sparks( float const dt ) {
    auto const &set { parameters() };
    for( auto &item : Arcing().sparks ) {
        item.previous = item.position;
        item.velocity += ( -set.sparks_drag * item.velocity + glm::vec3 { 0.f, -kGravity, 0.f } ) * dt;
        item.position += glm::dvec3 { item.velocity * dt };
        item.age += dt;
        item.heat = std::max( 0.f, item.heat - dt / std::max( item.life, 0.05f ) );
    }
    std::erase_if( Arcing().sparks, []( spark const &Item ) { return Item.age >= Item.life; } );
}

} // namespace

void update( double const Dt ) {
    Arcing().arcs.clear();
    if( Dt > 0.0 ) {
        update_pantographs( Dt );
        update_sparks( static_cast<float>( Dt ) );
    }
    ++Arcing().revision;
}

std::vector<arc> const &arcs() { return Arcing().arcs; }
std::vector<spark> const &sparks() { return Arcing().sparks; }
std::size_t revision() { return Arcing().revision; }

void clear() {
    Arcing().pantographs.clear();
    Arcing().arcs.clear();
    Arcing().sparks.clear();
    ++Arcing().revision;
}

} // namespace catenary_arcing
