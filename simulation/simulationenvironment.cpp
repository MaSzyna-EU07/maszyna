/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "simulation/simulationenvironment.h"

#include "simulation/simulationsounds.h"
#include "utilities/globalgraphics.h"
#include "utilities/Timer.h"
#include "world/windgust.h"
#include "world/worldgeometry.h"

namespace simulation {

world_environment Environment;

} // simulation

namespace {

// turbidity of the sky under the given cloud cover
float
turbidity_of( float const Overcast ) {

    if( Overcast <= 0.10 ) { return 3.f; }
    if( Overcast <= 0.20 ) { return 4.f; }
    if( Overcast <= 0.60 ) { return 5.f; }
    if( Overcast <= 0.70 ) { return 6.f; }
    if( Overcast <= 0.80 ) { return 7.f; }
    if( Overcast <= 0.90 ) { return 8.f; }
    return 9.f;
}

// the colour of the light under the clouds: the colour of the sun (a low one golden) goes into the grey of the diffuse light of
// a sky covered over, Overcast as Global.Overcast (past 1 something falls)
glm::vec3 overcast_light_colour( glm::vec3 const &Sun, float const Overcast ) {

    glm::vec3 const diffuse { 0.90f, 0.92f, 0.96f };
    return glm::mix( Sun, diffuse, 0.9f * std::clamp( Overcast, 0.f, 1.f ) );
}

// the share of the light of the sun what falls lets through: half of it in the heaviest
float overcast_light_share( float const Overcast ) {

    return 1.f - 0.5f * std::clamp( Overcast - 1.f, 0.f, 1.f );
}

// the share of the light of the sky under what falls: a third less in the heaviest
float overcast_sky_share( float const Overcast ) {

    return 1.f - 0.35f * std::clamp( Overcast - 1.f, 0.f, 1.f );
}

// Global.FrictionWeatherFactor for the weather as it is
void update_friction_factor( world_weather const &weather ) {

    if( Global.physics_weather.enabled && Global.physics_weather.adhesion ) {
        // the rails in the open as the weather left them, before any wheels go over them (physics/weatherphysics.h): what the
        // ai drivers expect, and the roads get
        auto const factor { weather_physics::adhesion_factor( Global.physics_weather, weather.rails().state(), 0.0, -1.0 ) };
        Global.FrictionWeatherFactor = ( factor > 0.98 ? 1.f : std::clamp( static_cast<float>( factor ), 0.5f, 1.f ) );
    }
    else if( Global.Weather == "rain:" ) {
        Global.FrictionWeatherFactor = 0.85f;
    }
    else {
        Global.FrictionWeatherFactor = Global.Weather == "snow:" ? 0.75f : 1.0f;
    }
}

} // namespace

void
world_environment::on_daylight_change() {

    if( Global.FakeLight ) {
        // for fake daylight enter fixed hour
        time( 10, 30, 0 );
    }
    else {
        // local clock based calculation
        time();
    }
}

// calculates current season of the year based on set simulation date
void
world_environment::compute_season( int const Yearday ) const {

    using dayseasonpair = std::pair<int, std::string>;

    std::vector<dayseasonpair> seasonsequence {
        {  65, "winter:" },
        { 158, "spring:" },
        { 252, "summer:" },
        { 341, "autumn:" },
        { 366, "winter:" } };
    auto const lookup =
        std::ranges::lower_bound(
            seasonsequence,
            std::clamp( Yearday, 1, seasonsequence.back().first ),
            {}, &dayseasonpair::first );
    
    Global.Season = lookup->second;
    if( ( false == Global.WinterTextures ) && ( Global.Season == "winter:" ) ) {
        // no winter textures: the winter is the autumn with the snow on it till the end of January, the spring from February
        Global.Season = ( ( Yearday > 31 ) && ( Yearday <= 65 ) ? "spring:" : "autumn:" );
    }
    // season can affect the weather so if it changes, re-calculate weather as well
    compute_weather();
}

// calculates current weather
void
world_environment::compute_weather() const {

    if( Global.Overcast <= 0.10 ) {
        Global.Weather = "clear:";
    }
    else if( Global.Overcast <= 0.50 ) {
        Global.Weather = "scattered:";
    }
    else if( Global.Overcast <= 0.90 ) {
        Global.Weather = "broken:";
    }
    else if( Global.Overcast <= 1.00 ) {
        Global.Weather = "overcast:";
    }
    // what falls: by the air temperature, by its wet-bulb temperature where the weather describes the moisture of
    // the air, or as a described weather says whatever the temperature
    else if( psychrometry::is_snow( m_weather.falling() ) ) {
        Global.Weather = "snow:";
    }
    else {
        Global.Weather = "rain:";
    }

    Global.fTurbidity = turbidity_of( Global.Overcast );
}

void
world_environment::init() {

    m_sun.init();
    m_moon.init();
    m_stars.init();
    m_clouds.Init();
    // the weather of the scenery, or the one made from its overcast and fog range, before anything reads them
    m_weather.init();
    m_precipitation.init();
    {
        auto const rainsoundoverride { simulation::Sound_overrides().find( "weather.rainsound:" ) };
        m_rainsound.deserialize(
            rainsoundoverride != simulation::Sound_overrides().end() ? rainsoundoverride->second : "rain-sound-loop",
            sound_type::single );
    }
    m_wind = basic_wind{
        static_cast<float>( Random( 0, 360 ) ),
        static_cast<float>( Random( -5, 5 ) ),
        static_cast<float>( Random( -2, 4 ) ),
        static_cast<float>( Random( -1, 1 ) ),
        static_cast<float>( Random( 5, 20 ) ),
        {} };
}

void
world_environment::update() {
    // the clouds move with the wind, a change of the weather goes on; the overcast and fog range follow a described weather
    m_weather.update( Timer::GetDeltaTime(), Global.pCamera.Pos );
    // the sky of a curved body is the one over the camera (sky.cameraplace)
    if( auto const &body { world_geometry::current_body() }; body.curved() && Global.sky_camera_place ) {
        auto const place { world_geometry::to_geodetic( body, Global.pCamera.Pos ) };
        m_sun.set_observer( glm::degrees( place.longitude ), glm::degrees( place.latitude ) );
        m_moon.set_observer( glm::degrees( place.longitude ), glm::degrees( place.latitude ) );
        m_observer_at_camera = true;
    }
    else if( m_observer_at_camera ) {
        // back to the place they're set to at the start
        m_sun.setLocation( 19.00f, 52.00f );
        m_moon.setLocation( 19.00f, 52.00f );
        m_observer_at_camera = false;
    }
    // move celestial bodies...
    m_sun.update();
    m_moon.update();
    // ...determine source of key light and adjust global state accordingly...
    // diffuse (sun) intensity goes down after twilight, and reaches minimum 18 degrees below horizon
    float twilightfactor = std::clamp( -m_sun.getAngle(), 0.0f, 18.0f ) / 18.0f;
    // NOTE: sun light receives extra padding to prevent moon from kicking in too soon
    auto const sunlightlevel = m_sun.getIntensity() + 0.05f * ( 1.f - twilightfactor );
    auto const moonlightlevel = m_moon.getIntensity() * 0.65f * Global.gfx_moonlight; // scaled down by arbitrary factor, it's pretty bright otherwise

    // ...update skydome to match the current sun position as well...
    // twilight factor can be reset later down, so we do it here while it's still reflecting state of the sun
    // turbidity varies from 2-3 during the day based on overcast, 3-4 after sunset to deal with sunlight bleeding too much into the sky from below horizon
    m_skydome.SetTurbidity(
        2.25f
        + std::clamp( Global.Overcast, 0.f, 1.f )
        + std::lerp( 0.f, 1.f, std::clamp( twilightfactor * 1.5f, 0.f, 1.f ) ) );
    m_skydome.SetOvercastFactor( Global.Overcast );
    m_skydome.Update( m_sun.getDirection() );

    float keylightintensity;
    glm::vec3 keylightcolor;
    // light of the night sky the key light gets on top of its own; the moon gives less of it in its thinner phases
    auto lightfloor { 0.05f };
    // slightly cool moonlight, the way the eye sees a moonlit night
    glm::vec3 const moonlightcolor { 0.84f, 0.91f, 1.0f };
    auto const moonlightshare { m_moon.getBrightness() };
    // the light of the sun is gone at the end of the twilight (-18 degrees), the moon's comes in over the next two degrees
    // instead of all at once
    auto const moonfadein { std::clamp( ( -18.f - m_sun.getAngle() ) / 2.f, 0.f, 1.f ) };
    auto moonkeylight { false };
	Global.SunAngle = m_sun.getAngle();
	// Global.DayLight.position and .direction are in the local axes at the camera (x to the west, y up, z to the north), not in
	// the axes of the world: on a curved body the renderers turn them into the world (world_frame). anything else that reads them,
	// a shading of the vehicles or a sound that depends on the sun, turns them the same way
	if (moonlightlevel > sunlightlevel && Global.SunAngle < -18)
	{
        // rare situations when the moon is brighter than the sun, typically at night
        Global.SunAngle = m_moon.getAngle();
        Global.DayLight.position = m_moon.getDirection();
        Global.DayLight.direction = -1.0f * m_moon.getDirection();
        keylightintensity = moonlightlevel;
        m_lightintensity = moonlightlevel;
        // if the moon is up, it overrides the twilight
        twilightfactor = 0.0f;
        lightfloor *= moonlightshare * Global.gfx_moonlight;
        keylightcolor = moonlightcolor * moonfadein;
        moonkeylight = true;
    }
    else {
        // regular situation with sun as the key light
        Global.SunAngle = m_sun.getAngle();
        Global.DayLight.position = m_sun.getDirection();
        Global.DayLight.direction = -1.0f * m_sun.getDirection();
        keylightintensity = sunlightlevel;
        m_lightintensity = 1.0f;
        // include 'golden hour' effect in twilight lighting
        float const duskfactor = 1.25f - std::clamp( Global.SunAngle, 0.0f, 18.0f ) / 18.0f;
		keylightcolor = glm::mix(
            glm::vec3( 1.0f, 0.9490196f, 0.9058824f ), // 255, 242, 231 / 255
            glm::vec3( 0.9215686f, 0.4705882f, 0.1411765f ), // 235, 120, 36 / 255
            duskfactor );
    }
    // ...retrieve current sky colour and brightness...
    auto const skydomecolour = m_skydome.GetAverageColor();
    auto const skydomehsv = colors::RGBtoHSV( skydomecolour );
    // sun strength is reduced by overcast level
    keylightintensity *= 1.0f - std::min(1.f, Global.Overcast) * 0.65f;
    if( m_weather.described_look() ) {
        // under a described weather the light under the clouds is what they let through: grey, without the colour of a low sun,
        // and the precipitation falling through it takes more of it away (a blizzard is dark, a drizzle hardly)
        keylightcolor = overcast_light_colour( keylightcolor, Global.Overcast );
        keylightintensity *= overcast_light_share( Global.Overcast );
    }

    // intensity combines intensity of the sun and the light reflected by the sky dome
    // it'd be more technically correct to have just the intensity of the sun here,
    // but whether it'd _look_ better is something to be tested
    auto const intensity = std::min( 1.15f * ( lightfloor + keylightintensity + skydomehsv.z ), 1.25f )
                         * ( m_weather.described_look() ? overcast_sky_share( Global.Overcast ) : 1.f );
    // the impact of sun component is reduced proportionally to overcast level, as overcast increases role of ambient light
    auto const diffuselevel = std::lerp( keylightintensity, intensity * ( 1.0f - twilightfactor ), 1.0f - std::min( 1.f, Global.Overcast ) * 0.75f );
    // ...update light colours and intensity.
    Global.DayLight.diffuse = glm::vec4( keylightcolor * diffuselevel, Global.DayLight.diffuse.a );
    Global.DayLight.specular = glm::vec4( keylightcolor * diffuselevel * 0.85f, diffuselevel );

    // tonal impact of skydome color is inversely proportional to how high the sun is above the horizon
    // (this is pure conjecture, aimed more to 'look right' than be accurate)
    float const ambienttone = std::clamp( 1.0f - Global.SunAngle / 90.0f, 0.0f, 1.0f );
    float const ambientintensitynightfactor = 1.f - 0.75f * std::clamp( -m_sun.getAngle(), 0.0f, 18.0f ) / 18.0f;
    Global.DayLight.ambient[ 0 ] = std::lerp( skydomehsv.z, skydomecolour.r, ambienttone ) * ambientintensitynightfactor;
    Global.DayLight.ambient[ 1 ] = std::lerp( skydomehsv.z, skydomecolour.g, ambienttone ) * ambientintensitynightfactor;
    Global.DayLight.ambient[ 2 ] = std::lerp( skydomehsv.z, skydomecolour.b, ambienttone ) * ambientintensitynightfactor;
    if( moonkeylight ) {
        // the sky lit by the moon adds its own light, as the sky of the day does to the sunlight
        auto const moonlit { moonlightcolor * ( 0.25f * moonlightlevel * moonfadein ) };
        Global.DayLight.ambient[ 0 ] += moonlit.r;
        Global.DayLight.ambient[ 1 ] += moonlit.g;
        Global.DayLight.ambient[ 2 ] += moonlit.b;
    }

    Global.fLuminance = intensity;

    // update the fog. setting it to match the average colour of the sky dome is cheap
    // but quite effective way to make the distant items blend with background better
    Global.FogColor = m_skydome.GetAverageHorizonColor() * keylightcolor *
	                  std::clamp((float)Global.fLuminance, 0.f, 1.f);
	

    // weather-related simulation factors
    update_friction_factor( m_weather );

    Global.Period = m_sun.getAngle() > -12.0f ? "day:" : "night:";

    if( true == (FreeFlyModeFlag || Global.CabWindowOpen)
     && Global.Weather == "rain:" ) {
        if( m_rainsound.is_combined() ) {
            m_rainsound.pitch( static_cast<float>(Global.Overcast - 1.0) );
        }
        m_rainsound
            .gain( m_rainsound.m_amplitudeoffset + m_rainsound.m_amplitudefactor * 1.f )
            .play( sound_flags::exclusive | sound_flags::looping );
    }
    else {
        m_rainsound.stop();
    }

	StepWind( static_cast<float>( Timer::GetDeltaTime() ) );
}

void
world_environment::StepWind( float const seconds ) {

	update_wind( seconds );
	// the gusts the trees and the grass sway in go with the wind, standing while the simulation does
	gustScroll = wind::Carried( gustScroll, m_wind.vector, seconds );
}

void
world_environment::update_precipitation() {

    m_precipitation.update();
}

void
world_environment::update_moon() {

    m_moon.update( true );
}

std::array<float, 8>
world_environment::wind_state() const {

    return { m_wind.azimuth, m_wind.azimuth_change, m_wind.velocity, m_wind.velocity_change, m_wind.change_time, m_wind.vector.x, m_wind.vector.y, m_wind.vector.z };
}

void
world_environment::wind_state( std::array<float, 8> const &State ) {

    m_wind.azimuth = State[ 0 ];
    m_wind.azimuth_change = State[ 1 ];
    m_wind.velocity = State[ 2 ];
    m_wind.velocity_change = State[ 3 ];
    m_wind.change_time = State[ 4 ];
    m_wind.vector = { State[ 5 ], State[ 6 ], State[ 7 ] };
}

void
world_environment::update_wind( float const timedelta ) {

    if( m_weather.conditions().wind_described ) {
        // the wind the weather describes, with its gusts and lulls
        update_described_wind( timedelta );
        return;
    }

    // the weather gives no wind (docs/weather.md: wind, metar, climate): one drawn, light and turning now and then
    m_wind.change_time -= timedelta;
    if( m_wind.change_time < 0 ) {
        m_wind.change_time = static_cast<float>(Random( 5, 15 ));
        m_wind.velocity_change = static_cast<float>(Random( -0.2, 0.2 ));
        if( Random() < 0.05 ) {
            // changes in wind direction should be less frequent than changes in wind speed
            m_wind.azimuth_change = static_cast<float>(Random( -5, 5 ));
        }
        else {
            // keep direction change periods short, to avoid too drastic changes in direction
            m_wind.azimuth_change = 0.0;
        }
    }
    m_wind.azimuth = clamp_circular( m_wind.azimuth + m_wind.azimuth_change * timedelta );
    // HACK: negative part of range allows for some quiet periods, without active wind
    m_wind.velocity = std::clamp( m_wind.velocity + m_wind.velocity_change * timedelta, -2.f, 4.f );
    // convert to force vector
    auto const polarangle { glm::radians( 90.f ) }; // theta
    auto const azimuthalangle{ glm::radians( m_wind.azimuth ) }; // phi
    // convert spherical coordinates to opengl coordinates
    m_wind.vector =
        std::max( 0.f, m_wind.velocity )
        *  glm::vec3(
            std::sin( polarangle ) * std::sin( azimuthalangle ) * -1,
            std::cos( polarangle ),
            std::sin( polarangle ) * std::cos( azimuthalangle ) );
    m_weather.surface_wind( glm::vec2{ m_wind.vector.x, m_wind.vector.z } );
}

// the wind at the ground a described weather gives: it wanders about the mean speed and direction, every few seconds towards a lull,
// a breeze or, now and then, a gust (half as strong again as the mean where the description gives none)
void
world_environment::update_described_wind( float const Timedelta ) {

    auto const &conditions { m_weather.conditions() };
    auto const mean { conditions.wind_speed };
    auto const gust { std::max( conditions.wind_gust, mean * 1.5f ) };
    // where it blows to, as the azimuth of the wind has it
    auto const heading { conditions.wind_direction + 180.f };

    m_wind.change_time -= Timedelta;
    if( m_wind.change_time < 0 ) {
        m_wind.change_time = static_cast<float>( Random( 3, 9 ) );
        auto const gusting { Random() < 0.25 };
        auto const target { static_cast<float>( gusting ? Random( mean, gust ) : Random( 0.65 * mean, 1.1 * mean ) ) };
        m_wind.velocity_change = ( target - m_wind.velocity ) / static_cast<float>( Random( 1.5, 4.0 ) );
        auto turn { heading + static_cast<float>( Random( -12, 12 ) ) - m_wind.azimuth };
        turn -= 360.f * std::round( turn / 360.f );
        m_wind.azimuth_change = turn / m_wind.change_time;
    }
    m_wind.azimuth = clamp_circular( m_wind.azimuth + m_wind.azimuth_change * Timedelta );
    m_wind.velocity = std::clamp( m_wind.velocity + m_wind.velocity_change * Timedelta, 0.f, std::max( gust, 0.5f ) * 1.1f );
    auto const azimuth { glm::radians( m_wind.azimuth ) };
    m_wind.vector = m_wind.velocity * glm::vec3( -std::sin( azimuth ), 0.f, std::cos( azimuth ) );
    m_weather.surface_wind( glm::vec2{ m_wind.vector.x, m_wind.vector.z } );
}

void
world_environment::time( int const Hour, int const Minute, int const Second ) {

    m_sun.setTime( Hour, Minute, Second );
}

//---------------------------------------------------------------------------
