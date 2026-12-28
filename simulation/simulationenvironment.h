/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include "environment/sky.h"
#include "environment/sun.h"
#include "environment/moon.h"
#include "environment/stars.h"
#include "environment/skydome.h"
#include "environment/weather.h"
#include "rendering/precipitation.h"
#include "audio/sound.h"

#include <array>

class opengl46_renderer;

// wrapper for environment elements -- sky, sun, stars, clouds etc
class world_environment {

    friend opengl46_renderer;

public:
// methods
    void init();
    void update();
    void update_precipitation();
    void update_moon();
    void time( int const Hour = -1, int const Minute = -1, int const Second = -1 );
    // switches between static and dynamic daylight calculation
    void on_daylight_change();
    // has the sun and the moon go by the time zone of the clock, once its date was changed (scenario_time::restore())
    void take_time_zone() {
        m_sun.init_time_zone();
        m_moon.init_time_zone(); }
    // calculates current season of the year based on set simulation date
	void compute_season( int const Yearday ) const;
    // calculates current weather
	void compute_weather() const;
    // data access
    inline auto const &
        sun() const {
            return m_sun; }
    inline auto const &
        moon() const {
            return m_moon; }
    inline auto const &
        light_intensity() const {
            return m_lightintensity; }
    inline auto const &
        skydome() const {
            return m_skydome; }
    inline auto &
        skydome() {
            return m_skydome; }
    inline auto const &
        precipitation() const {
            return m_precipitation; }
    inline auto const &
        wind() const {
            return m_wind.vector; }
    // the wind and its gusts moved on by so many seconds of the simulation: by update() each frame, and by the self-test of the
    // editor (simtime), where the simulation time stands
    void StepWind( float seconds );
    // how far the wind has carried the gusts the trees and the grass sway in (wind::Carried(), gfx.wind.gusts)
    inline auto const &
        GustScroll() const {
            return gustScroll; }
    inline auto const &
        wind_azimuth() const {
            return m_wind.azimuth; }
    // the wind as it blows and as it is about to change, for a snapshot of the simulation, which puts it back:
    // azimuth and its change, velocity and its change, the time to the next change, the vector
    std::array<float, 8>
        wind_state() const;
    void
        wind_state( std::array<float, 8> const &State );
    // clouds, fog and precipitation of the scenery, see environment/weather.h
    inline auto const &
        weather() const {
            return m_weather; }
    inline auto &
        weather() {
            return m_weather; }

private:
// types
    struct basic_wind {
        // internal state data
        float azimuth;
        float azimuth_change;
        float velocity;
        float velocity_change;
        float change_time;
        // output
        glm::vec3 vector;
    };
// methods
    void update_wind( float timedelta );
    void update_described_wind( float const Timedelta );
// members
    CSkyDome m_skydome;
    cStars m_stars;
    cSun m_sun;
    cMoon m_moon;
    // the sun and the moon are worked out for the place of the camera on a curved body (sky.cameraplace)
    bool m_observer_at_camera { false };
    float m_lightintensity { 1.f };
    TSky m_clouds;
    basic_precipitation m_precipitation;
    sound_source m_rainsound { sound_placement::external, -1 };
    basic_wind m_wind;
    glm::dvec2 gustScroll { 0.0 };
    world_weather m_weather;
};

namespace simulation {

extern world_environment Environment;

} // simulation

//---------------------------------------------------------------------------
