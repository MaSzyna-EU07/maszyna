/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the weather a vehicle runs in: the snow lying on the track before it, the rails as the weather left them, what falls on it, the
// wind, and the ice on the wires breaking the contact of its pantographs (physics.snow, physics.weather.*)

#include "stdafx.h"
#include "vehicle/DynObj.h"
#include "physics/vehicle.h"
#include "simulation/simulation.h"
#include "simulation/simulationenvironment.h"
#include "utilities/globalgraphics.h"
#include "world/Track.h"
#include "world/worldgeometry.h"
#include "environment/psychrometry.h"
#include "environment/snowcover.h"
#include "utilities/utilities.h"
#include "vehicle/snowwake.h"
#include "vehicle/wheelreach.h"
#include "vehicle/wheelsweep.h"
#include "rendering/particles.h"

#include <algorithm>
#include <cmath>
#include <utility>

void TDynamicObject::meet_snow() {

    for( auto const &[ follower, met ] : { std::pair{ &Axle0, &m_axlesnow[ 0 ] }, std::pair{ &Axle1, &m_axlesnow[ 1 ] } } ) {
        auto const *track { follower->GetTrack() };
        // the tracks of the trains; the roads keep their snow as they are, and none lies in a tunnel
        if( ( false == Global.physics_snow ) || ( track == nullptr ) || ( ( track->iCategoryFlag & 1 ) == 0 ) || ( track->eEnvironment == e_tunnel ) ) {
            met->Clear();
            continue;
        }
        met->Meet( track, follower->GetTranslation(), track->Length(), [ track ]( double const Distance ) { return track->snow_at( Distance, 0.0 ); } );
    }
}

void TDynamicObject::snow_on_track( TTrackParam &Track ) {

    Track.snow = 0.0;
    Track.snow_density = 0.0;
    m_snowlifted = 0.0;
    m_snowthrown = 0.f;
    // what holds the vehicle back is the snow its leading axle meets: the other one goes where that one cleared the track
    m_snowahead = std::max( m_axlesnow[ 0 ].Snow(), m_axlesnow[ 1 ].Snow() );
    if( false == Global.physics_snow ) { return; }
    Track.snow = m_snowahead;
    auto const moving { std::abs( physics->V() ) > 0.05 };
    for( auto const *axle : { &Axle0, &Axle1 } ) {
        auto *track { axle->GetTrack() };
        // the tracks of the trains; the roads keep their snow as they are
        if( ( track == nullptr ) || ( ( track->iCategoryFlag & 1 ) == 0 ) ) { continue; }
        if( moving ) {
            track->snow_cleared( axle->GetTranslation() );
        }
    }
    if( Track.snow > 0.0 ) {
        Track.snow_density = simulation::Environment.weather().snow().density();
    }
    // what it throws up: the vehicles behind the first one go over the track it cleared, and still lift the snow beside it. none
    // lies beside a track in a tunnel
    auto const &snow { simulation::Environment.weather().snow() };
    auto const tunnel { ( MyTrack != nullptr ) && ( MyTrack->eEnvironment == e_tunnel ) };
    m_snowlifted = snow_wake::Lifted( m_snowahead, tunnel ? 0.0 : static_cast<double>( snow.depth() ) );
    m_snowthrown = snow_wake::Strength( { physics->V(), m_snowlifted, snow.fresh(), snow.wetness() } );
    // the first time it goes through snow which can fly up, it joins the vehicles throwing up a cloud: it stirs the haze of the
    // snow over its track, and while it's among the nearest to the camera within the reach of the particles of its cloud, it's
    // lent a source of them, all along it a little over the heads of the rails (particle_manager::update())
    if( auto const level { SnowWakeLevel() }; moving && ( false == m_snowwake ) && ( m_snowlifted > 0.02 ) && ( level > snow_wake::LEVEL_NONE ) ) {
        m_snowwake = true;
        simulation::particles().insert_snow_wake( this, { 0.0, 0.25, 0.0 }, static_cast<float>( std::max( physics->Dim.L - 1.0, 1.0 ) ), level );
    }
}

void TDynamicObject::clear_drawn_snow( double const Distance ) {

    // the test mode draws nothing. with gfx.snow put on in the game, the tracks are cleared by the vehicles going over them from then on
    auto const snow { Global.physics_snow && ( Global.gfx_snow != 0 ) };
    // the ground over the rails of a sunk track goes the same way
    if( ( false == snow && false == TTrack::any_coverable() ) || Global.test.enabled || ( Distance == 0.0 ) || physics->OffTrack.active() ) { return; }
    WheelBase const base { physics->BDist(), physics->ADist(), physics->Dim.L, physics->AxleArangement.find_first_of( "C3" ) != std::string::npos };
    ListedWheels ahead;
    ListedWheels behind;
    for( auto const &axle : m_axlesounds ) {
        ( axle.offset >= 0.0 ? ahead : behind ).Add( std::abs( axle.offset ) );
    }
    m_wheelprobe.MakeProbe( this, &m_wheelpassages );
    for( auto const &[ axle, wheels ] : { std::pair { &Axle0, &ahead }, std::pair { &Axle1, &behind } } ) {
        // the tracks of the trains; the roads keep their snow as they are
        if( auto const *track { axle->GetTrack() }; ( track == nullptr ) || ( ( track->iCategoryFlag & 1 ) == 0 ) ) { continue; }
        m_wheelpassages.clear();
        SweepWheels( *axle, m_wheelprobe, WheelReach( base, *wheels ), Distance );
        for( auto const &passage : m_wheelpassages ) {
            if( snow ) { passage.track->snow_driven( passage.from, passage.to ); }
            passage.track->uncover( passage.from, passage.to );
        }
    }
}

void TDynamicObject::stir_snow_haze( snow_wake::Haze &Into, double const Timedelta ) const {

    if( ( false == bEnabled ) || ( m_snowthrown <= 0.f ) ) { return; }
    auto const front { VectorFront() };
    auto const speed { physics->V() };
    snow_wake::Stir stir;
    stir.velocity = glm::vec3{ front * speed };
    stir.way = static_cast<float>( std::abs( speed ) * Timedelta );
    stir.seconds = static_cast<float>( Timedelta );
    stir.strength = m_snowthrown;
    // a vehicle without its size in the .fiz is taken for a car
    stir.height = ( physics->Dim.H > 0.0 ? static_cast<float>( physics->Dim.H ) : 4.f );
    stir.width = ( physics->Dim.W > 0.0 ? static_cast<float>( physics->Dim.W ) : 3.f );
    stir.pass = Into.BeginPass();
    // a place every spacing of the slices
    auto const length { std::max( physics->Dim.L, 1.0 ) };
    auto const places { std::max( static_cast<int>( std::ceil( length / snow_wake::Haze::SPACING ) ) + 1, 2 ) };
    for( int place = 0; place < places; ++place ) {
        stir.place = vPosition + front * ( length * ( static_cast<double>( place ) / ( places - 1 ) - 0.5 ) );
        Into.Stir( stir );
    }
}

void TDynamicObject::rails_on_track( TTrackParam &Track ) {

    Track.friction_dry = MyTrack->Friction() * Global.fFriction;
    auto const &settings { Global.physics_weather };
    if( ( false == settings.enabled ) || ( false == settings.adhesion ) || ( ( MyTrack->iCategoryFlag & 1 ) == 0 ) ) {
        // as before: the weather name takes a share off, the roads always so. worked out in float, as it always was
        // (weather_physics::plain_friction()): the product finished in double differs in its last bits, and a run in the rain
        // or the snow would part from the one before the weather came into the physics
        Track.friction = weather_physics::plain_friction( MyTrack->Friction(), Global.fFriction, Global.FrictionWeatherFactor );
        return;
    }
    auto const &rails { simulation::Environment.weather().rails().state() };
    auto factor { 1.0 };
    for( auto const &[ axle, met ] : { std::pair{ &Axle0, &m_axlesnow[ 0 ] }, std::pair{ &Axle1, &m_axlesnow[ 1 ] } } ) {
        auto const *track { axle->GetTrack() };
        if( ( track == nullptr ) || ( ( track->iCategoryFlag & 1 ) == 0 ) ) { continue; }
        auto const distance { axle->GetTranslation() };
        // a tunnel keeps its rails dry and clean
        auto const open { track->eEnvironment != e_tunnel };
        // the worse of the two: the leading axle, on the rail no wheels went over lately
        factor = std::min(
            factor,
            weather_physics::adhesion_factor( settings, open ? rails : weather_physics::railhead{}, met->Snow(), track->since_wheels( distance ) ) );
    }
    Track.friction = Track.friction_dry * factor;
    if( std::abs( physics->V() ) > 0.05 ) {
        for( auto const *axle : { &Axle0, &Axle1 } ) {
            if( auto *track { axle->GetTrack() }; ( track != nullptr ) && ( ( track->iCategoryFlag & 1 ) != 0 ) ) {
                track->wheels_passed( axle->GetTranslation() );
            }
        }
    }
}

void TDynamicObject::weather_on_vehicle( TTrackParam const &Track ) {

    physics->SetRunningWeather( weather_around( Track ) );
}

TWeatherParam TDynamicObject::weather_around( TTrackParam const &Track ) const {

    TWeatherParam weather;
    weather.temperature = Global.AirTemperature;
    weather.air_density = weather_physics::air_density( weather.temperature );
    if( false == Global.physics_weather.enabled ) { return weather; }
    // in a tunnel no rain, no snow and no wind
    if( MyTrack->eEnvironment == e_tunnel ) { return weather; }
    // what falls, as the renderers draw it and the snow cover and the rails take it (world_weather::surface_weather())
    auto const &environment { simulation::Environment.weather() };
    auto const intensity { static_cast<double>( std::clamp( Global.Overcast - 1.f, 0.f, 1.f ) ) };
    auto const snowing { psychrometry::is_snow( environment.falling() ) };
    weather.rain = ( snowing ? 0.0 : intensity );
    // the snow around the running gear: falling, blown along the ground, thrown up from the track
    auto const lying { std::clamp( Track.snow / 0.05, 0.0, 1.0 ) };
    weather.snow = std::max( { ( snowing ? intensity : 0.0 ), static_cast<double>( environment.snow().blowing() ), lying } );
    // the wind of the simulation, the one the rain on the windscreens and the particles drift with; it is in the local axes of the body,
    // so the front is taken in them too
    auto const wind { simulation::Environment.wind() };
    auto const front3 { world_geometry::to_local( GetPosition(), VectorFront() ) };
    glm::dvec2 front { front3.x, front3.z };
    if( auto const length { glm::length( front ) }; length > 1e-3 ) {
        front /= length;
        glm::dvec2 const air { wind.x, wind.z };
        weather.wind_along = glm::dot( air, front );
        weather.wind_across = std::abs( air.x * front.y - air.y * front.x );
    }
    return weather;
}

bool TDynamicObject::wire_ice_break( TAnimPant &Pantograph, int const Index, int const Activepantographs, double const Current, double const Deltatime ) {

    auto const &settings { Global.physics_weather };
    if( ( false == settings.enabled ) || ( false == settings.pantographs )
     || ( Pantograph.hvPowerWire == nullptr ) || ( MyTrack->eEnvironment == e_tunnel ) ) {
        Pantograph.contact_break = 0.0;
        Pantograph.arc = 0.f;
        return false;
    }
    if( Pantograph.contact_break > 0.0 ) {
        Pantograph.contact_break -= Deltatime;
        if( Pantograph.contact_break <= 0.0 ) {
            Pantograph.arc = 0.f;
        }
        else if( Pantograph.arc > 0.f ) {
            // the arc goes with the pantograph
            Pantograph.arc_position = pantograph_head( Pantograph );
        }
        return true;
    }
    auto const &snow { simulation::Environment.weather().snow() };
    using kind = snow_cover::ice_kind;
    auto const ice {
        weather_physics::contact_ice(
            settings, snow.wire_ice( kind::glaze ), snow.wire_ice( kind::rime_hard ), snow.wire_ice( kind::rime_soft ), snow.wire_ice( kind::wet_snow ) ) };
    // the first pantograph on the wire in the direction of the travel scrapes the ice off for the ones behind it
    auto const leading { ( Activepantographs < 2 ) || ( Pantograph.vPos.x * physics->V() >= 0.0 ) };
    if( auto const rate { weather_physics::break_rate( settings, ice, snow.plaster(), physics->V(), leading ) };
        ( rate <= 0.0 ) || ( Random() >= rate * Deltatime ) ) { return false; }
    Pantograph.contact_break = weather_physics::break_length( settings, ice, Random() );
    Pantograph.contact_broken = true;
    ++contact_breaks;
    // a break under a current strikes an arc; with catenary.arcing it is struck by pantograph_arcing()
    Pantograph.arc = ( settings.arcs && ( false == Global.CatenaryArcing ) ? static_cast<float>( weather_physics::arc_strength( Current ) ) : 0.f );
    if( Pantograph.arc > 0.f ) {
        Pantograph.arc_position = pantograph_head( Pantograph );
        if( Index < static_cast<int>( m_pantographsounds.size() ) ) {
            auto &sound { m_pantographsounds[ Index ].arc };
            if( false == sound.empty() ) {
                sound.gain( 0.4f + 0.6f * Pantograph.arc );
                sound.play();
            }
        }
    }
    return true;
}

glm::dvec3 TDynamicObject::pantograph_head( TAnimPant const &Pantograph ) const {
    // where the strip meets the wire: the base of the pantograph and the height of the wire over it (vehicle_table::update_traction())
    return GetPosition() + VectorLeft() * Pantograph.vPos.z + VectorUp() * ( Pantograph.vPos.y + Pantograph.PantTraction ) + VectorFront() * Pantograph.vPos.x;
}
