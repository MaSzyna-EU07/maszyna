/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "rendering/particles.h"
#include "rendering/common/stringmap.h"

#include "utilities/Timer.h"
#include "utilities/globalgraphics.h"
#include "model/AnimModel.h"
#include "simulation/simulationenvironment.h"
#include "utilities/Logs.h"
#include "vehicle/smoke.h"
#include "vehicle/DynObj.h"
#include "vehicle/snowwake.h"
#include "world/worldgeometry.h"


void
smoke_source::particle_emitter::deserialize( cParser &Input ) {

    if( Input.getToken<std::string>() != "{" ) { return; }

    gfx::string_map<float &> const variablemap {
        { "min_inclination:", inclination[ value_limit::min ] },
        { "max_inclination:", inclination[ value_limit::max ] },
        { "min_velocity:", velocity[ value_limit::min ] },
        { "max_velocity:", velocity[ value_limit::max ] },
        { "min_size:", size[ value_limit::min ] },
        { "max_size:", size[ value_limit::max ] },
        { "min_opacity:", opacity[ value_limit::min ] },
        { "max_opacity:", opacity[ value_limit::max ] } };
    std::string key;

    while( ( false == ( ( key = Input.getToken<std::string>( true, "\n\r\t  ,;[]" ) ).empty() ) )
        && ( key != "}" ) ) {

        if( key == "color:" ) {
            // special case, vec3 attribute type
            // TODO: variable table, if amount of vector attributes increases
            color = Input.getToken<glm::vec3>( true, "\n\r\t  ,;[]" );
            color =
                glm::clamp(
                    color / 255.f,
                    glm::vec3{ 0.f }, glm::vec3{ 1.f } );
        }
        else {
            // float type attributes
            auto const lookup { variablemap.find( key ) };
            if( lookup != variablemap.end() ) {
                lookup->second = Input.getToken<float>( true, "\n\r\t  ,;[]" );
            }
        }
    }
}

void
smoke_source::particle_emitter::initialize( smoke_particle &Particle ) const {

    auto const polarangle { glm::radians( LocalRandom( inclination[ value_limit::min ], inclination[ value_limit::max ] ) ) }; // theta
    auto const azimuthalangle { glm::radians( LocalRandom( -180, 180 ) ) }; // phi
    // convert spherical coordinates to opengl coordinates
    auto const launchvector { glm::vec3(
        std::sin( polarangle ) * std::sin( azimuthalangle ) * -1,
        std::cos( polarangle ),
        std::sin( polarangle ) * std::cos( azimuthalangle ) ) };
        auto const launchvelocity { static_cast<float>( LocalRandom( velocity[ value_limit::min ], velocity[ value_limit::max ] ) ) };
    
    Particle.velocity = launchvector * launchvelocity;

    Particle.rotation = static_cast<float>(glm::radians( LocalRandom( 0, 360 ) ));
    Particle.size = static_cast<float>(LocalRandom( size[ value_limit::min ], size[ value_limit::max ] ));
    Particle.opacity = static_cast<float>(LocalRandom( opacity[ value_limit::min ], opacity[ value_limit::max ] ) / Global.SmokeFidelity);
    Particle.age = 0;
}

bool
smoke_source::deserialize( cParser &Input ) {

    if( false == Input.ok() ) { return false; }

    while( true == deserialize_mapping( Input ) ) {
        // all work done by while()
    }

    return true;
}

// imports member data pair from the config file
bool
smoke_source::deserialize_mapping( cParser &Input ) {

    // token can be a key or block end
    std::string const key { Input.getToken<std::string>( true, "\n\r\t  ,;[]" ) };

    if( ( true == key.empty() ) || ( key == "}" ) ) { return false; }

    // if not block end then the key is followed by assigned value or sub-block
    if( key == "spawn_rate:" ) {
        Input.getTokens();
        Input >> m_spawnrate;
    }
    else if( key == "max_particles:" ) {
        m_particlecap = smoke::particle_cap( Input.getToken<int>( true, "\n\r\t  ,;[]" ) );
    }
    else if( key == "initializer:" ) {
        m_emitter.deserialize( Input );
    }
    else if( key == "size_change:" ) {
        m_sizemodifier.deserialize( Input );
    }
    else if( key == "opacity_change:" ) {
        m_opacitymodifier.deserialize( Input );
    }
    else if( key == "terminal_velocity:" ) {
        m_settles = true;
        m_settling = Input.getToken<float>( true, "\n\r\t  ,;[]" );
    }
    else if( key == "drag:" ) {
        m_drag = std::max( 0.f, Input.getToken<float>( true, "\n\r\t  ,;[]" ) );
    }
    else if( key == "spread:" ) {
        m_spread = std::max( 0.f, Input.getToken<float>( true, "\n\r\t  ,;[]" ) );
    }
    else if( key == "fade_in:" ) {
        m_fadein = std::max( 0.f, Input.getToken<float>( true, "\n\r\t  ,;[]" ) );
    }

    return true; // return value marks a [ key: value ] pair was extracted, nothing about whether it's recognized
}

void
smoke_source::initialize() {

    m_max_particles =
        // put a cap on number of particles in a single source
        smoke::particle_limit(
            // NOTE: given nature of the smoke we're presuming opacity decreases over time and the particle is killed when it reaches 0
            // this gives us estimate of longest potential lifespan of single particle, and how many particles total can there be at any given time
            // TBD, GE#623: explicit lifespan variable as part of the source configuration?
            // (a source with no opacity_change: has particles which stay, and the cap alone)
            m_spawnrate, m_opacitymodifier.value_change(), static_cast<float>( m_particlecap ) * Global.SmokeFidelity );
}

void
smoke_source::bind( TDynamicObject const *Vehicle ) {

    m_owner.vehicle = Vehicle;
    m_ownertype = (
        m_owner.vehicle != nullptr ?
            owner_type::vehicle :
            owner_type::none );
}

void
smoke_source::bind( TAnimModel const *Node ) {

    m_owner.node = Node;
    m_ownertype = (
        m_owner.node != nullptr ?
            owner_type::node :
            owner_type::none );
}

// adds the particles to spawn in an update of Timedelta to m_spawncount
namespace {

// how much snow the vehicle throws up now (vehicle/snowwake.h), as the vehicle worked it out from the snow on its track: nothing
// of the weather is read here
float snow_wake_strength( TDynamicObject const &Vehicle ) {

    return Vehicle.snow_thrown();
}

// the speed of the vehicle the cloud of snow goes by, m/s
double snow_wake_speed( TDynamicObject const &Vehicle ) {

    return Vehicle.GetVelocity() / 3.6;
}

// the velocity a snow wake source gives its particles born now: a share of the way its vehicle went in the update (the air it
// drags along), none over a jump (the vehicle placed elsewhere)
glm::vec3 snow_wake_carried( TDynamicObject const &Vehicle, glm::dvec3 const &From, glm::dvec3 const &To, double const Timedelta ) {

    if( Timedelta <= 0.0 ) { return glm::vec3{ 0.f }; }
    auto const velocity { ( To - From ) / Timedelta };
    if( glm::length( velocity ) > 100.0 ) { return glm::vec3{ 0.f }; }
    return glm::vec3{ velocity } * snow_wake::CarriedShare( snow_wake_speed( Vehicle ) );
}

} // namespace

int
SnowWakeLevel() {

    if( ( Global.gfx_snow <= 0 ) || ( false == Global.physics_snow ) ) { return snow_wake::LEVEL_NONE; }
    return std::clamp( Global.gfx_snow_wake, snow_wake::LEVEL_NONE, snow_wake::LEVEL_MAX );
}

void
smoke_source::accumulate_spawns( double const Timedelta, bool const Onlydespawn ) {

    // a source of the snow taken back from its vehicle throws no more (m_resting)
    auto const spawning { ( true == Global.Smoke ) && ( false == Onlydespawn ) && ( false == m_resting ) };

    if( m_snowwake ) {
        // the snow thrown up: by the snow before the vehicle and its speed, while it's on the tracks
        auto const &vehicle { *m_owner.vehicle };
        // the particles are the detail of the cloud next to the camera: further away the haze of the snow alone shows it
        auto const detail { snow_wake::DetailShare( { 0.f, 0, m_detailfull, m_detailnone }, glm::length( location() - glm::dvec3{ Global.pCamera.Pos } ) ) };
        auto const throws { spawning && vehicle.bEnabled ? snow_wake_strength( vehicle ) * detail : 0.f };
        auto const speed { snow_wake_speed( vehicle ) };
        m_spawncount = std::min<float>(
            static_cast<float>( m_spawncount + m_spawnrate * throws * snow_wake::RateScale( speed ) * Timedelta * Global.SmokeFidelity ),
            static_cast<float>( m_max_particles ) );
        if( throws <= 0.f ) { m_spawncount = 0.f; }
        return;
    }

    if( m_ownertype == owner_type::vehicle ) {

        auto const &physics { *m_owner.vehicle->physics };
        // NOTE: the smoke keeps the colour of its template, cold engine or not. a grey for a cold engine was once meant
        // here, but the line compared instead of assigning; made an assignment, it set 128 on the 0-1 scale of the
        // emitter colour, so the smoke turned pure white, glowing at night, and never changed back
        // a vehicle taken off the tracks (gone through a portal, or waiting in the pool of the road traffic) puffs no more,
        // the particles it already let out fade away as usual
        m_spawncount = (
            ( true == spawning ) ?
                smoke::vehicle_spawn_count(
                    physics, m_owner.vehicle->bEnabled,
                    { m_spawncount, m_spawnrate, Global.SmokeFidelity, static_cast<float>( m_max_particles ) },
                    Timedelta ) :
                0.f );
    }
    else {
        m_spawncount = (
            ( true == spawning ) ?
                std::min<float>(
                    static_cast<float>(m_spawncount + ( m_spawnrate * Timedelta * Global.SmokeFidelity )),
                    static_cast<float>(m_max_particles) ) :
                0.f );
    }
}

float
smoke_source::lifetime() const {

    // the opacity of a particle starts at most at the most of the emitter, as initialize( Particle ) and update_gpu() give it,
    // and goes down by the opacity change every second; it's dead at 0 (update( Particle ))
    auto const change { m_opacitymodifier.value_change() };
    if( change >= 0.f ) { return 0.f; }
    return m_emitter.opacity[ value_limit::max ] / Global.SmokeFidelity / -change;
}

bool
smoke_source::moveLastParticle( particle_sequence::iterator const Slot, bounding_box &Boundingbox, double const Timedelta ) {

    do {
        if( std::next( Slot ) == std::end( m_particles ) ) { return false; } // already at last particle
        *Slot = m_particles.back();
        m_particles.pop_back();
    } while( false == update( *Slot, Boundingbox, Timedelta ) );
    return true;
}

void
smoke_source::updateParticles( bounding_box &Boundingbox, double const Timedelta ) {

    for( auto particleiterator { std::begin( m_particles ) }; particleiterator != std::end( m_particles ); ++particleiterator ) {

        auto &particle { *particleiterator };
        auto particleisalive { update( particle, Boundingbox, Timedelta ) };

        while( ( false == particleisalive )
            && ( m_spawncount >= 1.f ) ) {
            // replace dead particle with a new one
            m_spawncount -= 1.f;
            initialize( particle );
            particleisalive = update( particle, Boundingbox, Timedelta );
        }
        // with a dead particle and no pending spawn requests, (try to) move the last particle here
        if( ( false == particleisalive )
         && ( false == moveLastParticle( particleiterator, Boundingbox, Timedelta ) ) ) {
            // NOTE: if we're here it means the iterator is at last container slot which holds a dead particle about to be eliminated...
            m_particles.pop_back();
            // ...since this effectively makes the iterator now point at end() and the advancement at the end of the loop will move it past end()
            // we have to break the loop manually (could use < comparison but with both ways being ugly, this is 
            break;
        }
    }
}

void
smoke_source::spawnParticles( bounding_box &Boundingbox, double const Timedelta ) {

    while( ( m_spawncount >= 1.f )
        && ( m_particles.size() < m_max_particles ) ) {

        m_spawncount -= 1.f;
        // work with a temporary copy in case initial update renders the particle dead
        smoke_particle newparticle;
        initialize( newparticle );
        if( true == update( newparticle, Boundingbox, Timedelta ) ) {
            // if the new particle didn't die immediately place it in the container...
            m_particles.emplace_back( newparticle );
        }
    }
}

void
smoke_source::replaceParticle( smoke_particle &Particle, bounding_box &Boundingbox, double const Timedelta ) {

    while( m_spawncount >= 1.f ) {
        m_spawncount -= 1.f;
        // work with a temporary copy so we don't wind up with replacing a good particle with a dead on arrival one
        smoke_particle newparticle;
        initialize( newparticle );
        if( true == update( newparticle, Boundingbox, Timedelta ) ) {
            // if the new particle didn't die immediately place it in the container...
            Particle = newparticle;
            // ...and move on to the next slot
            return;
        }
    }
}

void
smoke_source::replaceParticles( bounding_box &Boundingbox, double const Timedelta ) {

    // sort all particles from most to least transparent, oldest to youngest if it's a tie
    std::ranges::sort(
        m_particles, []( smoke_particle const &Left, smoke_particle const &Right ) {
            return ( Left.opacity != Right.opacity ?
                        Left.opacity < Right.opacity :
                        Left.age > Right.age ); } );
    // replace old particles with new ones until we run out of either requests or room
    for( auto &particle : m_particles ) {
        replaceParticle( particle, Boundingbox, Timedelta );
    }
    // discard pending spawn requests our container couldn't fit
    m_spawncount -= std::floor( m_spawncount );
}

// updates state of owned particles
void
smoke_source::update( double const Timedelta, bool const Onlydespawn ) {

    // a source of the snow never lent to a vehicle has nothing to throw and no particles
    if( m_snowwake && ( m_ownertype != owner_type::vehicle ) ) { return; }

    // prepare bounding box for new pass
    // GE#623: include bounding box in the bounding_area class
    bounding_box boundingbox {
        glm::dvec3{ std::numeric_limits<double>::max() },
        glm::dvec3{ std::numeric_limits<double>::lowest() } };

    if( m_snowwake ) {
        auto const here { location() };
        m_carried = ( m_lastlocationset ? snow_wake_carried( *m_owner.vehicle, m_lastlocation, here, Timedelta ) : glm::vec3{ 0.f } );
        m_lastlocation = here;
        m_lastlocationset = true;
    }
    accumulate_spawns( Timedelta, Onlydespawn );
    
    updateParticles( boundingbox, Timedelta );
    spawnParticles( boundingbox, Timedelta );
    // if we still have pending requests after filling entire container replace older particles
    if( m_spawncount >= 1.f ) {
        replaceParticles( boundingbox, Timedelta );
    }
    // determine bounding area from calculated bounding box
    if( false == m_particles.empty() ) {
		m_area.center = glm::mix(boundingbox[value_limit::min], boundingbox[value_limit::max], 0.5);
        m_area.radius = static_cast<float>(0.5 * ( glm::length( boundingbox[ value_limit::max ] - boundingbox[ value_limit::min ] ) ));
    }
    else {
        m_area.center = location();
        m_area.radius = 0;
    }
}

glm::dvec3
smoke_source::location() const {

    glm::dvec3 location;

    switch( m_ownertype ) {
        case owner_type::vehicle: {
            location = glm::dvec3 {
                  m_offset.x * m_owner.vehicle->VectorLeft()
                + m_offset.y * m_owner.vehicle->VectorUp()
                + m_offset.z * m_owner.vehicle->VectorFront() };
            location += m_owner.vehicle->GetPosition();
            break;
        }
        case owner_type::node: {
            auto const rotationx { glm::angleAxis( glm::radians( m_owner.node->Angles().x ), glm::vec3{ 1.f, 0.f, 0.f } ) };
            auto const rotationy { glm::angleAxis( glm::radians( m_owner.node->Angles().y ), glm::vec3{ 0.f, 1.f, 0.f } ) };
            auto const rotationz { glm::angleAxis( glm::radians( m_owner.node->Angles().z ), glm::vec3{ 0.f, 0.f, 1.f } ) };
            location = rotationy * rotationx * rotationz * glm::vec3{ m_offset };
            if( m_owner.node->has_basis() ) {
                // the axes of a scenery put on a curved body
                location = m_owner.node->basis() * location;
            }
            location += m_owner.node->location();
            break;
        }
        default: {
            location = m_offset;
            break;
        }
    }

    return location;
}

// sets particle state to fresh values
void
smoke_source::initialize( smoke_particle &Particle ) const {

    m_emitter.initialize( Particle );

    Particle.position = location();

    if( m_snowwake ) {
        // born anywhere along the vehicle, beside its wheels, and thrown out across it to either side. the velocity is in the local
        // axes of the body (smoke_source::update()), the span of the vehicle in the world's: worked out in the local ones
        auto const along { glm::vec3{ world_geometry::to_local( Particle.position, glm::dvec3{ span() } ) } };
        auto const length { glm::length( glm::vec2{ along.x, along.z } ) };
        if( length > 1e-3f ) {
            auto const side { LocalRandom( 0.0, 1.0 ) < 0.5 ? -1.f : 1.f };
            auto const across { glm::vec3{ -along.z, 0.f, along.x } * ( side / length ) };
            auto const speed { glm::length( glm::vec2{ Particle.velocity.x, Particle.velocity.z } ) };
            Particle.velocity = glm::vec3{ across.x * speed, Particle.velocity.y, across.z * speed };
            Particle.position += world_geometry::from_local( Particle.position, glm::dvec3{ along * static_cast<float>( LocalRandom( -0.5, 0.5 ) ) + across * static_cast<float>( LocalRandom( 0.7, 1.3 ) ) } );
        }
    }

    if( m_ownertype == owner_type::vehicle ) {
        float velocityscale;
        float opacityscale;
        launch_scales( velocityscale, opacityscale );
        Particle.opacity *= opacityscale;
        Particle.velocity *= velocityscale;
        // the way the vehicle went is in the world's axes
        Particle.velocity += glm::vec3{ world_geometry::to_local( Particle.position, glm::dvec3{ m_carried } ) };
    }
}

// the vector of m_span along the world axes now
glm::vec3
smoke_source::span() const {

    if( ( m_span <= 0.f ) || ( m_ownertype != owner_type::vehicle ) ) { return glm::vec3{ 0.f }; }
    return glm::vec3{ m_owner.vehicle->VectorFront() * static_cast<double>( m_span ) };
}

// shares of the launch velocity and of the opacity of a particle born now, which the owner gives
void
smoke_source::launch_scales( float &Velocity, float &Opacity ) const {

    Velocity = 1.f;
    Opacity = 1.f;
    if( m_ownertype != owner_type::vehicle ) { return; }
    if( m_snowwake ) {
        // the faster the vehicle, the further the snow flies; as thick as the snow it goes through
        Velocity = snow_wake::VelocityScale( snow_wake_speed( *m_owner.vehicle ) );
        Opacity = std::max( snow_wake_strength( *m_owner.vehicle ), 0.f );
        return;
    }

    m_owner.vehicle->ExhaustScales( Velocity, Opacity );
}

// updates state of provided particle and bounding box. returns: true if particle is still alive afterwards, false otherwise
bool
smoke_source::update( smoke_particle &Particle, bounding_box &Boundingbox, double const Timedelta ) const {

    m_opacitymodifier.update( Particle.opacity, Timedelta );
    // if the particle is dead we can bail out early...
    if( Particle.opacity <= 0.f ) { return false; }
    // ... otherwise proceed with full update
    m_sizemodifier.update( Particle.size, Timedelta );
    if( m_spread > 0.f ) {
        // the jet widens with the way it goes
        Particle.size = std::min( Particle.size + m_spread * glm::length( Particle.velocity ) * static_cast<float>( Timedelta ), m_sizemodifier.limit( value_limit::max ) );
    }

    if( m_settles ) {
        // the drag of the air takes the particle towards the velocity it settles at
        auto const share { static_cast<float>( 1.0 - std::exp( -m_drag * Timedelta ) ) };
        Particle.velocity += ( glm::vec3{ 0.f, m_settling, 0.f } - Particle.velocity ) * share;
    }
    // crude smoke dispersion simulation
    // http://www.auburn.edu/academic/forestry_wildlife/fire/smoke_guide/smoke_dispersion.htm
	else if (m_ownertype == owner_type::vehicle)
	{
    Particle.velocity.y += static_cast<float>(( 0.025 * Particle.velocity.y ) * std::min( 0.f, Global.AirTemperature - 90 ) * Timedelta); // decelerate faster in cold weather
	Particle.velocity.y -= static_cast<float>(( (0.05 * (pow(m_owner.vehicle->GetVelocity()*1,0.4))) * Particle.velocity.y ) * Global.Overcast * Timedelta); // decelerate faster with high air humidity and/or precipitation
	}
	else
	{
	Particle.velocity.y += static_cast<float>(( 0.005 * Particle.velocity.y ) * std::min( 0.f, Global.AirTemperature - 10 ) * Timedelta); // decelerate faster in cold weather
    Particle.velocity.y -= static_cast<float>(( 0.050 * Particle.velocity.y ) * Global.Overcast * Timedelta); // decelerate faster with high air humidity and/or precipitation
    Particle.velocity.y = std::max<float>( static_cast<float>(0.25 * ( 2.f - Global.Overcast )), Particle.velocity.y ); // put a cap on deceleration
	}
    
    auto const climb { Particle.velocity * static_cast<float>( Timedelta ) };
    auto const drift { 0.1f * Particle.age * simulation::Environment.wind() * static_cast<float>( Timedelta ) };
    if( auto const &body { world_geometry::current_body() }; body.curved() ) {
        // the velocities and the wind are in the local axes of the body (x to the west, y up, z to the north), the position in
        // the world's
        auto const toworld { glm::transpose( world_geometry::local_frame( body, Particle.position ) ) };
        Particle.position += toworld * glm::dvec3 { climb };
        Particle.position += toworld * glm::dvec3 { drift };
    }
    else {
        Particle.position += climb;
        Particle.position += drift;
    }

    Particle.age += static_cast<float>(Timedelta);

    // update bounding box
    Boundingbox[ value_limit::min ] = glm::min( Boundingbox[ value_limit::min ], Particle.position - glm::dvec3{ Particle.size } );
    Boundingbox[ value_limit::max ] = glm::max( Boundingbox[ value_limit::max ], Particle.position + glm::dvec3{ Particle.size } );

    return true;
}

// the same as update() for the particles simulated on the gpu: the births of the update and what the particles start from and
// change by, worked out as the cpu does it in update(), initialize() and update( Particle ). the particles of the cpu are dropped
void
smoke_source::update_gpu( double const Timedelta, bool const Onlydespawn ) {

    m_particles.clear();
    if( m_snowwake && ( m_ownertype != owner_type::vehicle ) ) {
        // never lent to a vehicle: no births (see update())
        m_gpu.spawns = 0;
        return;
    }

    accumulate_spawns( Timedelta, Onlydespawn );
    // the cpu fills the free places, then replaces the oldest; a full source can't take more than its size in an update and
    // drops the rest of whole particles, as the cpu does
    auto const spawns { std::min( std::floor( m_spawncount ), static_cast<float>( m_max_particles ) ) };
    m_spawncount -= spawns;
    m_spawncount -= std::floor( m_spawncount );
    m_gpu.spawns = static_cast<std::uint32_t>( std::max( spawns, 0.f ) );

    auto const here { location() };
    m_gpu.previous = ( m_gpu.started ? m_gpu.location : here );
    m_gpu.location = here;
    m_gpu.started = true;
    m_gpu.carried = ( m_snowwake ? snow_wake_carried( *m_owner.vehicle, m_gpu.previous, m_gpu.location, Timedelta ) : glm::vec3{ 0.f } );
    // the fine ice of the powder scatters more of the light it gets than smoke does. it takes the colour of the light around as
    // the haze of the snow in the fog does: blue in the shade and at dusk, not white whatever the light
    m_gpu.brightness = ( m_snowwake ? 1.4f : 1.f );
    m_gpu.span = span();
    m_gpu.across = m_snowwake;

    float velocityscale;
    float opacityscale;
    launch_scales( velocityscale, opacityscale );
    for( int limit = value_limit::min; limit <= value_limit::max; ++limit ) {
        m_gpu.inclination[ limit ] = glm::radians( m_emitter.inclination[ limit ] );
        m_gpu.velocity[ limit ] = m_emitter.velocity[ limit ] * velocityscale;
        m_gpu.size[ limit ] = m_emitter.size[ limit ];
        m_gpu.opacity[ limit ] = m_emitter.opacity[ limit ] / Global.SmokeFidelity * opacityscale;
    }
    m_gpu.sizechange[ 0 ] = m_sizemodifier.value_change();
    m_gpu.sizechange[ 1 ] = m_sizemodifier.limit( value_limit::min );
    m_gpu.sizechange[ 2 ] = m_sizemodifier.limit( value_limit::max );
    m_gpu.opacitychange[ 0 ] = m_opacitymodifier.value_change();
    m_gpu.opacitychange[ 1 ] = m_opacitymodifier.limit( value_limit::min );
    m_gpu.opacitychange[ 2 ] = m_opacitymodifier.limit( value_limit::max );
    // crude smoke dispersion simulation, as in update( Particle )
    if( m_ownertype == owner_type::vehicle ) {
        m_gpu.rise = static_cast<float>( 0.025 * std::min( 0.f, Global.AirTemperature - 90 ) );
        m_gpu.damping = static_cast<float>( 0.05 * pow( m_owner.vehicle->GetVelocity() * 1, 0.4 ) * Global.Overcast );
        m_gpu.risemin = std::numeric_limits<float>::lowest();
    }
    else {
        m_gpu.rise = static_cast<float>( 0.005 * std::min( 0.f, Global.AirTemperature - 10 ) );
        m_gpu.damping = static_cast<float>( 0.050 * Global.Overcast );
        m_gpu.risemin = static_cast<float>( 0.25 * ( 2.f - Global.Overcast ) );
    }
    m_gpu.spread = m_spread;
    m_gpu.fadein = m_fadein;
    m_gpu.settles = m_settles;
    m_gpu.settling = m_settling;
    m_gpu.drag = m_drag;
    m_gpu.color = m_emitter.color;

    // the renderer culls the particles one by one; the area is where they come from, for the distance of the source
    m_area.center = here;
    m_area.radius = 0;
}



// adds a new particle source of specified type, placing it in specified world location
// returns: true on success, false if the specified type definition couldn't be located
bool
particle_manager::insert( std::string const &Sourcetemplate, glm::dvec3 const Location ) {

    auto const *sourcetemplate { find( Sourcetemplate ) };

    if( sourcetemplate == nullptr ) { return false; }

    // ...if template lookup didn't fail put template clone on the source list and initialize it
    m_sources.emplace_back( *sourcetemplate );
    auto &source { m_sources.back() };
    source.initialize();
    source.m_offset = Location;

    return true;
}

bool
particle_manager::insert( std::string const &Sourcetemplate, TDynamicObject const *Vehicle, glm::dvec3 const Location ) {

    if( false == insert( Sourcetemplate, Location ) ) { return false; }
        
    // attach the source to specified vehicle
    auto &source { m_sources.back() };
    source.bind( Vehicle );

    return true;
}

bool
particle_manager::insert( std::string const &Sourcetemplate, TAnimModel const *Node, glm::dvec3 const Location ) {

    if( false == insert( Sourcetemplate, Location ) ) { return false; }
        
    // attach the source to specified node
    auto &source { m_sources.back() };
    source.bind( Node );

    return true;
}

void
particle_manager::forget( TAnimModel const *Node ) {

    for( auto &source : m_sources ) {
        if( ( source.m_ownertype != smoke_source::owner_type::node ) || ( source.m_owner.node != Node ) ) { continue; }
        // it stays where it is, on its own
        source.m_offset = source.location();
        source.bind( static_cast<TAnimModel const *>( nullptr ) );
        source.m_resting = true;
    }
}

void
particle_manager::insert_snow_wake( TDynamicObject const *Vehicle, glm::dvec3 const Location, float const Length, int const Level ) {

    if( false == m_snowwaketemplate.has_value() ) {
        // the powder the air under and beside the vehicle whirls up, seen from close by: soft puffs coming out from under the
        // floor all along the vehicle, thrown a metre or two out to either side, swelling and gone in two or three seconds. the
        // cloud itself, which rises along the train and hangs behind it, is the haze of the snow in the fog (snow_wake::Haze);
        // these only give it the motion and the ragged edge one sees next to the track
        cParser parser {
            "spawn_rate: 90 "
            "initializer: { min_inclination: 60 max_inclination: 88 min_velocity: 0.5 max_velocity: 1.6 "
            "min_size: 0.5 max_size: 0.9 min_opacity: 0.035 max_opacity: 0.08 color: [ 255, 255, 255 ] } "
            "size_change: { step: 0.5 min: 0.05 max: 2.6 } "
            "opacity_change: { step: -0.03 min: 0.0 max: 1.0 } "
            "terminal_velocity: -0.05 "
            "drag: 0.6 "
            "spread: 0.25 "
            "fade_in: 0.3 " };
        smoke_source source;
        source.deserialize( parser );
        source.m_opacitymodifier.bind( &Global.SmokeFidelity );
        source.m_snowwake = true;
        m_snowwaketemplate = source;
    }
    if( snow_wake::DetailOf( Level ).places == 0 ) { return; }
    // the sources of the particles come with the first vehicle which throws snow up near the camera (update_snow_stirrers())
    m_snowstirrers.emplace_back( Vehicle, Location, Length, Level );
}

// the sources of the particles of the clouds of snow, all at once: the storage of the particles on the gpu takes them in one go.
// none throws until it's lent to a vehicle. made when a vehicle first throws snow up within their reach, not with the first
// vehicle on snow anywhere: a train out of sight of the camera costs no particles
void
particle_manager::make_snow_wake_sources( int const Level ) {

    auto const detail { snow_wake::DetailOf( Level ) };
    // room for what the vehicle throws up in the life of a particle and no more: the places of every source are simulated and
    // looked through every frame, used or not, so all of them together are kept within snow_wake::MOST_PLACES
    auto const places { snow_wake::PlacesOf( detail, Global.SmokeFidelity ) };
    m_snowpool = snow_wake::SourcePool( detail.sources );
    m_snowsources.clear();
    for( std::size_t index = 0; index < detail.sources; ++index ) {
        m_sources.emplace_back( *m_snowwaketemplate );
        auto &source { m_sources.back() };
        source.initialize();
        source.m_max_particles = places;
        source.m_spawnrate = detail.rate;
        source.m_detailfull = detail.fullUpTo;
        source.m_detailnone = detail.noneFrom;
        source.m_resting = true;
        m_snowsources.emplace_back( m_sources.size() - 1 );
    }
    m_snowrules.reach = detail.noneFrom;
    // the particles taken back with a source are gone before it's lent again: a frame more for the last births
    m_snowrules.drain = m_snowwaketemplate->lifetime() + 0.5;
}

// a source lent to a vehicle starts throwing up its snow where the vehicle is; one taken back stops, its particles live on
void
particle_manager::apply_snow_wake_changes( std::vector<snow_wake::SourcePool::Change> const &Changes ) {

    for( auto const &change : Changes ) {
        auto &source { m_sources[ m_snowsources[ change.source ] ] };
        if( change.vehicle == snow_wake::SourcePool::UNLENT ) {
            source.m_resting = true;
            continue;
        }
        auto const &stirrer { m_snowstirrers[ change.vehicle ] };
        source.m_span = std::max( stirrer.length, 0.f );
        source.m_offset = stirrer.location;
        source.bind( stirrer.vehicle );
        source.m_resting = false;
        source.m_spawncount = 0.f;
        // the way from where it was to the vehicle isn't one the snow went
        source.m_lastlocationset = false;
        source.m_gpu.started = false;
    }
}

// the vehicles which threw up snow stir the haze over their tracks while they're near enough, and the sources of their particles
// go to the nearest within their reach. before the loop over the sources, so one lent starts in this update
void
particle_manager::update_snow_stirrers( double const Timedelta ) {

    auto const camera { glm::dvec3{ Global.pCamera.Pos } };
    // the haze is stirred as far as it can be seen, and as far beyond as the camera gets while a cloud hangs: a camera put
    // elsewhere counts as a fast one, which gives all of the reach
    auto const cameraspeed { m_snowcameraset && ( Timedelta > 0.0 ) ? glm::length( camera - m_snowcamera ) / Timedelta : 0.0 };
    m_snowcamera = camera;
    m_snowcameraset = true;
    auto const stirreach { snow_wake::StirReach( m_snowsight, cameraspeed ) };
    auto throwing { false };
    m_snowcandidates.clear();
    for( std::size_t index = 0; index < m_snowstirrers.size(); ++index ) {
        auto const &stirrer { m_snowstirrers[ index ] };
        auto const viewerdistance { glm::length( stirrer.vehicle->GetPosition() - camera ) - 0.5 * stirrer.length };
        if( viewerdistance < stirreach ) {
            stirrer.vehicle->stir_snow_haze( m_snowhaze, Timedelta );
        }
        // a vehicle standing, or on a track with nothing to lift, throws nothing: it holds no source a passing train needs
        auto const throws { stirrer.vehicle->bEnabled && ( snow_wake_strength( *stirrer.vehicle ) > 0.f ) };
        throwing = throwing || ( throws && ( viewerdistance < snow_wake::DetailOf( stirrer.level ).noneFrom ) );
        m_snowcandidates.emplace_back( index, viewerdistance, throws );
    }
    if( throwing && m_snowsources.empty() ) {
        make_snow_wake_sources( m_snowstirrers.front().level );
    }
    apply_snow_wake_changes( m_snowpool.Lend( m_snowcandidates, m_time, m_snowrules ) );
}

void
particle_manager::snow_wake_moved() {

    m_snowhaze.Clear();
    apply_snow_wake_changes( m_snowpool.TakeBackAll( m_time, m_snowrules.drain ) );
}

// updates state of all owned emitters
void
particle_manager::update() {

    auto const timedelta { Timer::GetDeltaTime() };

    if( timedelta == 0.0 ) { return; }

    ++m_updates;
    m_timedelta = timedelta;
    m_time += timedelta;

    auto const distancethreshold { 2 * Global.BaseDrawRange * Global.fDistanceFactor }; // to reduce workload distant enough sources won't spawn new particles

    update_snow_stirrers( timedelta );

    for( auto &source : m_sources ) {

        auto const viewerdistance { glm::length( source.area().center - glm::dvec3{ Global.pCamera.Pos } ) - source.area().radius };

        if( m_gpu ) {
            source.update_gpu( timedelta, viewerdistance > distancethreshold );
        }
        else {
            source.update( timedelta, viewerdistance > distancethreshold );
        }
    }
    // the haze of the snow the vehicles stirred above: its time goes on, it drifts with the wind at the ground and settles
    auto const wind { simulation::Environment.wind() };
    m_snowhaze.Update( timedelta, snow_wake::GroundWind{ world_geometry::from_local( Global.pCamera.Pos, glm::dvec3{ wind.x, 0.0, wind.z } ) } );
}

void
particle_manager::gpu( bool const Gpu ) {

    if( Gpu == m_gpu ) { return; }
    m_gpu = Gpu;
    for( auto &source : m_sources ) {
        source.m_particles.clear();
        source.m_gpu.started = false;
        source.m_gpu.spawns = 0;
    }
}

smoke_source *
particle_manager::find( std::string const &Template ) {

    auto const templatepath { "data/" };
    auto const templatename { ToLower( Template ) };

    // try to locate specified rail profile...
    if( auto const lookup { m_sourcetemplates.find( templatename ) }; lookup != m_sourcetemplates.end() ) {
        // ...if it works, we're done...
        return &(lookup->second);
    }
    // ... and if it fails try to add the template to the database from a data file
    smoke_source source;

    if (cParser parser(templatepath + templatename + ".txt", cParser::buffer_FILE); source.deserialize(parser))
	{
        // if deserialization didn't fail finish source setup...
        source.m_opacitymodifier.bind( &Global.SmokeFidelity );
        // ...then cache the source as template for future instances
        m_sourcetemplates.try_emplace( templatename, source );
        // should be 'safe enough' to return lookup result directly afterwards
        return &( m_sourcetemplates.find( templatename )->second );
    }
    else {
        ErrorLog( "Bad file: failed to locate particle source configuration file \"" + std::string( templatepath + templatename + ".txt" ) + "\"", logtype::file );
    }
    // if fetching data from the file fails too, give up
    return nullptr;
}
