/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include "utilities/Classes.h"
#include "utilities/parser.h"
#include "scene/scene.h"
#include "vehicle/smoke.h"
#include "vehicle/snowwake.h"
#include "rendering/common/stringmap.h"

#include <array>
#include <optional>

// the level of gfx.snow.wake the cloud of snow of the vehicles is drawn at, 0 for none: none without the snow drawn or without
// the snow on the tracks in the physics, which it comes from
int SnowWakeLevel();

// particle specialized for drawing smoke
// given smoke features we can take certain shortcuts
// -- there's no need to sort the particles, can be drawn in any order with depth write turned off
// -- the colour remains consistent throughout, only opacity changes
// -- randomized particle rotation
// -- initial velocity reduced over time to slow drift upwards (drift speed depends on particle and air temperature difference)
// -- size increased over time
struct smoke_particle {

    glm::dvec3 position; // meters, 3d space
    float rotation; // radians; local z axis angle
    glm::vec3 velocity; // meters per second, 3d space; current velocity
    float size; // multiplier, billboard size
    float opacity; // 0-1 range
    float age; // seconds; time elapsed since creation
};

struct value_limit {
    static constexpr int min { 0 };
    static constexpr int max { 1 };
};

// helper, adjusts provided variable by fixed amount, keeping resulting value between limits
template <typename Type_>
class fixedstep_modifier {

public:
// methods
    void
        deserialize( cParser &Input );
    // updates state of provided variable
    void
        update( Type_ &Variable, double const Timedelta ) const;
    void
        bind( Type_ const *Modifier ) {
            m_valuechangemodifier = Modifier; }
    Type_
        value_change() const {
            return (
                m_valuechangemodifier == nullptr ?
                    m_valuechange :
                    m_valuechange / *m_valuechangemodifier ); }
    Type_
        limit( int const Limit ) const {
            return m_valuelimits[ Limit ]; }

private:
//types
// methods
// members
    Type_ m_valuechange { Type_( 0 ) }; // meters per second; change applied to initial velocity
    std::array<Type_, 2> m_valuelimits { Type_( std::numeric_limits<Type_>::lowest() ), Type_( std::numeric_limits<Type_>::max() ) };
    Type_ const *m_valuechangemodifier{ nullptr }; // optional modifier applied to value change
};


// particle emitter
class smoke_source {
// located in scenery
// new particles emitted if distance of source < double view range
// existing particles are updated until dead no matter the range (presumed to have certain lifespan)
// during update pass dead particle slots are filled with new instances, if there's no particles queued the slot is swapped with the last particle in the list
// bounding box/sphere calculated based on position of all owned particles, used by the renderer to include/discard data in a draw pass
    friend class particle_manager;

public:
// types
    using particle_sequence = std::vector<smoke_particle>;
    // what the particles simulated on the gpu (particle_manager::gpu(), opengl46_gpu_particles) take from the source in an
    // update: how many are born, where and how they start, and how they change, all as the cpu update would do it
    struct gpu_state {
        std::uint32_t spawns { 0 }; // particles born in the last update, at most max_particles()
        glm::dvec3 location { 0.0 }; // of the emitter at the last update...
        glm::dvec3 previous { 0.0 }; // ...and at the one before; the particles of an update are born along the way between
        bool started { false };
        std::array<float, 2> inclination { 0.f, 0.f }; // radians
        std::array<float, 2> velocity { 0.f, 0.f }; // m/s, with the share the owner gives
        std::array<float, 2> size { 0.f, 0.f };
        std::array<float, 2> opacity { 0.f, 0.f }; // with the smoke fidelity and the share the owner gives
        std::array<float, 3> sizechange { 0.f, 0.f, 0.f }; // per second, min, max
        std::array<float, 3> opacitychange { 0.f, 0.f, 0.f }; // per second (with the fidelity), min, max
        // the vertical velocity: changes by (rise - damping) * itself per second, and doesn't fall below risemin
        float rise { 0.f };
        float damping { 0.f };
        float risemin { std::numeric_limits<float>::lowest() };
        // with a settling velocity (settles): the velocity goes over to it instead, see smoke_source::m_settling
        bool settles { false };
        float settling { 0.f };
        float drag { 1.f };
        float spread { 0.f }; // see smoke_source::m_spread
        float fadein { 0.f }; // see smoke_source::m_fadein
        glm::vec3 color { 0.f };
        // added to the velocity of every particle born (the cloud of snow carried after its vehicle, m_snowwake), m/s, world axes
        glm::vec3 carried { 0.f };
        // what the light of the particles is multiplied by
        float brightness { 1.f };
        // the births are spread along this vector, half of it to either side of the emitter, m along the world axes (m_span)
        glm::vec3 span { 0.f };
        // launched across the span, to either side, instead of all around (m_snowwake)
        bool across { false };
    };
// methods
    bool
        deserialize( cParser &Input );
    void
        initialize();
    void
        bind( TDynamicObject const *Vehicle );
    void
        bind( TAnimModel const *Node );
    // updates state of owned particles
    void
        update( double const Timedelta, bool const Onlydespawn );
    // the same for particles simulated on the gpu: only the births and the state of the source they start from
    void
        update_gpu( double const Timedelta, bool const Onlydespawn );
    gpu_state const &
        gpu() const {
            return m_gpu; }
    std::size_t
        max_particles() const {
            return m_max_particles; }
    // the longest a particle of the source lives, s: until its opacity runs out (opacity_change:); 0 if it never does
    float
        lifetime() const;
    // share of the opacity of a particle the age has let through so far, 0-1 (fade_in:)
    float
        fade_in( float const Age ) const {
            if( m_fadein <= 0.f ) { return 1.f; }
            auto const share { std::clamp( Age / m_fadein, 0.f, 1.f ) };
            return share * share * ( 3.f - 2.f * share ); }
    glm::vec3 const &
        color() const {
            return m_emitter.color; }
    glm::dvec3
        location() const;
    // provides access to bounding area data
    scene::bounding_area const &
        area() const {
            return m_area; }
    particle_sequence const &
        sequence() const {
            return m_particles; }

private:
// types
    enum class owner_type {
        none = 0,
        vehicle,
        node
    };

    struct particle_emitter {
        std::array<float, 2> inclination { 0.f, 0.f };
        std::array<float, 2> velocity { 1.f, 1.f };
        std::array<float, 2> size { 1.f, 1.f };
        std::array<float, 2> opacity { 1.f, 1.f };
        glm::vec3 color { 16.f / 255.f };

        void deserialize( cParser &Input );
        void initialize( smoke_particle &Particle ) const;
    };

    using bounding_box = std::array<glm::dvec3, 2>; // bounding box of owned particles

// methods
    // imports member data pair from the config file
    bool
        deserialize_mapping( cParser &Input );
    // adds the particles to spawn in an update of Timedelta to m_spawncount
    void
        accumulate_spawns( double const Timedelta, bool const Onlydespawn );
    // shares of the launch velocity and of the opacity of a particle born now, which the owner gives
    void
        launch_scales( float &Velocity, float &Opacity ) const;
    void
        initialize( smoke_particle &Particle ) const;
    // updates state of provided particle and bounding box. returns: true if particle is still alive afterwards, false otherwise
    bool
        update( smoke_particle &Particle, bounding_box &Boundingbox, double const Timedelta ) const;
    // the steps of update(): the particles held updated, the dead ones replaced with those to spawn or with the last ones
    void
        updateParticles( bounding_box &Boundingbox, double const Timedelta );
    // the last particle moved to the Slot of a dead one, till one is alive after its update. returns: false if the Slot is the last and still dead
    bool
        moveLastParticle( particle_sequence::iterator const Slot, bounding_box &Boundingbox, double const Timedelta );
    // pending particles spawned in remaining container slots
    void
        spawnParticles( bounding_box &Boundingbox, double const Timedelta );
    // the most transparent and the oldest particles replaced with the pending ones, which are discarded when there's no room for them
    void
        replaceParticles( bounding_box &Boundingbox, double const Timedelta );
    void
        replaceParticle( smoke_particle &Particle, bounding_box &Boundingbox, double const Timedelta );
// members
    // config/inputs
    // TBD: union and indicator, or just plain owner variables?
    owner_type m_ownertype { owner_type::none };
    union {
        TDynamicObject const * vehicle;
        TAnimModel const * node;
    } m_owner { nullptr }; // optional, scene item carrying this source
    glm::dvec3 m_offset; // meters, 3d space; relative position of the source, either from the owner or the region centre
    float m_spawnrate { 0.f }; // number of particles to spawn per second
    int m_particlecap { smoke::default_particle_cap }; // max_particles: the most particles at a time, times the smoke fidelity
    particle_emitter m_emitter;
//    bool m_inheritvelocity { false }; // whether spawned particle should receive velocity of its owner
    // GE#623: replace modifiers with configurable interpolator item allowing keyframe-based changes over time
    fixedstep_modifier<float> m_sizemodifier; // particle billboard size
//    fixedstep_modifier<glm::vec3> m_colormodifier; // particle billboard color and opacity
    fixedstep_modifier<float> m_opacitymodifier;
    // optional velocity the particles settle at in still air, m/s, positive upwards (light, hot smoke rises, heavy particles
    // fall), and how fast they get to it: the share of the rest of the way per second is 1 - exp(-drag). when given, it takes
    // the place of the crude dispersion of update( Particle ) (the rise in cold air, the damping in humid air)
    bool m_settles { false };
    float m_settling { 0.f }; // terminal_velocity:
    float m_drag { 1.f }; // drag:
    // optional growth of the particles with the way they go through the air, metres of size per metre: the jet out of the
    // exhaust widens into a cone as it takes in the air around, instead of the puffs swelling in one place
    float m_spread { 0.f }; // spread:
    // optional time the particles take to show up after they're born, seconds, so they don't pop up at the exhaust
    float m_fadein { 0.f }; // fade_in:
    // the source throws up the snow lying on the track of its vehicle (particle_manager::insert_snow_wake()) instead of letting out
    // the smoke of its engine: its births and their launch go by the speed and the snow, see vehicle/snowwake.h
    bool m_snowwake { false };
    // the births of such a source are spread along its vehicle over this length, m, and launched across it to either side: no
    // single place the cloud comes out of, as it did from under the wheel sets, which showed as jets behind the last vehicle
    float m_span { 0.f };
    // m from the camera up to which such a source throws all its particles, and from which none (snow_wake::Detail)
    float m_detailfull { 0.f };
    float m_detailnone { 0.f };
    // such a source taken back from its vehicle (snow_wake::SourcePool), or one whose node was deleted: it throws no more, the
    // particles it threw live out their time. one never lent to a vehicle has none and is passed over
    bool m_resting { false };
    // the vector of m_span along the world axes now
    glm::vec3 span() const;
    // where the source was at the last update of the particles worked out on the cpu, for the velocity it carries them with
    glm::dvec3 m_lastlocation { 0.0 };
    bool m_lastlocationset { false };
    glm::vec3 m_carried { 0.f };
    // current state
    float m_spawncount { 0.f }; // number of particles to spawn during next update
    particle_sequence m_particles; // collection of spawned particles
    std::size_t m_max_particles { 0 }; // maximum number of particles existing
    scene::bounding_area m_area; // bounding sphere of owned particles
    gpu_state m_gpu; // for the particles simulated on the gpu
};


// holds all particle emitters defined in the scene and updates their state
class particle_manager {

public:
// types
    using source_sequence = std::vector<smoke_source>;
// constructors
    particle_manager() = default;
// destructor
//    ~particle_manager();
// methods
    // adds a new particle source of specified type, placing it in specified world location. returns: true on success, false if the specified type definition couldn't be located
    bool
        insert( std::string const &Sourcetemplate, glm::dvec3 const Location );
    bool
        insert( std::string const &Sourcetemplate, TDynamicObject const *Vehicle, glm::dvec3 const Location );
    bool
        insert( std::string const &Sourcetemplate, TAnimModel const *Node, glm::dvec3 const Location );
    // the sources of the Node, which is about to be destroyed, throw no more; the particles they threw live out their time
    void
        forget( TAnimModel const *Node );
    // adds a vehicle to those throwing up a cloud of snow (vehicle/snowwake.h): it stirs the haze, and while it's within the reach
    // of the particles from the camera, among the nearest, it's lent one of the sources of them, at Location relative to the
    // vehicle with their births spread over Length m along it. the sources are made with the first such vehicle, all at once,
    // from a template built in, no data file needed. Level: of gfx.snow.wake, which sets how many particles there are, how far
    // from the camera and for how many vehicles (snow_wake::DetailOf())
    void
        insert_snow_wake( TDynamicObject const *Vehicle, glm::dvec3 const Location, float const Length, int const Level );
    // the vehicles were moved elsewhere (a snapshot put back): the snow they threw up where they were is gone, and the sources of
    // the particles are taken back from them, to be lent again where they are now
    void
        snow_wake_moved();
    // updates state of all owned emitters
    void
        update();
    // whether the renderer simulates the particles on the gpu: the sources then work out only their births (smoke_source::gpu());
    // the renderer sets it before the next update. the particles simulated on the cpu are dropped when it's switched on
    void
        gpu( bool const Gpu );
    bool
        gpu() const {
            return m_gpu; }
    // number of the updates in which the time went on, and the time of the last one: the gpu simulates once per update
    std::uint64_t
        updates() const {
            return m_updates; }
    double
        timedelta() const {
            return m_timedelta; }
    // data access
    source_sequence &
        sequence() {
            return m_sources; }
    // the snow the vehicles threw up hanging in the air over the tracks (gfx.snow.wake): they stir it, the renderers draw it as
    // fog, and its time goes on with the particles
    snow_wake::Haze &
        snow_haze() {
            return m_snowhaze; }
    snow_wake::Haze const &
        snow_haze() const {
            return m_snowhaze; }
    // m from the camera the haze can be seen up to in the main view, as the renderer drawing it knows (the fog, its map): the vehicles further than that, and than the camera gets while a cloud hangs, don't stir it (snow_wake::StirReach())
    void
        snow_sight( double const Range ) {
            m_snowsight = Range; }

// members

private:
// types
    using source_map = gfx::string_map<smoke_source>;
    // a vehicle which threw up snow: it stirs the haze while it's near enough, and its particles are thrown by a source of the
    // pool while it has one (snow_wake::SourcePool)
    struct snow_stirrer {
        TDynamicObject const *vehicle;
        glm::dvec3 location; // of the source, relative to the vehicle
        float length; // the births spread over it along the vehicle
        int level; // of gfx.snow.wake
    };
// methods
    smoke_source *
        find( std::string const &Template );
    void
        update_snow_stirrers( double const Timedelta );
    void
        make_snow_wake_sources( int const Level );
    void
        apply_snow_wake_changes( std::vector<snow_wake::SourcePool::Change> const &Changes );
// members
    source_map m_sourcetemplates; // cached particle emitter configurations
    std::optional<smoke_source> m_snowwaketemplate; // made the first time a vehicle throws up snow
    source_sequence m_sources; // all owned particle emitters
    std::vector<snow_stirrer> m_snowstirrers; // the vehicles which threw up snow, in the order they did
    // the sources of their particles, lent to the nearest: made when the first of the vehicles throws snow up within their reach,
    // as their particles take room and time on the gpu from then on, lent or not...
    snow_wake::SourcePool m_snowpool;
    std::vector<std::size_t> m_snowsources; // ...which are these of m_sources, one for each of the pool
    snow_wake::SourcePool::Rules m_snowrules;
    std::vector<snow_wake::Candidate> m_snowcandidates; // of an update, kept for its storage
    double m_time { 0.0 }; // s the particles went on for, a clock which only goes forward
    snow_wake::Haze m_snowhaze;
    double m_snowsight { snow_wake::HAZE_REACH }; // snow_sight(); all of the reach until a renderer says otherwise
    glm::dvec3 m_snowcamera { 0.0 }; // where the camera was in the last update, for its speed
    bool m_snowcameraset { false };
    bool m_gpu { false };
    std::uint64_t m_updates { 0 };
    double m_timedelta { 0.0 };
};



template <typename Type_>
void
fixedstep_modifier<Type_>::update( Type_ &Variable, double const Timedelta ) const {
    // HACK: float cast to avoid vec3 and double mismatch
    // TBD, TODO: replace with vector types specialization
    auto const valuechange { (
        m_valuechangemodifier == nullptr ?
            m_valuechange :
            m_valuechange / *m_valuechangemodifier ) };
    Variable += ( valuechange * static_cast<float>( Timedelta ) );
    // clamp down to allowed value range
    Variable = glm::max( Variable, m_valuelimits[ value_limit::min ] );
    Variable = glm::min( Variable, m_valuelimits[ value_limit::max ] );
}

template <typename Type_>
void
fixedstep_modifier<Type_>::deserialize( cParser &Input ) {

    if( Input.getToken<std::string>() != "{" ) { return; }

    std::unordered_map<std::string, Type_ &> const variablemap {
        { "step:", m_valuechange },
        { "min:", m_valuelimits[ value_limit::min ] },
        { "max:", m_valuelimits[ value_limit::max ] } };

    std::string key;

    while( ( false == ( ( key = Input.getToken<std::string>( true, "\n\r\t  ,;[]" ) ).empty() ) )
        && ( key != "}" ) ) {

        auto const lookup { variablemap.find( key ) };
        if( lookup == variablemap.end() ) { continue; }

        lookup->second = Input.getToken<Type_>( true, "\n\r\t  ,;[]" );
    }
}
