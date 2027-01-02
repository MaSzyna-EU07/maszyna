/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include "audio/audiorenderer.h"
#include "utilities/Classes.h"
#include "utilities/Names.h"

#include <iterator>
#include <string_view>

float const EU07_SOUND_GLOBALRANGE { -1.f };
float const EU07_SOUND_CABCONTROLSCUTOFFRANGE { 7.5f };
float const EU07_SOUND_CABANNOUNCEMENTCUTOFFRANGE{ -10.f };
float const EU07_SOUND_BRAKINGCUTOFFRANGE { 100.f };
float const EU07_SOUND_RUNNINGNOISECUTOFFRANGE { 200.f };
float const EU07_SOUND_HANDHELDRADIORANGE { 3500.f };

enum class sound_type {
    single,
    multipart
};

// values combined as bits
struct sound_parameters {
    static constexpr int range { 0x1 };
    static constexpr int amplitude { 0x2 };
    static constexpr int frequency { 0x4 };
};

// values combined as bits
struct sound_flags {
    static constexpr int looping { 0x1 }; // the main sample will be looping
    static constexpr int exclusive { 0x2 }; // the source won't dispatch more than one active instance of the sound
    static constexpr int event { 0x80 }; // sound was activated by an event; we should keep note of the activation state for the update() calls it may receive
};

enum class sound_placement {
    general, // source is equally audible in potential carrier and outside of it
    internal, // source is located inside of the carrier, and less audible when the listener is outside
    engine, // source is located in the engine compartment, less audible when the listener is outside and even less in the cabs
    external, // source is located on the outside of the carrier, and less audible when the listener is inside
    external_ambient, // source is located on the outside of the carrier, with fixed volume
    custom, // source doesn't fit in any standard location or requires custom soundproofing
};

auto const EU07_SOUNDPROOFING_NONE{ 1.f };
auto const EU07_SOUNDPROOFING_SOME{ std::sqrt( 0.65f ) };
auto const EU07_SOUNDPROOFING_STRONG{ std::sqrt( 0.20f ) };
auto const EU07_SOUNDPROOFING_VERYSTRONG{ std::sqrt( 0.01f ) };

double const EU07_SOUND_VARIANTCROSSFADE { 0.3 }; // seconds, crossfade between a definition and its inside variant when the listener moves

// mini controller and audio dispatcher; issues play commands for the audio renderer,
// updates parameters of created audio emitters for the playback duration
// GE#668: move to simulation namespace after clean up of owner classes
class sound_source {

public:
// constructors
    sound_source() : sound_source( sound_placement::general ) {}
    explicit sound_source( sound_placement const Placement, float const Range = 50.f );

// destructor
    ~sound_source();

// methods
    // restores state of the class from provided data stream
    sound_source &
        deserialize( cParser &Input, sound_type const Legacytype, int const Legacyparameters = 0, int const Chunkrange = 100 );
    sound_source &
        deserialize( std::string const &Input, sound_type const Legacytype, int const Legacyparameters = 0 );
    // a single sample of the file named, as deserialize() makes a legacy single sound of one file: for the record of a sound node of
    // version 8 (world/worldloadlogic.cpp)
    sound_source &
        LoadSingle( std::string const &File );
    // sends content of the class in legacy (text) format to provided stream
    void
        export_as_text( std::ostream &Output ) const;
    // copies list of sounds from provided source
    sound_source &
        copy_sounds( sound_source const &Source );
    // issues contextual play commands for the audio renderer
    void
        play( int const Flags = 0 );
    // maintains playback of sounds started by event
    void
        play_event();
    // stops currently active play commands controlled by this emitter
    void
        stop( bool const Skipend = false );
    // adjusts parameters of provided implementation-side sound source
    void
        update( audio::openal_source &Source );
    // sets base volume of the emiter to specified value
    sound_source &
        gain( float const Gain );
    // returns current base volume of the emitter
    float
        gain() const;
    // sets base pitch of the emitter to specified value
    sound_source &
        pitch( float const Pitch );
    // how fast the sound fades with the distance when heard inside the vehicle carrying it, through its body, and the volume trim going
    // with it; rolloff -1: as heard outside
    void
        RolloffInside( float const rolloff, float const trim );
    // the distance up to which the sound keeps its full volume, where the listener is now
    float
        ReferenceDistance();
    // owner setter/getter
    void
        owner( TDynamicObject const *Owner );
    TDynamicObject const *
        owner() const;
    // sound source offset setter/getter
    void
        offset( glm::vec3 const Offset );
    glm::vec3 const &
        offset() const;
    // sound source name setter/getter
    void
        name( std::string_view Name );
    std::string const &
        name() const;
    // playback starting point shift setter/getter
    void
        start( float const Offset );
    float const &
        start() const;
    // custom soundproofing setter/getter
    auto &
        soundproofing();
    auto const &
        soundproofing() const;
    // returns true if there isn't any sound buffer associated with the object, false otherwise
    bool
        empty() const;
    // returns true if the source is emitting any sound; by default doesn't take into account optional ending soudnds
    bool
        is_playing( bool const Includesoundends = false ) const;
    // returns true if the source uses sample table
    bool
        is_combined() const;
    // returns true if specified buffer is one of the optional bookends
    bool
        is_bookend( audio::buffer_handle const Buffer ) const;
    // returns true if the source has optional bookends
    bool
        has_bookends() const;
    // returns true if the source has a sound of its own for the end
    bool
        has_end() const;
    // returns location of the sound source in simulation region space
    glm::dvec3
        location() const;
    // returns location-based gain factor of the emitter for the current position of the listener
    float
        soundproofing_factor();
    // returns defined range of the sound
    void
        range( float const Range );
    float
        range() const;
    // the files the sound plays now, in their order: the opening bookend, if any, and the main sound. none for a sound of chunks
    std::vector<std::string>
        PlayedFiles() const;
    // sets the main sound of the emitter to specified buffer, such as one made by the code
    void
        main_buffer( audio::buffer_handle const Buffer );

// members
    float m_amplitudefactor { 1.f }; // helper, value potentially used by gain calculation
    float m_amplitudeoffset { 0.f }; // helper, value potentially used by gain calculation
    float m_frequencyfactor { 1.f }; // helper, value potentially used by pitch calculation
    float m_frequencyoffset { 0.f }; // helper, value potentially used by pitch calculation

private:
// types
    // number of emitters the renderer plays a sound with. an emitter reports back to the source at its address, so the
    // count goes with the object, not with the sounds copied into it: a copy has no emitters and starts at zero, and an
    // assignment keeps the count of the emitters still bound to the object, which take it back as they end. a count
    // copied over them (an assignment to the guard's whistle while it plays) went below zero once they did
    class play_counter {
    public:
        play_counter() = default;
        play_counter( play_counter const & ) noexcept {}
        play_counter &operator=( play_counter const & ) noexcept { return *this; }
        play_counter &operator=( int const Value ) { m_value = Value; return *this; }
        play_counter &operator+=( int const Value ) { m_value += Value; return *this; }
        int value() const { return m_value; }
    private:
        int m_value { 0 };
    };

    struct sound_data {
        audio::buffer_handle buffer;
        play_counter playing; // number of currently active sample instances
    };

    struct chunk_data {
        int threshold; // nominal point of activation for the given chunk
        float fadein; // actual activation point for the given chunk
        float fadeout; // actual end point of activation range for the given chunk
        float pitch; // base pitch of the chunk
        std::vector<audio::buffer_handle> recordings {}; // the chunk was given as a set: all recordings of it which were found
    };

    using soundchunk_pair = std::pair<sound_data, chunk_data>;

    using sound_handle = std::uint32_t;
    enum sound_id : std::uint32_t {
        begin,
        main,
        end,
        // 31 bits for index into relevant array, msb selects between the sample table and the basic array
        chunk = 1u << 31
    };

// methods
    // parameters given explicitly in the definition; an inside variant takes the others from the definition it belongs to
    enum explicit_parameter {
        explicit_offset = 0x1,
        explicit_range = 0x2,
        explicit_placement = 0x4,
        explicit_soundproofing = 0x8,
        explicit_pitchvariation = 0x10,
        explicit_startoffset = 0x20,
    };

    // the sample of the main part as the only one, where the same sample was given to the start or the end too
    void
        dropRepeatedParts();
    // imports member data pair from the provided data stream
    bool
        deserialize_mapping( cParser &Input, int const Chunkrange, std::string &Insidekeys );
    // puts the loaded sound chunks in order of their thresholds, with the ranges they're heard in
    void
        arrange_chunks( int const Chunkrange );
    // reads the samples of a sound written without a block, and the parameters which follow them
    void
        deserialize_legacy( cParser &Input, sound_type const Legacytype, int const Legacyparameters );
    // reads the block of the inside variant and adds the variant, if it's usable
    void
        deserialize_variant( cParser &Input, int const Chunkrange );
    // adds the inside variant defined by the Block, if it's usable
    void
        add_variant( cParser const &Input, std::string const &Block, int const Chunkrange );
    // imports custom soundproofing in format [ p1, p2, p3, p4, p5, p6 ]
    void
        deserialize_soundproofing( cParser &Input );
    // imports sound chunk pitch, defined with key pitchX where X = activation threshold
    void
        deserialize_chunk_pitch( cParser &Input, std::string_view const Key );
    // imports one of the floating point properties, if the key names one
    void
        deserialize_property( cParser &Input, std::string_view const Key );
    // issues contextual play commands for the audio renderer, for this definition alone
    void
        play_definition( int const Flags );
    // plays the definition or its inside variant, whichever suits the listener, crossfading them when that changes
    void
        play_variants( int const Flags );
    // gives the inside variant what it takes from this definition
    void
        sync_variant( sound_source &Variant ) const;
    // stops currently active play commands of this definition alone
    void
        stop_definition( bool const Skipend );
    // adjusts parameters of provided implementation-side sound source, for this definition alone
    void
        update_definition( audio::openal_source &Source );
    // updates the crossfade volume factor of a definition which has a variant, or is one
    void
        update_variant_fade();
    // returns true if this definition alone emits any sound
    bool
        is_definition_playing() const;
    // returns true if this definition alone has no sound buffer
    bool
        is_definition_empty() const;
    // imports the main sound: a single recording, or a set of them
    void
        deserialize_main( cParser &Input );
    // draws the recording for a new playing of the main sound from its set, unless it loops or follows an opening bookend
    void
        draw_recording();
    // imports values for initial, main and ending sounds from provided data stream
    void
        deserialize_soundset( cParser &Input );
    // issues contextual play commands for the audio renderer
    void
        play_basic();
    void
        play_combined();
    // draws the recording for a new playing of the chunk from its set, by the number drawn for all chunks of the playing
    void
        draw_chunk_recording( std::uint32_t const Index, std::optional<double> &Drawn );
    // plays the chunk of the combined sound, the first one with the opening bookend before it if there's one
    void
        play_chunk( std::uint32_t const Index );
    // calculates requested sound point, used to select specific sample from the sample table
    float
        compute_combined_point() const;
    // the updates of a basic sound: of an emitter which plays, and of one which wasn't yet started
    void
        update_basic( audio::openal_source &Source );
    void
        update_basic_playing( audio::openal_source &Source );
    void
        start_basic( audio::openal_source &Source );
    // the updates of a combined sound: of an emitter which plays, and of one which wasn't yet started
    void
        update_combined( audio::openal_source &Source );
    void
        update_combined_playing( audio::openal_source &Source );
    void
        start_combined( audio::openal_source &Source );
    // returns: true for a looped or exclusive sound chunk which doesn't cover the current value of the controlling variable
    bool
        is_chunk_out_of_range( sound_handle const Sound ) const;
    // passes the sound properties to the emitter and starts its playback, or gives back the count of the sound if it can't
    void
        start_playback( audio::openal_source &Source, sound_handle const Sound );
    void
        update_crossfade( sound_handle const Chunk );
    void
        update_counter( sound_handle const Sound, int const Value );
    // returns: the sound whose play counter the given emitter holds, for an emitter that has stopped
    sound_handle
        finished_sound( audio::openal_source const &Source ) const;
    void
        update_location();
    // potentially updates area-based gain factor of the source. returns: true if location has changed
    bool
        update_soundproofing();
    void
        insert( sound_handle const Sound );
    template <std::forward_iterator Iterator_>
    void
        insert( Iterator_ First, Iterator_ Last ) {
            // the renderer queues only the sounds which have an AL buffer. one without (its file failed to decode in the
            // background, or no buffer could be made) is left out here too, so the emitter's sequence is what it plays:
            // the sounds of a sequence hand the play counter on as the emitter moves to the next one, and a sound the
            // renderer skipped would leave the count on one sound and take it off another
            uint32_sequence sounds;
            std::copy_if(
                First, Last,
                std::back_inserter( sounds ),
                [&]( sound_handle const &soundhandle ) {
                    return audio::renderer.buffer( sound( soundhandle ).buffer ).id != audio::null_resource; } );
            if( sounds.empty() ) {
                // nothing to play, as with no audio device. the emitter fails to start and gives its count back
                sounds.assign( First, Last );
            }
            update_counter( sounds.front(), 1 );
            std::vector<audio::buffer_handle> buffers;
            std::ranges::transform(
                sounds,
                std::back_inserter( buffers ),
                [&]( sound_handle const &soundhandle ) {
                    return sound( soundhandle ).buffer; } );
            audio::renderer.insert( std::begin( buffers ), std::end( buffers ), this, sounds ); }
    sound_data &
        sound( sound_handle const Sound );
    sound_data const &
        sound( sound_handle const Sound ) const;

// members
    TDynamicObject const * m_owner { nullptr }; // optional, the vehicle carrying this sound source
    glm::vec3 m_offset; // relative position of the source, either from the owner or the region centre
    sound_placement m_placement;
    float m_range { 50.f }; // audible range of the emitted sounds
    std::string m_name;
    int m_flags {}; // requested playback parameters
    sound_properties m_properties; // current properties of the emitted sounds
    float m_pitchvariation {}; // emitter-specific shift for base pitch
    float m_startoffset {}; // emitter-specific shift for playback starting point
    bool m_stop { false }; // indicates active sample instances should be terminated
    bool m_playbeginning { true }; // indicates started sounds should be preceeded by opening bookend if there's one
    std::array<sound_data, 3> m_sounds { {} }; // basic sounds emitted by the source, main and optional bookends
    std::vector<audio::buffer_handle> m_recordings; // the main sound was given as a set: all recordings of it which were found
    std::vector<soundchunk_pair> m_soundchunks; // table of samples activated when associated variable is within certain range
    bool m_soundchunksempty { true }; // helper, cached check whether sample table is linked with any actual samples
    int m_crossfaderange {}; // range of transition from one chunk to another
    std::optional< std::array<float, 6> > m_soundproofing; // custom soundproofing parameters
    float rolloffInside { -1.f }; // how fast the sound fades with the distance when heard inside its owner; -1: as heard outside
    float rolloffTrimInside { 1.f }; // the volume trim going with rolloffInside
    int m_explicit {}; // parameters given explicitly in the definition, combination of explicit_parameter flags
    // optional inside variant, played instead of this definition when the listener is enclosed in its vehicle (at most one;
    // a vector, as the type isn't complete yet)
    std::vector<sound_source> m_variants;
    bool m_isvariant { false }; // this definition is an inside variant of another one
    // crossfade state of a definition which has a variant, or is one
    bool m_variantchosen { true }; // the definition is the one chosen for the listener
    double m_variantswitchtime { -1.0e9 }; // audio time of the last change of the chosen definition, the start of the crossfade
    float m_variantgain { 1.f }; // current crossfade volume factor
};

// owner setter/getter
inline void sound_source::owner( TDynamicObject const *Owner ) { m_owner = Owner; }
inline TDynamicObject const * sound_source::owner() const { return m_owner; }
// sound source offset setter/getter
inline void sound_source::offset( glm::vec3 const Offset ) { m_offset = Offset; }
inline glm::vec3 const & sound_source::offset() const { return m_offset; }
// sound source name setter/getter
inline void sound_source::name( std::string_view const Name ) { m_name = Name; }
inline std::string const & sound_source::name() const { return m_name; }
// playback starting point shift setter/getter
inline void sound_source::start( float const Offset ) { m_startoffset = Offset; }
inline float const & sound_source::start() const { return m_startoffset; }
// custom soundproofing setter/getter
inline auto & sound_source::soundproofing() { return m_soundproofing; }
inline auto const & sound_source::soundproofing() const { return m_soundproofing; }


// collection of sound sources present in the scene
class sound_table : public basic_table<sound_source> {

};
