/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"

#include "audio/sound.h"
#include "utilities/parser.h"
#include "utilities/datanumber.h"
#include "utilities/Globals.h"
#include "vehicle/Camera.h"
#include "vehicle/Train.h"
#include "vehicle/DynObj.h"
#include "simulation/simulation.h"
#include "audio/audiorenderer_extra.h"
#include "physics/vehicle.h"

// constructors
sound_source::sound_source( sound_placement const Placement, float const Range ) :
    m_placement( Placement ),
    m_range( Range )
{}

// destructor
sound_source::~sound_source() {

    audio::renderer.erase( this );
}

// restores state of the class from provided data stream
sound_source &
sound_source::deserialize( std::string const &Input, sound_type const Legacytype, int const Legacyparameters ) {
	auto cp = cParser{ Input };
    return deserialize( cp, Legacytype, Legacyparameters );
}

sound_source &
sound_source::deserialize( cParser &Input, sound_type const Legacytype, int const Legacyparameters, int const Chunkrange ) {

    // cache parser config, as it may change during deserialization
    auto const inputautoclear { Input.autoclear() };

    Input.getTokens( 1, true, "\n\r\t ,;" );
    if( Input.peek() == "{" ) {
        // block type config
        while( true == deserialize_mapping( Input ) ) {
            // all work done by while()
        }

        if( false == m_soundchunks.empty() ) {
            // arrange loaded sound chunks in requested order
            std::ranges::sort(
                m_soundchunks, []( soundchunk_pair const &Left, soundchunk_pair const &Right ) {
                    return Left.second.threshold < Right.second.threshold; } );
            // calculate and cache full range points for each chunk, including crossfade sections:
            // on the far end the crossfade section extends to the threshold point of the next chunk...
            for( std::size_t idx = 0; idx < m_soundchunks.size() - 1; ++idx ) {
                m_soundchunks[ idx ].second.fadeout = static_cast<float>(m_soundchunks[ idx + 1 ].second.threshold);
/*
                m_soundchunks[ idx ].second.fadeout =
                    interpolate<float>(
                        m_soundchunks[ idx ].second.threshold,
                        m_soundchunks[ idx + 1 ].second.threshold,
                        m_crossfaderange * 0.01f );
*/
            }
            //  ...and on the other end from the threshold point back into the range of previous chunk
            m_soundchunks.front().second.fadein = static_cast<float>(std::max( 0, m_soundchunks.front().second.threshold ));
//            m_soundchunks.front().second.fadein = m_soundchunks.front().second.threshold;
            for( std::size_t idx = 1; idx < m_soundchunks.size(); ++idx ) {
                auto const previouschunkwidth { m_soundchunks[ idx ].second.threshold - m_soundchunks[ idx - 1 ].second.threshold };
                m_soundchunks[ idx ].second.fadein = static_cast<float>(m_soundchunks[ idx ].second.threshold) - 0.01f * static_cast<float>(m_crossfaderange) * static_cast<float>(previouschunkwidth);
/*
                m_soundchunks[ idx ].second.fadein =
                    interpolate<float>(
                        m_soundchunks[ idx ].second.threshold,
                        m_soundchunks[ idx - 1 ].second.threshold,
                        m_crossfaderange * 0.01f );
*/
            }
            m_soundchunks.back().second.fadeout = static_cast<float>(std::max( Chunkrange, m_soundchunks.back().second.threshold ));
//            m_soundchunks.back().second.fadeout = m_soundchunks.back().second.threshold;
            // test if the chunk table contains any actual samples while at it
            for( auto &[chunkbuffer, chunkdata] : m_soundchunks ) {
                if( chunkbuffer.buffer != null_handle ) {
                    m_soundchunksempty = false;
                    break;
                }
            }
        }
    }
    else {
        // legacy type config

        // set the parser to preserve retrieved tokens, so we don't need to mess with separately passing the initial read
        Input.autoclear( false );

        switch( Legacytype ) {
            case sound_type::single: {
                // single sample only
                m_sounds[ main ].buffer = audio::renderer.fetch_buffer( deserialize_random_set( Input, "\n\r\t ,;" ) );
                break;
            }
            case sound_type::multipart: {
                // three samples: start, middle, stop
                for( auto &sound : m_sounds ) {
                    sound.buffer = audio::renderer.fetch_buffer( deserialize_random_set( Input, "\n\r\t ,;" ) );
                }
                break;
            }
            default: {
                break;
            }
        }

        if (Legacyparameters & sound_parameters::range && Input.getTokens( 1, false )) {
            Input >> m_range;
        }
        if (Legacyparameters & sound_parameters::amplitude && Input.getTokens( 2, false )) {
            Input
                >> m_amplitudefactor
                >> m_amplitudeoffset;
        }
        if (Legacyparameters & sound_parameters::frequency && Input.getTokens( 2, false )) {
            Input
                >> m_frequencyfactor
                >> m_frequencyoffset;
        }
    }
    // restore parser behaviour
    Input.autoclear( inputautoclear );

    // catch and correct oddball cases with the same sample assigned as all parts of multipart sound
    if( m_sounds[ begin ].buffer == m_sounds[ main ].buffer ) {
        m_sounds[ begin ].buffer = null_handle;
    }
    if( m_sounds[ end ].buffer == m_sounds[ main ].buffer ) {
        m_sounds[ end ].buffer = null_handle;
    }

    return *this;
}

namespace {

// the threshold of the chunk a numbered key of a sound is for (soundN:, pitchN:). a key whose number can't be read
// ("sound-:") is logged and gives nothing: the entry is left out, rather than taken as 0, where it would retune the
// chunk of sound0: or put a second one at its threshold
std::optional<int> chunk_threshold( std::string const &Key, cParser const &Input ) {
    auto const number { data_number::numbered_key( Key ) };
    if( false == number.value.has_value() ) {
        ErrorLog( std::format( R"(Bad data: the key "{}" in {} has no number to read, the entry is left out)", Key, data_number::where( Input ) ), logtype::sound );
    }
    return number.value;
}

// a chunk of the sound read from Files at the Threshold, none for a key without a number
template<typename Chunks_>
void add_chunk( Chunks_ &Chunks, std::optional<int> const Threshold, std::string const &Files ) {
    if( false == Threshold.has_value() ) {
        return;
    }
    Chunks.emplace_back( typename Chunks_::value_type {
        // sound data
        { audio::renderer.fetch_buffer( Files ), {} },
        // chunk data
        { *Threshold, 0, 0, 1.f } } );
}

} // namespace

// imports member data pair from the config file
bool
sound_source::deserialize_mapping( cParser &Input ) {
    // token can be a key or block end
    std::string const key { Input.getToken<std::string>( true, "\n\r\t  ,;[]" ) };

    if( true == key.empty() || key == "}" ) { return false; }

    // if not block end then the key is followed by assigned value or sub-block
    if( key == "soundmain:" ) {
        sound( sound_id::main ).buffer = audio::renderer.fetch_buffer( deserialize_random_set( Input, "\n\r\t ,;" ) );
    }
    else if( key == "soundset:" ) {
        deserialize_soundset( Input );
    }
    else if( key == "soundbegin:" ) {
        sound( sound_id::begin ).buffer = audio::renderer.fetch_buffer( deserialize_random_set( Input, "\n\r\t ,;" ) );
    }
    else if( key == "soundend:" ) {
        sound( sound_id::end ).buffer = audio::renderer.fetch_buffer( deserialize_random_set( Input, "\n\r\t ,;" ) );
    }
    else if( key == "soundproofing:" ) {
        // custom soundproofing in format [ p1, p2, p3, p4, p5, p6 ]
        Input.getTokens( 6, false, "\n\r\t ,;[]" );
        std::array<float, 6> soundproofing;
        Input
            >> soundproofing[ 0 ]
            >> soundproofing[ 1 ]
            >> soundproofing[ 2 ]
            >> soundproofing[ 3 ]
            >> soundproofing[ 4 ]
            >> soundproofing[ 5 ];
        for( auto & soundproofingelement : soundproofing ) {
            if( soundproofingelement != -1.f ) {
                soundproofingelement = std::sqrt( std::clamp( soundproofingelement, 0.f, 1.f ) );
            }
        }
        m_soundproofing = soundproofing;
    }
    else if( key.starts_with("sound") ) {
        // sound chunks, defined with key soundX where X = activation threshold
        auto const indexstart { key.find_first_of( "-1234567890" ) };
        if( indexstart != std::string::npos ) {
            // NOTE: we'll sort the chunks at the end of deserialization
            auto const threshold { chunk_threshold( key, Input ) };
            add_chunk( m_soundchunks, threshold, deserialize_random_set( Input, "\n\r\t ,;" ) );
        }
    }
    else if( key == "pitchvariation:" ) {
        auto const variation {
            std::clamp(
                Input.getToken<float>( false, "\n\r\t ,;" ),
                0.0f, 1.0f )
            * 100.0f / 2.0f };
        m_pitchvariation = variation == 0.0f ? 1.0f : 0.01f * static_cast<float>(LocalRandom(100.0 - variation, 100.0 + variation));
    }
    else if( key == "startoffset:" ) {
        m_startoffset =
            std::clamp(
                Input.getToken<float>( false, "\n\r\t ,;" ),
                0.0f, 1.0f );
    }
	else if ( key.starts_with("pitch") ) {
        // sound chunk pitch, defined with key pitchX where X = activation threshold
        auto const indexstart { key.find_first_of( "-1234567890" ) };
        if( indexstart != std::string::npos ) {
            // a key without a number to read gives nothing, which matches no chunk: its pitch is read and dropped
            auto const index { chunk_threshold( key, Input ) };
            auto const pitch { Input.getToken<float>( false, "\n\r\t ,;" ) };
            for( auto &[chunkbuffer, chunkdata] : m_soundchunks ) {
                if( chunkdata.threshold == index ) {
                    chunkdata.pitch = pitch > 0.f ? pitch : 1.f;
                    break;
                }
            }
        }
    }
    else if( key == "crossfade:" ) {
        // for combined sounds, percentage of assigned range allocated to crossfade sections
        Input.getTokens( 1, "\n\r\t ,;" );
        Input >> m_crossfaderange;
        m_crossfaderange = std::clamp( m_crossfaderange, 0, 100 );
    }
    else if( key == "placement:" ) {
        using enum sound_placement;
        auto const value { Input.getToken<std::string>( true, "\n\r\t ,;" ) };
        std::map<std::string, sound_placement, std::less<>> const placements {
            { "internal", internal },
            { "engine", engine },
            { "external", external },
            { "custom", custom },
            { "general", general } };
        auto lookup{ placements.find( value ) };
        if( lookup != placements.end() ) {
            m_placement = lookup->second;
        }
    }
    else if( key == "offset:" ) {
        // point in 3d space, in format [ x, y, z ]
        Input.getTokens( 3, false, "\n\r\t ,;[]" );
        Input
            >> m_offset.x
            >> m_offset.y
            >> m_offset.z;
    }
    else {
        // floating point properties
        std::map<std::string, float &, std::less<>> const properties {
            { "frequencyfactor:", m_frequencyfactor },
            { "frequencyoffset:", m_frequencyoffset },
            { "amplitudefactor:", m_amplitudefactor },
            { "amplitudeoffset:", m_amplitudeoffset },
            { "range:", m_range } };

        auto lookup { properties.find( key ) };
        if( lookup != properties.end() ) {
            Input.getTokens( 1, false, "\n\r\t ,;" );
            Input >> lookup->second;
        }
    }

    return true; // return value marks a [ key: value ] pair was extracted, nothing about whether it's recognized
}

// imports values for initial, main and ending sounds from provided data stream
void
sound_source::deserialize_soundset( cParser &Input ) {

    auto const soundset { deserialize_random_set( Input, "\n\r\t ,;" ) };
    // split retrieved set
    cParser setparser( soundset );
    sound( sound_id::begin ).buffer = audio::renderer.fetch_buffer( setparser.getToken<std::string>( true, "|" ) );
    sound( sound_id::main ).buffer  = audio::renderer.fetch_buffer( setparser.getToken<std::string>( true, "|" ) );
    sound( sound_id::end ).buffer   = audio::renderer.fetch_buffer( setparser.getToken<std::string>( true, "|" ) );
}

// sends content of the class in legacy (text) format to provided stream
// NOTE: currently exports only the main sound
void
sound_source::export_as_text( std::ostream &Output ) const {

    if( sound( sound_id::main ).buffer == null_handle ) { return;  }

    // generic node header
    Output
        << "node "
        // visibility
        << m_range << ' '
        << 0 << ' '
        // name
        << m_name << ' ';
    // sound node header
    Output
        << "sound ";
    // location
    Output
        << m_offset.x << ' '
        << m_offset.y << ' '
        << m_offset.z << ' ';
    // sound data
    auto soundfile { audio::renderer.buffer( sound( sound_id::main ).buffer ).name };
    if( soundfile.find( paths::sounds ) == 0 ) {
        // don't include 'sounds/' in the path
        soundfile.erase( 0, std::string{ paths::sounds }.size() );
    }
    Output
        << soundfile << ' ';
    // footer
    Output
        << "endsound"
        << "\n";
}

// copies list of sounds from provided source
sound_source &
sound_source::copy_sounds( sound_source const &Source ) {

    m_sounds = Source.m_sounds;
    m_soundchunks = Source.m_soundchunks;
    m_soundchunksempty = Source.m_soundchunksempty;
    // the playback counters of the provided source aren't copied, see play_counter
    return *this;
}

// issues contextual play commands for the audio renderer
void
sound_source::play( int const Flags ) {

    if( false == Global.bSoundEnabled
     || true == empty() ) {
        // if the sound is disabled altogether or nothing can be emitted from this source, no point wasting time
        return;
    }

    // NOTE: we cache the flags early, even if the sound is out of range, to mark activated event sounds 
    m_flags = Flags;

    if( m_range != -1 ) {
        auto const cutoffrange { std::abs( m_range * 5 ) };
		if( glm::length2( location() - Global.pCamera.Pos ) > std::min( sq(2750.f), sq(cutoffrange) ) ) {
            // while we drop sounds from beyond sensible and/or audible range
            // we act as if it was activated normally, meaning no need to include the opening bookend in subsequent calls
            m_playbeginning = false;
            return;
        }
    }

    // initialize emitter-specific pitch variation if it wasn't yet set
    if( m_pitchvariation == 0.f ) {
        m_pitchvariation = 0.01f * static_cast<float>( LocalRandom( 97.5, 102.5 ) );
    }
/*
    if( ( ( m_flags & sound_flags::exclusive ) != 0 )
     && ( sound( sound_id::end ).playing > 0 ) ) {
        // request termination of the optional ending bookend for single instance sounds
        m_stopend = true;
    }
*/
    // determine sound category
    // TBD, TODO: user-configurable
    m_properties.category = m_owner ? sound_category::vehicle : m_range < 0 ? sound_category::ambient : sound_category::local;

    if( sound( sound_id::main ).buffer != null_handle ) {
        // basic variant: single main sound, with optional bookends
        play_basic();
    }
    else {
        // combined variant, main sound consists of multiple chunks, with optional bookends
        play_combined();
    }
}

void
sound_source::play_basic() {

    if( false == is_playing() ) {
        // dispatch appropriate sound
        if( true == m_playbeginning
         && sound(sound_id::begin).buffer != null_handle) {
            std::vector sounds { sound_id::begin, sound_id::main };
            insert( std::begin( sounds ), std::end( sounds ) );
            m_playbeginning = false;
        }
        else {
            insert( sound_id::main );
        }
    }
    else {
        // for single part non-looping samples we allow spawning multiple instances, if not prevented by set flags
        if( (m_flags & (sound_flags::exclusive | sound_flags::looping)) == 0
         && sound(sound_id::begin).buffer == null_handle) {
            insert( sound_id::main );
        }
    }
}

void
sound_source::play_combined() {
    // combined sound consists of table od samples, each sample associated with certain range of values of controlling variable
    // current value of the controlling variable is passed to the source with pitch() call
    auto const soundpoint { compute_combined_point() };
    for( std::uint32_t idx = 0; idx < m_soundchunks.size(); ++idx ) {

        auto const &[chunkbuffer, chunkdata]{ m_soundchunks[ idx ] };
        // a chunk covers range from fade in point, where it starts rising in volume over crossfade distance,
        // lasts until fadeout - crossfade distance point, past which it grows quiet until fade out point where it ends
        if( soundpoint < chunkdata.fadein )  { break; }
        if( soundpoint >= chunkdata.fadeout ) { continue; }
        
        if( chunkbuffer.buffer == null_handle || ( (m_flags & (sound_flags::exclusive | sound_flags::looping)) != 0
           && chunkbuffer.playing > 0 ) ) {
            // combined sounds only play looped, single copy of each activated chunk
            continue;
        }

        if( idx > 0 ) {
            insert( sound_id::chunk | idx );
        }
        else {
            // initial chunk requires some safety checks if the optional bookend is present,
            // so we don't queue another instance while the bookend is still playing
            if( sound( sound_id::begin ).buffer == null_handle ) {
                // no bookend, safe to play the chunk
                insert( sound_id::chunk | idx );
            }
            else {
                // branches:
                // beginning requested, not playing; queue beginning and chunk
                // beginning not requested, not playing; queue chunk
                // otherwise skip, one instance is already in the audio queue
                if( sound( sound_id::begin ).playing == 0 ) {
                    if( true == m_playbeginning ) {
                        std::vector<sound_handle> sounds{ sound_id::begin, sound_id::chunk | idx };
                        insert( std::begin( sounds ), std::end( sounds ) );
                        m_playbeginning = false;
                    }
                    else {
                        insert( sound_id::chunk | idx );
                    }
                }
            }
        }
    }
}

// calculates requested sound point, used to select specific sample from the sample table
float
sound_source::compute_combined_point() const {

    return (
        m_properties.pitch <= 1.f ?
            // most sounds use 0-1 value range, we clamp these to 0-99 to allow more intuitive sound definition in .mmd files
            std::clamp( m_properties.pitch, 0.f, 0.99f ) :
            std::max( 0.f, m_properties.pitch )
        ) * 100.f;
}

// maintains playback of sounds started by event
void
sound_source::play_event() {

    if( true == TestFlag( m_flags, sound_flags::event | sound_flags::looping ) ) {
        // events can potentially start scenery sounds out of the sound's audible range
        // such sounds are stopped on renderer side, but unless stopped by the simulation keep their activation flags
        // we use this to discern event-started sounds which should be re-activated if the listener gets close enough
        play( m_flags );
    }
}

// stops currently active play commands controlled by this emitter
void
sound_source::stop( bool const Skipend ) {

    // if the source was stopped on simulation side, we should play the opening bookend next time it's activated
    m_playbeginning = true;
    // clear the event flags to discern between manual stop and out-of-range/sound-end stop
    m_flags = 0;

    if( false == is_playing() ) { return; }

    m_stop = true;

    if( false == Skipend
     && sound(sound_id::end).buffer != null_handle
	    /*     && ( sound( sound_id::end ).buffer != sound( sound_id::main ).buffer ) */ // end == main can happen in malformed legacy cases
     && sound(sound_id::end).playing < 2 ) { // allows potential single extra instance to account for longer overlapping sounds
        // spawn potentially defined sound end sample, if the emitter is currently active
        insert( sound_id::end );
    }
}

// adjusts parameters of provided implementation-side sound source
void
sound_source::update( audio::openal_source &Source ) {

    if( m_owner != nullptr
     && false == m_owner->bEnabled ) {
        // terminate the sound if the owner is gone
        // TBD, TODO: replace with a listener pattern to receive vehicle removal and cab change events and such?
        m_stop = true;
    }

    if( sound( sound_id::main ).buffer != null_handle ) {
        // basic variant: single main sound, with optional bookends
        update_basic( Source );
        return;
    }
    if( false == m_soundchunksempty ) {
        // combined variant, main sound consists of multiple chunks, with optional bookends
        update_combined( Source );
        return;
    }
}

void
sound_source::update_basic( audio::openal_source &Source ) {

    if( true == Source.is_playing ) {

        auto const soundhandle { Source.sounds[ Source.sound_index ] };

        if( sound( sound_id::begin ).buffer != null_handle ) {
            // potentially a multipart sound
            // detect the moment when the sound moves from startup sample to the main
            if( true == Source.sound_change ) {
                // when it happens update active sample counters, and potentially activate the looping
                if( soundhandle == sound_id::main ) {
                    update_counter( sound_id::begin, -1 );
                }
                update_counter( soundhandle, 1 );
                Source.loop( soundhandle == sound_id::main ? TestFlag(m_flags, sound_flags::looping) : false );
            }
        }

        if( true == m_stop
         && soundhandle != sound_id::end ) {
            // kill the sound if stop was requested, unless it's sound bookend sample
            update_counter( soundhandle, -1 );
            Source.stop();
            m_stop = is_playing(); // end the stop mode when all active sounds are dead
            return;
        }
/*
        if( ( true == m_stopend )
         && ( soundhandle == sound_id::end ) ) {
            // kill the sound if it's the bookend sample and stopping it was requested
            Source.stop();
            update_counter( sound_id::end, -1 );
            if( sound( sound_id::end ).playing == 0 ) {
                m_stopend = false;
            }
            return;
        }
*/
        // check and update if needed current sound properties
        update_location();
        update_soundproofing();
        Source.sync_with( m_properties );
        if( Source.sync != sync_state::good ) {
            // if the sync went wrong we let the renderer kill its part of the emitter, and update our playcounter(s) to match
            update_counter( soundhandle, -1 );
        }

    }
    else {
        // if the emitter isn't playing it's either done or wasn't yet started
        // we can determine this from number of processed buffers
        if( Source.sound_index != Source.sounds.size() ) {
            // the emitter wasn't yet started
            auto const soundhandle { Source.sounds[ Source.sound_index ] };
            // emitter initialization
            // main sample can be optionally set to loop
            Source.loop( soundhandle == sound_id::main ? TestFlag(m_flags, sound_flags::looping) : false );
            Source.range( m_range );
            Source.pitch( m_pitchvariation );
            update_location();
            update_soundproofing();
            Source.sync_with( m_properties );
            if( Source.sync == sync_state::good ) {
                // all set, start playback
                Source.play();
                if( false == Source.is_playing ) {
                    // if the playback didn't start update the state counter
                    update_counter( soundhandle, -1 );
                }
            }
            else {
                // if the initial sync went wrong we skip the activation so the renderer can clean the emitter on its end
                update_counter( soundhandle, -1 );
            }
        }
        else {
            // the emitter is either all done or was terminated early
            update_counter( finished_sound( Source ), -1 );
            /*
            for( auto &soundchunk : m_soundchunks ) {
                soundchunk.first.playing = 0;
            }
            */
        }
    }
}

void
sound_source::update_combined( audio::openal_source &Source ) {

    if( true == Source.is_playing ) {

        auto const soundhandle { Source.sounds[ Source.sound_index ] };

        if( sound( sound_id::begin ).buffer != null_handle ) {
            // potentially a multipart sound
            // detect the moment when the sound moves from startup sample to the main
            if( true == Source.sound_change ) {
                // when it happens update active sample counters, and activate the looping
                update_counter( sound_id::begin, -1 );
                update_counter( soundhandle, 1 );
                Source.loop( true );
            }
        }

        if( true == m_stop
         && soundhandle != sound_id::end ) {
            // kill the sound if stop was requested, unless it's sound bookend sample
            Source.stop();
            update_counter( soundhandle, -1 );
            if( false == is_playing() ) {
                m_stop = false;
            }
            return;
        }
/*
        if( ( true == m_stopend )
         && ( soundhandle == sound_id::end ) ) {
            // kill the sound if it's the bookend sample and stopping it was requested
            Source.stop();
            update_counter( sound_id::end, -1 );
            if( sound( sound_id::end ).playing == 0 ) {
                m_stopend = false;
            }
            return;
        }
*/
        if( ( soundhandle & sound_id::chunk ) != 0 ) {
            // for sound chunks, test whether the chunk should still be active given current value of the controlling variable
            if( ( m_flags & ( sound_flags::exclusive | sound_flags::looping ) ) != 0 ) {
                auto const soundpoint { compute_combined_point() };
                auto const &[chunkbuffer, chunkdata]{ m_soundchunks[ soundhandle ^ sound_id::chunk ] };
                if( soundpoint < chunkdata.fadein
                 || soundpoint >= chunkdata.fadeout ) {
                    Source.stop();
                    update_counter( soundhandle, -1 );
                    return;
                }
            }
        }

        // check and update if needed current sound properties
        update_location();
        update_soundproofing();
        // pitch and volume are adjusted on per-chunk basis
        // since they're relative to base values, backup these...
        auto const baseproperties = m_properties;
        // ...adjust per-chunk parameters...
        update_crossfade( soundhandle );
        // ... pass the parameters to the audio renderer...
        Source.sync_with( m_properties );
        if( Source.sync != sync_state::good ) {
            // if the sync went wrong we let the renderer kill its part of the emitter, and update our playcounter(s) to match
            update_counter( soundhandle, -1 );
        }
        // ...and restore base properties
        m_properties = baseproperties;
    }
    else {
        // if the emitter isn't playing it's either done or wasn't yet started
        // we can determine this from number of processed buffers
        if( Source.sound_index != Source.sounds.size() ) {
            // the emitter wasn't yet started
            auto const soundhandle { Source.sounds[ Source.sound_index ] };
            // emitter initialization
            if( soundhandle != sound_id::begin
             && soundhandle != sound_id::end
             && true == TestFlag(m_flags, sound_flags::looping) ) {
                // main sample can be optionally set to loop
                Source.loop( true );
            }
            Source.range( m_range );
            Source.pitch( m_pitchvariation );
            update_location();
            update_soundproofing();
            // pitch and volume are adjusted on per-chunk basis
            auto const baseproperties = m_properties;
            update_crossfade( soundhandle );
            Source.sync_with( m_properties );
            if( Source.sync == sync_state::good ) {
                // all set, start playback
                Source.play();
                if( false == Source.is_playing ) {
                    // if the playback didn't start update the state counter
                    update_counter( soundhandle, -1 );
                }
            }
            else {
                // if the initial sync went wrong we skip the activation so the renderer can clean the emitter on its end
                update_counter( soundhandle, -1 );
            }
            m_properties = baseproperties;
        }
        else {
            // the emitter is either all done or was terminated early
            update_counter( finished_sound( Source ), -1 );
        }
    }
}

// returns: the sound whose play counter the given emitter holds, for an emitter that has stopped
sound_source::sound_handle
sound_source::finished_sound( audio::openal_source const &Source ) const {
    // the only sequence of more than one sound is the opening bookend followed by the main sound or a chunk, and the
    // counter moves from the bookend to the next sound once the playing emitter is seen to change sound. a change flag on
    // a stopped emitter means the bookend and the sound after it were both done since the previous update (a long frame,
    // or the output device lost, which stops every source), so the counter is still held by the bookend: the sound the
    // renderer leaves in the sequence never got it
    return (
        Source.sound_change ?
            sound_id::begin :
            Source.sounds[ Source.sound_index - 1 ] );
}

void
sound_source::update_crossfade( sound_handle const Chunk ) {

    if( ( Chunk & sound_id::chunk ) == 0 ) {
        // bookend sounds are played at their base pitch
        m_properties.pitch = 1.f;
        return;
    }

    auto const soundpoint { compute_combined_point() };

    // NOTE: direct access to implementation details ahead, kinda fugly
    auto const chunkindex { Chunk ^ sound_id::chunk };
    auto const &chunkdata { m_soundchunks[ chunkindex ].second };

    // relative pitch adjustment
    // pitch of each chunk is modified based on ratio of the chunk's pitch to that of its neighbour
    if( soundpoint < static_cast<float>(chunkdata.threshold) ) {

        if( chunkindex > 0 ) {
            // interpolate between the pitch of previous chunk and this chunk's base pitch,
            // based on how far the current soundpoint is in the range of previous chunk
            auto const &previouschunkdata{ m_soundchunks[ chunkindex - 1 ].second };
            m_properties.pitch =
                std::lerp(
                    previouschunkdata.pitch / chunkdata.pitch,
                    1.f,
                    std::clamp(
                        ( soundpoint - static_cast<float>(previouschunkdata.threshold) ) / ( static_cast<float>(chunkdata.threshold - previouschunkdata.threshold) ),
                        0.f, 1.f ) );
        }
    }
    else {

        if( chunkindex < m_soundchunks.size() - 1 ) {
            // interpolate between this chunk's base pitch and the pitch of next chunk
            // based on how far the current soundpoint is in the range of this chunk
            auto const &nextchunkdata { m_soundchunks[ chunkindex + 1 ].second };
            m_properties.pitch =
                std::lerp(
                    1.f,
                    nextchunkdata.pitch / chunkdata.pitch,
                    std::clamp(
                        ( soundpoint - static_cast<float>(chunkdata.threshold) ) / ( static_cast<float>(nextchunkdata.threshold - chunkdata.threshold) ),
                        0.f, 1.f ) );
        }
        else {
            // pitch of the last (or the only) chunk remains fixed throughout
            m_properties.pitch = 1.f;
        }
    }
    // if there's no crossfade sections, our work is done
    if( m_crossfaderange == 0 ) { return; }

    if( chunkindex > 0 ) {
        // chunks other than the first can have fadein
        auto const fadeinwidth { chunkdata.threshold - chunkdata.fadein };
        if( soundpoint < static_cast<float>(chunkdata.threshold) ) {
            float lineargain =
                std::lerp(
                    0.f, 1.f,
                    std::clamp(
                        ( soundpoint - chunkdata.fadein ) / fadeinwidth,
                        0.f, 1.f ) );
            m_properties.gain *=
                static_cast<float>(lineargain /
                (1 + (1 - lineargain) * -0.57)); // approximation of logarytmic fade in
            return;
        }
    }
    if( chunkindex < m_soundchunks.size() - 1 ) {
        // chunks other than the last can have fadeout
        // TODO: cache widths in the chunk data struct?
        // fadeout point of this chunk and activation threshold of the next are the same
        // fadein range of the next chunk and the fadeout of the processed one are the same
        auto const fadeoutwidth { chunkdata.fadeout - m_soundchunks[ chunkindex + 1 ].second.fadein };
        auto const fadeoutstart { chunkdata.fadeout - fadeoutwidth };
        if( soundpoint > fadeoutstart ) {
			float lineargain =
                std::lerp(
                    0.f, 1.f,
                    std::clamp(
                        ( soundpoint - fadeoutstart ) / fadeoutwidth,
                        0.f, 1.f ) );
            m_properties.gain *= static_cast<float>((-lineargain + 1) /
                                 (1 + lineargain * -0.57)); // approximation of logarytmic fade out
            return;
        }
    }
}

// sets base volume of the emiter to specified value
sound_source &
sound_source::gain( float const Gain ) {

    m_properties.gain = std::clamp( Gain, 0.f, 2.f );
    return *this;
}

// returns current base volume of the emitter
float
sound_source::gain() const {

    return m_properties.gain;
}

// sets base pitch of the emitter to specified value
sound_source &
sound_source::pitch( float const Pitch ) {

    m_properties.pitch = Pitch;
    return *this;
}

bool
sound_source::empty() const {

    // NOTE: we test only the main sound, won't bother playing potential bookends if this is missing
    return sound(sound_id::main).buffer == null_handle && m_soundchunksempty;
}

// returns true if the source is emitting any sound
bool
sound_source::is_playing( bool const /*Includesoundends*/ ) const {

    auto isplaying { sound(sound_id::begin).playing > 0 || sound(sound_id::main).playing > 0 };
    if( false == isplaying
     && false == m_soundchunks.empty() ) {
        // for emitters with sample tables check also if any of the chunks is active
        for( auto const &[chunkbuffer, chunkdata] : m_soundchunks ) {
            if( chunkbuffer.playing > 0 ) {
                isplaying = true;
                break; // one will do
            }
        }
    }
    return isplaying;
}

// returns true if the source uses sample table
bool
sound_source::is_combined() const {

    return !m_soundchunks.empty() && sound(sound_id::main).buffer == null_handle;
}

// returns true if specified buffer is one of the optional bookends
bool
sound_source::is_bookend( audio::buffer_handle const Buffer ) const {

    return sound(sound_id::begin).buffer == Buffer || sound(sound_id::end).buffer == Buffer;
}

// returns true if the source has optional bookends
bool
sound_source::has_bookends() const {

    return sound(sound_id::begin).buffer != null_handle && sound(sound_id::end).buffer != null_handle;
}

// returns location of the sound source in simulation region space
glm::dvec3
sound_source::location() const {

    if( m_owner == nullptr ) {
        // if emitter isn't attached to any vehicle the offset variable defines location in region space
        return { m_offset };
    }
    // otherwise combine offset with the location of the carrier
    return {
        m_owner->GetPosition()
        + m_owner->VectorLeft() * (double)m_offset.x
        + m_owner->VectorUp() * (double)m_offset.y
        + m_owner->VectorFront() * (double)m_offset.z };
}

// returns location-based gain factor of the emitter for the current position of the listener
float
sound_source::soundproofing_factor() {

    // NOTE: the calculation needs the listener to be assigned to a vehicle or in one of the outside views.
    // this may not be the case yet when we're called from vehicle update, as the global camera data is refreshed later in the frame
    if( FreeFlyModeFlag || Global.CabWindowOpen || Global.pCamera.m_owner != nullptr ) {
        update_soundproofing();
    }
    return m_properties.soundproofing;
}

void
sound_source::range( float const Range ) {

    m_range = Range;
}

// returns defined range of the sound
float
sound_source::range() const {

    return m_range;
}

// sets the main sound of the emitter to specified buffer, such as one made by the code
void
sound_source::main_buffer( audio::buffer_handle const Buffer ) {

    sound( sound_id::main ).buffer = Buffer;
}

void
sound_source::update_counter( sound_handle const Sound, int const Value ) {

//    sound( Sound ).playing = std::max( 0, sound( Sound ).playing + Value );
    sound( Sound ).playing += Value;
    if( Value > 0 // a sound which starts, not one of two which ends
     && m_properties.gain > 0.f
     && sound(Sound).playing == 1 ) {
        auto const &buffer { audio::renderer.buffer( sound( Sound ).buffer ) };
        if( false == buffer.caption.empty() ) {
            ui::Transcripts.Add( buffer.caption );
        }
    }
//    assert( sound( Sound ).playing >= 0 );
    if( sound( Sound ).playing < 0 ) {
        // below zero an emitter gave back a count it didn't hold. the ways found to get here are closed: a sample table
        // whose bookend and chunk were both done within one update took the count off the chunk (finished_sound()),
        // a sound without a buffer kept in the emitter's sequence moved the count to the wrong sound (insert()), and an
        // assignment to a playing source copied a zero over the counts of its emitters (play_counter). the clamp stays
        // so a way not found yet leaves a usable count, and the log tells of it
        ErrorLog("sound: negative sound playcount!!");
        sound( Sound ).playing = 0;
    }
}

void
sound_source::update_location() {

    m_properties.location = location();
}

bool
sound_source::update_soundproofing() {
    // NOTE, HACK: current cab id can vary from -1 to +1, and we use higher priority values for open cab window and external views
    // we use this as modifier to force re-calculations when moving between compartments or changing window state
    auto const *listenervehicle { Global.pCamera.m_owner }; // nullptr in free roam mode
    auto const occupiedcab { (
        Global.CabWindowOpen ? 2 : // window view
        FreeFlyModeFlag ? (
            listenervehicle ?
                3 : // external view
                4 ) : // free roam view
        listenervehicle->physics->CabOccupied() ) }; // some internal view so we can be sure listener isn't a nullptr
    // location-based gain factor:
    std::uintptr_t soundproofingstamp =
        reinterpret_cast<std::uintptr_t>( listenervehicle )
        + ( listenervehicle ?
                occupiedcab :
                0 );

    if( soundproofingstamp == m_properties.soundproofing_stamp ) { return false; }

    // listener location has changed, calculate new location-based gain factor
    // TBD, TODO: clean up parameters for soundproofing() call -- make ambient separate, explicit placement
    m_properties.soundproofing = EU07_SOUNDPROOFING_NONE; // default proofing for environment sounds and free listener
    if( m_placement != sound_placement::general ) {
        auto const isambient { ( m_placement == sound_placement::external && m_owner == nullptr && m_range < -1 ? 1 : 0 ) };
        auto const placement { ( isambient ? sound_placement::external_ambient : m_placement ) };
        if( m_owner != nullptr ) {
            auto const listenerlocation { (
                m_owner != listenervehicle ?
                    4 : // part of two-stage calculation owner->outside->listener, or single stage owner->outside one
                    occupiedcab ) };
            m_properties.soundproofing = m_soundproofing ? // custom soundproofing has higher priority than that of the owner
			                                 m_soundproofing.value()[listenerlocation + 1] : // cab indices start from -1 so we have to account for this
			                                 m_owner->soundproofing(static_cast<int>(placement), listenerlocation);
        }
        if( listenervehicle && listenervehicle != m_owner ) {
            // if the listener is located in another vehicle, calculate additional proofing of the sound coming from outside
            m_properties.soundproofing *=
                listenervehicle->soundproofing(
                    static_cast<int>( sound_placement::external ) + isambient,
                    occupiedcab );
        }
    }
    // the walls muffle the sound, the trim below only lowers its volume
    m_properties.soundproofing_hf = m_properties.soundproofing;
    // for ambient sounds reduce their volume to account for their placement right on top of the listener
    if( m_range < -1 ) {
        m_properties.soundproofing *= 0.4f;
    }

    m_properties.soundproofing_stamp = soundproofingstamp;
    return true;
}

void
sound_source::insert( sound_handle const Sound ) {

    std::vector sounds { Sound };
    return insert( std::begin( sounds ), std::end( sounds ) );
}

sound_source::sound_data &
sound_source::sound( sound_handle const Sound ) {

    return (Sound & sound_id::chunk) == sound_id::chunk ? m_soundchunks[Sound ^ sound_id::chunk].first : m_sounds[Sound];
}

sound_source::sound_data const &
sound_source::sound( sound_handle const Sound ) const {

    return (Sound & sound_id::chunk) == sound_id::chunk ? m_soundchunks[Sound ^ sound_id::chunk].first : m_sounds[Sound];
}
