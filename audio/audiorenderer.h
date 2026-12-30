/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include "audio/audio.h"
#include "audio/outputfollow.h"
#include "audio/fmradio.h"
#include "audio/startsample.h"
#include "model/ResourceManager.h"
#include "application/uitranscripts.h"

// Dodaj brakujące includy
#include <iterator>
#include <list>
#include <stack>
#include <cstdint>
#include <atomic>
#include <optional>
#include <string_view>

// Definicje dla OpenAL 1.25 jeśli brakuje
#ifndef ALC_CONNECTED
#define ALC_CONNECTED 0x313
#endif

#ifndef ALC_DEFAULT_ALL_DEVICES_SPECIFIER
#define ALC_DEFAULT_ALL_DEVICES_SPECIFIER 0x1012
#endif

#define EU07_SOUND_PROOFINGUSESRANGE

class sound_source;

using uint32_sequence = std::vector<std::uint32_t>;

enum class sound_category : unsigned int {
    unknown = 0,
    vehicle,
    local,
    ambient,
};

// how fast the sounds fade with the distance from their source, as OpenAL's AL_ROLLOFF_FACTOR
constexpr float EU07_SOUND_ROLLOFF { 1.75f };

struct sound_properties {
    glm::dvec3 location;
    float pitch { 1.f };
    sound_category category { sound_category::unknown };
    float gain { 1.f };
    float soundproofing { 1.f };
    // the soundproofing of what stands between the sound and the listener, without the volume trim of the sounds placed
    // on top of the listener: what the low-pass filter muffles the sound by (sound.efx.lowpass)
    float soundproofing_hf { 1.f };
    // how fast the sound fades with the distance; lower for a sound heard inside the vehicle carrying it, through its body
    float rolloff { EU07_SOUND_ROLLOFF };
    // the volume trim going with the rolloff
    float rolloffTrim { 1.f };
    std::uintptr_t soundproofing_stamp { ~std::uintptr_t{0} };
};

enum class sync_state {
    good,
    bad_distance,
    bad_resource
};

namespace audio {

struct openal_source {

    friend class openal_renderer;

    using buffer_sequence = std::vector<audio::buffer_handle>;

    ALuint id { audio::null_resource };
    ALuint last_buffer { audio::null_resource }; // the buffer queued last, the one left playing once those before it are done
    sound_source *controller { nullptr };
    uint32_sequence sounds;
    int sound_index { 0 };
    bool sound_change { false };
    bool is_playing { false };
    bool is_looping { false };
    sound_properties properties;
    sync_state sync { sync_state::good };

    openal_source() = default;

    template <std::input_iterator Iterator_>
    openal_source &bind( sound_source *Controller, uint32_sequence Sounds, Iterator_ First, Iterator_ Last );

    void play();
    void update( double const Deltatime, glm::vec3 const &Listenervelocity );
    void sync_with( sound_properties const &State );
    void stop();
    void loop( bool const State );
    void range( float const Range );
    void pitch( float const Pitch );
    void clear();

private:
    double update_deltatime { 0.0 };
    float pitch_variation { 1.f };
    float sound_range { 50.f };
    glm::vec3 sound_distance { 0.f };
    glm::vec3 sound_velocity { 0.f };
    bool is_in_range { false };
    bool is_multipart { false };
};

class openal_renderer {

public:
    openal_renderer() = default;
    ~openal_renderer();

    audio::buffer_handle fetch_buffer( std::string const &Filename );
    // a sound the simulator makes itself, unless the sound folder holds a file of its name (audio::buffer_manager::create_generated())
    audio::buffer_handle generated_buffer( std::string const &Name, std::vector<std::int16_t> const &Samples, unsigned int const Rate );
    // a buffer of 16 bit mono samples made by the code, under the given name
    audio::buffer_handle make_buffer( std::string const &Name, std::vector<std::int16_t> const &Samples, unsigned int const Rate );
    audio::openal_buffer const &buffer( audio::buffer_handle const Buffer ) const;
    // makes buffers of all sound files still decoded in the background (sound.asyncload), waiting for them
    void complete_buffers();
    // forgets which sound files were found and which weren't, for the next scenario load
    void clear_file_lookups() { m_buffers.clear_file_lookups(); }
    // the sound buffers and the bytes of their data, for the debug panel
    memory_count buffers_memory() const { return m_buffers.memory(); }

    bool init();
    // the context and the device closed, with the threads of the library: before the process ends, which skips the destructor
    // (std::_Exit in main()). nothing is played after it
    void Shutdown();

    template <std::input_iterator Iterator_>
    void insert( Iterator_ First, Iterator_ Last, sound_source *Controller, uint32_sequence Sounds ) {
        m_sources.emplace_back( fetch_source().bind( Controller, Sounds, First, Last ) );
    }

    void erase( sound_source const *Controller );
    void update( double const Deltatime );
    // seconds of audio updates so far, standing still while the simulation is paused
    double time() const { return m_time; }
    // provides access to the broadcast radio receiver
    audio::fm_radio &fmradio() { return m_fmradio; }

    // choices the library offers, for the settings
    std::vector<std::string> output_devices() const;
    std::vector<std::string> hrtf_profiles() const;
    std::vector<std::string> resamplers() const;
    // what the device ended up with: device, mixing rate, output mode, HRTF, resampler
    std::string device_status() const;
    // applies changed device options (sound.openal.renderer, outputmode, hrtf, limiter, frequency)
    // without a restart. returns: false if the library can't do it
    bool apply_device_settings();
    // moves the sound to the output device of the given name, empty for the default one of the system, and keeps the choice
    // in eu07.ini. returns: false if the device doesn't play; the sound stays where it was then
    bool choose_output( std::string const &Name );
    // whether the library can move the sound to another device in a run; without it the choice works from the next start
    bool can_switch_output() const { return m_ready && m_alcReopenDeviceSOFT != nullptr; }
    // applies changed source options (sound.resampler, doppler, efx.*) to every source
    void apply_source_settings();
    // sets the EFX low-pass filter of a source for given soundproofing (sound.efx.lowpass)
    void soundproofing_filter( ALuint const Source, float const Soundproofing ) const;

    glm::dvec3 cached_camerapos;

private:
    using source_list = std::list<audio::openal_source>;
    using source_sequence = std::stack<ALuint>;

    bool init_caps();
    void init_extensions();
    void log_output_following( std::string_view Version, bool Pinned ) const;
    std::vector<ALCint> device_attributes() const;
    int hrtf_index( std::string const &Name ) const;
    ALint resampler_index() const;
    void configure_source( ALuint const Source ) const;
    // updates the active emitters, and puts away the ones which are done
    void update_sources( double const Deltatime );
    // keeps the sound on an output that works, see audio::output_follower
    void follow_output();
    void reopen_output( output_follower::clock::time_point const Now );
    void restore_preferred_output( output_follower::clock::time_point const Now );
    void reopen_default_output( bool const Pinned, output_follower::clock::time_point const Now );
    std::optional<std::string> find_preferred_output() const;
    bool reopen_output_on( ALCchar const *Devicename );
    bool output_connected() const;
    std::string output_name() const;
    audio::openal_source fetch_source();

    ALCdevice *m_device { nullptr };
    ALCcontext *m_context { nullptr };
    bool m_ready { false };
    glm::vec3 m_listenervelocity;
    bool m_freeflymode { true };
    bool m_windowopen { true };
    int m_activecab { 0 };
    double m_time { 0.0 };

    buffer_manager m_buffers;
    source_list m_sources;
    source_sequence m_sourcespares;
    audio::fm_radio m_fmradio; // streamed sound, maintained separately from regular emitters

    // OpenAL Soft extension entry points, resolved at runtime via al(c)GetProcAddress
    LPALDEFERUPDATESSOFT m_alDeferUpdatesSOFT { nullptr };
    LPALPROCESSUPDATESSOFT m_alProcessUpdatesSOFT { nullptr };
    LPALCDEVICEPAUSESOFT m_alcDevicePauseSOFT { nullptr };
    LPALCDEVICERESUMESOFT m_alcDeviceResumeSOFT { nullptr };
    LPALCREOPENDEVICESOFT m_alcReopenDeviceSOFT { nullptr };
    LPALCRESETDEVICESOFT m_alcResetDeviceSOFT { nullptr };
    LPALCGETSTRINGISOFT m_alcGetStringiSOFT { nullptr };
    LPALGETSTRINGISOFT m_alGetStringiSOFT { nullptr };
    LPALGENFILTERS m_alGenFilters { nullptr };
    LPALDELETEFILTERS m_alDeleteFilters { nullptr };
    LPALFILTERI m_alFilteri { nullptr };
    LPALFILTERF m_alFilterf { nullptr };

    bool m_hasoutputmode { false }; // ALC_SOFT_output_mode
    bool m_haslimiter { false }; // ALC_SOFT_output_limiter
    bool m_hasefx { false }; // ALC_EXT_EFX, with its filter entry points
    ALuint m_lowpassfilter { 0 }; // shared low-pass filter, its parameters are copied to a source when attached
    ALint m_resampler { -1 }; // index of the resampler set on the sources, or -1 to leave the library's default

    bool m_candetectdisconnect { false };
    std::vector<ALCint> m_contextattributes; // cached for device reopen
    output_follower m_output; // decides when the device is opened again

    // ALC_SOFT_system_events: the system reports output devices coming, going and the default one changing.
    // Used next to the periodic check of the connection, not in place of it: the events catch a change of the
    // default output at once (e.g. re-plugging headphones), the check catches the losses the system doesn't report.
    LPALCEVENTCONTROLSOFT m_alcEventControlSOFT { nullptr };
    LPALCEVENTCALLBACKSOFT m_alcEventCallbackSOFT { nullptr };
    bool m_usedeviceevents { false };
    std::atomic<unsigned> m_outputevents { 0u }; // bits of output_follower::default_changed, device_removed and device_added, set from the (possibly off-thread) event callback
    static void ALC_APIENTRY device_event_callback( ALCenum eventtype, ALCenum devicetype, ALCdevice *device, ALCsizei length, ALCchar const *message, void *userparam ) noexcept;
};

extern openal_renderer renderer;
extern bool event_volume_change;

} // namespace audio
