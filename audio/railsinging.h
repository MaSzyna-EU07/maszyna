/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the singing of the rails heard by the listener standing by the track (sound.railsinging in eu07.ini): the rail nearest the
// listener hisses with the trains coming or going along it, as far as the way along the rails lets the sound through, and the
// rail rings under the wheels of the nearest train, heard from where they are, with their Doppler shift. from a cab both are
// muffled as every sound from the outside is. see audio/railsingingmodel.h for what the sound is made of

#pragma once

#include "audio/railsingingmodel.h"
#include "audio/sound.h"

#include <array>
#include <atomic>
#include <memory>
#include <thread>

class TDynamicObject;
class TTrack;

namespace audio {

class rail_singing_effect {

public:
    // starts making the sound on a thread of its own, ahead of its first use: it takes a while, and the effect is silent
    // until it's done. called again, does nothing
    void begin();
    // follows the trains and the listener, called every frame
    void update( double Deltatime );
    // silences the singing and lets go of the tracks it follows, for the scenery may change before it's updated again
    void stop();

private:
    // the sound of the singing of one of the rails nearest the listener, and of the wheels of the nearest train along it, a
    // source for every part of each
    struct emitter {
        std::array<std::unique_ptr<sound_source>, rail_singing::part_count> sources;
        TTrack const *track { nullptr }; // the rail it's at, kept only until the next scan
        rail_singing::heard target {}; // what the trains along the rail give, as the last scan found
        rail_singing::heard played {}; // what is played, easing towards the target
        std::array<std::unique_ptr<sound_source>, rail_singing::part_count> wheels;
        TDynamicObject const *train { nullptr }; // a vehicle of the train whose wheels are heard, kept only until the next scan
        rail_singing::heard wheelTarget {}; // what its wheels give from pointReference, as the last scan found
        rail_singing::heard wheelPlayed {}; // what is played, easing towards the target
        double wheelShare { 0.0 }; // what the axles of the train give at the point the wheels are heard from
    };

    // looks for the rails by the listener and the trains along them
    void scan();
    // moves the emitter along its rail with the listener and its wheels with the train, and eases its volume towards the
    // target
    void play( emitter &Emitter, double Deltatime ) const;
    // moves the sound of the wheels with the train to the point of it nearest the listener
    void placeWheels( emitter &slot ) const;
    // hands the sound, once it's made, to the audio and makes the emitters playing it
    void prepare();
    // plays a part of the sound of an emitter at the given volume, or stops it when it's too quiet
    void sound( sound_source &Source, double Gain ) const;

    std::array<emitter, 2> m_emitters;
    double m_sincescan { 1.0 }; // s
    bool m_prepared { false };
    rail_singing::tuning m_tuning;
    rail_singing::loops m_loops; // made by m_maker, taken over by prepare() once m_made is set
    std::atomic<bool> m_made { false };
    std::jthread m_maker; // the last of the members, so it's joined before the loops it writes are gone
};

} // namespace audio
