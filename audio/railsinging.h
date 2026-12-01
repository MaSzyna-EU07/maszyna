/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the singing of the rails heard by the listener standing by the track (sound.railsinging in eu07.ini): the rail nearest the
// listener hisses with the trains coming or going along it, as far as the way along the rails lets the sound through.
// see audio/railsingingmodel.h for what the sound is made of

#pragma once

#include "audio/railsingingmodel.h"
#include "audio/sound.h"

#include <array>
#include <memory>

class TTrack;

namespace audio {

class rail_singing_effect {

public:
    // follows the trains and the listener, called every frame
    void update( double Deltatime );
    // silences the singing and lets go of the tracks it follows, for the scenery may change before it's updated again
    void stop();

private:
    // the sound of the singing of one of the rails nearest the listener, a source for every part of it
    struct emitter {
        std::array<std::unique_ptr<sound_source>, rail_singing::part_count> sources;
        TTrack const *track { nullptr }; // the rail it's at, kept only until the next scan
        rail_singing::heard target; // what the trains along the rail give, as the last scan found
        rail_singing::heard played; // what is played, easing towards the target
    };

    // looks for the rails by the listener and the trains along them
    void scan();
    // moves the emitter along its rail with the listener, and eases its volume towards the target
    void play( emitter &Emitter, double Deltatime ) const;
    // makes the sound and the emitters playing it, on first use
    void prepare();
    // plays a part of the sound of an emitter at the given volume, or stops it when it's too quiet
    void sound( sound_source &Source, double Gain ) const;

    std::array<emitter, 2> m_emitters;
    double m_sincescan { 1.0 }; // s
    bool m_prepared { false };
    rail_singing::tuning m_tuning;
};

} // namespace audio
