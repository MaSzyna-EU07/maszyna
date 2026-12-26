/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the singing of the rails: the hiss a listener by the track hears from the rail next to them well before a train comes. the
// wheels rolling over the roughness of the rail set it vibrating, the bending waves run along the steel for hundreds of metres,
// and the rail by the listener gives them off as sound. a welded rail carries it far; every joint and every switch on the way
// takes a part of it. a heavy axle sets the rail singing louder than a light one, so a draisine hardly does, and every axle of
// a train adds its own share.
// the sound comes from the rail by the listener, which sings with the trains coming or going along it. the rail stands still,
// so a listener standing by it hears it at its own pitch, and one moving along it hears it shifted as the audio shifts every
// sound (the Doppler effect of sound.doppler): higher on the way towards the train it comes from, lower on the way away.
// near the train the singing is lost in the noise of its wheels, so the rail by the listener falls silent; under and beside
// a train it isn't heard at all.
// this part knows nothing of the simulation: it turns the way along the rails, the speed and the load of the axles into the
// volume, and makes the looped sound the singing is played with

#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <span>
#include <vector>

namespace audio::rail_singing {

// the constants of the effect, gathered in one place
struct tuning {
    struct speeds {
        double silent { 50.0 }; // km/h, up to this the wheels give no sound to the rail: the least speed CNOSSOS-EU
                                // reckons the rolling noise from, slower trains being heard by their brakes, traction and
                                // impacts rather than by it
        double full { 70.0 }; // km/h, from here on the volume follows the speed alone; between the two it comes in (by ear)
        double reference { 100.0 }; // km/h, the speed the source is of volume 1 at
    };
    speeds speed;
    double source_cap { 3.0 }; // the most a source gives, however fast: about 250 km/h
    double load_reference { 20.0 }; // t per axle, the load the source is of volume 1 at
    double bandFrequency { 1250.0 }; // Hz, the third of an octave of the close tones the rail sings with: the speed and the
                                     // load of the axles give the volume of the rolling noise in it (rollingLevel())
    double axlesReference { 4.0 }; // the axles of the train the source is of volume 1 for: those of a locomotive. the axles
                                   // add up as sound powers, as the 10 lg(N_a) of CNOSSOS-EU (2.3.8) does it, so 16 of them
                                   // give twice the volume of 4
    double axlesCap { 2.5 }; // the most the axles of a train give, however many
    struct smack_tuning {
        double load_exponent { 0.5 }; // the smacks grow with the load faster than the singing, by this power more
        double speed_exponent { 0.5 }; // and with the speed, by this power more
        double cap { 1.5 }; // the most the smacks give over the singing
        double loss_share { 0.5 }; // of what the way along the rails takes, the smacks lose only this share: the drawn out
                                   // knocks run in the band the rail carries best, so they come out of the hiss from farther
    };
    smack_tuning smack;
    double smacks_near { 400.0 }; // m, up to here the smacks are short
    double smacks_far { 1500.0 }; // m, from here on they are drawn out
    struct plum_tuning {
        double near_to { 100.0 }; // m, up to here the plums come often and in full
        double far_from { 800.0 }; // m, from here on they are rare and quiet
        double far_level { -10.0 }; // dB, the plums of a far train against those of a near one
    };
    plum_tuning plums;
    struct close_tuning {
        double from { 60.0 }; // m, from here in the singing of the rail by the listener is lost in the noise of the train
        double to { 20.0 }; // m, from here in it isn't heard at all: 10-20 m from a train only its wheels, its air and its
                            // engines are
    };
    close_tuning close;
    double rolloff { 1.75 }; // the rolloff factor the audio gives every source (openal_source::range)
    double speedOfSound { 343.3 }; // m/s, that of OpenAL (AL_SPEED_OF_SOUND), which the audio shifts the pitch with
    double cabLoss { 20.0 }; // dB, how much the walls and windows of a closed cab take of the rolling noise outside in the band
                             // of the singing: the measured cab levels of the EU07 and the ET22 against their pass-by levels
                             // (docs/rail-singing.md)
    double search_distance { 2500.0 }; // m, how far along the rails trains are looked for, and heard from: a heavy or fast
                                       // train is heard from about 2 km on a welded rail in the quiet
    struct fade_tuning {
        double full_from { 100.0 }; // m, from the search distance to here the sound comes in, in full from here on
        double depth { 30.0 }; // dB, how far under full the sound comes in at the search distance
        double power { 2.0 }; // how the coming in speeds up: its dB grow with the share of the way covered to this power
    };
    fade_tuning fade;
    struct losses {
        double welded { 0.012 }; // dB/m, how much the rail itself takes on the way
        double joint { 0.5 }; // dB, taken by each joint of the rails
        double per_switch { 3.0 }; // dB, taken by each switch on the way
    };
    losses loss;
    double audible { 0.003 }; // the volume below which nothing is played
    double volume { 0.45 }; // the overall volume of the effect
};

// the way along the rails from a train to the listener
struct path {
    double distance { 0.0 }; // m
    double joints { 0.0 }; // the joints of the rails on the way, counted from their spacing
    int switches { 0 };
};

// a train as the rail hears it
struct train {
    double speed { 0.0 }; // km/h
    double axle_load { 0.0 }; // t per axle, the mean of the consist. 0 when not known, taken as load_reference
    double axles { 4.0 }; // the axles of the train the rail by the listener hears, each counted with the share of it the rail
                          // carries from where it runs (EffectiveAxles)
};

// some axles of a train at one distance
struct AxleGroup {
    double distance { 0.0 }; // m
    double axles { 0.0 };
};

// how many axles a train of the given groups is worth to the rail by the listener: each group at its distance along the rails
// from the end of the train nearest the listener, taking the given loss on the way, dB/m
double EffectiveAxles( std::span<AxleGroup const> groups, double lossPerMetre );

// the share of its volume a source of the given reference distance is heard with from the given distance, as the audio has it:
// the inverse distance law of OpenAL, clamped (AL_INVERSE_DISTANCE_CLAMPED), with the given rolloff factor
double InverseDistance( double distance, double reference, double rolloff );

// the volume a source of the singing takes in a closed cab on top of what the audio applies to every sound from the outside,
// so that the two together take cabLoss. the audio takes the given soundproofing of the cab twice from a source at the given
// distance, as the gain and as the share of the reference distance of the source (the given one) it's heard in full within
double CabShare( double soundproofing, double distance, double reference, tuning const &settings );

// the volume the rail by the listener sings with for the given train at the far end of the given way.
// 0 when the train is too slow, too far or too near
double gain( path const &Way, train const &Train, tuning const &Tuning );

// how much louder than the singing the smacks of the rail are for the given train, before the way along the rails
double smack_share( train const &Train, tuning const &Tuning );

// the volume of the smacks of the given train at the far end of the given way. they lose less on the way than the singing
double smack_gain( path const &Way, train const &Train, tuning const &Tuning );

// how much of the smacks of a train at the given way along the rails are the drawn out ones of a far train: 0 near, 1 far.
// the knocks of the wheels are drawn out on their way along the rail, the high tones running ahead of the low ones
double far_share( double Distance, tuning const &Tuning );

// how near a train at the given way along the rails is: 0 from close.from out, 1 from close.to in. as near as that the
// singing of the rail by the listener is lost in the noise of the train
double closeness( double Distance, tuning const &Tuning );

// the parts of the sound of the singing rail, each played on its own
enum class part : std::size_t {
    singing, // the hiss with the close tones near 1.3 kHz, the ring near 7.84 kHz, the rumble
    smacks_near, // several of the tones swelling at once, short: of a near train
    smacks_far, // the same drawn out: of a far train
    plums_near, // short tones falling from about 1.3 to 0.9 kHz, one every 1-2 s: of a near train
    plums_far, // the same, rarer: of a far train
    count_
};
std::size_t constexpr part_count { static_cast<std::size_t>( part::count_ ) };
constexpr std::size_t index( part const Part ) {
    return static_cast<std::size_t>( Part ); }

// the volume of every part of the sound
using heard = std::array<double, part_count>;

// the volume of every part of the sound the rail by the listener gives for the given train at the far end of the given way
heard hear( path const &Way, train const &Train, tuning const &Tuning );

// the trains heard from both sides of the listener: the volumes add up as the sound powers do
heard combine( heard const &First, heard const &Second );

// the pitch the rail by the listener is heard with by a listener moving along it at the given speed towards the way ahead,
// m/s (less than 0: towards the way behind), the trains of the way ahead giving the first sound and those of the way behind
// the second, with the given Doppler factor of the audio (sound.doppler). the rail stands still, so only the listener's
// move shifts the pitch, as OpenAL shifts that of a still source: by factor * v / c, v towards where the sound comes from.
// the sound of both ways is played as one, so each is counted with the share of the sound power it gives
double ListenerPitch( double speedAhead, heard const &ahead, heard const &behind, double dopplerFactor, tuning const &settings );

// the looped sound of the singing rail, a loop for every part. the singing is noise of the spectrum measured from a
// recording of a singing rail: a few close tones near 1.2-1.5 kHz taking the lead from one another, a ring near 7.84 kHz
// and a high hiss, their levels wandering as in the recording, over a faint rumble. the smacks are the moments the whole
// singing band swells, several of its tones at once, about 3.5 a second and nearly evenly. the plums are the knocks of the
// wheels drawn out on their way along the rail. the bands are balanced as in the recording. the parts are of the same
// scale, the peak of those of a near train together at -3 dB of the full scale, loop_length samples long, their ends running
// into their starts without a jump. the same seed gives the same samples on every run
using loops = std::array<std::vector<std::int16_t>, part_count>;
std::size_t constexpr loop_length { std::size_t { 1 } << 18 };
loops make_sound( unsigned Rate, std::uint32_t Seed );

// the middles of the sixths of an octave the bands of the sound are balanced over: from 25 Hz up, below 20 kHz and below
// half the given sample rate
std::vector<double> BalanceCentres( double Rate );

} // namespace audio::rail_singing
