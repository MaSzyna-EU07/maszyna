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
// takes a part of it. a heavy axle sets the rail singing louder than a light one, so a draisine hardly does.
// this part knows nothing of the simulation: it turns the way along the rails, the speed and the load of the axles into the
// volume, and makes the looped sound the singing is played with. the pitch of the singing is that of the track, not of the
// train, so it doesn't change

#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace audio::rail_singing {

// the constants of the effect, gathered in one place
struct tuning {
    double speed_silent { 60.0 }; // km/h, below this the wheels give no sound to the rail
    double speed_full { 120.0 }; // km/h, from here on the volume follows the speed alone
    double speed_reference { 100.0 }; // km/h, the speed the source is of volume 1 at
    double speed_exponent { 1.5 }; // the source grows with the speed to this power
    double source_cap { 1.5 }; // the most a source gives, however fast
    double load_reference { 20.0 }; // t per axle, the load the source is of volume 1 at
    double load_exponent { 1.0 }; // the source grows with the load of the axles to this power
    double load_cap { 1.5 }; // the most the load gives, however heavy
    double smack_load_exponent { 0.5 }; // the smacks grow with the load faster than the singing, by this power more
    double smack_speed_exponent { 0.5 }; // and with the speed, by this power more
    double smack_cap { 1.5 }; // the most the smacks give over the singing
    double smack_loss_share { 0.5 }; // of what the way along the rails takes, the smacks lose only this share: the drawn out
                                     // knocks run in the band the rail carries best, so they come out of the hiss from farther
    double smacks_near { 400.0 }; // m, up to here the smacks are short
    double smacks_far { 1500.0 }; // m, from here on they are drawn out
    double plums_near { 100.0 }; // m, up to here the plums come often and in full
    double plums_far { 800.0 }; // m, from here on they are rare and quiet
    double plums_far_level { -10.0 }; // dB, the plums of a far train against those of a near one
    double near_from { 100.0 }; // m, from here in the sound of a near train grows, and the voice of the rail comes in
    double near_to { 40.0 }; // m, from here in it's in full
    double near_boost { 6.0 }; // dB, the sound of a near train louder than the way along the rails gives
    double search_distance { 1500.0 }; // m, how far along the rails trains are looked for, and heard from
    double fade_far { 100.0 }; // m, from the search distance to here the sound comes in, in full from here on
    double fade_depth { 30.0 }; // dB, how far under full the sound comes in at the search distance
    double fade_power { 2.0 }; // how the coming in speeds up: its dB grow with the share of the way covered to this power
    double decay_welded { 0.02 }; // dB/m, how much the rail itself takes on the way
    double loss_joint { 0.5 }; // dB, taken by each joint of the rails
    double loss_switch { 3.0 }; // dB, taken by each switch on the way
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
};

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

// how near a train at the given way along the rails is: 0 from near_from out, 1 from near_to in
double closeness( double Distance, tuning const &Tuning );

// the parts of the sound of the singing rail, each played on its own
enum class part : std::size_t {
    singing, // the hiss with the close tones near 1.3 kHz, the ring near 7.84 kHz, the rumble
    smacks_near, // several of the tones swelling at once, short: of a near train
    smacks_far, // the same drawn out: of a far train
    plums_near, // short tones falling from about 1.3 to 0.9 kHz, one every 1-2 s: of a near train
    plums_far, // the same, rarer: of a far train
    voice, // the steady high tones of the rail, near 5 and 6 kHz, heard only from a near train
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

// the looped sound of the singing rail, a loop for every part. the singing is noise of the spectrum measured from a
// recording of a singing rail: a few close tones near 1.2-1.5 kHz taking the lead from one another, a ring near 7.84 kHz
// and a high hiss, their levels wandering as in the recording, over a faint rumble. the smacks are the moments the whole
// singing band swells, several of its tones at once, about 3.5 a second and nearly evenly. the plums are the knocks of the
// wheels drawn out on their way along the rail. the voice of a near train is of the steady tones heard in a recording under
// a train. the bands are balanced as in the recording. the parts are of the same scale, the peak of those of a near train
// together at -3 dB of the full scale, loop_length samples long, their ends running into their starts without a jump. the
// same seed gives the same samples on every run
using loops = std::array<std::vector<std::int16_t>, part_count>;
std::size_t constexpr loop_length { std::size_t { 1 } << 18 };
loops make_sound( unsigned Rate, std::uint32_t Seed );

// the middles of the sixths of an octave the bands of the sound are balanced over: from 25 Hz up, below 20 kHz and below
// half the given sample rate
std::vector<double> BalanceCentres( double Rate );

} // namespace audio::rail_singing
