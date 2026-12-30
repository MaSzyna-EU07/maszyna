/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// Catenary: arcing of the pantograph. When the strip loses contact with a live wire an arc appears: a bright, bluish flash
// at the point of contact and sparks (drops of molten copper) which fly at the speed of the vehicle, slow down in the air and fall.
// Most often with an iced wire (rime, freezing fog and drizzle, a few degrees below zero), the more often
// the greater the current and the speed; always when the strip breaks away under load (pantograph lowered, end of the wire) and when
// it passes onto a span of another supply section (section insulator, insulated overlap).
// The module computes only the state (arcs, sparks); the renderers draw it (the light of an arc among the local lights, sparks as streaks).
#pragma once

#include <array>
#include <cstddef>
#include <vector>
#include <glm/glm.hpp>

class TTraction;

namespace catenary_arcing {

// arc at the moment: point of contact, brightness 0-1 (with its flicker), colour (linear, without the brightness)
struct arc {
    glm::dvec3 position { 0.0 };
    glm::vec3 color { 0.55f, 0.65f, 1.f };
    float intensity { 0.f };
};

// spark: a drop of glowing copper
struct spark {
    glm::dvec3 position { 0.0 };
    glm::dvec3 previous { 0.0 };    // position at the previous step: a streak from it to position
    glm::vec3 velocity { 0.f };     // m/s
    float age { 0.f };              // s
    float life { 0.5f };            // s
    float heat { 1.f };             // 1 white-yellow, 0 burnt out (red)
};

// numbers of the arcing: the defaults are written in the simulator, overridden with the file data/traction_arcing.txt (read once, when first used;
// without the file or an entry - the defaults). The keys are described in the file
struct settings {
    // icing by the weather
    float icing_start { 1.f };              // °C, from this temperature down
    float icing_peak { -3.f };              // °C, the most
    float icing_cold_span { 20.f };         // this many degrees below the peak the icing falls to icing_cold_floor
    float icing_cold_floor { 0.25f };
    std::array<float, 2> icing_fog { 2000.f, 300.f }; // visibility (m) from which fog counts, and at which it counts fully
    float icing_dry { 0.25f };              // moisture without fog and precipitation (0-1)
    std::array<float, 2> icing_spread { 0.4f, 1.6f }; // factor of the icing of the spans, from - to (constant for each span)
    // arcs from ice
    float ice_rate { 10.f };                // arcs per second with full icing, the speed ice_speed and the current ice_current
    float ice_speed { 25.f };               // m/s
    float ice_current { 1000.f };           // A
    float ice_min_speed { 1.f };            // m/s, doesn't arc when slower
    std::array<float, 2> ice_duration { 0.02f, 0.12f }; // s
    // continuous weak arc with strong icing (Jan, 2026-10-30: it goes on continuously with additional bangs): from the icing
    // sustain_from up the strip runs on ice in a continuous arc, with full icing of the brightness sustain_level; sparks per second
    float sustain_from { 0.45f };
    float sustain_level { 0.3f };
    float sustain_sparks { 60.f };
    // passing between sections
    float section_current { 20.f };         // A, less - nothing
    float section_reference { 1500.f };     // A, full strength
    std::array<float, 2> section_duration { 0.05f, 0.15f };
    // breaking away under load
    float release_current { 15.f };
    float release_reference { 800.f };
    std::array<float, 2> release_duration { 0.12f, 0.35f }; // constant + increase at full strength
    // first touch
    float touch_base { 0.08f };             // the touch itself (arrester, voltmeter)
    float touch_filter { 0.35f };           // vehicle with inverters (input filter)
    float touch_ice { 0.45f };              // with full icing
    float touch_current { 1500.f };         // A, the current at the touch adds up to 0.4
    std::array<float, 2> touch_duration { 0.03f, 0.06f };
    // arc: colours (linear), flicker, light
    std::array<glm::vec3, 2> arc_color { glm::vec3 { 0.25f, 0.4f, 1.f }, glm::vec3 { 0.5f, 0.62f, 1.f } };
    float arc_flicker { 0.35f };            // least brightness in the flicker
    float arc_light { 10.f };               // brightness of the light (times gfx.lights.freespot.intensity)
    float arc_light_range { 40.f };         // m
    std::array<float, 2> arc_core_size { 0.05f, 0.25f }; // m, core of the arc: constant + increase at full strength
    // sparks
    std::array<float, 2> sparks_rate { 40.f, 400.f }; // per second: constant + increase at full strength
    std::array<float, 2> sparks_spray { 2.f, 8.f };   // m/s of the spread
    std::array<float, 2> sparks_carry { 0.6f, 1.f };  // part of the speed of the vehicle
    std::array<float, 3> sparks_life { 0.2f, 0.5f, 0.7f }; // s: the shortest, the longest + increase at full strength
    float sparks_drag { 3.5f };             // 1/s
    float sparks_max { 1500.f };
    // colours of the streaks (renderer): sparks from the hot ones to those burning out and the core of the arc; rgb brightness (over 1 - brighter than white), alpha
    std::array<glm::vec4, 4> spark_color { glm::vec4 { 1.9f, 1.8f, 1.6f, 0.9f }, glm::vec4 { 1.7f, 1.2f, 0.6f, 0.85f }, glm::vec4 { 1.4f, 0.7f, 0.25f, 0.75f }, glm::vec4 { 1.0f, 0.35f, 0.1f, 0.6f } };
    glm::vec4 core_color { 1.1f, 1.5f, 2.8f, 0.9f };
};
settings const &parameters();

// icing of the wires 0-1 by the weather: temperature (rime from about +1 °C down, the most at about -3 °C, less in hard frost),
// fog and precipitation (moisture, freezing drizzle); with the ice on the wires given (wire_ice) - by it
float icing();
// ice on the wires of the weather of the simulator (physics.weather), m of glaze which breaks the contact; below zero - unknown, icing() guesses by the weather
void wire_ice( double Thickness );

// pantograph in contact with the wire (called each step of the vehicle). Key - the pantograph (pointer to its data); Point - point of contact
// in the coordinates of the scenery; Velocity - speed of the vehicle (m/s, world); Current - current through the pantograph (A); Span - span
// under the strip. Returns the strength of an arc which began at this step (0 - none): for the sound
float contact( void const *Key, glm::dvec3 const &Point, glm::dvec3 const &Velocity, double Current, TTraction const *Span, double Dt );
// first touch of the wire (pantograph raised): a short flash of the strength Strength 0-1 (charging of the input filter, ice
// on the wire or on the strip). Returns the strength (0 - none)
float touch( void const *Key, glm::dvec3 const &Point, double Strength );
// strength of the flash at a touch by the settings: Filter - vehicle with inverters, Current - current at the moment of the touch
double touch_strength( bool Filter, double Current );
// the strip lost the wire (lowered, end of a span, too high): an arc when a current flowed. Returns its strength (0 - none)
float release( void const *Key, glm::dvec3 const &Point, glm::dvec3 const &Velocity, double Current );

// step of time: arcs go out, sparks fly
void update( double Dt );
std::vector<arc> const &arcs();
std::vector<spark> const &sparks();
// changes after each update (the renderer knows it has to copy the streaks)
std::size_t revision();
// new scenery
void clear();

} // namespace catenary_arcing
