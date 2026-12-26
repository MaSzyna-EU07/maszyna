/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// Catenary: dust on the masts and fittings (brown and copper dust from the wires and the track, general dirt). It is put on by the shader
// of the material mat_normalmap_specgloss: on all the models put by the catenary (masts, foundations, cantilevers, fittings, portals -
// they know the height of the rail of their mast), on others only with "param_dust: <factor>" in .mat; "param_dust: <factor>" also changes
// the amount on the parts of the catenary, a negative one turns it off. By the position in the world, not by UV: the spots take 3D noise from the world coordinates, so a mast and a mounting screwed to it
// have a single, continuous layer. How much dust: the way a surface lies (the top the most, the vertical less, the bottom almost none) and the height over
// the rail head of the mast which the part sits on (the foundation and the bottom of the mast the most). Rust and other local dirt remain
// in the textures.
// Height of the rail: TAnimModel::dust_rail() - written by the code of the catenary when a part is put (the zero of the mast), the renderer passes it
// to the shader in the lower row of the instance matrix (scene::basic_cell::instance_record, effective_modelview() in common.glsl).
#pragma once

#include <array>
#include <glm/glm.hpp>

namespace gl {
struct scene_ubs;
}

namespace catenary_dust {

// number of the points of the profile of the heights
int constexpr kProfilePoints { 8 };
// period of the noise of the dust in the world, m: the position of the camera passed to the shader is wrapped to it (the noise has the same period,
// so the wrap makes no jump). The same number in shaders/ogl46/dust.glsl and shaders/vk14/dust.glsl (DUST_PERIOD)
double constexpr kPeriod { 4096.0 };

// numbers of the dust: the defaults are written in the simulator, overridden with the file data/traction_dust.txt (read once, when first used;
// without the file or an entry - the defaults). The keys are described in the file
struct settings {
    glm::vec3 color { 0.148f, 0.066f, 0.033f }; // colour of the dust, linear (sRGB in the file, #RRGGBB; default #6B4A36)
    float strength { 1.f };                     // factor of the whole (0 - off)
    float side { 0.45f };                       // vertical walls relative to surfaces which are horizontal at the top
    float bottom { 0.08f };                     // bottoms (surfaces which face down)
    float contrast { 0.7f };                    // patchiness: 0 - an even layer, 1 - from zero to double
    float gloss { 0.6f };                       // how much (a part) full dust lowers the gloss
    float metal { 0.9f };                       // how much it lowers the metalness
    float reflection { 0.8f };                  // how much it lowers the reflection of the surroundings
    float no_rail { 2.f };                      // height over the rail taken for models without a height of the rail, m
    // profile: the height over the rail head (m, rising) and the amount of the dust; linear between the points, as at the end point outside them
    std::array<glm::vec2, kProfilePoints> profile { {
        { -3.f, 1.f }, { 0.f, 1.f }, { 0.6f, 0.75f }, { 2.f, 0.4f },
        { 4.f, 0.3f }, { 5.5f, 0.5f }, { 7.f, 0.55f }, { 10.f, 0.35f } } };
    // snow in winter (Jan, 2026-12-01; the season "winter:" and "gfx.catenary.snow yes" in eu07.ini): patches by the position in the world, on
    // tops and on the windward side; the side of the drift from a very slow noise (one for an area of snow_region), without building up
    glm::vec3 snow_color { 0.84f, 0.87f, 0.92f }; // colour of the snow, linear (sRGB in the file; default #EDF0F5)
    float snow_strength { 1.f };                  // factor of the whole (0 - no snow)
    float snow_top { 0.80f };                     // on tops (surfaces which are horizontal at the top)
    float snow_side { 0.40f };                    // on windward walls (drifted)
    float snow_lee { 0.04f };                     // on leeward walls and bottoms
    float snow_contrast { 0.85f };                // patchiness
    float snow_gloss { 0.97f };                   // how much full snow lowers the gloss
    float snow_metal { 1.f };                     // how much it lowers the metalness
    float snow_reflection { 1.0f };               // how much it lowers the reflection of the surroundings
    float snow_region { 1500.f };                 // size of an area with a single direction of the drift, m
};
settings const &parameters();

// whether there is snow: winter and turned on in eu07.ini
bool snowing();

// settings of the dust in the scene block of the pass: colour, numbers, profile and the position of the camera Camera (coordinates of the scenery) wrapped
// to the period of the noise
void setup_scene( gl::scene_ubs &Scene, glm::dvec3 const &Camera );

} // namespace catenary_dust
