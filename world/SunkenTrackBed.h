/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <functional>
#include <array>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include <glm/glm.hpp>

#include "rendering/geometrybank.h"

// the bed of a track sunk into the ground (the attribute sunken of a track): the ground comes up over the sleepers and along the
// rails, between them and on either side to a height of its own, uneven and changing along the track. where it reaches the heads of the
// rails grooves are left for the flanges of the wheels; where it lies over a rail, the strip of it over the head is made in pieces of
// their own, which go as wheels go over them. the foot of the bed stays where it was, and its edge breaks up into the ground there.
// engine-free, so the unit tests reach it
namespace track_bed {

// the attribute: sunken <between>[;<left>;<right>[;<patches>[;<rough>]]]. how far the ground has come up between the rails and outside the
// left and the right one, 0: not at all, 1: to the top of the rails, up to 1.3: over them; one value alone is for all three. patches:
// how much that changes along the track, rough: how uneven the surface is, both 0 to 1
struct Sunken {
    float between { 0.f };
    float left { 0.f };
    float right { 0.f };
    float patches { 0.f };
    float rough { 1.f };

    bool any() const { return between > 0.f || left > 0.f || right > 0.f; }
    // the same on both sides as between the rails
    bool uniform() const { return left == between && right == between; }
    bool operator==( Sunken const & ) const = default;
};
float constexpr mostSunken { 1.3f };
// the most a switch, or a track crossing another one, is drawn sunk by: under the flanges of the wheels, whichever way they go
float constexpr mostUngrooved { 0.75f };
Sunken ReadSunken( std::string_view const Text );
// the values as the attribute has them, empty for a track not sunk
std::string WriteSunken( Sunken const &Values );
Sunken Capped( Sunken const &Values, float const Most );

// m the ground lies under the top of the rails, by the place across the track; less than 0: over it
struct Levels {
    float between { 0.f };
    float left { 0.f };
    float right { 0.f };
};
// Room: m from the bed not sunk to the top of the rails
Levels LevelsOf( Sunken const &Values, float const Room );

// a stretch along a track the ground is kept down in, as the bed without it: under a road
struct ClearZone {
    float from { 0.f };
    float to { 0.f };
};

// where a blade of a switch moves: beside the stock rail on one side of the strip, 1 the right one, -1 the left one. the strip leaves the
// place open, and the ground there is a piece of its own, laid anew as the blade pushes it (PushedGround)
struct SweptZone {
    float from { 0.f };
    float to { 0.f };
    float side { 1.f };
    float width { 0.46f }; // m from the running edge of the rail: the throw, the head of the blade and the ground it pushes up
    float depth { 0.17f }; // m under the top of the rails the blade clears the ground to, over the timbers
    // how much of the throw at its tip the blade moves over by, by the distance along the track; empty: evenly less to none at the end
    std::vector<glm::vec2> bends;
};

// how the strip of the bed of a track is sunk
struct Sinking {
    glm::dvec3 origin { 0.0 }; // the place the vertices are relative to
    float room { 0.f };
    Sunken values;
    // of a switch sunk deeper than the wheels leave it (mostUngrooved): what it's sunk by till something goes over it. values are what is
    // left of it then, beside the rails
    std::optional<Sunken> covered;
    // at the ends of the strip, the levels of the tracks joined there, in the directions of this one; none where nothing is joined
    std::array<std::optional<Levels>, 2> joined;
    std::vector<ClearZone> clear;
    std::optional<SweptZone> swept;
    float gauge { 1.435f };
    float head { 0.0735f }; // the width of the head of the rail
    float grooveTop { 0.f }; // how wide the grooves are at the top of the rails and at their bottom; 0: none made
    float grooveBottom { 0.f };
    // the strip along the other path of a switch: the two overlap, so each is let down on the side of the other, past the middle
    // between them, and only one of them shows at a place
    gfx::vertex_array const *beside { nullptr };
    // the axes of the other tracks leaving the same switch, in the plan: past the middle between such a track and this one the bed goes
    // down under the bed of that track, so its rails stay free of the ground of this one
    std::vector<std::vector<glm::vec2>> neighbours;
    // the height of the ground beside the track at a place, both relative to the origin; none: not known there. the sides of the bed then
    // go level to where they meet it, over a hollow by the bed as well, or down or up to it
    std::function<std::optional<float>( glm::vec3 const & )> ground;
};

// a piece of the ground over the rails, from and to along the track
struct Cover {
    float from { 0.f };
    float to { 0.f };
    gfx::vertex_array vertices;
};

// how a blade has gone about the place it moves in, m off the closed blade at its tip: the least and the most of it so far, and where it
// stood as the ground came up around it
struct Sweep {
    float least { 0.f };
    float most { 0.f };
    float start { 0.f };
    bool operator==( Sweep const & ) const = default;
};

// the ground where a blade of a switch moves. it lies up against the blade; the blade moving pushes it aside into a ridge before it, and
// where it has gone there's a groove, narrower towards the heel
class PushedGround {
public:
    // a place along the stock rail
    struct Row {
        glm::vec3 edge; // on the running edge of the stock rail, at the top of the rails
        glm::vec3 inward; // the unit vector to the axis
        glm::vec2 texture; // at the edge
        glm::vec2 permetre; // and its change a metre inwards
        std::array<float, 2> surface; // of the ground not touched, over the top of the rails: at the edge and at the end of the place
        float share; // of the place of the blade: 0 past its ends
        float closed; // m from the edge to the running edge of the blade closed
        float bend; // of the throw at the tip
        float wave; // 0 to 1, for the unevenness
    };
    // the ground after the sweep, a triangle strip of the same length for every one
    gfx::vertex_array Mesh( Sweep const &Swept ) const;

    std::vector<Row> rows;
    float end { 0.f }; // m from the edge the place ends at
    float side { 1.f };
    float depth { 0.17f };
    float ragged { 1.f };
};

// a piece of the ground lying over the rails of a switch, along one of its paths, from and to along it. it goes as wheels go over it;
// over a blade it heaves up before the blade and breaks open clod by clod, first where the blade goes the farthest, by its tip
class Blanket {
public:
    static std::size_t constexpr columns { 17 };
    struct Row {
        std::array<gfx::basic_vertex, columns> points; // from the side away from the other path
        std::array<float, columns> in; // m from the running edge of the stock rail to the axis
        std::array<float, columns> above; // m over the top of the rails
        std::array<float, columns> clod; // 0 to 1, how well the ground holds together there
        float share; // of the place of the blade
        float closed; // m from the edge to the running edge of the blade closed
        float bend; // of the throw at the tip
        glm::vec3 inward; // the unit vector to the axis
    };
    // the piece after the sweep, a triangle strip of the same length for every one
    gfx::vertex_array Mesh( Sweep const &Swept = {} ) const;
    // how far its vertices have crumbled after the sweep, 0 to -1, as of a fringe
    gfx::userdata_array Marks( Sweep const &Swept ) const;
    // whether a blade moves under it
    bool bladed() const;

    std::vector<Row> rows;
    float from { 0.f };
    float to { 0.f };
    float side { 1.f };

private:
    // how much of the ground is gone at the point of the row, 0 to 1
    static float Broken( Row const &Place, std::size_t const Column, Sweep const &Swept );
    // and how high it has come there
    static float Height( Row const &Place, std::size_t const Column, Sweep const &Swept );
};

// how fine the bed is laid: near the camera, further off, and far from it. the coarser ones have rows of points further apart
std::size_t constexpr bedLevels { 3 };
struct BedLevel {
    gfx::vertex_array strip;
    gfx::vertex_array fringe;
    gfx::userdata_array marks;
    gfx::vertex_array cover; // all of the ground over the rails there. none in the finest one, which has the covers apart
};
// a stretch of the strip some metres long, to be drawn as fine as its distance asks for. every level has the rows at its ends, so any two meet
struct BedPiece {
    float from { 0.f }; // along the strip
    float to { 0.f };
    glm::vec3 middle { 0.f };
    float radius { 0.f };
    std::array<BedLevel, bedLevels> levels;
};

struct Sunk {
    // the sides which break up into the ground beside them, taken out of the strip: drawn blended over what lies there, with how far they
    // have broken up in the marks of their vertices, 0 to -1 (shaders/common/bed_fade.glsl)
    gfx::vertex_array fringe;
    gfx::userdata_array marks;
    std::vector<Cover> covers;
    std::optional<PushedGround> pushed; // with a swept zone
    std::vector<Blanket> blankets; // of a switch covered
    gfx::vertex_array cover; // with pieces asked for: the ground over the rails of the whole strip, coarse
};
// makes the strip of the bed lofted from the 5 points of its section (track_bed::Section) finer and sunk. the strips are triangle strips.
// with Pieces it's cut into them, and what comes of the whole strip and its fringe is coarser than any of them
Sunk Sink( gfx::vertex_array &Strip, Sinking const &How, std::vector<BedPiece> *Pieces = nullptr );
// the fringe of a bed not sunk: a strip of its stones thinning out over the ground at its foot, on either side. Strip is left as it is
Sunk Scatter( gfx::vertex_array const &Strip );
// adds a triangle strip to another one
void Append( gfx::vertex_array &Strip, gfx::vertex_array const &Added );
// adds the fringe of a strip to that of another one
void AppendFringe( Sunk &Laid, Sunk const &Added );
// whether the ground covers whatever lies Depth m under the top of the rails, all the way across at the distance along a strip of the length
bool Buries( Sinking const &How, float const Length, float const Distance, float const Depth );

} // namespace track_bed
