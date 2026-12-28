/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <array>
#include <cstddef>
#include <string>
#include <string_view>
#include <vector>

#include <glm/glm.hpp>

class cParser;

// the reading of a track (node ... track ... endtrack) after the header of its node, as TTrack::Load() reads it: the words, into the
// types the track keeps them in, with nothing made of them. the loader makes the track of what is read, and the check of the records of
// the world source (world/worldsourcechecks.cpp) reads a statement the same way, so the two can't read it otherwise
namespace track_reading {

// a path as segment_data::deserialize() takes it: its ends and control vectors as written, before the origin and the placement
struct Path {
    glm::dvec3 start {};
    float roll1 {};
    glm::dvec3 control1 {};
    glm::dvec3 control2 {};
    glm::dvec3 end {};
    float roll2 {};
    float radius {};

    bool operator==( Path const & ) const = default;
};

// an attribute after the paths, by its keyword (in lower case, as read), with the values it takes
struct Attribute {
    std::string keyword;
    // a name or a word: an event, an isolated circuit, a model of a fouling point, a texture, a rail profile, a memory cell, a model of
    // the timbers or the sleepers, the values of uneven, buckle, cwr and bufferstop
    std::string word;
    // the skin of the timbers or the sleepers
    std::string skin;
    // velocity, angle1, angle2, the heel of the blades
    double number {};
    // the throw of the blades, the length of a blend
    double number2 {};
    // velocitystraight, overhead, vradius
    float single {};
    // the end of a blend
    int whole {};
    // sleepermodel: the frequency, the offset x, y, z and the shift of the ballast
    std::array<float, 5> sleeper {};
    // pieces1, pieces2
    std::vector<Path> pieces;

    bool operator==( Attribute const & ) const = default;
};

struct Statement {
    // the kind (normal, switch, ...), and where the parser was when it read it, for the log
    std::string kind;
    std::string file;
    int line { 0 };
    // the defaults of a track, kept where a word is missing
    float length {};
    float width { 1.435f };
    float friction { 0.15f };
    float soundDistance { -1.0f };
    int quality { 20 };
    int damage { 0 };
    std::string environment;
    bool visible { false };
    std::string material1;
    float textureLength { 4.0f };
    std::string material2;
    float textureHeight { 0.6f };
    float textureWidth { 0.9f };
    float textureSlope { 0.9f };
    std::vector<Path> paths;
    std::vector<Attribute> attributes;

    bool operator==( Statement const & ) const = default;
};

// the number of paths a track of the kind has: two of a switch, a crossing and a tributary, one of the others
std::size_t PathCount( std::string_view Kind );

// reads a path: its start, the roll there, the control vectors, its end, the roll there and the radius
void ReadPath( cParser &Input, Path &Output );

// reads the track up to its endtrack. false where the words end before it, the statement cut short
bool Read( cParser &Input, Statement &Output );

} // namespace track_reading
