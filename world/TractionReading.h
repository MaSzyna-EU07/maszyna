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
#include <string>

#include <glm/glm.hpp>

#include "utilities/parser.h"
#include "utilities/utilities.h"
#include "world/TractionTail.h"

// the reading of a span of the catenary (node ... traction ... endtraction) after the header of its node, as TTraction::Load() reads it:
// the words, into the types the span keeps them in, with nothing made of them. the loader makes the span of what is read, and the check
// of the records of the world source (world/worldsourcechecks.cpp) reads a statement the same way
namespace traction_reading {

struct Statement {
    std::string powerSupply;
    float voltage {};
    float current {};
    float resistivity {};
    std::string material;
    float wireThickness {};
    unsigned int damage {};
    // the ends of the contact wire and of the messenger, as written, before the origin
    std::array<glm::dvec3, 4> points {};
    double minHeight {};
    double segmentLength {};
    int wires { 2 };
    float wireOffset {};
    bool visible { false };
    traction_tail tail;

    bool operator==( Statement const & ) const = default;
};

// reads the span up to its endtraction; Origin, the origin of the scenery, moves the points of its tail (rope2). false where the words
// end before it
inline bool
Read( cParser &Input, glm::dvec3 const &Origin, Statement &Output ) {
    Input.getTokens( 4 );
    Input
        >> Output.powerSupply
        >> Output.voltage
        >> Output.current
        >> Output.resistivity;
    Output.material = Input.getToken<std::string>();
    Input.getTokens( 2 );
    Input
        >> Output.wireThickness
        >> Output.damage;
    for( auto &point : Output.points ) {
        point = LoadPoint( Input );
    }
    Output.minHeight = Input.getToken<double>();
    Output.segmentLength = Input.getToken<double>();
    Input.getTokens( 2 );
    Input
        >> Output.wires
        >> Output.wireOffset;
    Output.visible = Input.getToken<std::string>() == "vis";
    return read_traction_tail( Input, Origin, Output.tail );
}

// the reading of a power source of the catenary (node ... tractionpowersource ... end) after the header of its node, as
// TTractionPowerSource::Load() reads it
struct PowerSource {
    glm::dvec3 location {};
    double voltage {};
    double frequency {};
    // the defaults of a power source, kept where a word is missing
    double resistance { 0.2 };
    double current {};
    double fastFuseTime { 1.0 };
    int fastFuseRepetition { 3 };
    double slowFuseTime { 60.0 };
    // the word after the numbers, which says what it is: recuperation, section, or anything else for a plain source
    std::string mode;

    bool operator==( PowerSource const & ) const = default;
};

// reads the power source up to its end, the words after its mode passed over. false where the words end before it
inline bool
ReadPowerSource( cParser &Input, PowerSource &Output ) {
    Input.getTokens( 10, false );
    Input
        >> Output.location.x
        >> Output.location.y
        >> Output.location.z
        >> Output.voltage
        >> Output.frequency
        >> Output.resistance
        >> Output.current
        >> Output.fastFuseTime
        >> Output.fastFuseRepetition
        >> Output.slowFuseTime;
    std::string token { Input.getToken<std::string>() };
    Output.mode = token;
    // skip rest of the section
    while( false == token.empty()
        && token != "end" ) {

        token = Input.getToken<std::string>();
    }
    return token == "end";
}

} // namespace traction_reading
