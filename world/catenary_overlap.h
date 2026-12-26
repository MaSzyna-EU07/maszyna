/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// Catenary: templates of overlaps (cards of the ESN Catalogue volume 1: 0060, 0062, 0068, 0078; Kolprojekt 2010: 0060-36/37),
// file data/traction_overlaps.txt. The editor puts whole overlaps with them: masts at the distances of the card, on each of them the roles of both
// catenaries (the catenary A comes to the overlap and ends with an anchoring, the catenary B begins with an anchoring and goes on).
// The code doesn't depend on the rest of the simulator (C++17, the standard library only).
#pragma once
#include <array>
#include <string>
#include <vector>

namespace catenary {

// role of a catenary on a mast of an overlap
enum class overlap_role { none, anchor, work, lift };

struct overlap_pole {
    std::string name;                   // K1, P1, A0... (of the card)
    double distance { 0.0 };            // m, from the previous mast along the track
    std::array<overlap_role, 2> net { overlap_role::none, overlap_role::none };  // catenary A, catenary B
    bool same { false };                // on the same support as the previous one (cantilevers spread on the bracket 4890)
};

struct overlap_card {
    std::string name;                   // number of the card, e.g. 33-0060-3
    std::string title;
    std::vector<int> networks;          // codes of the types of the catenary (traction_code) the card is for
    bool curve { false };               // on a curve (0078)
    double stagger { 0.20 };            // z: stagger of each catenary from the axis of the track on crossing masts
    double lift { 0.15 };               // lift of the wire which goes down to the anchoring
    double common { 0.0 };              // common running c (description)
    double height { 1.70 };             // hk of the working catenary
    double anchor_rope { 6.70 };        // anchoring of the messenger and the contact wires over the rail head
    double anchor_wire { 6.70 };
    std::vector<overlap_pole> poles;
    // the first mast on which either catenary works or is lifted (the user clicks there); poles.size() when there is none
    std::size_t first_crossing() const;
    // distance along the track from the first crossing mast to the mast Index (negative before it)
    double offset( std::size_t Index ) const;
    // length of the whole overlap (from anchor mast to anchor mast)
    double length() const;
    bool fits( int Network ) const;
};

// reads the file of the templates given as lines (takes the comments // off by itself). Wrong entries are left out, a description goes to Errors
void parse_overlaps( std::vector<std::string> const &Lines, std::string const &Source, std::vector<overlap_card> &Output, std::vector<std::string> &Errors );
// loads a file; false when it can't be opened
bool load_overlaps( std::string const &Filename, std::vector<overlap_card> &Output, std::vector<std::string> &Errors );

} // namespace catenary
