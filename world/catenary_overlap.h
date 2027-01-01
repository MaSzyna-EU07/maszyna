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
#include <optional>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace catenary {

// role of a catenary on a mast of an overlap
enum class overlap_role { none, anchor, work, lift };

// how one catenary hangs on the mast (the end of the line "pole", past "A" or "B"); without entries - as in the whole card. Older versions
// of the game don't read it
struct overlap_net {
    std::string family;                 // family of the cantilever of traction_catalog.txt (120x on the masts K); empty - swinging tubular ones
    std::string family_inside;          // on a mast inside of the curve; empty - the same (0078: P2 105x outside, 106x inside)
    std::optional<double> height;       // height of the messenger wire over the working contact wire (hk); a lifted contact wire is nearer to it by the lift
    std::optional<double> height_inside; // the same on a mast inside of the curve
    std::optional<double> stagger;      // odsuw od osi toru
    std::optional<bool> toward;         // towards the mast (on a curve: to its outside) or away from it
    std::vector<std::pair<double, double>> curve; // radius of the curve and the stagger of the table 0027, the radii ascending
    bool rope_anchor { false };         // the messenger wire ends on this mast, the contact wires go on to an anchoring of their own (0060-20, 0062-35)
    // one messenger wire and one contact wire of the four end on this mast, the other pair goes on to the mast of its "anchor" (2C120-2C)
    bool pair_anchor { false };
    int network { -1 };                 // code of the type of this catenary when the card joins two types (0068)
    // the stagger on a curve of the radius Radius (0 - straight): of the nearest row of the table, without one the fixed one; Default - that of the card
    double stagger_at( double Radius, double Default ) const;
};

struct overlap_pole {
    std::string name;                   // K1, P1, A0... (of the card)
    double distance { 0.0 };            // m, from the previous mast along the track
    std::array<overlap_role, 2> net { overlap_role::none, overlap_role::none };  // catenary A, catenary B
    std::array<overlap_net, 2> hold;    // and how it hangs there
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
    // a section break (cards 0071, 0073, 0075) and not a tension overlap: the contact wires lifted at its two masts are clamped that many metres
    // past them to those of the other catenary, there are no anchorings; 0 - an overlap
    double merge { 0.0 };
    bool section_break() const { return merge > 0.0; }
    std::vector<overlap_pole> poles;
    // the first crossing mast (the user clicks there): either catenary works on it or is lifted, and none is anchored; poles.size() when
    // there is none
    std::size_t first_crossing() const;
    // distance along the track from the first crossing mast to the mast Index (negative before it)
    double offset( std::size_t Index ) const;
    // length of the whole overlap (from anchor mast to anchor mast)
    double length() const;
    bool fits( int Network ) const;
    // code of the type of the catenary Net when the card joins two types (0068); -1 - both alike
    int network( std::size_t Net ) const;
    // the same card from the other side: the masts from the end, the catenaries swapped
    overlap_card mirrored() const;
};

// reads the file of the templates given as lines (takes the comments // off by itself). Wrong entries are left out, a description goes to Errors
void parse_overlaps( std::vector<std::string> const &Lines, std::string const &Source, std::vector<overlap_card> &Output, std::vector<std::string> &Errors );
// loads a file; false when it can't be opened
bool load_overlaps( std::string const &Filename, std::vector<overlap_card> &Output, std::vector<std::string> &Errors );

} // namespace catenary
