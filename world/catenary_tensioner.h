/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// Catenary: tensioning device (weight anchoring), ESN Catalogue volume 1 chapter 0400 (card 23-0461 of the Supplement
// no. 2, formerly 63-0401) and the assembly table 33-0011-1. The data are in the file traction_tensioners.txt.
// The code doesn't depend on the rest of the simulator (C++17, the standard library only).
//
// Axes of the device: zero on the face of the support (on the side of the anchored span), at the height of the rail head;
// X horizontal from the support towards the anchored span (along the direction of the wires), Z up, Y = Z x X (to the left looking
// along X). Dimensions in metres.
//
// Structure (parallel pulleys, ratio 1:4): on the support the pivoting holder 4450 and the holder 4440 carry the fixed pulley
// (the double 4460-1), at the distance b from the face hangs the moving pulley (a double one too), from it the holder 4440 to the axis of the lever 6406.
// Chains of parts go from the holes of the lever to the messenger wire and to the contact wires (link, insulator, link,
// turnbuckle, equalizer, end clamps). Steel rope (cord 4490): its end fixed at the fixed pulley, four strands
// between the pulleys (groove A, then B), the free end from the fixed pulley straight down to the rod of the weights; on the rod a stack
// of weights whose bottom hangs s over the rail head. b and s from the assembly table (temperature, distance from the fixed
// or midpoint anchoring). The course of the rope is an ASSUMPTION (Jan, 2026-10-23: to be checked on photographs).
//
// How the models lie (in the axes of the part):
// pulley 4460         zero on its axis, the wheel in the plane X-Z, the axis along Y
// linear parts        (holders 4440/4450, links, insulators, turnbuckles, equalizer, end clamps, links on the rope)
// zero in the pin on the side of the support/lever, they go in -X to the other pin (an empty node,
// e.g. hole_1 of the holder 4440; length from the data); "~part" in a chain - put the other way round (4440: zero
// at the narrow end, the fork with the axis of the pulley at -X; at the moving pulley the fork is on the side of the mast)
// lever 6406          zero in the hole of the axis II (mount_2 = III), holes in +Z (I at the bottom), the holes for the wires moved in -X
// of the model (towards the wires); with the hole of the messenger wire under the one of the contact wires the lever is reversed (180 about Y)
// rod 6401/6402       zero at the bottom (under the stack), in +Z to the attachment at the top (length from the data)
// weight 63xx         zero in the middle of its bottom, in +Z; each next one turned by "turn" about Z; the colour by the version number of the model
// guide 5070          zero on the axis of the slide of the ring at the bottom, in +Z; mountings to the brackets in -X (towards the support)
// ring 5080           zero on the axis of the stack, horizontal, the point sliding on the guide in -X (towards the support); ring_at over the bottom of the stack
// ring 5060           (old guide 0454) zero on the axis of the stack, horizontal, "mount" in -X (towards the support), fixed
// rod 5050            zero in the middle of the flat bar, in +Z; in the model it stands as in the ring on the side -X, turned about the axis of the stack
// rope                stretched cord (a part of the kind cord, zero in its attachment, in +Z, scaled along Z)
#pragma once
#include <array>
#include <functional>
#include <map>
#include <string>
#include <string_view>
#include <vector>

namespace catenary {

// assembly table of a tensioning device: b (distance of the axis of the moving pulley from the face of the support) and s (height of the bottom
// of the weights over the rail head) by the temperature and the distance from the fixed/midpoint anchoring
struct tensioner_table {
    std::string name;
    double height { 6.70 };                 // axis of the pulleys over the rail head
    double rod { 2.00 };                    // length of the rod of the weights the table was computed for
    std::vector<double> temperatures;       // °C, rising
    std::vector<double> distances;          // m, rising
    // [distance][temperature]
    std::vector<std::vector<double>> b;
    std::vector<std::vector<double>> s;
    // formula of the card 13-0011 (old catalogue): b = bn - as·α·(t - tn), s = sn - 4·as·α·(t - tn); when given, it is used for the computation
    // (the rows of the table are left for comparison), without cutting to the range
    bool formula { false };
    double bn { 1.75 };
    double sn { 2.25 };
    double tn { 10.0 };
    double alpha { 17e-6 };
    // by the formula, whether the table uses it or not
    void formula_values( double Temperature, double Distance, double &B, double &S ) const;
    // values for the temperature and the distance (bilinear interpolation, cut to the edge outside the range);
    // returns false when any value was outside the range of the table
    bool lookup( double Temperature, double Distance, double &B, double &S ) const;
};

struct tensioner_weight {
    std::string name;
    double height { 0.055 };
    double mass { 27.0 };                   // kg
    double turn { 0.0 };                    // degrees: the weight at the n-th place of the stack (from 0) turned by n·turn about the vertical (90 for all)
    std::string model;                      // stem of the name of the model, e.g. 6321: model "<stem>-<NN>", NN = offset + number of the colour
    int offset { 0 };                       // 6322: 0 low (56 mm), 4 high (92 mm) - two heights are produced (Jan)
};

// number of the colour of a weight in the models (versions 1-4, Jan, 2026-10-23): 1 yellow, 2 clean grey, 3 brushed yellow, 4 ugly grey;
// takes a name (zolty, szary, zolty_pedzel, szary_brzydki) or a digit; 0 when unknown
int tensioner_color( std::string_view Name );

struct tensioner_pulley {
    std::string name;
    double diameter { 0.220 };              // at the bottom of the groove
    double width { 0.080 };
    int grooves { 2 };
    // sheave of the second groove as a separate model (4460-11), put on the axis of the pulley; the model of the pulley then has the axis and the sheave
    // of the first groove. Both turn separately by the rope which passed over them; empty = the whole pulley is a single model, turned with the groove A
    std::string sheave;
};

struct tensioner_lever {
    std::string name;
    std::map<std::string, std::pair<double, double>, std::less<>> holes; // name of the hole -> (along the axis from the hole I, shift to the side)
};

// linear part in a chain
struct tensioner_link {
    std::string name;
    double length { 0.0 };
    double roll { 0.0 };    // degrees about the axis of the chain (in the data "<part>@<degrees>"), e.g. 90 - the pin turned to the next part
};

// stack of weights and holes of the lever for a type of the catenary (number of the type of the card 0002 = traction_code)
struct tensioner_type {
    int code { -1 };
    std::vector<std::pair<std::string, int>> stack;   // from the bottom: weight, number
    std::string messenger_hole;
    std::string contact_hole;
    std::string axis_hole;
    // levers in series (2 messenger wires + 2 contact wires on one stack): the hole of the contact wires of the first lever pulls the second lever
    // with the chain "cascade" by the hole of its axis; the second one divides further into the second messenger wire and the contact wires. Empty = a single lever
    std::string second_messenger_hole;
    std::string second_contact_hole;
    std::string second_axis_hole;
    std::string rod;                    // rod, when other than the one of the device
    std::string messenger_clamp;        // end clamp of the messenger wire, when other than the one of the device
    double messenger_clamp_length { 0.0 }; // its length from the entry "part <clamp> length"; 0 = as the clamp of the device
};

// levers of a device
struct tensioner_levers {
    std::string first;
    std::string second;                 // second lever (in series), when other than the first one
};

// rope between the pulleys
struct tensioner_rope {
    std::string name;
    double diameter { 0.010 };
    std::string eye;                    // eye (thimble) at both ends of the rope, not scaled; empty = a rope without eyes
    double eye_length { 0.0 };          // from the zero of the eye (where it meets the rope) to the point "eye" (attachment), along +Z of the model
    std::string spacer;                 // spacer on the pin of the eye at the rod (6411, its axis in +Z of the model); empty = none
    double spacer_length { 0.0 };
};

// chains of parts of a device
struct tensioner_chains {
    std::vector<tensioner_link> mount;  // from the face of the support to the axis of the fixed pulley
    std::vector<tensioner_link> holder; // from the axis of the moving pulley to the axis of the lever
    std::vector<tensioner_link> hanger; // from the fixed pulley down to the rod (without the rope)
    std::vector<tensioner_link> messenger; // from the hole of the lever to the end clamp of the messenger wire (without the clamp)
    std::vector<tensioner_link> contact;   // from the hole of the lever to the equalizer or the end clamp of the contact wire
    // levers in series: from the hole of the contact wires of the first one to the axis of the second one (with an insulator) and from the hole of the messenger wire of the second one to the clamp of the second
    // messenger wire; the contact wires ("contact") go from the second lever then
    std::vector<tensioner_link> cascade;
    std::vector<tensioner_link> messenger2;
    // fixed anchoring: beyond the equalizer a chain of each wire separately
    std::vector<tensioner_link> messenger_each;
    std::vector<tensioner_link> contact_each;
    // old assemblies: the roller insulator ESN-2025 in place of 7150 (Jan, 2026-10-24: ESN-2025 - 4420 - [equalizer] - clamp);
    // empty = as the new ones
    std::vector<tensioner_link> messenger_old;
    std::vector<tensioner_link> contact_old;
};

// fixed anchoring under the beam of a portal (card 43-0463, Jan, 2026-12-05): the holder clamp at the bottom of the beam (zero of the model
// at the bottom, Y of the model towards the wires), from its eye (reach in Y of the model) the chains of the messenger and the contact wires, each on the shackle
// in place of the joint 4430; entry "beam <holder> <eye> <shackle> <length>", without the entry as below
struct tensioner_beam {
    std::string clamp { "4590-02" };
    double reach { 0.385 };
    tensioner_link shackle { "4720-01", 0.10 };
};

// pulleys in series (cards 0421, 0471, 0480): at the support the large pulley (pulley of the device) and beyond it the small one (pulley) by spacing
// on the fixed holder (4440-6), on the carriage the small one and the large one (holder 4440-5 = the chain holder); the rope from its attachment on the fixed holder
// (dead_end from the axis of the large one) over the small moving, the small fixed, the large moving and the large fixed one down. b of the table = the axis of the large moving one.
// Empty pulley = parallel pulleys (double ones)
struct tensioner_series {
    std::string pulley;
    std::string holder;
    double spacing { 0.336 };
    double dead_end { 0.703 };
    // safety device 4600 version 2 (pulleys in series, card 13-0421 item 10): arms from the axes of the small pulleys (fixed and moving) down,
    // a bar at their ends; empty = none. safety_series <arm at the fixed one> <arm at the moving one> <bar> <arm> <bar> <to the side>
    std::string arm_fixed;
    std::string arm_moving;
    std::string bar;
    double arm { 0.46268 };
    double bar_length { 1.30 };
};

// split anchoring: a device of the messenger wire alone or of the contact wires alone (only), without a lever - the chain right from the holder of the moving
// pulley; two of them are put together by the device "kind split" (joined; split <of the messenger wire> <of the contact wires>)
struct tensioner_split {
    std::string only;
    bool joined { false };
    std::string messenger;
    std::string contact;
};

// guide on the frames 5090 (frame <frame> <from the face to the axis of the guides> <guide in Y> <side of the stack: -1 at the support, +1 further> [owner]):
// the stack under the rope (Y 0), the ring turned so that its shackle meets the guide; owner puts the frames and their holders
struct tensioner_frame {
    std::string part;
    double length { 0.0 };
    double y { 0.0 };
    int side { -1 };
    bool owner { false };
};

// ends of the chains at the wires: equalizers and end clamps
struct tensioner_fittings {
    tensioner_link messenger_equalizer;
    bool messenger_equalizer_z { false }; // holes of messenger_equalizer in Z of the model (lever 6403) and not in Y (equalizer 4410)
    double messenger_spread { 0.08 };   // spacing of the two messenger wires beyond messenger_equalizer
    tensioner_link equalizer;           // equalizer of the contact wires (only with two of them)
    double equalizer_spread { 0.08 };   // spacing of the contact wires beyond the equalizer
    tensioner_link messenger_clamp;
    tensioner_link contact_clamp;
    tensioner_link contact_clamp_old;   // end clamp of the contact wires in old assemblies (5110, the old card 33-0401); empty = as the new ones
};

// safety device 4600 version 1: two arms from the axes of the pulleys (fixed and moving) which meet on the lower screw, a pair on both sides of the pulleys
struct tensioner_safety {
    std::string arm_fixed;
    std::string arm_moving;
    double arm { 1.0 };                 // spacing of the holes of an arm
    double offset { 0.06 };             // distance of each pair from the middle of the pulley to the side (of the version 2 too)
};

// guide of the weights (5070, card 33-0455) and guide ring on the stack (5080). Model of the guide: zero on the axis
// of the slide of the ring at the bottom, in +Z (length), points "mount"/"end" of the mountings to the brackets by mount in -X (towards
// the support). Ring: zero on the axis of the stack, horizontal, "mount" by ring_arm in -X (on the axis of the slide on the guide); empty = without them
struct tensioner_guide {
    std::string part;
    std::string ring;
    double length { 4.50 };
    double mount { 0.07 };
    double bottom { 0.80 };             // bottom of the guide over the rail head (card 23-0018-2: 0.80, a guide of 4.50 up to 5.30)
    double ring_arm { 0.200 };          // from the axis of the stack to the axis of the shackle which slides on the guide (card 23-5080 version 1: 200)
    double ring_turn { 0.0 };           // degrees about the axis of the stack: 0 = the guide towards the support, 90 = to the side (+Y)
    double ring_at { 1.00 };            // height of the ring over the bottom of the stack (card 23-0018-2: 1.00 m); negative = on the top of the stack
};

// holders on the support (card 33-0455): a pair front + back clamped with screws through the mast, on its walls along the wires (turned
// by 90 degrees relative to a cantilever; the spacing of the screws embraces the mast across). Front: zero on the face of the support, the screws in +X of the model
// (into the depth), hole_1 by hole_out before the face and hole_drop under the zero. Back: the same axes, on the other side.
// The pivoting holder 4450 (the first part of "mount") is held by two: the upper one straight behind mount_top, the lower one reversed by 180 degrees behind
// mount_bottom (pivot top / bottom over / under the zero of 4450)
struct tensioner_brackets {
    std::vector<std::string> poles;     // prefixes of the names of the masts, e.g. 1611-11 (the longest one which fits wins)
    double hole_out { 0.04 };
    double hole_drop { 0.04 };
    double bolt { 0.217 };
    std::string top_front;
    std::string top_back;
    std::string bottom_front;
    std::string bottom_back;
};

// brackets of the rings of the old guide (card 23-0454 items 2 and 3): the front on the face as the holders 0455 (-X of the model before the face), hole_1 by hole_out
// before the face and hole_drop under the zero; the lower and the upper ring, the back is optional ("-" = none)
struct tensioner_ring_brackets {
    std::vector<std::string> poles;
    double hole_out { 0.04 };
    double hole_drop { 0.029 };
    std::string low_front;
    std::string low_back;
    std::string high_front;
    std::string high_back;
};

// old guide of the weights (card 23-0454, chosen in the anchoring with "guide old"): in place of the tube 5070 with the ring 5080
// on the stack two fixed rings 5060 on the brackets 4550, the rods 5050 in each of them (flat bars of 1.2 m with their ends bent
// outwards); the stack goes through the rings. Ring: zero on the axis of the stack, horizontal, the point "mount" by ring_mount in -X
// (towards the support), in the hole of the bracket. Rod: zero in the middle, position rod_at in the axes of the ring, copies
// turned about the axis of the stack every 360/rods degrees from rod_turn. Heights of the middles of the rings over the rail head: rings
struct tensioner_old_guide {
    std::string ring;
    std::string rod;
    double ring_mount { 0.20322 };
    std::vector<double> rings;
    std::array<double, 3> rod_at { -0.1775, 0.0, 0.03 };
    double rod_turn { 45.0 };
    int rods { 4 };
    std::vector<tensioner_ring_brackets> brackets;
};

// pivoting holder 4450 between the two holders of the support
struct tensioner_pivot {
    double top { 0.0 };
    double bottom { 0.0 };
    // the hole at the end of the holder (axis of the fixed pulley) over its zero: the holder goes down by this much, so that the pulley stays at its height
    // (5040: hole_1 0.03 over mount_bottom; entry "pivot <top> <bottom> [rise <m>]")
    double rise { 0.0 };
};

struct tensioner_device {
    std::string name;                   // card, e.g. 0461
    // title to choose from in the editor (a card with a variant shown on the list in spite of "-" in its name); empty = none
    std::string title;
    std::string table;
    std::string pulley;
    tensioner_levers levers;
    std::string rod;
    tensioner_rope rope;
    tensioner_chains chains;
    // fixed anchoring (kind fixed): without pulleys and weights; two pivoting holders of the anchoring on the support (the first part of "mount",
    // 4430) - of the messenger wire at its height, of the contact wires at theirs, each in a pair of the holders item 1 (card 43-0453).
    // Beyond the equalizer a chain of each wire separately (…_each), two messenger wires through messenger_equalizer (catenary 32, 35)
    bool fixed { false };
    tensioner_beam beam;
    tensioner_series series;
    tensioner_split split;
    tensioner_frame frame;
    tensioner_fittings fittings;
    tensioner_safety safety;
    tensioner_guide guide;
    tensioner_old_guide old_guide;
    std::vector<tensioner_brackets> brackets;
    tensioner_pivot pivot;
    std::vector<tensioner_type> types;
    tensioner_brackets const *brackets_for( std::string const &Pole ) const;
    tensioner_ring_brackets const *ring_brackets_for( std::string const &Pole ) const;
    tensioner_type const *type( int Code ) const;
};

class tensioner_catalog {
public:
    bool load( std::string const &Filename, std::vector<std::string> &Errors );
    void parse( std::vector<std::string> const &Lines, std::string const &Source, std::vector<std::string> &Errors );
    // anchorings of the messenger wire alone and of the contact wires alone on separate masts (Jan, 2026-12-22): of each full weight anchoring on a single
    // stack "<card>-m" and "<card>-c" - the same assembly with the holders and the guide, without the lever, with the chain of one group of wires.
    // The halves of a split one (0482-m/-c, 0486-m/-c) are for a single mast: the messenger wire has the frame of the guides there, the contact wires stand off on 5040
    void add_halves();
    tensioner_table const *table( std::string_view Name ) const;
    tensioner_weight const *weight( std::string_view Name ) const;
    tensioner_pulley const *pulley( std::string_view Name ) const;
    tensioner_lever const *lever( std::string_view Name ) const;
    tensioner_device const *device( std::string_view Name ) const;
    std::vector<tensioner_device> const &devices() const { return m_devices; }
    std::map<std::string, double, std::less<>> const &part_lengths() const { return m_lengths; } // lengths of the linear parts (rod)
    // number of the type of the catenary for the devices: a catenary without data of its own takes those of another one (entry "network <symbol> as <code>"), otherwise its code
    int code_for( std::string const &Symbol, int Code ) const;

private:
    // lengths of the clamps of the messenger wire replaced by the types of the catenary (the entry "part" may stand in the file after the device)
    void resolve_type_clamps();
    void add_half( tensioner_device const &Whole, bool Messenger );

    std::vector<tensioner_table> m_tables;
    std::vector<tensioner_weight> m_weights;
    std::vector<tensioner_pulley> m_pulleys;
    std::vector<tensioner_lever> m_levers;
    std::vector<tensioner_device> m_devices;
    std::map<std::string, double, std::less<>> m_lengths;
    std::map<std::string, int, std::less<>> m_networks;
};

struct tensioner_input {
    int type { 3 };                     // number of the type of the catenary (traction_code)
    int contacts { 2 };                 // number of the contact wires
    int messengers { 1 };               // number of the messenger wires (fixed anchoring of the catenaries 32, 35: two)
    double messenger_stack { 0.04 };    // vertical distance of the two messenger wires in the span (the second one aims this much lower)
    double temperature { 10.0 };        // °C
    double distance { 700.0 };          // m, from the fixed or the midpoint anchoring
    double elongation { 0.0 };          // m, permanent elongation of the catenary since the last adjustment (the pulley nearer to the support)
    int missing { 0 };                  // missing weights (from the top of the stack)
    // catenary which gets shorter with a tension lower than of the full stack (missing weights): stiffnesses EA of all the messenger
    // wires and of all the contact wires (daN), weight of the catenary per metre which hangs on the messenger wire (daN/m) and the mean length
    // of a span (m). The messenger and the contact wires shorten elastically, and the messenger wire also sags more, so the device is pulled towards the
    // spans: the pulley further from the support, the weights higher. Stiffness 0 = without it (the table as with the full stack)
    double messenger_stiffness { 0.0 };
    double contact_stiffness { 0.0 };
    double load { 0.0 };
    double span { 0.0 };
    std::string color;                  // colour of the weights (tensioner_color); empty = grey
    std::string top_color;              // colour of the highest weight; empty = as the rest
    bool old_fittings { false };            // end clamps of the contact wires 5110 (tarnished wires)
    // roller insulators (chains messenger_old / contact_old) on the messenger wire / contact wires
    bool old_messenger { false };
    bool old_contact { false };
    // fixed anchoring under the beam of a portal (0463): the zero of the device at the bottom of the beam, both chains from the eye of the holder; beam_reach > 0 -
    // the eye of the model (otherwise of the device)
    bool beam { false };
    double beam_reach { 0.0 };
    bool safety_up { false };               // arms of the safety device 4600 upwards (a stay on the side of the wires, two anchorings on a mast)
    // pulleys in series: the safety device of two arms (entry "safety" of the device) in place of the one with a bar; a device of all the wires
    // takes it when both are set
    bool two_arms_messenger { false };
    bool two_arms_contact { false };
    bool old_guide { false };               // old guide of the rings 5060 and the rods 5050 (card 23-0454) in place of the tube 5070
    // points at which the chains to the messenger wire and to the contact wires aim (the last suspension, axes of the device);
    // without them the chains are horizontal along +X
    bool aimed { false };
    std::array<double, 3> messenger_target { 0.0, 0.0, 0.0 };
    std::array<double, 3> contact_target { 0.0, 0.0, 0.0 };        // old assembly (tarnished wires): the end clamps of the contact wires 5110 in place of 5120
    double height { 0.0 };              // axis of the pulleys over the rail head; 0 = from the table. Higher/lower: the weights by the same amount (the same rope)
    double rope_height { 0.0 };         // fixed anchoring: clamp of the messenger wire over the rail head; 0 = as the wire at the last suspension
    double shift { 0.0 };               // the whole mounting higher (+) / lower (−) relative to the height above (two anchorings one above the other)
    double ground { -0.50 };            // lowest position of the bottom of the weights relative to the rail head (ground, foundation); an ASSUMPTION
    // device without the tension of the wires (dismantled catenary - it hangs from the joint, user 2026-11-28): the moving pulley goes away from the fixed one until
    // the arms of the safety device 4600 are straight - the device hangs in one line; the bottom of the weights doesn't change
    bool slack { false };
    // messenger wire alone (Jan, 2026-12-06): there are no contact wires, the lever tilted by 45 degrees towards the messenger wire (its hole nearer to the wires)
    bool messenger_only { false };
    double weight_of_kilogram { 0.981 }; // daN/kg
    // support: name of the mast (choice of the holders) and its thickness from the face to the back (along the wires; mast 161x - the width along the track,
    // the screws of the holders go through it) at the height over the rail head; empty = without holders
    std::string pole;
    std::function<double( double )> depth;
    // angle of the axis of the support (from the face towards the anchored span) in the axes of the device, radians about +Z: the device from the joint
    // 4450 is pulled to the wires, and the holders, the guide, the ring and the stack stay at the support (0 = the support in line with the wires)
    double structure_angle { 0.0 };
};

struct tensioner_placement {
    std::string role;
    std::string part;
    std::array<double, 3> position { 0.0, 0.0, 0.0 };
    std::array<double, 9> rotation { 1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0 };  // by rows, the columns are the axes of the part
    std::array<double, 3> scale { 1.0, 1.0, 1.0 };
};

// joint of the device (dismantling, Jan, 2026-11-25): after the wires are cut the parts of the group hang freely down from it. Group: "*" - the whole
// weight device except for the holders on the support, the stack and the guide (joint 4450 in the holes of the holders); "messenger" /
// "contact" - chain of a fixed anchoring from its joint; with the prefix "contact_device." - the device of the contact wires of a split anchoring
struct tensioner_hinge {
    std::string group;
    std::array<double, 3> at { 0.0, 0.0, 0.0 };
};

struct tensioner_result {
    std::vector<tensioner_placement> parts;
    std::vector<tensioner_hinge> hinges;
    std::vector<std::vector<double>> rope;  // points of the rope (x, y, z) in order, from its attachment at the fixed pulley to the rod
    double b { 0.0 };                       // position of the moving pulley and of the bottom of the weights
    double s { 0.0 };
    double lowest { -0.5 };                 // lowest possible position of the bottom of the weights: the ground or the bottom of the guide (the ring at its end)
    double stack_height { 0.0 };
    double height { 0.0 };                  // axis of the pulleys over the rail head
    double lever_tilt { 0.0 };              // radians: how much the holder of the lever goes down from the horizontal (the lever from the vertical towards the support at the top)
    // rotation of the sheaves (radians about +Y of the device) from the position at +10 °C: the rope which passed over the groove / radius
    double turn_fixed_a { 0.0 };
    double turn_fixed_b { 0.0 };
    double turn_moving_a { 0.0 };
    double turn_moving_b { 0.0 };
    int weights { 0 };                      // weights which hang
    double tension { 0.0 };                 // daN, total tension of the catenary from the weights (zero when the weights stand on the ground)
    double nominal_tension { 0.0 };         // daN, tension of the full stack (as in the table)
    double shortening { 0.0 };              // m, how much the pulley moved from the table by a lower tension (elasticity and sag)
    double messenger_tension { 0.0 };
    double contact_tension { 0.0 };
    std::array<double, 3> messenger_end { 0.0, 0.0, 0.0 };         // where the messenger wire ends (its end clamp)
    std::vector<std::vector<double>> rope2;  // split anchoring: the rope of the device of the contact wires (rope - of the device of the messenger wire)
    // levers in series: the second messenger wire (from the second lever) and the tensions of both separately (messenger_tension is their sum)
    bool cascade { false };
    bool fixed { false };                   // fixed anchoring (without weights; b, s, the tension are zero)
    double rope_height { 0.0 };             // fixed anchoring: height of the clamp of the messenger wire (height - of the contact wires)
    std::array<double, 3> messenger2_end { 0.0, 0.0, 0.0 };        // second messenger wire: from the second lever or beyond the equalizer of a fixed anchoring
    std::array<double, 2> messenger_tensions { 0.0, 0.0 };
    std::vector<std::vector<double>> contact_ends;       // where the contact wires end
    bool grounded { false };                // weights resting on the ground: the catenary without a tension from the device
    // mountings of the guide to the brackets on the support (the lower and the upper one, axes of the device); has_guide = false without a guide
    bool has_guide { false };
    std::array<double, 3> guide_mount { 0.0, 0.0, 0.0 };
    std::array<double, 3> guide_end { 0.0, 0.0, 0.0 };
    std::vector<std::string> warnings;
};

// puts the device together. false when data are missing (the device, the type, the table, the pulley, the lever, the holes)
bool solve_tensioner( tensioner_catalog const &Catalog, tensioner_device const &Device, tensioner_input const &Input, tensioner_result &Result );

// vertex of a procedural solid in the axes of the device; each three make a triangle, anticlockwise
// looking from outside (in the right-handed axes of the device)
struct tensioner_vertex {
    std::array<double, 3> position;
    std::array<double, 3> normal;
};

// what the ends of a rope have
struct rope_ends {
    std::string eye;                    // an eye (zero where it meets the rope, the point "eye" in +Z at the attachment) at both ends; empty = none
    double eye_length { 0.0 };
    std::string spacer;                 // sliding spacer (6411) on the pin of the eye at the rod of the weights (the end of the rope), its axis along the pin; empty = none
    double spacer_length { 0.0 };
};

// the rope as a single procedural solid: a tube of the radius Radius with Sides walls along the whole path Result.rope (the arcs on the
// pulleys every 5°), without joints. The eyes of Ends are added to Result.parts; the tube is shorter by them
void tensioner_rope_solid( tensioner_result &Result, double Radius, int Sides, rope_ends const &Ends, std::vector<tensioner_vertex> &Triangles );

} // namespace catenary
