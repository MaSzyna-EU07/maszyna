// Catenary: the entries of suspensions (cantilevers, drop arms, suspensions on portals) from the file included with "catenary",
// and the registry of supports. The code doesn't depend on the rest of the simulator (C++17, the standard library only).
#pragma once

#include <algorithm>
#include <array>
#include <map>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace catenary {

// rod stay of a mast to the ground (Jan, 2026-12-01; volume 4 of the ESN Catalogue, cards 23-1540 / 33-1550 / 33-1560, insulated 13-1570 / 13-1580):
// two rods with M24 eyes and a turnbuckle in the middle, from the mast to the head of the foundation in the ground. On a steel mast the eye
// goes straight on a pin in a hole of the mast (the "guy" points of the mast in traction_supports.txt), on others there is a clamp 1550 on a band.
// Entry (of a suspension with a mast or of an anchoring with a mast of its own, up to kGuysMax times):
// "guy <heading> <distance> <height> <capacity> <insulation> <point>": heading in plan from the axis of the mast to the head, degrees, 0 = +X
// of the scenery, 90 = +Z; horizontal distance from the eye on the mast to the eye on the head (as the dimension 8100 of the card), m; height of the head relative to the default one (rail head + pole_lift), m;
// capacity 22 or 35 kN; insulation 0/1 (insulating sleeves); point on the mast 1..4 (the "guy" points of the mast), 0 = chosen by the exe
struct pole_guy {
    double heading { 0.0 };
    double distance { 8.10 };
    double height { 0.0 };
    int    load { 35 };
    bool   insulated { false };
    int    point { 0 };
};
inline constexpr std::size_t kGuysMax { 4 };
inline constexpr double kGuyDistance { 8.10 };          // 33-1550: 8.10 m ±0.20 horizontally
inline constexpr double kGuyRise { 7.10 };              // 33-1550 / 1540 / 1560: the top 7.10 m over the foundation
inline constexpr double kPoleLiftMax { 3.0 };           // pole_lift: at most this much up or down
inline constexpr double kMiddleGroundStep { 4.0 };      // middle_ground: a sample of the ground every so many metres (Jan, 2026-12-03)
inline constexpr std::size_t kMiddleGroundMax { 60 };   // and at most this many on a side (240 m)
// reads the values of the entry "guy" (6 numbers); false - wrong ones (Guy unchanged)
bool parse_guy( std::vector<std::string> const &Values, pole_guy &Guy );
// an entry " guy ..." for each stay (with a space in front); empty without stays
std::string write_guys( std::vector<pole_guy> const &Guys );
// cast foundation of a mast (Jan, 2026-12-02): version 1-4 (model of the foundation with the ending -0N: 01 open line, 02 between tracks, 03 low
// platform, 04 high platform) and texture 1-4 (_N), 0 - as in the data of the mast; entry "foundation <version> <texture>"
inline constexpr int kFoundationVariants { 4 };
bool parse_foundation( std::vector<std::string> const &Values, int &Variant, int &Skin );
std::string write_foundation( int Variant, int Skin );
// cast foundation higher (+) or lower (−) relative to the mast, m (Jan, 2026-12-21): the model of the foundation only, the mast and the stays remain.
// Entry "foundation_lift <m>" (up to ±kPoleLiftMax)

// number of a support on its number plate (BN-69/9317-75, card 23-0092; user 2026-12-17): the kilometre of the line and the consecutive
// number of the support on it - an ID of the mast, not a hectometre. Entry "number <km> <consecutive> [manual]"; manual - typed by hand, the editor
// doesn't change it when numbering. Without the entry (km < 0) - without a plate
struct pole_number {
    int  km { -1 };
    int  sequence { 0 };
    bool manual { false };
    bool set() const { return km >= 0 && sequence > 0; }
};
inline constexpr int kPoleNumberKmMax { 9999 };
inline constexpr int kPoleNumberMax { 999 };
// the values of the entry "number"; false - wrong ones (Number unchanged)
bool parse_pole_number( std::vector<std::string> const &List, pole_number &Number );
// " number <km> <consecutive> [manual]" or nothing
std::string write_pole_number( pole_number const &Number );

// a single entry "node <max> <min> <name> suspension ... endsuspension"
struct suspension {
    std::string name;                       // name of the entry
    double      range_max { 0.0 };          // range of visibility as in the other node entries
    double      range_min { 0.0 };
    std::string support;                    // name of the node model entry with the support
    int         card { 0 };                 // number of the catalogue card of the scheme, e.g. 1110; 0 = chosen automatically
    int         execution { 0 };            // version from the card
    std::vector<std::string> messenger;     // the spans whose messenger wire it holds (0–2)
    std::vector<std::string> contact;       // the spans whose contact wire it holds (any number)
    std::string insulators;                 // set of replaced insulators; empty = the default one
    std::vector<std::pair<std::string, std::string>> overrides; // replacements of single roles: role, part
    std::string skin;                       // replaceable texture of the whole cantilever (all its parts); empty = the default one of the file
    std::string pole_skin;                  // replaceable texture of the mast; empty = the default one of the type of the mast (traction_supports.txt)
    // points given directly, in the coordinates of the scenery: an entry without a support and without spans.
    // "at" is the axis of the contact wires at the suspension, "attach" is the vertical through the attachments of the insulators (the height doesn't matter),
    // "rope" is the axis of the messenger wire; without it the messenger wire is over the contact wires at the system height of the scheme
    bool   has_at { false };
    bool   has_attach { false };
    bool   has_rope { false };
    std::array<double, 3> at { 0.0, 0.0, 0.0 };
    std::array<double, 3> attach { 0.0, 0.0, 0.0 };
    std::array<double, 3> rope { 0.0, 0.0, 0.0 };
    // a mast from the catalogue of cantilevers in place of "attach": type and a point on the axis of the mast at the height of the rail head.
    // the attachments of the insulators, the mountings and the mast itself are computed by the exe then
    bool   has_pole { false };
    std::string pole_type;
    std::array<double, 3> pole { 0.0, 0.0, 0.0 };
    // umbrella: two entries with a mast and the same name of the umbrella are two cantilevers on one mast, on its opposite sides.
    // the first of them puts the mast; adjustable mountings (with a half with nuts) go to a common height
    std::string umbrella;
    // spread cantilever (bracket 4890; a pair of entries with the same name "umbrella" on the same side of the mast, or a single one): a point on the axis
    // of the plane of the cantilever at the mast (the axis of the mast moved along the track to the mounting point on the bracket), "spread x y z"
    // the mast is put by another entry in the same place (the third cantilever among spread ones, on the axis of the mast): this one only uses it
    bool   shared_pole { false };
    bool   above_pole { false };         // the mountings may go above the highest position on the mast (a higher clamp of the messenger wire; masts too low - temporarily)
    bool   clamp_only { false };         // holds the wires at its points with no cantilever of the catalogue: under a bridge, in a tunnel, at any model ("clamp_only")
    bool   no_y { false };               // no Y suspension at this mast, although the type of the catenary has it ("no_y"; user 2026-12-13)
    // the upper mounting (of the stay) moved vertically relative to the card, ±2.5 m (Jan, 2026-10-26, ±0.5 → ±2.5 m 2026-11-18, tubular cantilevers): the solver
    // chooses a shorter or a longer tube / rod of the stay from the same family of parts for it; entry "stay_shift <m>"
    double stay_shift { 0.0 };
    // the lower mounting (of the strut) moved vertically relative to the card, ±2.5 m (Jan, 2026-11-04, as stay_shift): the solver chooses a shorter
    // or a longer tube of the strut from the same family of parts; entry "strut_shift <m>"
    double strut_shift { 0.0 };
    // manual turn of the cantilever on its hinge about the vertical, degrees (Jan, 2026-11-04), added to the turn by the temperature; positive - the clamp
    // of the messenger wire towards +X of the cantilever. Entry "turn_by_hand <degrees>" (up to ±30°); does nothing without a hinge (an entry without a mast)
    double turn_by_hand { 0.0 };
    // lean of the mast across the track (Jan, 2026-10-19): the mast with its mountings tilted by so many degrees towards the track (negative - away from it),
    // a rotation about its base; the cantilever is put together to the tilted mountings. Entry "lean <degrees>" (up to ±10°, in the editor ±1.5°, in the expert mode ±10°); no lean of umbrellas and spread ones
    double lean { 0.0 };
    // corrections of a cantilever seen in the field (user 2026-11-18, expert mode; the card remains, the solver takes them into account):
    // stay_gap - forced distance of the clamp 4070 of the stay from the main clamp along the strut (in place of the 0.10-0.30 m of the cards),
    // metres, 0 = chosen by the solver; entry "stay_gap <m>"
    double stay_gap { 0.0 };
    // arms_spread - a set of arms put together from units (127x: two 6203-11 + 4110 at +-0.13 m along the track): half of the spacing of the units
    // along the track, metres, 0 = from the data of the set; entry "arms_spread <m>"
    double arms_spread { 0.0 };
    // rope_shift - the messenger wire (and its clamp on the tube with it) moved horizontally along the cantilever, positive towards the support,
    // metres; entry "rope_shift <m>"
    double rope_shift { 0.0 };
    // cord_shift - the clamp of the cord on the registration tube (6011, 6111) moved along it, positive towards the support, metres;
    // entry "cord_shift <m>"
    double cord_shift { 0.0 };
    // cord_band - the cord from the clamp on the registration tube goes not to the clamp of the messenger wire but to a band on the strut (a drop arm at
    // Brochów, user 2026-11-18): the part of the band and its distance from the main clamp along the strut (+ towards the support,
    // - beyond the clamp), metres; empty = as in the card. Entry "cord_band <part> <m>"
    // stay_hole - the hole of the end fitting of the stay (4400) which the pin goes into, counted from the eye from 1; 0 = chosen by the solver. Entry "stay_hole <n>"
    int stay_hole { 0 };
    std::string cord_band;
    double cord_band_at { 0.0 };
    bool   has_spread { false };
    std::array<double, 3> spread { 0.0, 0.0, 0.0 };
    // pull-off for many tracks (cards 0315/0316, 0325/0326 - intermediate): this pull-off has no mast, its rope goes on from the pull-off
    // <name> of the neighbouring track (single: from its messenger wire, double: the lower one from the clamp of the arms, the upper one from the messenger wire).
    // Entry "pull_from <name>"; "attach" is computed by the exe then
    std::string pull_from;
    // horn arrester on the mast (cards 0681/0683/0684, model 7310 by the mast - the entry "arrester" of the mast in traction_supports.txt):
    // near the top of the mast, on the side of the track, a cord 9812-6 in an arc to the messenger wire. Entry "arrester <m>": this much lower than the
    // default position (0 = the default one). No effect on the current (a model only)
    bool   arrester { false };
    double arrester_drop { 0.0 };
    // the arrester on the other side of the mast (away from the track), with the cord and the connection turned about the axis of the mast as the "away" arm of the earthing
    // (user 2026-11-22). Entry "arrester_away" after "arrester"
    bool   arrester_away { false };
    // cord of the arrester to the group earthing wire (Jan, 2026-12-06: only on masts with "arrester_earth" in traction_supports.txt -
    // concrete ones; steel ones don't have it), the clamp so many m from the mast along the wire. Entry "arrester_earth_at <m>" after "arrester"; without the entry -
    // without the cord
    bool   arrester_earth { false };
    double arrester_earth_at { 0.30 };
    // clamp of the cord of the arrester on the messenger wire (Jan, 2026-12-06): so many m from the mast in plan; negative - in the span on the other side of the mast
    // (e.g. for the cord to clear something on this side). Entry "arrester_lead_at <m>" after "arrester"; without the entry 1 m in the span behind the mast
    double arrester_lead_at { 1.0 };
    // dismantled catenary at this mast (user 2026-11-23): -1 - as the chain, 0 - complete, 1 - without wires, 2 - looted,
    // 3 - the mast only, 4 - under construction (cantilever complete, steady arm tied up under the strut, no wires yet). Entry
    // "dismantled intact|wires|looted|poles|construction|messenger_only|bare"; without the entry - as the chain. 6 - a bare mast or drop arm, without
    // mountings ("bare", user 2026-12-17: unusual supports seen in the field); the mountings alone - "poles", with insulators - with "dismantled_insulators"
    int    dismantled { -1 };
    // settings of the dismantling at this mast (user 2026-11-24): steady arm -1 - as it comes (looted - at random), 0 - hangs,
    // 1 - taken off ("dismantled_steady hang|off"); insulators hanging from the mountings when the cantilever is off: 0 - none, 1 - of the strut, 2 - of the stay,
    // 3 - both ("dismantled_insulators strut|stay|both"); turn of a loose cantilever on its hinges in degrees, ±75 ("dismantled_turn <deg>");
    // without the entry - at random
    int    dismantled_steady { -1 };
    int    dismantled_insulators { 0 };
    bool   has_dismantled_turn { false };
    double dismantled_turn { 0.0 };
    // insulator of the strut hanging from the hinge: tilt from the vertical in the plane of the hinge, + away from the mast (user 2026-11-24: hanging straight down
    // it went into the mounting); ±75, without the entry 30 away from the mast ("dismantled_tilt <deg>")
    bool   has_dismantled_tilt { false };
    double dismantled_tilt { 30.0 };
    // catenary sign We (Ie-1) on the cantilever (user 2026-11-30, card 13-2100 BPKiUI Łódź): a board in the plane of the
    // cantilever, its lower corner in the clamp 4210-2 on the registration tube, the upper one in the holder 4760-1 on the strut, where the distance between them
    // fits. Entry "sign <sign> [<texture variant from 1>] [back] [above]": the sign from kSigns, back - facing the other way (-X of the cantilever
    // in place of +X); without the entry - without a sign
    std::string sign;
    int    sign_skin { 1 };
    bool   sign_back { false };
    // above the strut, to the stay of the strut (the word "above"; Jan, 2026-12-06: the one of the catalogue, under the strut, is hardly ever seen in the field):
    // the bottom in the holder 4760-01 on the strut, the top on the tube of the stay in another one, on a rod of the stay in a flat bar bent into a hook
    bool   sign_above { false };
    // second sign, facing the other way than the first one (user 2026-12-17: signs on both sides of the cantilever, independent of
    // each other, each under the strut or above it): entry "sign2 <sign> [<variant>] [above]"; in the same place as the first one -
    // on the same flat bar, back to back with it. Without the first one - alone, facing -X of the cantilever (as the first one with "back")
    std::string sign2;
    int    sign2_skin { 1 };
    bool   sign2_above { false };
    // mast higher (+) or lower (−) relative to the rail head, m (Jan, 2026-12-01; a mast on an embankment / in a cutting): the model of the mast and of the foundation,
    // the top and the highest mounting move by this much, the cantilever stays at the height of the wires. Entry "pole_lift <m>" (up to ±kPoleLiftMax);
    // only the entry which puts the mast
    double pole_lift { 0.0 };
    pole_number number;                 // number plate of the mast (only the entry which puts the mast)
    // stays of the mast to the ground (pole_guy); only the entry which puts the mast
    std::vector<pole_guy> guys;
    // version and texture of the cast foundation (parse_foundation); only the entry which puts the mast
    int foundation_variant { 0 };
    int foundation_skin { 0 };
    double foundation_lift { 0.0 };     // cast foundation higher / lower relative to the mast ("foundation_lift")
};

// the We signs to hang on a cantilever: name in the entry, model (relative to the folder of the models), texture variants (wear)
struct sign_kind {
    char const *name;
    char const *model;
    std::array<char const *, 3> skins;
    double romb;        // m, height of the diamond of the model (the zero of the model in its lower corner): we1 - we4 0.693, we8 - we9 0.762
    double height;      // m, height of the whole board - with the plate over the diamond (b, c)
    double back;        // m, the back of the board behind the zero of the model (facing the other way)
};
inline constexpr std::array<sign_kind, 11> kSigns { {
    { "we1", "pkp/wskazniki/we1", { "pkp/wskazniki/we1", nullptr, nullptr  }, 0.693, 0.693, 0.0065 },
    { "we2a", "pkp/wskazniki/we2a", { "pkp/wskazniki/we2", nullptr, nullptr  }, 0.693, 0.693, 0.0065 },
    { "we3a", "pkp/wskazniki/we3a", { "pkp/wskazniki/we3", nullptr, nullptr  }, 0.693, 0.693, 0.0065 },
    { "we4a", "pkp/wskazniki/we4a", { "pkp/wskazniki/we4", nullptr, nullptr  }, 0.693, 0.693, 0.0065 },
    { "we4b", "pkp/wskazniki/we4b", { "pkp/wskazniki/we4", nullptr, nullptr  }, 0.693, 0.942, 0.0065 },
    { "we4c", "pkp/wskazniki/we4c", { "pkp/wskazniki/we4", nullptr, nullptr  }, 0.693, 0.942, 0.0065 },
    { "we8a", "pkp/wskazniki/we8a", { "pkp/wskazniki/we8_1", "pkp/wskazniki/we8_2", nullptr  }, 0.762, 0.762, 0.0 },
    { "we8b", "pkp/wskazniki/we8b", { "pkp/wskazniki/we8_1", "pkp/wskazniki/we8_2", nullptr  }, 0.762, 0.916, 0.0 },
    { "we8c", "pkp/wskazniki/we8c", { "pkp/wskazniki/we8_1", "pkp/wskazniki/we8_2", nullptr  }, 0.762, 0.916, 0.0 },
    { "we9a", "pkp/wskazniki/we9a", { "pkp/wskazniki/we9_1", "pkp/wskazniki/we9_2", "pkp/wskazniki/we9_3"  }, 0.762, 0.762, 0.0 },
    { "we9b", "pkp/wskazniki/we9b", { "pkp/wskazniki/we9_1", "pkp/wskazniki/we9_2", "pkp/wskazniki/we9_3"  }, 0.762, 0.916, 0.0 },
} };
inline sign_kind const *sign_named( std::string_view const Name ) {
    for( auto const &kind : kSigns ) { if( Name == kind.name ) { return &kind; } }
    return nullptr;
}
inline int sign_skins( sign_kind const &Kind ) {
    return static_cast<int>( std::ranges::count_if( Kind.skins, []( char const *Skin ) { return Skin != nullptr; } ) );
}

// dismantling: the names of the states in the file (0..3) and their reading; -1 - no such name
char const *dismantled_name( int State );
int dismantled_of( std::string_view Name );
// dismantling of an anchoring (the entry "dismantled" of the anchoring, 0..4): intact, cut, looted, gone, construction; -1 - no such name
std::string anchor_wreck_name( int State );
int anchor_wreck_of( std::string const &Name );

// chain of the catenary: the consecutive spans between the suspensions of the list (from anchor to anchor), entry
// "node <max> <min> <name> chain ... suspensions <names of the suspensions> endchain". The exe makes ordinary spans of it (TTraction):
// the span k goes from the suspension k to k+1, the contact wire through the points "at", the messenger wire through the points "rope"
struct chain {
    std::string name;                       // name of the chain; the spans get the names <name>_<number from 1>
    double      range_max { -1.0 };
    double      range_min { 0.0 };
    std::string power;                      // power supply (as in node traction)
    double      voltage { 3000.0 };         // nominal voltage, V
    double      current { 4500.0 };         // maximum current, A
    double      resistivity { 0.01 };       // as in node traction (0.01 = the default value of a scenery)
    std::string material { "cu" };          // cu, al
    double      thickness { 3.0 };          // thickness of the drawn wire (drawing without a type of the catenary)
    int         state { 0 };                // state of the wires: 0 new, 2 in between, 1 tarnished
    std::string type;                       // symbol of the type of the catenary, e.g. YwsC120-2C
    std::array<double, 4> hangers { 0.4, 4.0, 3.0, 0.04 }; // as in node traction: the lowest dropper, spacing, number of wires, spacing of the wires
    std::string parallel;                   // a span of the common running (as "parallel" in node traction); empty = none
    // anchorings (entries "anchor") before the first and after the last suspension; empty = none
    std::string anchor_start;
    std::string anchor_end;
    // contact wires anchored separately (another anchoring, usually on another mast; 0404 or the wires of a split one): then
    // anchor_start/anchor_end holds the messenger wire only (0405, the messenger wire of a split one). Empty = everything on anchor_start/anchor_end
    std::string anchor_start_contact;
    std::string anchor_end_contact;
    // midpoint anchoring (cards 63-0406 / 0408): the suspension at which the rope of the midpoint anchoring is clamped to the messenger wire,
    // and the card (0406 insulated, 0408 not); the rope goes to the masts of the neighbouring suspensions. Empty = none
    std::string middle;
    std::string middle_device { "0406" };
    std::array<double, 2> middle_heights { 0.0, 0.0 };  // the holders of the anchoring rope on the masts before and after (over the rail head); 0 = the messenger wire of the neighbour
    // midpoint anchoring of a dismantled chain (Jan, 2026-11-24, "middle_dismantled intact|cut|looted|gone|construction", the names as
    // for an anchoring): 0 the rope is left - hangs from the device on the neighbouring mast and lies on the ground, 1 cut at the device (a short
    // end), 2 only the holders on the mast, 3 nothing, 4 under construction (devices without the chains to the rope and without the rope); -1 by the chain
    int         middle_dismantled { -1 };
    // ground under the rope of the midpoint anchoring which is left and lies (Jan, 2026-12-03, "middle_ground <n> <h1> ... <hn> <m> <h1> ... <hm>":
    // before and after the middle one): heights over the rail head at the mast of the neighbour every kMiddleGroundStep horizontally from the mast of the neighbour towards
    // the middle one (the first one under the device), taken in the editor from the ground of the scenery; linear between the samples, after the last one as the last one.
    // An empty side - 0.50 m under the rail head as before
    std::array<std::vector<double>, 2> middle_ground;
    // texture of the devices of the midpoint anchoring (Jan, 2026-11-25, "middle_skin <texture>", siec_trakcyjna/siec*); empty - the default one of the fittings
    std::string middle_skin;
    // messenger wire from another suspension than the contact wires (cantilevers spread on the bracket 4890, a cantilever of the messenger wire alone at
    // a pull-off of the contact wires): at the point <suspension of the list> of the chain the contact wires go through its "at", the messenger wire through "rope" of the suspension
    // <holding the messenger wire>. Entry "messenger_from <of the list> <holding the messenger wire>", before "suspensions"
    std::vector<std::pair<std::string, std::string>> messenger_from;
    // a suspension of the list lets go of the messenger wire (true) or of the contact wires (false): they go past it, to the next point which
    // holds them. Entry "free <suspension> messenger|contact", before "suspensions"
    std::vector<std::pair<std::string, bool>> free_wires;
    // catenary with two messenger and two contact wires, anchored in pairs: from the suspension to the start / the end of the chain only
    // one pair goes on, the messenger wire and the contact wire of the number (1 - the upper messenger wire, 2 - the lower one). The other pair is a
    // chain of its own, from that suspension to its anchoring. Entry "pair <number> start|end <suspension>", before "suspensions"
    struct wire_pair {
        int number { 1 };
        bool end { true };      // to the end of the chain; false - to its start
        std::string from;
    };
    std::vector<wire_pair> pairs;
    // section break (cards 0071 / 0073 / 0075 of the old Kolprojekt): two chains meet between the masts P1 and P2 with no anchorings. The messenger
    // wire is one, with an insulator behind P1; the contact wires run side by side, each lifted at one of the masts with an insulator there and
    // clamped past it to the contact wires of the other chain. The incoming chain ends ... P1, a point between them, P2, the clamp; the outgoing
    // one begins with the clamp, P1, a point between them, P2 ... Entry "section_break start|end <P1> <other chain>", before "suspensions"
    struct break_end {
        std::string pole;       // P1: the messenger wire of this chain ends (end) or begins (start) on it
        std::string other;      // the chain it meets there
    };
    std::array<break_end, 2> section_break;     // at the start, at the end; without a mast - none
    // section insulators: in the span behind the suspension "after", of the kind "resin" (for one or two wires by the type of the catenary) or
    // "ceramic"; the spans behind it are fed by "power" (empty - the power supply of the chain). By default in the middle of the span, "at" - the distance from the suspension
    // "after" along the span in metres (Jan, 2026-10-30: to move it). Entry "insulator <suspension> <kind> <power supply|-> [at <m>]
    // [skin <texture>] [name <name>]" before "suspensions"
    struct section_insulator {
        std::string after;
        std::string kind { "resin" };
        std::string power;
        double at { -1.0 };     // m from the suspension "after"; negative - in the middle of the span
        // texture (Jan, 2026-12-02, "skin <texture>" after "at", siec_trakcyjna/siec_*): empty - by the state of the wires of the chain ("state":
        // new - siec_new, in between - siec_used, tarnished - siec_old); given - e.g. an insulator replaced with a new one
        std::string skin;
        // name to tell it from others on a list (user 2026-12-13, "name <name>" at the end of the entry); empty - without a name, as before
        std::string name;
    };
    std::vector<section_insulator> insulators;
    // second catenary of a cantilever (Jan, 2026-10-30, overlaps: 102x - second messenger and second contact wire, 117x/118x, 0115/0116, 0135/0136,
    // 0155/0156 - second contact wire, 0120, 120x - two contact wires): at the point <suspension of the list> of the chain the contact wire goes through the second
    // clamp of the contact wire of the cantilever (wire_b or second_wire), the messenger wire through the second clamp of the messenger wire (messenger_clamp_b); without one - from a cantilever
    // of the messenger wire alone (messenger_from) or freely (straight between the neighbouring points of the messenger wire). The cantilever is put together by the chain which has this
    // suspension as an ordinary one. Entry "second_net <of the list>", before "suspensions"
    std::vector<std::string> second_net;
    // insulated overlap (cards 0060/0062/0078: "in an insulated span - insulators"): insulators in the contact and messenger wires
    // going down to the anchoring at the start / end of the chain, at the crossing mast. Entry "isolated start|end [at <m>]", before
    // "suspensions"; "at" - the distance of the insulators from the crossing mast along the span (user 2026-11-22: moved as a section
    // insulator), the default one without it
    std::array<bool, 2> isolated { false, false };
    std::array<double, 2> isolated_at { -1.0, -1.0 };   // m from the crossing mast; negative - the default
    // insulators of an insulated overlap not drawn (user 2026-12-13: on the open line there is nowhere to short it any more on the way to
    // the anchor): the span is still insulated, without the insulators and the gap in the wires. Entry "isolated start|end [at <m>] hidden"
    std::array<bool, 2> isolated_hidden { false, false };
    // common running set by hand for a single span (Jan, 2026-11-04, switches: the pantograph looks all the time for the lowest
    // wire over it then, in place of keeping to the wire which goes away to its anchoring): the span behind the suspension <name> or "start"
    // (the span from the anchoring at the start), on = always, off = never; without the entry - found by itself. Entry "shared <name|start> on|off",
    // before "suspensions"
    std::vector<std::pair<std::string, bool>> shared;
    // direct electrical connections with another chain of this file (cards 33-0642 parallel and 33-0648 at switches; user
    // 2026-11-22: "there are such links at switches too"): in the span behind the suspension "after", "at" m from it along the span (negative -
    // 1.5 m), a cord from the contact wire of this chain through its messenger wire in an arc to the messenger wire of the other one and in an "S" to its contact wire. Entry
    // "connection <suspension> 0642|0648 <chain> [at <m>]", before "suspensions"; 0650 / 0652 - with the 3 kV feeder
    // (an earthing entry with a "feeder" wire of this file, card 0639): <chain> is the name of that entry
    struct connection {
        std::string after;
        std::string card { "0648" };
        std::string other;
        double at { -1.0 };
    };
    std::vector<connection> connections;
    // dismantling (user 2026-11-23, lines with their catenary taken down): 0 - the catenary is there, 1 - without wires (the cantilevers are left), 2 - looted
    // (without wires, at random without the steady arms or whole cantilevers), 3 - the masts only. Without wires the chain has no spans: neither
    // wires, nor the contact with a pantograph, nor current; no anchorings or pull-offs either. Entry "dismantled wires|looted|poles", before
    // "suspensions"; a mast can have its own exception
    int dismantled { 0 };
    // 5 - the messenger wire only (Jan, 2026-12-06, "dismantled messenger_only"): the messenger wire anchored, without contact wires, the cantilevers as under construction
    // (steady arm tied up or taken off: "dismantled_steady off" of the mast); the droppers hang on the messenger wire without a contact wire, unless
    // "dismantled_hangers off". The anchorings - as under construction (without weights), with weights - the entry "dismantled intact" of the anchoring
    bool dismantled_hangers { true };
    std::vector<std::string> suspensions;   // names of the suspensions of the same file, in order
    // too short for a span: without suspensions or a single one without an anchoring (Jan, 2026-12-06: a four-mast overlap - the catenary
    // which goes out has only an anchoring and a single crossing mast at its start)
    bool too_short() const { return suspensions.empty() || ( suspensions.size() < 2 && anchor_start.empty() && anchor_end.empty() ); }
};

// the suspension which holds the messenger wire of the chain at the point Listed (Listed itself without an entry messenger_from)
std::string const &messenger_holder( chain const &Chain, std::string const &Listed );

// weight anchoring (a tensioning device of the file traction_tensioners.txt) on an anchor mast, entry
// "node <max> <min> <name> anchor device <card> network <symbol of the type> pole <mast> x y z [on <suspension>] [file <file>] toward x y z distance <m>
// [color <colour>] [top_color <colour>] [elongation <m>] [missing <n>] [ground <m>] [height <m>] [rope_height <m>] [insulators <kind>] [guide new|old]
// [dismantled intact|cut|looted|gone|construction] [dismantled_weights guide|scattered|scrapped] [dismantled_lift <m>] [skin <texture>] endanchor".
// pole: the axis of the mast at the height of the rail head; toward: the point the wires come from (the device lies in this direction from
// the mast); distance: the distance from the midpoint or the fixed anchoring. A chain is attached to it with "anchor_start/anchor_end",
// and the last span (without droppers) ends at the end clamps of the device
struct anchor {
    std::string name;
    double      range_max { 1000.0 };
    double      range_min { 0.0 };
    std::string device { "0461" };
    std::string network;                    // symbol of the type of the catenary (traction_<symbol>.txt): number of the type and number of the contact wires
    std::string pole_type;
    std::array<double, 3> pole { 0.0, 0.0, 0.0 };
    std::string on;                         // anchoring on an existing mast: the name of the suspension (of this file or of "file") whose mast it
                                            // is; doesn't put a mast, takes the type and the point from that entry (pole only as a fallback)
    std::string gantry;                     // anchoring on a leg of a portal (entry "gantry <portal> <1|2>"): a portal of this file and its mast
    int         mast { 0 };                 // (0, 1); doesn't put a mast, the type and the point from the portal (pole only as a fallback)
    // the mast "on" or the portal "gantry" in another file of the catenary (user 2026-12-16: a catenary split into files is anchored to masts which
    // already stand in the neighbouring file), a path as in the directive "catenary"; empty - the file of the anchoring. Entry "file <path>"
    std::string file;
    std::array<double, 3> toward { 0.0, 0.0, 0.0 };
    double      distance { 700.0 };
    std::string color;
    std::string top_color;
    double      elongation { 0.0 };
    int         missing { 0 };
    double      ground { -0.50 };
    double      height { 0.0 };              // axis of the rollers over the rail head; 0 = from the assembly table (6.70). Fixed anchoring: the contact wires
    double      rope_height { 0.0 };         // fixed anchoring: the clamp of the messenger wire over the rail head; 0 = as at the last mast
    // the whole mounting higher (+) or lower (−) by so many metres relative to the height above (Jan, 2026-12-21: two anchorings on one mast
    // on the same side, one above the other), entry "shift <m>"; 0 = as before
    double      shift { 0.0 };
    // insulators in the chains to the wires: empty = auto (roller ones ESN-2025 on both with tarnished wires, otherwise resin 7150),
    // "new" resin, "old" roller ones on both, "messenger" a roller one on the messenger wire only, "contact" roller ones on the contact wires only
    std::string insulators;
    // guide of the weights: false = the tubular 5070 with a ring on the stack, true ("guide old") = the old 0454 (rings 5060, rods 5050)
    bool        old_guide { false };
    // anti-break device 4600 turned with its arms up (Jan, 2026-12-21: two anchorings on a mast with stays on both
    // sides, the arms went into the stay when down); entry "safety up"
    bool        safety_up { false };
    // the devices of a split anchoring with the safety device 4600 of two arms (a "V") in place of the two arms and the bar of the card;
    // entry "limiter messenger|contact|both", empty - as in the card
    std::string limiter;
    // dismantling (Jan, 2026-11-24), only when the chain with this anchoring is dismantled ("dismantled" > 0): "dismantled intact|cut|looted|gone|
    // construction" - 0 whole (the weights hang, the wires cut right behind the clamps), 1 cut (the stack of weights on the ground, ends of the wires),
    // 2 looted (only what is screwed right to the mast), 3 nothing, 4 under construction (holders, rollers and the lever, without weights and the chains
    // to the wires); -1 (without the entry) - by the chain: wires - whole or cut at random, looted - looted, poles - nothing, construction - under construction.
    // The weights of a cut one ("dismantled_weights guide|scattered|scrapped"): 0 slid down the guide to its bottom (to the ground without it),
    // 1 scattered at the foot of the mast, 2 scattered and the steel gone for scrap (the weights and the holders on the mast are left)
    int         dismantled { -1 };
    int         dismantled_weights { 0 };
    // scattered weights higher (+) or lower (−) by so many metres, ±1 (Jan, 2026-11-25: on an embankment a part sticks out, on a platform - a model which
    // the editor doesn't take for the ground), "dismantled_lift <m>"
    double      dismantled_lift { 0.0 };
    std::string skin;
    // an anchor mast of its own (without "on" and "gantry"): the height relative to the rail head and the stays to the ground, as in a suspension ("pole_lift",
    // "guy"). When an anchoring is put the editor adds a stay in line with it (on an existing mast - to its suspension)
    double      pole_lift { 0.0 };
    pole_number number;                     // number plate of the anchor mast of its own
    std::vector<pole_guy> guys;
    int         foundation_variant { 0 };   // cast foundation of the mast of its own, as in a suspension ("foundation")
    int         foundation_skin { 0 };
    double      foundation_lift { 0.0 };    // and its vertical shift relative to the mast ("foundation_lift")
};

// portal: two masts and a beam between them, entry
// "node <max> <min> <name> gantry beam <beam> level low|high side 1|-1 mast <mast> x y z mast <mast> x y z endgantry".
// The points are the axes of the masts at the height of the rail head; the beam goes from the first to the second one, at the clearance of the lower or the upper
// mounting of the first mast, moved along the track by the offset of the mast to the side "side". Drop arms with cantilevers are ordinary suspensions
// with "pole <drop arm> x y z" (a point on the bottom of the beam).
// A single element of a beam (a bracket on a single intermediate mast, e.g. 3017-3025): "mast <mast> x y z tip x y z" -
// masts[1] empty, points[1] is a point in the direction of the end of the bracket
struct gantry {
    std::string name;
    double      range_max { 1000.0 };
    double      range_min { 0.0 };
    std::string beam;
    bool        high { false };             // the upper mounting of the beam
    // the beam turned by 180 degrees about the vertical through its centre, the masts where they are (Jan, 2026-12-20; entry "reversed", only
    // a beam between two masts); without the entry the beam as before
    bool        reversed { false };
    int         side { 1 };
    std::array<std::string, 2> masts;
    std::array<std::array<double, 3>, 2> points {};
    std::string skin;
    // rod stays of the legs of a portal to the ground (Jan, 2026-12-03; "guy <mast 1|2> <six numbers as in a suspension>", up to kGuysMax for a mast):
    // by hand only, on the clamp 1550 (masts of portals have no holes in their data); without the entry the portal as before
    std::array<std::vector<pole_guy>, 2> guys;
    pole_number number;                     // number plate of the portal: on both legs, on the inner side
};

// group earthing (card 0805, Jan, 2026-10-25): an earthing wire along the supports, independent of the catenary. Entry
// "node <max> <min> <name> earthing poles <suspensions> endearthing": on the masts of these suspensions (in order) holders 6120 at the top
// of the mast (version from the data of the mast - "earthing" in traction_supports.txt), the wire through their "wire" points
// settings of the holder on a single mast (entry "holder <suspension> [arm] [away] [raise <m>]" after the list of the masts, only for the masts
// which change anything; Jan, 2026-11-08): arm - an arm of the earthing wire 6130 (card 0806) in place of the holder 6120, away - the holder
// or the arm turned away from the track (on the back wall of the mast), raise - a vertical shift from the default position (negative down)
// shift - drop arm of a portal: the holder 6840 moved along the beam from the axis of the drop arm (Jan, 2026-11-09); nojumper - without the connection 13-0885
// (the cords from the wire to the support; on each mast by default)
// longer - a longer arm (6131 in place of 6130; the entry "long" of the arm in traction_supports.txt; Jan, 2026-11-16); on a drop arm of a portal
// arm - an arm 6132 on the beam in place of the holder 6840
// reinforcing feeder (Jan, 2026-11-16): feeder_arm - another arm than the default one of the line (e.g. 4920 in place of 4910; entry "feeder_arm
// <name>"), fresh - the holder on a new insulator (0301-051 in place of -05 etc.; "new"); away - here: towards the track (by default the wire is away from it)
struct earthing_holder {
    std::string pole;
    std::string feeder_arm;
    std::string lpn_model;                  // LPN: the model on this mast in place of the default one (intermediate / tension one at the ends of a section)
    std::string skin;                       // texture of the parts on this mast (siec_trakcyjna/siec_*); empty - of the section or of the cantilever of the mast
    bool        fresh { false };
    bool        arm { false };
    bool        longer { false };
    bool        away { false };
    double      raise { 0.0 };
    double      shift { 0.0 };
    bool        nojumper { false };
    // a mast without a holder (user 2026-11-30: in overlaps PKP couldn't fit an arm / a mounting everywhere): the wire goes from
    // the holder of the previous mast to the next one, and only the connection 13-0885 goes from the wire to this mast. Entry "holder <mast> bare"; the ends of a section
    // always with a holder
    bool        bare { false };
    // shorting device (low voltage limiter 7360) on the mast at the end of a section with an anchoring, a wire 9845-7 from the end clamp to it, from it
    // down the mast (holders 6830) into the ground and to the rail (cards 23-0891 - the nearer rail, 0892 - the farther one; Jan, 2026-12-05). Entry "limiter near|far";
    // 0 - without, 1 - the nearer rail, 2 - the farther one
    int         limiter { 0 };
    // the connection 13-0885 moved along the wire from its default place, ±1 m (Jan, 2026-12-05: at the arm 6130 the cord went into it);
    // entry "jumper_shift <m>"
    double      jumper_shift { 0.0 };
    bool plain() const { return limiter == 0 && jumper_shift == 0.0 && feeder_arm.empty() && lpn_model.empty() && skin.empty() && false == fresh && false == arm && false == longer && false == away && raise == 0.0 && shift == 0.0 && false == nojumper && false == bare; }
};

// section of the group earthing (Jan, 2026-11-09): "from <suspension> to <suspension>" - the exe finds the masts in between by the spans
// of the chains (a mast put into / taken out of a chain enters the section by itself); "start" / "end" - the kind of the end: anchor (anchoring with the insulation
// 13-0491), plain (without the insulation 13-0492), split (insulating point 13-0493 in the span to the next section); none - the wire ends
// at a holder. The old form "poles <list>" (the masts given directly) is still read
// names of the states of the wires of a section of the earthing / reinforcing feeder / LPN in the entry ("wires <name>"), in the order of the states of the wires of the catenary
inline constexpr std::array<char const *, 4> kEarthingWires { "new", "worn", "black", "tarnished" };
// number of the state from its name; -1 - unknown
inline int earthing_wires_state( std::string_view const Name ) {
    for( std::size_t k = 0; k < kEarthingWires.size(); ++k ) { if( Name == kEarthingWires[ k ] ) { return static_cast<int>( k ); } }
    return -1;
}

struct earthing {
    std::string name;
    double      range_max { 1000.0 };
    double      range_min { 0.0 };
    std::string from;                       // section: the first and the last mast (empty - the list "poles")
    std::string to;
    std::string start;                      // kinds of the ends: anchor, plain, split or empty
    std::string end;
    std::string line;                       // the wire (entry earthing_line, "line <name>"); empty - the first one (AFL120 of the earthing)
    bool section() const { return false == from.empty() && false == to.empty(); }
    std::vector<std::string> poles;
    std::vector<earthing_holder> holders;   // only the masts with settings other than the default ones
    std::string skin;
    // state of the wires / cables of the section (user 2026-11-29, "wires new|worn|black|tarnished"): colour as of the wires of an aluminium catenary in this state
    // (traction_materials.txt); -1 - without the entry, the former colour of dull AFL
    int wires { -1 };
    // settings of the holder on the mast (suspension) of this name; the default ones without an entry
    earthing_holder holder( std::string_view const Pole ) const {
        for( auto const &item : holders ) { if( item.pole == Pole ) { return item; } }
        earthing_holder plain; plain.pole = Pole; return plain;
    }
    // stores the settings of a mast (the default ones remove the entry)
    void set_holder( earthing_holder const &Holder ) {
        std::erase_if( holders, [ &Holder ]( earthing_holder const &H ) { return H.pole == Holder.pole; } );
        if( false == Holder.plain() ) { holders.push_back( Holder ); }
    }
};

// content of the file of suspensions
// disconnector of the catenary (plan of the power supply, stage E; without a model for now - only its state in the circuit): connects two points of chains
// (a point of a chain = a suspension of its list), e.g. both sides of a section insulator (the suspension before it and the next one) or
// two catenaries at the border of the supply (an overlap). State: closed - connected, open - a gap, earthed - a gap and the side "to"
// shorted with the rails (a disconnector with an earthing contact). Entry
// "node <max> <min> <name> disconnector number <no> state closed|open|earthed from <chain> <suspension> to <chain> <suspension> enddisconnector"
struct disconnector {
    std::string name;
    double range_max { -1.0 };
    double range_min { 0.0 };
    std::string number;                     // number from the sectioning plan (e.g. 19, 101, 10 - a feeder one); empty - without a number
    int state { 0 };                        // 0 - closed, 1 - open, 2 - earthed
    std::string from_chain;
    std::string from_point;
    std::string to_chain;
    std::string to_point;                   // "to cable -": the cable of the power supply (cards 0655/0656, the old one 0617) - a cord down the mast
                                            // "to cable <disconnector>": the cable goes to that other disconnector with a cable, not to a
                                            // feeder (a bypass cable, e.g. of a side line fed from the track beside it); enough in one of the two
    // set of the disconnector on a mast (cards 83-0661...0677, user 2026-11-22: placeholders in place of models for now): card, mast (the suspension
    // on whose mast it stands; empty - from_point), height of the terminals over the rail head (negative - over the top of the mast). Without a card - as before
    // only the mark in the editor. Connections of the cords by the cards 0641 (between sections), 0643/0644 (along a portal), 0655 (cable)
    std::string card;
    std::string on;
    double height { -1.0 };
    // connection of the cord to the wires of the chain "from" / "to": m from the mast of the point in plan, in the span behind it (before it at the last one);
    // negative - in the span on the other side of the mast (user 2026-12-13: moved as the connections between sections, up to ±2 m).
    // Entries "from_at <m>" / "to_at <m>", without them 1.5 m as before
    double from_at { 1.5 };
    double to_at { 1.5 };
    // the set on the opposite face of the mast ("other_side"): by the cards 23-0541/0542 one across the track is on a side of the mast, one along
    // the track behind it
    bool other_side { false };
    std::string drive;                      // box of the drive (entry "disconnector_drive"); empty - the usual one of the card
};
char const *disconnector_state_name( int State );

// traction substation or sectioning cabin of the new catenary (user 2026-11-30, stage C/D of the plan of the power supply; the old entry
// "tractionpowersource" remains for old sceneries): a rectifier (a source with an internal resistance and a diode; a cabin - without a source, only the
// busbar) and outlets (feeders) with high-speed circuit breakers, each connected with the catenary by a disconnector with a cable of the power supply. The spans
// of the chains whose power supply has the name of the substation belong to it (a connection without an outlet and a cable without connections - as before). Entry
// "node <max> <min> <name> substation [cabin] at <x> <y> <z> [voltage <V>] [internal <Ω>] [recuperation]
// [outlet <name> [disconnector <disconnector>] [trip <A>] [reclose <s>] [repeat <n>] [lockout <s>] [partner <substation>.<outlet>]]...
//  endsubstation"
struct substation_outlet {
    std::string name;
    std::string disconnector;               // disconnector with a cable of the power supply, through which the outlet enters the catenary; empty - a cable as without connections
    double trip { 0.0 };                    // A, setting of the high-speed circuit breaker; 0 - the default one (substation / cabin)
    double reclose { 1.0 };                 // s, closing again (after a test of the line)
    int repeat { 3 };                       // this many closings, then a lockout
    double lockout { 60.0 };                // s, lockout after the closings are used up
    std::string partner;                    // interdependence (Głowacki p. 211): the cooperating circuit breaker "substation.outlet" opens together with it
};
struct substation {
    std::string name;
    double range_max { -1.0 };
    double range_min { 0.0 };
    bool cabin { false };                   // sectioning cabin: without a rectifier
    std::array<double, 3> at { 0.0, 0.0, 0.0 }; // place (a cable without connections goes to the nearest span)
    double voltage { 3300.0 };              // V, on the busbars of the substation (Szeląg, Maciołek 2013)
    double internal { 0.2 };                // Ω, internal resistance (as the old code)
    bool recuperation { false };            // inverter / intake of the recuperated energy
    std::vector<substation_outlet> outlets;
};
// default setting of the circuit breaker of an outlet: substation 3000 A (Rojek, IK: simulations IdPT = 3 kA, tests BWS 2500 and 3000 A), cabin 20 %
// lower (Głowacki p. 211)
double constexpr kSubstationTrip { 3000.0 };
double constexpr kCabinTrip { 2400.0 };
inline double outlet_trip( substation const &Station, substation_outlet const &Outlet ) {
    if( Outlet.trip > 0.0 ) { return Outlet.trip; }
    return Station.cabin ? kCabinTrip : kSubstationTrip;
}

struct suspension_file {
    std::string skin;                       // default replaceable texture of the entries without one of their own
    std::vector<suspension> entries;
    std::vector<chain> chains;
    std::vector<gantry> gantries;
    std::vector<anchor> anchors;
    std::vector<earthing> earthings;
    std::vector<disconnector> disconnectors;
    std::vector<substation> substations;
};

// reads a file of suspensions given as consecutive words (already without comments). Source: the name of the file for the messages.
// Wrong entries are left out, and a description of each error goes to Errors
// References: chains whose suspensions are not among the read entries are rejected (the whole file at once). Entries of a scenery are read
// one by one (node ... chain in a file of a layer) - false; check_chain_references then checks them for all the entries of the file
void parse_suspensions( std::vector<std::string> const &Tokens, std::string const &Source, suspension_file &Output, std::vector<std::string> &Errors, bool References = true );
// rejects the chains which name suspensions from outside the file (each with an error in Errors)
void check_chain_references( suspension_file &File, std::string const &Source, std::vector<std::string> &Errors );

// moves all the points of the file (suspensions, anchorings, portals) by Offset - the block "origin" of the scenery with the directive
// "catenary" or the entry of the catenary in it; when the editor writes the file the shift is subtracted (Sign -1)
void shift_suspensions( suspension_file &File, double const *Offset, double Sign = 1.0 );

// the entry of a suspension as text for the file (a single line, without the end of line), in the syntax which parse_suspensions reads.
// the points with an accuracy of a millimetre
std::string write_suspension( suspension const &Entry );
// the entry of a chain as text for the file (a single line)
std::string write_chain( chain const &Entry );
// the entry of a portal as text for the file (a single line)
std::string write_gantry( gantry const &Entry );
// the entry of an anchoring as text for the file (a single line)
std::string write_anchor( anchor const &Entry );
// the entry of an earthing as text for the file (a single line)
std::string write_earthing( earthing const &Entry );
// the entry of a disconnector as text for the file (a single line)
std::string write_disconnector( disconnector const &Entry );
std::string write_substation( substation const &Entry );

// data of a support from the registry
struct support_data {
    std::string type;                   // mast, gantry_mast, beam, drop
    double      height { 0.0 };         // m, height over the zero point of the model (rail head)
    double      width_base { 0.0 };     // m, width in the direction of the track at the base
    double      width_top { 0.0 };      // m, the same at the height of height
    // half of the width at the given height: the distance of the face from the axis of the support
    double half_width( double Height ) const;
};

// registry of the supports: data read from a file, searched for by the path of the model
class support_registry {
public:
    // loads the file; the errors go to Errors. returns false if the file can't be opened
    bool load( std::string const &Filename, std::vector<std::string> &Errors );
    // data of the support with the given path of the model (letter case and kind of slashes don't matter); nullptr if there is none
    support_data const *find( std::string const &Model ) const;
    std::size_t size() const { return m_supports.size(); }

private:
    std::map<std::string, support_data, std::less<>> m_supports;
};

} // namespace catenary
