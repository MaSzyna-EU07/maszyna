// Solver of the geometry of a span of the catenary (messenger wire, Y suspension, droppers).
// Self-contained code: C++17, without dependencies on the simulator. SI units (m, kg, N).
// Model: the messenger wire as a rope without stiffness, loaded with its own weight and the forces of the droppers;
// contact wire horizontal, its weight divided among the droppers by halves of the neighbouring sections.
#pragma once
#include <string>
#include <utility>
#include <vector>

namespace catenary {

constexpr double gravity = 9.80665;

// description of a type of the catenary (one entry of the catalogue of the types)
struct network_type {
    std::string symbol;                 // e.g. "YwsC120-2C"
    int         code { 0 };             // code of the catenary by the card 0002
    int         contact_count { 2 };    // number of the contact wires
    double      contact_mass { 0.890 }; // kg/m of one contact wire
    double      contact_tension { 0.0 }; // N, total tension of the contact wires; 0 = unknown
    int         messenger_count { 1 };  // number of the messenger wires
    double      messenger_mass { 1.060 };   // kg/m of one messenger wire
    double      messenger_tension { 0.0 };  // N, total tension of the messenger wires
    double      y_tension { 0.0 };      // N, tension of the Y rope (for a catenary with two messenger wires: tension of the lower one)
    double      y_mass { 0.0 };         // kg/m of the Y rope
    double      structure_height { 1.70 };  // m, system height at the suspension
    double      hanger_mass { 0.0 };    // kg, mass of a dropper with its clamps
    double      messenger_stack { 0.0 };// m, vertical distance of the messenger wires when there are two (the droppers hang on the lower one)
    double      y_junction_drop { 0.0 };// m, how much the clamp of the Y rope (of the lower messenger wire) lies below the upper messenger wire
    double      y_hanger_drop { 0.0 };  // m, correction of the length of the droppers of the Y rope (fitted to the tables, not from the catalogue)
    // length of the Y suspension by the length of the span: pairs (least length of the span, Ly), with the length of the span falling
    std::vector<std::pair<double, double>> y_length_by_span;

    double y_length( double Span ) const;
    // length of Y at a suspension of the system height Height: below kLowHeight the shortest one of the table of the type (card 23-0587
    // version 7 with the wire 120), not longer than by the length of the span (user 2026-12-13: with hk below 1 m Y by the catalogue, not a full one)
    double y_length( double Span, double Height ) const;
};

// system height below which Y at the suspension is the shortest one of the table of the type
constexpr double kLowHeight = 1.0;

struct span_input {
    double              length { 0.0 };         // m, length of the span
    std::vector<double> hanger_gaps;            // m, distances: axis of the suspension–1, 1–2, …, last–axis of the suspension
    double              height_start { -1.0 };  // m, height of the messenger over the contact wire at the first suspension (<0: of the type)
    double              height_end { -1.0 };    // m, the same at the second suspension
    bool                y_at_start { true };    // whether there is a Y rope at the first suspension (when the type provides it)
    bool                y_at_end { true };      // the same at the second suspension
    double              y_length_start { -1.0 }; // m, Ly at the first suspension (<0: of the type by the length of the span)
    double              y_length_end { -1.0 };   // m, the same at the second suspension
};

struct hanger {
    double x { 0.0 };       // m from the first suspension
    double length { 0.0 };  // m, from the contact wire to the rope it hangs on
    bool   on_y { false };  // hangs on the Y rope
};

struct point2 { double x; double y; };  // x along the span, y over the contact wire

// half of the Y rope on one side of a suspension: data needed to compute the whole rope along with the neighbouring span
struct y_half {
    double reach { 0.0 };       // m, distance of the clamp on the messenger wire from the axis of the suspension; 0 = no Y rope
    double junction { 0.0 };    // m, height of the clamp over the contact wire
    std::vector<std::pair<double, double>> loads;   // droppers: distance from the axis of the suspension [m], force [N]
};

struct span_result {
    std::vector<hanger> hangers;
    std::vector<point2> messenger;      // upper messenger wire, from suspension to suspension
    std::vector<point2> y_start;        // Y rope at the first suspension (from the axis of the suspension to the clamp)
    std::vector<point2> y_end;          // Y rope at the second suspension (from the clamp to the axis of the suspension)
    double              y_length { 0.0 };   // the length Ly used
    double              sag { 0.0 };        // greatest sag of the messenger wire relative to its chord
    y_half              y_half_start;       // halves of the Y rope at both suspensions
    y_half              y_half_end;
    // contact wire relative to the straight line between its ends (y <= 0), computed only in a span without droppers; empty = straight
    std::vector<point2> contact;
    // in a span to an anchoring: the places of the droppers by the last suspension (anchor_dropper_places())
    std::vector<double> anchor_droppers;
};

// computes the geometry of a span. Throws std::invalid_argument when the data contradict each other
// The Y rope at each suspension is computed here as if the neighbouring span was a mirror image
span_result solve_span( network_type const &Type, span_input const &Input, double Samplestep = 1.0 );

// the shortest dropper with a low system height (Jan, 2026-12-26, from the field: with 0.6 m about a half of it is left in the middle):
// a half of the lower system height of the span, no more than kShortestHanger
constexpr double kShortestHanger = 0.3;

// like solve_span, but a messenger wire which would sag lower than the shortest dropper is pulled stronger: the same curve, shallower
// (ASSUMPTION - the contact wire stays straight; in reality its own pull carries a part of its weight)
span_result SolveSpanAbove( network_type const &Type, span_input const &Input, double Samplestep = 1.0 );

// span without droppers (section to an anchoring or a tensioning device): the wires hang only under their own weight.
// Heightstart, Heightend: height of the messenger over the contact wire at the ends
span_result solve_free_span( network_type const &Type, double Length, double Heightstart, double Heightend, double Samplestep = 2.0 );

// the droppers of a span of the length Length to an anchoring (Atstart: at its start): every kAnchorDropperGap from the suspension while at least
// kAnchorDropperFree is left to the end of the wires. By the cards 13-0078-30 and 13-0078-35 (59 m from K1 to the mast of the anchoring: three,
// the first 12 m from K1). A shorter one, of kAnchorDropperFree at least, has the first of them: the spans of 22-24 m of the usual tension
// overlaps, where the cards draw none (Jan 2027-01-01)
inline constexpr double kAnchorDropperGap { 12.25 };
inline constexpr double kAnchorDropperFree { 18.0 };
std::vector<double> anchor_dropper_places( double Length, bool Atstart );

// computes the Y rope at one suspension as a single rope from the clamp in this span to the clamp in the neighbouring one
// (the rope passes freely under the suspension). Corrects the course of the rope and the lengths of its droppers in Span.
// Both sides computed from the same data give the same height on the axis of the suspension, so the halves meet.
// Atend: suspension at the end of the span; Neighbour: half of the rope of the neighbouring span at the same suspension
void join_y( network_type const &Type, span_result &Span, double Length, bool Atend, y_half const &Neighbour );

// middle of the V of a midpoint anchoring (metres from the middle suspension) in a span of the length Length with droppers at Hangers (metres from it):
// the clamps of the V - two parallel ones on the messenger wire by Arm before and beyond the middle and 6410 on the contact wire in the middle - don't sit on
// droppers (Jan, 2026-12-05): at least kVeeHangerGap from each, the middle nearest to the middle of the span, an arm not nearer to the middle
// suspension than Near and 0.5 m to the other one. Without such a place - where the clamps are the furthest from the droppers
inline constexpr double kVeeHangerGap { 0.25 };
double vee_center( std::vector<double> const &Hangers, double Length, double Arm, double Near );

} // namespace catenary
