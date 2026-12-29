/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// Overhead line: the direct current circuit of the new catenary (the plan "from A to Z", tests/catenary/ZASILANIE.md).
// The nodes are the ends of the spans, the branches are the spans (the resistance of the contact and messenger wires in parallel, with
// the rails as the return conductor added in series). The feeders (outlets of the substations) are voltage sources with an internal
// resistance and the diode of the rectifier: no reverse current unless they accept regeneration. The vehicles are loads with the current
// of the previous step (consumption positive, regeneration negative). The circuit is divided into islands (parts connected by branches),
// each solved on its own by an LDLᵀ factorization in a narrow envelope (the network is mostly chains), done anew only when the layout or
// the state of the feeders changes. Each step is the substitution alone, so the cost grows linearly with the number of spans.
// The module doesn't depend on the simulator: world/catenary_power_scene.cpp gives it the data, tests/catenary/test_power.cpp tests it.
// The old network (node traction without a chain) is calculated the old way, in TTraction / TTractionPowerSource.
#pragma once

#include <array>
#include <cstddef>
#include <string>
#include <vector>

namespace catenary_power {

// settings from data/traction_power.txt (without the file, these values)
struct settings {
    double rail { 0.015 };              // Ω/km, resistance of the track (two rails in parallel, with the joints): the return conductor, in series with the line
    double feeder { 0.005 };            // Ω, resistance of the connection of a feeder to the line (the feeder cable, the disconnector)
    double cabin { 0.002 };             // Ω, resistance of the connection of the line to the busbar of a sectioning cabin
    double leakage { 1.0e-9 };          // S, leakage of a node to the rails (so that an island without a feeder has a voltage of 0, not an undefined one)
    double regen_limit { 3900.0 };      // V, above it the vehicles give no more energy back (the line doesn't accept regeneration)
    // resistivity of the wires (Ω·mm²/m): hard-drawn copper contact wire (Djp100 0.182 Ω/km, Głowacki), copper ropes, aluminium, bronze
    double copper_contact { 0.0182 };
    double copper_rope { 0.0179 };
    double aluminium { 0.0287 };
    double bronze { 0.0280 };           // bronze rope (CuSi): AN ASSUMPTION, to be checked
};
settings const &current_settings();
// reads the settings from a file (called once, at the first use; an empty Path = data/traction_power.txt)
void load_settings( std::string const &Path = std::string() );

// a feeder: a voltage source with an internal resistance, a high-speed circuit breaker and the diode of the rectifier
struct source {
    std::string name;
    int node { -1 };                    // node of the circuit the feeder is connected to (its busbar)
    double voltage { 3300.0 };          // V, source voltage (no load)
    double internal { 0.2 };            // Ω, internal resistance (substation + cable)
    double trip_current { 0.0 };        // A, setting of the high-speed breaker; 0 = no breaker
    double fast_timeout { 1.0 };        // s, reclosing after a trip
    int repetition { 3 };               // so many reclosings, then the long pause
    double slow_timeout { 60.0 };       // s, the long pause
    bool recuperation { false };        // accepts regeneration (reverse current)
    bool earth { false };               // a short to the rails (an earthed disconnector), not a feeder
    // state
    bool tripped { false };             // the high-speed breaker is open
    bool locked { false };              // the long pause after the reclosings are used up
    bool conducting { true };           // the rectifier conducts (the line voltage below the source voltage, or regeneration)
    double timer { 0.0 };
    int trips { 0 };
    double current { 0.0 };             // A, current given to the line (negative: taken from regeneration)
    double output { 0.0 };              // V, voltage of the busbar of the feeder
};

// high-speed circuit breaker of an outlet (feeder) of a substation or a sectioning cabin (2026-11-30, stage C/D): on the branch from the
// busbar to the connection. Trips by current (the setting), recloses after a line test (with the line behind the breaker shorted to the
// rails it stays open and counts the attempt), locks when the attempts are used up; interlocking: the paired breaker opens along with it (Głowacki p. 211)
struct breaker {
    std::string name;                   // "substation.outlet"
    double trip_current { 0.0 };        // A; 0: doesn't trip by current
    double fast_timeout { 1.0 };        // s, reclosing
    int repetition { 3 };
    double slow_timeout { 60.0 };       // s, lockout
    int partner { -1 };                 // the paired breaker
    // state
    bool tripped { false };
    bool locked { false };
    double timer { 0.0 };
    int trips { 0 };
    bool shorted { false };             // the last line test: a short (it didn't close)
    double current { 0.0 };             // A, from the busbar to the line
};

// a branch: a span or a connection (a jumper, a cable), with a resistance
struct branch {
    int a { -1 };
    int b { -1 };
    double resistance { 0.0 };          // Ω
    int breaker { -1 };                 // breaker on the branch (an outlet); when open, the branch isn't in the circuit
    double load { 0.0 };                // A, consumption of the vehicles in this step; negative: regeneration
    double load_b { 0.0 };              // A, part of the consumption at the end b (of the consumption at the point f of the branch: f to b, 1 - f to a)
};

class circuit {
public:
    // building: the nodes are numbered from 0
    int add_node();
    int add_branch( int A, int B, double Resistance, int Breaker = -1 );
    int add_source( source const &Source );
    int add_breaker( breaker const &Breaker );
    std::vector<breaker> &breakers() { return m_breakers; }
    std::vector<breaker> const &breakers() const { return m_breakers; }
    // the layout is to be calculated again (the state of the breakers changed from outside)
    void invalidate();
    void clear();
    std::size_t nodes() const { return m_voltage.size(); }
    std::vector<branch> &branches() { return m_branches; }
    std::vector<source> &sources() { return m_sources; }
    std::vector<branch> const &branches() const { return m_branches; }
    std::vector<source> const &sources() const { return m_sources; }

    // consumption of a vehicle from a branch in this step (added to those already reported); A, negative: regeneration. Position: the point
    // of the branch from the end a (0) to b (1)
    void add_load( int Branch, double Current, double Position = 0.5 );
    void clear_loads();
    // solves the circuit with the current loads and sets the state of the breakers after a step of Dt [s]
    void solve( double Dt );
    // voltage of a node against the rails
    double voltage( int Node ) const;
    // voltage at the point Position of a branch (0: the end a, 1: b) with an own consumption of Current at that point
    double branch_voltage_at( int Branch, double Position, double Current ) const;
    // current in a branch from a to b (without its own consumption)
    double branch_current( int Branch ) const;
    // island of a node (number of the part of the circuit connected by branches)
    int island( int Node ) const;
    // division into islands after a change of the layout (solve does it itself); whether the island of a node has any feeder
    void prepare();
    bool island_powered( int Node ) const;
    // whether the island of a node has a feeder (not a short by an earthed disconnector), and whether it has a short to the rails; after prepare()
    bool island_fed( int Node ) const;
    bool island_earthed( int Node ) const;
    // feeder of the island of a node which doesn't change when the circuit is divided somewhere else (2026-12-13: the colour of a part of the
    // line in the editor): name of the feeder of the island (shorts to the rails left out), the smallest of several; empty: no feeder
    std::string island_feed( int Node ) const;

private:
    // factorization of an island: numbering, envelope, values of L and D
    struct island_cache {
        struct link { std::size_t row; std::size_t column; double conductance; };
        std::vector<int> node;                  // position in the factorization -> node of the circuit
        std::vector<std::size_t> position;      // local number in the island -> position in the factorization
        std::vector<std::size_t> first;         // first column of the envelope of a row
        std::vector<std::size_t> start;         // start of a row in value
        std::vector<link> links;                // branches (row > column)
        std::vector<double> value;
        std::vector<char> pattern;              // state of the feeders the factorization was made with
        std::vector<double> input;              // currents of the last solution, and the solution (islandLinear())
        std::vector<double> output;
        bool factored { false };
    };

    void build_islands();
    void factor_island( std::size_t Island );
    void substitute( std::size_t Island, std::vector<double> &Values ) const;
    void solve_island( std::size_t Island );
    // consumption and regeneration in the nodes of an island (numbering of the factorization)
    void islandLoads( std::size_t Island, std::vector<double> &Load, std::vector<double> &Regen ) const;
    // voltages of the nodes of an island (numbering of the factorization) with the part Scale of the regeneration
    void islandLinear( std::size_t Island, std::vector<double> const &Load, std::vector<double> const &Regen, double Scale, std::vector<double> &X );

    std::vector<branch> m_branches;
    std::vector<source> m_sources;
    std::vector<breaker> m_breakers;
    // a branch out of the circuit: its breaker is open
    bool open( std::size_t Branch ) const;
    // breakers of the outlets after a step: currents, trips, line tests and reclosings; true: the layout has changed
    bool update_breakers( double Dt );
    // line test: the line behind an open breaker is shorted to the rails
    bool lineShorted( std::size_t Breaker ) const;
    // an open breaker after a step (reclosing); true: the layout has changed
    bool updateOpenBreaker( std::size_t Breaker );
    std::vector<double> m_voltage;
    // islands: the nodes and feeders of each, the branches connected to a node
    bool m_islandsvalid { false };
    std::vector<int> m_island;                      // node -> island
    std::vector<std::vector<int>> m_islandnodes;
    std::vector<std::vector<int>> m_islandsources;
    std::vector<std::vector<int>> m_nodebranches;
    std::vector<std::size_t> m_local;               // node -> local number in the island
    std::vector<island_cache> m_cache;
    std::vector<double> m_regenscale;
};

// the line for the circuit: spans and feeders in a form independent of the simulator (world/catenary_power_scene.cpp translates the scenery into it)
struct span_input {
    std::string power;                  // name of the feeder of the span
    std::array<std::array<double, 3>, 2> ends {};           // ends of the span (contact wire), m
    std::array<int, 2> next { -1, -1 };           // span connected to the end (number in the list), -1: none
    std::array<int, 2> nextend { 0, 0 };          // with which end of its own
    std::vector<int> parallel;          // spans of a common run (an overlap span)
    double resistivity { 0.075e-3 };    // Ω/m, contact and messenger wires together (without the rails)
    // section insulator in the span: a gap in the contact wires from - to, as a part of the length of the span from the end 0 (0-1); no gap:
    // gap[ 0 ] < 0. The part before the gap belongs to the end 0, the one behind it to the end 1; the span is connected to its neighbours at
    // both ends whatever the names of the feeders are (the electrical boundary is in the gap, not at the end of the span)
    std::array<double, 2> gap { -1.0, -1.0 };
    // chain the span belongs to (number in the scenery); -1: unknown. The spans of chains are connected at the ends only within the chain
    // (a section insulator cuts it with its gap), and to other chains only by jumpers and disconnectors (link_input) and by a common run,
    // which the caller gives only for the spans of overlaps bridged electrically (2026-11-30: an insulator only insulates, the rest follows
    // from it). Without a chain (-1, the old structure of the tests) as before: the ends and the common run are connected when the name of
    // the feeder is the same
    int chain { -1 };
};
// connection of a feeder: a disconnector with a feeder cable (0655/0656) at the end of a span; its state as of a disconnector (0 closed,
// 1 open, 2 earthed: the end of the span is shorted to the rails)
struct feed_input {
    int span { -1 };
    int end { 0 };
    int state { 0 };
    int outlet { -1 };                  // outlet of the feeder (source_input::outlets) whose breaker the cable goes through; -1: straight from the busbar
};
struct source_input {
    source parameters;                  // name, voltage, resistance, breaker (node doesn't matter)
    std::array<double, 3> location {};
    bool section { false };             // sectioning cabin (the entry "section"): a busbar without a source
    bool each_part { false };           // without connections: a cable to each part of the line with its name, not to the nearest one only
                                        // (a power source of the scenery, which feeds all the chains naming it)
    // connections (disconnectors with a cable): the feeder enters the line only there. Without connections: by a cable in one place, to the end
    // of a span with its name nearest to the feeder; a sectioning cabin without connections: in each part of the line with its name (it joins the lines of the tracks)
    std::vector<feed_input> feeds;
    // outlets with high-speed breakers (a substation / cabin of the new line); name of the breaker: "feeder.outlet", partner: name of the
    // paired breaker (breaker::partner after the building). A cable without connections goes through the first outlet
    std::vector<breaker> outlets;
    std::vector<std::string> partners;  // by outlets; empty: no interlocking
};
// a disconnector or a jumper (0642 / 0648, with a 3 kV line 0650 / 0652: always state 0): connects the end of the span A with the end of
// the span B (numbers in the list of spans). State: 0 closed (a branch with almost no resistance), 1 open (nothing), 2 earthed (open, and
// the side B shorted to the rails: a source of 0 V without a resistance; a feeder of that section will trip). A feeder is connected only at
// its connections (or in one place, the nearest one), from there the current goes through spans, jumpers and disconnectors: an open
// disconnector cuts a section off also when it has the same feeder
struct link_input {
    std::string name;
    int a { -1 };
    int a_end { 0 };
    int b { -1 };
    int b_end { 0 };
    int state { 0 };
    double resistance { 0.0 };          // Ω, of a cable between the ends, on top of the contacts (a closed one)
};

struct mapping {
    circuit network;
    std::vector<int> branch;            // span -> branch of the circuit; -1 = a span in a part without a feeder (calculated the old way)
                                        // a span with an insulator: the branch of the part before the gap
    std::vector<int> branch_after;      // a span with an insulator: the branch of the part behind the gap; -1: no gap
    std::vector<std::string> sources;   // source of the circuit -> name of the feeder
    std::vector<span_input> spans;      // spans it was built of (the gaps)
    // the sections: parts of the line joined by the spans, the jumpers and the closed disconnectors, not through the busbar of a substation or
    // a cabin; each has the feeder the current comes in by (of several the one of a substation, then of the first name and outlet)
    struct section_feed {
        std::string source;             // name of the substation / cabin
        int outlet { -1 };              // number of its outlet; -1: straight from the busbar
        bool cabin { false };
    };
    std::vector<section_feed> feeds;
    std::vector<int> section;           // node of the circuit -> its section_feed in feeds; -1: a busbar, a part with no feeder
    // branch and the point on it for a pantograph at the point Along of a span (0: the end 0, 1: the end 1); false: the span is out of the
    // circuit (or that part of it is). A collector strip in the gap of an insulator: on the nearer side (bridging the gap: later, stage G)
    bool locate( std::size_t Span, double Along, int &Branch, double &Position ) const;
};
// builds the circuit. The rules (tests/catenary/ZASILANIE.md, stage B):
// - the ends of connected spans are one node when the spans have the same feeder or one of them has the name of a sectioning cabin
//   (as in the old network); different feeders: a gap (a section insulator, an insulated overlap span);
// - the spans of a common run with the same feeder are connected by the ends less than 3 m apart (jumpers 0640 at the crossing masts),
//   and when none are that near (the masts of the chains are shifted against each other), by the nearest pair of ends;
// - a feeder without connections is connected by a cable to the nearest end of a span with its name; one of the scenery (each_part) in
//   each part of the line which has such ends, a sectioning cabin likewise, but its busbar has no source: it joins the parts (the lines
//   of both tracks);
// - resistance of a span: the wires + the track (rails) over the length of the span.
// Previous: state of the breakers of the old circuit (by name), so that rebuilding it during a run doesn't clear it
// PreviousBreakers: state of the breakers of the outlets of the old circuit (by name)
void build( std::vector<span_input> const &Spans, std::vector<source_input> const &Sources, mapping &Result,
    std::vector<source> const &Previous = {}, std::vector<link_input> const &Links = {}, std::vector<breaker> const &PreviousBreakers = {} );

} // namespace catenary_power
