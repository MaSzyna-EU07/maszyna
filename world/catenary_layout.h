// Catenary: rules of the spacing of the supports and of the choice of the suspensions from the catalogue (Kolprojekt, cards 0002, 0007, 0008,
// old catalogue 13-0002, 13-0005, 13-0008). The code doesn't depend on the rest of the simulator (C++17, the standard library only).
// The editor uses it to check what the user has put (lengths of the spans, range A) and to choose a card -
// it doesn't place anything by itself.
#pragma once
#include <map>
#include <string_view>
#include <string>
#include <vector>

namespace catenary {

// tables of the file data/traction_layout.txt
class layout_tables {
public:
    // loads a file; returns false when it can't be opened. errors in its content go to Errors
    bool load( std::string const &Filename, std::vector<std::string> &Errors );
    // reads the content given as consecutive words (already without comments)
    void parse( std::vector<std::string> const &Tokens, std::string const &Source, std::vector<std::string> &Errors );
    // nominal length of a span of the catenary with the given symbol in the wind zone Zone (1 or 2); 0 when the catenary isn't in the table
    double nominal_span( std::string const &Symbol, int Zone ) const;
    // stagger of the catenary on a curve taken for the spacing of the supports (card 0008), m
    double curve_stagger() const { return m_curvestagger; }
    // how much the messenger wire stands on the outside of a curve relative to the contact wires at a suspension (m), from the table "curve_messenger"
    // (radius - shift, linear between the rows; tighter than the first row - its value, gentler than the last one - 0).
    // Radius <= 0 (straight track) - 0. Values by eye (Jan, 2026-10-31: "a few centimetres by the radius")
    double messenger_outward( double Radius ) const;
    // symbols of the catenaries of the table, in alphabetical order
    std::vector<std::string> symbols() const;

private:
    // row of the table of the shifts of the messenger wire on a curve
    void add_messenger_outward( double Radius, double Outward );

    std::map<std::string, std::pair<double, double>, std::less<>> m_spans;
    double m_curvestagger { 0.40 };
    std::vector<std::pair<double, double>> m_messengeroutward { { 300.0, 0.10 }, { 600.0, 0.07 }, { 1000.0, 0.05 }, { 2000.0, 0.02 }, { 4000.0, 0.0 } };
    bool m_messengeroutwardread { false };   // the first row from the file replaces the default table
};

// greatest length of a span on a curve of the radius Radius with the stagger Stagger: a = 2·√(2·R·z) (card 0008)
double curve_span( double Radius, double Stagger );
// greatest length of a span: the nominal one of the catenary, and on a curve not more than of the diagram 0008. Radius <= 0 = straight track.
// returns 0 when the catenary isn't in the table
double span_limit( layout_tables const &Tables, std::string const &Symbol, int Zone, double Radius, double Stagger );

// radius of the circle through three points in the plan (x, z); 0 when they lie on a straight line (or almost)
double plan_radius( double const A[ 2 ], double const B[ 2 ], double const C[ 2 ] );

// range A on the cards of the suspensions: the last digit of the card = (A − 1.45) / 0.30, i.e. 0 for 1.45–1.75 m … 9 for 4.15–4.45 m.
// returns -1 outside the range
int reach_digit( double Reach );

// family of the cards of intermediate suspensions (ten of the catalogue): kind of the cantilever, straight track or curve, stagger towards or away from the mast
struct suspension_family {
    bool swinging { true };     // tilting (11xx); false = non-tilting (12xx)
    bool curve { false };       // curve (113x/114x, 123x/124x); false = straight track
    bool toward_pole { true };  // stagger towards the mast; false = away from it
};
// number of the ten (e.g. 1110, 1120, 1230) for a family of tubular cantilevers of volume 3 of the new catalogue
int family_decade( suspension_family const &Family );

// types of the catenary on railway lines by PKP PLK (file data/traction_lines.txt, made by tests/catenary/plk_lines.py)
struct line_span {
    char track { 'N' };      // track: N odd, P even
    double from { 0.0 };     // km
    double to { 0.0 };
    std::string network;     // symbol of the catenary; empty = a section which isn't electrified
    int speed { 0 };         // highest speed of the catenary, km/h; 0 = not given
};
struct line_entry {
    std::string number;
    std::string name;
    std::vector<line_span> spans;
};
class line_tables {
public:
    // loads a file; returns false when it can't be opened. errors in its content go to Errors
    bool load( std::string const &Filename, std::vector<std::string> &Errors );
    bool empty() const { return m_lines.empty(); }
    // line of the given number; nullptr when there is none
    line_entry const *line( std::string const &Number ) const;
    // section of the track Track of the line Number at the kilometre Km; nullptr when there is none
    line_span const *find( std::string const &Number, char Track, double Km ) const;
    // description of a type of the catenary; empty when there is none
    std::string description( std::string const &Symbol ) const;
    // speeds of the catenary of a given type on the lines of PKP PLK (user 2026-12-17: the typical speed of a type for fictional sceneries):
    // typical - the one with which the type hangs on the greatest total length of tracks, highest - the greatest one; 0 - no such type or without a speed
    struct type_speeds {
        int typical { 0 };
        int highest { 0 };
        double km { 0.0 };      // total length of the tracks with this type and a given speed
    };
    type_speeds speeds( std::string_view Symbol ) const;

private:
    bool parse_row( std::string const &Row );
    std::map<std::string, line_entry, std::less<>> m_lines;
    std::map<std::string, std::string, std::less<>> m_types;
    std::string m_current;   // line which the sections go to
};

} // namespace catenary
