// Catenary: the catalogue of the types read from data files and the geometry of a span computed with the solver.
// The code doesn't depend on the rest of the simulator (C++17, the standard library only), so that it can be tested separately.
#pragma once
#include <array>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "world/catenary_solver.h"

namespace catenary {

// contact or messenger wire of the table of wires
struct wire_data {
    double mass { 0.0 };        // kg/m
    double diameter { 0.0 };    // m
    double area { 0.0 };        // m², active section (for elastic elongations); 0 = unknown
    double modulus { 0.0 };     // Pa, elastic modulus of the wire (stranded ones: lower than of a solid wire); 0 = unknown
};

enum class rope_metal { copper, steel, bronze };

// full description of a type of the catenary: data for the solver and data needed only for drawing
struct network_definition {
    network_type type;
    std::string  hanger_table;              // name of the table of the spacing of the droppers
    double       contact_spacing { 0.0 };   // m, distance of two contact wires; 0 = to be taken from the scenery
    wire_data    contact_wire;
    wire_data    messenger_wire;
    // metal of the messenger wire (entry "catenary_wire_metal"): a steel one (Fe70-2C) drawn as steel ropes, a silicon bronze one (KB) in its own colour
    rope_metal   messenger_metal { rope_metal::copper };
    wire_data    y_wire;
    wire_data    hanger_wire;               // cord of the droppers
    double       y_plan_offset { 0.5 };     // course of the Y rope in the plan on a curve: 0 = through the axis of the suspension, 1 = straight from clamp to clamp
};

// catalogue of the types of the catenary. The files are read when first used; each error is reported only once
class type_registry {
public:
    // catalogue with the files traction_<symbol>.txt and traction_tables.txt
    void directory( std::string_view Path );
    // receiver of the messages on errors in the data
    void report_to( std::function<void( std::string const & )> Receiver ) { m_receiver = std::move( Receiver ); }
    bool has_receiver() const { return static_cast<bool>( m_receiver ); }
    // returns the description of a type or nullptr when its file is missing or incomplete. The pointer stays valid until the end of the program
    network_definition const *find( std::string const &Symbol );
    // symbol of a single pair (one messenger wire, one contact wire) of a type with two of each: a description made of that of the type
    static std::string pair_symbol( std::string_view const Symbol ) { return std::string( Symbol ) + "/pair"; }
    // distances of the droppers for a span of the given length: axis of the suspension–1, 1–2, …, last–axis of the suspension.
    // a length which isn't an integer: the row of the nearest integer with the middle distances stretched;
    // a length outside the table: distances by the rule with the end distance and the greatest distance of the nearest row
    std::vector<double> hanger_gaps( std::string const &Table, double Length );

private:
    void load_tables();
    std::unique_ptr<network_definition> load_type( std::string const &Symbol );
    network_definition const *find_loaded( std::string const &Symbol );
    void report( std::string const &Message );

    std::function<void( std::string const & )> m_receiver;

    std::mutex m_mutex;
    std::string m_directory { "data/" };
    bool m_tablesloaded { false };
    std::map<std::string, wire_data, std::less<>> m_wires;
    std::map<std::string, std::map<int, std::vector<double>>, std::less<>> m_spacing;
    std::map<std::string, std::unique_ptr<network_definition>, std::less<>> m_types; // nullptr = a wrong type, already reported
    std::map<std::string, bool, std::less<>> m_reported;
};

// common catalogue of the types
type_registry &types();

struct vec3 {
    double x;
    double y;
    double z;
    friend vec3 operator+( vec3 const &Left, vec3 const &Right ) { return { Left.x + Right.x, Left.y + Right.y, Left.z + Right.z }; }
    friend vec3 operator-( vec3 const &Left, vec3 const &Right ) { return { Left.x - Right.x, Left.y - Right.y, Left.z - Right.z }; }
    friend vec3 operator*( vec3 const &Left, double const Right ) { return { Left.x * Right, Left.y * Right, Left.z * Right }; }
};

// position of a span in the scenery: the ends of the contact wire (axis of the catenary) and the ends of the messenger wire
struct span_points {
    vec3 contact_start;
    vec3 contact_end;
    vec3 messenger_start;
    vec3 messenger_end;
    // the second (lower) messenger wire ends elsewhere than the distance of the messenger wires under the first one (end clamp of an anchoring with two of them)
    bool messenger2_start_set { false };
    bool messenger2_end_set { false };
    vec3 messenger2_start;
    vec3 messenger2_end;
    // spacing of the contact wires in the clamps at the start and the end of the span, other than in the type (arms 6207/6208: 0.10 m); it goes
    // into the spacing of the type by the first dropper. 0 = as in the type
    std::array<double, 2> contact_spread { 0.0, 0.0 };
    // Ly at the suspension at the start and the end of the span (<0: of the type by the length of the span)
    std::array<double, 2> y_length { -1.0, -1.0 };
};

// computed span
struct span_solution {
    double      length { 0.0 };     // m, horizontal length of the span
    span_result result;
};

// computes a span. Ystart, Yend: whether there is a Y rope at the given suspension (if the type provides it for this length).
// empty Hangergaps means a section without droppers (to an anchoring or a tensioning device): the wires alone under their own weight
// returns false and a description in Error when the span can't be computed
bool solve_span_points( network_definition const &Definition, std::vector<double> const &Hangergaps, span_points const &Points,
                        bool Ystart, bool Yend, span_solution &Solution, std::string &Error );

// makes the Y rope at one suspension agree with the half of the rope of the neighbouring span (see join_y in the solver)
void join_y( network_definition const &Definition, span_solution &Solution, bool Atend, y_half const &Neighbour );

// half of a Y rope in the axes of the scene: data for the course of the rope in the plan along with the neighbouring span
struct y_side {
    bool   valid { false };     // false = there is no Y rope at this suspension
    double reach { 0.0 };       // m, distance of the clamp from the axis of the suspension
    vec3   junction;            // clamp on the messenger wire
    vec3   axis;                // point of the messenger wire on the axis of the suspension
};

// course of the Y rope in the plan on one side of a suspension: a gentle arc from clamp to clamp
struct y_plan {
    bool   valid { false };     // false = the rope in the plan under the chord of the messenger wire
    double reach { 0.0 };       // m, distance of the clamp in this span from the axis of the suspension
    double total { 0.0 };       // m, distance between the clamps along the messenger wire
    // arc: the clamp in this span, the control point, the clamp in the neighbouring one (x and z count)
    vec3 start;
    vec3 control;
    vec3 end;
    // point of the rope at the distance Distance from the axis of the suspension, into this span
    vec3 point( double Distance ) const;
};

// collects the data of half of a Y rope from a computed span
y_side make_y_side( span_solution const &Solution, span_points const &Points, bool Atend );

// finds the course of the Y rope in the plan. On a curve the messenger wire bends on the axis of the suspension, and the Y rope, clamped on the wire
// on both sides, passes beside this bend in a gentle arc. How far from the bend is decided by the entry of the type
// y_plan_offset: 0 = the rope goes through the axis of the suspension, 1 = it goes straight from clamp to clamp.
// Both sides computed from the same data give the same course
y_plan solve_y_plan( network_definition const &Definition, y_side const &Mine, y_side const &Other );

// elements of a span to be drawn
enum class element_kind { contact, messenger, y_rope, hanger, link };
enum class fitting_kind { rope_clamp, wire_clamp, y_clamp, link_clamp, spacer, limiter_clamp };

// section of a wire, a rope or a cord
struct span_element {
    vec3 from;
    vec3 to;
    element_kind kind;
};

// joint: clamp of a dropper on the messenger and on the contact wire, clamp of the Y rope on the messenger wire, clamp which joins two messenger wires, spacer
// clamp of two contact wires (spacer: position halfway between the wires)
struct span_fitting {
    vec3 position;
    vec3 along;         // direction of the wire at this place, horizontal, unit vector
    fitting_kind kind;
    double spread { 0.0 };  // spacer clamp: distance of the contact wires at this place
    bool on_y { false };    // clamp of a dropper at the top: on the Y rope, not on the messenger wire
};

struct span_geometry {
    std::vector<span_element> elements;
    std::vector<span_fitting> fittings;
};

// collects the elements of a span in the axes of the scene.
// Fallbackoffset: half of the distance of the contact wires of the scenery, used when the type doesn't give it.
// Ystart, Yend: course of the Y ropes in the plan; by default under the chord of the messenger wire
void build_geometry( network_definition const &Definition, span_solution const &Solution, span_points const &Points,
                     double Fallbackoffset, span_geometry &Output, y_plan const &Ystart = {}, y_plan const &Yend = {} );

// sections for drawing a span with lines: consecutive pairs of points in Output
void build_lines( network_definition const &Definition, span_solution const &Solution, span_points const &Points,
                  double Fallbackoffset, std::vector<vec3> &Output, y_plan const &Ystart = {}, y_plan const &Yend = {} );

// vertex of a solid: position and normal for the shading
struct solid_vertex {
    vec3 position;
    vec3 normal;
};

// solids to be seen from near: wires and ropes as prisms with the diameters of the table of wires (Wires), at the
// joints placeholder boxes to be replaced with models of the clamps (Fittings). Each three vertices make a triangle.
// The wires and the fittings are separate, as they are drawn with various materials
// contact wire from near (Jan, 2026-12-03): the section Djp (Kolprojekt vol. 6, 26-9871: a circle D with two grooves for the clamps) in place of
// a hexagon, with a fixed vertical; Wear - wear by pantographs [m], a flattened bottom. Without the section as so far
struct contact_profile {
    bool   profiled { false };
    double wear { 0.0 };
};
void build_solid( network_definition const &Definition, span_geometry const &Geometry, std::vector<solid_vertex> &Wires, std::vector<solid_vertex> &Fittings,
    contact_profile const &Profile = contact_profile {} );
// section of a Djp wire of the diameter Diameter, worn by Wear at the bottom: edges in a plane (u sideways, v up), going
// anticlockwise; round - part of the circle (radial normals), otherwise a flat wall
struct profile_edge {
    double u0;
    double v0;
    double u1;
    double v1;
    bool round;
};
std::vector<profile_edge> contact_profile_edges( double Diameter, double Wear );

// crossing of the contact wires of two spans over a switch (card 33-0561 "mechanical connections of a switch"): the wire
// of the other span passes over the wire of this one higher by more than 0 but less than kCrossingLimiterGap (e.g. 5.40 and 5.41 m).
// A limiter is put on the lower wire: two clamps 5380-1 ~1.80 m apart and 2.0 m of contact wire above them
// (9871-1 with Djp 100, 9871-3 with Djp 150). The upper wire passes between the lower one and this section, so a pantograph
// which lifts either of them lifts both
double constexpr kCrossingLimiterGap { 0.03 };
struct crossing_point {
    vec3 position;      // point on the lower wire (of this span) under the crossing
    vec3 along;         // direction of the lower wire, horizontal, unit vector
    double gap { 0.0 }; // m, how much higher the wire of the other span is
    // limiter for several crossings at once (the wire of a diverging track in a "V" passes over the lower one and comes back, user 2026-11-16: the limiter
    // begins before the first crossing and ends beyond the second one): position - the first, last - the last crossing on this wire
    bool spread { false };
    vec3 last { 0.0, 0.0, 0.0 };
};
// crossing of the contact wires of two spans in the plan where the wires are vertically nearer than Limit (both ways): a point on the wire
// of the span Mine, its direction and the difference of the heights (the other one minus this one, with its sign)
struct crossing_raw {
    vec3 position;
    vec3 along;
    double gap { 0.0 };
};
void crossing_points( span_geometry const &Mine, span_geometry const &Other, double Limit, std::vector<crossing_raw> &Output );
// crossings on the same lower wires joined into limiters: points on one wire (up to 3 cm to the side of its direction)
// up to 25 m apart - a single limiter from the first to the last (spread), a single point - 2 m in its place as so far
void group_crossings( std::vector<crossing_raw> const &Points, std::vector<crossing_point> &Output );
// crossings of the contact wires of this span (Mine) with those of the other one (Other) where the other one goes higher by (0, kCrossingLimiterGap).
// A separate limiter on each lower wire; crossings of the same lower wire with two upper ones (up to 2 m along it, about 0.7 m
// with the slope 1:9) are joined into one, halfway between them
void find_crossings( span_geometry const &Mine, span_geometry const &Other, std::vector<crossing_point> &Output );
// solids of the limiter at a crossing: the section of wire (Wires) of the radius of the contact wire Radius and the clamps (Fittings).
// PLACEHOLDERS: the clamps 5380-1 as boxes until there are models, the section above the lower wire so that it passes over the upper one
// Clamps (Jan, 2026-12-04): in place of the boxes of the clamps 5380 - their places (axis of the lower wire, limiter_clamp) for the model;
// Lift > 0 - the axis of the section above the axis of the lower wire by the model of the clamp (the point "wire"), otherwise as so far
// Profile - contact wire with its section: the section of the limiter of the same wire, mounted upside down (Jan, 2026-12-04)
void build_crossing_limiter( crossing_point const &Crossing, double Radius, std::vector<solid_vertex> &Wires, std::vector<solid_vertex> &Fittings,
    std::vector<span_fitting> *Clamps = nullptr, double Lift = 0.0, contact_profile const *Profile = nullptr );

// diameter of a wire: from the table, and when it isn't there, estimated from the mass as of a copper rope
double wire_diameter( wire_data const &Wire );

// the same in one step for a span computed alone, with a Y rope at both suspensions
bool build_span_lines( network_definition const &Definition, std::vector<double> const &Hangergaps, span_points const &Points,
                       double Fallbackoffset, std::vector<vec3> &Output, std::string &Error );

} // namespace catenary
