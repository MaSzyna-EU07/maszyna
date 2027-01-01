// Catenary: a cantilever put together from the parts of the catalogue.
// The catalogue (parts, sets of steady arms, schemes of the cards, ways of assembly) is read from a data file.
// The solver doesn't know any particular cantilever: it puts it together from building blocks (a member from a point in a direction, a tangent to
// an eye, a clamp at a given height, a stepwise choice of the length, a part hanging in line with a cord...) in the order given
// in the block "assembly" of the data file. The blocks are described in the comment above them in the data file.
// The code doesn't depend on the rest of the simulator (C++17, the standard library only).
//
// Axes of the cantilever: zero on the axis of the contact wires at the suspension, Y horizontal towards the support,
// Z up, X along the track. All dimensions in metres.
//
// Axes of the parts computed by the solver: the model of a part lies as the part sits in a cantilever with horizontal tubes
// (Y towards the support, Z up, pins along X), with the zero point in its main attachment. The solver turns the part
// about the axis X only by the difference between its real direction and the one at rest:
// insulators 7xxx       zero in the attachment at the support, they go in -Y (to the track)
// the insulator of the stay hanging on the shackle 4700 is turned by the solver by another 90 degrees about the axis Y
// strut 6001            zero on the axis of the pin hole at the insulator, goes in -Y
// stay 6007             zero on the axis of the eye at the insulator, goes in -Y
// end fitting 4400      zero on the axis of the eye at the clamp 4070, goes in +Y (the tube with holes towards the support)
// shackle 4700          zero on the side of the mounting, goes in -Y to the point "eye" (the pin in the eye of the insulator)
// registration tube     6011: zero on the axis of the hook (the point "hook" of the data lies on the eye), 6111: on the axis of the first hole; goes in -Y
// clamp 4050            zero on the axis of the tube, the eye in -Z (down); "eye" is the edge of the eye which the hook lies on
// clamp 4070            zero on the axis of the tube, the pin in +Z (up)
// clamp of the cord 4210  zero on the axis of the tube, the screw of the cord in +Z
// messenger wire clamp 4140  zero on the axis of the messenger wire, the point "hook" (the eye of the clamp 4050) above it, "end" (the cord) under it
// cord 4490             zero in the lower attachment (at the clamp 4210), goes in +Z; scaled along Z
// The parts of a set of steady arms have their positions and rotations taken straight from the data file.
#pragma once
#include <array>
#include <map>
#include <optional>
#include <set>
#include <string_view>
#include <string>
#include <vector>

namespace catenary {

// member of a set of arms put together from separate models (e.g. the pair 6207-1 + 6207-2 with two 4110): the position of the zero of the model
// relative to the zero of the set (the axis of the reference wire) and the rotation about the vertical, as in the Blender assembly
struct cantilever_member {
    std::string part;
    std::array<double, 3> position { 0.0, 0.0, 0.0 };  // X along the track, Y towards the support, Z up
    double yaw { 0.0 };                       // degrees, about Z, positive anticlockwise looking from above
};

// the dimensions of a part which the mechanics needs
struct cantilever_part {
    std::string name;               // catalogue number, the name of the model as well
    std::string kind;               // strut, stay, stay_end, steady, clamp, messenger_clamp, insulator, shackle, cord
    double length { 0.0 };          // from the main attachment to the end or to the axis of the second joint
    double clearance { 0.0 };       // insulator: an additional distance beyond "length" which a clamp on the tube can't take (the thick end of the 25 kV insulator)
    double pin { 0.0 };             // tube: distance of the axis of the pin hole from the end of the tube
    double radius { 0.019 };        // tube: radius (6011, 6111: 38 mm; 6001, 6002, 6003: 60 mm - Jan)
    double eye { 0.0 };             // clamp: distance of the eye from the axis of the tube
    std::array<double, 2> hook { 0.0, 0.0 };  // the point by which the part hangs on the eye of the clamp 4050 (Y, Z in the axes of the part): messenger wire clamp, hook of the tube 6011
    std::array<double, 2> end { 0.0, 0.0 };   // messenger wire clamp: the point where the cord is fixed (Y, Z in the axes of the part)
    std::vector<double> holes;      // end fitting of the stay: distances of the holes from the axis of the eye
    std::map<std::string, std::pair<double, double>, std::less<>> points; // named points of the model (Y, Z in the axes of the part), e.g. holder, eye, slide_min
    std::vector<cantilever_member> members; // set of arms made of separate models: the members put in place of the set itself
    std::map<std::string, double, std::less<>> points_x; // component X (along the track) of the named points, when the model has it (arms 6207/6208: clamp 4210, eye)
    std::string model;              // file of the model other than the catalogue number (rope 9832-2 = the model of the cord 4490-00), empty - as name
    double girth { 1.0 };           // stretched part (cord): scale across its axis (a thicker rope from the model of a thinner cord)
    double solid { 0.0 };           // stretched part: radius of a procedural solid in the colour of the wires in place of the model (Cu cords 9811); 0 = the model
    bool steel { false };           // procedural solid in the colour of steel (steel cords 4490, rope 9832-2), not of the wires
    std::string skin;               // part on an atlas of its own (plastic insulators: izolatory_1): replaces "siec" in the name of the texture
                                    // of the cantilever, the suffix of the wear remains (siec_used -> izolatory_1_used); empty - the texture of the cantilever
    std::string skin_default;       // with a texture of the cantilever without the suffix of the wear ("siec" itself), e.g. izolatory_1_used
};

// part with a fixed position relative to the contact wires
struct cantilever_item {
    std::string part;
    std::array<double, 3> position { 0.0, 0.0, 0.0 };
    std::array<double, 9> rotation { 1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0 };  // by rows, the columns are the axes of the part
};

// set of steady arms of a single version
struct cantilever_registration {
    std::string name;
    double tube { 0.22 };           // height of the axis of the registration tube over the contact wire
    double clamp { 0.17 };          // nominal position Y of the clamp of the cord on the registration tube
    std::vector<cantilever_item> items;
};

// scheme: a single catalogue card in a single version
struct cantilever_scheme {
    int    card { 0 };
    int    execution { 0 };
    double reach_min { 0.0 };       // range A of the card: from the axis of the wires to the face of the support, with the mounting
    double reach_max { 0.0 };
    double height { 1.70 };         // system height
    double mount_stay { 0.0 };      // nominal heights of the attachments of the insulators over the contact wire
    double mount_strut { 0.0 };
    double mount_steady { 0.0 };
    bool   steady_mounted { false };// the registration tube has an insulator of its own at the support (cards with three attachments)
    // pull-off (cards 0311-0326, chapter 0300): the attachment of the lower rope on the mast lowered under the contact wire by b of the table
    // rules.pulloff_drop (Głowacki fig. 13.7) in place of "mount steady"; a double one has a second attachment ("mount upper", as of a stay - it follows the messenger
    // wire) with the same mounting as the lower one (4630, card 0371)
    bool   pulloff { false };
    double mount_upper { 0.0 };
    bool   upper_mounted { false };
    std::string registration;       // name of the set of steady arms
    std::string assembly;           // way of assembly (block "assembly")
    std::vector<double> tube_steps; // adjustable holder of the arms (e.g. 4290): the possible lifts of the registration tube relative to the set
                                    // of arms; the lower attachment of the strut goes up with the tube. The solver takes the lowest one with which
                                    // the cantilever is put together without warnings (or with the fewest of them), trying from the one nearest
    double tube_prefer { 0.0 };     // to the preferred lift (e.g. the position of the assemblies)
    std::map<std::string, std::string, std::less<>> roles; // role -> part
    // the attachment of the strut follows the messenger wire when that hangs at another height than in the scheme: the cards with three
    // attachments and the horizontal tube which holds the messenger wire alone (100x, 101x)
    bool strut_follows() const;
};

// assembly settings common to all the schemes
struct cantilever_rules {
    double stay_gap_min { 0.10 };       // distance of the clamp of the stay from the main clamp along the strut: the least one,
    double stay_gap { 0.15 };           // recommended
    double stay_gap_max { 0.30 };       // and the greatest one (from the cards: "max 0,30 m")
    double clamp_margin { 0.03 };       // how much of the tube has to be left beyond the axis of the clamp
    double cord_clamp_inset { 0.0 };    // least distance of the axis of the clamp of the cord from the end of the registration tube
    double umbrella_spread { 0.10 };    // umbrella: the greatest difference of the heights of the mountings of both cantilevers with which they go to a common mounting
    // pull-off: how much the attachment on the mast is lowered under the contact wire (b) by the distance of the attachment from the axis of the track (a), pairs (a, b) rising;
    // linear between the points, outside the table - the value at its end
    std::vector<std::pair<double, double>> pulloff_drop;
    double pulloff_drop_at( double A ) const;
};

// mast: the dimensions needed for the position of its face at any height, and the mountings used on it.
// heights counted from the rail head; the zero of the model of the mast on its axis at the height of the rail head
struct cantilever_pole {
    std::string name;
    std::string model;                  // path of the model relative to the folder of the models of the simulator, without the extension
    std::string foundation;             // model of the foundation (a path as above) put at the same zero as the mast; empty = without a foundation
    std::string foundation_skin;        // texture of the foundation with the map -1 (e.g. siec_trakcyjna/fundamenty_lane_1); empty = none
    std::string skin;                   // default texture of the mast with the map -1 (e.g. siec_trakcyjna/161x_old_gray); empty = none
    double top { 0.0 };                 // top of the mast over the rail head
    double length { 0.0 };              // length of the taper, counted from the top
    double depth_top { 0.0 };           // dimension from the track into the depth (perpendicular to the track) at the top
    double depth_base { 0.0 };          // the same at the end of the length of the taper
    double width { 0.0 };               // along the track (lattice mast 161x: height of the channel section, card 33-1611-E dimension a); 0 = unknown
    double mount_max { 0.0 };           // highest axis of the screws of a mounting; 0 = no limit (drop arm on a portal: negative, under the beam)
    double mount_min { 0.0 };           // lowest axis of the screws of a mounting (drop arm: over its end); only with has_mount_min
    bool   has_mount_min { false };
    double turn { 0.0 };                // rotation of the model about the vertical relative to the plane of the cantilever [degrees] (drop arm: 90)
    std::string drop;                   // drop arm on a portal: the family of drop arms (e.g. 4850) which the beam fits; empty = an ordinary mast
    std::string strut;                  // mounting of the strut (a part with the point axis and a hinge)
    std::string stay;                   // mounting of the insulator of the stay
    std::string steady;                 // mounting of the insulator of the registration tube (schemes with three attachments)
    std::string console;                // bracket of spread cantilevers (entry "mount ... console"); empty = the mast doesn't carry them
    std::string steady_console;         // beam 4690 of spread registration tubes (card 33-0519, tubes 0167); the mounting of the tube on it
    // group earthing (card 0805): the holder of the wire 6120 at the top of the mast (within the margin of 0.15 m over mount_max) and its back (I-beams: 6120-08);
    // empty - the mast doesn't carry it (concrete ones 1701/1711)
    std::string earthing;
    std::string earthing_back;
    std::string earthing_arm;           // arm of the earthing wire (entry "earthing_arm", card 0806) which fits the mast; empty - none
    std::string arrester;               // horn arrester 7310 (entry "arrester", cards 0681/0683/0684) which fits the mast; empty - none
    // cord of the arrester to the group earthing wire allowed on this mast (the word "arrester_earth"; Jan, 2026-12-06: steel ones
    // don't have it - cards 0681/0683/0684 - on concrete ones it is an option, as the support may provide for it)
    bool arrester_earth { false };
    // the mast carries the arms of the reinforcing feeder (49xx, the old standard ESN-2141/2510/2635A; the word "feeder"); the mounting chosen as
    // for 6130 - by the depth of the mast (lengths of the screws) or by the channel section (width) for the arms of the old standard
    bool feeder { false };
    // how the supports of a disconnector (entries "disconnector_mounting", cards 23-0541/0542) hold on the mast: "hooks" - hook bolts and
    // clamps on the flanges of the channels, "rods" - a clamp round the whole mast; empty - none fit, the disconnector stands without them
    std::string disconnector;
    // mast of a portal with a cantilever (made of the entry "mast" with mountings): the portal puts the model, not the cantilever; mount_max under
    // the beam of the portal is computed by the scenery by its level (mast_low/mast_high minus below_beam), here - under the lower mounting
    bool   gantry { false };
    double mast_low { 0.0 };
    double mast_high { 0.0 };
    double below_beam { 0.15 };
    // holes for the rod stays to the ground in the mast (entry "guy x y z", up to 4; Jan, 2026-12-01: 161x and 166x have them, the eye of the stay
    // on a pin): points in the axes of the model of the mast (zero on its axis at the height of the rail head). Without them the stay goes on the clamp 1550
    std::vector<std::array<double, 3>> guys;
    // mast moved vertically relative to the rail head (entry "pole_lift" of a suspension / anchoring): the model and the foundation this much higher;
    // top and mount_max of the copy of the mast for the entry are already moved by it (lifted_pole)
    double lift { 0.0 };
    // depth of the mast at the height Height over the rail head
    double depth( double Height ) const;
};

// copy of the mast lifted by Lift (negative - lowered) relative to the rail head: the top, the highest and the lowest mounting go with it
cantilever_pole lifted_pole( cantilever_pole const &Pole, double Lift );

// the set a texture belongs to: its name without the folder, the wear (new, used, old, extreme) and what follows it, or without its
// number ("siec_trakcyjna/siec_slupy_used_ral7001" - "siec_slupy", "stz_zk_1" - "stz_zk"). A model takes only the textures of one set
std::string_view skin_set( std::string_view Skin );

// mounting on a mast: the front with the point of the attachment, optionally the back on the other side of the mast, a hinge or a rod with an eye.
// axes as of the other parts: zero on the plane which touches the mast, halfway between the screws, the mast in +Y
struct cantilever_mount {
    std::string name;
    std::string back;                   // file of the back (a flat bar with nuts), put on the back wall of the mast
    std::string hinge;                  // hinge put at the point axis (bracket of the strut)
    std::string rod;                    // rod with an eye put at the point eye (holder of the stay)
    std::string twin;                   // the half with nuts of a two-sided mounting (umbrella); empty = a mounting without adjustment, the umbrella of two independent ones
    // bracket of spread cantilevers (4890, cards 0517/0518): two mounting points in X (along the track) and their distance from
    // the plane of the mast (Y, negative - towards the track); mountings -06 on the bracket (4610-06, 4620-06, 4630-06)
    bool   console { false };
    std::array<double, 2> console_x { 0.0, 0.0 };
    double console_face { 0.0 };
    std::array<double, 2> point { 0.0, 0.0 };     // Y, Z of the point axis (with a hinge) or eye
    std::array<double, 2> hinge_eye { 0.0, 0.0 }; // Y, Z of the eye of the hinge relative to its zero
    // point of the attachment of the insulator relative to the zero of the mounting
    double attach_y() const { return point[ 0 ] + hinge_eye[ 0 ]; }
    double attach_z() const { return point[ 1 ] + hinge_eye[ 1 ]; }
};

// arm of the earthing wire (card 0806, models by Jan 2026-11-08, since 2026-11-16 the arm in a single model with the mounting):
// the mounting chosen by the depth of the mast at the height of the screws (length of the screws), a separate arm (body, if there is one) at the same zero
// and rotation, the back on the back wall of the mast (the model lies as it sits there - without a rotation). Axes as of the mountings: zero on
// the touching plane, the mast in +Y, Z up. All the parts on the texture of "skin"
struct earthing_arm {
    std::string name;                   // name of the entry (the key "earthing_arm" of the mast)
    std::string longer;                 // entry of a longer arm (6130 -> 6131), chosen with the setting "long" of the holder
    std::string body;                   // separate model of the arm put on the mounting; empty - the arm is in the model of the mounting
    std::string back;                   // back of the mounting (a flat bar with nuts)
    std::array<double, 3> wire { 0.0, 0.0, 0.0 }; // point of the wire relative to the zero of the mounting
    double plate { 0.0 };               // half of the height of the plate of the mounting (the zero of the mounting at most this much under the top of the mast)
    double turn { 0.0 };                // rotation of the model about the vertical, degrees (arrester: when the model lies in another way than the mountings); the points are turned with it
    double back_turn { 0.0 };           // rotation of the back alone about the vertical, degrees (7310-00 on 1701: 180, user 2026-11-21)
    // arrester: the direction in which the cord leaves the terminal (the point "wire_end" of the model, e.g. wire_2_end) - the cord goes straight to it first
    std::array<double, 3> wire_end { 0.0, 0.0, 0.0 };
    bool has_wire_end { false };
    // arrester: the terminal of the earthing (wire_1) and the direction in which its cord leaves (wire_1_end)
    std::array<double, 3> earth { 0.0, 0.0, 0.0 };
    std::array<double, 3> earth_end { 0.0, 0.0, 0.0 };
    bool has_earth { false };
    std::string skin;                   // file name of the texture of the parts of the arm (map -1): put in place of the file name of the texture
                                        // of the fittings, the suffix of the wear remains (siec_trakcyjna/siec_used -> siec_trakcyjna/uszynienia_used)
    std::string skin_default;           // texture of the arm with a texture of the fittings without the suffix of the wear ("siec" itself), e.g. uszynienia_used
    std::vector<std::pair<std::string, double>> mounts; // mounting and the greatest depth of the mast its screws are long enough for (rising)
    // arms of the old standard (ESN-2141, ESN-2510): version by the channel section of the mast ("profile <mounting> <width of the mast>"),
    // without adjustment; if given - in place of "mount"
    std::vector<std::pair<std::string, double>> profiles;
    // mounting for a mast of this depth (Width - width of the mast along the track, for "profile"); empty - the screws too short / no such section
    std::string mount_for( double const Depth, double const Width = 0.0 ) const {
        if( false == profiles.empty() ) {
            for( auto const &[ profileMount, profileWidth ] : profiles ) { if( std::abs( Width - profileWidth ) < 0.005 ) { return profileMount; } }
            return {};
        }
        for( auto const &[ mountName, mountDepth ] : mounts ) { if( Depth <= mountDepth + 1e-6 ) { return mountName; } }
        return {};
    }
};

// wire of the group earthing (Jan, 2026-11-09): dimensions and tension (the sag computed from the tension, a parabola) and the chains of parts
// of the ends of a section: anchor - insulated anchoring (13-0491), plain - without insulation (13-0492), split - insulating point in a span (13-0493).
// The parts go in -X of the model (as in the anchorings of the catenary): a part and the distance from its zero to the next one; "~" after the name - the part reversed
struct earthing_link {
    std::string part;
    double length { 0.0 };
    bool reversed { false };
};
struct earthing_line {
    std::string name;
    // reinforcing feeder (the word "feeder", user 2026-11-16: "as the earthing"): sections as of the earthing, but with arms 49xx on the
    // masts (arms - to choose from, the first one by default) with the holder on a pivoting insulator 0301 at the point eye of the arm (insulator
    // - the part and Z of the point "wire" relative to its zero; insulator_new - the same on new insulators), away from the track by default, without the connections 13-0885;
    // always the arm gantry_arm (4950) on a drop arm of a portal
    bool feeder { false };
    std::string description;            // description in the editor (e.g. "AFL 95 - przewód wzmacniający")
    std::vector<std::string> arms;
    std::string insulator;
    std::string insulator_new;
    double insulator_wire { 0.0 };
    double insulator_new_wire { 0.0 };
    double diameter { 0.0155 };         // m
    double mass { 0.494 };              // kg/m
    double tension { 200.0 };           // daN
    std::map<std::string, std::vector<earthing_link>, std::less<>> chains;
    // course of the wire through a part (5180-07: points wire_1..3 of the model, from where the wire enters the clamp to the end of its wrap) - x y z in the axes of the model
    std::map<std::string, std::vector<std::array<double, 3>>, std::less<>> guides;
    // holder on the beam of a portal (13-0807): the part, zero at the top of the beam = zero of the drop arm + top, the point of the wire relative to the zero of the part
    std::string gantry_part;
    double gantry_top { 0.90 };
    std::array<double, 3> gantry_wire { 0.0, 0.0, 0.0 };
    // arm on the beam of a portal (6132, Jan, 2026-11-16; "gantry_arm <model> drop <m> wire <x> <y> <z>"): the zero of the model "drop" m under
    // the zero of the holder 6840 (the top of the beam), lying as 6840; the point of the wire relative to the zero of the model. Position BY EYE - to be corrected
    std::string gantry_arm;
    double gantry_arm_drop { 0.0 };
    std::array<double, 3> gantry_arm_wire { 0.0, 0.0, 0.0 };
    // connection 13-0885 (cord from the wire to the support): diameter, clamp on the wire "along" from the holder towards the span, an arc of "rise" over
    // the clamp, end at the top of the mast ("drop" under the wire - when the top of the mast is not given)
    // mounting of the joint 4430 of the anchoring of the end of a section on the mast: the holders of the device of the fixed anchoring of the catenary (traction_tensioners.txt,
    // entry "brackets" of the device of this name, by the type of the mast; user 2026-11-09: "the same as for the fixed anchoring of the catenary")
    std::string brackets;
    // LPN (line of the non-traction supply, user 2026-11-28): sections as of the earthing, but with an LPN model on each mast (entries "lpn")
    // with several cables; default intermediate and tension model (the tension one at the ends of a section)
    bool lpn { false };
    std::string lpn_through;
    std::string lpn_strain;
    double jumper_diameter { 0.0 };
    double jumper_along { 0.15 };
    double jumper_rise { 0.25 };
    double jumper_drop { 0.8 };
    // sag of a span of the length Span (m)
    double sag( double const Span ) const { return ( tension > 0.0 ? mass * 9.81 * Span * Span / ( 8.0 * tension * 10.0 ) : 0.0 ); }
    std::vector<earthing_link> const *chain( std::string const &Kind ) const {
        auto const found { chains.find( Kind ) };
        return ( found != chains.end() ? &found->second : nullptr );
    }
};

// LPN model (user 2026-11-28): zero at the tip of the mast on its axis, X along the cables, Z up (as the anchorings); points of the cables Wire_N.
// Intermediate: the cable N goes through the point N. Tension (double insulators): the cable N of the span behind at the point N, of the span ahead
// at the point N + number of the cables, a jumper between them; at the end of a section the cable ends at the point N
struct lpn_model {
    std::string name;                   // name of the entry = file name of the model
    std::string model;                  // path of the model relative to the folder of the models of the simulator (without .t3d)
    bool strain { false };              // tension one
    bool high { false };                // high
    bool arrester { false };            // with an arrester
    std::vector<std::array<double, 3>> wires;   // points of the cables in the axes of the model, in order Wire_1, Wire_2, ...
    // swinging crossarm (the arm "w" in the name, user 2026-11-29): on a mast single mountings CXXX at the zero of the model and at each
    // pivot mount_N; a straight one - one mounting with spread holders CXXX-59 at the zero, on a portal 4870-lpn
    bool swing { false };
    // terminal one to change to a classic medium voltage line (kk in the name, user 2026-11-29): the mounting and the crossarm in one model
    // (18 cm of depth, put on wider masts too), without separate mountings and adjustment, zero on the axis of the mast. Points 1..n on the side
    // -X (back along the route), n+1..2n on the side +X: at the end of a section the LPN cables come from the side of the section, the other side waits for the medium voltage line
    bool terminal { false };
    // pivots mount_1, mount_2, ... (entry "mount <x> <y> <z> [axes <9 numbers>]"): position in the axes of the model and the axes of the pivot (by rows
    // as in t3d: the axes X, Y, Z of the pivot in the axes of the model). The axis X of the pivot = the direction in which the mounting goes to the mast (the rotation is read only from here)
    struct pivot {
        std::array<double, 3> position { 0.0, 0.0, 0.0 };
        std::array<double, 9> axes { 1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0 };
    };
    std::vector<pivot> mounts;
    std::size_t cables() const { return strain || terminal ? wires.size() / 2 : wires.size(); }
};

// mounting of an LPN crossarm (user 2026-11-29; entry "lpn_mount <name> model <path> width <m> [spread] endlpn_mount" or
// "... gantry <x> <y> <z> endlpn_mount"): the zero of the model at the zero of the crossarm (or at its pivot mount_N), in the same axes.
// width - thickness of the mast along the cables which it fits (CXXX: XXX = height of the channel section 161x; the same for concrete ones, I-beams and for now
// prestressed concrete ones, where the dimension agrees); spread - spread holders (CXXX-59, straight crossarms), without - single ones (swinging);
// gantry - on the beam of a portal (4870-lpn, only straight ones), the point "mount" of the model = the place on the top of the beam, on its axis
struct lpn_mount {
    std::string name;
    std::string model;                  // path of the model relative to the folder of the models of the simulator (without .t3d)
    double width { 0.0 };
    bool spread { false };
    bool gantry { false };
    std::array<double, 3> beam { 0.0, 0.0, 0.0 };
};

// disconnector made of models (user 2026-11-29, 7430 with an earthing contact): base, cradle turned about the point "swing" of the base
// and drive insulator on the joint of the cradle, pushed from below with a rod along the vertical (a slider-crank mechanism). Entry
// "disconnector_unit <blade, e.g. 7430> base <model> swing <x y z> cradle <model> push <x y z> push_end <x y z> insulator <model>
// rod <x y z> enddisconnector_unit": push / push_end - joint of the insulator on the cradle (in the axes of the cradle) in the closed position and at
// full rotation (earthed); open - at half of the angle. rod - bottom of the insulator (attachment of the rod) relative to its zero (zero = the joint with the cradle).
// Axes of the base: X along the blade (the axis of the disconnector), Z up, the cradle turns from +X towards +Z
struct disconnector_unit {
    std::string name;
    std::string base;
    std::string cradle;
    std::string insulator;
    std::array<double, 3> swing { 0.0, 0.0, 0.0 };
    std::array<double, 3> push { 0.0, 0.0, 0.0 };
    std::array<double, 3> push_end { 0.0, 0.0, 0.0 };
    std::array<double, 3> rod { 0.0, 0.0, 0.0 };
    // terminals on the base (2026-11-29, "wire_in / wire_out / wire_ground"): the cord "from" (supply), "to" (side of the cradle, the earthed one),
    // earthing terminal (wire to the earthing); without them - the terminals of the placeholder
    bool wires { false };
    bool ground { false };     // earthing terminal (wire_ground): only a disconnector with an earthing contact (7430), 7420 doesn't have it
    std::array<double, 3> wire_in { 0.0, 0.0, 0.0 };
    std::array<double, 3> wire_out { 0.0, 0.0, 0.0 };
    std::array<double, 3> wire_ground { 0.0, 0.0, 0.0 };
};

// support of a disconnector on a mast (entry "disconnector_mounting", cards 23-0541/0542): "bracket" 4750 under the disconnector, "guide" 4770
// of its rod, "hand" 4790 and "motor" 4780 under the box of the drive, "screws" - what holds them all on the mast. Axes of the models: X away
// from the mast with zero on its face, Y along the face, Z up
struct disconnector_mounting {
    std::string name;
    std::string front;                  // the support itself
    std::string back;                   // its angle on the other side of the mast (only with rods)
    std::string skin;                   // texture without the word of the wear (_new, _used, ...); empty - that of the fittings
    std::vector<double> rows;           // heights of the axes of the screws
    std::array<double, 2> seat { 0.0, 0.0 };    // X, Z of what stands on it (the middle of the base of the disconnector, the back of the box)
    double shift { 0.0 };               // along the face, so that its feet meet the box
    std::vector<std::pair<double, std::string>> hooks;  // pair of hook bolts for the height of the channel section [m]
    std::vector<std::pair<double, std::string>> rods;   // rod by its length behind the face [m], rising
    std::string clamp;                  // clamp on a flange, on the side of a mast of two channels
    std::string nut;                    // nut on the end of a rod
};
// box of the drive of a disconnector (entry "disconnector_drive", 7460 / 7470): zero on its back, at the bottom
struct disconnector_drive {
    std::string name;
    std::string body;
    std::string lever;                  // zero in its axis, along +X; empty - a drive without a lever
    std::string skin;
    std::array<double, 3> pivot { 0.0, 0.0, 0.0 };
    std::array<double, 2> angles { 0.0, 0.0 };  // of the lever with the disconnector closed and at its full turn [degrees up]
    std::array<double, 3> rod { 0.0, 0.0, 0.0 };        // where the rod goes in
    std::vector<double> feet;           // heights of the supports over the bottom of the box
    bool motor { false };
};

// a single block of the way of assembly: the keyword and its arguments, as in the data file
struct cantilever_step {
    std::string op;
    std::vector<std::string> words;
    std::size_t end { 0 };              // "repeat": index of the step after the matching "endrepeat"
};

// way of assembly of a cantilever: the blocks in the order of their execution
struct cantilever_assembly {
    std::string name;
    std::vector<cantilever_step> steps;
};

// catalogue of the cantilevers loaded from the data file
// mast of a portal: the model with its zero on the axis of the mast at the height of the rail head, Y of the model along the beam, X along the track
struct gantry_mast {
    std::string name;
    std::string model;
    double width { 0.0 };               // along the track
    double length { 0.0 };              // along the beam
    double height { 0.0 };
    double mount_low { 0.0 };           // clearance (the bottom of the beam over the rail head) at the lower and the upper mounting
    double mount_high { 0.0 };
    double offset { 0.0 };              // shift of the beam along the track relative to the axis of the mast
    bool   through { false };           // intermediate (beams on both sides); false = an end one
    // cantilever right on the mast of a portal: mountings (card 53-0501 version 04 - masts of portals with the spacing 400x600) and the distance
    // of the highest axis of the screws from the bottom of the beam; without mountings no cantilever can be put on the mast of a portal
    std::string strut;
    std::string stay;
    std::string steady;
    // brackets for several cantilevers on one side (as "console" / "steady_console" of a mast): beam 4690-04 of spread registration
    // tubes (card 33-0519 version 4 - lattice masts 600, i.e. masts of portals)
    std::string console;
    std::string steady_console;
    double below_beam { 0.15 };
    // "turn": rotation of the model of the mast about the vertical (degrees) - half-portals with the beam in the model and masts with the mounting of the beam at -X (ESN-541)
    // half-portal (1901): mast with the beam in a single model ("semi <length of the beam from the wall of the mast>", wall = "offset" from the axis); T portal: beams on two sides
    // ("sides 2"). The clearance (mount) is the height Hk of the structure on which the drop arms of the family "drop" hang. The beam in the model goes along +X
    // (as the beams); "turn" turns the model about the vertical if it goes otherwise. For a half-portal the catalogue makes a beam of its name
    // (a single element without a model), so in the file of the catenary it is an ordinary entry "gantry beam <name> mast <name> x y z tip x y z"
    double semi { 0.0 };
    // "semigantry": mast of a half-portal with a separate beam (new 1901, 1905-1907): on the page of the half-portals, and the beam is a single element
    // (1910 or the classic 30xx) at its wall; it isn't on the page of the portals
    bool semigantry { false };
    // "beams 1910,30" (user 2026-12-19): the beginnings of the names of the single elements of the beam which fit this mast (ESN541 - only
    // ESN542, 190x - 1910 and 30xx); without the entry each single element
    std::string beams;
    bool fits_beam( std::string_view Beam ) const;
    int    sides { 1 };
    double turn { 0.0 };
    std::string drop;
    // "socket 2": ending of the names of the parts of a girder made for this mast, put in place of their "*"
    std::string socket;
    // "skins <path with *> <words after commas>": the textures of the gantry on this mast, the first one the default; without it any texture
    std::vector<std::string> skins;
    std::string const &skin_for( std::string const &Wanted ) const;
};
// beam put together from parts (user 2026-12-31: the old portals), an entry of its own which makes a beam for each number of bays.
// The zero of the parts is on the axis of the mast (start, finish, pin) or in the node nearer to the start (bay, middle, brace), X along
// the beam; the parts of the other half are turned by 180 degrees
struct gantry_girder {
    std::string start;                  // ends of the beam with the sockets for the masts
    std::string finish;
    std::string bay;
    std::string middle;                 // the bay where both halves meet
    std::string brace;                  // cross in the plane of a node; empty = none
    std::string pin;                    // part of its own at both masts; empty = none
    double cell { 0.0 };                // length of a bay
    double head { 0.0 };                // from the axis of the mast to the first node, at the start and at the finish
    double tail { 0.0 };
    int    step { 4 };                  // the braces go every so many nodes
    int    bays { 0 };
};
// a part of a girder: the distance of its zero from the axis of the first mast
struct gantry_piece {
    std::string model;
    double position { 0.0 };
    bool reversed { false };
};
// parts of the girder between masts with the sockets First and Second
std::vector<gantry_piece> gantry_pieces( gantry_girder const &Girder, std::string_view First, std::string_view Second );
// beam of a portal: the model with its zero on the axis of the first mast at the bottom of the beam, X of the model along the beam
struct gantry_beam {
    std::string name;
    std::string model;
    double span { 0.0 };                // distance between the axes of the masts; single element: length from the wall of the mast
    std::string drop;                   // family of the drop arms which fit
    bool single { false };              // single element on a single intermediate mast (3017-3025, 1910): on one side
                                        // the mounting on the mast, on the other one for a bracket
    bool semi { false };                // beam of a half-portal: a part of the model of the mast (without a model of its own)
    // rotation of the model about the vertical through its zero, degrees (Jan, 2026-12-01: the beams ESN-542 go along -X in the model, "turn 180")
    double turn { 0.0 };
    // "named": the beam fits only the masts which name it in "beams"
    bool named { false };
    // "gap": distance of the zero of the model from the wall of the mast (single element past the end of another beam)
    double gap { 0.0 };
    std::optional<gantry_girder> girder;    // put together from parts: no model of its own, the span is the distance between the axes of the masts
};

// whether the beam goes on the mast
bool gantry_takes( gantry_mast const &Mast, gantry_beam const &Beam );

// what the distance between the axes of the masts with the offsets First and Second has over the span of the beam: between the walls of the masts it is 0.20 m less than the number of the beam (E101: 9.9 m), the offsets of the masts are added to get to the axes
inline double gantry_excess( gantry_beam const &Beam, double const First, double const Second ) {
    return Beam.girder.has_value() ? 0.0 : First + Second - 0.20;
}

// distance between the axes of the masts of a portal
inline double gantry_spacing( gantry_beam const &Beam, gantry_mast const &First, gantry_mast const &Second ) {
    return Beam.span + gantry_excess( Beam, First.offset, Second.offset );
}

class cantilever_catalog {
public:
    // reads a file given as consecutive words (already without comments); the errors go to Errors
    void parse( std::vector<std::string> const &Tokens, std::string const &Source, std::vector<std::string> &Errors );
    // loads a file; returns false if it can't be opened
    bool load( std::string const &Filename, std::vector<std::string> &Errors );
    cantilever_part const *part( std::string const &Name ) const;
    cantilever_registration const *registration( std::string const &Name ) const;
    cantilever_scheme const *scheme( int Card, int Execution ) const;
    cantilever_pole const *pole( std::string const &Name ) const;
    cantilever_mount const *mount( std::string const &Name ) const;
    catenary::earthing_arm const *earthing_arm( std::string const &Name ) const;
    // arrester (entry "arrester" - the same fields as "earthing_arm": mounting by the depth of the mast, back, point of the cord "wire", plate)
    catenary::earthing_arm const *arrester( std::string const &Name ) const;
    // earthing wire: given by its name or the first one defined (empty name); nullptr - none
    catenary::earthing_line const *earthing_line( std::string_view Name = {} ) const;
    std::vector<catenary::earthing_line> const &earthing_lines() const { return m_earthing_lines; }
    catenary::lpn_model const *lpn_model( std::string const &Name ) const;
    std::map<std::string, catenary::lpn_model, std::less<>> const &lpn_models() const { return m_lpn_models; }
    // LPN mounting for a mast of the thickness Width (along the cables; ±5 mm) with spread holders (Spread) or a single one; nullptr - none
    catenary::lpn_mount const *lpn_mount_for( double Width, bool Spread ) const;
    // the same, but the nearest to the thickness (a mounting on the side of the mast on its depth, which tapers); nullptr - none
    catenary::lpn_mount const *lpn_mount_nearest( double Width, bool Spread ) const;
    // LPN mounting for the beam of a portal; nullptr - none
    catenary::lpn_mount const *lpn_gantry_mount() const;
    // disconnector made of models for the blade Name (e.g. "7430"); nullptr - a placeholder
    catenary::disconnector_unit const *disconnector_unit( std::string_view Name ) const;
    // support of a disconnector ("bracket", "guide", "hand", "motor", "screws"); nullptr - none
    catenary::disconnector_mounting const *disconnector_mounting( std::string_view Name ) const;
    std::vector<catenary::disconnector_drive> const &disconnector_drives() const { return m_disconnector_drives; }
    // drive Name; without it (or with an unknown one) the first of the kind; nullptr - none
    catenary::disconnector_drive const *disconnector_drive( std::string_view Name, bool Motor ) const;
    cantilever_assembly const *assembly( std::string const &Name ) const;
    // card of the same ten as Card whose range A covers the given distance; nullptr if there is none
    cantilever_scheme const *scheme_for_reach( int Card, int Execution, double Reach ) const;
    gantry_mast const *mast( std::string const &Name ) const;
    // a drop arm of the family Drop fits the beam: "drop" of a beam can give several families with commas (the half-portals 1901 and ESN-540 take
    // both 4840 and ESN-544 - Jan, 2026-10-30)
    static bool drop_fits( gantry_beam const &Beam, std::string_view Drop );
    // two families of drop arms are interchangeable: the same one or both fit some beam
    bool drops_interchangeable( std::string const &First, std::string const &Second ) const;
    gantry_beam const *beam( std::string const &Name ) const;
    std::map<std::string, gantry_mast, std::less<>> const &masts() const { return m_masts; }
    std::map<std::string, gantry_beam, std::less<>> const &beams() const { return m_beams; }
    // folder of the models of the parts relative to the folder of the models of the simulator, with a slash at the end (entry "models" of the data file)
    std::string const &models() const { return m_models; }
    std::size_t part_count() const { return m_parts.size(); }
    std::size_t scheme_count() const { return m_schemes.size(); }
    std::size_t registration_count() const { return m_registrations.size(); }
    std::map<std::pair<int, int>, cantilever_scheme> const &schemes() const { return m_schemes; }
    std::map<std::string, cantilever_part, std::less<>> const &parts() const { return m_parts; }
    std::map<std::string, cantilever_pole, std::less<>> const &poles() const { return m_poles; }
    // the numbers of the entry "rules"
    cantilever_rules const &rules() const { return m_rules; }

private:
    cantilever_rules m_rules;
    std::string m_models { "siec_trakcyjna/components/" };
    std::map<std::string, cantilever_part, std::less<>> m_parts;
    std::map<std::string, cantilever_registration, std::less<>> m_registrations;
    std::map<std::pair<int, int>, cantilever_scheme> m_schemes;
    std::map<std::string, cantilever_pole, std::less<>> m_poles;
    std::map<std::string, cantilever_mount, std::less<>> m_mounts;
    std::map<std::string, catenary::earthing_arm, std::less<>> m_earthing_arms;
    std::map<std::string, catenary::earthing_arm, std::less<>> m_arresters;
    std::vector<catenary::earthing_line> m_earthing_lines;
    std::map<std::string, catenary::lpn_model, std::less<>> m_lpn_models;
    std::vector<catenary::lpn_mount> m_lpn_mounts;
    std::vector<catenary::disconnector_unit> m_disconnector_units;
    std::vector<catenary::disconnector_mounting> m_disconnector_mountings;
    std::vector<catenary::disconnector_drive> m_disconnector_drives;
    std::map<std::string, cantilever_assembly, std::less<>> m_assemblies;
    std::map<std::string, gantry_mast, std::less<>> m_masts;
    std::map<std::string, gantry_beam, std::less<>> m_beams;
};

// point in the plane of the cantilever
struct cantilever_point { double y { 0.0 }; double z { 0.0 }; };

// data of a single suspension
struct cantilever_input {
    cantilever_point stay_mount;        // attachment of the insulator of the stay at the support (after subtracting the mounting and the shackle)
    cantilever_point strut_mount;       // attachment of the insulator of the strut
    cantilever_point steady_mount;      // attachment of the insulator of the registration tube; only for schemes with three attachments
    cantilever_point messenger;         // axis of the messenger wire
    std::map<std::string, std::string, std::less<>> overrides; // replaced parts: role -> part
    std::map<std::string, cantilever_point, std::less<>> points; // additional input points for the way of assembly (name -> point)
};

// nominal data of a suspension: the attachments at the heights of the scheme, at the distance Reach from the axis of the wires,
// the messenger wire over the contact wires at the system height of the scheme
cantilever_input cantilever_nominal_input( cantilever_scheme const &Scheme, double Reach );

// a single part of an assembled cantilever
struct cantilever_placement {
    std::string role;
    std::string part;
    std::string model;                  // path of the model relative to the folder of the models of the simulator, when the part lies outside the folder of the parts (mast)
    std::array<double, 3> position { 0.0, 0.0, 0.0 };
    std::array<double, 9> rotation { 1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0 };  // by rows, the columns are the axes of the part
    std::array<double, 3> scale { 1.0, 1.0, 1.0 };
};

struct cantilever_result {
    std::vector<cantilever_placement> parts;
    std::vector<std::string> warnings;  // what couldn't be put together by the rules; the parts are placed all the same
    double strut_angle { 0.0 };         // rad, inclination of the strut to the horizontal
    double strut_overhang { 0.0 };      // how much of the strut sticks out beyond the axis of the main clamp
    int    stay_hole { -1 };            // chosen hole of the end fitting of the stay, counted from the eye
    double stay_gap { 0.0 };            // distance of the clamp of the stay from the main clamp along the strut
    double steady_overhang { 0.0 };     // how much of the registration tube sticks out beyond the axis of the clamp of the cord
    double cord_length { 0.0 };         // length of the cord between its attachments
    std::map<std::string, double, std::less<>> values; // values named by the blocks (e.g. "strut.overhang", "stay_clamp.hole")
    cantilever_placement const *find( std::string_view Role ) const;
};

// puts a cantilever together. returns false if data are missing (a part or a set of arms) or the geometry is impossible;
// the reason goes to Result.warnings then
bool solve_cantilever( cantilever_catalog const &Catalog, cantilever_scheme const &Scheme, cantilever_input const &Input, cantilever_result &Result );

// umbrella: the second cantilever on the same mast, on its opposite side. The heights of the mountings (stay, strut, steady) counted from the
// rail head; a mounting of the list Shared goes to the given height as a half of a two-sided mounting (without a back; the roles of Nuts get
// the half with nuts, i.e. "twin" of the mounting). The heights computed by the solver go to Result.values as "mount.<role>".
struct cantilever_umbrella {
    std::map<std::string, double, std::less<>> shared;   // role of the mounting -> common height of the axis of the screws over the rail head
    std::set<std::string, std::less<>> nuts;             // roles of the mountings which are the half with nuts on this side
    bool pole { true };                     // whether to put the mast (only one side puts it)
    // spread cantilevers: both on the same side of the mast, on brackets (console of the mast), mountings -06 at the common
    // heights of shared; the plane of the cantilever goes through the mounting point on the bracket, the axis of the mast lies at X = ConsoleX
    bool spread { false };
    double console_x { 0.0 };
    bool console_parts { true };            // whether to put the brackets (one side puts them)
    // rotation of the mast with its mountings about its axis relative to the plane of the cantilever [degrees, from X to Y]: a drop arm on the beam of a portal
    // which is oblique to the track by more than about 2° stands in line with the beam, and the cantilever turns on the hinges of the mountings into its plane
    double turn { 0.0 };
    // lean of the mast with its mountings towards the track [degrees], a rotation about the axis along the track through the base of the mast (rail head)
    double lean { 0.0 };
};

// a cantilever to be put on a mast, kept by the caller for the time of the call
struct pole_task {
    cantilever_catalog const &catalog;
    cantilever_scheme const &scheme;
    cantilever_pole const &pole;
    double distance;                    // of the axis of the mast from the axis of the contact wires
    double railhead;
    cantilever_umbrella const &umbrella;
};

// cantilever on a mast. Axes as in solve_cantilever (zero on the axis of the contact wires, Y horizontal towards the mast, Z up);
// the axis of the mast lies at Y = distance, the rail head at Z = railhead (usually negative), the messenger wire at Messenger.
// The attachments of the insulators come from the mountings of the mast: the heights from the scheme (the attachment of the stay follows the messenger wire when it hangs
// higher than in the scheme), the distance from the axis from the depth of the mast at the height of the mounting and from the mounting points. The axis of the screws
// of the mounting of the stay doesn't go over mount_max of the mast. The mast, mountings, backs, the hinge and the rod go to Result.parts too.
bool solve_cantilever_on_pole( pole_task const &Task, cantilever_point const &Messenger, std::map<std::string, std::string, std::less<>> const &Overrides,
    cantilever_result &Result );
// common mountings of an umbrella from the heights computed separately for both sides (the values "mount.<role>" of the results): the pairs of mountings
// with a half with nuts whose heights differ at most by rules.umbrella_spread go to the mean height. The same role
// on both sides (4640/4650/4660): the nuts on the side Second. The strut of one side with the stay of the other one (4670, Jan,
// 2026-10-17): the screws on the side of the strut (4610-NN), the nuts on the side of the stay (4650-NN). The pairs are taken from the least difference,
// each mounting at most once. The mean doesn't go over mount_max of the mast (unless both sides are higher - then the lower one).
// Fills shared and nuts of both sides.
void umbrella_mounts( cantilever_catalog const &Catalog, cantilever_pole const &Pole, cantilever_result const &First, cantilever_result const &Second,
    cantilever_umbrella &FirstSide, cantilever_umbrella &SecondSide );

// common heights of the mountings of spread cantilevers: each role of both cantilevers on a single bracket, at the mean height
// (not over mount_max of the mast). Fills shared of both sides
void spread_mounts( cantilever_pole const &Pole, cantilever_result const &First, cantilever_result const &Second,
    cantilever_umbrella &FirstSide, cantilever_umbrella &SecondSide );

// part placed in the axes of the scenery of the simulator (X, Y up, Z), relative to the point of the axis of the contact wires
struct cantilever_scene_part {
    std::array<double, 3> offset { 0.0, 0.0, 0.0 };   // shift from the point of the axis of the contact wires
    std::array<double, 3> angles { 0.0, 0.0, 0.0 };   // angles as in the suffix "angles" of a node model entry [degrees]: rotations Y, then X, then Z
    std::array<double, 3> scale { 1.0, 1.0, 1.0 };    // scale as in the suffix "scale" of a node model entry
};

// converts a part from the axes of the cantilever into the axes of the scenery. Heading is the horizontal direction from the axis of the wires to the
// support, as an angle about the axis Y of the scenery [rad]: atan2( x, z ) of this direction.
// takes into account the change of axes which the simulator makes when it loads a t3d model (X reversed, Y and Z swapped)
cantilever_scene_part cantilever_to_scene( cantilever_placement const &Placement, double Heading );

} // namespace catenary
