/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// Span of the catenary drawn by its type: connects TTraction with the catalogue of the types and the solver.
// The whole state needed for it is kept in the structure catenary_span, to which TTraction has only a pointer,
// so that changes in this part don't need changes in the header Traction.h

#pragma once

#include <array>
#include <string>
#include <vector>

#include "rendering/geometrybank.h"

class TTraction;
namespace catenary { struct solid_vertex; struct vec3; }

// settings of the drawing of the catenary, changed from eu07.ini and in the settings panel
struct catenary_settings {
    float solid_range { 150.f }; // range of drawing the wires, ropes and clamps as solids [m]; 0 turns the solids off
    // contact wire seen from near as the section Djp with grooves and a worn bottom (Jan, 2026-12-03, "gfx.catenary.profiled_wire yes" in eu07.ini;
    // off by default - a hexagon as so far), up to profile_range [m], a hexagon further away
    bool profiled_wire { false };
    float profile_range { 30.f };
    // number plates of the supports of the entries "number" (user 2026-12-17, "gfx.catenary.pole_numbers no" in eu07.ini turns them off)
    bool pole_numbers { true };
};
extern catenary_settings CatenarySettings;

// additional words of a span for catenary_span_assign (rope2, spread, pull - described below); nullptr = not given
struct catenary_span_extras {
    glm::dvec3 const *rope2 { nullptr };
    bool const *rope2set { nullptr };
    double const *spread { nullptr };
    double const *pull { nullptr };
    bool const *anchored { nullptr };
};

// gives a span the type of the catenary of the word "type" and chooses the spacing of the droppers; called after the points of the span are loaded.
// an empty symbol, or the drawing by the type turned off, leaves the span drawn in the old way
// Messenger, Contact: tension of the messenger wire and of the contact wires in daN in place of the tension of the type (the word "tension"); 0 = as in the type
// Extra.rope2: ends of the second messenger wire given in the entry ("rope2 start|end x y z", anchoring with two messenger wires): [0] start, [1] end,
// Extra.rope2set - which of them are given
// Extra.spread: spacing of the contact wires in the clamps at the start and the end (the word "spread start|end <m>", arms 6207/6208); 0 = as in the type
void catenary_span_assign( TTraction &Traction, std::string const &Symbol, double Messenger = 0.0, double Contact = 0.0,
    catenary_span_extras const &Extra = {} );
// Extra.pull (the words "pull <from> <whole>"): the span is a part of a distance between suspensions which is divided by pull-offs - it begins
// <from> m from the first suspension of a distance of the length <whole>. The droppers of the table for the whole distance, no Y rope at the pull-off
// Extra.anchored (the word "anchored start|end"): which end of the span is at an anchoring - a long one has a few droppers by the other end
// section insulator in a span (the words "gap contact <from> <to>" / "gap messenger <from> <to>"): the sections of the contact wires and of the messenger wire
// in whose place the insulator stands - not drawn, nor the droppers in them. Distances in the plan from the first end of the span (pPoint1),
// along the direction of the span; Contact / Messenger nullptr = without a gap
void catenary_span_gaps( TTraction const &Traction, double const *Contact, double const *Messenger );
// masts without Y at the start and the end of the span (the words "noy start|end")
void catenary_span_no_y( TTraction const &Traction, bool Start, bool End );
// droppers of the span not drawn, the messenger wire hanging as with them (section break: they hold the wires of the other chain)
void catenary_span_undropped( TTraction &Traction );
// contact wires held by the droppers of another chain (section break): without their own sag, bent smoothly at the ends of the span by the
// changes of their slope there (At start, at end; 0 - none) shared with the next span
void catenary_span_bends( TTraction &Traction, double Atstart, double Atend );
// the droppers from From to To (in the plan from pPoint1) go to the nearer end of it, off the insulators of another chain there
void catenary_span_keep_clear( TTraction &Traction, double From, double To );
// gap in the contact wires (section insulator), in the plan from pPoint1; false - without a gap
bool catenary_span_contact_gap( TTraction const &Traction, double &From, double &To );
// point of the messenger wire (Messenger) or of the axis of the contact wires at the distance Along in the plan from the first end of the span, of a span
// computed by the type of the catenary (without the gaps for an insulator); false when the span isn't computed by the type. Index: which contact / messenger wire
// in the order of the span (messenger wire: 0 - the upper one, 1 - the lower one in catenaries with two; false when there is none); -1 = the upper messenger wire or the axis of the contact wires
bool catenary_span_point( TTraction const &Traction, double Along, bool Messenger, glm::dvec3 &Point, int Index = -1 );
// middles of the droppers of a span (scenery); empty when the span isn't computed by the type of the catenary
std::vector<glm::dvec3> catenary_span_hangers( TTraction const &Traction );
// the messenger wire of a span alone (catenary "dismantled messenger"): the solid of the wire (with Y ropes) and, with Hangers, of the droppers with their clamps - the way
// the span would draw them, lifted by Lift (the span which carries it lies lower); false - the span isn't computed by the type of the catenary
bool catenary_span_messenger_solid( TTraction const &Traction, double Lift, bool Hangers, std::vector<catenary::solid_vertex> &Solid );
// symbol of the type of the catenary given to the span; empty when there is none
std::string catenary_span_symbol( TTraction const &Traction );
// code of the type of the catenary (traction_code, card 0002) of a span computed by the type; -1 when the span has no type
int catenary_span_code( TTraction const &Traction );
// sections of a span computed by the type of the catenary, added to Vertices; false when the span is to be drawn in the old way
bool catenary_span_lines( TTraction const &Traction, gfx::vertex_array &Vertices );
// solids of a span to be seen from near: wires and ropes in their real thickness and the fittings (placeholder solids at the joints).
// separate, as they are drawn with various materials; an empty handle means there is nothing to draw
// buckets of the aluminium ropes of a span by their state (catenary_solid::alu)
inline constexpr std::size_t kAluStates { 5 };
// buckets of the paint of the number plates of masts (catenary_solid::paint, user 2026-12-17): [ yellow background 0..2, black digits 3..5 ],
// in each of them the gloss by the state of the mast: 0 new (glossy), 1 old and the oldest (repainted, in between), 2 used and concrete (matt)
inline constexpr std::size_t kPaintLooks { 6 };
// steel ropes and cords (ropes of the tensioning devices, cords 4490, stays) by the texture of the fittings (user 2026-12-19: they didn't get old
// with an old / extreme catenary): 0 new (zinc), 1 used, 2 old, 3 extreme
inline constexpr std::size_t kRopeLooks { 4 };

struct catenary_solid {
    gfx::geometry_handle wires;
    gfx::geometry_handle fittings;
    gfx::geometry_handle rope;      // solid attached from outside (rope of a tensioning device at the end of the span), new steel
    std::array<gfx::geometry_handle, kRopeLooks - 1> rope_aged;  // the same of used, old and extreme steel (buckets 1..3)
    gfx::geometry_handle copper;    // solid attached from outside in the colour of the wires (cords 9811 of cantilevers), as the wires
    gfx::geometry_handle bronze;    // messenger wire of silicon bronze (catenaries KB)
    // solids attached from outside, aluminium (AFL wires of the earthing, of the reinforcing feeders, LPN cables), by the state of the wires of the section:
    // [0] without a state (the colour so far), [1..4] new, used, black, tarnished
    std::array<gfx::geometry_handle, kAluStates> alu;
    std::array<gfx::geometry_handle, kPaintLooks> paint;   // solids attached from outside: number plates of masts (buckets kPaintLooks)
    // fittings of textured models (Jan, 2026-12-04: clamps of the droppers 5420), joined into a single solid of the span; the material (material_handle)
    // of the texture druty_osprzet_* by the state of the span, 0 - none
    gfx::geometry_handle textured;
    int textured_material { 0 };
};
// the solids are made when the camera is near the span and released when it goes away. Spread: made one after another over the frames,
// a span whose turn hasn't come yet keeps what it has – the solids of the distance before, or none (its lines are drawn then)
catenary_solid catenary_span_solid( TTraction &Traction, glm::dvec3 const &Camera, bool Spread = false );
// span after a change of its neighbours (e.g. in the editor): the lines computed anew, the solids will be made anew
void catenary_span_refresh( TTraction const &Traction );
// releases the lines and the solids of a span before it is removed
void catenary_span_release( TTraction const &Traction );
// attaches to the solids of a span a solid from outside of it (rope of the anchoring at its end; triangles in the axes of the scenery), drawn
// along with it from near, of steel. An empty list detaches it. false when the span isn't drawn by the type of the catenary
// Copper - solids in the colour of the wires (cords 9811). Without a default argument: an empty vector of an incomplete type as a default argument
// is checked by MSVC already at the declaration and doesn't compile (C2036) in files without world/catenary_network.h
// Lines - cords as sections (pairs of points), drawn from afar in the lines of the span
bool catenary_span_attach( TTraction const &Traction, std::array<std::vector<catenary::solid_vertex>, kRopeLooks> const &Triangles, std::vector<catenary::solid_vertex> const &Copper,
    std::array<std::vector<catenary::solid_vertex>, kAluStates> const &Alu, std::vector<catenary::vec3> const &Lines,
    std::array<std::vector<catenary::solid_vertex>, kPaintLooks> const &Paint );

// crossings of wires over switches (card 33-0561): the spans which may cross the given one in the plan. They come from the scene
// (chains of the catenary), as a span doesn't know other spans; nullptr = without a limiter. The limiter is drawn by the lower span, in its solids
using catenary_crossing_candidates = std::vector<TTraction *> ( * )( TTraction const &Span );
// the hook itself, kept in a function-local static: the scene sets it from its own static initialisation, which may run
// before or after that of this file
catenary_crossing_candidates &catenary_crossing_hook();

// fittings of the spans from models (Jan, 2026-12-04): the parts are loaded and joined by world/catenary_fittings.cpp (model manager, renderer),
// which registers itself with catenary_fittings_register(); without it (tests) - placeholder solids as so far. Axes of a part: the axis of the wire along Y
// of the model in Blender, zero on the axis of the wire
struct catenary_fitting_place {
    glm::dvec3 position;    // axis of the wire at the place of the part, scenery
    glm::dvec3 along;       // direction of the wire (projected perpendicular to "up")
    glm::dvec3 up { 0.0, 1.0, 0.0 };    // Y of the model in the engine (Z in Blender); thimbles of the droppers - along the dropper
};
// rope which goes around the thimble 6301 (Jan, 2026-12-04): points from the end of the tail through the sleeve 6311, the tip, around the insert at the radius Bend
// about Eye, back through the sleeve to where the rope leaves on the axis; Into - from the eye into the rope, Side - in the plane of the insert, perpendicular
// to Into. The sleeve at CrimpAt( Tip ) from the eye
std::vector<glm::dvec3> catenary_thimble_path( glm::dvec3 const &Eye, glm::dvec3 const &Into, glm::dvec3 const &Side, double Rope, double Tip, double Bend );
double catenary_crimp_at( double Tip );
double constexpr kCatenaryThimbleSmallTip { 0.0237 };    // tip of 6301-01 (the point "tip")
double constexpr kCatenaryThimbleSmallBend { 0.010 };    // r + r1 of the insert 10
double constexpr kCatenaryThimbleBigTip { 0.0325 };      // tip of 6301-02
double constexpr kCatenaryThimbleBigBend { 0.0145 };     // r + r1 of the insert 35
double constexpr kCatenaryThimbleReach { 0.13 };         // from the eye to the end of the tail with a margin (6301-01; 6301-02 - +0.01)
struct catenary_fitting_hooks {
    // point of a part (an empty object, e.g. "eye", "y_end") in the axes of the model in the engine: x across, y up, z along; false - there is no model;
    // there is no such point in the model - zero
    bool ( *point )( std::string const &Model, std::string const &Name, glm::dvec3 &Point ) { nullptr };
    // triangles of a part (LOD 0-3) at the places Places, relative to Origin, added to Out; false - there is no model
    bool ( *build )( std::string const &Model, int Lod, std::vector<catenary_fitting_place> const &Places, glm::dvec3 const &Origin, gfx::vertex_array &Out ) { nullptr };
    // material of the texture of the fittings by the state of the span (TTraction::DamageFlag); 0 - none
    int ( *material )( unsigned int Damage ) { nullptr };
};
extern catenary_fitting_hooks CatenaryFittings;
void catenary_fittings_register();

// look of the metal of the solids: its own colour (sRGB), metalness, gloss and strength of the reflection of the surroundings, each in the range 0–1
struct catenary_metal {
    std::array<float, 3> color;
    float metalness;
    float gloss;
    float reflection;
};
// look of the wires (Fitting = false) or of the fittings of a span with the given material and state from the entry of the scenery.
// the default values can be changed without a build with the file data/traction_materials.txt, read when first used
catenary_metal const &catenary_span_metal( TTraction const &Traction, bool Fitting );
// look of a messenger wire of silicon bronze in the state of the span
catenary_metal const &catenary_bronze_metal( TTraction const &Traction );
// look of a steel rope (4490 of a tensioning device) in the bucket Look (kRopeLooks: new, used, old, extreme)
catenary_metal const &catenary_rope_metal( std::size_t Look = 0 );
// look of the aluminium-steel AFL wires (earthing, reinforcing feeders, LPN cables) in the bucket Bucket (catenary_solid::alu): 0 - the one so far,
// gone matt, 1..4 - as the aluminium wires of a catenary in the state new / used / black / tarnished
catenary_metal const &catenary_alu_metal( std::size_t Bucket = 0 );
// look of the paint of the number plates in the bucket Bucket (catenary_solid::paint)
catenary_metal const &catenary_paint_look( std::size_t Bucket );
// material of the solids of the spans (wires, ropes, placeholder fittings), lit: textures/siec_trakcyjna/przewody.mat, without it the built-in
// "colored"; the colour of a solid comes from the lighting (diffuse). Taken when the first solid is made (main thread); null_handle until
// then - the solids are drawn as before in that case, with a flat colour
int catenary_solid_material();
