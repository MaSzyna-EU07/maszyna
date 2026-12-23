/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <array>
#include <string>
#include <memory>
#include <unordered_set>
#include <vector>

#include "scene/scenenode.h"
#include "world/Segment.h"
#include "model/material.h"
#include "utilities/Names.h"
#include "world/TractionTail.h"

namespace traction_reading {
struct Statement;
}

class TTractionPowerSource;
namespace gfx
{
class scene_walk;
}
struct catenary_span;

class TTraction : public scene::basic_node
{
    friend opengl46_renderer;
    friend gfx::scene_walk;

  public: // na razie
    std::array<TTractionPowerSource *, 2> psPower { nullptr, nullptr }; // najbliższe zasilacze z obu kierunków
    TTractionPowerSource *psPowered { nullptr }; // ustawione tylko dla bezpośrednio zasilanego przęsła
    std::array<TTraction *, 2> hvNext { nullptr, nullptr }; //łączenie drutów w sieć
    std::array<int, 2> iNext { 0, 0 }; // do którego końca się łączy
    int iLast { 0 }; //że niby ostatni drut // ustawiony bit 0, jeśli jest ostatnim drutem w sekcji; bit1 - przedostatni
    glm::dvec3 pPoint1;
    glm::dvec3 pPoint2;
    glm::dvec3 pPoint3;
    glm::dvec3 pPoint4;
    glm::dvec3 vParametric; // współczynniki równania parametrycznego odcinka
    double fHeightDifference { 0.0 };
    int iNumSections { 0 };
    float NominalVoltage { 0.0f };
    float MaxCurrent { 0.0f };
    float fResistivity { 0.0f }; //[om/m], przeliczone z [om/km]
    unsigned int Material { 0 }; // 1: Cu, 2: Al
    float WireThickness { 0.0f };
    unsigned int DamageFlag { 0 }; // 1: zasniedziale, 2: przejsciowe, 4: czarne, 128: zerwana
    int Wires { 2 };
    float WireOffset { 0.0f };
    std::string asPowerSupplyName; // McZapkie: nazwa podstacji trakcyjnej
    TTractionPowerSource *psSection { nullptr }; // zasilacz (opcjonalnie może to być pulpit sterujący EL2 w hali!)
    std::string asParallel; // nazwa przęsła, z którym może być bieżnia wspólna
    TTraction *hvParallel { nullptr }; // jednokierunkowa i zapętlona lista przęseł ewentualnej bieżni wspólnej
    std::array<float, 2> fResistance { -1.0f, -1.0f }; // rezystancja zastępcza do punktu zasilania (0: przęsło zasilane, <0: do policzenia)
    int iTries { 1 }; // 0 is used later down the road to mark directly powered pieces
    int PowerState { 0 }; // type of incoming power, if any
    // visualization data
    glm::dvec3 m_origin;
    gfx::geometry_handle m_geometry;
    // stan przęsła rysowanego wg typu sieci (dopisek "type"); pusty = przęsło rysowane po staremu. szczegóły w world/catenary_span.h
    std::shared_ptr<catenary_span> m_catenaryspan;
    // dopiski wpisu "tension" i "rope2" w postaci wczytanej, zapisywane z powrotem przez export_as_text_
    traction_tail m_tail;

    explicit TTraction( scene::node_data const &Nodedata );

    void Load( cParser *parser, glm::dvec3 const &pOrigin );
    // the span made of the words of its statement as read (traction_reading::Read()), from the text or from its record alike
    void Load( traction_reading::Statement const &statement, glm::dvec3 const &pOrigin );
    // the points of the scenery the span was read from, pPoint1 to pPoint4 (Index 0 to 3) before world.planet put them onto the body:
    // the catenary works out its spans in the axes of the scenery, as on the plane. the points of the span themselves when it wasn't
    // put onto a body
    glm::dvec3 const &SceneryPoint( int Index ) const;
    // a point of the scenery by the span in the world, through the axes of the scenery at its first point (a fraction of a millimetre
    // off the body over a span); the point itself when the span wasn't put onto a body
    glm::dvec3 SceneryToWorld( glm::dvec3 const &Point ) const;
    bool HasSceneryAxes() const {
        return static_cast<bool>( m_scenery ); }
    // set origin point
    void
        origin( glm::dvec3 Origin ) {
            m_origin = Origin; }
    // retrieves list of the track's end points
    std::vector<glm::dvec3>
        endpoints() const;
    // creates geometry data in specified geometry bank. returns: number of created elements, or NULL
    // NOTE: deleting nodes doesn't currently release geometry data owned by the node. TODO: implement erasing individual geometry chunks and banks
    std::size_t create_geometry( gfx::geometrybank_handle const &Bank );
    void line_vertices( gfx::vertex_array &Vertices );
    // the wind blowing the wires of the span aside (physics.weather.wirewind, weather_physics::wire_sway()): the horizontal unit
    // across the span, how far the middle of the span is blown along it now (m, the renderers draw it so), and where the wire at
    // Parameter (0..1 along the span, as in pPoint1 + Parameter * vParametric) is blown to (the pantographs meet it there)
    glm::dvec3 sway_axis() const;
    double sway() const;
    glm::dvec3 sway_at( double const Parameter ) const;
    // the lines (Lines) or the triangles of the drawn span made ready to be blown aside by traction.vert: the place of each vertex
    // along the span in its texture x, the long lines cut into pieces short enough to bend
    // only with the wind on the wires (sway_cut()); without it the vertices are left exactly as they were made
    void sway_vertices( gfx::vertex_array &Vertices, bool const Lines ) const;
    // the wind blows the wires aside: the weather in the physics with its wind on the wires (physics.weather, physics.weather.wirewind)
    static bool sway_cut();
    // the drawn span made anew after sway_cut() changed (the settings of the Weather physics window), and all the spans of the scenery
    void resway();
    static void resway_all();
    int TestPoint(glm::dvec3 const &Point) const;
    void Connect(int my, TTraction *with, int to);
    void Init();
    bool WhereIs();
    void ResistanceCalc(int d = -1, double r = 0, TTractionPowerSource *ps = nullptr);
    void PowerSet(TTractionPowerSource *ps);
    // Along: miejsce pantografu na przęśle (0 - pPoint1, 1 - pPoint2), dla nowej sieci (izolator sekcyjny w środku przęsła); <0 - nieznane
    double VoltageGet(double u, double i, double Along = -1.0);

private:
    // the points of the scenery and its axes at the first of them, kept as the span is put onto a body (SceneryPoint())
    struct scenery_axes {
        std::array<glm::dvec3, 4> points;
        glm::dvec3 origin;
        glm::dmat3 frame;
    };
    // the plan the span lies in: across it, level, in the axes of the plan (sway_axis())
    glm::dvec3 planAcross() const;

    std::shared_ptr<scenery_axes const> m_scenery;
// methods
    glm::vec3 wire_color() const;
    // radius() subclass details, calculates node's bounding radius
    float radius_() const override;
    // serialize() subclass details, sends content of the subclass to provided stream
    void serialize_( std::ostream &Output ) const override;
    // deserialize() subclass details, restores content of the subclass from provided stream
    void deserialize_( std::istream &Input ) override;
    // export() subclass details, sends basic content of the class in legacy (text) format to provided stream
    void export_as_text_( std::ostream &Output ) const override;

};



// collection of virtual tracks and roads present in the scene
class traction_table : public basic_table<TTraction> {

public:
    // legacy method, initializes traction after deserialization from scenario file
    void
        InitTraction();
    // initializes the traction pieces added from the index on, as InitTraction() does all of them, for a region of the logic loaded
    // during the simulation: the new pieces get their power, the open ends of all of them are joined, and the new pieces work out
    // their resistance and their parallel runs
    void
        InitTraction( std::size_t First );
    // world.regions: takes the pieces of a region of the logic let go of out of the table: the pieces left lose their joins to them,
    // as they were before the region loaded, and InitTraction( First ) joins them again when it loads anew. the pieces are the
    // caller's to delete. returns: them
    std::vector<TTraction *>
        release( std::unordered_set<TTraction const *> const &Released );
};

//---------------------------------------------------------------------------
