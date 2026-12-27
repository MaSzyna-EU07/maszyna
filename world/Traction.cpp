/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/
/*
    MaSzyna EU07 locomotive simulator
    Copyright (C) 2001-2004  Marcin Wozniak, Maciej Czapkiewicz and others

*/

#include "stdafx.h"
#include "world/Traction.h"
#include "world/TractionReading.h"
#include "world/worldimport.h"
#include "world/catenary_span.h"
#include "world/tractionsway.h"

#include "simulation/simulation.h"
#include "scene/scene.h"
#include "simulation/simulationenvironment.h"
#include "utilities/globalsimulation.h"
#include "world/TractionPower.h"
#include "world/catenary_power_scene.h"
#include "utilities/Logs.h"

#include <ranges>
#include "rendering/renderer.h"
#include "world/worldview.h"

#include <array>
#include "utilities/utilities.h"

//---------------------------------------------------------------------------
/*

=== Koncepcja dwustronnego zasilania sekcji sieci trakcyjnej, Ra 2014-02 ===
0. Każde przęsło sieci może mieć wpisaną nazwę zasilacza, a także napięcie
nominalne i maksymalny prąd, które stanowią redundancję do danych zasilacza.
Rezystancja może się zmieniać, materiał i grubość drutu powinny być wspólny
dla segmentu. Podanie punktów umożliwia łączenie przęseł w listy dwukierunkowe,
co usprawnia wyszukiwania kolejnych przeseł podczas jazdy. Dla bieżni wspólnej
powinna być podana nazwa innego przęsła w parametrze "parallel". Wskaźniki
na przęsła bieżni wspólnej mają być układane w jednokierunkowy pierścień.
1. Problemem jest ustalenie topologii sekcji dla linii dwutorowych. Nad każdym
torem powinna znajdować się oddzielna sekcja sieci, aby mogła zostać odłączona
w przypadku zwarcia. Sekcje nad równoległymi torami są również łączone
równolegle przez kabiny sekcyjne, co zmniejsza płynące prądy i spadki napięć.
2. Drugim zagadnieniem jest zasilanie sekcji jednocześnie z dwóch stron, czyli
sekcja musi mieć swoją nazwę oraz wskazanie dwóch zasilaczy ze wskazaniem
geograficznym ich położenia. Dodatkową trudnością jest brak połączenia
pomiędzy segmentami naprężania. Podsumowując, każdy segment naprężania powinien
mieć przypisanie do sekcji zasilania, a dodatkowo skrajne segmenty powinny
wskazywać dwa różne zasilacze.
3. Zasilaczem sieci może być podstacja, która w wersji 3kV powinna generować
pod obciążeniem napięcie maksymalne rzędu 3600V, a spadek napięcia następuje
na jej rezystancji wewnętrznej oraz na przewodach trakcyjnych. Zasilaczem może
być również kabina sekcyjna, która jest zasilana z podstacji poprzez przewody
trakcyjne.
4. Dla uproszczenia można przyjąć, że zasilanie pojazdu odbywać się będzie z
dwóch sąsiednich podstacji, pomiędzy którymi może być dowolna liczba kabin
sekcyjnych. W przypadku wyłączenia jednej z tych podstacji, zasilanie może
być pobierane z kolejnej. Łącznie należy rozważać 4 najbliższe podstacje,
przy czym do obliczeń można przyjmować 2 z nich.
5. Przęsła sieci są łączone w listę dwukierunkową, więc wystarczy nazwę
sekcji wpisać w jednym z nich, wpisanie w każdym nie przeszkadza.
Alternatywnym sposobem łączenia segmentów naprężania może być wpisywanie
nazw przęseł jako "parallel", co może być uciążliwe dla autorów scenerii.
W skrajnych przęsłach należałoby dodatkowo wpisać nazwę zasilacza, będzie
to jednocześnie wskazanie przęsła, do którego podłączone są przewody
zasilające. Konieczne jest odróżnienie nazwy sekcji od nazwy zasilacza, co
można uzyskać różnicując ich nazwy albo np. specyficznie ustawiając wartość
prądu albo napięcia przęsła.
6. Jeśli dany segment naprężania jest wspólny dla dwóch sekcji zasilania,
to jedno z przęseł musi mieć nazwę "*" (gwiazdka), co będzie oznaczało, że
ma zamontowany izolator. Dla uzyskania efektów typu łuk elektryczny, należało
by wskazać położenie izolatora i jego długość (ew. typ).
7. Również w parametrach zasilacza należało by określić, czy jest podstacją,
czy jedynie kabiną sekcyjną. Różnić się one będą fizyką działania.
8. Dla zbudowanej topologii sekcji i zasilaczy należało by zbudować dynamiczny
schemat zastępczy. Dynamika polega na wyłączaniu sekcji ze zwarciem oraz
przeciążonych podstacji. Musi być też możliwość wyłączenia sekcji albo
podstacji za pomocą eventu.
9. Dla każdej sekcji musi być tworzony obiekt, wskazujący na podstacje
zasilające na końcach, stan włączenia, zwarcia, przepięcia. Do tego obiektu
musi wskazywać każde przęsło z aktywnym zasilaniem.

          z.1                  z.2             z.3
   -=-a---1*1---c-=---c---=-c--2*2--e---=---e-3-*-3--g-=-
   -=-b---1*1---d-=---d---=-d--2*2--f---=---e-3-*-3--h-=-

   nazwy sekcji (@): a,b,c,d,e,f,g,h
   nazwy zasilaczy (#): 1,2,3
   przęsło z izolatorem: *
   przęsła bez wskazania nazwy sekcji/zasilacza: -
   segment napręzania: =-x-=
   segment naprężania z izolatorem: =---@---#*#---@---=
   segment naprężania bez izolatora: =--------@------=

Obecnie brak nazwy sekcji nie jest akceptowany i każde przęsło musi mieć wpisaną
jawnie nazwę sekcji, ewentualnie nazwę zasilacza (zostanie zastąpiona wskazaniem
sekcji z sąsiedniego przęsła).
*/

TTraction::TTraction( scene::node_data const &Nodedata ) : basic_node( Nodedata ) {}

void
TTraction::Load( cParser *parser, glm::dvec3 const &pOrigin ) {

    // the words of the statement, read as the check of the records of the world source reads them (world/TractionReading.h), then the
    // span made of them
    traction_reading::Statement statement;
    statement.tail.parallel = asParallel;
    static_cast<void>( traction_reading::Read( *parser, pOrigin, statement ) );
    Load( statement, pOrigin );
}

void
TTraction::Load( traction_reading::Statement const &statement, glm::dvec3 const &pOrigin ) {

    asPowerSupplyName = statement.powerSupply;
    NominalVoltage = statement.voltage;
    MaxCurrent = statement.current;
    fResistivity = statement.resistivity;
    if( fResistivity == 0.01f ) {
        // tyle jest w sceneriach [om/km]
        // taka sensowniejsza wartość za http://www.ikolej.pl/fileadmin/user_upload/Seminaria_IK/13_05_07_Prezentacja_Kruczek.pdf
        fResistivity = 0.075f;
    }
    fResistivity *= 0.001f; // teraz [om/m]
    // Ra 2014-02: a tutaj damy symbol sieci i jej budowę, np.:
    // SKB70-C, CuCd70-2C, KB95-2C, C95-C, C95-2C, YC95-2C, YpC95-2C, YC120-2C
    // YpC120-2C, YzC120-2C, YwsC120-2C, YC150-C150, YC150-2C150, C150-C150
    // C120-2C, 2C120-2C, 2C120-2C-1, 2C120-2C-2, 2C120-2C-3, 2C120-2C-4
    // 1=miedziana, rysuje się na zielono albo czerwono
    // 2=aluminiowa, rysuje się na czarno
         if( auto const &material = statement.material; material == "none" ) { Material = 0; }
    else if( material == "al" )   { Material = 2; }
    else                          { Material = 1; }
    WireThickness = statement.wireThickness;
    DamageFlag = statement.damage;
    pPoint1 = statement.points[ 0 ] + pOrigin;
    pPoint2 = statement.points[ 1 ] + pOrigin;
    pPoint3 = statement.points[ 2 ] + pOrigin;
    pPoint4 = statement.points[ 3 ] + pOrigin;
    auto const minheight { statement.minHeight };
    fHeightDifference = ( pPoint3.y - pPoint1.y + pPoint4.y - pPoint2.y ) * 0.5 - minheight;
    auto const segmentlength { statement.segmentLength };
    iNumSections = segmentlength != 0.0 ? static_cast<int>(glm::length(pPoint1 - pPoint2) / segmentlength) : 0;
    // world.planet: the points onto the body, once the heights and the sections are taken from the scenery. the points of the scenery
    // stay with the span for the catenary, which works out its spans in the axes of the scenery
    m_scenery.reset();
    if( auto const *placement { world_geometry::current_scenery_placement() }; placement != nullptr ) {
        m_scenery = std::make_shared<scenery_axes const>( scenery_axes { { pPoint1, pPoint2, pPoint3, pPoint4 }, placement->place( pPoint1 ), placement->frame( pPoint1 ) } );
    }
    pPoint1 = world_geometry::scenery_point( pPoint1 );
    pPoint2 = world_geometry::scenery_point( pPoint2 );
    pPoint3 = world_geometry::scenery_point( pPoint3 );
    pPoint4 = world_geometry::scenery_point( pPoint4 );
    Wires = statement.wires;
    WireOffset = statement.wireOffset;
    m_visible = statement.visible;

    // dopiski: "parallel" (jawne wskazanie innego przęsła, na które może przestawić się pantograf), "type" (symbol typu sieci,
    // np. YwsC120-2C; starsze wersje symulatora pomijają ten dopisek), "rope2" (koniec drugiej liny nośnej przy kotwieniu),
    // "tension" (naciąg liny nośnej i przewodów jezdnych w daN inny niż w typie sieci, brakujące ciężary w kotwieniu),
    // "noy start|end" (słup bez Y na końcu przęsła)
    auto const &tail { statement.tail };
    asParallel = tail.parallel;
    // zapamiętane, żeby zapis z edytora ich nie zgubił
    m_tail = tail;

    Init(); // przeliczenie parametrów
    catenary_span_assign( *this, tail.type, tail.tension[ 0 ], tail.tension[ 1 ],
        { .rope2 = tail.rope2.data(), .rope2set = tail.rope2set.data(), .spread = tail.spread.data(), .pull = tail.pulled ? tail.pull.data() : nullptr } );
    catenary_span_gaps( *this, tail.gapped[ 0 ] ? tail.gap[ 0 ].data() : nullptr, tail.gapped[ 1 ] ? tail.gap[ 1 ].data() : nullptr );
    catenary_span_no_y( *this, tail.no_y[ 0 ], tail.no_y[ 1 ] );

    // calculate traction location
    location( glm::mix( pPoint2, pPoint1, 0.5 ) );
}

glm::dvec3 const &
TTraction::SceneryPoint( int const Index ) const {

    if( m_scenery ) { return m_scenery->points[ static_cast<std::size_t>( Index ) ]; }
    switch( Index ) {
        case 0: { return pPoint1; }
        case 1: { return pPoint2; }
        case 2: { return pPoint3; }
        default: { return pPoint4; }
    }
}

glm::dvec3
TTraction::SceneryToWorld( glm::dvec3 const &Point ) const {

    if( false == static_cast<bool>( m_scenery ) ) { return Point; }
    return m_scenery->origin + m_scenery->frame * ( Point - m_scenery->points[ 0 ] );
}

// retrieves list of the track's end points
std::vector<glm::dvec3>
TTraction::endpoints() const {

    return { pPoint1, pPoint2 };
}

namespace {

// on a curved body the points of the wires as the view of this thread sees them, for the life of the scope, then exactly as they were:
// the wires are made in the local axes at their origin, as on the plane, and turned back into the world as they go to the renderer
class viewed_points {

public:
    viewed_points( TTraction &Traction, glm::dvec3 const &Origin ) :
        m_view { Origin },
        m_traction { Traction },
        m_points { Traction.pPoint1, Traction.pPoint2, Traction.pPoint3, Traction.pPoint4 } {
        if( world_geometry::current_view() == nullptr ) {
            return;
        }
        m_active = true;
        Traction.pPoint1 = world_geometry::view_point( m_points[ 0 ] );
        Traction.pPoint2 = world_geometry::view_point( m_points[ 1 ] );
        Traction.pPoint3 = world_geometry::view_point( m_points[ 2 ] );
        Traction.pPoint4 = world_geometry::view_point( m_points[ 3 ] );
    }
    ~viewed_points() {
        if( false == m_active ) {
            return;
        }
        m_traction.pPoint1 = m_points[ 0 ];
        m_traction.pPoint2 = m_points[ 1 ];
        m_traction.pPoint3 = m_points[ 2 ];
        m_traction.pPoint4 = m_points[ 3 ];
    }
    viewed_points( viewed_points const & ) = delete;
    viewed_points &operator=( viewed_points const & ) = delete;

private:
    world_geometry::view_scope m_view;
    TTraction &m_traction;
    std::array<glm::dvec3, 4> m_points;
    bool m_active { false };
};

// the carrier wire of the span in pieces, sagging between its ends; v1: from its first end to the other one, step: the share of the
// span a piece takes. with four wires its pieces at the ends are left out, the second carrier wire hangs there
void carrier_wire( TTraction const &Span, gfx::vertex_array &vertices, glm::dvec3 const &v1, float const step ) {

    gfx::basic_vertex startvertex;
    gfx::basic_vertex endvertex;
    double f = step;
    float mid = 0.5;
    startvertex.position =
        glm::vec3(
            Span.pPoint3.x - Span.m_origin.x,
            Span.pPoint3.y - Span.m_origin.y,
            Span.pPoint3.z - Span.m_origin.z );
    for( int i = 0; i < Span.iNumSections - 1; ++i ) {
        glm::dvec3 const pt3 = Span.pPoint3 + v1 * f;
        auto const t = static_cast<float>(1 - std::fabs(f - mid) * 2);
        if( Span.Wires < 4
         || ( i != 0
           && i != Span.iNumSections - 2 ) ) {
            endvertex.position =
                glm::vec3(
                    pt3.x - Span.m_origin.x,
                    pt3.y - std::sqrt( t ) * Span.fHeightDifference - Span.m_origin.y,
                    pt3.z - Span.m_origin.z );
            vertices.emplace_back( startvertex );
            vertices.emplace_back( endvertex );
            startvertex = endvertex;
        }
        f += step;
    }
    endvertex.position =
        glm::vec3(
            Span.pPoint4.x - Span.m_origin.x,
            Span.pPoint4.y - Span.m_origin.y,
            Span.pPoint4.z - Span.m_origin.z );
    vertices.emplace_back( startvertex );
    vertices.emplace_back( endvertex );
}

// the second carrier wire of a span of four wires, under the first one
void second_carrier_wire( TTraction const &Span, gfx::vertex_array &vertices, glm::dvec3 const &v1, float const step ) {

    gfx::basic_vertex startvertex;
    gfx::basic_vertex endvertex;
    double f = step;
    float mid = 0.5;
    startvertex.position =
        glm::vec3(
            Span.pPoint3.x - Span.m_origin.x,
            Span.pPoint3.y - 0.65f * Span.fHeightDifference - Span.m_origin.y,
            Span.pPoint3.z - Span.m_origin.z );
    for( int i = 0; i < Span.iNumSections - 1; ++i ) {
        glm::dvec3 const pt3 = Span.pPoint3 + v1 * f;
        auto const t = static_cast<float>(1 - std::fabs(f - mid) * 2);
        endvertex.position =
            glm::vec3(
                pt3.x - Span.m_origin.x,
                pt3.y - std::sqrt( t ) * Span.fHeightDifference - (
                    i == 0 || i == Span.iNumSections - 2 ?
                        0.25f * Span.fHeightDifference :
                        0.05 )
                    - Span.m_origin.y,
                pt3.z - Span.m_origin.z );
        vertices.emplace_back( startvertex );
        vertices.emplace_back( endvertex );
        startvertex = endvertex;
        f += step;
    }
    endvertex.position =
        glm::vec3(
            Span.pPoint4.x - Span.m_origin.x,
            Span.pPoint4.y - 0.65f * Span.fHeightDifference - Span.m_origin.y,
            Span.pPoint4.z - Span.m_origin.z );
    vertices.emplace_back( startvertex );
    vertices.emplace_back( endvertex );
}

// the droppers from the carrier wire to the contact wires, in turn to the one and the other of two, with four wires the short ones
// between the carrier wires too
void droppers( TTraction const &Span, gfx::vertex_array &vertices, glm::dvec3 const &v1, glm::dvec3 const &v2, float const step, double const ddp ) {

    gfx::basic_vertex startvertex;
    gfx::basic_vertex endvertex;
    double f = step;
    float mid = 0.5;
    auto const flo { static_cast<float>( Span.Wires == 4 ? 0.25f * Span.fHeightDifference : 0 ) };
    auto const flo1 { static_cast<float>( Span.Wires == 4 ? +0.05 : 0 ) };
    for( int i = 0; i < Span.iNumSections - 1; ++i ) {
        glm::dvec3 const pt3 = Span.pPoint3 + v1 * f;
        glm::dvec3 const pt4 = Span.pPoint1 + v2 * f;
        auto const t = static_cast<float>(1 - std::fabs(f - mid) * 2);
        startvertex.position =
            glm::vec3(
                pt3.x - Span.m_origin.x,
                pt3.y - std::sqrt( t ) * Span.fHeightDifference - ( i == 0 || i == Span.iNumSections - 2 ? flo : flo1 ) - Span.m_origin.y,
                pt3.z - Span.m_origin.z );
        if( i % 2 == 0 ) {
            endvertex.position =
                glm::vec3(
                    pt4.x - ( Span.pPoint2.z / ddp - Span.pPoint1.z / ddp ) * Span.WireOffset - Span.m_origin.x,
                    pt4.y - Span.m_origin.y,
                    pt4.z - ( -Span.pPoint2.x / ddp + Span.pPoint1.x / ddp ) * Span.WireOffset - Span.m_origin.z );
        }
        else {
            endvertex.position =
                glm::vec3(
                    pt4.x + ( Span.pPoint2.z / ddp - Span.pPoint1.z / ddp ) * Span.WireOffset - Span.m_origin.x,
                    pt4.y - Span.m_origin.y,
                    pt4.z + ( -Span.pPoint2.x / ddp + Span.pPoint1.x / ddp ) * Span.WireOffset - Span.m_origin.z );
        }
        vertices.emplace_back( startvertex );
        vertices.emplace_back( endvertex );
        if( Span.Wires == 4 && (i == 1 || i == Span.iNumSections - 3) ) {
            startvertex.position =
                glm::vec3(
                    pt3.x - Span.m_origin.x,
                    pt3.y - std::sqrt( t ) * Span.fHeightDifference - 0.05 - Span.m_origin.y,
                    pt3.z - Span.m_origin.z );
            endvertex.position =
                glm::vec3(
                    pt3.x - Span.m_origin.x,
                    pt3.y - std::sqrt( t ) * Span.fHeightDifference - Span.m_origin.y,
                    pt3.z - Span.m_origin.z );
            vertices.emplace_back( startvertex );
            vertices.emplace_back( endvertex );
        }
        f += step;
    }
}

} // namespace

std::size_t
TTraction::create_geometry( gfx::geometrybank_handle const &Geometrybank ) {
    if( m_geometry != null_handle ) {
        return GfxRenderer->Vertices( m_geometry ).size() / 2;
    }

    viewed_points const viewed { *this, m_origin };
    gfx::vertex_array vertices;
    line_vertices( vertices );
    auto const elementcount = vertices.size() / 2;

    gfx::userdata_array empty_userdata{};
    m_geometry = world_geometry::insert_in_world( vertices, empty_userdata, Geometrybank, GL_LINES );

    return elementcount;
}

// the lines of the span: of its catenary type where it has one, the approximation of the wires otherwise; cut for the sway where
// the wind blows the wires aside (sway_vertices())
void
TTraction::line_vertices( gfx::vertex_array &vertices ) {

    if( catenary_span_lines( *this, vertices ) ) {
        // przęsło z typem sieci: lina nośna, podwieszenie Y i wieszaki policzone, zamiast przybliżenia poniżej
        sway_vertices( vertices, true );
        return;
    }

    double ddp = std::hypot( pPoint2.x - pPoint1.x, pPoint2.z - pPoint1.z );
    if( Wires == 2 )
        WireOffset = 0;
    // jezdny
    gfx::basic_vertex startvertex;
    gfx::basic_vertex endvertex;
    startvertex.position =
        glm::vec3(
            pPoint1.x - ( pPoint2.z / ddp - pPoint1.z / ddp ) * WireOffset - m_origin.x,
            pPoint1.y - m_origin.y,
            pPoint1.z - ( -pPoint2.x / ddp + pPoint1.x / ddp ) * WireOffset - m_origin.z );
    endvertex.position =
        glm::vec3(
            pPoint2.x - ( pPoint2.z / ddp - pPoint1.z / ddp ) * WireOffset - m_origin.x,
            pPoint2.y - m_origin.y,
            pPoint2.z - ( -pPoint2.x / ddp + pPoint1.x / ddp ) * WireOffset - m_origin.z );
    vertices.emplace_back( startvertex );
    vertices.emplace_back( endvertex );
    // Nie wiem co 'Marcin
    glm::dvec3 v1;
    glm::dvec3 v2;
    v1 = pPoint4 - pPoint3;
    v2 = pPoint2 - pPoint1;
    float step = 0;
    if( iNumSections > 0 )
        step = 1.0f / (float)iNumSections;
    // Przewod nosny 'Marcin
    if( Wires > 1 ) { // lina nośna w kawałkach
        carrier_wire( *this, vertices, v1, step );
    }
    // Drugi przewod jezdny 'Winger
    if( Wires > 2 ) {
        startvertex.position =
            glm::vec3(
                pPoint1.x + ( pPoint2.z / ddp - pPoint1.z / ddp ) * WireOffset - m_origin.x,
                pPoint1.y - m_origin.y,
                pPoint1.z + ( -pPoint2.x / ddp + pPoint1.x / ddp ) * WireOffset - m_origin.z );
        endvertex.position =
            glm::vec3(
                pPoint2.x + ( pPoint2.z / ddp - pPoint1.z / ddp ) * WireOffset - m_origin.x,
                pPoint2.y - m_origin.y,
                pPoint2.z + ( -pPoint2.x / ddp + pPoint1.x / ddp ) * WireOffset - m_origin.z );
        vertices.emplace_back( startvertex );
        vertices.emplace_back( endvertex );
    }

    if( Wires == 4 ) {
        second_carrier_wire( *this, vertices, v1, step );
    }

    // Przewody pionowe (wieszaki) 'Marcin, poprawki na 2 przewody jezdne 'Winger
    if( Wires > 1 ) {
        droppers( *this, vertices, v1, v2, step, ddp );
    }

    sway_vertices( vertices, true );
}

bool TTraction::sway_cut() {

    return weather_physics::wires_sway( Global.physics_weather );
}

void TTraction::resway() {

    // the solids up close are dropped and made anew the next time they're drawn; the lines here, of a span with a catenary type
    // and of one without alike
    catenary_span_refresh( *this );
    if( m_geometry == null_handle ) { return; }
    // made as create_geometry() makes them: in the axes of the view on a curved body, turned back into the world
    viewed_points const viewed { *this, m_origin };
    gfx::vertex_array vertices;
    line_vertices( vertices );
    gfx::userdata_array userdata;
    world_geometry::replace_in_world( vertices, userdata, m_geometry, GL_LINES );
}

void TTraction::resway_all() {

    for( auto *traction : simulation::Traction.sequence() ) {
        if( traction != nullptr ) { traction->resway(); }
    }
}

glm::dvec3 TTraction::planAcross() const {

    // the span in the plan: on a curved body its world y is far from the vertical (world.planet), on the plane the plan is the world
    auto const span { world_geometry::plan_vector( pPoint2 - pPoint1 ) };
    auto const along { glm::dvec2 { span.x, span.z } };
    auto const length { glm::length( along ) };
    if( length < 0.01 ) { return glm::dvec3 { 0.0 }; }
    return glm::dvec3 { -along.y / length, 0.0, along.x / length };
}

glm::dvec3 TTraction::sway_axis() const {

    return world_geometry::plan_world_vector( planAcross() );
}

double TTraction::sway() const {

    auto const &settings { Global.physics_weather };
    // the spans of a catenary type stand still: their solids are drawn by a material which doesn't move them, and a straight contact
    // wire has no points between the supports to bend at
    if( ( false == settings.enabled ) || ( false == settings.wire_wind ) || EditorModeFlag || m_catenaryspan ) { return 0.0; }
    // the wind is in the axes of the scenery, those of the plan
    auto const axis { planAcross() };
    auto const wind { simulation::Environment.wind() };
    auto const across { wind.x * axis.x + wind.z * axis.z };
    auto const span { world_geometry::plan_vector( pPoint2 - pPoint1 ) };
    auto const length { std::hypot( span.x, span.z ) };
    auto const &snow { simulation::Environment.weather().snow() };
    return weather_physics::wire_sway(
        settings, length, across, snow.wire_ice(),
        settings.air_density ? weather_physics::air_density( Global.AirTemperature ) : 1.0 );
}

glm::dvec3 TTraction::sway_at( double const Parameter ) const {

    auto const sway { this->sway() };
    if( sway == 0.0 ) { return glm::dvec3 { 0.0 }; }
    return sway_axis() * ( sway * weather_physics::sway_profile( Parameter ) );
}

void TTraction::sway_vertices( gfx::vertex_array &Vertices, bool const Lines ) const {

    // without the wind on the wires nothing is blown aside: the vertices stay as they were made
    traction_sway_vertices( Vertices, Lines, sway_cut() && false == static_cast<bool>( m_catenaryspan ), m_origin, pPoint1, pPoint2 );
}

int TTraction::TestPoint(glm::dvec3 const &Point) const
{ // sprawdzanie, czy przęsła można połączyć
    if( hvNext[0] == nullptr
     && glm::all(glm::epsilonEqual(Point, pPoint1, 0.025)) ) {
        return 0;
    }
    if( hvNext[1] == nullptr
     && glm::all(glm::epsilonEqual(Point, pPoint2, 0.025)) ) {
        return 1;
    }
    return -1;
};

//łączenie segmentu (with) od strony (my) do jego (to)
void
TTraction::Connect(int my, TTraction *with, int to) {

    hvNext[ my ] = with;
    iNext[ my ] = to;

    if( hvNext[0] != nullptr
     && hvNext[1] != nullptr ) {
        // jeśli z obu stron podłączony to nie jest ostatnim
        iLast = 0;
    }

    if( with == nullptr ) { return; }

    with->hvNext[ to ] = this;
    with->iNext[ to ] = my;

    if( with->hvNext[0] != nullptr
     && with->hvNext[1] != nullptr ) {
        // temu też, bo drugi raz łączenie się nie nie wykona
        with->iLast = 0;
    }
}

// ustalenie przedostatnich przęseł
bool TTraction::WhereIs() { 

    if( iLast ) {
        // ma już ustaloną informację o położeniu
        return iLast & 1;
    }
    for( int endindex = 0; endindex < 2; ++endindex ) {
        if( hvNext[ endindex ] == nullptr ) {
            // no neighbour piece means this one is last
            iLast |= 1;
        }
        else if( hvNext[ endindex ]->hvNext[ 1 - iNext[ endindex ] ] == nullptr ) {
            // otherwise if that neighbour has no further connection on the opposite end then this piece is second-last
            iLast |= 2;
        }
    }
    return iLast & 1; // ostatnie będą dostawać zasilanie
}

void TTraction::Init()
{ // przeliczenie parametrów
    vParametric = pPoint2 - pPoint1; // wektor mnożników parametru dla równania parametrycznego
};

namespace
{

// kolor przęsła zależny od strony, z której jest zasilanie; przęsła zasilającego nie modyfikować
void mark_power_state(TTraction &Span, int const Side)
{
    if (Span.PowerState == 4)
        return;
    if (Span.psPowered != nullptr)
        Span.PowerState = 4;
    else
        Span.PowerState |= Side ? 2 : 1;
}

// ustawienie zasilacza i policzenie rezystancji zastępczej kolejnych przęseł, dopóki jest jakiś kolejny i nie ma w nim ustalonego zasilacza
void spread_power(TTraction *t, int d, double r, TTractionPowerSource *ps)
{
    while (t != nullptr && t->psPower[d] == nullptr)
    {
        mark_power_state(*t, d);
        t->psPower[d] = ps; // skopiowanie wskaźnika zasilacza od danej strony
        t->fResistance[d] = static_cast<float>(r); // wpisanie rezystancji w kierunku tego zasilacza
        r += t->fResistivity * glm::length(t->vParametric); // doliczenie oporu kolejnego odcinka
        TTraction const *p = t; // zapamiętanie dotychczasowego
        t = p->hvNext[d ^ 1]; // podążanie w tę samą stronę
        d = p->iNext[d ^ 1];
        // w przypadku zapętlenia sieci może się zawiesić?
    }
}

} // namespace

void TTraction::ResistanceCalc(int d, double r, TTractionPowerSource *ps)
{ //(this) jest przęsłem zasilanym, o rezystancji (r), policzyć rezystancję zastępczą sąsiednich
    if (d >= 0)
    { // podążanie we wskazanym kierunku
        TTraction *t = hvNext[d];
        if (ps)
            psPower[d ^ 1] = ps; // podłączenie podanego
        else
            ps = psPower[d ^ 1]; // zasilacz od przeciwnej strony niż idzie analiza
        d = iNext[d]; // kierunek
        PowerState = 4;
        spread_power(t, d, r, ps);
    }
    else
    { // podążanie w obu kierunkach, można by rekurencją, ale szkoda zasobów
        r = 0.5 * fResistivity * glm::length(vParametric); // powiedzmy, że w zasilanym przęśle jest połowa
        if (fResistance[0] == 0.0)
            ResistanceCalc(0, r); // do tyłu (w stronę Point1)
        if (fResistance[1] == 0.0)
            ResistanceCalc(1, r); // do przodu (w stronę Point2)
    }
};

void TTraction::PowerSet(TTractionPowerSource *ps)
{ // podłączenie przęsła do zasilacza
    if (ps->bSection)
        psSection = ps; // ustalenie sekcji zasilania
    else
    { // ustalenie punktu zasilania (nie ma jeszcze połączeń między przęsłami)
        psPowered = ps; // ustawienie bezpośredniego zasilania dla przęsła
        psPower[0] = ps; // a to chyba nie jest dobry pomysł, bo nawet zasilane przęsło
        psPower[1] = ps;
        // powinno mieć wskazania na inne
        fResistance[0] = 0.0; // a liczy się tylko rezystancja zasilacza
        fResistance[1] = 0.0;
    }
};

double TTraction::VoltageGet(double u, double i, double Along)
{ // pobranie napięcia na przęśle po podłączeniu do niego rezystancji (res) - na razie jest to prąd
    // przęsło nowej sieci (łańcuch) w obwodzie prądu stałego: napięcie z obwodu, pobór liczony w następnym kroku
    if( m_catenary ) {
        double voltage;
        if( catenary_power_voltage( *this, i, Along, voltage ) ) { return voltage; }
    }
    if (!psSection && !psPowered)
        return NominalVoltage; // jak nie ma zasilacza, to napięcie podane w przęśle
    // na początek można założyć, że wszystkie podstacje mają to samo napięcie i nie płynie prąd
    // pomiędzy nimi
    // dla danego przęsła mamy 3 źródła zasilania
    // 1. zasilacz psPower[0] z rezystancją fResistance[0] oraz jego wewnętrzną
    // 2. zasilacz psPower[1] z rezystancją fResistance[1] oraz jego wewnętrzną
    // 3. zasilacz psPowered z jego wewnętrzną rezystancją dla przęseł zasilanych bezpośrednio
    double res = i != 0.0 ? u / i : 10000.0;
    if( psPowered != nullptr ) {
        // yB: dla zasilanego nie baw się w gwiazdy, tylko bierz bezpośrednio
        return res != 0.0 ? psPowered->CurrentGet(res) * res : 0.0;
    }
    if( ( psPower[0] && psPower[0]->Fuse() )
     || ( psPower[1] && psPower[1]->Fuse() ) ) {
        // if either power source is out, so are we
        return 0.0;
    }

    double r0t;
    double r1t;
    double r0g;
    double r1g;
    double i0;
    double i1;
    r0t = fResistance[0]; //średni pomysł, ale lepsze niż nic
    r1t = fResistance[1]; // bo nie uwzględnia spadków z innych pojazdów
    if (psPower[0] && psPower[1])
    { // gdy przęsło jest zasilane z obu stron - mamy trójkąt: res, r0t, r1t
        // yB: Gdy wywali podstacja, to zaczyna się robić nieciekawie - napięcie w sekcji na jednym końcu jest równe zasilaniu,
        // yB: a na drugim końcu jest równe 0. Kolejna sprawa to rozróżnienie uszynienia sieci na podstacji/odłączniku (czyli
        // yB: potencjał masy na sieci) od braku zasilania (czyli odłączenie źródła od sieci i brak jego wpływu na napięcie).
        if (r0t > 0.0 && r1t > 0.0)
        { // rezystancje w mianowniku nie mogą być zerowe
            r0g = res + r0t + res * r0t / r1t; // przeliczenie z trójkąta na gwiazdę
            r1g = res + r1t + res * r1t / r0t;
            // pobierane są prądy dla każdej rezystancji, a suma jest mnożona przez rezystancję
            // pojazdu w celu uzyskania napięcia
            i0 = psPower[0]->CurrentGet(r0g); // oddzielnie dla sprawdzenia
            i1 = psPower[1]->CurrentGet(r1g);
            return (i0 + i1) * res;
        }
        else if (r0t >= 0.0)
            return psPower[0]->CurrentGet(res + r0t) * res;
        else if (r1t >= 0.0)
            return psPower[1]->CurrentGet(res + r1t) * res;
        else
            return 0.0; // co z tym zrobić?
    }
    else if (psPower[0] && r0t >= 0.0)
    { // jeśli odcinek podłączony jest tylko z jednej strony
        return psPower[0]->CurrentGet(res + r0t) * res;
    }
    else if (psPower[1] && r1t >= 0.0)
        return psPower[1]->CurrentGet(res + r1t) * res;
    return 0.0; // gdy nie podłączony wcale?
};

glm::vec3
TTraction::wire_color() const {

    glm::vec3 color;
    if( !DebugTractionFlag )
    {
        switch( Material ) { // Ra: kolory podzieliłem przez 2, bo po zmianie ambient za jasne były
                             // trzeba uwzględnić kierunek świecenia Słońca - tylko ze Słońcem widać kolor
            case 1: {
                if( TestFlag( DamageFlag, 1 ) ) {
                    color.r = 0.00000f;
                    color.g = 0.32549f;
                    color.b = 0.2882353f; // zielona miedź
                }
                else {
                    color.r = 0.35098f;
                    color.g = 0.22549f;
                    color.b = 0.1f; // czerwona miedź
                }
                break;
            }
            case 2: {
                if( TestFlag( DamageFlag, 1 ) ) {
                    color.r = 0.10f;
                    color.g = 0.10f;
                    color.b = 0.10f; // czarne Al
                }
                else {
                    color.r = 0.25f;
                    color.g = 0.25f;
                    color.b = 0.25f; // srebrne Al
                }
                break;
            }
            default: {break; }
        }
        if( TestFlag( DamageFlag, 4 ) && false == TestFlag( DamageFlag, 1 ) ) {
            // czarna (Jan 2026-11-01): matowa, prawie czarna - między przejściową a zaśniedziałą
            color = glm::vec3 { 0.06f, 0.055f, 0.05f };
        }
        else if( TestFlag( DamageFlag, 2 ) && false == TestFlag( DamageFlag, 1 ) ) {
            // stan przejściowy między nową a zaśniedziałą: ciemniejsza
            color *= 0.75f;
        }
        // w zaleźności od koloru swiatła. Renderer 4.6 (shader traction) bierze kolor jak sRGB (pow 2.2) i nie mnoży go przez nic;
        // dawne mnożniki 0,2 i 0,35 (pod stary renderer) dawały tam czarne druty (Jan 2026-10-30)
        // światło: otoczenie i połowa słońca (drut cienki, oświetlony z różnych stron)
        color *= glm::vec3( Global.DayLight.ambient ) + 0.5f * glm::vec3( Global.DayLight.diffuse );
    }
    else {
        // tymczasowo pokazanie zasilanych odcinków
        switch( PowerState ) {

            case 1: {
                // cyan
                color = glm::vec3 { 0.f, 174.f / 255.f, 239.f / 255.f };
                break;
            }
            case 2: {
                // yellow
                color = glm::vec3 { 240.f / 255.f, 228.f / 255.f, 0.f };
                break;
            }
            case 3: {
                // green
                color = glm::vec3 { 0.f, 239.f / 255.f, 118.f / 255.f };
                break;
            }
            case 4: {
                // white for powered, red for ends
                color = psPowered != nullptr ? glm::vec3{239.f / 255.f, 239.f / 255.f, 239.f / 255.f} : glm::vec3{239.f / 255.f, 128.f / 255.f, 128.f / 255.f};
                break;
            }
            default: { break; }
        }
        if( hvParallel ) { // jeśli z bieżnią wspólną, to dodatkowo przyciemniamy
            color.r *= 0.6f;
            color.g *= 0.6f;
            color.b *= 0.6f;
        }
    }
    return color;
}

// radius() subclass details, calculates node's bounding radius
float
TTraction::radius_() const {

    auto const points { endpoints() };
    auto radius { 0.f };
    for( auto &point : points ) {
        radius = std::max(
            radius,
            static_cast<float>( glm::length( m_area.center - point ) ) );
    }
    return radius;
}

// serialize() subclass details, sends content of the subclass to provided stream
void
TTraction::serialize_( std::ostream &Output ) const {

    // TODO: implement
}
// deserialize() subclass details, restores content of the subclass from provided stream
void
TTraction::deserialize_( std::istream &Input ) {

    // TODO: implement
}

// export() subclass details, sends basic content of the class in legacy (text) format to provided stream
void
TTraction::export_as_text_( std::ostream &Output ) const {
    // header
    Output << "traction ";
    // basic attributes
    char const *material { "cu" };
    if( Material == 2 ) { material = "al"; }
    else if( Material == 0 ) { material = "none"; }
    Output
        << asPowerSupplyName << ' '
        << NominalVoltage << ' '
        << MaxCurrent << ' '
        << ( fResistivity * 1000 ) << ' '
        << material << ' '
        << WireThickness << ' '
        << DamageFlag << ' ';
    // path data, with all the digits as for a track: the ends of spans are joined where they meet, and the default six digits
    // move a wire far from the origin of the scenery by centimeters
    auto const precision { Output.precision( std::numeric_limits<double>::digits10 ) };
    Output
        << pPoint1.x << ' ' << pPoint1.y << ' ' << pPoint1.z << ' '
        << pPoint2.x << ' ' << pPoint2.y << ' ' << pPoint2.z << ' '
        << pPoint3.x << ' ' << pPoint3.y << ' ' << pPoint3.z << ' '
        << pPoint4.x << ' ' << pPoint4.y << ' ' << pPoint4.z << ' ';
    Output.precision( precision );
    // minimum height
    Output << ( ( pPoint3.y - pPoint1.y + pPoint4.y - pPoint2.y ) * 0.5 - fHeightDifference ) << ' ';
    // segment length
    Output << static_cast<int>( iNumSections ? glm::length( pPoint1 - pPoint2 ) / iNumSections : 0.0 ) << ' ';
    // wire data
    Output
        << Wires << ' '
        << WireOffset << ' ';
    // visibility
    // NOTE: 'invis' would be less wrong than 'unvis', but potentially incompatible with old 3rd party tools
    Output << ( m_visible ? "vis" : "unvis" ) << ' ';
    // optional attributes, all that Load() reads
    auto tail { m_tail };
    tail.parallel = asParallel;
    tail.type = catenary_span_symbol( *this );
    write_traction_tail( Output, tail );
    // footer
    Output
        << "endtraction"
        << "\n";
}



namespace {

// podłączenie do zasilacza, żeby można było sumować prąd kilku pojazdów
// a jednocześnie z jednego miejsca zmieniać napięcie eventem
// wykonywane najpierw, żeby można było logować podłączenie 2 zasilaczy do jednego drutu
// izolator zawieszony na przęśle jest ma być osobnym odcinkiem drutu o długości ok. 1m,
// podłączonym do zasilacza o nazwie "*" (gwiazka); "none" nie będzie odpowiednie
void connect_power_source( TTraction *traction ) {

    if( auto *powersource { simulation::Powergrid.find( traction->asPowerSupplyName ) }; powersource != nullptr ) {
        // jak zasilacz znaleziony to podłączyć do przęsła
        traction->PowerSet( powersource );
        return;
    }
    // przęsło nowej sieci bez zasilacza: podstacja z pliku sieci albo tryb uproszczony (napięcie nominalne łańcucha) - prąd
    // liczy catenary_power_scene, bez błędu i bez dorobionego zasilacza
    if( traction->asPowerSupplyName != "*" // gwiazdka dla przęsła z izolatorem
     && traction->asPowerSupplyName != "none" // dopuszczamy na razie brak podłączenia?
     && false == traction->m_catenary ) {
        // logowanie błędu i utworzenie zasilacza o domyślnej zawartości
        ErrorLog( "Bad scenario: traction piece connected to nonexistent power source \"" + traction->asPowerSupplyName + "\"" );
        scene::node_data nodedata;
        nodedata.name = traction->asPowerSupplyName;
        auto made { std::make_unique<TTractionPowerSource>( nodedata ) };
        made->IsAutogenerated = true;
        made->Init( traction->NominalVoltage, traction->MaxCurrent );
        simulation::Powergrid.insert( made.release() );
    }
}

// the end of the piece (0: pPoint1, 1: pPoint2) connected to the piece ending there, if it isn't connected yet; of two pieces
// connected with different power sources the substation replaced with the section, an error where both are sections or substations
void connect_end( TTraction *traction, int const End ) {

    if( traction->hvNext[ End ] != nullptr ) {
        return;
    }
    // tylko jeśli jeszcze nie podłączony
    auto const &point { End == 0 ? traction->pPoint1 : traction->pPoint2 };
    auto const [ matchingtraction, connection ] = simulation::Region->find_traction( point, traction );
    switch (connection) {
        case 0:
        case 1: {
            traction->Connect( End, matchingtraction, connection );
            break;
        }
        default: {
            break;
        }
    }
    // jeśli został podłączony
    // tylko przęsło z izolatorem może nie mieć zasilania, bo ma 2, trzeba sprawdzać sąsiednie
    if( traction->hvNext[ End ] == nullptr || traction->psSection == nullptr
     || matchingtraction->psSection == nullptr || traction->psSection == matchingtraction->psSection ) {
        return;
    }
    // połączone odcinki mają różne zasilacze
    // to może być albo podłączenie podstacji lub kabiny sekcyjnej do sekcji, albo błąd
    if( true == traction->psSection->bSection
     && false == matchingtraction->psSection->bSection ) {
        //(tmp->psSection) jest podstacją, a (Traction->psSection) nazwą sekcji
        matchingtraction->PowerSet( traction->psSection ); // zastąpienie wskazaniem sekcji
    }
    else if( false == traction->psSection->bSection
          && true == matchingtraction->psSection->bSection ) {
        //(Traction->psSection) jest podstacją, a (tmp->psSection) nazwą sekcji
        traction->PowerSet( matchingtraction->psSection ); // zastąpienie wskazaniem sekcji
    }
    else {
        // jeśli obie to sekcje albo obie podstacje, to będzie błąd
        ErrorLog( "Bad scenario: faulty traction power connection at location " + to_string( point ) );
    }
}

// the piece put in the ring of the pieces of its common running line, named by asParallel
void link_parallel( traction_table const &Table, TTraction *traction ) {

    if( traction->asParallel == "none"
     || traction->asParallel == "*" ) {
        // jeśli nieokreślone
        traction->iLast |= 2; // jakby przedostatni - niech po prostu szuka (iLast już przeliczone)
        return;
    }
    if( traction->hvParallel != nullptr ) {
        return;
    }
    // jeśli jeszcze nie został włączony w kółko
    if( auto *nTemp = Table.find( traction->asParallel ); nTemp != nullptr ) {
        // o ile zostanie znalezione przęsło o takiej nazwie
        if( nTemp->hvParallel == nullptr ) {
            // jeśli tamten jeszcze nie ma wskaźnika bieżni wspólnej
            traction->hvParallel = nTemp; // wpisać siebie i dalej dać mu wskaźnik zwrotny
        }
        else {
            // a jak ma, to albo dołączyć się do kółeczka
            traction->hvParallel = nTemp->hvParallel; // przjąć dotychczasowy wskaźnik od niego
        }
        nTemp->hvParallel = traction; // i na koniec ustawienie wskaźnika zwrotnego
    }
    if( traction->hvParallel == nullptr ) {
        ErrorLog( "Missed overhead: " + traction->asParallel ); // logowanie braku
    }
}

// a try to connect the end of a tensioning section to another powered piece. returns: true if it was connected; the end is cleared
// then, and for a lonely end
bool connect_section_end( TTraction *&end ) {

    if( end->hvNext[ 0 ] != nullptr ) {
        // jeśli końcowy ma ciąg dalszy od strony 0 (Point1), szukamy odcinka najbliższego do Point2
        auto const [ matchingtraction, connection ] = simulation::Region->find_traction( end->pPoint2, end, 0 );
        if( matchingtraction == nullptr ) {
            return false;
        }
        // jak znalezione przęsło z zasilaniem, to podłączenie "równoległe"
        end->ResistanceCalc( 0, matchingtraction->fResistance[ connection ], matchingtraction->psPower[ connection ] );
        end = nullptr;
        return true;
    }
    if( end->hvNext[ 1 ] != nullptr ) {
        // jeśli końcowy ma ciąg dalszy od strony 1 (Point2), szukamy odcinka najbliższego do Point1
        auto const [ matchingtraction, connection ] = simulation::Region->find_traction( end->pPoint1, end, 1 );
        if( matchingtraction == nullptr ) {
            return false;
        }
        // jak znalezione przęsło z zasilaniem, to podłączenie "równoległe"
        end->ResistanceCalc( 1, matchingtraction->fResistance[ connection ], matchingtraction->psPower[ connection ] );
        end = nullptr;
        return true;
    }
    // gdy koniec jest samotny, to na razie nie zostanie podłączony (nie powinno takich być)
    end = nullptr;
    return false;
}

} // namespace

// legacy method, initializes traction after deserialization from scenario file
void
traction_table::InitTraction() {

    InitTraction( 0 );
}

void
traction_table::InitTraction( std::size_t const First ) {

 //łączenie drutów ze sobą oraz z torami i eventami
    // the pieces added from the index on; all of them for the whole scenery
    // (without the empty places of the pieces taken out of the table while it loaded)
    std::vector<TTraction *> added;
    std::ranges::copy_if( m_items | std::views::drop( static_cast<std::ptrdiff_t>( First ) ), std::back_inserter( added ),
        []( TTraction const *Traction ) { return Traction != nullptr; } );

    for( auto *traction : added ) {
        connect_power_source( traction );
    }

#ifdef EU07_IGNORE_LEGACYPROCESSINGORDER
    for( auto *traction : m_items ) {
        if( traction == nullptr ) { continue; }
#else
    // NOTE: legacy code peformed item operations last-to-first due to way the items were added to the list
    // this had impact in situations like two possible connection candidates, where only the first one would be used
    for( auto first = std::rbegin(m_items); first != std::rend(m_items); ++first ) {
        auto *traction = *first;
        if( traction == nullptr ) { continue; }
#endif
        connect_end( traction, 0 );
        connect_end( traction, 1 );
    }

    auto endcount { 0 };
    for( auto *traction : added ) {
        // operacje mające na celu wykrywanie bieżni wspólnych i łączenie przęseł naprążania
        if( traction->WhereIs() ) {
            // true for outer pieces of the traction section
            traction->iTries = 5; // oznaczanie końcowych
            ++endcount;
        }
        if (traction->fResistance[0] == 0.0) {
            // obliczanie przęseł w segmencie z bezpośrednim zasilaniem
            traction->ResistanceCalc();
            traction->iTries = 0; // nie potrzeba mu szukać zasilania
        }
    }

    std::vector<TTraction *> ends; ends.reserve( endcount );
    for( auto *traction : added ) {
        //łączenie bieżni wspólnych, w tym oznaczanie niepodanych jawnie
        if( false == traction->asParallel.empty() ) {
            // będzie wskaźnik na inne przęsło
            link_parallel( *this, traction );
        }
        if( traction->iTries == 5 ) {
            // jeśli zaznaczony do podłączenia
            // wypełnianie tabeli końców w celu szukania im połączeń
            ends.emplace_back( traction );
        }
    }

    bool connected; // nieefektywny przebieg kończy łączenie
    do {
        // ustalenie zastępczej rezystancji dla każdego przęsła
        // flaga podłączonych przęseł końcowych: -1=puste wskaźniki, 0=coś zostało, 1=wykonano łączenie
        connected = false;
        for( auto &end : ends ) {
            // załatwione będziemy zerować
            if( end == nullptr ) { continue; }
            // każdy przebieg to próba podłączenia końca segmentu naprężania do innego zasilanego przęsła;
            // jak coś zostało podłączone, to może zasilanie gdzieś dodatkowo dotrze
            if( connect_section_end( end ) ) {
                connected = true;
            }
        }
    } while( true == connected );
}

std::vector<TTraction *>
traction_table::release( std::unordered_set<TTraction const *> const &Released ) {

    for( auto *traction : m_items ) {
        if( traction == nullptr || Released.contains( traction ) ) {
            continue;
        }
        for( auto &link : traction->hvNext ) {
            if( link != nullptr && Released.contains( link ) ) {
                link = nullptr;
            }
        }
    }
    return take_out( [ &Released ]( TTraction const *Traction ) { return Released.contains( Traction ); } );
}
