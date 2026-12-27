/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "world/catenary_span.h"

#include <algorithm>
#include <format>
#include <iterator>
#include <array>
#include <cstddef>
#include <functional>
#include <filesystem>
#include <map>
#include <numbers>
#include <memory>

#include "world/Traction.h"
#include "world/catenary_network.h"
#include "utilities/Globals.h"
#include "utilities/Logs.h"
#include "rendering/renderer.h"
#include "utilities/utilities.h"
#include "world/worldgeometry.h"

#include <fstream>
#include <locale>
#include <sstream>

catenary_settings CatenarySettings;
catenary_fitting_hooks CatenaryFittings;

catenary_crossing_candidates &
catenary_crossing_hook() {
    static catenary_crossing_candidates hook { nullptr };
    return hook;
}

// bank na bryły przęsła z fragmentami zrobionymi w nim dotąd: ponowne wczytanie brył wypełnia te same fragmenty (opróżnione przy
// zwalnianiu), nowe powstają tylko za pierwszym razem - bank nie rośnie przy każdym podejściu kamery
struct solid_bank {
    gfx::geometrybank_handle handle;
    catenary_solid chunks;
};

// stan przęsła rysowanego wg typu sieci
struct catenary_span {
    std::string symbol;                                         // typ sieci z dopisku "type"
    catenary::network_definition const *definition { nullptr }; // opis typu z katalogu; nullptr gdy brak albo przęsła nie da się policzyć
    std::vector<double> hangergaps;                             // odstępy wieszaków dobrane do rozpiętości; puste = odcinek bez wieszaków
    solid_bank solidbank;                                       // osobny bank na bryły tego przęsła
    catenary_solid solid;                                       // bryły do oglądania z bliska
    bool solidloaded { false };
    bool solidprofiled { false };                               // przewód jezdny brył profilowany (Djp), nie sześciokąt
    int solidlod { -1 };                                        // LOD osprzętu z modeli w bryłach (0-3); -1 - bez modeli
    std::array<std::vector<catenary::solid_vertex>, kRopeLooks> attached; // bryły dołączone stalowe (lina kotwienia) wg kubełka stali, układ scenerii
    std::vector<catenary::solid_vertex> attached_copper;        // bryła dołączona w kolorze przewodów (linki wysięgników), układ scenerii
    std::array<std::vector<catenary::solid_vertex>, kAluStates> attached_alu;   // bryły dołączone aluminiowe (liny AFL, kable LPN) wg stanu
    std::array<std::vector<catenary::solid_vertex>, kPaintLooks> attached_paint; // tablice numerowe słupów wg kubełka farby
    std::vector<catenary::vec3> attached_lines;                 // linki dołączone jako odcinki (pary punktów) w liniach przęsła - z daleka
    std::shared_ptr<catenary::network_definition> own;          // kopia typu z naciągiem z dopisku "tension"
    std::array<bool, 2> rope2set { false, false };                        // końce drugiej liny nośnej z dopisku "rope2"
    std::array<catenary::vec3, 2> rope2;
    std::array<double, 2> spread { 0.0, 0.0 };                            // rozstaw przewodów w uchwytach na końcach z dopisku "spread"
    bool pulled { false };                                      // część rozpiętości przedzielonej odciągami sieci (dopisek "pull")
    std::array<double, 2> pull { 0.0, 0.0 };                              // początek przęsła od pierwszego podwieszenia rozpiętości i jej długość
    std::array<bool, 2> gapped { false, false };                          // przerwa na izolator sekcyjny: [0] przewody jezdne, [1] lina nośna
    std::array<std::array<double, 2>, 2> gap {};          // od - do, w planie od pPoint1
    std::array<bool, 2> no_y { false, false };                            // słup bez Y na końcu przęsła (dopisek "noy")
};

namespace {


catenary::network_definition const *
definition( TTraction const &Traction ) {
    return ( Traction.m_catenaryspan ? Traction.m_catenaryspan->definition : nullptr );
}

catenary::span_points
points( TTraction const &Traction ) {
    catenary::span_points result {
        { Traction.SceneryPoint( 0 ).x, Traction.SceneryPoint( 0 ).y, Traction.SceneryPoint( 0 ).z },
        { Traction.SceneryPoint( 1 ).x, Traction.SceneryPoint( 1 ).y, Traction.SceneryPoint( 1 ).z },
        { Traction.SceneryPoint( 2 ).x, Traction.SceneryPoint( 2 ).y, Traction.SceneryPoint( 2 ).z },
        { Traction.SceneryPoint( 3 ).x, Traction.SceneryPoint( 3 ).y, Traction.SceneryPoint( 3 ).z } };
    if( Traction.m_catenaryspan ) {
        auto const &span { *Traction.m_catenaryspan };
        result.messenger2_start_set = span.rope2set[ 0 ];
        result.messenger2_end_set = span.rope2set[ 1 ];
        result.messenger2_start = span.rope2[ 0 ];
        result.messenger2_end = span.rope2[ 1 ];
        result.contact_spread[ 0 ] = span.spread[ 0 ];
        result.contact_spread[ 1 ] = span.spread[ 1 ];
    }
    return result;
}

// długość podwieszenia Y, jaką typ sieci przewiduje przy podwieszeniu na końcu End (0: Point1, 1: Point2); 0 gdy brak. Przy wysokości
// konstrukcyjnej poniżej 1 m najkrótsza z tablicy typu, przy słupie bez Y (dopisek "noy") żadna (użytkownik 2026-12-13)
double
y_length( TTraction const &Traction, int const End ) {

    auto const *type { definition( Traction ) };
    if( type == nullptr ) { return 0.0; }
    if( Traction.m_catenaryspan->hangergaps.empty() ) { return 0.0; } // odcinek bez wieszaków
    if( type->type.y_tension <= 0.0 ) { return 0.0; }
    if( Traction.m_catenaryspan->no_y[ End ] ) { return 0.0; }
    auto const length { std::hypot( Traction.SceneryPoint( 1 ).x - Traction.SceneryPoint( 0 ).x, Traction.SceneryPoint( 1 ).z - Traction.SceneryPoint( 0 ).z ) };
    // przęsło przedzielone odciągiem: linka Y wg całej rozpiętości między podwieszeniami
    auto const span { Traction.m_catenaryspan->pulled ? Traction.m_catenaryspan->pull[ 1 ] : length };
    auto const height { End == 0 ? Traction.SceneryPoint( 2 ).y - Traction.SceneryPoint( 0 ).y : Traction.SceneryPoint( 3 ).y - Traction.SceneryPoint( 1 ).y };
    auto const ylength { type->type.y_length( span, height ) };
    return ( ylength < length ? ylength : 0.0 );
}

// koniec przęsła (0: Point1, 1: Point2) jest na odciągu sieci, nie na podwieszeniu
bool
pull_end( TTraction const &Traction, int const End ) {
    if( !Traction.m_catenaryspan || false == Traction.m_catenaryspan->pulled ) { return false; }
    auto const &pull { Traction.m_catenaryspan->pull };
    auto const length { std::hypot( Traction.SceneryPoint( 1 ).x - Traction.SceneryPoint( 0 ).x, Traction.SceneryPoint( 1 ).z - Traction.SceneryPoint( 0 ).z ) };
    return ( End == 0 ? pull[ 0 ] > 0.01 : pull[ 0 ] + length < pull[ 1 ] - 0.01 );
}

// przerwa na izolator sekcyjny (przewody albo lina) bliżej podwieszenia na końcu End niż Reach (w planie)
bool
gap_within( TTraction const &Traction, int const End, double const Reach ) {
    if( false == static_cast<bool>( Traction.m_catenaryspan ) ) { return false; }
    auto const &span { *Traction.m_catenaryspan };
    auto const length { std::hypot( Traction.SceneryPoint( 1 ).x - Traction.SceneryPoint( 0 ).x, Traction.SceneryPoint( 1 ).z - Traction.SceneryPoint( 0 ).z ) };
    for( int which = 0; which < 2; ++which ) {
        if( false == span.gapped[ which ] ) { continue; }
        auto const closest { End == 0 ? span.gap[ which ][ 0 ] : length - span.gap[ which ][ 1 ] };
        if( closest < Reach ) { return true; }
    }
    return false;
}

// czy przy podwieszeniu od strony wskazanego końca (0: Point1, 1: Point2) jest linka Y wspólna z sąsiednim przęsłem.
// linka Y to jedno cięgno na dwa przęsła, więc jest tylko wtedy, gdy oba przęsła ją przewidują, w tej samej długości
// i z tych samych przewodów, a ich liny nośne schodzą się w jednym punkcie
bool
y_at( TTraction const &Traction, int const End ) {

    auto const ylength { y_length( Traction, End ) };
    if( ylength <= 0.0 ) { return false; }
    // przy odciągu sieci linki Y nie ma (odciąg nie podwiesza sieci)
    if( pull_end( Traction, End ) ) { return false; }
    auto const *neighbour { Traction.hvNext[ End ] };
    if( neighbour == nullptr ) { return false; }
    auto const neighbourend { Traction.iNext[ End ] };
    if( neighbour->hvNext[ neighbourend ] != &Traction ) { return false; }
    if( std::abs( y_length( *neighbour, neighbourend ) - ylength ) > 0.01 ) { return false; }
    auto const *own { definition( Traction ) };
    auto const *neighbourdefinition { definition( *neighbour ) };
    if( own == nullptr || neighbourdefinition == nullptr ) { return false; }
    auto const &type { own->type };
    if( auto const &neighbourtype { neighbourdefinition->type }; type.y_tension != neighbourtype.y_tension
     || type.y_mass != neighbourtype.y_mass
     || type.messenger_count != neighbourtype.messenger_count ) {
        return false;
    }
    // izolator sekcyjny (albo izolatory przęsła izolowanego) bliżej podwieszenia niż sięga Y, po którejkolwiek stronie: Y przy tym
    // podwieszeniu nie ma - linka zwierałaby izolator (użytkownik 2026-11-22: „tak jest na gruncie”)
    if( gap_within( Traction, End, 0.5 * ylength ) || gap_within( *neighbour, neighbourend, 0.5 * ylength ) ) { return false; }
    auto const &rope { End == 0 ? Traction.SceneryPoint( 2 ) : Traction.SceneryPoint( 3 ) };
    auto const &neighbourrope { neighbourend == 0 ? neighbour->SceneryPoint( 2 ) : neighbour->SceneryPoint( 3 ) };
    return ( glm::length( rope - neighbourrope ) < 0.05 );
}

// liczy przęsło osobno, z linkami Y tam, gdzie są wspólne z sąsiadami; false gdy się nie da (zgłasza błąd raz)
bool
solve( TTraction const &Traction, catenary::span_solution &Solution ) {

    auto const *type { definition( Traction ) };
    if( type == nullptr ) { return false; }

    auto spanpoints { points( Traction ) };
    for( int end = 0; end < 2; ++end ) { spanpoints.y_length[ end ] = y_length( Traction, end ); }
    if( std::string error; false == catenary::solve_span_points( *type, Traction.m_catenaryspan->hangergaps, spanpoints, y_at( Traction, 0 ), y_at( Traction, 1 ), Solution, error ) ) {
        ErrorLog(
            "Bad scenario: traction piece \"" + Traction.name() + "\" of type \"" + Traction.m_catenaryspan->symbol + "\" at location " + to_string( Traction.SceneryPoint( 0 ) )
            + " can't be calculated, " + error + "; legacy geometry used instead" );
        Traction.m_catenaryspan->definition = nullptr;
        return false;
    }
    return true;
}

// połowa linki Y od strony wskazanego końca, do uzgodnienia z sąsiednim przęsłem; false gdy przęsła nie da się policzyć
bool
y_half( TTraction const &Traction, int const End, catenary::y_half &Half ) {

    catenary::span_solution solution;
    if( false == solve( Traction, solution ) ) { return false; }
    Half = ( End == 0 ? solution.result.y_half_start : solution.result.y_half_end );
    return true;
}

// liczy przęsło i uzgadnia linki Y z sąsiednimi przęsłami, żeby połówki spotkały się w osi podwieszenia
bool
solve_joined( TTraction const &Traction, catenary::span_solution &Solution ) {

    if( false == solve( Traction, Solution ) ) { return false; }
    int end { 0 };
    while( end < 2 ) {
        if( false == y_at( Traction, end ) ) { ++end; continue; }
        catenary::y_half neighbourhalf;
        if( y_half( *Traction.hvNext[ end ], Traction.iNext[ end ], neighbourhalf ) ) {
            catenary::join_y( *definition( Traction ), Solution, end == 1, neighbourhalf );
            ++end;
        }
        else {
            // sąsiad jednak nie da się policzyć i narysuje się po staremu, więc linki Y tu nie będzie
            if( false == solve( Traction, Solution ) ) { return false; }
            end = 0; // od nowa, już bez tego sąsiada
        }
    }
    return true;
}

// odległość punktu w planie od pierwszego końca przęsła, wzdłuż przęsła
double
plan_along( TTraction const &Traction, catenary::vec3 const &Point ) {
    auto const dx { Traction.SceneryPoint( 1 ).x - Traction.SceneryPoint( 0 ).x };
    auto const dz { Traction.SceneryPoint( 1 ).z - Traction.SceneryPoint( 0 ).z };
    auto const length { std::hypot( dx, dz ) };
    if( length < 1e-6 ) { return 0.0; }
    return ( ( Point.x - Traction.SceneryPoint( 0 ).x ) * dx + ( Point.z - Traction.SceneryPoint( 0 ).z ) * dz ) / length;
}

// czy miejsce leży w przerwie na izolator sekcyjny: Which 0 - przewodów jezdnych, 1 - liny nośnej
bool
in_gap( catenary_span const &Span, int const Which, double const At ) {
    return Span.gapped[ Which ] && At > Span.gap[ Which ][ 0 ] && At < Span.gap[ Which ][ 1 ];
}

// odcinek przewodu albo liny bez części w przerwie; A, B - położenie jego końców wzdłuż przęsła
void
keep_outside_gap( catenary::span_element const &element, double const a, double const b, double const g0, double const g1, std::vector<catenary::span_element> &kept ) {
    auto const lo { std::min( a, b ) };
    auto const hi { std::max( a, b ) };
    if( hi <= g0 || lo >= g1 || hi - lo < 1e-9 ) { kept.push_back( element ); return; }
    auto const lerp = []( catenary::vec3 const &A, catenary::vec3 const &B, double const T ) {
        return catenary::vec3 { A.x + ( B.x - A.x ) * T, A.y + ( B.y - A.y ) * T, A.z + ( B.z - A.z ) * T };
    };
    // części odcinka przed przerwą i za nią
    auto const at = [ & ]( double const D ) { return lerp( element.from, element.to, ( D - a ) / ( b - a ) ); };
    if( lo < g0 ) {
        auto piece { element };
        if( a < b ) { piece.to = at( g0 ); } else { piece.from = at( g0 ); }
        kept.push_back( piece );
    }
    if( hi > g1 ) {
        auto piece { element };
        if( a < b ) { piece.from = at( g1 ); } else { piece.to = at( g1 ); }
        kept.push_back( piece );
    }
}

// przerwy na izolator sekcyjny: odcinki przewodów jezdnych i liny nośnej w przerwie wycięte, wieszaki i ich uchwyty w przerwach usunięte
void
cut_gaps( TTraction const &Traction, catenary::span_geometry &Geometry ) {
    if( false == static_cast<bool>( Traction.m_catenaryspan ) ) { return; }
    auto const &span { *Traction.m_catenaryspan };
    if( false == span.gapped[ 0 ] && false == span.gapped[ 1 ] ) { return; }
    std::vector<catenary::span_element> kept;
    kept.reserve( Geometry.elements.size() );
    for( auto const &element : Geometry.elements ) {
        using enum catenary::element_kind;
        int which { -1 };
        if( element.kind == contact ) { which = 0; }
        else if( element.kind == messenger ) { which = 1; }
        auto const a { plan_along( Traction, element.from ) };
        auto const b { plan_along( Traction, element.to ) };
        if( which < 0 ) {
            // wieszak z liny na przewód (albo inny łącznik) w przerwie którejkolwiek - bez niego
            if( element.kind == hanger && ( in_gap( span, 0, a ) || in_gap( span, 1, a ) ) ) { continue; }
            kept.push_back( element );
            continue;
        }
        if( false == span.gapped[ which ] ) { kept.push_back( element ); continue; }
        keep_outside_gap( element, a, b, span.gap[ which ][ 0 ], span.gap[ which ][ 1 ], kept );
    }
    Geometry.elements.swap( kept );
    Geometry.fittings.erase(std::ranges::remove_if(Geometry.fittings, [ & ]( catenary::span_fitting const &F ) {
            auto const d { plan_along( Traction, F.position ) };
            using enum catenary::fitting_kind;
            return ( F.kind == rope_clamp || F.kind == wire_clamp || F.kind == spacer ) && ( in_gap( span, 0, d ) || in_gap( span, 1, d ) ); }).begin(), Geometry.fittings.end());
}

// zbiera elementy przęsła: policzone, z linkami Y uzgodnionymi z sąsiadami także w planie; Gaps - z przerwami na izolator sekcyjny
bool
build( TTraction const &Traction, catenary::span_geometry &Geometry, bool const Gaps = true ) {

    catenary::span_solution solution;
    if( false == solve_joined( Traction, solution ) ) { return false; }
    auto const spanpoints { points( Traction ) };
    // przebieg linek Y w planie, wspólny z sąsiednim przęsłem: na łuku linka przechodzi obok załomu liny przy podwieszeniu
    std::array<catenary::y_plan, 2> plans;
    for( int end = 0; end < 2; ++end ) {
        if( false == y_at( Traction, end ) ) { continue; }
        auto const &neighbour { *Traction.hvNext[ end ] };
        catenary::span_solution neighboursolution;
        if( false == solve_joined( neighbour, neighboursolution ) ) { continue; }
        plans[ end ] =
            catenary::solve_y_plan(
                *definition( Traction ),
                catenary::make_y_side( solution, spanpoints, end == 1 ),
                catenary::make_y_side( neighboursolution, points( neighbour ), Traction.iNext[ end ] == 1 ) );
    }
    catenary::build_geometry( *definition( Traction ), solution, spanpoints, Traction.WireOffset, Geometry, plans[ 0 ], plans[ 1 ] );
    if( Gaps ) { cut_gaps( Traction, Geometry ); }
    return true;
}

// a point of the span (SceneryPoint()) as a vertex about the origin of the span: on a span put onto a body (world.planet) from the axes
// of the scenery through the world into the view of the thread, where its lines are made (world_geometry::insert_in_world() turns them
// back); as it is otherwise
gfx::basic_vertex
vertex( TTraction const &Traction, catenary::vec3 const &Point ) {
    glm::dvec3 at { Point.x, Point.y, Point.z };
    if( Traction.HasSceneryAxes() ) { at = world_geometry::view_point( Traction.SceneryToWorld( at ) ); }
    gfx::basic_vertex result;
    result.position =
        glm::vec3(
            at.x - Traction.m_origin.x,
            at.y - Traction.m_origin.y,
            at.z - Traction.m_origin.z );
    return result;
}

// zamienia bryły na wierzchołki do banku geometrii
gfx::vertex_array
vertices( TTraction const &Traction, std::vector<catenary::solid_vertex> const &Solid ) {
    gfx::vertex_array result;
    result.reserve( Solid.size() );
    for( auto const &point : Solid ) {
        auto item { vertex( Traction, point.position ) };
        item.normal = glm::vec3( point.normal.x, point.normal.y, point.normal.z );
        result.emplace_back( item );
    }
    return result;
}

// materiał brył przęseł (Jan 2026-11-28: "po ludzku z materiałem uczciwym"); pobrany raz, przy pierwszej bryle
struct solid_material {
    int handle { null_handle };
    bool fetched { false };
};
solid_material &
SolidMaterial() {
    static solid_material material;
    return material;
}

void
fetch_solid_material() {
    auto &material { SolidMaterial() };
    if( material.fetched ) { return; }
    material.fetched = true;
    // własny materiał tylko gdy jest w danych gry: brak pliku dałby teksturę błędu
    if( std::error_code error; std::filesystem::exists( "textures/siec_trakcyjna/przewody.mat", error ) ) { material.handle = GfxRenderer->Fetch_Material( "siec_trakcyjna/przewody" ); }
    if( material.handle == null_handle ) { material.handle = GfxRenderer->Fetch_Material( "colored" ); }
}

// opróżnia fragment geometrii, zwalniając jego pamięć
void
release( gfx::geometry_handle const &Geometry ) {
    if( Geometry == null_handle ) { return; }
    gfx::vertex_array empty;
    gfx::userdata_array userdata;
    GfxRenderer->Replace( empty, userdata, Geometry, GL_TRIANGLES );
}

// banki brył przęseł usuniętych albo wczytanych od nowa, do ponownego użycia. Menedżer banków nie usuwa banków, a edytor
// przy przeciąganiu suwaka robił przęsło od nowa co klatkę - każde z własnym, nowym bankiem (2026-11-06)
std::vector<solid_bank> &
SolidBanks() {
    static std::vector<solid_bank> banks;
    return banks;
}

// bryła w fragmencie banku przęsła: fragment zrobiony wcześniej dostaje ją w miejsce dawnej zawartości (opróżnionej przy zwalnianiu),
// nowy powstaje tylko za pierwszym razem. Zwraca uchwyt do rysowania; pusty, gdy nie ma czego rysować
gfx::geometry_handle
fill_chunk( gfx::geometrybank_handle const &Bank, gfx::geometry_handle &Chunk, gfx::vertex_array Data ) {
    if( Data.empty() ) { return {}; }
    gfx::userdata_array userdata;
    if( Chunk == null_handle ) {
        Chunk = GfxRenderer->Insert( Data, userdata, Bank, GL_TRIANGLES );
    }
    else {
        GfxRenderer->Replace( Data, userdata, Chunk, GL_TRIANGLES );
    }
    return Chunk;
}

// opróżnia wszystkie bryły przęsła
void
release_solid( catenary_solid const &Solid ) {
    release( Solid.wires );
    release( Solid.fittings );
    release( Solid.rope );
    for( auto const &aged : Solid.rope_aged ) { release( aged ); }
    release( Solid.copper );
    release( Solid.bronze );
    release( Solid.textured );
    for( auto const &alu : Solid.alu ) { release( alu ); }
    for( auto const &paint : Solid.paint ) { release( paint ); }
}

// bryły przęsła opróżnione; bank zostaje przy opisie (Keep) albo wraca do puli
void
give_back_solid( catenary_span &Span, bool const Keep ) {
    if( Span.solidloaded ) { release_solid( Span.solid ); }
    Span.solid = {};
    Span.solidloaded = false;
    if( Keep || Span.solidbank.handle == null_handle ) { return; }
    SolidBanks().push_back( Span.solidbank );
    Span.solidbank = {};
}

// wygląd metalu: [ metal: miedź, aluminium, krzemobrąz (tylko liny nośne) ][ przewód, osprzęt ][ stan: nowa, przejściowa, czarna, zaśniedziała ]
// osprzęt sieci miedzianej jest z brązu albo mosiądzu. Czarna (Jan 2026-11-01): matowa, prawie bez połysku - wartości na oko
struct metal_table {
    catenary_metal look[ 3 ][ 2 ][ 4 ] {
        { { { { 0.89f, 0.59f, 0.50f }, 0.9f, 0.65f, 0.60f }, { { 0.50f, 0.30f, 0.16f }, 0.8f, 0.18f, 0.15f }, { { 0.11f, 0.09f, 0.08f }, 0.5f, 0.08f, 0.05f }, { { 0.30f, 0.52f, 0.46f }, 0.3f, 0.10f, 0.10f } },
          { { { 0.94f, 0.66f, 0.50f }, 0.85f, 0.55f, 0.50f }, { { 0.52f, 0.40f, 0.20f }, 0.8f, 0.15f, 0.15f }, { { 0.14f, 0.12f, 0.10f }, 0.5f, 0.08f, 0.05f }, { { 0.36f, 0.46f, 0.38f }, 0.4f, 0.10f, 0.10f } } },
        { { { { 0.80f, 0.81f, 0.83f }, 0.9f, 0.45f, 0.30f }, { { 0.55f, 0.55f, 0.56f }, 0.8f, 0.25f, 0.15f }, { { 0.16f, 0.16f, 0.16f }, 0.6f, 0.08f, 0.05f }, { { 0.30f, 0.30f, 0.31f }, 0.6f, 0.15f, 0.10f } },
          { { { 0.70f, 0.71f, 0.73f }, 0.9f, 0.35f, 0.30f }, { { 0.48f, 0.48f, 0.49f }, 0.8f, 0.20f, 0.15f }, { { 0.18f, 0.18f, 0.18f }, 0.6f, 0.08f, 0.05f }, { { 0.32f, 0.32f, 0.33f }, 0.6f, 0.15f, 0.10f } } },
        // krzemobrąz (Jan 2026-12-06): nowy prawie jak mosiądz, ściemniały żółto-pomarańczowy; osprzęt jak miedziany
        { { { { 0.88f, 0.72f, 0.38f }, 0.9f, 0.65f, 0.60f }, { { 0.62f, 0.41f, 0.15f }, 0.8f, 0.18f, 0.15f }, { { 0.13f, 0.10f, 0.06f }, 0.5f, 0.08f, 0.05f }, { { 0.40f, 0.44f, 0.30f }, 0.3f, 0.10f, 0.10f } },
          { { { 0.94f, 0.66f, 0.50f }, 0.85f, 0.55f, 0.50f }, { { 0.52f, 0.40f, 0.20f }, 0.8f, 0.15f, 0.15f }, { { 0.14f, 0.12f, 0.10f }, 0.5f, 0.08f, 0.05f }, { { 0.36f, 0.46f, 0.38f }, 0.4f, 0.10f, 0.10f } } } };
    bool loaded { false };
};
metal_table &
Metals() {
    static metal_table table;
    return table;
}

// numer słowa z tabeli; -1, gdy go w niej nie ma
int
word_index( std::map<std::string, int, std::less<>> const &Words, std::string const &Word ) {
    auto const found { Words.find( Word ) };
    return ( found != Words.end() ? found->second : -1 );
}

// jeden wiersz data/traction_materials.txt, już bez komentarza
void
read_metal( std::string const &Line, int const Linenumber ) {
    std::istringstream stream { Line };
    stream.imbue( std::locale::classic() );
    std::string metal;
    std::string part;
    std::string state;
    if( !( stream >> metal ) ) { return; } // pusty wiersz
    catenary_metal value {};
    stream >> part >> state >> value.color[ 0 ] >> value.color[ 1 ] >> value.color[ 2 ] >> value.metalness >> value.gloss >> value.reflection;
    static std::map<std::string, int, std::less<>> const metalindices { { "copper", 0 }, { "aluminium", 1 }, { "bronze", 2 } };
    static std::map<std::string, int, std::less<>> const partindices { { "wire", 0 }, { "fitting", 1 } };
    static std::map<std::string, int, std::less<>> const stateindices { { "new", 0 }, { "worn", 1 }, { "black", 2 }, { "tarnished", 3 } };
    auto const metalindex { word_index( metalindices, metal ) };
    auto const partindex { word_index( partindices, part ) };
    auto const stateindex { word_index( stateindices, state ) };
    if( stream.fail() || metalindex < 0 || partindex < 0 || stateindex < 0 ) {
        ErrorLog( std::format( "Bad file \"data/traction_materials.txt\" (line {}): expected <copper|aluminium|bronze> <wire|fitting> <new|worn|black|tarnished> and six numbers", Linenumber ) );
        return;
    }
    for( auto *number : { &value.color[ 0 ], &value.color[ 1 ], &value.color[ 2 ], &value.metalness, &value.gloss, &value.reflection } ) {
        *number = std::clamp( *number, 0.f, 1.f );
    }
    Metals().look[ metalindex ][ partindex ][ stateindex ] = value;
}

// czyta data/traction_materials.txt, o ile jest. wiersz: <copper|aluminium|bronze> <wire|fitting> <new|worn|black|tarnished> r g b metaliczność połysk odbicie
void
load_metals() {

    Metals().loaded = true;
    std::ifstream file { "data/traction_materials.txt" };
    if( !file ) { return; }
    std::string line;
    int linenumber { 0 };
    while( std::getline( file, line ) ) {
        ++linenumber;
        if( auto const comment { line.find( "//" ) }; comment != std::string::npos ) { line.erase( comment ); }
        read_metal( line, linenumber );
    }
}

} // namespace

namespace {

// stan z wpisu przęsła (nowa, przejściowa, czarna, zaśniedziała): bit 0 zaśniedziała, bit 1 przejściowa, bit 2 czarna; zaśniedziała ma
// pierwszeństwo, potem czarna
int
metal_state( TTraction const &Traction ) {
    if( ( Traction.DamageFlag & 1 ) != 0 ) { return 3; }
    if( ( Traction.DamageFlag & 4 ) != 0 ) { return 2; }
    return ( Traction.DamageFlag & 2 ) != 0 ? 1 : 0;
}

} // namespace

catenary_metal const &
catenary_bronze_metal( TTraction const &Traction ) {

    if( false == Metals().loaded ) { load_metals(); }
    return Metals().look[ 2 ][ 0 ][ metal_state( Traction ) ];
}

// wygląd przewodów albo osprzętu przęsła o podanym materiale i stanie z wpisu scenerii
catenary_metal const &
catenary_span_metal( TTraction const &Traction, bool const Fitting ) {

    if( false == Metals().loaded ) { load_metals(); }
    return Metals().look[ Traction.Material == 2 ? 1 : 0 ][ Fitting ? 1 : 0 ][ metal_state( Traction ) ];
}

namespace {

// naciąg z dopisku "tension" (daN): przęsło liczone z kopią typu
void
use_own_tension( catenary_span &Span, double const Messenger, double const Contact ) {
    if( false == ( Messenger > 0.0 || Contact > 0.0 ) ) { return; }
    Span.own = std::make_shared<catenary::network_definition>( *Span.definition );
    if( Messenger > 0.0 ) { Span.own->type.messenger_tension = 10.0 * Messenger; }
    if( Contact > 0.0 && Span.own->type.contact_tension > 0.0 ) { Span.own->type.contact_tension = 10.0 * Contact; }
    Span.definition = Span.own.get();
}

// część rozpiętości przedzielonej odciągami: wieszaki tablicy całej rozpiętości, które wypadają na tym przęśle
void
hang_pulled( catenary_span &Span, double const *Pull, double const Length ) {
    Span.pulled = true;
    Span.pull[ 0 ] = Pull[ 0 ];
    Span.pull[ 1 ] = Pull[ 1 ];
    auto const gaps { catenary::types().hanger_gaps( Span.definition->hanger_table, Pull[ 1 ] ) };
    std::vector<double> inside;
    double at { 0.0 };
    for( std::size_t k = 0; k + 1 < gaps.size(); ++k ) {
        at += gaps[ k ];
        auto const local { at - Pull[ 0 ] };
        if( local > 0.05 && local < Length - 0.05 ) { inside.push_back( local ); }
    }
    double previous { 0.0 };
    for( auto const position : inside ) { Span.hangergaps.push_back( position - previous ); previous = position; }
    Span.hangergaps.push_back( Length - previous );
}

} // namespace

// przypisuje przęsłu typ sieci z dopisku "type" i dobiera rozstaw wieszaków
void
catenary_span_assign( TTraction &Traction, std::string const &Symbol, double const Messenger, double const Contact, catenary_span_extras const &Extra ) {

    // przęsło wczytane od nowa (edytor, catenary_span_reload): bank brył przechodzi na nowy opis, bryły zrobią się od nowa
    solid_bank bank;
    if( Traction.m_catenaryspan ) {
        give_back_solid( *Traction.m_catenaryspan, true );
        bank = Traction.m_catenaryspan->solidbank;
    }
    Traction.m_catenaryspan.reset();
    if( Symbol.empty() ) {
        if( bank.handle != null_handle ) { SolidBanks().push_back( bank ); }
        return;
    }

    auto span { std::make_shared<catenary_span>() };
    span->symbol = Symbol;
    span->solidbank = bank;
    for( int end = 0; end < 2 && Extra.rope2 != nullptr && Extra.rope2set != nullptr; ++end ) {
        span->rope2set[ end ] = Extra.rope2set[ end ];
        span->rope2[ end ] = catenary::vec3 { Extra.rope2[ end ].x, Extra.rope2[ end ].y, Extra.rope2[ end ].z };
    }
    if( Extra.spread != nullptr ) { span->spread[ 0 ] = Extra.spread[ 0 ]; span->spread[ 1 ] = Extra.spread[ 1 ]; }
    Traction.m_catenaryspan = span;
    if( false == Global.CatenaryProcedural ) { return; }

    auto &registry { catenary::types() };
    if( !registry.on_error ) {
        registry.on_error = []( std::string const &Message ) { ErrorLog( Message ); };
    }
    span->definition = registry.find( Symbol );
    if( span->definition == nullptr ) { return; } // brak typu został już zgłoszony, przęsło rysuje się po staremu
    use_own_tension( *span, Messenger, Contact );
    // odstęp wieszaków 0 w scenerii oznacza odcinek bez wieszaków (do kotwienia albo urządzenia naprężającego):
    // rysowane są same liny i przewody w liczbie wg typu, a rozstaw wieszaków zostaje pusty
    if( Traction.iNumSections == 0 ) { return; }
    auto const length { std::hypot( Traction.SceneryPoint( 1 ).x - Traction.SceneryPoint( 0 ).x, Traction.SceneryPoint( 1 ).z - Traction.SceneryPoint( 0 ).z ) };
    if( Extra.pull != nullptr && Extra.pull[ 1 ] > length + 0.01 ) {
        hang_pulled( *span, Extra.pull, length );
        return;
    }
    span->hangergaps = registry.hanger_gaps( span->definition->hanger_table, length );
}

// wygląd liny stalowej: nowa - ocynk lekko zmatowiały (jak dotąd); przejściowa - szara, matowa; stara - ciemna z rudym nalotem;
// skrajna - zardzewiała (kolory NA OKO, użytkownik 2026-12-19: lina w urządzeniach nie starzała się przy sieci old / extreme)
catenary_metal const &
catenary_rope_metal( std::size_t const Look ) {
    static std::array<catenary_metal, kRopeLooks> const looks { {
        { { 0.56f, 0.57f, 0.58f }, 0.8f, 0.30f, 0.20f }, { { 0.46f, 0.46f, 0.45f }, 0.6f, 0.18f, 0.10f },
        { { 0.33f, 0.30f, 0.27f }, 0.35f, 0.10f, 0.04f }, { { 0.34f, 0.22f, 0.14f }, 0.15f, 0.06f, 0.02f } } };
    return looks[ std::min( Look, kRopeLooks - 1 ) ];
}

// wygląd lin AFL (aluminium na rdzeniu stalowym, zmatowiałe: szarość jaśniejsza i bardziej matowa niż ocynk)
catenary_metal const &
catenary_alu_metal( std::size_t const Bucket ) {
    static catenary_metal const alu { { 0.62f, 0.63f, 0.64f }, 0.7f, 0.25f, 0.15f };
    if( Bucket == 0 || Bucket >= kAluStates ) { return alu; }
    if( false == Metals().loaded ) { load_metals(); }
    // stan lin sekcji 0..3 (nowe, przejściowe, czarne, zaśniedziałe) -> stan drutów w tabeli (nowa, przejściowa, czarna, zaśniedziała)
    return Metals().look[ 1 ][ 0 ][ Bucket - 1 ];
}

// farba tablic numerowych (BN-69/9317-75: tło jaskrawożółte, cyfry czarne); połysk wg stanu słupa (użytkownik 2026-12-17: nowa
// błyszczy, na przejściowym matowa, na starych pośrodku - odmalowywana). Farba, nie metal: metaliczność zero
catenary_metal const &
catenary_paint_look( std::size_t const Bucket ) {
    static std::array<catenary_metal, kPaintLooks> const looks { {
        { { 0.95f, 0.78f, 0.02f }, 0.0f, 0.65f, 0.10f }, { { 0.90f, 0.74f, 0.04f }, 0.0f, 0.35f, 0.05f }, { { 0.86f, 0.71f, 0.06f }, 0.0f, 0.12f, 0.02f },
        { { 0.03f, 0.03f, 0.03f }, 0.0f, 0.65f, 0.10f }, { { 0.04f, 0.04f, 0.04f }, 0.0f, 0.35f, 0.05f }, { { 0.05f, 0.05f, 0.05f }, 0.0f, 0.12f, 0.02f } } };
    return looks[ std::min( Bucket, kPaintLooks - 1 ) ];
}

int
catenary_solid_material() {
    return SolidMaterial().handle;
}

// symbol typu sieci przypisany przęsłu; pusty gdy brak
std::string
catenary_span_symbol( TTraction const &Traction ) {
    return ( Traction.m_catenaryspan ? Traction.m_catenaryspan->symbol : std::string() );
}

int
catenary_span_code( TTraction const &Traction ) {
    auto const *type { definition( Traction ) };
    return ( type != nullptr ? type->type.code : -1 );
}

// odcinki przęsła policzone wg typu sieci; false gdy przęsło ma być narysowane po staremu
bool
catenary_span_lines( TTraction const &Traction, gfx::vertex_array &Vertices ) {

    if( definition( Traction ) == nullptr ) { return false; }
    catenary::span_geometry geometry;
    if( false == build( Traction, geometry ) ) { return false; }
    auto const &extra { Traction.m_catenaryspan->attached_lines };
    Vertices.reserve( Vertices.size() + 2 * geometry.elements.size() + extra.size() );
    for( auto const &element : geometry.elements ) {
        Vertices.emplace_back( vertex( Traction, element.from ) );
        Vertices.emplace_back( vertex( Traction, element.to ) );
    }
    // linki wysięgników (Cu 9811, stalowe 4490) z daleka, jak druty: odcinek od końca do końca
    for( std::size_t k = 0; k + 1 < extra.size(); k += 2 ) {
        Vertices.emplace_back( vertex( Traction, extra[ k ] ) );
        Vertices.emplace_back( vertex( Traction, extra[ k + 1 ] ) );
    }
    return true;
}

namespace {
// przewód jezdny profilowany przy tej odległości kamery; Now - czy jest taki teraz (wraca do sześciokąta dopiero z zapasem)
bool
profile_wanted( bool const Now, double const Distance ) {
    if( false == CatenarySettings.profiled_wire ) { return false; }
    auto const range { static_cast<double>( CatenarySettings.profile_range ) };
    return Now ? Distance <= range * 1.25 + 2.0 : Distance < range;
}

// uchwyt wieszaka na przewodzie jezdnym (5420 = BN-65/9317-11, Jan 2026-12-04: wykonanie 05 na każdy przewód); przewód wzdłuż X modelu
std::string const kWireClampModel { "siec_trakcyjna/components/5420-05.t3d" };

// uchwyt wieszaka na linie (KUCA 5440, Cu): wykonanie wg przekroju liny - 2 L25, 3 L35, 6 L95, 7 L120, 8 L150, 9 L185 (najbliższy)
std::string
rope_clamp_model( catenary::wire_data const &Rope ) {
    std::array<std::pair<double, int>, 6> constexpr variants { { { 25.0, 2 }, { 35.0, 3 }, { 95.0, 6 }, { 120.0, 7 }, { 150.0, 8 }, { 185.0, 9 } } };
    auto const area { Rope.area > 0.0 ? Rope.area * 1e6 : 120.0 };
    auto best { variants[ 0 ] };
    for( auto const &variant : variants ) {
        if( std::abs( variant.first - area ) < std::abs( best.first - area ) ) { best = variant; }
    }
    return std::format( "siec_trakcyjna/components/5440-0{}.t3d", best.second );
}

// zacisk linki Y na linie nośnej (KUCA 5520-16/17/18, CuNi2Si; Jan 2026-12-04): wykonanie wg liny nośnej - L25-95, L25-120, L25-150.
// Model: lina nośna wzdłuż X modelu od zera do "wire_1", linka Y pod nią od "y_start" do "y_end" (+X - w stronę podwieszenia).
// Starsza sieć (Old: przęsło czarne albo zaśniedziałe; Jan 2026-12-05): dawne zaciski 5520-6/7/8 z kart 23-0587 / 0588, linka Y w nich
// od "wire_2_start" do "wire_2_end" (wykonania po liny jak w KUCA - ZAŁOŻENIE)
std::string
y_clamp_model( catenary::wire_data const &Rope, bool const Old ) {
    auto const area { Rope.area > 0.0 ? Rope.area * 1e6 : 120.0 };
    int variant { 2 };
    if( area <= 95.0 + 1e-6 ) { variant = 0; }
    else if( area <= 120.0 + 1e-6 ) { variant = 1; }
    std::array<char const *, 3> const fresh { "5520-16", "5520-17", "5520-18" };
    std::array<char const *, 3> const older { "5520-06", "5520-07", "5520-08" };
    return std::string( "siec_trakcyjna/components/" ) + ( Old ? older : fresh )[ variant ] + ".t3d";
}

// uchwyt odległościowy przewodów jezdnych (5310 = BN-79/9317-21): przewody wzdłuż X modelu, "wire_1" / "wire_2" po bokach (rozstaw 8 cm
// z modelu), zero w połowie między nimi w osi przewodów
std::string const kSpacerModel { "siec_trakcyjna/components/5310-01.t3d" };
std::string const kThimbleModel { "siec_trakcyjna/components/6301-01.t3d" };
std::string const kCrimpModel { "siec_trakcyjna/components/6311-01.t3d" };
// zacisk łączący dwie liny nośne (5430, wykonanie 07 - L120): zero w osi górnej liny, "wire" - oś dolnej (5 cm niżej); lina wzdłuż X
// modelu (Jan 2026-12-27: z Y stał obrócony o 90°)
std::string const kLinkClampModel { "siec_trakcyjna/components/5430-07.t3d" };
// zacisk w miejscu, gdzie dolna lina nośna odchodzi od górnej i idzie w Y: uchwyt równoległy dwóch lin 5500 (karta 23-5500; karty Y dla
// dwóch lin nie ma, Jan 2026-12-27: tego uchwytu nic innego nie używa), wykonanie 06 - L95, 07 - L120. Zero w osi górnej liny,
// "wire_2_start" - oś dolnej (3 cm niżej), liny wzdłuż X modelu przez całą jego długość
std::string
rope_pair_model( catenary::wire_data const &Rope ) {
    auto const thin { Rope.area > 0.0 && Rope.area * 1e6 <= 100.0 };
    return std::string( "siec_trakcyjna/components/" ) + ( thin ? "5500-06" : "5500-07" ) + ".t3d";
}
// zacisk ogranicznika na skrzyżowaniu (5380 = BN-68/9317-43, karta 0561): zero w osi dolnego przewodu, "wire" - oś odcinka
// przewodu nad nim; przewód wzdłuż X modelu
std::string const kLimiterClampModel { "siec_trakcyjna/components/5380-01.t3d" };

// miejsce części, której przewód biegnie wzdłuż X modelu (5520, 5310, 5380): "wzdłuż" części = góra × kierunek przewodu Toward, wtedy
// X modelu wypada w Toward
catenary_fitting_place
place_along_x( glm::dvec3 const &Position, glm::dvec3 const &Toward ) {
    return { Position, glm::cross( glm::dvec3 { 0.0, 1.0, 0.0 }, glm::dvec3 { Toward.x, 0.0, Toward.z } ) };
}

double constexpr kCrimpGap { 0.015 };       // m - od czubka wkładki do złączki
double constexpr kCrimpLength { 0.020 };    // m - złączka 6311 w modelu
double constexpr kThimbleTail { 0.06 };     // m - kutasik za złączką

} // namespace

double
catenary_crimp_at( double const Tip ) { return Tip + kCrimpGap + 0.5 * kCrimpLength; }

std::vector<glm::dvec3>
catenary_thimble_path( glm::dvec3 const &Eye, glm::dvec3 const &Into, glm::dvec3 const &Side, double const Rope, double const Tip, double const Bend ) {
    auto const back { Into * -1.0 };
    auto const at = [ &Eye, &Side, &back ]( double const A, double const B ) { return Eye + Side * A + back * B; };
    auto const strand { Rope * 1.05 };
    auto const crimp { catenary_crimp_at( Tip ) };
    // styczne od czubka (+-strand, -Tip) do okręgu Bend wokół ucha: po prawej kąt alpha + acos( Bend / rho ), po lewej lustro
    auto const rho { std::hypot( strand, Tip ) };
    auto const alpha { std::atan2( -Tip, strand ) };
    auto const right { alpha + std::acos( std::min( 1.0, Bend / rho ) ) };
    auto const left { std::numbers::pi - right };
    std::vector<glm::dvec3> points;
    points.push_back( at( -strand, -( crimp + 0.5 * kCrimpLength + kThimbleTail ) ) );
    points.push_back( at( -strand, -Tip ) );
    int constexpr steps { 10 };
    for( int step = 0; step <= steps; ++step ) {
        auto const angle { left + ( right - left ) * step / steps };
        points.push_back( at( Bend * std::cos( angle ), Bend * std::sin( angle ) ) );
    }
    points.push_back( at( strand, -Tip ) );
    points.push_back( at( strand, -( crimp + 0.5 * kCrimpLength + 0.005 ) ) );
    points.push_back( at( 0.0, -( crimp + 0.5 * kCrimpLength + 0.06 ) ) );
    return points;
}

namespace {

// części jednego modelu w przęśle
struct fitting_batch {
    std::string model;
    std::vector<catenary_fitting_place> places;
};

// punkt w układzie części (x w poprzek = góra × wzdłuż, y w górę, z wzdłuż) w miejscu Place
glm::dvec3
fitting_point( catenary_fitting_place const &Place, glm::dvec3 const &Local ) {
    auto const up { glm::normalize( Place.up ) };
    auto along { Place.along - up * glm::dot( Place.along, up ) };
    if( glm::length( along ) < 1e-9 ) { return Place.position; }
    along = glm::normalize( along );
    auto const across { glm::cross( up, along ) };
    return Place.position + across * Local.x + up * Local.y + along * Local.z;
}

bool
same_point( catenary::vec3 const &A, glm::dvec3 const &B ) {
    return std::abs( A.x - B.x ) < 1e-6 && std::abs( A.y - B.y ) < 1e-6 && std::abs( A.z - B.z ) < 1e-6;
}

// stan zbierania części z modeli w jednym przęśle
struct hanger_eye {
    glm::dvec3 at;      // środek otworu ucha uchwytu wieszaka
    glm::dvec3 along;   // kierunek przewodu / liny w uchwycie
};

struct clamp_taking {
    catenary::span_geometry &geometry;
    catenary::network_definition const &definition;
    bool old { false };     // starsza sieć: dawne zaciski linki Y
    std::vector<fitting_batch> batches;
    std::map<std::string, glm::dvec3, std::less<>> points;
    std::vector<hanger_eye> eyes {};

    bool point( std::string const &Model, std::string const &Name, glm::dvec3 &Point ) {
        auto const key { Model + "|" + Name };
        if( auto const found { points.find( key ) }; found != points.end() ) { Point = found->second; return true; }
        if( false == CatenaryFittings.point( Model, Name, Point ) ) { return false; }
        points.try_emplace( key, Point );
        return true;
    }
    void add( std::string const &Model, catenary_fitting_place const &Place ) {
        auto batch { std::ranges::find_if( batches, [ &Model ]( fitting_batch const &Batch ) { return Batch.model == Model; } ) };
        if( batch == batches.end() ) { batch = batches.insert( batches.end(), fitting_batch { Model, {} } ); }
        batch->places.push_back( Place );
    }
    // koniec elementu Kind w punkcie Position (To - koniec "to", inaczej "from") przeniesiony do At
    void move_end( catenary::element_kind const Kind, glm::dvec3 const &Position, bool const To, glm::dvec3 const &At ) {
        for( auto &element : geometry.elements ) {
            if( element.kind != Kind ) { continue; }
            auto &end { To ? element.to : element.from };
            if( false == same_point( end, Position ) ) { continue; }
            end = catenary::vec3 { At.x, At.y, At.z };
            return;
        }
    }
    // linka Y przy zacisku 5520 (Jan 2026-12-04: przesunięty sam koniec łamał linkę, gdy ostatni odcinek był krótszy niż zacisk): punkty
    // linki bliżej zacisku niż jego "y_end" (w kierunku podwieszenia Toward, do 1 m od zacisku) wypadają, odcinek, który przez tę granicę
    // przechodzi, kończy się w "y_end"
    void trim_y( glm::dvec3 const &Clamp, glm::dvec3 const &Toward, glm::dvec3 const &End ) {
        glm::dvec3 way { Toward.x, 0.0, Toward.z };
        if( glm::length( way ) < 1e-9 ) { return; }
        way = glm::normalize( way );
        auto const limit { glm::dot( End - Clamp, way ) };
        auto const inside = [ &Clamp, &way, limit ]( catenary::vec3 const &P ) {
            glm::dvec3 const d { P.x - Clamp.x, 0.0, P.z - Clamp.z };
            return glm::length( d ) < 1.0 && glm::dot( d, way ) < limit - 1e-6;
        };
        catenary::vec3 const end { End.x, End.y, End.z };
        std::erase_if( geometry.elements, [ &inside ]( catenary::span_element const &Element ) {
            return Element.kind == catenary::element_kind::y_rope && inside( Element.from ) && inside( Element.to ); } );
        for( auto &element : geometry.elements ) {
            if( element.kind != catenary::element_kind::y_rope ) { continue; }
            if( inside( element.to ) ) { element.to = end; }
            else if( inside( element.from ) ) { element.from = end; }
        }
    }
    // wieszak kończy się przy tym punkcie linki Y
    bool near_hanger( catenary::vec3 const &P ) const {
        return std::ranges::any_of( geometry.elements, [ &P ]( catenary::span_element const &Element ) {
            if( Element.kind != catenary::element_kind::hanger ) { return false; }
            auto const close = [ &P ]( catenary::vec3 const &Q ) { return std::hypot( Q.x - P.x, Q.z - P.z ) < 0.1 && std::abs( Q.y - P.y ) < 0.15; };
            return close( Element.from ) || close( Element.to ); } );
    }
    // odcinki linki Y od zacisku do pierwszego wieszaka na niej
    struct y_chain {
        std::vector<std::size_t> elements;   // w kolejności od zacisku
        glm::dvec3 target;                   // drugi koniec ostatniego z nich
        bool towardclamp { false };          // linka biegnie w stronę zacisku (koniec "to" w End)
        bool found { false };
    };
    // następny odcinek linki Y z końcem w punkcie At; liczba elementów, gdy nie ma
    std::size_t next_y( std::vector<std::size_t> const &Chain, glm::dvec3 const &At ) const {
        for( std::size_t index = 0; index < geometry.elements.size(); ++index ) {
            auto const &element { geometry.elements[ index ] };
            if( element.kind != catenary::element_kind::y_rope || std::ranges::find( Chain, index ) != Chain.end() ) { continue; }
            if( same_point( element.from, At ) || same_point( element.to, At ) ) { return index; }
        }
        return geometry.elements.size();
    }
    y_chain y_chain_from( glm::dvec3 const &End ) const {
        y_chain chain;
        chain.target = End;
        auto next { next_y( chain.elements, chain.target ) };
        while( next != geometry.elements.size() ) {
            auto const &element { geometry.elements[ next ] };
            auto const tofirst { same_point( element.from, chain.target ) };
            if( chain.elements.empty() ) { chain.towardclamp = false == tofirst; }
            auto const other { tofirst ? element.to : element.from };
            glm::dvec3 const point { other.x, other.y, other.z };
            auto const reach { std::hypot( point.x - End.x, point.z - End.z ) };
            if( reach > 4.0 ) { return chain; }
            chain.elements.push_back( next );
            chain.target = point;
            chain.found = ( reach > 0.3 && near_hanger( other ) ) || reach > 1.5;
            next = chain.found || chain.elements.size() >= 64 ? geometry.elements.size() : next_y( chain.elements, chain.target );
        }
        return chain;
    }
    // linka Y wychodzi z zacisku pod jego kątem (Jan 2026-12-04, 01:22: szła w górę i łamała się w dół do pierwszego wieszaka): odcinki od
    // końca End do pierwszego wieszaka na lince (najwyżej 4 m; bez wieszaka - pierwszy punkt dalej niż 1,5 m) zastąpione prostą do
    // wieszaka z łagodnym wyjściem z kierunku Exit (y_start -> y_end zacisku)
    void bend_y( glm::dvec3 const &End, glm::dvec3 const &Exit ) {
        using catenary::element_kind;
        auto chain { y_chain_from( End ) };
        if( false == chain.found || glm::length( Exit ) < 1e-9 ) { return; }
        auto const target { chain.target };
        auto const chord { glm::length( target - End ) };
        // linka między zaciskiem a wieszakiem nic nie niesie - prosta; tylko przy zacisku łagodnie przechodzi z jego kierunku w prostą
        // (łuk Béziera End -> Q -> R, Q na kierunku zacisku, R na prostej Q -> wieszak)
        auto const bend { std::min( 0.25, chord / 3.0 ) };
        auto const q { End + glm::normalize( Exit ) * bend };
        auto const r { q + glm::normalize( target - q ) * bend };
        std::ranges::sort( chain.elements, std::greater<>() );
        for( auto const index : chain.elements ) { geometry.elements.erase( geometry.elements.begin() + static_cast<std::ptrdiff_t>( index ) ); }
        std::vector<glm::dvec3> curve;
        int constexpr steps { 6 };
        for( int step = 0; step <= steps; ++step ) {
            auto const t { static_cast<double>( step ) / steps };
            auto const u { 1.0 - t };
            curve.push_back( End * ( u * u ) + q * ( 2.0 * u * t ) + r * ( t * t ) );
        }
        curve.push_back( target );
        for( std::size_t index = 1; index < curve.size(); ++index ) {
            catenary::vec3 const from { curve[ index - 1 ].x, curve[ index - 1 ].y, curve[ index - 1 ].z };
            catenary::vec3 const to { curve[ index ].x, curve[ index ].y, curve[ index ].z };
            // kierunek odcinków jak przed zmianą
            if( chain.towardclamp ) { geometry.elements.emplace_back( to, from, element_kind::y_rope ); }
            else { geometry.elements.emplace_back( from, to, element_kind::y_rope ); }
        }
    }
    // uchwyt wieszaka (5420 na przewodzie, 5440 na linie): wieszak kończy się w uchu
    bool hanger_clamp( catenary::span_fitting const &Fitting ) {
        auto const wire { Fitting.kind == catenary::fitting_kind::wire_clamp };
        auto const &rope { Fitting.on_y ? definition.y_wire : definition.messenger_wire };
        auto const model { wire ? kWireClampModel : rope_clamp_model( rope ) };
        glm::dvec3 eye;
        if( false == point( model, "eye", eye ) ) { return false; }
        // przewód / lina wzdłuż X modelu (Jan 2026-12-04: z Y stały obrócone o 90°)
        auto const place { place_along_x( glm::dvec3 { Fitting.position.x, Fitting.position.y, Fitting.position.z }, glm::dvec3 { Fitting.along.x, Fitting.along.y, Fitting.along.z } ) };
        add( model, place );
        auto const at { fitting_point( place, eye ) };
        move_end( catenary::element_kind::hanger, place.position, wire, at );
        eyes.emplace_back( at, glm::dvec3 { Fitting.along.x, Fitting.along.y, Fitting.along.z } );
        return true;
    }
    // kausze wieszaków (Jan 2026-12-04, "co z chomątówkami dla przęseł i wieszaków"): wieszak między dwoma uchami uchwytów obiega na
    // każdym końcu kauszę 6301-01 założoną na pręt ucha (kausza w płaszczyźnie przewodu i wieszaka, sworzeń w poprzek przewodu), przechodzi przez złączkę 6311 i kończy się kutasikiem. Środek kauszy w pręcie ucha: kEyeBar od środka otworu
    // w stronę wieszaka (ZAŁOŻENIE, z wymiarów ucha w modelach)
    void hanger_thimbles() {
        using catenary::element_kind;
        double constexpr eyebar { 0.0055 };
        double constexpr rope { 0.00205 };      // linka wieszaka 10 mm2 (ok. 4,1 mm)
        auto const tip { kCatenaryThimbleSmallTip };
        auto const bend { kCatenaryThimbleSmallBend };
        auto const eye_at = [ this ]( catenary::vec3 const &P, glm::dvec3 &Along ) {
            auto const found { std::ranges::find_if( eyes, [ &P ]( hanger_eye const &Eye ) { return same_point( P, Eye.at ); } ) };
            if( found == eyes.end() ) { return false; }
            Along = found->along;
            return true;
        };
        std::vector<catenary::span_element> dressed;
        std::erase_if( geometry.elements, [ this, &eye_at, &dressed, &tip, &bend ]( catenary::span_element const &Element ) {
            if( Element.kind != element_kind::hanger ) { return false; }
            glm::dvec3 alongfrom;
            glm::dvec3 alongto;
            if( false == eye_at( Element.from, alongfrom ) || false == eye_at( Element.to, alongto ) ) { return false; }
            glm::dvec3 const from { Element.from.x, Element.from.y, Element.from.z };
            glm::dvec3 const to { Element.to.x, Element.to.y, Element.to.z };
            auto const length { glm::length( to - from ) };
            if( length < 2.0 * ( catenary_crimp_at( tip ) + 0.07 ) + 0.05 ) { return false; }
            auto const into { ( to - from ) / length };
            auto const end = [ & ]( glm::dvec3 const &Eye, glm::dvec3 const &Into, glm::dvec3 const &Along ) {
                // wkładka w płaszczyźnie przewodu i wieszaka, sworzeń w poprzek przewodu (Jan 2026-12-04: były obrócone o 90°)
                auto const side { glm::normalize( Along - Into * glm::dot( Along, Into ) ) };
                auto const pin { glm::normalize( glm::cross( side, Into ) ) };
                auto const center { Eye + Into * eyebar };
                add( kThimbleModel, catenary_fitting_place { center, pin, Into * -1.0 } );
                add( kCrimpModel, catenary_fitting_place { center + Into * catenary_crimp_at( tip ), pin, Into * -1.0 } );
                return catenary_thimble_path( center, Into, side, rope, tip, bend );
            };
            auto path { end( from, into, alongfrom ) };
            auto const other { end( to, into * -1.0, alongto ) };
            path.insert( path.end(), other.rbegin(), other.rend() );
            for( std::size_t index = 1; index < path.size(); ++index ) {
                dressed.emplace_back( catenary::vec3 { path[ index - 1 ].x, path[ index - 1 ].y, path[ index - 1 ].z },
                    catenary::vec3 { path[ index ].x, path[ index ].y, path[ index ].z }, element_kind::hanger );
            }
            return true; } );
        geometry.elements.insert( geometry.elements.end(), dressed.begin(), dressed.end() );
    }
    // model zacisku linki Y z miejscami, w których linka z niego wychodzi
    struct y_clamp_part {
        std::string model;
        glm::dvec3 yend;
        glm::dvec3 ystart;
        bool flip { false };    // model obrócony: wyjście linki leży przy jego zerze
    };
    // dawny zacisk z punktami "wire_2_start" / "wire_2_end" (model obrócony o 180° względem nowych): linka Y wychodzi z niższego
    // końca otworu - ten w stronę podwieszenia (model obrócony, gdy leży przy zerze)
    bool old_y_clamp( y_clamp_part &Part ) {
        glm::dvec3 a;
        glm::dvec3 b;
        if( false == point( Part.model, "wire_2_start", a ) || false == point( Part.model, "wire_2_end", b ) || false == ( glm::length( a - b ) > 1e-6 ) ) { return false; }
        Part.yend = a.y < b.y ? a : b;
        Part.ystart = a.y < b.y ? b : a;
        Part.flip = glm::dot( Part.yend - Part.ystart, glm::dvec3 { -1.0, 0.0, 0.0 } ) < 0.0;   // X modelu (silnik: -x)
        return true;
    }
    bool find_y_clamp( y_clamp_part &Part ) {
        Part.model = y_clamp_model( definition.messenger_wire, old );
        // dawny zacisk opisany jak nowe ("y_start" / "y_end", Jan 2026-12-06 przerabia modele) - jak nowe
        auto const described { old && point( Part.model, "y_end", Part.yend ) };
        if( old && false == described && false == old_y_clamp( Part ) ) { Part.model = y_clamp_model( definition.messenger_wire, false ); }
        if( described || Part.model == y_clamp_model( definition.messenger_wire, false ) ) {
            if( false == point( Part.model, "y_end", Part.yend ) ) { return false; }
            if( false == point( Part.model, "y_start", Part.ystart ) ) { Part.ystart = Part.yend; }
        }
        return true;
    }
    // przy którym końcu przęsła jest zacisk: linka Y kończy się w nim ("to") - przy początku, zaczyna ("from") - przy końcu
    bool y_ends_at( glm::dvec3 const &Position ) const {
        return std::ranges::any_of( geometry.elements, [ &Position ]( catenary::span_element const &Element ) {
            return Element.kind == catenary::element_kind::y_rope && same_point( Element.to, Position ); } );
    }
    // uchwyt 5500 na obu linach, od miejsca odejścia dolnej w głąb przęsła (tam liny idą obok siebie). Stoi poziomo, więc na wysokości
    // lin w połowie swojej długości
    bool lower_rope_clamp( catenary::span_fitting const &Fitting ) {
        auto const model { rope_pair_model( definition.messenger_wire ) };
        glm::dvec3 lower;
        glm::dvec3 end;
        if( false == point( model, "wire_2_start", lower ) || false == point( model, "wire_1_end", end ) ) { return false; }
        glm::dvec3 const position { Fitting.position.x, Fitting.position.y, Fitting.position.z };
        glm::dvec3 const along { Fitting.along.x, 0.0, Fitting.along.z };
        auto const atstart { y_ends_at( position ) };
        // spadek dolnej liny od zacisku w głąb przęsła
        auto slope { 0.0 };
        for( auto const &element : geometry.elements ) {
            if( element.kind != catenary::element_kind::messenger || false == same_point( atstart ? element.from : element.to, position ) ) { continue; }
            auto const &next { atstart ? element.to : element.from };
            if( auto const run { std::hypot( next.x - position.x, next.z - position.z ) }; run > 1e-6 ) { slope = ( next.y - position.y ) / run; }
        }
        glm::dvec3 const up { 0.0, 0.5 * ( definition.type.y_junction_drop - lower.y ) + 0.5 * slope * glm::length( end ), 0.0 };
        add( model, place_along_x( position + up, atstart ? along : along * -1.0 ) );
        return true;
    }
    // zacisk linki Y (5520): +X modelu w stronę podwieszenia (przy początku przęsła -along, przy końcu +along); linka Y od podwieszenia
    // kończy się w "y_end". Przy dwóch linach nośnych linka Y przechodzi w dolną linę, więc jest tu uchwyt obu lin (5500)
    bool y_clamp( catenary::span_fitting const &Fitting ) {
        if( definition.type.messenger_count > 1 ) { return lower_rope_clamp( Fitting ); }
        y_clamp_part part;
        if( false == find_y_clamp( part ) ) { return false; }
        glm::dvec3 const position { Fitting.position.x, Fitting.position.y, Fitting.position.z };
        glm::dvec3 const along { Fitting.along.x, 0.0, Fitting.along.z };
        auto const toward { y_ends_at( position ) ? along * -1.0 : along };
        // X modelu (silnik: -x) w stronę podwieszenia: "wzdłuż" części = góra × kierunek do podwieszenia
        // dawny zacisk z wyjściem linki przy zerze - X od podwieszenia
        auto const place { place_along_x( position, part.flip ? toward * -1.0 : toward ) };
        add( part.model, place );
        auto const exit { fitting_point( place, part.yend ) };
        trim_y( position, toward, exit );
        // kierunek wyjścia z zacisku; bez "y_start" (albo w tym samym miejscu) - poziomo w stronę podwieszenia
        auto direction { exit - fitting_point( place, part.ystart ) };
        if( glm::length( direction ) < 1e-6 ) { direction = toward; }
        bend_y( exit, direction );
        return true;
    }
    // uchwyt odległościowy (5310): w miejscu bryły zastępczej (w połowie między przewodami)
    bool spacer( catenary::span_fitting const &Fitting ) {
        if( glm::dvec3 side; false == point( kSpacerModel, "wire_1", side ) ) { return false; }
        add( kSpacerModel, place_along_x( glm::dvec3 { Fitting.position.x, Fitting.position.y, Fitting.position.z }, glm::dvec3 { Fitting.along.x, Fitting.along.y, Fitting.along.z } ) );
        return true;
    }
    // zacisk łączący dwie liny (5430): zero w osi górnej liny (bryła zastępcza była w połowie między linami); łącznik między linami
    // w tym miejscu znika - zacisk go zastępuje
    bool link_clamp( catenary::span_fitting const &Fitting ) {
        auto const stack { definition.type.messenger_stack };
        if( glm::dvec3 lower; false == point( kLinkClampModel, "wire", lower ) ) { return false; }
        glm::dvec3 const top { Fitting.position.x, Fitting.position.y + 0.5 * stack, Fitting.position.z };
        // obok uchwytu wieszaka (5440), nie w nim: 5430 ma 3,5 cm długości, 5440 2,4 cm (ZAŁOŻENIE, Jan 2026-12-27)
        double constexpr aside { 0.04 };
        glm::dvec3 const along { Fitting.along.x, Fitting.along.y, Fitting.along.z };
        add( kLinkClampModel, place_along_x( top + aside * along, along ) );
        std::erase_if( geometry.elements, [ &top, stack ]( catenary::span_element const &Element ) {
            return Element.kind == catenary::element_kind::link && same_point( Element.to, top ) && std::abs( Element.to.y - Element.from.y - stack ) < 1e-6; } );
        return true;
    }
};

// części, które rysują modele (Jan 2026-12-04): uchwyty wieszaków na przewodzie 5420, na linie nośnej i lince Y 5440 wg przekroju,
// zaciski linki Y 5520 wg liny nośnej. Zdjęte z brył zastępczych przęsła; końce wieszaków i linek Y przeniesione do punktów części.
// Część, której modelu nie ma, zostaje bryłą zastępczą
std::vector<fitting_batch>
take_clamps( catenary::span_geometry &Geometry, catenary::network_definition const &Definition, bool const Old ) {
    clamp_taking taking { Geometry, Definition, Old, {}, {}, {} };
    if( CatenaryFittings.point == nullptr ) { return {}; }
    std::vector<bool> taken( Geometry.fittings.size(), false );
    for( std::size_t k = 0; k < Geometry.fittings.size(); ++k ) {
        auto const &fitting { Geometry.fittings[ k ] };
        using enum catenary::fitting_kind;
        switch( fitting.kind ) {
            case wire_clamp:
            case rope_clamp: { taken[ k ] = taking.hanger_clamp( fitting ); break; }
            case y_clamp: { taken[ k ] = taking.y_clamp( fitting ); break; }
            case spacer: { taken[ k ] = taking.spacer( fitting ); break; }
            case link_clamp: { taken[ k ] = taking.link_clamp( fitting ); break; }
            default: { break; }
        }
    }
    taking.hanger_thimbles();
    std::size_t index { 0 };
    std::erase_if( Geometry.fittings, [ &taken, &index ]( catenary::span_fitting const & ) { return taken[ index++ ]; } );
    return taking.batches;
}

// LOD osprzętu z modeli przy tej odległości kamery od przęsła (Jan 2026-12-04; drobnica: LOD0-3), z zapasem 2 m przy zmianie, żeby
// bryły nie składały się od nowa na granicy; Now - obecny (-1 - żaden)
int
fitting_lod( int const Now, double const Distance ) {
    std::array<double, 3> constexpr limits { 12.0, 30.0, 70.0 };
    auto lod { 0 };
    while( lod < 3 && Distance >= limits[ static_cast<std::size_t>( lod ) ] ) { ++lod; }
    if( Now < 0 || Now == lod ) { return lod; }
    // zostaje przy obecnym, dopóki odległość jest w jego przedziale poszerzonym o 2 m
    auto const low { Now == 0 ? 0.0 : limits[ static_cast<std::size_t>( Now - 1 ) ] - 2.0 };
    auto const high { Now == 3 ? 1e9 : limits[ static_cast<std::size_t>( Now ) ] + 2.0 };
    return ( Distance >= low && Distance < high ) ? Now : lod;
}

// wytarcie przewodu jezdnego od pantografów wg stanu przęsła (ZAŁOŻENIE, na oko): czarne (dużo jeżdżone) 2,5 mm, przejściowe 1,2 mm,
// zaśniedziałe (mało jeżdżone) 0,6 mm, nowe 0,3 mm (świeży pasek po pierwszych przejazdach)
double
contact_wear( TTraction const &Traction ) {
    // zaśniedziała ma pierwszeństwo jak w catenary_span_metal (patyna - tam pantografy nie jeżdżą)
    if( ( Traction.DamageFlag & 1 ) != 0 ) { return 0.0006; }
    if( ( Traction.DamageFlag & 4 ) != 0 ) { return 0.0025; }
    if( ( Traction.DamageFlag & 2 ) != 0 ) { return 0.0012; }
    return 0.0003;
}

// odległość kamery od przęsła, po uwzględnieniu przybliżenia
double
camera_distance( TTraction const &Traction, glm::dvec3 const &Camera ) {
    // odległość kamery od odcinka łączącego końce przewodu jezdnego
    auto const axis { Traction.pPoint2 - Traction.pPoint1 };
    auto const lengthsquared { glm::dot( axis, axis ) };
    auto const t { lengthsquared > 0.0 ? std::clamp( glm::dot( Camera - Traction.pPoint1, axis ) / lengthsquared, 0.0, 1.0 ) : 0.0 };
    // przybliżenie kamery i rozdzielczość skracają odległość tak samo, jak przy doborze szczegółowości reszty scenerii
    return
        glm::length( Camera - ( Traction.pPoint1 + axis * t ) )
        / ( std::max( 0.01, static_cast<double>( Global.ZoomFactor ) ) * std::sqrt( std::max( 0.01, static_cast<double>( Global.fDistanceFactor ) ) ) );
}

// lina nośna stalowa: osobno, w grupie lin stalowych (bryły dołączone); krzemobrązowa w swojej
void
build_messenger( catenary::network_definition const &Definition, catenary::contact_profile const &Profile, catenary::span_geometry &Geometry,
    std::vector<catenary::solid_vertex> &Steel, std::vector<catenary::solid_vertex> &Bronze ) {
    auto const metal { Definition.messenger_metal };
    if( metal == catenary::rope_metal::copper ) { return; }
    auto const is_messenger = []( auto const &Element ) { return Element.kind == catenary::element_kind::messenger; };
    catenary::span_geometry messenger;
    std::ranges::copy_if( Geometry.elements, std::back_inserter( messenger.elements ), is_messenger );
    std::erase_if( Geometry.elements, is_messenger );
    std::vector<catenary::solid_vertex> none;
    catenary::build_solid( Definition, messenger, metal == catenary::rope_metal::steel ? Steel : Bronze, none, Profile );
}

// ogranicznik na skrzyżowaniu nad rozjazdem (33-0561): przewody dwóch łańcuchów krzyżują się w planie bliżej niż 3 cm w pionie.
// Które przęsło jest dolne (szlakowe - ogranicznik na nim), decyduje raz cały odcinek obu łańcuchów wokół skrzyżowania (to przęsło
// z sąsiednimi i przęsła drugiego łańcucha z sąsiednimi): suma różnic wysokości we wszystkich przejściach - nie każde przejście
// osobno, bo przewód rozjazdowy w "V" (przechodzi nad szlakowymi i po chwili wraca, użytkownik 2026-11-16) w jednym przejściu
// wypadał niżej i ogranicznik przeskakiwał na niego. Przejścia na tym samym dolnym przewodzie - jeden ogranicznik od pierwszego do
// ostatniego; rysuje go przęsło, w którym leży jego środek (ogranicznik może sięgać przez koniec przęsła)
class crossing_limiters {
public:
    crossing_limiters( TTraction &Traction, catenary::span_geometry const &Geometry, catenary::contact_profile const &Profile, int const Lod,
        std::vector<catenary::solid_vertex> &Wires, std::vector<catenary::solid_vertex> &Fittings, std::vector<fitting_batch> &Clamps )
        : traction( Traction ), geometry( Geometry ), profile( Profile ), lod( Lod ), radius( 0.5 * catenary::wire_diameter( definition( Traction )->contact_wire ) ),
          wires( Wires ), fittings( Fittings ), clamps( Clamps ) {}

    void place() {
        add_mine( &traction );
        add_mine( traction.hvNext[ 0 ] );
        add_mine( traction.hvNext[ 1 ] );
        find_others();
        // podział na ciągłe odcinki (przęsła połączone końcami) - każdy odcinek drugiego łańcucha osobno
        std::vector<bool> used( others.size(), false );
        for( std::size_t start = 0; start < others.size(); ++start ) {
            if( used[ start ] ) { continue; }
            place_over( connected( start, used ) );
        }
    }

private:
    // przęsło tego łańcucha z jego geometrią
    void add_mine( TTraction *Span ) {
        if( Span == nullptr || definition( *Span ) == nullptr || is_mine( Span ) ) { return; }
        catenary::span_geometry built;
        if( Span == &traction ) { built = geometry; }
        else if( false == build( *Span, built ) ) { return; }
        mine.emplace_back( Span, std::move( built ) );
    }
    bool is_mine( TTraction const *Span ) const { return std::ranges::any_of(mine, [ Span ]( auto const &M ) { return M.first == Span; } ); }
    void add_other( TTraction *Span ) {
        if( Span == nullptr || is_mine( Span ) || definition( *Span ) == nullptr ) { return; }
        if( std::ranges::find(others, Span ) == others.end() ) { others.push_back( Span ); }
    }
    // przęsła innych łańcuchów przy tym odcinku, z sąsiednimi
    void find_others() {
        for( auto const &[ ownspan, ownshape ] : mine ) {
            for( auto *other : catenary_crossing_hook()( *ownspan ) ) {
                add_other( other );
                if( other != nullptr ) { add_other( other->hvNext[ 0 ] ); add_other( other->hvNext[ 1 ] ); }
            }
        }
    }
    static bool joined( TTraction const *a, TTraction const *b ) { return a->hvNext[ 0 ] == b || a->hvNext[ 1 ] == b || b->hvNext[ 0 ] == a || b->hvNext[ 1 ] == a; }
    // numery przęseł połączonych z Start, które nie należą jeszcze do żadnego odcinka
    std::vector<std::size_t> connected( std::size_t const Start, std::vector<bool> &Used ) const {
        std::vector part { Start };
        Used[ Start ] = true;
        std::size_t k { 0 };
        while( k < part.size() ) { // grows as it goes
            for( std::size_t j = 0; j < others.size(); ++j ) {
                if( Used[ j ] || false == joined( others[ part[ k ] ], others[ j ] ) ) { continue; }
                Used[ j ] = true;
                part.push_back( j );
            }
            ++k;
        }
        return part;
    }
    // ograniczniki na przejściach z jednym odcinkiem drugiego łańcucha
    void place_over( std::vector<std::size_t> const &Part ) {
        std::vector<catenary::crossing_raw> points;
        std::vector<TTraction const *> owners;
        for( auto const index : Part ) {
            catenary::span_geometry othergeometry;
            if( false == build( *others[ index ], othergeometry ) ) { continue; }
            for( auto const &[ ownspan, ownshape ] : mine ) {
                catenary::crossing_points( ownshape, othergeometry, catenary::kCrossingLimiterGap, points );
                owners.resize( points.size(), ownspan );
            }
        }
        if( points.empty() ) { return; }
        // dolne jest to przęsło, gdy drugi łańcuch idzie średnio wyżej (remis - rozstrzyga nazwa, żeby oba łańcuchy zgodziły się)
        auto sum { 0.0 };
        for( auto const &point : points ) { sum += point.gap; }
        if( auto const lower { sum > 1e-6 || ( std::abs( sum ) <= 1e-6 && traction.m_name < others[ Part.front() ]->m_name ) }; false == lower ) { return; }
        std::vector<catenary::crossing_point> crossings;
        catenary::group_crossings( points, crossings );
        for( auto const &crossing : crossings ) {
            if( owners[ nearest_point( crossing, points ) ] == &traction ) { place_limiter( crossing ); }
        }
    }
    // środek ogranicznika - w którym przęśle tego łańcucha (najbliższy punkt przejścia)
    static std::size_t nearest_point( catenary::crossing_point const &Crossing, std::vector<catenary::crossing_raw> const &Points ) {
        auto const &a { Crossing.position };
        auto const &b { Crossing.spread ? Crossing.last : Crossing.position };
        catenary::vec3 const middle { 0.5 * ( a.x + b.x ), 0.5 * ( a.y + b.y ), 0.5 * ( a.z + b.z ) };
        std::size_t nearest { 0 };
        auto best { 1e30 };
        for( std::size_t k = 0; k < Points.size(); ++k ) {
            auto const &p { Points[ k ].position };
            auto const distance { std::hypot( p.x - middle.x, p.z - middle.z ) };
            if( distance < best ) { best = distance; nearest = k; }
        }
        return nearest;
    }
    // punkt górnego przewodu w modelu: "wire" albo "wire_1" (Jan 2026-12-04)
    static bool limiter_point( glm::dvec3 &Wire ) {
        return CatenaryFittings.point( kLimiterClampModel, "wire", Wire ) && ( Wire.y > 0.0 || ( CatenaryFittings.point( kLimiterClampModel, "wire_1", Wire ) && Wire.y > 0.0 ) );
    }
    void place_limiter( catenary::crossing_point const &Crossing ) {
        // zaciski 5380 z modelu (Jan 2026-12-04): miejsca do bryły z teksturą, odcinek nad dolnym przewodem wg punktu "wire" zacisku
        glm::dvec3 limiterwire;
        if( lod < 0 || CatenaryFittings.point == nullptr || false == limiter_point( limiterwire ) ) {
            catenary::build_crossing_limiter( Crossing, radius, wires, fittings, nullptr, 0.0, &profile );
            return;
        }
        std::vector<catenary::span_fitting> limiters;
        catenary::build_crossing_limiter( Crossing, radius, wires, fittings, &limiters, limiterwire.y, &profile );
        fitting_batch batch { kLimiterClampModel, {} };
        for( auto const &limiter : limiters ) {
            batch.places.push_back( place_along_x( glm::dvec3 { limiter.position.x, limiter.position.y, limiter.position.z }, glm::dvec3 { limiter.along.x, limiter.along.y, limiter.along.z } ) );
        }
        clamps.push_back( batch );
    }

    TTraction &traction;
    catenary::span_geometry const &geometry;
    catenary::contact_profile const &profile;
    int const lod;
    double const radius;
    std::vector<catenary::solid_vertex> &wires;
    std::vector<catenary::solid_vertex> &fittings;
    std::vector<fitting_batch> &clamps;
    std::vector<std::pair<TTraction *, catenary::span_geometry>> mine;
    std::vector<TTraction *> others;
};

// bank brył przęsła: z puli, gdy jest w niej wolny, albo nowy
void
take_solid_bank( catenary_span &Span ) {
    if( Span.solidbank.handle != null_handle ) { return; }
    if( false == SolidBanks().empty() ) {
        Span.solidbank = SolidBanks().back();
        SolidBanks().pop_back();
    }
    else {
        Span.solidbank.handle = GfxRenderer->Create_Bank();
    }
}

// bryła osprzętu z modeli, z teksturą
void
fill_textured( TTraction const &Traction, std::vector<fitting_batch> const &Clamps, int const Lod, catenary_span &Span ) {
    if( Clamps.empty() ) { return; }
    gfx::vertex_array data;
    for( auto const &batch : Clamps ) { CatenaryFittings.build( batch.model, Lod, batch.places, Traction.m_origin, data ); }
    if( data.empty() ) { return; }
    Span.solid.textured = fill_chunk( Span.solidbank.handle, Span.solidbank.chunks.textured, std::move( data ) );
    Span.solid.textured_material = CatenaryFittings.material( Traction.DamageFlag );
}

bool
any_solid( catenary_solid const &Solid ) {
    return ( Solid.wires != null_handle || Solid.fittings != null_handle || Solid.textured != null_handle
          || Solid.rope != null_handle || Solid.copper != null_handle || Solid.bronze != null_handle
          || std::ranges::any_of( Solid.rope_aged, []( gfx::geometry_handle const &Aged ) { return Aged != null_handle; } )
          || std::ranges::any_of( Solid.alu, []( gfx::geometry_handle const &Alu ) { return Alu != null_handle; } )
          || std::ranges::any_of( Solid.paint, []( gfx::geometry_handle const &Paint ) { return Paint != null_handle; } ) );
}

} // namespace

// bryły przęsła do oglądania z bliska; tworzone, gdy kamera jest blisko przęsła, i zwalniane, gdy się oddali
catenary_solid
catenary_span_solid( TTraction &Traction, glm::dvec3 const &Camera ) {

    if( definition( Traction ) == nullptr ) { return {}; }
    // on a curved body the solids aren't made yet: they're laid out from the points in the world with +y as up, and so would stand
    // askew there. the lines of the span, turned into the world as the rest of the traction, show it from every distance
    if( true == world_geometry::current_body().curved() ) { return {}; }
    auto &span { *Traction.m_catenaryspan };
    auto const distance { camera_distance( Traction, Camera ) };
    // bryły powstają w zasięgu z ustawień i są zwalniane z zapasem, żeby nie migały na granicy
    auto const loaddistance { static_cast<double>( CatenarySettings.solid_range ) };
    auto const releasedistance { loaddistance * 1.25 + 10.0 };

    // przewód profilowany (Jan 2026-12-03, "gfx.catenary.profiled_wire" w eu07.ini): z bliska, dalej sześciokąt; z zapasem przy zmianie
    auto const profiled { profile_wanted( span.solidprofiled, distance ) };
    // osprzęt z modeli (uchwyty wieszaków): LOD wg odległości; -1, gdy modeli nie ma (bryły zastępcze). Źródło modeli rejestruje się
    // przy pierwszej bryle (w exe world/catenary_fittings.cpp, w testach atrapa)
    static bool const registered { []() { catenary_fittings_register(); return true; }() };
    static_cast<void>( registered );
    auto const modelled { CatenaryFittings.build != nullptr && CatenaryFittings.material != nullptr && CatenaryFittings.material( Traction.DamageFlag ) > 0 };
    auto const lod { modelled ? fitting_lod( span.solidlod, distance ) : -1 };

    if( span.solidloaded ) {
        auto const away { distance > releasedistance || loaddistance <= 0.0 };
        if( false == away && profiled == span.solidprofiled && lod == span.solidlod ) { return span.solid; }
        // kamera daleko: zwolnienie pamięci, linie wystarczą; inny przewód jezdny: bryły od nowa
        release_solid( span.solid );
        span.solid = {};
        span.solidloaded = false;
        if( away ) { return {}; }
    }
    if( loaddistance <= 0.0 || distance > loaddistance ) { return {}; }

    catenary::span_geometry geometry;
    if( false == build( Traction, geometry ) ) { return {}; }
    std::vector<catenary::solid_vertex> wires;
    std::vector<catenary::solid_vertex> fittings;
    // uchwyty wieszaków z modelu: z listy brył zastępczych, wieszak kończy się w uchu uchwytu (Jan 2026-12-04)
    std::vector<fitting_batch> clamps;
    // starsza sieć (czarna, zaśniedziała): dawne zaciski linki Y
    if( lod >= 0 ) { clamps = take_clamps( geometry, *definition( Traction ), ( Traction.DamageFlag & ( 1 | 4 ) ) != 0 ); }
    catenary::contact_profile profile;
    profile.profiled = profiled;
    profile.wear = contact_wear( Traction );
    auto steel { span.attached[ 0 ] };
    std::vector<catenary::solid_vertex> bronze;
    build_messenger( *definition( Traction ), profile, geometry, steel, bronze );
    catenary::build_solid( *definition( Traction ), geometry, wires, fittings, profile );
    span.solidprofiled = profiled;
    span.solidlod = lod;
    // bez drutów (sieć rozebrana albo w budowie - nosiciel z przewodami w przerwie) zostają bryły dołączone: linki wysięgników z kauszami,
    // uszynienia, przewody wzmacniające (Jan 2026-12-06: w sieci w budowie linek z chomątami nie było wcale)
    if( auto const attachments { false == steel.empty() || false == bronze.empty() || false == span.attached_copper.empty()
                              || std::ranges::any_of( span.attached, []( auto const &Bucket ) { return false == Bucket.empty(); } )
                              || std::ranges::any_of( span.attached_alu, []( auto const &Bucket ) { return false == Bucket.empty(); } )
                              || std::ranges::any_of( span.attached_paint, []( auto const &Bucket ) { return false == Bucket.empty(); } ) };
        wires.empty() && false == attachments ) { return {}; }
    if( catenary_crossing_hook() != nullptr ) { crossing_limiters( Traction, geometry, profile, lod, wires, fittings, clamps ).place(); }
    take_solid_bank( span );
    fetch_solid_material();
    auto const &bank { span.solidbank.handle };
    auto &chunks { span.solidbank.chunks };
    span.solid.wires = fill_chunk( bank, chunks.wires, vertices( Traction, wires ) );
    span.solid.fittings = fill_chunk( bank, chunks.fittings, vertices( Traction, fittings ) );
    fill_textured( Traction, clamps, lod, span );
    span.solid.rope = fill_chunk( bank, chunks.rope, vertices( Traction, steel ) );
    for( std::size_t look = 1; look < kRopeLooks; ++look ) {
        span.solid.rope_aged[ look - 1 ] = fill_chunk( bank, chunks.rope_aged[ look - 1 ], vertices( Traction, span.attached[ look ] ) );
    }
    span.solid.bronze = fill_chunk( bank, chunks.bronze, vertices( Traction, bronze ) );
    span.solid.copper = fill_chunk( bank, chunks.copper, vertices( Traction, span.attached_copper ) );
    for( std::size_t bucket = 0; bucket < kAluStates; ++bucket ) {
        span.solid.alu[ bucket ] = fill_chunk( bank, chunks.alu[ bucket ], vertices( Traction, span.attached_alu[ bucket ] ) );
    }
    for( std::size_t bucket = 0; bucket < kPaintLooks; ++bucket ) {
        span.solid.paint[ bucket ] = fill_chunk( bank, chunks.paint[ bucket ], vertices( Traction, span.attached_paint[ bucket ] ) );
    }
    // przęsło bez drutów (nosiciel sieci w budowie / rozebranej - całe w przerwie): same bryły dołączone (linki wysięgników, liny
    // uszynienia); bez tego linki były tylko liniami (Jan 2026-12-05)
    span.solidloaded = any_solid( span.solid );
    return ( span.solidloaded ? span.solid : catenary_solid() );
}

namespace {

// bryły przęsła zwolnione; zrobią się od nowa, gdy kamera podejdzie
void
drop_solid( TTraction const &Traction ) {
    if( false == static_cast<bool>( Traction.m_catenaryspan ) ) { return; }
    auto &span { *Traction.m_catenaryspan };
    if( false == span.solidloaded ) { return; }
    release_solid( span.solid );
    span.solid = {};
    span.solidloaded = false;
}

} // namespace

// przęsło po zmianie sąsiadów (przęsło obok zrobione albo usunięte w edytorze): linie liczone od nowa, bryły do zrobienia
// od nowa. kształt przęsła zależy od sąsiadów (wspólne linki Y), a linie powstają raz, przy tworzeniu geometrii sekcji,
// i bryły też są trzymane, dopóki kamera jest blisko – bez tego zostawały policzone dla poprzednich sąsiadów
void
catenary_span_refresh( TTraction &Traction ) {
    drop_solid( Traction );
    if( Traction.m_geometry == null_handle ) { return; }
    gfx::vertex_array vertices;
    if( false == catenary_span_lines( Traction, vertices ) ) { return; }
    gfx::userdata_array userdata;
    GfxRenderer->Replace( vertices, userdata, Traction.m_geometry, GL_LINES );
}

// zwalnia linie i bryły usuwanego przęsła
void
catenary_span_release( TTraction &Traction ) {
    if( Traction.m_catenaryspan ) { give_back_solid( *Traction.m_catenaryspan, false ); }
    release( Traction.m_geometry );
}

// bryła spoza przęsła rysowana razem z nim (lina kotwienia); zrobi się przy następnym podejściu kamery
bool
catenary_span_attach( TTraction &Traction, std::array<std::vector<catenary::solid_vertex>, kRopeLooks> const &Triangles, std::vector<catenary::solid_vertex> const &Copper,
    std::array<std::vector<catenary::solid_vertex>, kAluStates> const &Alu, std::vector<catenary::vec3> const &Lines,
    std::array<std::vector<catenary::solid_vertex>, kPaintLooks> const &Paint ) {
    if( false == static_cast<bool>( Traction.m_catenaryspan ) ) { return false; }
    drop_solid( Traction );
    Traction.m_catenaryspan->attached = Triangles;
    Traction.m_catenaryspan->attached_copper = Copper;
    Traction.m_catenaryspan->attached_alu = Alu;
    Traction.m_catenaryspan->attached_paint = Paint;
    // linki z daleka: linie przęsła od nowa, gdy się zmieniły (powstają raz, przy tworzeniu geometrii)
    auto &lines { Traction.m_catenaryspan->attached_lines };
    if( auto const same { lines.size() == Lines.size() && std::equal( lines.begin(), lines.end(), Lines.begin(), []( catenary::vec3 const &A, catenary::vec3 const &B ) {
        return A.x == B.x && A.y == B.y && A.z == B.z; } ) }; false == same ) {
        lines = Lines;
        if( Traction.m_geometry != null_handle ) {
            gfx::vertex_array vertices;
            gfx::userdata_array userdata;
            if( catenary_span_lines( Traction, vertices ) ) { GfxRenderer->Replace( vertices, userdata, Traction.m_geometry, GL_LINES ); }
        }
    }
    return ( Traction.m_catenaryspan->definition != nullptr );
}

// przerwy na izolator sekcyjny (dopisek "gap"); linie i bryły zrobią się od nowa przy tworzeniu geometrii
void
catenary_span_gaps( TTraction const &Traction, double const *Contact, double const *Messenger ) {
    if( false == static_cast<bool>( Traction.m_catenaryspan ) ) { return; }
    auto &span { *Traction.m_catenaryspan };
    std::array<double const *, 2> given { Contact, Messenger };
    for( int which = 0; which < 2; ++which ) {
        span.gapped[ which ] = ( given[ which ] != nullptr && given[ which ][ 1 ] > given[ which ][ 0 ] );
        if( span.gapped[ which ] ) { span.gap[ which ][ 0 ] = given[ which ][ 0 ]; span.gap[ which ][ 1 ] = given[ which ][ 1 ]; }
    }
}

// słupy bez Y na końcach przęsła (dopisek "noy"); linie i bryły zrobią się od nowa przy tworzeniu geometrii
void
catenary_span_no_y( TTraction const &Traction, bool const Start, bool const End ) {
    if( false == static_cast<bool>( Traction.m_catenaryspan ) ) { return; }
    Traction.m_catenaryspan->no_y[ 0 ] = Start;
    Traction.m_catenaryspan->no_y[ 1 ] = End;
}

bool
catenary_span_contact_gap( TTraction const &Traction, double &From, double &To ) {
    if( false == static_cast<bool>( Traction.m_catenaryspan ) || false == Traction.m_catenaryspan->gapped[ 0 ] ) { return false; }
    From = Traction.m_catenaryspan->gap[ 0 ][ 0 ];
    To = Traction.m_catenaryspan->gap[ 0 ][ 1 ];
    return true;
}

std::vector<glm::dvec3>
catenary_span_hangers( TTraction const &Traction ) {
    std::vector<glm::dvec3> hangers;
    if( definition( Traction ) == nullptr ) { return hangers; }
    catenary::span_geometry geometry;
    if( false == build( Traction, geometry, false ) ) { return hangers; }
    for( auto const &element : geometry.elements ) {
        if( element.kind != catenary::element_kind::hanger ) { continue; }
        hangers.emplace_back( 0.5 * ( element.from.x + element.to.x ), 0.5 * ( element.from.y + element.to.y ), 0.5 * ( element.from.z + element.to.z ) );
    }
    return hangers;
}

bool
catenary_span_messenger_solid( TTraction const &Traction, double const Lift, bool const Hangers, std::vector<catenary::solid_vertex> &Solid ) {
    if( definition( Traction ) == nullptr ) { return false; }
    catenary::span_geometry geometry;
    if( false == build( Traction, geometry, false ) ) { return false; }
    // ZAŁOŻENIE: kształt liny jak z przewodami (bez nich zwisałaby trochę mniej) - na oko wystarcza
    catenary::span_geometry kept;
    for( auto element : geometry.elements ) {
        using enum catenary::element_kind;
        if( auto const take { element.kind == messenger || element.kind == y_rope || ( Hangers && element.kind == hanger ) }; false == take ) { continue; }
        element.from.y += Lift;
        element.to.y += Lift;
        kept.elements.push_back( element );
    }
    for( auto fitting : geometry.fittings ) {
        using enum catenary::fitting_kind;
        if( auto const take { fitting.kind == y_clamp || fitting.kind == link_clamp || ( Hangers && ( fitting.kind == rope_clamp || fitting.kind == wire_clamp ) ) };
            false == take ) { continue; }
        fitting.position.y += Lift;
        kept.fittings.push_back( fitting );
    }
    std::vector<catenary::solid_vertex> fittings;
    catenary::contact_profile const profile {};
    catenary::build_solid( *definition( Traction ), kept, Solid, fittings, profile );
    Solid.insert( Solid.end(), fittings.begin(), fittings.end() );
    return true;
}

// punkt liny nośnej albo osi przewodów jezdnych w odległości Along w planie od pierwszego końca (średnia z przewodów, które tam są)
bool
catenary_span_point( TTraction const &Traction, double const Along, bool const Messenger, glm::dvec3 &Point, int const Index ) {
    if( definition( Traction ) == nullptr ) { return false; }
    catenary::span_geometry geometry;
    if( false == build( Traction, geometry, false ) ) { return false; }
    auto const kind { Messenger ? catenary::element_kind::messenger : catenary::element_kind::contact };
    std::array<double, 3> sum { 0.0, 0.0, 0.0 };
    int count { 0 };
    int skip { std::max( 0, Index ) };  // przewody / liny w kolejności z przęsła (liny: górna, potem dolna)
    for( auto const &element : geometry.elements ) {
        if( element.kind != kind ) { continue; }
        auto const a { plan_along( Traction, element.from ) };
        auto const b { plan_along( Traction, element.to ) };
        if( std::abs( b - a ) < 1e-9 || Along < std::min( a, b ) || Along > std::max( a, b ) ) { continue; }
        if( skip > 0 ) { --skip; continue; }
        auto const t { ( Along - a ) / ( b - a ) };
        sum[ 0 ] += element.from.x + ( element.to.x - element.from.x ) * t;
        sum[ 1 ] += element.from.y + ( element.to.y - element.from.y ) * t;
        sum[ 2 ] += element.from.z + ( element.to.z - element.from.z ) * t;
        ++count;
        // lina nośna albo wskazany przewód: tylko ten, o który pytano
        if( Messenger || Index >= 0 ) { break; }
    }
    if( count == 0 ) { return false; }
    Point.x = sum[ 0 ] / count;
    Point.y = sum[ 1 ] / count;
    Point.z = sum[ 2 ] / count;
    return true;
}
