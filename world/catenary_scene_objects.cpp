/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// Części wysięgników sieci trakcyjnej jako obiekty scenerii: odłączenie od pliku scenerii i usunięcie.
// Osobno od catenary_scene.cpp, żeby testy poza symulatorem mogły podstawić atrapę

#include "stdafx.h"

#include "model/AnimModel.h"
#include "model/MdlMngr.h"
#include "rendering/renderer.h"
#include "scene/scene.h"
#include "scene/scenelayers.h"
#include "simulation/simulation.h"
#include "utilities/Logs.h"
#include "utilities/parser.h"
#include "utilities/utilities.h"
#include "audio/sound.h"
#include <array>
#include "world/Traction.h"
#include "world/TractionPower.h"
#include "world/catenary_span.h"
#include "world/catenary_power_scene.h"
#include "world/worldimport.h"
#include "vehicle/DynObj.h"

// część należy do pliku sieci, nie do pliku scenerii, w którym akurat jest dyrektywa: bez warstwy zapis scenerii
// w edytorze jej nie przepisuje (inaczej każda część wysięgnika trafiłaby do scenerii jako zwykły model)
void
catenary_part_detach( TAnimModel *Model ) {

    if( Model == nullptr ) { return; }
    scene::Layers.count( Model->layer(), scene::layer_item::model, -1 );
    Model->layer( null_handle );
    // edytor nie rusza jej jak zwykłego modelu (przesunięta albo usunięta osobno odpadłaby od sieci, która ją trzyma)
    Model->m_catenary = true;
}

// model z fazami szczegółowości "_LOD<n>" (Model3d.cpp, assign_lod_ranges); wczytany tak, jak wczytuje go potem wpis node model
bool
catenary_model_phases( std::string const &Model ) {

    auto const *model { TModelsManager::GetModel( Model + ".t3d", false, true, 0, true ) };
    return model != nullptr && model->has_lod_phases();
}

// wysokość główki szyny przy słupie części (zero słupa): pył shaderów leży według wysokości nad nią (world/catenary_dust.h).
// Wpisywana zaraz po wstawieniu, zanim renderer zrobi kopie egzemplarzy (scene::basic_cell::instance_record)
void
catenary_part_rail( TAnimModel *Model, double const Rail ) {

    if( Model == nullptr ) { return; }
    Model->m_dustrail = Rail;
    Model->m_hasdustrail = true;
}

// kołysanie luźnego wysięgnika: część w nowym miejscu; renderer odnawia kopie egzemplarzy po zmianie node_state_version
void
catenary_part_place( TAnimModel *Model, glm::dvec3 const &Location, glm::dvec3 const &Angles ) {

    if( Model == nullptr ) { return; }
    // world.planet: the place in the scenery put onto the body, the angles about its axes there (catenary_scene.cpp keeps the placement)
    Model->location( world_geometry::scenery_point( Location ) );
    if( auto const *placement { world_geometry::current_scenery_placement() }; placement != nullptr ) { Model->basis( placement->frame( Location ) ); }
    Model->Angles( glm::vec3 { Angles } );
    ++scene::node_state_version;
}

// skrzypienie zawiasu: plik sounds/siec_trakcyjna/skrzypienie (.ogg, .flac albo .wav) z danych gry; bez pliku - cisza (raz w logu)
void
catenary_part_creak( int const Slot, glm::dvec3 const &Where, float const Gain ) {

    static std::array<sound_source, 2> creaks { sound_source { sound_placement::external, 60.f }, sound_source { sound_placement::external, 60.f } };
    static int loaded { 0 };   // 0 - jeszcze nie szukano, 1 - jest, -1 - brak pliku
    if( loaded == 0 ) {
        auto const [ file, extension ] { FileExists( { std::string { paths::sounds } + "siec_trakcyjna/skrzypienie" }, { ".ogg", ".flac", ".wav" } ) };
        if( file.empty() ) {
            loaded = -1;
            WriteLog( "Catenary: no sound sounds/siec_trakcyjna/skrzypienie (.ogg, .flac, .wav) - the loose cantilevers sway quietly" );
        }
        else {
            for( auto &creak : creaks ) { creak.deserialize( file + extension, sound_type::single ); }
            loaded = 1;
        }
    }
    if( loaded < 0 || Slot < 0 || Slot >= static_cast<int>( creaks.size() ) ) { return; }
    auto &creak { creaks[ static_cast<std::size_t>( Slot ) ] };
    if( creak.is_playing() ) { return; }
    creak.offset( glm::vec3 { world_geometry::scenery_point( Where ) } );
    creak.gain( std::clamp( Gain, 0.2f, 1.0f ) );
    creak.play();
}

void
catenary_part_delete( TAnimModel *Model ) {

    if( Model == nullptr ) { return; }
    simulation::State.delete_unreferenced_model( Model );
}

// przęsła obok zmienionego: linie od nowa. Dwa przęsła w każdą stronę – kształt przęsła (zwis, połówka linki Y) zależy od sąsiada,
// a połówka Y sąsiada od jego drugiego sąsiada; z jednym poziomem linie przęsła dwa dalej zostawały ze starą połówką Y i wystawały
// z brył policzonych na świeżo (Jan 2026-11-06: „GL_LINES przy Y z jednej strony”)
static void
refresh_around( std::vector<TTraction *> const &Neighbours, TTraction const *Changed ) {
    std::vector<TTraction *> done;
    auto const refresh = [ & ]( TTraction *Span ) {
        if( Span == nullptr || Span == Changed || std::ranges::find( done, Span ) != done.end() ) { return; }
        done.push_back( Span );
        catenary_span_refresh( *Span );
    };
    for( auto *neighbour : Neighbours ) { refresh( neighbour ); }
    for( auto const *neighbour : Neighbours ) {
        if( neighbour == nullptr ) { continue; }
        for( auto *further : neighbour->hvNext ) { refresh( further ); }
    }
}

// przęsło łańcucha jako zwykły TTraction, wczytany z treści wpisu node traction. Bez warstwy scenerii: zapis scenerii
// w edytorze go nie przepisuje, przęsła łańcucha zapisują się w pliku sieci jako jeden wpis
// przęsła krzyżujące się ze zmienianym nad rozjazdem: ich bryły od nowa, bo ogranicznik 33-0561 rysuje dolne z dwóch
static void
refresh_crossings( TTraction const &Span ) {
    auto const candidates { catenary_crossing_hook() };
    if( candidates == nullptr ) { return; }
    for( auto *other : candidates( Span ) ) {
        if( other != nullptr && other != &Span ) { catenary_span_refresh( *other ); }
    }
}

TTraction *
catenary_span_create( std::string_view const Name, double const RangeMax, double const RangeMin, std::string const &Body, bool const Link ) {

    scene::node_data nodedata;
    nodedata.name = Name;
    nodedata.type = "traction";
    nodedata.range_max = RangeMax;
    nodedata.range_min = RangeMin;
    cParser parser( Body );
    auto owned { std::make_unique<TTraction>( nodedata ) };
    auto *span { owned.get() };
    span->Load( &parser, glm::dvec3() );
    span->m_catenary = true;
    catenary_power_changed();
    if( false == simulation::Traction.insert( owned.release() ) ) {
        ErrorLog( "Bad scenario: duplicate traction piece name \"" + span->name() + "\" made by a catenary chain" );
    }
    simulation::Region->insert_and_register( span );
    if( false == Link ) { return span; }
    // po inicjalizacji scenerii: zasilacz i sąsiednie przęsła, tak jak robi to InitTraction przy wczytaniu
    if( auto *powersource { simulation::Powergrid.find( span->asPowerSupplyName ) }; powersource != nullptr ) {
        span->PowerSet( powersource );
    }
    std::vector<TTraction *> neighbours;
    for( int end = 0; end < 2; ++end ) {
        auto const [ matching, connection ] = simulation::Region->find_traction( end == 0 ? span->pPoint1 : span->pPoint2, span );
        if( matching != nullptr && ( connection == 0 || connection == 1 ) && matching->hvNext[ connection ] == nullptr ) {
            span->Connect( end, matching, connection );
            if( span->psSection == nullptr && matching->psSection != nullptr ) { span->PowerSet( matching->psSection ); }
            neighbours.push_back( matching );
        }
    }
    // bieżnia wspólna (przęsło naprężenia): w kółko z tamtym przęsłem, tak jak łączy je InitTraction
    if( false == span->asParallel.empty() && span->asParallel != "none" && span->asParallel != "*" && span->hvParallel == nullptr ) {
        if( auto *other { simulation::Traction.find( span->asParallel ) }; other != nullptr && other != span ) {
            span->hvParallel = ( other->hvParallel != nullptr ? other->hvParallel : other );
            other->hvParallel = span;
        }
        // sama ze sobą (bieżnia wspólna włączona ręcznie, bez drugiego przęsła obok): pantograf i tak szuka przewodu co klatkę
        else if( other == span ) { span->hvParallel = span; }
    }
    if( auto &section { simulation::Region->section( span->location() ) }; section.GeometryMadeAt( span->location() ) ) {
        span->create_geometry( section.m_geometrybank );
    }
    // sąsiedzi mają teraz z tej strony przęsło (np. wspólną linkę Y): ich linie i bryły od nowa
    refresh_around( neighbours, span );
    refresh_crossings( *span );
    return span;
}

// przęsło już stojące w scenerii wczytane od nowa z nowej treści, bez usuwania obiektu: zostaje jego fragment linii w banku
// sekcji, bank brył i połączenia z sąsiadami. Usunięcie i nowe przęsło dokładały fragment do banku geometrii sekcji, a to w
// rendererze GL 4.6 kasuje bufor całej sekcji i wysyła ją na kartę od nowa - przy suwaku w edytorze co klatkę (2026-11-06).
// Teraz na kartę idzie tylko fragment tego przęsła (gdy liczba wierzchołków ta sama).
// false: tak się nie da (inna sekcja, inna nazwa, inna bieżnia wspólna albo zasilacz, przęsło po staremu) - przęsło jest
// wtedy wczytane i zarejestrowane z nową treścią, ale trzeba je usunąć i zrobić od nowa (catenary_span_delete / _create)
bool
catenary_span_reload( TTraction *Span, std::string const &Name, std::string const &Body ) {

    if( Span == nullptr || Span->m_geometry == null_handle || Span->name() != Name ) { return false; }
    auto const &location { Span->location() };
    if( false == simulation::Region->point_inside( location ) ) { return false; }
    auto const *const section { &simulation::Region->section( location ) };
    auto const parallel { Span->asParallel };
    auto const supply { Span->asPowerSupplyName };
    catenary_power_changed();
    // końce przed zmianą wyrejestrowane (katalog przęseł w komórkach jest po końcach)
    simulation::Region->erase_and_unregister( Span );
    Span->asParallel.clear();
    cParser parser( Body );
    Span->Load( &parser, glm::dvec3() );
    simulation::Region->insert_and_register( Span );
    if( false == simulation::Region->point_inside( Span->location() )
     || &simulation::Region->section( Span->location() ) != section
     || Span->asParallel != parallel
     || Span->asPowerSupplyName != supply ) {
        return false;
    }
    gfx::vertex_array vertices;
    if( false == catenary_span_lines( *Span, vertices ) ) { return false; }
    gfx::userdata_array userdata;
    GfxRenderer->Replace( vertices, userdata, Span->m_geometry, GL_LINES );
    // sąsiedzi: wspólna linka Y i końce zależą od tego przęsła
    refresh_around( { Span->hvNext[ 0 ], Span->hvNext[ 1 ] }, Span );
    refresh_crossings( *Span );
    return true;
}

// the pantographs which touch the span lose it: each looks for the wire over it anew (vehicle_table::update_traction())
static void
leave_pantographs( TTraction const *Span ) {

    for( auto const *vehicle : simulation::Vehicles.sequence() ) {
        if( vehicle == nullptr || vehicle->pants == nullptr ) { continue; }
        for( int index = 0; index < vehicle->iAnimType[ ANIM_PANTS ]; ++index ) {
            if( auto *pantograph { vehicle->pants[ index ].fParamPants }; pantograph != nullptr && pantograph->hvPowerWire == Span ) {
                pantograph->hvPowerWire = nullptr;
            }
        }
    }
}

void
catenary_span_delete( TTraction *Span ) {

    if( Span == nullptr ) { return; }
    leave_pantographs( Span );
    catenary_power_changed();
    // sąsiednie przęsła tracą połączenie z tym, a z nim np. wspólną linkę Y: ich linie i bryły od nowa
    std::vector<TTraction *> neighbours;
    for( auto *neighbour : Span->hvNext ) {
        if( neighbour == nullptr ) { continue; }
        for( auto *&next : neighbour->hvNext ) {
            if( next == Span ) {
                next = nullptr;
                neighbour->iLast = 1;
            }
        }
        neighbours.push_back( neighbour );
    }
    refresh_around( neighbours, Span );
    refresh_crossings( *Span );
    // z kółka bieżni wspólnej: poprzednik wskazuje dalej za usuwanym (a gdy zostaje sam - na nic)
    if( Span->hvParallel != nullptr ) {
        auto *previous { Span->hvParallel };
        while( previous->hvParallel != nullptr && previous->hvParallel != Span ) { previous = previous->hvParallel; }
        if( previous->hvParallel == Span ) { previous->hvParallel = ( Span->hvParallel == previous ? nullptr : Span->hvParallel ); }
        Span->hvParallel = nullptr;
    }
    catenary_span_release( *Span );
    simulation::Region->erase_and_unregister( Span );
    auto const name { Span->name() }; // NOSONAR: a copy on purpose, purge() deletes the span and its name
    simulation::Traction.purge( Span );
    // nazwa prowadziła do usuniętego przęsła: zwolniona, żeby nowe przęsło o tej nazwie dało się znaleźć
    if( false == name.empty() && simulation::Traction.find( name ) == nullptr ) { simulation::Traction.detach( name ); }
}
