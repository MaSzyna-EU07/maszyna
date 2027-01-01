/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "world/catenary_scene.h"
#include <chrono>
#include <cstring>
#include <compare>
#include <cstdint>
#include <numbers>
#include <array>

#include "world/catenary_suspension.h"
#include "world/catenary_cantilever.h"
#include "world/catenary_disconnector_set.h"
#include "world/catenary_span.h"
#include "world/catenary_numbers.h"
#include "world/catenary_layout.h"
#include "world/catenary_network.h"
#include "world/catenary_tensioner.h"
#include "world/catenary_overlap.h"
#include "world/catenary_plan_grid.h"
#include "world/Traction.h"
#include "model/AnimModel.h"
#include <map>
#include <optional>
#include <ranges>
#include <set>
#include <span>
#include "simulation/simulation.h"
#include "utilities/Globals.h"
#include "scene/layerstore.h"
#include "scene/scenelayers.h"

#include <algorithm>
#include <limits>
#include "utilities/Logs.h"
#include "utilities/parser.h"
#include "utilities/stringhash.h"
#include "utilities/utilities.h"
#include "world/worldimport.h"
#include "world/worldsource.h"
#include "world/worldsourcebinary.h"

#include <cmath>
#include <filesystem>
#include <fstream>
#include <format>
#include <functional>
#include <iterator>
#include <memory>
#include <sstream>
#include <system_error>
#include <tuple>
#include <unordered_map>

// części wysięgników w scenerii (world/catenary_scene_objects.cpp, w testach atrapa): odłączenie od pliku scenerii i usunięcie
void catenary_part_detach( TAnimModel *Model );
// model (bez rozszerzenia) ma fazy szczegółowości "_LOD<n>" (tamże)
bool catenary_model_phases( std::string const &Model );
void catenary_part_delete( TAnimModel *Model );
// wysokość główki szyny przy słupie części (zero słupa) - pod pył shaderów (catenary_dust.h)
void catenary_part_rail( TAnimModel *Model, double Rail );
// część przestawiona w miejscu (kołysanie luźnego wysięgnika): położenie i kąty jak w dopisku "angles" wpisu node model
void catenary_part_place( TAnimModel *Model, glm::dvec3 const &Location, glm::dvec3 const &Angles );
// skrzypienie zawiasu luźnego wysięgnika (Slot 0..1 - jeden z dwóch kołyszących się), w miejscu Where scenerii, głośność 0..1
void catenary_part_creak( int Slot, glm::dvec3 const &Where, float Gain );
// przęsła łańcuchów (tamże): Body to treść wpisu node traction od nazwy zasilacza do endtraction włącznie.
// Link: od razu połączyć z sąsiednimi przęsłami i zasilaczem (po inicjalizacji scenerii; wcześniej robi to InitTraction)
TTraction *catenary_span_create( std::string_view Name, double RangeMax, double RangeMin, std::string const &Body, bool Link );
void catenary_span_delete( TTraction *Span );
// przęsło po inicjalizacji wczytane od nowa w miejscu (ten sam obiekt i fragment geometrii); false - trzeba je usunąć i zrobić od nowa
bool catenary_span_reload( TTraction *Span, std::string_view Name, std::string const &Body );

namespace {

// katalog z plikami danych sieci, z ukośnikiem na końcu
std::string &
data_directory() {
    static std::string directory { "data/" };
    return directory;
}

// podwieszenie powiązane z obiektami scenerii
struct scene_suspension {
    catenary::suspension data;
    std::string skin;                   // wymienna tekstura: własna wpisu albo domyślna z pliku
    TAnimModel *support { nullptr };    // konstrukcja wsporcza
    std::vector<TTraction *> messenger; // przęsła, których linę nośną trzyma
    std::vector<TTraction *> contact;   // przęsła, których przewód jezdny trzyma
    std::string file;                   // plik sieci, z którego pochodzi wpis (albo do którego trafi)
    std::vector<TAnimModel *> parts;    // części wysięgnika wstawione do scenerii
    // linki proceduralne (części z "solid", np. Cu 9811) w kolorze przewodów, współrzędne scenerii; rysuje je przęsło łańcucha
    // przy tym podwieszeniu (rebuild_span_only)
    std::vector<catenary::solid_vertex> steel;   // linki stalowe (4490, 9832-2) w kolorze stali, z bliska
    std::size_t steel_look { 0 };                // kubełek stali linek wg tekstury osprzętu (kRopeLooks)
    std::vector<catenary::vec3> cord_lines;      // linki proceduralne jako odcinki (pary punktów) - z daleka w liniach przęsła
    std::vector<catenary::solid_vertex> copper;
    bool cords_on_span { false };               // linki do liny nośnej kończą się na linie przęseł (vee_cords)
    std::vector<glm::dvec3> guy_ends;           // odciągi słupa (Jan 2026-12-01): pary zaczep na słupie - ucho na głowicy, współrzędne scenerii
    // where the guys of the pole and of the gantry lie in steel and in cord_lines: they stand in the ground, so they don't turn with the
    // cantilever (turn_suspension)
    struct guy_range {
        std::size_t from { 0 };
        std::size_t to { 0 };
    };
    guy_range guy_steel;
    guy_range guy_lines;
    bool removed { false };             // usunięty w edytorze
    // siodło liny nośnej (4160) ostatniego złożenia: obejma liny kotwienia środkowego staje obok niego na teowniku
    // odgromnik: przyłącze do uszynienia (wire_1 i kierunek wire_1_end modelu, w scenerii) - linkę do liny uszynienia rysuje przęsło
    // z liną uszynienia (earthing_rope), gdy słup jest w sekcji uszynienia; bez uszynienia na razie nic (użytkownik 2026-11-21)
    bool has_arrester_earth { false };
    std::array<glm::dvec3, 2> arrester_earth;
    // odgromnik: przyłącze linki do liny nośnej (wire_2 i kierunek wire_2_end modelu, w scenerii) i uchwyt równoległy na linie
    // wg jej przekroju - uchwyt i linkę rysuje przęsło łańcucha (arrester_lead)
    bool has_arrester_lead { false };
    std::array<glm::dvec3, 2> arrester_lead;
    std::string arrester_clamp;
    bool has_saddle { false };
    std::string saddle_model;
    catenary::cantilever_placement saddle;
    double saddle_heading { 0.0 };
    glm::dvec3 saddle_origin { 0.0 };
    // druga sieć wysięgnika z ostatniego złożenia (przęsła naprężenia, łańcuchy z "second_net"): drugi przewód (117x/118x, przerwy
    // izolacyjne teowników), druga lina (102x); współrzędne scenerii
    bool has_net_b_wire { false };
    bool has_net_b_rope { false };
    // two messenger wires each on its own clamp of the strut (120x of the CMK line): the place of the lower one
    bool has_low_rope { false };
    std::array<double, 3> low_rope { 0.0, 0.0, 0.0 };
    std::array<double, 3> net_b_wire { 0.0, 0.0, 0.0 };
    std::array<double, 3> net_b_rope { 0.0, 0.0, 0.0 };
    // dwa uchwyty przewodu wokół A (102x, 0120, 120x wyk. 1-2): dla sieci z dwoma przewodami jezdnymi oba należą do niej, przy sieciach
    // z jednym przewodem każda sieć ma swój (A - wire_a, B - wire_b; Jan 2026-10-31)
    bool has_wire_pair { false };
    std::array<std::array<double, 3>, 2> wire_pair {};
    // obrót wysięgnika na zawiasach od temperatury (łańcuch z kotwieniem środkowym): kąt [stopnie] i o ile przesunęły się z nim
    // uchwyt przewodów i lina nośna (współrzędne scenerii) - końce przęseł idą za nimi
    double swing { 0.0 };
    std::array<double, 3> swing_wire { 0.0, 0.0, 0.0 };
    std::array<double, 3> swing_rope { 0.0, 0.0, 0.0 };
    // rozebrana sieć: wysięgnik przechylny luźny na zawiasach (użytkownik 2026-11-23: kołysze się na wietrze) - jego części z położeniem
    // w układzie wysięgnika przed obrotem, oś zawiasu (x, y układu wysięgnika), obrót spoczynkowy [stopnie] i bieżące wychylenie od niego
    struct loose_part {
        TAnimModel *model { nullptr };
        catenary::cantilever_placement placement;
    };
    std::vector<loose_part> loose_parts;
    std::array<double, 2> loose_hinge { 0.0, 0.0 };
    double loose_angle { 0.0 };
    double loose_heading { 0.0 };
    glm::dvec3 loose_wire { 0.0 };
    // obrót od temperatury bez składania od nowa (turn_suspension; Jan 2026-12-05: zmiana temperatury zamrażała grę na 2-3 s): części
    // obracane z zawiasem z położeniem w układzie wysięgnika przy bieżącym obrocie, oś zawiasu (x, y układu wysięgnika), kierunek,
    // zero układu w scenerii, promień od zawiasu do uchwytu liny, oś X wysięgnika w scenerii (x, z), wysokość liny nośnej, obrót od
    // temperatury i ręczny [rad]; turnable - tak złożony, że można go tak obrócić
    struct turn_part {
        TAnimModel *model { nullptr };
        catenary::cantilever_placement placement;
    };
    bool turnable { false };
    std::vector<turn_part> turn_parts;
    std::array<double, 2> turn_hinge { 0.0, 0.0 };
    double turn_heading { 0.0 };
    glm::dvec3 turn_wire { 0.0 };
    double turn_radius { 0.0 };
    std::array<double, 2> turn_axis { 0.0, 0.0 };
    double turn_messenger { 0.0 };
    double turn_by_temperature { 0.0 };
    double turn_extra { 0.0 };
    double sway { 0.0 };            // wychylenie od spoczynku [stopnie]
    double sway_strength { 0.0 };   // siła kołysania 0..1, narasta i opada łagodnie za wiatrem
    double sway_previous { 0.0 };   // wychylenie krok wcześniej (zmiana kierunku ruchu - skrzypnięcie)
    bool swaying { false };
    // rozstaw przewodów jezdnych w uchwytach wysięgnika, inny niż w typie sieci (ramiona 6207/6208: 0,10 m); 0 = jak w typie
    double contact_spread { 0.0 };
    // odciąg wielotorowy z "pull_from": początek górnej liny (podwójny) od odciągu z sąsiedniego toru, współrzędne scenerii
    bool has_pull_upper { false };
    glm::dvec3 pull_upper { 0.0 };
};

std::vector<scene_suspension> Suspensions;
// kołysanie luźnych wysięgników rozebranej sieci (catenary_scene_sway): ile naraz, czas kołysania, które teraz
std::size_t constexpr kSwayCount { 2 };
struct sway_state {
    double time { 0.0 };
    std::array<std::size_t, kSwayCount> slots { static_cast<std::size_t>( -1 ), static_cast<std::size_t>( -1 ) };
    std::size_t loose { 0 };    // luźne wysięgniki sieci: bez nich nie ma czego szukać
    double searchdue { 0.0 };   // czas do następnego policzenia ich
};
sway_state &
loose_sway() {
    static sway_state state;
    return state;
}

// plik sieci znany scenerii
struct scene_file {
    std::string name;                   // tak, jak w dyrektywie (względem katalogu scenerii)
    std::string skin;                   // domyślna tekstura z pliku
    std::string header;                 // komentarze z początku pliku, zachowywane przy zapisie
    bool created { false };             // założony w edytorze, sceneria go jeszcze nie dołącza
    bool changed { false };             // są zmiany do zapisania
    std::array<double, 3> origin { 0.0, 0.0, 0.0 };   // blok "origin" dyrektywy: punkty w pliku są względem niego (zapis odejmuje)
};
struct scene_files {
    std::vector<scene_file> list;
    // warstwa scenerii (plik), która dołącza plik sieci dyrektywą "catenary"; dla plików z edytora ta, do której trafi dyrektywa
    std::map<std::string, std::size_t, std::less<>> layers;
    // "pliki" sieci, których wpisy są zwykłymi wpisami node w pliku scenerii (warstwie): zapisuje je zapis scenerii, nie catenary_scene_save()
    std::set<std::string, std::less<>> inline_entries;
};
scene_files &
known_files() {
    static scene_files files;
    return files;
}

// łańcuch sieci z pliku: przęsła od podwieszenia do podwieszenia
struct scene_chain {
    catenary::chain data;
    std::string file;
    std::vector<TTraction *> spans;     // przęsło k: od podwieszenia k do k+1; nullptr gdy nie dało się go zrobić
    // the box in plan all the spans lie in (measure_spans()), y without a meaning: a search over the spans of all the chains skips
    // the chains far away by it. May be too large, never too small; low above high: no spans yet
    glm::dvec3 spans_low { std::numeric_limits<double>::max() };
    glm::dvec3 spans_high { std::numeric_limits<double>::lowest() };
    bool removed { false };
    // kotwienie środkowe: części na słupach sąsiednich podwieszeń, bryły (lina, V, zaciski) dla przęsła przed i za środkowym
    std::vector<TAnimModel *> middle_parts;
    glm::dvec3 beam_track { 0.0 };      // kotwienie do dźwigara (0416): Y uchwytu 4590 - kierunek toru ku pierwszej stronie
    std::array<std::vector<catenary::solid_vertex>, 2> middle_solid;
    std::vector<std::vector<TAnimModel *>> span_parts;   // przęsło k: części w przęśle (izolator sekcyjny i jego osprzęt)
    std::vector<std::vector<catenary::solid_vertex>> span_rope; // przęsło k: bryły dołączone poza linkami wysięgników (do odświeżenia linek)
    std::vector<std::array<std::vector<catenary::solid_vertex>, kRopeLooks - 1>> span_rope_aged; // to samo ze stali starszej (kubełki 1..3)
    std::vector<std::vector<catenary::solid_vertex>> span_copper; // przęsło k: łączniki 0640 / 0642 / 0648 / 0650 / 0652 i linki odłączników - miedź
    std::vector<std::array<std::vector<catenary::solid_vertex>, kAluStates>> span_alu;  // przęsło k: liny AFL uszynienia / przewodu wzmacniającego / kable LPN, wg stanu sekcji
    std::size_t middle_span { static_cast<std::size_t>( -1 ) };   // przęsło przed podwieszeniem środkowym (za nim: +1)
    double swing_temperature { 10.0 };  // temperatura, przy której ostatnio obracano wysięgniki łańcucha (kotwienie środkowe)
    // przeliczanie za temperaturą po kawałku (Jan 2026-12-05: cały łańcuch naraz dalej zamrażał l61 na chwilę): krok (0 - nic, 4 - wysięgniki po jednym,
    // 1 - przęsła, 2 - kotwienie środkowe, 3 - części przy przęsłach) i następne przęsło (wysięgnik) kroku
    int temperature_step { 0 };
    std::size_t temperature_span { 0 };
};
std::vector<scene_chain> Chains;
void add_tube( std::vector<catenary::solid_vertex> &Triangles, std::vector<glm::dvec3> const &Points, double Radius );
void add_box( std::vector<catenary::solid_vertex> &Triangles, glm::dvec3 const &Center, glm::dvec3 Along, double Length, double Size );

// ---- kausze, złączki i końcówki linek Cu / brąz (Jan 2026-12-04: "chomątówki wszędzie gdzie się da", "kausze, linki i kutasiki") ------
// Wkładka chomątowa (kausza) 6301 w uchu: model 6301-01 (wkładka 10, BN-65/9317-07: r 7, r1 3) do linek do ~5 mm, 6301-02 (wkładka 35:
// r 10, r1 4,5) do liny L35. Zero modelu w środku ucha, czubek "tip" na -Z modelu, płaszczyzna wkładki X-Z, sworzeń wzdłuż Y. Lina
// obiega wkładkę po promieniu r + r1, schodzi stycznymi do czubka, dalej dwie żyły obok siebie przez złączkę 6311 (BN-86/9317-29;
// model pionowo, żyły wzdłuż X, ZAŁOŻENIE: zrobiona pod linkę 4 mm - większe skalowane), za złączką krótki koniec (kutasik).
// Lina odciągu kończy się na linie nośnej końcówką 6303-7 (bez modelu: lina wzdłuż liny nośnej) z dwoma zaciskami 5270-3
// (złączka kabłąkowa 5270-03). Lina stalowa (odciąg linowy 09xx, 9832-2, karta 13-0935 poz. 9 / 15): kausza 6305-1 (A120c PN-66/M-80247,
// do liny 10 mm; model 6305-01 jak 6301 - zero w środku ucha, "tip" na -Z) i dwa ściski 5290-01 zamiast złączki.
// Złączki i ściski na dwóch linach (5270-03/05/06, 5290-01; Jan 2026-12-04): model pionowo, zero między linami, liny wzdłuż Z modelu,
// jedna w +X, druga w -X. Lina odciągu sieci przy słupie (karta 43-0361 / 0362): kausza 6301-3 i dwie złączki kabłąkowe 5270-3 zamiast 6311
double constexpr kThimbleSmallRope { 0.0027 };    // m - promień linki, do którego idzie 6301-01
double constexpr kThimbleSteelRope { 0.004 };     // m - od tego promienia lina stalowa dostaje kauszę 6305 (9832-2: 5 mm)
double constexpr kThimbleSteelTip { 0.05315 };    // m - czubek 6305-01 (punkt "tip")
double constexpr kThimbleSteelBend { 0.024 };     // m - oś liny na obwodzie 6305 (ZAŁOŻENIE: obrys modelu 25 mm minus 1 mm, jak 6301-02)
double constexpr kSteelClipGap { 0.07 };          // m - odstęp dwóch ścisków 5290 na końcu liny stalowej (ZAŁOŻENIE: ok. 6-7 średnic)
double constexpr kCrimpModelRope { 0.002 };       // m - promień linki, pod którą zrobiony jest model 6311 (ZAŁOŻENIE)
double constexpr kMessengerTail { 0.35 };         // m - koniec liny odciągu wzdłuż liny nośnej
double constexpr kMessengerRadius { 0.007 };      // m - lina nośna (do ułożenia końca obok niej)

// tekstura kausz i złączek linek wg stanu drutów (bity jak TTraction::DamageFlag i "state" łańcucha: 1 zaśniedziałe, 2 przejściowe,
// 4 czarne), jak drobnica na przewodach (fitting_material w catenary_fittings.cpp): zaśniedziałe - old, przejściowe i czarne - used
std::string
cord_fitting_skin( int const State ) {
    if( ( State & 1 ) != 0 ) { return "siec_trakcyjna/druty_osprzet_old"; }
    if( ( State & 6 ) != 0 ) { return "siec_trakcyjna/druty_osprzet_used"; }
    return "siec_trakcyjna/druty_osprzet_new";
}

// kubełek stali lin i linek (kRopeLooks) wg tekstury osprzętu: _used przejściowa, _old stara, _extreme skrajna, reszta nowa
std::size_t
rope_look( std::string_view const Skin ) {
    if( Skin.find( "extreme" ) != std::string_view::npos ) { return 3; }
    if( Skin.find( "_old" ) != std::string_view::npos ) { return 2; }
    return Skin.find( "_used" ) != std::string_view::npos ? 1 : 0;
}

// składowa wektora po numerze osi (0 - x, 1 - y, 2 - z)
double axis_of( glm::dvec3 const &Vector, int const Axis ) {
    if( Axis == 0 ) { return Vector.x; }
    return Axis == 1 ? Vector.y : Vector.z;
}
glm::dvec3 vector_of( double const *Values ) { return glm::dvec3 { Values[ 0 ], Values[ 1 ], Values[ 2 ] }; }

struct cord_end_frame {
    glm::dvec3 eye;     // środek ucha (koniec linki), układ wysięgnika
    glm::dvec3 into;    // od ucha w głąb linki
    glm::dvec3 side;    // X wkładki (w płaszczyźnie wkładki, prostopadle do linki)
};

cord_end_frame
cord_end_at( glm::dvec3 const &Eye, glm::dvec3 const &Into ) {
    cord_end_frame frame { Eye, glm::normalize( Into ), {} };
    // płaszczyzna wkładki pionowa przez linkę (sworzeń ucha poziomo, w poprzek linki); linka pionowa - wkładka w poprzek toru
    glm::dvec3 up { 0.0, 0.0, 1.0 };
    if( std::abs( glm::dot( up, frame.into ) ) > 0.95 ) { up = glm::dvec3 { 0.0, 1.0, 0.0 }; }
    frame.side = glm::normalize( up - frame.into * glm::dot( up, frame.into ) );
    return frame;
}

// kausza na końcu linki: lina stalowa 10 mm - 6305 (ściski 5290), linka Cu / brąz do ~5 mm - 6301-01, L35 - 6301-02 (złączka 6311);
// width - grubość wkładki (druga w tym samym uchu przesunięta o tyle wzdłuż sworznia)
struct cord_end_style {
    double tip;
    double bend;
    double width;
    std::string thimble;
    bool steel;
};

// kausza z liną: punkty od końca kutasika przez złączkę, czubek, obieg wkładki, z powrotem przez złączkę do wyjścia liny (oś linki
// za złączką); Fittings - wkładka i złączka. Style.steel - lina stalowa: zamiast złączki dwa ściski 5290 (żyły dłużej obok siebie)
std::vector<glm::dvec3>
cord_thimble( cord_end_frame const &End, double const Rope, cord_end_style const &Style, std::vector<catenary::cantilever_placement> &Fittings,
    std::string const &Clip = "5290-01" ) {
    auto const back { End.into * -1.0 };   // Z wkładki
    auto points { catenary_thimble_path( End.eye, End.into, End.side, Rope, Style.tip, Style.bend ) };
    auto const placed = [ &End, &back ]( std::string_view const Part, glm::dvec3 const &Position, double const Scale ) {
        catenary::cantilever_placement placement;
        placement.role = "cord_fitting";
        placement.part = Part;
        auto const y { glm::cross( back, End.side ) };
        for( int row = 0; row < 3; ++row ) {
            placement.position[ row ] = axis_of( Position, row );
            placement.rotation[ row * 3 + 0 ] = axis_of( End.side, row );
            placement.rotation[ row * 3 + 1 ] = axis_of( y, row );
            placement.rotation[ row * 3 + 2 ] = axis_of( back, row );
            placement.scale[ row ] = Scale;
        }
        return placement;
    };
    Fittings.push_back( placed( Style.thimble, End.eye, 1.0 ) );
    if( false == Style.steel ) {
        Fittings.push_back( placed( "6311-01", End.eye + End.into * catenary_crimp_at( Style.tip ), std::max( 1.0, Rope / kCrimpModelRope ) ) );
        return points;
    }
    // lina stalowa: dwa ściski 5290 zamiast złączki - żyły obok siebie dłużej, koniec za drugim ściskiem
    auto const last { points.size() - 1 };
    points[ last - 1 ] = points[ last - 1 ] + End.into * kSteelClipGap;
    points[ last ] = points[ last ] + End.into * kSteelClipGap;
    points[ 0 ] = points[ 0 ] + End.into * ( kSteelClipGap + 0.02 );
    for( auto const at : { catenary_crimp_at( Style.tip ), catenary_crimp_at( Style.tip ) + kSteelClipGap } ) { Fittings.push_back( placed( Clip, End.eye + End.into * at, 1.0 ) ); }
    return points;
}

// koniec liny odciągu na linie nośnej (karty 43-0311 ... 0326 poz. 3 i 10; Jan 2026-12-05): lina owinięta wokół liny nośnej na podkładce
// karbowanej 6303-7 (karta 30-6303: korytko pod linę, bez modelu - liczona w promieniu owinięcia) i spięta sama ze sobą dwiema złączkami
// kabłąkowymi 5270-3, jak przy kauszy. Pętla w płaszczyźnie prostopadłej do liny nośnej (biegnącej wzdłuż X wysięgnika). ZAŁOŻENIA: podkładka
// 1,5 mm, złączki od 4,5 cm za liną nośną, co kSteelClipGap. Punkty od wyjścia liny w stronę From do kutasika
double constexpr kMessengerPad { 0.0015 };
double constexpr kMessengerWrapTip { 0.045 };
std::vector<glm::dvec3>
cord_on_messenger( glm::dvec3 const &End, glm::dvec3 const &From, double const Rope, std::vector<catenary::cantilever_placement> &Fittings ) {
    auto const toward { From - End };
    if( glm::length( toward ) < 1e-6 ) { return {}; }
    cord_end_frame frame { End, glm::normalize( toward ), {} };
    glm::dvec3 const along { 1.0, 0.0, 0.0 };
    auto const side { glm::cross( along, frame.into ) };
    frame.side = glm::length( side ) > 1e-6 ? glm::normalize( side ) : cord_end_at( End, frame.into ).side;
    // bez modelu podkładki: kausza pusta (część "6303-07" nie istnieje - catenary_fittings jej nie postawi, ZAŁOŻENIE: zostaje sam obieg)
    std::vector<catenary::cantilever_placement> fittings;
    cord_end_style const wrap { .tip = kMessengerWrapTip, .bend = kMessengerRadius + kMessengerPad + Rope, .width = 0.0, .thimble = "6303-07", .steel = true };
    auto points { cord_thimble( frame, Rope, wrap, fittings, "5270-03" ) };
    for( auto const &fitting : fittings ) { if( fitting.part != "6303-07" ) { Fittings.push_back( fitting ); } }
    std::ranges::reverse( points );
    return points;
}

// styl końca linki o promieniu Rope
cord_end_style
cord_end_style_of( double const Rope, bool const Steel ) {
    if( Steel && Rope >= kThimbleSteelRope ) { return { kThimbleSteelTip, kThimbleSteelBend, 0.016, "6305-01", true }; }
    if( Rope > kThimbleSmallRope ) { return { kCatenaryThimbleBigTip, kCatenaryThimbleBigBend, 0.012, "6301-02", false }; }
    return { kCatenaryThimbleSmallTip, kCatenaryThimbleSmallBend, 0.009, "6301-01", false };
}

// ---- odciągi prętowe słupów do ziemi (Jan 2026-12-01) --------------------------------------------------------------------------
// słup w scenerii: zero modelu (oś słupa na wysokości główki szyny + pole_lift), osie X / Y / Z modelu w scenerii (X wzdłuż toru -
// szerokość, Y od toru w głąb - głębokość, Z w górę), dane słupa podniesione jak wpis
struct guy_pole {
    glm::dvec3 base { 0.0 };
    std::array<glm::dvec3, 3> axes { { { 1.0, 0.0, 0.0 }, { 0.0, 0.0, 1.0 }, { 0.0, 1.0, 0.0 } } };
    catenary::cantilever_pole const *pole { nullptr };
};

// położenie jednego odciągu: zaczep na słupie (ucho na sworzniu w otworze słupa albo obejma 1550), ucho na głowicy fundamentu
struct guy_layout {
    glm::dvec3 top { 0.0 };
    glm::dvec3 head { 0.0 };
    glm::dvec3 way { 1.0, 0.0, 0.0 };   // w planie od osi słupa do głowicy
    bool clamp { false };               // obejma 1550 (słup bez punktów "guy")
    double face { 0.0 };                // obejma: odległość lica słupa od osi w kierunku odciągu
    double nominal { 0.0 };             // długość odciągu z karty (między uchami)
    double tolerance { 0.0 };           // ile może się różnić (nakrętka rzymska, ±0,20 m w poziomie)
    std::string card;                   // 23-1540 / 33-1550 / 33-1560
    std::vector<std::string> problems;
};

// karta odciągu z nośności i odległości: 35 kN - 33-1550 (8,10 m w poziomie) albo skrócony 23-1540 (4,40 m); 22 kN - 33-1560 (5,40 m)
// (Katalog Konstrukcji Stalowych s. 44: wymiar A). Pion zawsze 7,10 m
double
guy_card_reach( catenary::pole_guy const &Guy, std::string &Card ) {
    if( Guy.load == 22 ) { Card = "33-1560"; return 5.40; }
    if( Guy.distance < 6.25 ) { Card = "23-1540"; return 4.40; }
    Card = "33-1550";
    return catenary::kGuyDistance;
}

// otwór w słupie pod odciąg: wybrany we wpisie albo ten, który najlepiej patrzy w stronę odciągu (przy równych - wyższy); w scenerii
glm::dvec3
guy_hole( guy_pole const &Pole, catenary::pole_guy const &Guy, glm::dvec3 const &Rail, glm::dvec3 const &Way, std::vector<std::string> &Problems ) {
    auto const &pole { *Pole.pole };
    auto const scene = [ &Pole ]( std::array<double, 3> const &Point ) {
        return Pole.base + Pole.axes[ 0 ] * Point[ 0 ] + Pole.axes[ 1 ] * Point[ 1 ] + Pole.axes[ 2 ] * Point[ 2 ]; };
    if( Guy.point > 0 && static_cast<std::size_t>( Guy.point ) <= pole.guys.size() ) { return scene( pole.guys[ static_cast<std::size_t>( Guy.point - 1 ) ] ); }
    if( Guy.point > 0 ) { Problems.push_back( std::format( "pole {} has no guy point {}, the best facing one is used", pole.name, Guy.point ) ); }
    auto best { -2.0 };
    glm::dvec3 chosen { scene( pole.guys.front() ) };
    for( auto const &hole : pole.guys ) {
        auto const point { scene( hole ) };
        glm::dvec3 const flat { point.x - Rail.x, 0.0, point.z - Rail.z };
        auto const facing { glm::length( flat ) > 1e-6 ? glm::dot( glm::normalize( flat ), Way ) : 0.0 };
        if( facing > best + 1e-3 || ( std::abs( facing - best ) <= 1e-3 && point.y > chosen.y ) ) {
            best = facing;
            chosen = point;
        }
    }
    return chosen;
}

// zaczep na słupie i głowica fundamentu. Odległość z wpisu liczy się w poziomie od ucha na słupie do ucha na głowicy (jak wymiar
// 8100 / 4400 / 5400 na kartach), głowica na wysokości główki szyny + pole_lift + wysokość z wpisu
guy_layout
guy_place( guy_pole const &Pole, catenary::pole_guy const &Guy ) {
    guy_layout layout;
    auto const &pole { *Pole.pole };
    auto const angle { Guy.heading * std::numbers::pi / 180.0 };
    layout.way = glm::dvec3 { std::cos( angle ), 0.0, std::sin( angle ) };
    auto const rail { Pole.base - Pole.axes[ 2 ] * pole.lift };     // oś słupa na wysokości główki szyny
    auto const headheight { pole.lift + Guy.height };              // głowica nad główką szyny
    auto const reach { guy_card_reach( Guy, layout.card ) };
    layout.nominal = std::hypot( reach, catenary::kGuyRise );
    layout.tolerance = 0.20 * reach / layout.nominal;
    if( false == pole.guys.empty() ) {
        layout.top = guy_hole( Pole, Guy, rail, layout.way, layout.problems );
    }
    else {
        // obejma 1550 na opasce: 7,10 m nad głowicą, na licu słupa w stronę odciągu, najwyżej 0,15 m pod wierzchem słupa
        layout.clamp = true;
        auto height { headheight + catenary::kGuyRise };
        if( pole.top > 0.0 && height > pole.top - 0.15 ) {
            layout.problems.push_back( std::format( "the clamp would be {:.2f} m above the highest place on pole {}, it goes lower", height - pole.top + 0.15, pole.name ) );
            height = pole.top - 0.15;
        }
        auto const width { pole.width > 0.0 ? pole.width : pole.depth( height ) };
        layout.face = std::abs( glm::dot( layout.way, Pole.axes[ 0 ] ) ) * 0.5 * width + std::abs( glm::dot( layout.way, Pole.axes[ 1 ] ) ) * 0.5 * pole.depth( height );
        layout.top = rail + layout.way * ( layout.face + 0.05 ) + glm::dvec3 { 0.0, height, 0.0 };
    }
    layout.head = glm::dvec3 { layout.top.x, rail.y + headheight, layout.top.z } + layout.way * Guy.distance;
    if( auto const length { glm::length( layout.top - layout.head ) }; std::abs( length - layout.nominal ) > layout.tolerance + 1e-6 ) {
        layout.problems.push_back( std::format( "guy {} is {:+.2f} m off its length, more than the turnbuckle takes", layout.card, length - layout.nominal ) );
    }
    return layout;
}

// bryły odciągu (ZASTĘPCZE do czasu modeli Jana): pręty z uchami, nakrętka rzymska pośrodku, obejma albo nic (ucho w otworze),
// tuleje izolacyjne przy słupie, głowica fundamentu; do Steel, z daleka odcinek do Lines
void
guy_solid( guy_layout const &Layout, catenary::pole_guy const &Guy, std::vector<catenary::solid_vertex> &Steel, std::vector<catenary::vec3> &Lines ) {
    auto const along { Layout.head - Layout.top };
    auto const length { glm::length( along ) };
    if( length < 0.5 ) { return; }
    auto const dir { along / length };
    auto const radius { Guy.load == 22 ? 0.010 : 0.012 };
    add_tube( Steel, { Layout.top + dir * 0.06, Layout.head - dir * 0.06 }, radius );
    add_box( Steel, Layout.top + dir * 0.04, dir, 0.10, 0.05 );                         // ucho M24 przy słupie
    add_box( Steel, Layout.head - dir * 0.04, dir, 0.10, 0.05 );                        // ucho M24 przy głowicy
    add_box( Steel, Layout.top + along * 0.5, dir, 0.30, 0.07 );                        // nakrętka rzymska
    if( Layout.clamp ) {
        glm::dvec3 const side { -Layout.way.z, 0.0, Layout.way.x };
        auto const back { Layout.top - Layout.way * ( 0.05 + Layout.face ) };
        add_box( Steel, back + Layout.way * Layout.face, side, 2.0 * Layout.face + 0.10, 0.06 );     // opaska przy licu
        add_box( Steel, Layout.top, Layout.way, 0.12, 0.08 );                                         // ucho obejmy
    }
    if( Guy.insulated ) {
        add_box( Steel, Layout.top + dir * 0.18, dir, 0.12, 0.05 );                     // tuleje izolacyjne (13-1570 / 1580)
    }
    add_box( Steel, Layout.head - glm::dvec3 { 0.0, 0.30, 0.0 }, Layout.way, 0.50, 0.50 );   // głowica fundamentu (23-1321 / 1322)
    Lines.emplace_back( Layout.top.x, Layout.top.y, Layout.top.z );
    Lines.emplace_back( Layout.head.x, Layout.head.y, Layout.head.z );
}

// wszystkie odciągi słupa; uwagi do logu raz (loading().notes w wywołującym)
void
pole_guys( guy_pole const &Pole, std::vector<catenary::pole_guy> const &Guys, std::string const &Label, std::set<std::string, std::less<>> &Notes,
           std::vector<catenary::solid_vertex> &Steel, std::vector<catenary::vec3> &Lines, std::vector<glm::dvec3> &Ends ) {
    if( Pole.pole == nullptr ) { return; }
    for( auto const &guy : Guys ) {
        auto const layout { guy_place( Pole, guy ) };
        Ends.push_back( layout.top );
        Ends.push_back( layout.head );
        for( auto const &problem : layout.problems ) {
            if( Notes.insert( Label + problem ).second ) { WriteLog( ( "Catenary: " + Label + problem ).c_str() ); }
        }
        guy_solid( layout, guy, Steel, Lines );
    }
}

std::string arrester_skin( std::string const &Fitting, std::string const &Skin, std::string const &Default );
// tekstura wskaźnika We z wpisu podwieszenia (wariant zużycia od 1; spoza zakresu - pierwszy)
std::string sign_skin( std::string_view const Sign, int const Skin ) {
    auto const *kind { catenary::sign_named( Sign ) };
    if( kind == nullptr ) { return "none"; }
    auto const variant { std::clamp( Skin, 1, catenary::sign_skins( *kind ) ) };
    return kind->skins[ static_cast<std::size_t>( variant - 1 ) ];
}
// sztywna linka (Cu 9812-6): krzywa Béziera od A w kierunku TowardA do B, wchodząca w B w kierunku IntoB, z lekkim zwisem
std::vector<glm::dvec3> stiff_cable( glm::dvec3 const &A, glm::dvec3 const &TowardA, glm::dvec3 const &B, glm::dvec3 const &IntoB );

// płaskownik wskaźnika We (część "sign_bar" solvera, 20 x 2 mm) pionowo, na pręcie odciągu zagięty w hak nad nim
void sign_bar_solid( catenary::cantilever_placement const &Bar, std::function<glm::dvec3( glm::dvec3 const & )> const &ToScene, std::vector<catenary::solid_vertex> &Steel );

// bramka z pliku: słupy i dźwigar wstawione jako modele
struct scene_gantry {
    catenary::gantry data;
    std::string file;
    std::vector<TAnimModel *> parts;
    bool removed { false };
};
std::vector<scene_gantry> Gantries;

// tekstura części sieci (osprzęt, wysięgniki, urządzenia) z mapą -1, gdy wpis i plik nie podają własnej: ta sama, którą modele
// miały na sztywno (Jan 2026-11-01: modele przerobione na wymienną teksturę, warianty brudu jako tekstury)
// tekstura osprzętu bez własnej we wpisie: wariant "nowy" z zestawu siec_new / _used / _old / _extreme (Jan 2026-11-24: tekstury
// wymienne wysięgników). Dawnej wspólnej "siec" już nie ma (Jan 2026-11-28: bez obrazka świeciła na różowo) - nie jest brana nigdzie
std::string const &
fitting_default() {
    static std::string const skin { "siec_trakcyjna/siec_new" };
    return skin;
}

// tekstura osprzętu z wpisu: z zestawu siec_*; dawna sama "siec" (zapisana w starszych sceneriach) czytana jako siec_new, inna
// (pusta, tekstura bramki) - domyślna
std::string
fitting_skin( std::string const &Skin ) {
    if( Skin.compare( 0, 19, "siec_trakcyjna/siec" ) != 0 || Skin.size() == 19 ) { return fitting_default(); }
    return Skin;
}

// tekstura osprzętu wg stanu drutów łańcucha ("state": 0 nowe, 2 przejściowe, 1 zaśniedziałe) - dla izolatora sekcyjnego bez własnej
std::string
wire_state_skin( int const State ) {
    if( State == 1 ) { return "siec_trakcyjna/siec_old"; }
    if( State == 2 ) { return "siec_trakcyjna/siec_used"; }
    return fitting_default();
}

// kotwienie ciężarowe z pliku: słup kotwowy i urządzenie naprężające; końce drutów dla łańcuchów
struct scene_anchor {
    catenary::anchor data;
    std::string file;
    std::vector<TAnimModel *> parts;
    bool removed { false };
    bool solved { false };
    bool waiting { false };                     // słup w innym pliku, jeszcze niewczytanym: składa je attach_foreign_anchors
    std::array<double, 3> messenger { 0.0, 0.0, 0.0 };   // koniec liny nośnej (uchwyt krańcowy), współrzędne scenerii
    std::array<double, 3> contact { 0.0, 0.0, 0.0 };     // koniec przewodów jezdnych (środek między przewodami)
    bool has_messenger2 { false };              // druga lina nośna kończy się na swoim uchwycie (przęsło dociąga do niego dolną linę)
    std::array<double, 3> messenger2 { 0.0, 0.0, 0.0 };
    double temperature { 0.0 };                // temperatura, przy której złożono
    catenary::tensioner_result result;
    std::vector<catenary::solid_vertex> rope;  // lina jako bryła proceduralna (trójkąty, współrzędne scenerii); rysuje ją przęsło do kotwienia
    std::size_t rope_look { 0 };               // kubełek stali liny wg tekstury osprzętu (kRopeLooks)
    std::vector<glm::dvec3> guy_ends;          // odciągi własnego słupa: pary zaczep na słupie - ucho na głowicy
    // obrys urządzenia dla edytora (współrzędne scenerii): czoło słupa i rolka ruchoma na wysokości rolek, góra i spód kolumny ciężarów
    std::array<std::array<double, 3>, 4> shape { { { 0.0, 0.0, 0.0 }, { 0.0, 0.0, 0.0 }, { 0.0, 0.0, 0.0 }, { 0.0, 0.0, 0.0 } } };
};
std::vector<scene_anchor> Anchors;

// uszynienie grupowe z pliku: uchwyty 6120 na słupach podwieszeń; linę rysują przęsła łańcuchów między tymi słupami
struct scene_earthing {
    catenary::earthing data;
    std::string file;
    std::vector<TAnimModel *> parts;
    bool removed { false };
    // wyznaczone przy składaniu: słupy po kolei (wpisy stawiające słup), punkty liny na końcach z kotwieniem (zamiast uchwytu)
    // i punkt izolujący w przęśle do następnej sekcji (koniec "split")
    std::vector<std::size_t> path;
    std::map<std::size_t, glm::dvec3> anchored;     // słup -> koniec liny przy kotwieniu
    std::size_t split_next { static_cast<std::size_t>( -1 ) };
    glm::dvec3 split_from { 0.0 };
    glm::dvec3 split_to { 0.0 };   // końce łańcucha punktu izolującego (od strony tej sekcji / następnej)
    double length { 0.0 };                          // długość w planie po słupach
    std::map<std::size_t, std::vector<std::vector<glm::dvec3>>> tails;   // zawinięcia liny w zaciskach końców: słup -> odcinki
    std::map<std::size_t, std::vector<catenary::solid_vertex>> limiters; // zwiernik na słupie końca: przewody i bryły zastępcze
    // lista słupów wstawiona ręcznie (użytkownik 2026-11-22: przez bramki droga po łańcuchach się nie znajduje): odcinek k między
    // słupami, których nie łączy żadne przęsło łańcucha -> (łańcuch, przęsło), które rysuje jego linę (przęsło przy słupie k)
    std::map<std::size_t, std::pair<std::size_t, std::size_t>> loose;
};
std::vector<scene_earthing> Earthings;

// odłączniki z pliku (sam stan w obwodzie prądu, bez modelu): zmiana stanu podbija licznik, po którym obwód (catenary_power_scene)
// wie, że ma się przebudować
struct scene_disconnector {
    catenary::disconnector data;
    std::string file;
    bool removed { false };
    // przełączanie z animacją (event, klik - użytkownik 2026-11-29): pokazane położenie kołyski / noża i wajchy jako część pełnego obrotu
    // (0 zamknięty ... 1 uszyniony / otwarty bez styku uszyniającego); ujemne - wg stanu (bez animacji, np. po zmianie w edytorze)
    double shown { -1.0 };
    double redraw { 0.0 };          // czas od ostatniego przestawienia w czasie animacji
    bool closing { false };         // klik przy otwartym 7430: true - do zamkniętego, false - do uszynionego
};
std::vector<scene_disconnector> Disconnectors;
struct disconnector_scene {
    // modele odłączników z danych (kołyska, izolator, podstawa) -> numer odłącznika w Disconnectors: klik w wolnej kamerze
    std::map<TAnimModel const *, std::size_t> parts;
    std::size_t generation { 0 };
};
disconnector_scene &
disconnector_state() {
    static disconnector_scene state;
    return state;
}
// podstacje i kabiny sekcyjne nowej sieci (wpis "substation"); zmiana podbija disconnector_state().generation - obwód prądu się przebudowuje
struct scene_substation {
    catenary::substation data;
    std::string file;
    bool removed { false };
};
std::vector<scene_substation> Substations;

// pył shaderów (catenary_dust.h) leży według wysokości nad główką szyny słupa, na którym część siedzi (zero słupa; fundament
// poniżej zera). Słup najbliższy w planie punktowi Position, w promieniu 3 m: podwieszenia ze słupem, samodzielne kotwienia,
// słupy bramek z tego samego pliku sieci. false, gdy żadnego nie ma (część dostaje wtedy stałą wysokość z traction_dust.txt)
catenary::cantilever_catalog const *cantilevers();
bool drop_rail( catenary::suspension const &Data, catenary::cantilever_pole const &Pole, double &Rail );

// najbliższy w planie punkt słupa dotąd i wysokość szyny w nim
struct rail_search {
    glm::dvec3 const &position;
    double best { 3.0 * 3.0 };
    double rail { 0.0 };
    bool found { false };
    // whether a point at Point in plan would beat the nearest one so far (consider() takes only such)
    bool nearer( double const *Point ) const {
        auto const dx { Point[ 0 ] - position.x };
        auto const dz { Point[ 2 ] - position.z };
        return dx * dx + dz * dz < best;
    }
    void consider( double const *Point ) {
        auto const dx { Point[ 0 ] - position.x };
        auto const dz { Point[ 2 ] - position.z };
        auto const distance { dx * dx + dz * dz };
        if( distance < best ) { best = distance; rail = Point[ 1 ]; found = true; }
    }
};

void
suspension_rail( scene_suspension const &Suspension, std::string_view const File, catenary::cantilever_catalog const *Catalog, rail_search &Search ) {
    if( Suspension.removed || Suspension.file != File || false == Suspension.data.has_pole ) { return; }
    // the drop's point lies at the pole's in plan as well: a pole farther than the nearest so far is skipped before the
    // search for its gantry, which scans all the gantries (once per part, it made loading O(N^2))
    if( false == Search.nearer( Suspension.data.pole.data() ) ) { return; }
    // zwis bramki: punkt słupa jest w spodzie dźwigara, nie na główce szyny (Jan 2026-12-05: zwisy całe w śniegu, choć bramka na tej
    // wysokości bez niego) - szyna z nóg bramki, na której wisi
    if( auto const *pole { Catalog != nullptr ? Catalog->pole( Suspension.data.pole_type ) : nullptr }; pole != nullptr && false == pole->drop.empty() ) {
        if( double rail; drop_rail( Suspension.data, *pole, rail ) ) {
            std::array<double, 3> const point { Suspension.data.pole[ 0 ], rail, Suspension.data.pole[ 2 ] };
            Search.consider( point.data() );
        }
        return;
    }
    Search.consider( Suspension.data.pole.data() );
}

void
anchor_rail( scene_anchor const &Anchor, std::string_view const File, rail_search &Search ) {
    // na słupie podwieszenia albo bramki: ten słup jest już wyżej
    if( Anchor.removed || Anchor.file != File || false == Anchor.data.on.empty() || false == Anchor.data.gantry.empty() ) { return; }
    Search.consider( Anchor.data.pole.data() );
}

void
gantry_rail( scene_gantry const &Gantry, int const Mast, std::string_view const File, rail_search &Search ) {
    // pojedynczy wspornik: drugi punkt to koniec wspornika, nie słup
    if( Gantry.removed || Gantry.file != File || Gantry.data.masts[ Mast ].empty() ) { return; }
    Search.consider( Gantry.data.points[ Mast ].data() );
}

// the poles in plan while a catenary file is added or its cantilevers are assembled, also anew (pole_grid_scope). rail_near() and
// pole_group() look for the poles near a point for every part and every cantilever; a scan of all suspensions, anchors and
// gantries each time made loading O(N^2). The poles don't move meanwhile and gantries and anchors are only appended
// (add_gantry(), add_anchor() right after), so the grid holds every pole the scans would see. Outside a scope they scan
class pole_grid {
public:
    // in the order the scans go
    enum class owner { suspension, anchor, gantry };
    struct entry {
        owner kind;
        std::size_t index;
        int mast;
        auto operator<=>( entry const & ) const = default;
    };
    // the farthest distance asked for in plan: the 3 m of rail_search
    static constexpr double kReach { 3.0 };

    void add_suspension( std::size_t const Index ) {
        if( Suspensions[ Index ].data.has_pole ) { add( { owner::suspension, Index, 0 }, Suspensions[ Index ].data.pole.data() ); }
    }
    void add_anchor( std::size_t const Index ) {
        add( { owner::anchor, Index, 0 }, Anchors[ Index ].data.pole.data() );
    }
    void add_gantry( std::size_t const Index ) {
        for( int mast = 0; mast < 2; ++mast ) { add( { owner::gantry, Index, mast }, Gantries[ Index ].data.points[ mast ].data() ); }
    }
    // the beam of a gantry and its ends (gantry_beam_line()), once worked out: drop_gantry() needs them for every gantry
    struct beam_line {
        catenary::gantry_beam const *beam { nullptr };    // nullptr: a mast or the beam isn't in the catalogue
        std::array<double, 3> from {};
        std::array<double, 3> to {};
    };
    std::optional<beam_line> &beam( std::size_t const Index ) {
        if( beams.size() <= Index ) { beams.resize( Index + 1 ); }
        return beams[ Index ];
    }
    // the entries up to kReach from Position in plan (and some farther), in the order the scans go
    std::vector<entry> around( glm::dvec3 const &Position ) const { return points.around( Position.x, Position.z ); }

private:
    void add( entry const &Entry, double const *Point ) { points.add( Entry, Point[ 0 ], Point[ 2 ] ); }

    catenary::plan_grid<entry> points { kReach };
    std::vector<std::optional<beam_line>> beams;
};
// the grid while there is one (pole_grid_scope), nullptr otherwise
pole_grid *&
current_poles() {
    static pole_grid *current { nullptr };
    return current;
}

// the grid of all the poles there are now, used by rail_near() and pole_group() until the scope ends
class pole_grid_scope {
public:
    pole_grid_scope() {
        for( std::size_t index = 0; index < Suspensions.size(); ++index ) { grid.add_suspension( index ); }
        for( std::size_t index = 0; index < Anchors.size(); ++index ) { grid.add_anchor( index ); }
        for( std::size_t index = 0; index < Gantries.size(); ++index ) { grid.add_gantry( index ); }
        current_poles() = &grid;
    }
    ~pole_grid_scope() { current_poles() = previous; }
    pole_grid_scope( pole_grid_scope const & ) = delete;
    pole_grid_scope &operator=( pole_grid_scope const & ) = delete;

private:
    pole_grid grid;
    pole_grid *previous { current_poles() };
};

bool
rail_near( std::string const &File, glm::dvec3 const &Position, double &Rail ) {
    rail_search search { Position };
    auto const *catalog { cantilevers() };
    if( current_poles() != nullptr ) {
        for( auto const &entry : current_poles()->around( Position ) ) {
            using enum pole_grid::owner;
            switch( entry.kind ) {
                case suspension: { suspension_rail( Suspensions[ entry.index ], File, catalog, search ); break; }
                case anchor: { anchor_rail( Anchors[ entry.index ], File, search ); break; }
                case gantry: { gantry_rail( Gantries[ entry.index ], entry.mast, File, search ); break; }
            }
        }
    }
    else {
        for( auto const &suspension : Suspensions ) { suspension_rail( suspension, File, catalog, search ); }
        for( auto const &anchor : Anchors ) { anchor_rail( anchor, File, search ); }
        for( auto const &gantry : Gantries ) {
            for( int mast = 0; mast < 2; ++mast ) { gantry_rail( gantry, mast, File, search ); }
        }
    }
    if( search.found ) { Rail = search.rail; }
    return search.found;
}

// część wstawiona przez sieć: wysokość szyny jej słupa dla pyłu, o ile się znalazł
void
part_rail_near( TAnimModel *Model, std::string const &File, glm::dvec3 const &Position ) {
    double rail { 0.0 };
    if( rail_near( File, Position, rail ) ) { catenary_part_rail( Model, rail ); }
}

// bramka wieloprzęsłowa: przęsła (wpisy gantry) stykają się na wspólnych słupach - ten sam punkt (w planie do 0,05 m).
// Model wspólnego słupa stawia przęsło o najniższym numerze; true, gdy słup K przęsła Index stawia inne przęsło
bool
mast_shared_earlier( std::size_t const Index, int const K ) {
    auto const &point { Gantries[ Index ].data.points[ K ] };
    if( Gantries[ Index ].data.masts[ K ].empty() ) { return false; }
    for( std::size_t other = 0; other < Index && other < Gantries.size(); ++other ) {
        if( Gantries[ other ].removed ) { continue; }
        for( int k = 0; k < 2; ++k ) {
            if( Gantries[ other ].data.masts[ k ].empty() ) { continue; }
            auto const dx { Gantries[ other ].data.points[ k ][ 0 ] - point[ 0 ] };
            auto const dz { Gantries[ other ].data.points[ k ][ 2 ] - point[ 2 ] };
            if( dx * dx + dz * dz < 0.0025 ) { return true; }
        }
    }
    return false;
}

// przęsła, które mają słup we wskazanym punkcie (poza Except)
std::vector<std::size_t>
gantries_at( double const *Point, std::size_t const Except ) {
    std::vector<std::size_t> result;
    for( std::size_t other = 0; other < Gantries.size(); ++other ) {
        if( other == Except || Gantries[ other ].removed ) { continue; }
        for( int k = 0; k < 2; ++k ) {
            if( Gantries[ other ].data.masts[ k ].empty() ) { continue; }
            auto const dx { Gantries[ other ].data.points[ k ][ 0 ] - Point[ 0 ] };
            auto const dz { Gantries[ other ].data.points[ k ][ 2 ] - Point[ 2 ] };
            if( dx * dx + dz * dz < 0.0025 ) { result.push_back( other ); break; }
        }
    }
    return result;
}

// bramka, której słup Mast stoi w punkcie Point (oś słupa na wysokości główki szyny, w planie do 0,10 m); nullptr gdy żadna
catenary::gantry const *
gantry_at_mast( std::string_view const Mast, double const *Point ) {
    for( auto const &gantry : Gantries ) {
        if( gantry.removed ) { continue; }
        for( int k = 0; k < 2; ++k ) {
            if( gantry.data.masts[ k ] != Mast ) { continue; }
            auto const dx { gantry.data.points[ k ][ 0 ] - Point[ 0 ] };
            auto const dz { gantry.data.points[ k ][ 2 ] - Point[ 2 ] };
            if( dx * dx + dz * dz < 0.01 ) { return &gantry.data; }
        }
    }
    return nullptr;
}

scene_file *
file_named( std::string_view const Name ) {
    for( auto &file : known_files().list ) { if( file.name == Name ) { return &file; } }
    return nullptr;
}

// nazwa pliku do porównań: ukośniki w jedną stronę, małe litery (ścieżkę w "file" kotwienia ktoś mógł napisać inaczej niż w dyrektywie)
std::string file_key( std::string_view const Name ) {
    std::string key { Name };
    std::ranges::transform( key, key.begin(), []( unsigned char const C ) { return C == '\\' ? '/' : static_cast<char>( std::tolower( C ) ); } );
    return key;
}

// plik sieci, w którym stoi słup (albo bramka) kotwienia: "file" wpisu w pisowni, pod którą sceneria wczytała ten plik; bez "file" -
// plik kotwienia. Plik jeszcze niewczytany (albo żaden) - tak, jak go wpisano
std::string anchor_pole_file( std::string const &Wanted, std::string const &Own ) {
    if( Wanted.empty() ) { return Own; }
    auto const key { file_key( Wanted ) };
    for( auto const &file : known_files().list ) {
        if( file_key( file.name ) == key ) { return file.name; }
    }
    for( auto const &suspension : Suspensions ) {
        if( false == suspension.removed && file_key( suspension.file ) == key ) { return suspension.file; }
    }
    return Wanted;
}
std::string anchor_pole_file( scene_anchor const &Anchor ) { return anchor_pole_file( Anchor.data.file, Anchor.file ); }

// czy w scenie jest już cokolwiek z pliku File (słupy i bramki kotwień z innych plików wiąże się po wczytaniu wszystkich)
bool file_loaded( std::string_view const File ) {
    return std::ranges::any_of( Suspensions, [ & ]( scene_suspension const &Item ) { return Item.file == File; } )
        || std::ranges::any_of( Gantries, [ & ]( scene_gantry const &Item ) { return Item.file == File; } );
}
// wczytywanie sieci scenerii
struct scene_loading {
    // ile podwieszeń z początku listy jest już powiązanych i złożonych
    std::size_t resolved { 0 };
    // czy sceneria przeszła już inicjalizację (FirstInit); plik podwieszeń dołączony później jest wiązany od razu
    bool initialized { false };
    // world.planet: the placement the catenary of a scenery put onto a body was read with. the catenary works in the axes of the scenery,
    // as on the plane, and what it makes goes into the world through it (the spans as they're read, the parts by create_model()), also
    // when the temperature, the wind or a disconnector moves them after the load; none on the plane
    std::optional<world_geometry::scenery_placement> placement;
    // wpisy node sieci z plików scenerii przed FirstInit, po plikach w kolejności wczytania: dodawane razem tuż przed InitTraction,
    // jak plik z dyrektywy - wtedy kolejność wpisów w pliku nie ma znaczenia (łańcuch przed swoimi bramkami i kotwieniami)
    std::vector<std::pair<std::string, catenary::suspension_file>> pending;
    // uwagi solvera już wypisane do logu; ta sama uwaga dla tej samej karty idzie tylko raz, żeby nie zalać logu
    std::set<std::string, std::less<>> notes;
};
scene_loading &
loading() {
    static scene_loading state;
    return state;
}
// kotwienie na słupie albo bramce z pliku, który przy wczytywaniu scenerii jeszcze nie przyszedł
bool awaits_pole_file( scene_anchor const &Anchor ) {
    return false == loading().initialized && false == Anchor.data.file.empty() && ( false == Anchor.data.on.empty() || false == Anchor.data.gantry.empty() )
        && false == file_loaded( anchor_pole_file( Anchor ) );
}
// czas wczytywania sieci (użytkownik 2026-12-17: rozeznanie, ile dałaby binarna paczka gotowej sieci): pliki sieci i pierwsze
// powiązanie; modele - wstawianie części jako modeli scenerii (to zostaje i z paczką), przęsła - tworzenie przęseł z drutami
struct load_timing {
    bool running { false };
    bool scenery { false };     // wczytana sceneria (catenary_scene_loaded), nie same pliki sieci: tylko wtedy wpis w logu
    double files { 0.0 };       // s, pliki sieci (rozbiór i bramki, kotwienia, łańcuchy)
    double parse { 0.0 };       // s, z tego sam rozbiór tekstu
    double models { 0.0 };      // s, wszystkie części wstawione jako modele
    double spans { 0.0 };       // s, przęsła (TTraction) z drutami
    std::size_t model_count { 0 };
};
load_timing &
loadTiming() {
    static load_timing timing;
    return timing;
}
double
seconds_since( std::chrono::steady_clock::time_point const From ) {
    return std::chrono::duration<double>( std::chrono::steady_clock::now() - From ).count();
}
// część sieci jako model scenerii, z czasem wstawiania do pomiaru wczytywania
TAnimModel *
part_model( std::string const &Entry, glm::dvec3 const &Position ) {
    auto const start { std::chrono::steady_clock::now() };
    auto *model { simulation::State.create_model( Entry, "none", Position ) };
    if( false == loading().initialized ) {
        loadTiming().models += seconds_since( start );
        ++loadTiming().model_count;
    }
    return model;
}

// zasięg słupa, nogi bramki i dźwigara (Jan 2026-12-21, "gfx.catenary.far_supports yes" w eu07.ini): ostatnia faza LOD modelu Model jest
// wtedy widoczna do 2000 m (Model3d.cpp, assign_lod_ranges), a wpisy mają domyślne 1000 m. Model bez faz, mniejszy zasięg wpisany ręcznie
// i zasięg bez granicy (<= 0) zostają
double constexpr kSupportRange { 2000.0 };
double support_range( double const Range, std::string const &Model ) {
    if( false == Global.gfx_catenary_far_supports || Range < 1000.0 || Range >= kSupportRange ) { return Range; }
    return catenary_model_phases( Model ) ? kSupportRange : Range;
}

// fundament wylewany w wybranym wykonaniu / z wybraną teksturą (Jan 2026-12-02): końcówka "-0K" modelu albo "_K" tekstury z danych
// słupa podmieniona na Variant (1-4); 0, nazwa bez takiej końcówki albo fundament bez tekstury (palowy) - bez zmian
std::string foundation_variant( std::string const &Name, int const Variant, bool const Model ) {
    if( Variant < 1 || Variant > catenary::kFoundationVariants || Name.size() < 3 ) { return Name; }
    if( auto const last { Name.back() }; last < '0' || last > '9' ) { return Name; }
    auto const before { Name[ Name.size() - 2 ] };
    if( auto const fits { Model ? ( before == '0' && Name[ Name.size() - 3 ] == '-' ) : before == '_' }; false == fits ) { return Name; }
    auto out { Name };
    out.back() = static_cast<char>( '0' + Variant );
    return out;
}

// słup wpisu z katalogu, podniesiony o "pole_lift" wpisu (Jan 2026-12-01); kopia w Storage, gdy podniesiony. nullptr - brak typu
catenary::cantilever_pole const *
entry_pole( catenary::cantilever_catalog const &Catalog, std::string const &Type, double const Lift, catenary::cantilever_pole &Storage ) {
    auto const *pole { Catalog.pole( Type ) };
    if( pole == nullptr || Lift == 0.0 ) { return pole; }
    Storage = catenary::lifted_pole( *pole, Lift );
    return &Storage;
}

// katalog wysięgników: części, zestawy ramion i schematy kart (traction_cantilevers.txt) oraz słupy i mocowania
// (traction_supports.txt); czytany przy pierwszym użyciu
catenary::cantilever_catalog const *
cantilevers() {

    static catenary::cantilever_catalog catalog;
    static bool loaded { false };
    static bool good { false };
    if( false == loaded ) {
        loaded = true;
        std::vector<std::string> errors;
        auto const filename { data_directory() + "traction_cantilevers.txt" };
        good = catalog.load( filename, errors );
        if( false == good ) {
            ErrorLog( "Catenary: file \"" + filename + "\" is missing, cantilevers won't be assembled" );
        }
        // słupy i mocowania do słupów: osobny plik pisany ręcznie (generator go nie rusza), dopisywany do tego samego katalogu
        if( good ) {
            auto const supports { data_directory() + "traction_supports.txt" };
            if( false == catalog.load( supports, errors ) ) {
                ErrorLog( "Catenary: file \"" + supports + "\" is missing, cantilevers on poles won't be assembled" );
            }
        }
        for( auto const &error : errors ) {
            ErrorLog( error );
        }
    }
    return ( good ? &catalog : nullptr );
}

// zasady rozstawiania konstrukcji (traction_layout.txt); czytane przy pierwszym użyciu, brak pliku = pusta tablica
catenary::layout_tables const &
layout() {

    static catenary::layout_tables tables;
    if( static bool loaded { false }; false == loaded ) {
        loaded = true;
        std::vector<std::string> errors;
        if( auto const filename { data_directory() + "traction_layout.txt" }; false == tables.load( filename, errors ) ) {
            WriteLog( ( "Catenary: file \"" + filename + "\" is missing, spans won't be checked against the catalogue" ).c_str() );
        }
        for( auto const &error : errors ) { ErrorLog( error ); }
    }
    return tables;
}

std::string
text_number( double const Value, int const Precision = 4 ) {

    return std::format( "{:.{}f}", Value, Precision );
}

// składa wysięgnik podwieszenia z części katalogowych i wstawia części do scenerii jako egzemplarze modeli.
// zwraca liczbę wstawionych części; 0 gdy wysięgnika nie dało się złożyć
// Wire: oś przewodów jezdnych przy podwieszeniu, Rope: oś liny nośnej, Attach: pion przez zaczepy izolatorów,
// a przy wpisie ze słupem oś słupa na wysokości główki szyny. Umbrella: ustawienia strony parasola (tylko przy słupie);
// obrót zwisu na dźwigarze bramki względem płaszczyzny wysięgnika (stopnie; 0 do ok. 2° skosu - zwis idzie za wysięgnikiem)
double drop_turn( catenary::suspension const &Data, catenary::cantilever_pole const &Pole, double Heading );
// obrót dźwigara względem płaszczyzny wysięgnika zwisu (stopnie, bez progu 2°) - dla tego, co jedzie po dźwigarze (uchwyty uszynienia,
// wysięgniki 6132 / 4950 przesuwane wzdłuż dźwigara); 0 - zwis nie na dźwigarze
double drop_beam_turn( catenary::suspension const &Data, catenary::cantilever_pole const &Pole, double Heading );
// bramka, na której dźwigarze wisi zwis wpisu (nullptr, gdy żadna)
scene_gantry const *drop_gantry( catenary::suspension const &Data, catenary::cantilever_pole const &Pole );
// odciągi nóg bramek (Jan 2026-12-03): bryły rysuje przęsło łańcucha jak przy słupach, więc niesie je jedno podwieszenie na tej bramce
// (najniższy numer w łańcuchu); bramki z odciągami, które niesie podwieszenie Index
std::vector<std::size_t> gantries_carried( std::size_t Index );
void gantry_guys( scene_gantry const &Gantry, std::set<std::string, std::less<>> &Remarks, std::vector<catenary::solid_vertex> &Steel, std::vector<catenary::vec3> &Lines, std::vector<glm::dvec3> &Ends );
std::size_t suspension_named( std::string_view File, std::string_view Name );
bool second_net( scene_chain const &Chain, std::size_t Point );

scene_anchor *anchor_named( std::string_view File, std::string_view Name );
bool messenger_ends_early( scene_chain const &Chain, std::size_t End );

// miejsce podwieszenia w planie; false - nie ma go albo jest bez punktu
bool
suspension_plan( std::string_view const File, std::string_view const Name, glm::dvec2 &Point ) {
    auto const index { suspension_named( File, Name ) };
    if( index >= Suspensions.size() || false == Suspensions[ index ].data.has_at ) { return false; }
    Point = { Suspensions[ index ].data.at[ 0 ], Suspensions[ index ].data.at[ 2 ] };
    return true;
}

// droga wzdłuż łańcucha od podwieszenia środkowego (From) do podwieszenia Position
struct chain_walk {
    std::size_t from { 0 };
    std::size_t position { 0 };
    std::ptrdiff_t step { 1 };      // w którą stronę listy
    double along { 0.0 };
    glm::dvec2 current { 0.0 };     // podwieszenie Position w planie
    glm::dvec2 direction { 0.0 };   // ostatnie przęsło (od środkowego)
};

// false - brak miejsca któregoś podwieszenia po drodze
bool
walk_chain( scene_chain const &Chain, chain_walk &Walk ) {
    auto const &names { Chain.data.suspensions };
    glm::dvec2 previous;
    if( false == suspension_plan( Chain.file, names[ Walk.from ], previous ) ) { return false; }
    for( auto k { static_cast<std::ptrdiff_t>( Walk.from ) + Walk.step }; ; k += Walk.step ) {
        if( false == suspension_plan( Chain.file, names[ static_cast<std::size_t>( k ) ], Walk.current ) ) { return false; }
        Walk.along += glm::length( Walk.current - previous );
        if( k == static_cast<std::ptrdiff_t>( Walk.position ) ) { break; }
        previous = Walk.current;
    }
    Walk.direction = Walk.current - previous;
    return true;
}

// brakujące ciężary (Jan 2026-11-04, „od naciągu”): sieć po tej stronie kotwienia środkowego krótsza o skrócenie z urządzenia
// (sprężystość i zwis, tensioner_result::shortening na całej długości do kotwienia); punkt przy podwieszeniu idzie w stronę
// kotwienia środkowego proporcjonalnie do odległości od niego. Ciężary na gruncie - sieć bez naciągu, nie liczymy
double
walk_shortening( scene_chain const &Chain, chain_walk const &Walk ) {
    auto const &end { Walk.step > 0 ? Chain.data.anchor_end : Chain.data.anchor_start };
    auto const *anchor { end.empty() ? nullptr : anchor_named( Chain.file, end ) };
    if( anchor == nullptr || false == anchor->solved || anchor->result.grounded || false == ( anchor->result.shortening > 1e-6 ) ) { return 0.0; }
    // długość wzdłuż łańcucha od środkowego do końca liny nośnej na kotwieniu
    auto const &names { Chain.data.suspensions };
    double total { Walk.along };
    glm::dvec2 last { Walk.current };
    for( auto k { static_cast<std::ptrdiff_t>( Walk.position ) + Walk.step }; k >= 0 && k < static_cast<std::ptrdiff_t>( names.size() ); k += Walk.step ) {
        glm::dvec2 next;
        if( false == suspension_plan( Chain.file, names[ static_cast<std::size_t>( k ) ], next ) ) { break; }
        total += glm::length( next - last );
        last = next;
    }
    total += glm::length( glm::dvec2 { anchor->messenger[ 0 ], anchor->messenger[ 2 ] } - last );
    return total > 1.0 ? anchor->result.shortening * std::min( Walk.along / total, 1.0 ) : 0.0;
}

// droga od kotwienia środkowego łańcucha do podwieszenia Name; false - nie leży w tym łańcuchu (jako pierwsza sieć) albo łańcuch
// bez kotwienia środkowego
bool
walk_to_suspension( scene_chain const &Chain, std::string const &Name, chain_walk &Walk ) {
    if( Chain.data.middle.empty() ) { return false; }
    auto const &names { Chain.data.suspensions };
    auto const found { std::ranges::find( names, Name ) };
    auto const middle { std::ranges::find( names, Chain.data.middle ) };
    if( found == names.end() || middle == names.end() ) { return false; }
    Walk.position = static_cast<std::size_t>( found - names.begin() );
    Walk.from = static_cast<std::size_t>( middle - names.begin() );
    Walk.step = Walk.position > Walk.from ? 1 : -1;
    return false == second_net( Chain, Walk.position );
}

// przesuw wysięgnika wzdłuż sieci od temperatury (Głowacki s. 110: sieć skompensowana, wysięgniki obrotowe): w łańcuchu z kotwieniem
// środkowym lina nośna przy podwieszeniu przesuwa się o α·L·(t - 10 °C) od kotwienia środkowego (L - odległość od niego wzdłuż
// łańcucha, +10 °C - stan zerowy montażu). Bez kotwienia środkowego nie liczymy (Jan 2026-10-31: wtedy sieć i tak jest źle
// powieszona). Shift - przesunięcie poziome w scenerii; false, gdy podwieszenie nie leży w takim łańcuchu (jako pierwsza sieć)
bool
swing_shift( scene_suspension const &Suspension, glm::dvec3 &Shift ) {
    Shift = glm::dvec3 { 0.0 };
    auto const &name { Suspension.data.name };
    if( name.empty() ) { return false; }
    for( auto const &chain : Chains ) {
        chain_walk walk;
        if( chain.removed || chain.file != Suspension.file || false == walk_to_suspension( chain, name, walk ) ) { continue; }
        if( walk.position == walk.from ) { return true; }
        // odległość wzdłuż łańcucha od podwieszenia środkowego i kierunek ostatniego przęsła (od środkowego)
        if( false == walk_chain( chain, walk ) ) { return false; }
        if( glm::length( walk.direction ) < 1e-3 ) { return true; }
        // rozszerzalność liny nośnej: miedź (brąz) 17e-6, aluminium 23e-6 [1/K]
        auto const alpha { chain.data.material == "al" ? 23e-6 : 17e-6 };
        auto const shift { alpha * walk.along * ( Global.AirTemperature - 10.0 ) - walk_shortening( chain, walk ) };
        auto const unit { glm::normalize( walk.direction ) * shift };
        Shift = { unit.x, 0.0, unit.y };
        return true;
    }
    return false;
}

bool chain_point( scene_chain const &Chain, std::size_t Point, double *Wire, double *Rope, bool &Anchored );
std::size_t chain_points( scene_chain const &Chain );

// suma jednostkowych kierunków (od poprzedniego do następnego) z punktu łańcucha Point (Here - jego lina) do sąsiadów
glm::dvec2
neighbour_direction_sum( scene_chain const &Chain, std::size_t const Point, double const *Here ) {
    std::array<double, 3> wire;
    std::array<double, 3> rope;
    bool anchored;
    glm::dvec2 sum { 0.0 };
    for( auto const step : { -1, 1 } ) {
        auto const other { static_cast<long>( Point ) + step };
        if( other < 0 || other >= static_cast<long>( chain_points( Chain ) ) ) { continue; }
        if( false == chain_point( Chain, static_cast<std::size_t>( other ), wire.data(), rope.data(), anchored ) ) { continue; }
        glm::dvec2 const toward { rope[ 0 ] - Here[ 0 ], rope[ 2 ] - Here[ 2 ] };
        if( glm::length( toward ) < 1e-3 ) { continue; }
        // oba kierunki zgodnie (od poprzedniego do następnego)
        auto const unit { glm::normalize( toward ) };
        sum = glm::dvec2 { sum.x + unit.x * step, sum.y + unit.y * step };
    }
    return sum;
}

// kierunek liny nośnej przy podwieszeniu (poziomo, w scenerii): dwusieczna kierunków do sąsiednich punktów łańcucha, w którym
// podwieszenie trzyma linę (pierwsza sieć); przy końcu łańcucha - kierunek do jedynego sąsiada (kotwienie albo podwieszenie)
bool
rope_direction( scene_suspension const &Suspension, glm::dvec2 &Direction ) {
    auto const &name { Suspension.data.name };
    if( name.empty() ) { return false; }
    for( auto const &chain : Chains ) {
        if( chain.removed || chain.file != Suspension.file ) { continue; }
        auto const &names { chain.data.suspensions };
        auto const found { std::ranges::find( names, name ) };
        if( found == names.end() ) { continue; }
        auto const position { static_cast<std::size_t>( found - names.begin() ) };
        if( second_net( chain, position ) ) { continue; }
        auto const point { position + ( chain.data.anchor_start.empty() ? 0u : 1u ) };
        std::array<double, 3> wire;
        std::array<double, 3> here;
        if( bool anchored; false == chain_point( chain, point, wire.data(), here.data(), anchored ) ) { return false; }
        auto const sum { neighbour_direction_sum( chain, point, here.data() ) };
        if( glm::length( sum ) < 1e-6 ) { return false; }
        Direction = glm::normalize( sum );
        return true;
    }
    return false;
}

// część, która zostaje przy obrocie wysięgnika na zawiasach (słup, fundament, mocowania z tyłami, konsole, pręty odciągu)
bool
swing_fixed( std::string const &Role ) {
    auto const ends = [ &Role ]( std::string_view const Tail ) { return Role.ends_with( Tail ); };
    // odgromnik siedzi na słupie (Jan 2026-12-06: obracał się z wysięgnikiem od temperatury)
    return Role == "pole" || Role == "foundation" || Role == "arrester" || ends( "_mount" ) || ends( "_back" ) || ends( "_console" ) || ends( "_rod" );
}

// ---- rozbiórka sieci (użytkownik 2026-11-23: linie z rozebraną siecią) ---------------------------------------------------------
// stan słupa: jego wyjątek albo najdalej posunięty stan łańcuchów, w których jest (0 - kompletny ... 3 - sam słup)
int
suspension_dismantled( scene_suspension const &Suspension ) {
    if( Suspension.data.dismantled >= 0 ) { return Suspension.data.dismantled; }
    auto state { 0 };
    if( Suspension.data.name.empty() ) { return state; }
    for( auto const &chain : Chains ) {
        if( chain.removed || chain.file != Suspension.file ) { continue; }
        if( std::ranges::find( chain.data.suspensions, Suspension.data.name ) != chain.data.suspensions.end() ) { state = std::max( state, chain.data.dismantled ); }
    }
    return state;
}

// liczba z [0, 1) stała dla nazwy słupa (FNV-1a), Salt - osobne losowanie
double
dismantle_random( std::string const &Name, std::uint32_t const Salt ) {
    std::uint32_t hash { 2166136261u ^ Salt };
    for( unsigned char const letter : Name ) { hash = ( hash ^ letter ) * 16777619u; }
    return static_cast<double>( hash & 0xffffffu ) / static_cast<double>( 0x1000000u );
}

// stała losowość linek z miejsca w scenerii (Jan 2026-12-05: linkom proceduralnym brakowało losowości): [0, 1) z punktu At
// (centymetry) i Salt - ta sama linka w tym samym miejscu zawsze tak samo
double
cord_random( glm::dvec3 const &At, std::uint32_t const Salt ) {
    auto const cm = []( double const Value ) { return std::llround( Value * 100.0 ); };
    return dismantle_random( std::format( "{}:{}:{}", cm( At.x ), cm( At.y ), cm( At.z ) ), Salt );
}

bool
role_ends( std::string_view const Role, std::string_view const Tail ) {
    return Role.ends_with( Tail );
}

bool
role_starts( std::string_view const Role, std::string_view const Head ) {
    return Role.starts_with( Head );
}

// część, która zostaje na gołym słupie: słup, fundament, mocowania z tyłami, prętami, zawiasami i konsolami (stal przykręcona do słupa)
bool
pole_fitting( std::string const &Role ) {
    return Role == "pole" || Role == "foundation" || role_ends( Role, "_mount" ) || role_ends( Role, "_back" ) || role_ends( Role, "_rod" )
        || role_ends( Role, "_hinge" ) || role_ends( Role, "_console" );
}

// uchwyty liny nośnej i przewodów (mosiądz, miedź - złomiarze zabierają pierwsze; użytkownik 2026-11-23)
bool
wire_fitting( std::string const &Role ) {
    return role_starts( Role, "messenger" ) || role_starts( Role, "cord" ) || role_starts( Role, "arms" ) || role_starts( Role, "second" )
        || role_starts( Role, "contact" ) || role_starts( Role, "link" ) || role_starts( Role, "registration" ) || role_starts( Role, "wire" );
}

// część zwisająca pionowo w dół ze swojego zaczepu (zero modelu): obrót wokół osi wzdłuż toru, kierunek części - od jej zera do części
// Toward (początek roli; odciąg pomocniczy -> ramiona na jego końcu, izolator ukośnika -> ukośnik, izolator odciągu -> odciąg)
void
hang_part( catenary::cantilever_result &Result, std::string_view const Role, char const *Toward, char const *With = nullptr, double const Tilt = 0.0 ) {
    auto *steady { static_cast<catenary::cantilever_placement *>( nullptr ) };
    auto *head { static_cast<catenary::cantilever_placement *>( nullptr ) };
    catenary::cantilever_placement const *end { nullptr };
    for( auto &placement : Result.parts ) {
        if( placement.role == Role ) { steady = &placement; }
        else if( With != nullptr && placement.role == With ) { head = &placement; }
        else if( end == nullptr && placement.role == Toward ) { end = &placement; }
    }
    if( steady == nullptr || end == nullptr ) { return; }
    auto const dy { end->position[ 1 ] - steady->position[ 1 ] };
    auto const dz { end->position[ 2 ] - steady->position[ 2 ] };
    if( std::hypot( dy, dz ) < 1e-3 ) { return; }
    // oś rury w modelu: kolumna obrotu najbliższa kierunkowi zaczep - ramiona (ze znakiem w tę stronę)
    auto const &rotation { steady->rotation };
    auto best { 0 };
    auto bestdot { 0.0 };
    for( int column = 0; column < 3; ++column ) {
        auto const dot { rotation[ 3 + column ] * dy + rotation[ 6 + column ] * dz };
        if( std::abs( dot ) > std::abs( bestdot ) ) { bestdot = dot; best = column; }
    }
    auto const sign { bestdot < 0.0 ? -1.0 : 1.0 };
    // pionowo w dół, odchylone o Tilt [stopnie] od słupa (Y układu wysięgnika idzie do słupa: od słupa to -Y)
    auto const angle { -0.5 * std::numbers::pi - Tilt * std::numbers::pi / 180.0 - std::atan2( sign * rotation[ 6 + best ], sign * rotation[ 3 + best ] ) };
    auto const c { std::cos( angle ) };
    auto const s { std::sin( angle ) };
    // obrót wokół osi wzdłuż toru przez Pivot: zaczep części, a z głowicą (teowniki: odciąg pomocniczy na głowicy 4350-01 przypiętej do
    // opaski 4350-02 na ukośniku; użytkownik 2026-11-24) - zero głowicy, która obraca się razem z nim
    auto const pivoty { head != nullptr ? head->position[ 1 ] : steady->position[ 1 ] };
    auto const pivotz { head != nullptr ? head->position[ 2 ] : steady->position[ 2 ] };
    for( auto *placement : { steady, head } ) {
        if( placement == nullptr ) { continue; }
        auto &r { placement->rotation };
        for( int column = 0; column < 3; ++column ) {
            auto const y { r[ 3 + column ] };
            auto const z { r[ 6 + column ] };
            r[ 3 + column ] = c * y - s * z;
            r[ 6 + column ] = s * y + c * z;
        }
        auto const y { placement->position[ 1 ] - pivoty };
        auto const z { placement->position[ 2 ] - pivotz };
        placement->position[ 1 ] = pivoty + c * y - s * z;
        placement->position[ 2 ] = pivotz + s * y + c * z;
    }
}

// kąt (w płaszczyźnie Y-Z układu wysięgnika) osi modelu części: kolumna obrotu najbliższa kierunkowi (Dy, Dz), zwrócona w jego stronę
double
axis_angle( catenary::cantilever_placement const &Placement, double const Dy, double const Dz ) {
    auto const &r { Placement.rotation };
    auto best { 0 };
    auto bestdot { 0.0 };
    for( int column = 0; column < 3; ++column ) {
        auto const dot { r[ 3 + column ] * Dy + r[ 6 + column ] * Dz };
        if( std::abs( dot ) > std::abs( bestdot ) ) { bestdot = dot; best = column; }
    }
    auto const sign { bestdot < 0.0 ? -1.0 : 1.0 };
    return std::atan2( sign * r[ 6 + best ], sign * r[ 3 + best ] );
}

// linka (część rozciągana): oś rozciągnięcia - kolumna obrotu, której skala różni się od dwóch pozostałych (Y albo Z), i jej koniec
int
stretch_axis( catenary::cantilever_placement const &Placement ) {
    auto const &scale { Placement.scale };
    return ( std::abs( scale[ 1 ] - scale[ 0 ] ) > 1e-9 && std::abs( scale[ 2 ] - scale[ 0 ] ) < 1e-9 ) ? 1 : 2;
}

glm::dvec3
stretch_end( catenary::cantilever_placement const &Placement, double const Length ) {
    auto const axis { stretch_axis( Placement ) };
    auto const &r { Placement.rotation };
    auto const span { Placement.scale[ axis ] * Length };
    return { Placement.position[ 0 ] + r[ axis ] * span, Placement.position[ 1 ] + r[ 3 + axis ] * span, Placement.position[ 2 ] + r[ 6 + axis ] * span };
}

// ta sama linka rozciągnięta od From do To: oś rozciągnięcia na kierunek, X możliwie wzdłuż toru (jak w solverze)
void
stretch_between( catenary::cantilever_placement &Placement, glm::dvec3 const &From, glm::dvec3 const &To, double const Length ) {
    auto const axis { stretch_axis( Placement ) };
    auto const span { glm::length( To - From ) };
    auto const along { span > 1e-6 ? ( To - From ) / span : glm::dvec3 { 0.0, 0.0, -1.0 } };
    auto xaxis { glm::dvec3 { 1.0, 0.0, 0.0 } - along * along.x };
    xaxis = glm::length( xaxis ) < 1e-6 ? glm::dvec3 { 0.0, 1.0, 0.0 } : glm::normalize( xaxis );
    // układ prawoskrętny: Z = X x Y
    auto const other { axis == 2 ? glm::cross( along, xaxis ) : glm::cross( xaxis, along ) };
    std::array<glm::dvec3, 3> const columns { xaxis, axis == 1 ? along : other, axis == 2 ? along : other };
    for( int column = 0; column < 3; ++column ) {
        Placement.rotation[ column ] = columns[ column ].x;
        Placement.rotation[ 3 + column ] = columns[ column ].y;
        Placement.rotation[ 6 + column ] = columns[ column ].z;
    }
    Placement.position[ 0 ] = From.x; Placement.position[ 1 ] = From.y; Placement.position[ 2 ] = From.z;
    Placement.scale[ axis ] = span / ( Length > 1e-6 ? Length : 1.0 );
}

// obrót części odciągu pomocniczego (z ramionami, ich uchwytami i uchwytem linki) o Angle wokół osi wzdłuż toru przez (Pivoty, Pivotz);
// Below - przesunięcie wszystkiego poza zaczepem (stary układ „pod ukośnikiem”)
void
turn_steady( catenary::cantilever_result &Result, double const Angle, double const Pivoty, double const Pivotz, double const Belowy = 0.0, double const Belowz = 0.0 ) {
    auto const c { std::cos( Angle ) };
    auto const s { std::sin( Angle ) };
    for( auto &placement : Result.parts ) {
        auto const &role { placement.role };
        // uchwyty przewodów wprost na rurze odciągu (120x „z”, Jan 2026-12-06: w sieci w budowie zostawały w powietrzu) i jej koniec też
        if( role != "steady" && role != "steady_head" && role != "steady_end" && false == role_starts( role, "arms" ) && role != "cord_clamp" && role != "second_clamp"
            && false == role_starts( role, "contact_clamp" ) ) { continue; }
        auto &r { placement.rotation };
        for( int column = 0; column < 3; ++column ) {
            auto const y { r[ 3 + column ] };
            auto const z { r[ 6 + column ] };
            r[ 3 + column ] = c * y - s * z;
            r[ 6 + column ] = s * y + c * z;
        }
        auto const y { placement.position[ 1 ] - Pivoty };
        auto const z { placement.position[ 2 ] - Pivotz };
        placement.position[ 1 ] = Pivoty + c * y - s * z + ( role == "steady_head" ? 0.0 : Belowy );
        placement.position[ 2 ] = Pivotz + s * y + c * z + ( role == "steady_head" ? 0.0 : Belowz );
    }
}

double constexpr kTiedCord { 0.20 };   // m - linka podwiązanego odciągu pomocniczego skrócona do minimum (Jan 2026-12-06: 20 cm, żeby
                                        // zmieściła się kausza przy uchwycie liny; było 0,06)
double constexpr kTiedWrapAside { 0.06 };   // m - owinięcie naddatku obok obejmy 4210, w stronę słupa (na oko)
double constexpr kTiedTail { 0.35 };        // m - najkrótszy zwisający koniec naddatku (Jan: kilkadziesiąt cm, na oko)
double constexpr kTiedClampMargin { 0.10 };   // m - obejma 4210 podwiązanego odciągu najdalej tyle od końca rury (ZAŁOŻENIE)

// punkt części (Y, Z w jej układzie) w układzie wysięgnika, w płaszczyźnie Y-Z
glm::dvec2
part_point( catenary::cantilever_placement const &Placement, double const Y, double const Z ) {
    auto const &r { Placement.rotation };
    return { Placement.position[ 1 ] + r[ 4 ] * Y + r[ 5 ] * Z, Placement.position[ 2 ] + r[ 7 ] * Y + r[ 8 ] * Z };
}

// obrót jednej części o Angle wokół osi wzdłuż toru przez punkt Pivot (Y, Z)
void
turn_part( catenary::cantilever_placement &Placement, double const Angle, glm::dvec2 const &Pivot ) {
    auto const c { std::cos( Angle ) };
    auto const s { std::sin( Angle ) };
    auto &r { Placement.rotation };
    for( int column = 0; column < 3; ++column ) {
        auto const y { r[ 3 + column ] };
        auto const z { r[ 6 + column ] };
        r[ 3 + column ] = c * y - s * z;
        r[ 6 + column ] = s * y + c * z;
    }
    auto const y { Placement.position[ 1 ] - Pivot.x };
    auto const z { Placement.position[ 2 ] - Pivot.y };
    Placement.position[ 1 ] = Pivot.x + c * y - s * z;
    Placement.position[ 2 ] = Pivot.y + s * y + c * z;
}

glm::dvec2
turned( glm::dvec2 const &Point, double const Angle, glm::dvec2 const &Pivot ) {
    auto const c { std::cos( Angle ) };
    auto const s { std::sin( Angle ) };
    auto const offset { Point - Pivot };
    return Pivot + glm::dvec2 { c * offset.x - s * offset.y, s * offset.x + c * offset.y };
}

// odciąg pomocniczy podniesiony tak, że punkt Tie (w układzie zaczepu odciągu) jest Gap nad jego osią: kąt osi, stopa prostopadłej
// z Tie na oś i początek linki (Above nad osią). false - za blisko zaczepu
struct steady_lift { double angle { 0.0 }; glm::dvec2 foot; glm::dvec2 start; };

bool
lift_steady( glm::dvec2 const &Pivot, glm::dvec2 const &Tie, double const Above, double const Gap, steady_lift &Lift ) {
    auto const target { Tie - Pivot };
    auto const distance { glm::length( target ) };
    if( distance < Above + Gap + 1e-3 ) { return false; }
    // z dwóch rozwiązań to z punktem podwiązania nad osią odciągu
    Lift.angle = std::atan2( target.y, target.x ) + std::asin( ( Above + Gap ) / distance );
    glm::dvec2 const direction { std::cos( Lift.angle ), std::sin( Lift.angle ) };
    Lift.foot = Pivot + direction * glm::dot( target, direction );
    Lift.start = Lift.foot + glm::dvec2 { direction.y, -direction.x } * Above;
    return true;
}

// podwiązanie odciągu pomocniczego w płaszczyźnie wysięgnika (tie_steady)
struct steady_tie {
    glm::dvec2 pivot { 0.0 };       // zaczep odciągu
    glm::dvec2 hook { 0.0 };        // uchwyt liny: punkt zawieszenia i mocowanie linki
    glm::dvec2 end { 0.0 };
    glm::dvec2 tie { 0.0 };         // punkt podwiązania: koniec linki
    double above { 0.0 };           // początek linki nad osią odciągu
    double reach { 0.0 };           // najdalsze miejsce obejmy 4210 na rurze, gdy ma granicę
    double swing { 0.0 };           // obrót uchwytu liny
    steady_lift lift;
    bool limited { false };
    bool pulled { false };          // uchwyt liny ciągnięty linką
};

// uchwyt i odciąg ustawiają się nawzajem: kilka przybliżeń wystarcza (linka krótka, kąty małe); false - nie do podwiązania
bool
settle_tie( steady_tie &Tie ) {
    auto &lift { Tie.lift };
    for( int step = 0; step < 8; ++step ) {
        if( false == lift_steady( Tie.pivot, Tie.tie, Tie.above, kTiedCord, lift ) ) { return false; }
        if( Tie.limited && glm::length( lift.foot - Tie.pivot ) > Tie.reach ) {
            glm::dvec2 const direction { std::cos( lift.angle ), std::sin( lift.angle ) };
            lift.foot = Tie.pivot + direction * Tie.reach;
            lift.start = lift.foot + glm::dvec2 { direction.y, -direction.x } * Tie.above;
        }
        if( false == Tie.pulled ) { break; }
        Tie.swing = std::atan2( lift.start.y - Tie.hook.y, lift.start.x - Tie.hook.x ) - std::atan2( Tie.end.y - Tie.hook.y, Tie.end.x - Tie.hook.x );
        Tie.tie = turned( Tie.end, Tie.swing, Tie.hook );
    }
    return true;
}

// 1,5 zwoju wokół pręta o osi Axis i promieniu Radius (zwoje przesuwają się o Pitch wzdłuż osi), od strony From
void
wrap_round( std::vector<glm::dvec3> &Path, glm::dvec3 const &Centre, glm::dvec3 const &Axis, glm::dvec3 const &From, double const Radius, double const Pitch ) {
    auto normal { From - Centre - Axis * glm::dot( From - Centre, Axis ) };
    normal = glm::length( normal ) > 1e-6 ? glm::normalize( normal ) : glm::dvec3 { 0.0, 0.0, 1.0 };
    auto const side { glm::length( glm::cross( Axis, normal ) ) > 1e-6 ? glm::normalize( glm::cross( Axis, normal ) ) : glm::dvec3 { 1.0, 0.0, 0.0 } };
    int constexpr steps { 12 };
    for( int k = 0; k <= steps; ++k ) {
        auto const angle { 3.0 * std::numbers::pi * k / steps };
        Path.push_back( Centre + normal * ( Radius * std::cos( angle ) ) + side * ( Radius * std::sin( angle ) ) + Axis * ( Pitch * k / steps ) );
    }
}

// luźny koniec linki: kawałki jak Cord wzdłuż Path. Cord to kopia: kawałki dokładane do Result.parts przenoszą ich tablicę w pamięci,
// razem z linką
void
put_slack_cord( catenary::cantilever_result &Result, catenary::cantilever_placement const Cord, std::vector<glm::dvec3> const &Path, double const Length ) { // NOSONAR(cpp:S6032) kopia potrzebna, jak wyżej
    for( std::size_t k = 1; k < Path.size(); ++k ) {
        if( glm::length( Path[ k ] - Path[ k - 1 ] ) < 1e-4 ) { continue; }
        auto loose { Cord };
        loose.role = "cord_slack";
        stretch_between( loose, Path[ k - 1 ], Path[ k ], Length );
        Result.parts.push_back( loose );
    }
}

// odciąg pomocniczy podwiązany (użytkownik 2026-11-28): zostaje na swoim uchu na ukośniku i jest podciągnięty linką - tą samą co zwykle,
// od uchwytu 4210 do dolnego mocowania uchwytu liny nośnej - skróconą do minimum; naddatek linki wisi luzem obok z miejsca podwiązania.
// Odciąg zwykle jest dłuższy niż odległość ucha od uchwytu liny, więc uchwyt 4210 zsunięty po rurze pod to mocowanie (inaczej końcówka
// weszłaby w uchwyt liny), a odciąg przechodzi kTiedCord pod nim. Uchwyt liny bez liny wisi na uchu, ciągnięty linką: ucho, mocowanie
// i linka w jednej prostej (jak w pełnym złożeniu - "hang" solvera). Linki w V: tylko jedna, do punktu "end" uchwytu liny.
// false - złożenie bez linki z uchwytem 4210 (niczego nie zmienia)
bool
tie_steady( catenary::cantilever_result &Result ) {
    auto const find = [ &Result ]( std::string_view const Role ) -> catenary::cantilever_placement * {
        for( auto &placement : Result.parts ) { if( placement.role == Role ) { return &placement; } }
        return nullptr; };
    auto const *catalog { cantilevers() };
    auto const *cord { find( "cord" ) };
    auto const *cordpart { cord != nullptr && catalog != nullptr ? catalog->part( cord->part ) : nullptr };
    if( find( "steady" ) == nullptr || find( "cord_clamp" ) == nullptr || cordpart == nullptr ) { return false; }
    // uchwyt liny z punktami zawieszenia i mocowania linki
    auto const *clampat { find( "messenger_clamp" ) };
    auto const *clamppart { clampat != nullptr ? catalog->part( clampat->part ) : nullptr };
    auto const hangs { clamppart != nullptr && std::hypot( clamppart->hook[ 0 ] - clamppart->end[ 0 ], clamppart->hook[ 1 ] - clamppart->end[ 1 ] ) > 1e-4 };
    // linki w V: zostaje jedna, do mocowania uchwytu liny
    auto const vee { find( "cord_2" ) != nullptr && hangs };
    if( vee ) { std::erase_if( Result.parts, []( catenary::cantilever_placement const &Placement ) { return Placement.role == "cord_2"; } ); }
    auto *steady { find( "steady" ) };
    auto *cordclamp { find( "cord_clamp" ) };
    auto *line { find( "cord" ) };
    auto *clamp { find( "messenger_clamp" ) };
    auto const *head { find( "steady_head" ) };
    steady_tie tie;
    auto const &pivot { tie.pivot };
    auto const &lift { tie.lift };
    tie.pivot = head != nullptr ? glm::dvec2 { head->position[ 1 ], head->position[ 2 ] } : glm::dvec2 { steady->position[ 1 ], steady->position[ 2 ] };
    glm::dvec3 const from { line->position[ 0 ], line->position[ 1 ], line->position[ 2 ] };
    auto const to { stretch_end( *line, cordpart->length ) };
    auto const length { glm::length( to - from ) };
    // oś odciągu pomocniczego: od zaczepu przez uchwyt 4210; linka zaczyna się Above nad tą osią
    glm::dvec2 const clampon { cordclamp->position[ 1 ], cordclamp->position[ 2 ] };
    if( glm::length( clampon - pivot ) < 1e-3 ) { return false; }
    auto const along { glm::normalize( clampon - pivot ) };
    tie.above = std::max( 0.0, glm::dot( glm::dvec2 { from.y, from.z } - pivot, glm::dvec2 { along.y, -along.x } ) );
    // punkt podwiązania: koniec linki; uchwyt liny ciągnięty linką tylko, gdy linka szła do jego mocowania (teowniki: do uchwytu na ukośniku)
    if( hangs ) {
        tie.hook = part_point( *clamp, clamppart->hook[ 0 ], clamppart->hook[ 1 ] );
        tie.end = part_point( *clamp, clamppart->end[ 0 ], clamppart->end[ 1 ] );
    }
    tie.pulled = hangs && ( vee || glm::length( tie.end - glm::dvec2 { to.y, to.z } ) < 0.03 );
    tie.tie = tie.pulled ? tie.end : glm::dvec2 { to.y, to.z };
    // obejma 4210 zostaje na rurze odciągu pomocniczego (Jan 2026-12-01 / 2026-12-05: ucho wyjeżdżało daleko za koniec rury, gdy rura jest
    // krótsza niż miejsce podwiązania): najdalej kTiedClampMargin od końca rury, dalej linka dłuższa niż minimum
    auto const *steadypart { catalog->part( steady->part ) };
    auto const scale { std::max( { steady->scale[ 0 ], steady->scale[ 1 ], steady->scale[ 2 ] } ) };
    tie.reach = glm::length( glm::dvec2 { steady->position[ 1 ], steady->position[ 2 ] } - pivot )
              + ( steadypart != nullptr ? steadypart->length * scale : 0.0 ) - kTiedClampMargin;
    tie.limited = steadypart != nullptr && steadypart->length > 0.0 && tie.reach > 0.1;
    if( false == settle_tie( tie ) ) { return false; }
    if( tie.pulled ) { turn_part( *clamp, tie.swing, tie.hook ); }
    turn_steady( Result, lift.angle - std::atan2( along.y, along.x ), pivot.x, pivot.y );
    cordclamp = find( "cord_clamp" );
    cordclamp->position[ 1 ] = lift.foot.x;
    cordclamp->position[ 2 ] = lift.foot.y;
    // linka w płaszczyźnie wysięgnika (Jan 2026-12-05: kausza nie siedziała w osi wysięgnika)
    glm::dvec3 const tied { tie.pulled ? clamp->position[ 0 ] : to.x, tie.tie.x, tie.tie.y };
    glm::dvec3 const start { tied.x, lift.start.x, lift.start.y };
    // linka nie przez obejmę 4210, tylko obok niej, od strony słupa (Jan 2026-12-06)
    glm::dvec2 const direction { std::cos( lift.angle ), std::sin( lift.angle ) };
    glm::dvec3 const axis { 0.0, direction.x, direction.y };
    glm::dvec3 const beside { start - axis * kTiedWrapAside };
    line = find( "cord" );
    stretch_between( *line, beside, tied, cordpart->length );
    // naddatek (Jan 2026-12-05 / 2026-12-06): przy uchwycie liny linka zagnieciona na gotowo z kauszą, dalej luźno: pętla wokół rury
    // odciągu pomocniczego obok obejmy 4210 (od strony słupa, w osi obejmy chowała się w niej) i koniec zwisa pionowo kilkadziesiąt cm.
    // Owinięcie 1,5 zwoju (ZAŁOŻENIE na oko). Ramion (łapek) w budowie nie ma (Jan 2026-12-06), więc bez obwiązki na nich
    auto const wrap { ( steadypart != nullptr ? steadypart->radius : 0.03 ) + cordpart->solid };
    std::vector<glm::dvec3> path { beside };
    wrap_round( path, glm::dvec3 { start.x, lift.foot.x, lift.foot.y } - axis * kTiedWrapAside, axis, beside, wrap, -0.02 );
    // koniec zwisa pionowo (Jan 2026-12-06: kutasika nie było widać)
    path.push_back( path.back() + glm::dvec3 { 0.0, 0.0, -std::max( kTiedTail, length - glm::length( tied - start ) - 3.0 * std::numbers::pi * wrap ) } );
    put_slack_cord( Result, *line, path, cordpart->length );
    return true;
}

// wysięgnik w budowie (użytkownik 2026-11-24: „typówka na budowach”): kompletny, ale drutów jeszcze nie ma. Odciąg pomocniczy podwiązany
// linką (tie_steady); złożenia bez linki z uchwytem 4210 - po staremu: linki zdjęte, odciąg z ramionami obrócony wokół zaczepu
// równolegle do ukośnika, 6 cm pod nim
void
construct_tied( catenary::cantilever_result &Result );

// w budowie i przy samej linie nośnej ramion (łapek do drutu) na odciągu pomocniczym jeszcze nie ma (Jan 2026-12-06); uchwyt ramion na rurze
// zostaje
void
construct( catenary::cantilever_result &Result ) {
    construct_tied( Result );
    std::erase_if( Result.parts, []( catenary::cantilever_placement const &Placement ) {
        return role_starts( Placement.role, "arms" ) && Placement.role != "arms_bracket"; } );
}

void
construct_tied( catenary::cantilever_result &Result ) {
    // dalsze linki (opaska, łączniki) precz; zostaje linka odciągu pomocniczego (z V) i jej uchwyty na uchwycie liny
    auto const tied = []( std::string const &Role ) { return Role == "cord" || Role == "cord_2" || Role == "cord_clamp" || role_starts( Role, "cord_holder" ); };
    std::erase_if( Result.parts, [ &tied ]( catenary::cantilever_placement const &Placement ) { return role_starts( Placement.role, "cord" ) && false == tied( Placement.role ); } );
    // zastrzał 6506 precz (Jan 2026-12-06: przy odciągu podwiązanym pod ukośnikiem nie da się go złożyć)
    std::erase_if( Result.parts, []( catenary::cantilever_placement const &Placement ) {
        return Placement.role == "link" || Placement.role == "link_clamp" || Placement.role == "link_cord_clamp"; } );
    if( tie_steady( Result ) ) { return; }
    std::erase_if( Result.parts, []( catenary::cantilever_placement const &Placement ) { return role_starts( Placement.role, "cord" ) && Placement.role != "cord_clamp"; } );
    auto const find = [ &Result ]( std::string_view const Role ) -> catenary::cantilever_placement const * {
        for( auto const &placement : Result.parts ) { if( placement.role == Role ) { return &placement; } }
        return nullptr; };
    auto const *steady { find( "steady" ) };
    auto const *strut { find( "strut" ) };
    auto const *clamp { find( "messenger_clamp" ) };
    auto const *arms { find( "arms" ) };
    if( steady == nullptr || strut == nullptr || clamp == nullptr || arms == nullptr ) { return; }
    auto const *head { find( "steady_head" ) };
    // kąty w płaszczyźnie Y-Z układu wysięgnika: ukośnik - od jego zera do uchwytu liny nośnej (model teownika 6101 jest wygięty);
    // odciąg pomocniczy - oś rury modelu w stronę ramion
    auto const strutangle { std::atan2( clamp->position[ 2 ] - strut->position[ 2 ], clamp->position[ 1 ] - strut->position[ 1 ] ) };
    auto const steadyangle { axis_angle( *steady, arms->position[ 1 ] - steady->position[ 1 ], arms->position[ 2 ] - steady->position[ 2 ] ) };
    turn_steady( Result, strutangle - steadyangle, head != nullptr ? head->position[ 1 ] : steady->position[ 1 ], head != nullptr ? head->position[ 2 ] : steady->position[ 2 ],
        std::sin( strutangle ) * 0.06, -std::cos( strutangle ) * 0.06 );
}

// sama lina nośna: wysięgnik jak w budowie; bez odciągu pomocniczego ("dismantled_steady off") - z liną, bez odciągu, ramion i linki
void
dismantle_to_messenger( catenary::cantilever_result &Result, bool const Nosteady ) {
    if( false == Nosteady ) { construct( Result ); return; }
    std::erase_if( Result.parts, []( catenary::cantilever_placement const &Placement ) {
        auto const &role { Placement.role };
        return role_starts( role, "steady" ) || role_starts( role, "arms" ) || role_starts( role, "cord" ) || role_starts( role, "contact_clamp" ) || role == "second_clamp"
            || role == "link" || role == "link_clamp" || role == "link_cord_clamp"; } );
}

// co z wysięgnika znika przy rozbiórce
struct dismantled_parts {
    bool bare { false };            // cały wysięgnik
    bool nosteady { false };        // odciąg pomocniczy
    bool strut { false };           // izolatory zwisające z mocowań przy zdjętym wysięgniku
    bool stay { false };
    bool robbed { false };          // rozkradziony
};

bool
dismantled_role( dismantled_parts const &Gone, std::string const &Role ) {
    if( Gone.bare ) {
        if( Gone.strut && Role == "strut_insulator" ) { return false; }
        if( Gone.stay && ( Role == "stay_insulator" || Role == "stay_shackle" ) ) { return false; }
        return false == pole_fitting( Role );
    }
    if( Gone.robbed && Role == "arrester" ) { return true; }
    if( Gone.nosteady && ( Role == "steady" || Role == "steady_clamp" || Role == "steady_head" ) ) { return true; }
    return wire_fitting( Role );
}

// wysięgnik po rozbiórce: bez uchwytów drutów, odciąg pomocniczy zwisa; rozkradziony - losowo bez odciągu pomocniczego (60%) albo bez
// całego wysięgnika (30%) i bez odgromnika; sam słup - tylko słup z mocowaniami. Ustawienia słupa (użytkownik 2026-11-24): odciąg
// pomocniczy zwisa / zdjęty, izolatory zwisające z mocowań przy zdjętym wysięgniku, obrót ręczny. Key: nazwa słupa z położeniem (losowanie
// różne także dla słupów bez nazwy). Zwraca obrót na zawiasach (stopnie, gdy wysięgnik przechylny zostaje - kołysze się luźno), NaN - wysięgnik
// nie jest luźny (sieć jest, wysięgnik zdjęty albo nieprzechylny)
double
dismantle( catenary::cantilever_result &Result, catenary::suspension const &Data, std::string const &Key, int const State ) {
    auto const none { std::numeric_limits<double>::quiet_NaN() };
    if( State <= 0 ) { return none; }
    if( State == 4 ) { construct( Result ); return none; }
    // goły słup albo zwis (użytkownik 2026-12-17, nietypowe z terenu): sam słup z fundamentem, bez mocowań i bez odgromnika
    if( State == 6 ) {
        std::erase_if( Result.parts, []( catenary::cantilever_placement const &Placement ) { return Placement.role != "pole" && Placement.role != "foundation"; } );
        return none;
    }
    if( State == 5 ) { dismantle_to_messenger( Result, Data.dismantled_steady == 1 ); return none; }
    dismantled_parts gone;
    gone.bare = State == 3;
    gone.robbed = State == 2;
    if( gone.robbed ) {
        gone.bare = dismantle_random( Key, 1 ) < 0.30;
        gone.nosteady = dismantle_random( Key, 2 ) < 0.60;
    }
    if( Data.dismantled_steady >= 0 ) { gone.nosteady = Data.dismantled_steady == 1; }
    gone.strut = gone.bare && ( Data.dismantled_insulators & 1 ) != 0;
    gone.stay = gone.bare && ( Data.dismantled_insulators & 2 ) != 0;
    if( false == gone.bare && false == gone.nosteady ) { hang_part( Result, "steady", "arms", "steady_head" ); }
    if( gone.strut ) { hang_part( Result, "strut_insulator", "strut", nullptr, Data.dismantled_tilt ); }
    if( gone.stay ) { hang_part( Result, "stay_insulator", "stay" ); }
    std::erase_if( Result.parts, [ &gone ]( catenary::cantilever_placement const &Placement ) { return dismantled_role( gone, Placement.role ); } );
    if( gone.bare || Data.card / 100 == 12 ) { return none; }
    return Data.has_dismantled_turn ? Data.dismantled_turn : ( dismantle_random( Key, 3 ) * 2.0 - 1.0 ) * 75.0;
}

std::vector<std::size_t> pole_group( std::size_t Index );

// wpis, który stawia słup tego podwieszenia (pierwszy z grupy słupa): jego "pole_lift" i odciągi liczą się dla całego słupa.
// Podwieszenie spoza listy (próba w edytorze) - ono samo
catenary::suspension const &
pole_owner( scene_suspension const &Suspension ) {
    if( auto const less { std::less<scene_suspension const *>() }; Suspensions.empty() || less( &Suspension, Suspensions.data() ) || false == less( &Suspension, Suspensions.data() + Suspensions.size() ) ) { return Suspension.data; }
    auto const group { pole_group( static_cast<std::size_t>( &Suspension - Suspensions.data() ) ) };
    return group.empty() ? Suspension.data : Suspensions[ group.front() ].data;
}

// końce linki rozciągniętej między punktami (oś rozciągnięcia: skala różna od dwóch pozostałych - Y albo Z części), układ wysięgnika
void
cord_ends( catenary::cantilever_placement const &Placement, catenary::cantilever_part const &Part, glm::dvec3 &From, glm::dvec3 &To ) {
    auto const &scale { Placement.scale };
    auto const axis { ( std::abs( scale[ 1 ] - scale[ 0 ] ) > 1e-9 && std::abs( scale[ 2 ] - scale[ 0 ] ) < 1e-9 ) ? 1 : 2 };
    auto const length { scale[ axis ] * ( Part.length > 1e-6 ? Part.length : 1.0 ) };
    From = vector_of( Placement.position.data() );
    To = From + glm::dvec3 { Placement.rotation[ axis ], Placement.rotation[ 3 + axis ], Placement.rotation[ 6 + axis ] } * length;
}

// ---- linka V wysięgu pomocniczego (Jan 2026-12-04) ---------------------------------------------------------------------------------
// Karty 23-1280 (Kolprojekt 2003: poz. 29 / 32 / 33 przy linie, 10 / 29 / 33 na dole) i 13-0935 (poz. 14 / 16 / 17): jedna linka od liny
// nośnej do liny nośnej przez kauszę 6301 (w płaszczyźnie wysięgu) w uchu obejmy 4210-2 na wysięgu pomocniczym, obie żyły razem przez złączkę 6311 nad kauszą;
// na linie nośnej po obu stronach uchwyt wieszakowy (na karcie 6309-3 przekreślone, wpisane 5440-6 / 5440-7(6); wykonanie wg przekroju
// liny jak przy wieszakach), w jego uchu kausza 6301 i złączka 6311 z kutasikiem. Końce z liny przęseł przed i za podwieszeniem -
// na załamaniu lina nie biegnie wzdłuż X wysięgnika (dotąd dwie linki do punktów +-rozsuw w osi X, nie trafiały w linę).

// uchwyt wieszakowy 5440 wg przekroju liny nośnej [mm2], najbliższy (jak rope_clamp_model w catenary_span.cpp)
std::string
vee_clamp_part( double const Area ) {
    std::array<std::pair<double, std::string_view>, 6> constexpr variants { { { 25.0, "5440-02" }, { 35.0, "5440-03" }, { 95.0, "5440-06" },
        { 120.0, "5440-07" }, { 150.0, "5440-08" }, { 185.0, "5440-09" } } };
    auto const best { std::ranges::min_element( variants, {}, [ Area ]( auto const &Variant ) { return std::abs( Variant.first - Area ); } ) };
    return std::string { best->second };
}

// układ wysięgnika w scenerii: zero w osi przewodów (Wire), obrót Heading (jak cantilever_to_scene)
struct vee_frame {
    glm::dvec3 wire;
    double heading;
    glm::dvec3 messenger;               // lina nośna w płaszczyźnie wysięgnika, układ wysięgnika
    glm::dvec3 to_scene( glm::dvec3 const &Local ) const {
        auto const c { std::cos( heading ) };
        auto const s { std::sin( heading ) };
        return wire + glm::dvec3 { -Local.x * c + Local.y * s, Local.z, Local.x * s + Local.y * c };
    }
    glm::dvec3 to_local( glm::dvec3 const &Scene ) const {
        auto const c { std::cos( heading ) };
        auto const s { std::sin( heading ) };
        auto const offset { Scene - wire };
        auto const x { offset.x * c - offset.z * s };
        auto const z { offset.x * s + offset.z * c };
        return { -x, z, offset.y };
    }
};

struct vee_cord {
    glm::dvec3 bottom;                  // środek ucha obejmy 4210, układ wysięgnika
    glm::dvec3 messenger;               // lina nośna w płaszczyźnie wysięgnika
    std::array<glm::dvec3, 2> top;      // oś liny nośnej w miejscu uchwytów po obu stronach (linka pojedyncza - tylko top[ 0 ])
    std::size_t count { 2 };            // 2 - linka V, 1 - linka pojedyncza od ucha do liny (ramiona 106x)
    double rope { 0.002 };
    std::string clamp;                  // uchwyt na linie (część)
    glm::dvec3 eye { 0.0, 0.0, -0.0285 };   // środek ucha uchwytu w układzie modelu (lina wzdłuż X, Z w górę); bez punktu "eye" - pod liną
};

// środek ucha uchwytu na linie (punkt "eye" modelu) w układzie części (jak w Blenderze: x = -x, y = z, z = y modelu t3d); Jan
// 2026-12-05: ucho 5440 pod liną przy krawędzi płytki (linka zaparta o krawędź, nie w środku) - punkt z modelu, bez stałych w kodzie
void
read_clamp_eye( std::string const &Model, glm::dvec3 &Eye ) {
    glm::dvec3 point;
    if( CatenaryFittings.point == nullptr || false == CatenaryFittings.point( Model, "eye", point ) ) { return; }
    glm::dvec3 const eye { -point.x, point.z, point.y };
    if( std::hypot( eye.y, eye.z ) > 1e-3 ) { Eye = eye; }
}

// uchwyt na linie nośnej w Top (lina wzdłuż X modelu); uchwyt obrócony wokół liny tak, że jego ucho (Vee.eye, w poprzek liny)
// wskazuje Toward - tam, dokąd idzie linka (Jan 2026-12-04: ucho zawsze w pionie w dół nie trafiało w linkę idącą skośnie); Toward
// na linie - ucho w dół. Zwraca środek ucha
glm::dvec3
vee_clamp( vee_cord const &Vee, glm::dvec3 const &Top, glm::dvec3 const &Rope, glm::dvec3 const &Toward, std::vector<catenary::cantilever_placement> &Fittings ) {
    glm::dvec3 const vertical { 0.0, 0.0, 1.0 };
    auto toward { glm::normalize( vertical - Rope * glm::dot( vertical, Rope ) ) * -1.0 };
    if( auto const across { ( Toward - Top ) - Rope * glm::dot( Toward - Top, Rope ) }; glm::length( across ) > 1e-6 ) { toward = glm::normalize( across ); }
    auto const side { glm::cross( Rope, toward ) };
    // kierunek ucha w modelu (0, dy, dz) obrócony na toward: oś Y modelu = dy·toward - dz·side, oś Z = dz·toward + dy·side
    auto const reach { std::hypot( Vee.eye.y, Vee.eye.z ) };
    auto const dy { Vee.eye.y / reach };
    auto const dz { Vee.eye.z / reach };
    auto const axisy { toward * dy - side * dz };
    auto const axisz { toward * dz + side * dy };
    catenary::cantilever_placement placement;
    placement.role = "cord_fitting";
    placement.part = Vee.clamp;
    for( int row = 0; row < 3; ++row ) {
        placement.position[ row ] = axis_of( Top, row );
        placement.rotation[ row * 3 + 0 ] = axis_of( Rope, row );
        placement.rotation[ row * 3 + 1 ] = axis_of( axisy, row );
        placement.rotation[ row * 3 + 2 ] = axis_of( axisz, row );
    }
    Fittings.push_back( placement );
    return Top + Rope * Vee.eye.x + axisy * Vee.eye.y + axisz * Vee.eye.z;
}

// punkty linki (układ wysięgnika) od kutasika przy pierwszym uchwycie, przez kauszę na dole, do kutasika przy drugim; Fittings -
// uchwyty, kausze i złączki
std::vector<glm::dvec3>
vee_cord_path( vee_cord const &Vee, std::vector<catenary::cantilever_placement> &Fittings ) {
    auto const style { cord_end_style_of( Vee.rope, false ) };
    std::array<glm::dvec3, 2> eyes;
    std::array<std::vector<glm::dvec3>, 2> ends;
    for( std::size_t side = 0; side < 2; ++side ) {
        auto rope { Vee.top[ side ] - Vee.messenger };
        if( glm::length( rope ) < 1e-6 ) { rope = glm::dvec3 { side == 0 ? -1.0 : 1.0, 0.0, 0.0 }; }
        rope = glm::normalize( rope );
        eyes[ side ] = vee_clamp( Vee, Vee.top[ side ], rope, Vee.bottom, Fittings );
        // kausza w uchu uchwytu: wkładka w płaszczyźnie liny i linki, sworzeń w poprzek liny (Jan 2026-12-04: były obrócone o 90°),
        // czubek w stronę ucha na dole
        auto frame { cord_end_at( eyes[ side ], Vee.bottom - eyes[ side ] ) };
        if( auto const along { rope - frame.into * glm::dot( rope, frame.into ) }; glm::length( along ) > 1e-6 ) { frame.side = glm::normalize( along ); }
        ends[ side ] = cord_thimble( frame, Vee.rope, style, Fittings );
    }
    // na dole: kausza w płaszczyźnie wysięgu, w poprzek V (sworzeń obejmy 4210 wzdłuż toru, Jan 2026-12-04: w płaszczyźnie V była
    // obrócona o 90°), czubek w górę między ramionami; obie żyły razem przez złączkę, ramiona rozchodzą się nad nią
    cord_end_frame bottom { Vee.bottom, glm::normalize( ( eyes[ 0 ] + eyes[ 1 ] ) * 0.5 - Vee.bottom ), {} };
    auto const span { eyes[ 1 ] - eyes[ 0 ] };
    auto const pin { span - bottom.into * glm::dot( span, bottom.into ) };
    bottom.side = glm::length( pin ) > 1e-6 ? glm::normalize( glm::cross( bottom.into, pin ) ) : cord_end_at( Vee.bottom, bottom.into ).side;
    auto const loop { cord_thimble( bottom, Vee.rope, style, Fittings ) };
    // pętla bez kutasika: od pierwszej żyły za złączką (lustro wyjścia drugiej), czubek, obieg, druga żyła za złączką
    auto path { ends[ 0 ] };
    path.push_back( loop[ loop.size() - 2 ] - bottom.side * ( 2.0 * Vee.rope * 1.05 ) );
    path.insert( path.end(), loop.begin() + 1, loop.end() - 1 );
    path.insert( path.end(), ends[ 1 ].rbegin(), ends[ 1 ].rend() );
    return path;
}

// linka pojedyncza od ucha na dole (obejma 4210 na ramieniu) do liny nośnej: kausza z złączką w uchu na dole, na linie uchwyt 5440,
// w jego uchu kausza i złączka; punkty od kutasika na dole do kutasika na górze
std::vector<glm::dvec3>
single_cord_path( vee_cord const &Vee, std::vector<catenary::cantilever_placement> &Fittings ) {
    auto const style { cord_end_style_of( Vee.rope, false ) };
    auto rope { Vee.top[ 0 ] - Vee.messenger };
    if( glm::length( rope ) < 1e-6 ) { rope = glm::dvec3 { 1.0, 0.0, 0.0 }; }
    rope = glm::normalize( rope );
    auto const eye { vee_clamp( Vee, Vee.top[ 0 ], rope, Vee.bottom, Fittings ) };
    auto top { cord_end_at( eye, Vee.bottom - eye ) };
    if( auto const along { rope - top.into * glm::dot( rope, top.into ) }; glm::length( along ) > 1e-6 ) { top.side = glm::normalize( along ); }
    auto path { cord_thimble( cord_end_at( Vee.bottom, eye - Vee.bottom ), Vee.rope, style, Fittings ) };
    auto const upper { cord_thimble( top, Vee.rope, style, Fittings ) };
    path.insert( path.end(), upper.rbegin(), upper.rend() );
    return path;
}

// przęsło-nosiciel rozebranej sieci leży tyle pod przewodem (opis przy carrier_body)
double constexpr kCarrierDrop { 10.0 };

// lina nośna przęsła Span w odległości Distance (w planie) od miejsca At przy podwieszeniu, w stronę środka przęsła. Sieć z dwiema
// linami (Ropes > 1): ta, która przy podwieszeniu przechodzi najbliżej At. false - przęsło nie liczone wg typu sieci albo liny tam nie ma.
// Każde zapytanie liczy przęsło od nowa, więc przy jednej linie tylko jedno
bool
vee_rope_point( TTraction const &Span, glm::dvec3 const &At, double const Distance, int const Ropes, glm::dvec3 &Point ) {
    auto const dx { Span.SceneryPoint( 1 ).x - Span.SceneryPoint( 0 ).x };
    auto const dz { Span.SceneryPoint( 1 ).z - Span.SceneryPoint( 0 ).z };
    auto const plan { std::hypot( dx, dz ) };
    if( plan < 4.0 * Distance ) { return false; }
    auto const along { std::clamp( ( ( At.x - Span.SceneryPoint( 0 ).x ) * dx + ( At.z - Span.SceneryPoint( 0 ).z ) * dz ) / plan, 0.0, plan ) };
    auto const target { along < 0.5 * plan ? along + Distance : along - Distance };
    // sama lina nośna (Jan 2026-12-06: uchwyt linki V od strony kotwy obok liny): przęsło-nosiciel leży kCarrierDrop niżej, lina na swoim miejscu
    auto const raise = [ &At ]( glm::dvec3 &On ) { if( std::abs( On.y + kCarrierDrop - At.y ) < std::abs( On.y - At.y ) ) { On.y += kCarrierDrop; } };
    if( Ropes < 2 ) {
        if( false == catenary_span_point( Span, target, true, Point ) ) { return false; }
        raise( Point );
        return glm::length( Point - At ) < Distance + 0.5;
    }
    auto best { 0.5 };
    auto found { false };
    for( int index = 0; index < 2; ++index ) {
        glm::dvec3 nearby;
        glm::dvec3 point;
        if( false == catenary_span_point( Span, along, true, nearby, index ) || false == catenary_span_point( Span, target, true, point, index ) ) { continue; }
        raise( nearby );
        raise( point );
        if( auto const gap { glm::length( nearby - At ) }; gap < best ) {
            best = gap;
            Point = point;
            found = true;
        }
    }
    return found;
}

// punkty liny przęseł przy podwieszeniu, w układzie wysięgnika: przęsło przed - Point - 1, za - Point
std::array<std::optional<glm::dvec3>, 2>
vee_rope_points( scene_chain &Chain, std::size_t const Point, vee_frame const &Frame, int const Ropes, glm::dvec3 const &At, double const Distance ) {
    std::array<std::optional<glm::dvec3>, 2> found;   // przęsło przed, za
    for( std::size_t which = 0; which < 2; ++which ) {
        if( which == 0 && Point == 0 ) { continue; }
        auto const span { which == 0 ? Point - 1 : Point };
        if( span >= Chain.spans.size() || Chain.spans[ span ] == nullptr ) { continue; }
        if( glm::dvec3 point; vee_rope_point( *Chain.spans[ span ], At, Distance, Ropes, point ) ) { found[ which ] = Frame.to_local( point ); }
    }
    return found;
}

// końce linki z liny przęseł przy podwieszeniu (punkt Point łańcucha: przęsło przed - Point - 1, za - Point); bez przęsła albo liny
// zostają końce z wysięgnika. Linka V: Top[ 0 ] - strona -X wysięgnika; pojedyncza: koniec z przęsła po swojej stronie
void
vee_on_rope( scene_chain &Chain, std::size_t const Point, vee_frame const &Frame, int const Ropes, vee_cord &Vee ) {
    auto const distance { Vee.count > 1 ? 0.5 * glm::length( Vee.top[ 1 ] - Vee.top[ 0 ] ) : std::abs( Vee.top[ 0 ].x - Vee.messenger.x ) };
    if( distance < 0.01 ) { return; }
    auto const at { Frame.to_scene( Vee.messenger ) };
    auto const found { vee_rope_points( Chain, Point, Frame, Ropes, at, distance ) };
    auto const gap = []( glm::dvec3 const &A, glm::dvec3 const &B ) { return glm::length( A - B ); };
    if( Vee.count > 1 && found[ 0 ] && found[ 1 ] ) {
        auto const straight { gap( *found[ 0 ], Vee.top[ 0 ] ) + gap( *found[ 1 ], Vee.top[ 1 ] ) };
        auto const crossed { gap( *found[ 1 ], Vee.top[ 0 ] ) + gap( *found[ 0 ], Vee.top[ 1 ] ) };
        Vee.top = straight <= crossed ? std::array<glm::dvec3, 2> { *found[ 0 ], *found[ 1 ] } : std::array<glm::dvec3, 2> { *found[ 1 ], *found[ 0 ] };
        return;
    }
    // pojedyncza albo jedna strona: każdy znaleziony punkt zastępuje najbliższy koniec, o ile jest bliżej niż drugi
    for( auto const &one : found ) {
        if( false == one.has_value() ) { continue; }
        auto const nearer { Vee.count > 1 && gap( *one, Vee.top[ 1 ] ) < gap( *one, Vee.top[ 0 ] ) ? 1u : 0u };
        if( Vee.count == 1 && gap( *one, Vee.top[ 0 ] ) > distance ) { continue; }   // przęsło po drugiej stronie
        Vee.top[ nearer ] = *one;
    }
}

// czy punkt (układ wysięgnika) leży na linie nośnej w płaszczyźnie wysięgnika (koniec linki V / ramienia), a nie na innej części
bool
on_messenger( glm::dvec3 const &Point, glm::dvec3 const &Messenger ) {
    return std::hypot( Point.y - Messenger.y, Point.z - Messenger.z ) < 0.02;
}

// linka wysięgnika do liny nośnej robiona proceduralnie (vee_cords)
struct cord_of_parts {
    std::size_t index { 0 };                                // części R_2 pary albo pojedyncza
    std::size_t partner { 0 };                              // część R pary
    bool single { false };
    catenary::cantilever_part const *part { nullptr };
};

// para R / R_2 albo linka pojedyncza, do której należy część Index; false - część nie jest końcem takiej linki
bool
cord_at( std::vector<catenary::cantilever_placement> const &Parts, catenary::cantilever_catalog const &Catalog, std::size_t const Index, cord_of_parts &Cord ) {
    auto const role_index = [ &Parts ]( std::string const &Role ) {
        return static_cast<std::size_t>( std::ranges::find_if( Parts, [ &Role ]( catenary::cantilever_placement const &Other ) { return Other.role == Role; } ) - Parts.begin() ); };
    auto const &role { Parts[ Index ].role };
    auto const paired { role.size() > 2 && role.ends_with( "_2" ) };
    Cord.index = Index;
    Cord.partner = paired ? role_index( role.substr( 0, role.size() - 2 ) ) : Parts.size();
    Cord.single = false == paired && role.starts_with( "arms_cord" ) && false == role.starts_with( "arms_cord_clamp" ) && role_index( role + "_2" ) == Parts.size();
    Cord.part = Catalog.part( Parts[ Index ].part );
    if( Cord.partner == Parts.size() && false == Cord.single ) { return false; }
    return Cord.part != nullptr && false == ( Cord.part->solid <= 0.0 ) && false == Cord.part->steel;
}

// końce linki; false - nie dochodzi do liny nośnej
bool
vee_of_cord( std::vector<catenary::cantilever_placement> const &Parts, cord_of_parts const &Cord, vee_cord &Vee ) {
    Vee.rope = Cord.part->solid;
    Vee.count = Cord.single ? 1 : 2;
    cord_ends( Parts[ Cord.single ? Cord.index : Cord.partner ], *Cord.part, Vee.bottom, Vee.top[ 0 ] );
    if( false == Cord.single ) {
        glm::dvec3 bottom2;
        cord_ends( Parts[ Cord.index ], *Cord.part, bottom2, Vee.top[ 1 ] );
        if( glm::length( bottom2 - Vee.bottom ) > 0.01 || false == on_messenger( Vee.top[ 1 ], Vee.messenger ) ) { return false; }
        Vee.messenger.x = 0.5 * ( Vee.top[ 0 ].x + Vee.top[ 1 ].x );
    }
    return on_messenger( Vee.top[ 0 ], Vee.messenger );
}

// linki wysięgnika do liny nośnej (Cu, z bryłą): pary ról R / R_2 z jednego ucha (linka V: cord / cord_2, ramiona 106x arms_cord.N /
// arms_cord.N_2) jedną linką z kauszą na dole, linki ramion pojedyncze (arms_cord.N, każde ramię pionowo do liny) z uchwytem na linie.
// Bryły do Suspension; zwraca indeksy części zrobionych tutaj (pomija je zwykła pętla linek). Chain / Point - łańcuch i punkt łańcucha
// podwieszenia (końce z liny przęseł)
std::set<std::size_t>
vee_cords( catenary::cantilever_result const &Result, catenary::cantilever_catalog const &Catalog, vee_frame const &Frame,
    scene_chain &Chain, std::size_t const Point, scene_suspension &Suspension, std::vector<catenary::cantilever_placement> &Fittings ) {
    std::set<std::size_t> done;
    auto const *type { Chain.data.type.empty() ? nullptr : catenary::types().find( Chain.data.type ) };
    auto const area { type != nullptr && type->messenger_wire.area > 0.0 ? type->messenger_wire.area * 1e6 : 120.0 };
    auto const ropes { type != nullptr ? type->type.messenger_count : 1 };
    auto const &parts { Result.parts };
    for( std::size_t index = 0; index < parts.size(); ++index ) {
        cord_of_parts cord;
        if( false == cord_at( parts, Catalog, index, cord ) ) { continue; }
        vee_cord vee;
        vee.messenger = Frame.messenger;
        if( false == vee_of_cord( parts, cord, vee ) ) { continue; }
        vee.clamp = vee_clamp_part( area );
        read_clamp_eye( Catalog.models() + vee.clamp + ".t3d", vee.eye );
        vee_on_rope( Chain, Point, Frame, ropes, vee );
        std::vector<glm::dvec3> scenepath;
        for( auto const &point : cord.single ? single_cord_path( vee, Fittings ) : vee_cord_path( vee, Fittings ) ) { scenepath.push_back( Frame.to_scene( point ) ); }
        add_tube( Suspension.copper, scenepath, vee.rope );
        Suspension.cords_on_span = true;
        for( std::size_t end = 0; end < vee.count; ++end ) {
            auto const a { Frame.to_scene( vee.top[ end ] ) };
            auto const b { Frame.to_scene( vee.bottom ) };
            Suspension.cord_lines.emplace_back( a.x, a.y, a.z );
            Suspension.cord_lines.emplace_back( b.x, b.y, b.z );
        }
        done.insert( index );
        if( false == cord.single ) { done.insert( cord.partner ); }
    }
    return done;
}

// uchwyt równoległy dwóch lin (5560 / 5570, Jan 2026-12-04): lina nośna wzdłuż X modelu od zera do "wire_1_end" (9 cm), druga lina
// kParallelDrop niżej (bez modelu)
double constexpr kParallelDrop { 0.03 };
double constexpr kParallelLength { 0.09 };

// czy jest model uchwytu równoległego Part (punkt "wire_1_end")
bool
parallel_model( std::string const &Part ) {
    auto const *catalog { cantilevers() };
    glm::dvec3 point;
    return catalog != nullptr && CatenaryFittings.point != nullptr && CatenaryFittings.point( catalog->models() + Part + ".t3d", "wire_1_end", point );
}

// odciąg pośredni (wielotorowy, karty 0315 / 0316 / 0325 / 0326): lina idzie przez zacisk 5640-1 na linie nośnej dalej do odciągu na
// sąsiednim torze (Jan 2026-12-05: model - zero w osi liny nośnej, lina nośna wzdłuż X, otwór liny odciągu "wire_1" nad nią, w poprzek).
// Wysokość otworu nad osią liny nośnej; 0 - nie ma modelu (lina owinięta jak na odciągu końcowym)
std::string const kPassClamp { "5640-01" };
double
pass_clamp_lift() {
    if( false == parallel_model( kPassClamp ) ) { return 0.0; }
    glm::dvec3 point { 0.0 };
    CatenaryFittings.point( cantilevers()->models() + kPassClamp + ".t3d", "wire_1", point );
    return point.y > 1e-3 ? point.y : 0.035;
}

// uchwyt równoległy linki odgromnika na linie nośnej wg przekroju liny (karta 93-0681, Jan 2026-12-05: modele 5500 / 5550): L70 - 5560-5,
// L95 - 5500-6, L120 - 5570-6, L150 - 5550-5 (modele 5560-01, 5500-06, 5570-02, 5550-05). Bez typu sieci albo bez modelu - jak dotąd
// wg numeru sieci (4 i 10 - 5560, inne 5570)
std::string
arrester_clamp_part( catenary::network_definition const *Type ) {
    auto const fallback { Type != nullptr && ( Type->type.code == 4 || Type->type.code == 10 ) ? std::string( "5560-01" ) : std::string( "5570-02" ) };
    if( Type == nullptr ) { return fallback; }
    auto const area { Type->messenger_wire.area * 1e6 };
    if( area <= 0.0 ) { return fallback; }
    std::string part { "5550-05" };
    if( area <= 75.0 ) { part = "5560-01"; }
    else if( area <= 100.0 ) { part = "5500-06"; }
    else if( area <= 130.0 ) { part = "5570-02"; }
    return parallel_model( part ) ? part : fallback;
}

// rury dobrane do przesuniętych mocowań / podmienionych izolatorów: pełny dobór to do 144 złożeń, a edytor składa ten sam wysięgnik po
// kilka razy na jedną zmianę (próba panelu, próba i złożenie wszystkich z jego słupa)
struct tube_choice {
    std::map<std::string, std::string, std::less<>> tubes;  // rola -> część
    double drop { 0.0 };                                    // obniżenie zaczepu ukośnika
};
// wszystko, od czego zależy dobór rur, zapisane dokładnie (std::format liczby bez zaokrągleń)
std::string
tube_choice_key( catenary::suspension const &Data, catenary::cantilever_pole const *Pole, double const Height, catenary::cantilever_input const &Input, catenary::cantilever_umbrella const &Umbrella ) {
    auto key { std::format( "{} {} {} {} {} {}", Data.card, Data.execution, Height, Data.strut_shift, Data.stay_shift, Data.insulators ) };
    if( Pole != nullptr ) { key += std::format( "|{} {} {} {}", Pole->name, Pole->top, Pole->mount_max, Pole->lift ); }
    for( auto const &point : { Input.stay_mount, Input.strut_mount, Input.steady_mount, Input.messenger } ) { key += std::format( "|{} {}", point.y, point.z ); }
    for( auto const &[ name, point ] : Input.points ) { key += std::format( "|{} {} {}", name, point.y, point.z ); }
    for( auto const &[ role, part ] : Input.overrides ) { key += std::format( "|{}={}", role, part ); }
    // role podane w scenerii nie są dobierane, z zestawu izolatorów - tak
    for( auto const &[ role, part ] : Data.overrides ) { key += std::format( "|!{}={}", role, part ); }
    key += std::format( "|{} {} {} {}", Umbrella.spread, Umbrella.console_x, Umbrella.turn, Umbrella.lean );
    for( auto const &[ role, height ] : Umbrella.shared ) { key += std::format( "|{}:{}", role, height ); }
    for( auto const &role : Umbrella.nuts ) { key += "|" + role; }
    return key;
}

// a cantilever being assembled (assemble): what it is given and what comes of it on the way
struct cantilever_job {
    scene_suspension &suspension;
    catenary::cantilever_catalog const &catalog;
    glm::dvec3 const &wire;
    glm::dvec3 const *rope;
    glm::dvec3 const &attach;
    catenary::cantilever_umbrella const *umbrella;
    catenary::cantilever_result *probe;
    std::string label {};
    catenary::cantilever_scheme const *scheme { nullptr };
    double towardx { 0.0 };     // od przewodów do konstrukcji, poziomo
    double towardz { 0.0 };
    double reach { 0.0 };
    double heading { 0.0 };
    catenary::cantilever_input input {};
    catenary::cantilever_pole const *pole { nullptr };  // z katalogu albo onmast
    catenary::cantilever_pole onmast {};
    catenary::cantilever_umbrella turned {};            // umbrella (own when none is given) with the turn and the lean of the pole
    catenary::cantilever_result result {};
    bool solved { false };
    int dismantled { 0 };
};

void
job_report( cantilever_job const &Job, std::string const &Reason ) {
    // przy próbnym złożeniu (edytor) przyczyna trafia do wyniku zamiast do logu
    if( Job.probe != nullptr ) { Job.probe->warnings.push_back( Reason ); }
    else { ErrorLog( Job.label + Reason ); }
}

// a remark that goes to the log once
void
note_once( std::string const &Note ) {
    if( loading().notes.insert( Note ).second ) { WriteLog( ( "Catenary: " + Note ).c_str() ); }
}

// the scheme and the plane of the cantilever, the messenger in it; false when there is nothing to assemble
bool
job_plane( cantilever_job &Job ) {
    auto const &data { Job.suspension.data };
    Job.scheme = Job.catalog.scheme( data.card, data.execution );
    if( Job.scheme == nullptr ) {
        job_report( Job, std::format( "uses scheme {} {} which isn't in the cantilever catalogue", data.card, data.execution ) );
        return false;
    }
    // kierunek poziomy od przewodów do konstrukcji wyznacza płaszczyznę wysięgnika
    auto const towardx { Job.attach.x - Job.wire.x };
    auto const towardz { Job.attach.z - Job.wire.z };
    auto const reach { std::sqrt( towardx * towardx + towardz * towardz ) };
    if( reach < 0.5 ) {
        job_report( Job, "has its attachment point less than 0.5 m from the contact wires" );
        return false;
    }
    Job.towardx = towardx;
    Job.towardz = towardz;
    Job.reach = reach;
    Job.heading = std::atan2( towardx, towardz );
    // lina nośna w układzie wysięgnika; bez podanego punktu jest nad przewodami na wysokości konstrukcyjnej schematu
    if( Job.rope != nullptr ) {
        Job.input.messenger.y = ( ( Job.rope->x - Job.wire.x ) * towardx + ( Job.rope->z - Job.wire.z ) * towardz ) / reach;
        Job.input.messenger.z = Job.rope->y - Job.wire.y;
    }
    else {
        Job.input.messenger.z = Job.scheme->height;
    }
    return true;
}

// where the insulators are hooked on
void
job_mounts( cantilever_job &Job ) {
    auto const *scheme { Job.scheme };
    auto const reach { Job.reach };
    auto const &Wire { Job.wire };
    auto const &Attach { Job.attach };
    auto &input { Job.input };
    // zaczepy izolatorów na wysokościach ze schematu; zaczep odciągu idzie za liną nośną, gdy ta wisi inaczej niż w schemacie,
    // a zaczep ukośnika razem z nim tam, gdzie schemat trzyma je w stałym odstępie (karty z trzema zaczepami)
    auto const raise { input.messenger.z - scheme->height };
    input.stay_mount = { reach, scheme->mount_stay + raise };
    input.strut_mount = { reach, scheme->mount_strut + ( scheme->strut_follows() ? raise : 0.0 ) };
    input.steady_mount = { reach, scheme->mount_steady };
    // odciąg bez słupa (dalej od odciągu na sąsiednim torze): lina zaczyna się w punkcie Attach, górna (podwójny) w swoim punkcie
    if( false == scheme->pulloff ) { return; }
    input.steady_mount = { reach, Attach.y - Wire.y };
    if( scheme->upper_mounted ) {
        auto const upper { Job.suspension.has_pull_upper ? Job.suspension.pull_upper : glm::dvec3 { Attach.x, Wire.y + input.messenger.z, Attach.z } };
        input.points[ "upper_mount" ] = { ( ( upper.x - Wire.x ) * Job.towardx + ( upper.z - Wire.z ) * Job.towardz ) / reach, upper.y - Wire.y };
    }
}

// zestaw izolatorów (np. "25" - 25 kV): każdy izolator schematu NNNN-xx podmieniony na NNNN-<zestaw>, jeśli taka część jest
void
job_insulator_set( cantilever_job &Job ) {
    auto const &data { Job.suspension.data };
    if( data.insulators.empty() ) { return; }
    for( auto const &[ role, own ] : Job.scheme->roles ) {
        if( auto const *part { Job.catalog.part( own ) }; part == nullptr || part->kind != "insulator" ) { continue; }
        auto const dash { own.find( '-' ) };
        auto const variant { own.substr( 0, dash == std::string::npos ? own.size() : dash ) + "-" + data.insulators };
        if( Job.catalog.part( variant ) != nullptr ) { Job.input.overrides[ role ] = variant; }
        else if( Job.probe == nullptr ) { ErrorLog( Job.label + "asks for insulator set \"" + data.insulators + "\", but part \"" + variant + "\" isn't in the cantilever catalogue; \"" + own + "\" kept" ); }
    }
}

// what the entry replaces or shifts in the scheme
void
job_overrides( cantilever_job &Job ) {
    auto const &data { Job.suspension.data };
    auto &input { Job.input };
    for( auto const &[ role, part ] : data.overrides ) {
        input.overrides[ role ] = part;
    }
    // korekty z terenu (użytkownik 2026-11-18): dla solvera pod kluczami z "#", których żadna rola nie ma
    if( data.stay_gap > 0.0 ) { input.overrides[ "#stay_gap" ] = std::to_string( data.stay_gap ); }
    if( data.arms_spread > 0.0 ) { input.overrides[ "#arms_spread" ] = std::to_string( data.arms_spread ); }
    if( data.cord_shift != 0.0 ) { input.overrides[ "#cord_shift" ] = std::to_string( data.cord_shift ); }
    if( data.stay_hole > 0 ) { input.overrides[ "#stay_end_hole" ] = std::to_string( data.stay_hole ); }
    if( false == data.cord_band.empty() ) { input.overrides[ "#cord_band" ] = data.cord_band; input.overrides[ "#cord_band_at" ] = std::to_string( data.cord_band_at ); }
    // wskaźnik We na wysięgniku (karta 13-2100): stronę lica, przekątną i model składa solver
    if( auto const *sign { catenary::sign_named( data.sign ) }; sign != nullptr ) {
        input.overrides[ "#sign" ] = data.sign_back ? "-1" : "1";
        input.overrides[ "#sign_above" ] = data.sign_above ? "1" : "0";
        input.overrides[ "#sign_height" ] = std::to_string( sign->height );
        input.overrides[ "#sign_romb" ] = std::to_string( sign->romb );
        input.overrides[ "#sign_bulge" ] = std::to_string( sign->back );
        input.overrides[ "#sign_model" ] = sign->model;
    }
    // drugi, licem w drugą stronę niż pierwszy (bez pierwszego - w -X, jak pierwszy z "back")
    if( auto const *sign { catenary::sign_named( data.sign2 ) }; sign != nullptr ) {
        input.overrides[ "#sign2" ] = data.sign_back && false == data.sign.empty() ? "1" : "-1";
        input.overrides[ "#sign2_above" ] = data.sign2_above ? "1" : "0";
        input.overrides[ "#sign2_height" ] = std::to_string( sign->height );
        input.overrides[ "#sign2_romb" ] = std::to_string( sign->romb );
        input.overrides[ "#sign2_bulge" ] = std::to_string( sign->back );
        input.overrides[ "#sign2_model" ] = sign->model;
    }
}

// the pole the cantilever stands on, as it is there; false when the catalogue has none like it
bool
job_pole( cantilever_job &Job ) {
    auto const &data { Job.suspension.data };
    if( Job.umbrella != nullptr ) { Job.turned = *Job.umbrella; }
    if( false == data.has_pole ) { return true; }
    auto const *pole { Job.catalog.pole( data.pole_type ) };
    if( pole == nullptr ) {
        job_report( Job, "uses pole \"" + data.pole_type + "\" which isn't in the cantilever catalogue" );
        return false;
    }
    auto &onmast { Job.onmast };
    if( pole->gantry ) {
        // wysięgnik na słupie bramki: mocowania najwyżej pod dźwigarem, na poziomie tej bramki, której słup tu stoi
        onmast = *pole;
        if( auto const *gantry { gantry_at_mast( data.pole_type, data.pole.data() ) }; gantry != nullptr ) {
            onmast.mount_max = ( gantry->high ? pole->mast_high : pole->mast_low ) - pole->below_beam;
        }
        else {
            job_report( Job, "stands on mast \"" + data.pole_type + "\", but no gantry has that mast there; the mounts go under the lower beam level" );
        }
        pole = &onmast;
    }
    if( data.above_pole ) {
        // uchwyt liny wyżej (tymczasowo, słupy za niskie): mocowania bez górnej granicy
        if( pole != &onmast ) { onmast = *pole; }
        onmast.mount_max = 0.0;
        pole = &onmast;
    }
    if( auto const lift { pole_owner( Job.suspension ).pole_lift }; lift != 0.0 ) {
        // słup wyżej / niżej względem główki szyny (Jan 2026-12-01): model, wierzch i mocowania z nim
        onmast = catenary::lifted_pole( *pole, lift );
        pole = &onmast;
    }
    Job.pole = pole;
    Job.turned.turn = drop_turn( data, *pole, Job.heading );
    // przechył tylko słupa z jednym wysięgnikiem (grupa przekazuje swój, zerowy)
    Job.turned.lean = ( Job.umbrella == nullptr && false == pole->gantry ? data.lean : 0.0 );
    return true;
}

// Drop: obniżenie dolnego zaczepu ukośnika (dobór przy innym zestawie izolatorów, niżej)
bool
job_solve( cantilever_job const &Job, std::map<std::string, std::string, std::less<>> const &Overrides, double const Drop, catenary::cantilever_result &Result ) {
    auto const &data { Job.suspension.data };
    if( auto const *pole { Job.pole }; pole != nullptr ) {
        // słup z katalogu: zaczepy, mocowania i słup liczy solver; Attach to oś słupa na wysokości główki szyny
        auto lowered { *Job.scheme };
        lowered.mount_strut -= Drop;
        lowered.mount_strut += data.strut_shift;
        lowered.mount_stay += data.stay_shift;
        return catenary::solve_cantilever_on_pole( { Job.catalog, lowered, *pole, Job.reach, Job.attach.y - Job.wire.y, Job.turned }, Job.input.messenger, Overrides, Result );
    }
    auto attempt { Job.input };
    attempt.overrides = Overrides;
    attempt.strut_mount.z -= Drop;
    attempt.strut_mount.z += data.strut_shift;
    attempt.stay_mount.z += data.stay_shift;
    return catenary::solve_cantilever( Job.catalog, *Job.scheme, attempt, Result );
}

// the parts to choose from for a role, the nearest one first
using tube_fits = std::vector<std::pair<std::string, std::vector<std::string>>>;

bool
role_overridden( catenary::suspension const &Data, std::string_view const Role ) {
    return std::ranges::any_of( Data.overrides, [ Role ]( std::pair<std::string, std::string> const &O ) { return O.first == Role; } );
}

// the parts of the family of Name (NNNN-) of the kind of Original with their lengths; empty when the name has no family
std::vector<std::pair<double, std::string>>
tube_family( catenary::cantilever_catalog const &Catalog, std::string_view const Name, catenary::cantilever_part const &Original ) {
    std::vector<std::pair<double, std::string>> found;
    auto const dash { Name.find( '-' ) };
    if( dash == std::string_view::npos ) { return found; }
    auto const family { Name.substr( 0, dash + 1 ) };
    for( auto const &[ name, part ] : Catalog.parts() ) {
        if( name.starts_with( family ) && part.kind == Original.kind ) { found.emplace_back( part.length, name ); }
    }
    return found;
}

// a tube whose insulator was replaced: from the same family, about as much shorter as the insulator is longer
void
fit_swapped_tube( cantilever_job const &Job, std::string const &Tube, tube_fits &Fits ) {
    auto const &roles { Job.scheme->roles };
    auto const role { roles.find( Tube ) };
    auto const insulator { roles.find( Tube + "_insulator" ) };
    auto const replaced { Job.input.overrides.find( Tube + "_insulator" ) };
    if( role == roles.end() || insulator == roles.end() || replaced == Job.input.overrides.end() || role_overridden( Job.suspension.data, Tube ) ) { return; }
    auto const *original { Job.catalog.part( role->second ) };
    auto const *oldins { Job.catalog.part( insulator->second ) };
    auto const *newins { Job.catalog.part( replaced->second ) };
    if( original == nullptr || oldins == nullptr || newins == nullptr ) { return; }
    auto const target { original->length - ( newins->length - oldins->length ) };
    auto sorted { tube_family( Job.catalog, role->second, *original ) };
    std::ranges::sort( sorted );
    if( sorted.empty() ) { return; }
    std::size_t nearest { 0 };
    for( std::size_t index = 1; index < sorted.size(); ++index ) {
        if( std::abs( sorted[ index ].first - target ) < std::abs( sorted[ nearest ].first - target ) ) { nearest = index; }
    }
    std::vector<std::string> candidates { sorted[ nearest ].second };   // pierwszy = najbliższy
    if( nearest > 0 ) { candidates.push_back( sorted[ nearest - 1 ].second ); }
    if( nearest + 1 < sorted.size() ) { candidates.push_back( sorted[ nearest + 1 ].second ); }
    Fits.emplace_back( Tube, candidates );
}

// mocowanie przesunięte (stay_shift, strut_shift; ±2,5 m - Jan 2026-10-26, zakres od 2026-11-18, ukośnik 2026-11-04): odciąg albo ukośnik
// dobierany z tej samej rodziny części, najbliższe długości najpierw (przy równej liczbie uwag zostaje karta); bez podmiany, gdy podano go
// w scenerii albo dobiera go już zestaw izolatorów
void
fit_shifted_tube( cantilever_job const &Job, std::string const &Role, tube_fits &Fits ) {
    auto const role { Job.scheme->roles.find( Role ) };
    if( role == Job.scheme->roles.end() || role_overridden( Job.suspension.data, Role )
     || std::ranges::any_of( Fits, [ &Role ]( auto const &Fit ) { return Fit.first == Role; } ) ) { return; }
    auto const *original { Job.catalog.part( role->second ) };
    if( original == nullptr ) { return; }
    auto sorted { tube_family( Job.catalog, role->second, *original ) };
    for( auto &[ length, name ] : sorted ) { length = std::abs( length - original->length ); }
    std::ranges::sort( sorted );
    std::vector<std::string> candidates;
    for( std::size_t index = 0; index < sorted.size() && index < 12; ++index ) { candidates.push_back( sorted[ index ].second ); }   // do 12 najbliższych (przesuw do ±2,5 m)
    if( candidates.size() > 1 ) { Fits.emplace_back( Role, candidates ); }
}

// następna kombinacja (kolejność: najbliższe długości najpierw, więc przy równej liczbie uwag zostaje pierwsza); false - nie ma już
bool
next_choice( std::vector<std::size_t> &Choice, tube_fits const &Fits ) {
    for( std::size_t index = 0; index < Fits.size(); ++index ) {
        ++Choice[ index ];
        if( Choice[ index ] != Fits[ index ].second.size() ) { return true; }
        Choice[ index ] = 0;
    }
    return false;
}

// the parts of the roles of Fits put down as the chosen ones
void
keep_tubes( tube_fits const &Fits, std::map<std::string, std::string, std::less<>> const &Overrides, tube_choice &Won ) {
    for( auto const &role : std::views::keys( Fits ) ) { Won.tubes[ role ] = Overrides.at( role ); }
}

// the combination of parts with the fewest remarks of the solver, the strut lowered when Swapped insulators need it
void
choose_fits( cantilever_job &Job, tube_fits const &Fits, bool const Swapped, tube_choice &Won ) {
    auto best { std::numeric_limits<std::size_t>::max() };
    // uwagi niezależne od doboru (np. mocowanie odciągu ścięte do mount_max)
    catenary::cantilever_result plain;
    job_solve( Job, Job.input.overrides, 0.0, plain );
    auto const baseline { static_cast<std::size_t>( std::ranges::count_if( plain.warnings, []( std::string_view const Warning ) { return Warning.find( "was lowered to the highest mount position" ) != std::string_view::npos; } ) ) };
    // obniżanie zaczepu ukośnika tylko przy podmienionych izolatorach
    auto const steps { Swapped ? 5 : 0 };
    int step { 0 };
    while( step <= steps && best > baseline ) {
        auto const drop { 0.1 * step };
        std::vector<std::size_t> choice( Fits.size(), 0 );
        do {
            auto overrides { Job.input.overrides };
            for( std::size_t index = 0; index < Fits.size(); ++index ) { overrides[ Fits[ index ].first ] = Fits[ index ].second[ choice[ index ] ]; }
            if( catenary::cantilever_result attempt; job_solve( Job, overrides, drop, attempt ) && attempt.warnings.size() < best ) {
                best = attempt.warnings.size();
                Job.result = attempt;
                Job.result.values[ "strut_mount.drop" ] = drop;
                Job.solved = true;
                Won.drop = drop;
                keep_tubes( Fits, overrides, Won );
            }
            // bez uwag zależnych od doboru: dalsze rury nie wygrają (wygrywa tylko mniej uwag), a przy obu mocowaniach przesuniętych jest ich do 144
        } while( next_choice( choice, Fits ) && best > baseline );
        ++step;
    }
}

// the parts chosen for the same data before, or the best combination found now
void
solve_fits( cantilever_job &Job, tube_fits const &Fits, bool const Swapped ) {
    static std::unordered_map<std::string, tube_choice, string_hash, std::equal_to<>> choices;
    auto const choicekey { tube_choice_key( Job.suspension.data, Job.pole, Job.attach.y - Job.wire.y, Job.input, Job.turned ) };
    if( auto const known { choices.find( choicekey ) }; known != choices.end() ) {
        auto overrides { Job.input.overrides };
        for( auto const &[ role, part ] : known->second.tubes ) { overrides[ role ] = part; }
        Job.solved = job_solve( Job, overrides, known->second.drop, Job.result );
        if( Job.solved ) { Job.result.values[ "strut_mount.drop" ] = known->second.drop; }
        return;
    }
    tube_choice won;
    choose_fits( Job, Fits, Swapped, won );
    if( false == Job.solved ) {
        Job.solved = job_solve( Job, Job.input.overrides, 0.0, Job.result );
        return;
    }
    if( choices.size() >= 1024 ) { choices.clear(); }
    choices.try_emplace( choicekey, won );
}

void
job_fit( cantilever_job &Job ) {
    auto const &data { Job.suspension.data };
    // inny zestaw izolatorów (25 kV) bez kart katalogowych (Jan 2026-10-17: „lepić na oko”): rury ukośnika, odciągu i wysięgu
    // z izolatorem dobierane z tej samej rodziny części - długość bliska pierwotnej minus przyrost izolatora i po jednym
    // kroku w obie strony; wygrywa złożenie z najmniejszą liczbą uwag solvera, przy równej - najbliższe tej długości.
    // Rury podane w scenerii przez override nie są ruszane. Gdy mimo to zostają uwagi (zwykle uchwyt wysięgu 4050 wchodzi na
    // dłuższy izolator ukośnika - Jan 2026-10-17, 1232), dolny zaczep ukośnika schodzi co 0,1 m (najwyżej 0,5 m), aż uwag
    // nie będzie; zostaje najmniejsze obniżenie z najmniejszą liczbą uwag.
    tube_fits fits;
    // izolator podmieniony ręcznie w roli (override "*_insulator", Jan 2026-11-04: każdy izolator na każdym wysięgniku) - rury
    // dobierane tak samo jak przy zestawie
    auto const swapped { false == data.insulators.empty() || std::ranges::any_of( data.overrides, []( std::pair<std::string, std::string> const &O ) {
        return O.first.size() > 10 && O.first.ends_with( "_insulator" ); } ) };
    if( swapped ) {
        for( auto const *tube : { "strut", "stay", "steady" } ) { fit_swapped_tube( Job, tube, fits ); }
    }
    if( data.stay_shift != 0.0 ) { fit_shifted_tube( Job, "stay", fits ); }
    if( data.strut_shift != 0.0 ) { fit_shifted_tube( Job, "strut", fits ); }
    if( fits.empty() ) { Job.solved = job_solve( Job, Job.input.overrides, 0.0, Job.result ); }
    else { solve_fits( Job, fits, swapped ); }
}

// the placement and its part of the scenery: a point of the cantilever, a placed part
glm::dvec3
placement_in_scene( cantilever_job const &Job, catenary::cantilever_placement const &At ) {
    auto const scene { catenary::cantilever_to_scene( At, Job.heading ) };
    return glm::dvec3 { Job.wire.x + scene.offset[ 0 ], Job.wire.y + scene.offset[ 1 ], Job.wire.z + scene.offset[ 2 ] };
}

glm::dvec3
point_in_scene( cantilever_job const &Job, glm::dvec3 const &At ) {
    catenary::cantilever_placement point;
    for( int row = 0; row < 3; ++row ) { point.position[ row ] = axis_of( At, row ); }
    return placement_in_scene( Job, point );
}

// a unit vector of the cantilever (0 - X, 1 - Y) in the scenery
std::array<double, 3>
cantilever_axis( int const Axis, double const Heading ) {
    catenary::cantilever_placement unit;
    unit.position[ Axis ] = 1.0;
    auto const scene { catenary::cantilever_to_scene( unit, Heading ) };
    return { scene.offset[ 0 ], scene.offset[ 1 ], scene.offset[ 2 ] };
}

// obrót wysięgnika na zawiasach od temperatury (łańcuch z kotwieniem środkowym): cały wysięgnik razem z głowicami zawiasów
// obraca się wokół pionu przez oś zawiasu ukośnika tak, żeby uchwyt liny nośnej przesunął się wzdłuż toru o przesuw liny;
// słup, fundament, mocowania, tyły, konsole i pręty odciągu zostają. Bez zawiasu (wpis bez słupa, mocowanie sztywne) - bez obrotu
struct cantilever_swing {
    double sine { 0.0 };
    double cosine { 1.0 };
    double x { 0.0 };       // oś obrotu w układzie wysięgnika
    double y { 0.0 };
    catenary::cantilever_placement const *hinge { nullptr };
    bool loose { false };           // wysięgnik luźny (rozbiórka)
    double loose_angle { 0.0 };     // stopnie
    std::vector<catenary::cantilever_placement> unswung;    // luźny: położenie części przed obrotem, do kołysania
    void turn( double const X, double const Y, double &OutX, double &OutY ) const {
        auto const dx { X - x };
        auto const dy { Y - y };
        OutX = x + cosine * dx - sine * dy;
        OutY = y + sine * dx + cosine * dy;
    }
};

// obrót części wokół pionu (układ wysięgnika), bez przesunięcia
void
rotate_placement( catenary::cantilever_placement &Placement, double const Sine, double const Cosine ) {
    std::array<double, 9> rotated;
    auto const &r { Placement.rotation };
    for( int column = 0; column < 3; ++column ) {
        rotated[ 0 + column ] = Cosine * r[ 0 + column ] - Sine * r[ 3 + column ];
        rotated[ 3 + column ] = Sine * r[ 0 + column ] + Cosine * r[ 3 + column ];
        rotated[ 6 + column ] = r[ 6 + column ];
    }
    std::ranges::copy( rotated, Placement.rotation.begin() );
}

void
reset_swing( scene_suspension &Suspension ) {
    Suspension.loose_parts.clear();
    Suspension.sway = 0.0;
    Suspension.sway_strength = 0.0;
    Suspension.swaying = false;
    Suspension.swing = 0.0;
    std::ranges::fill( Suspension.swing_wire, 0.0 );
    std::ranges::fill( Suspension.swing_rope, 0.0 );
}

// promień od zawiasu do uchwytu liny nośnej
double
swing_radius( cantilever_job const &Job, catenary::cantilever_placement const &Hinge ) {
    auto const *clamp { Job.result.find( "messenger_clamp" ) };
    return Hinge.position[ 1 ] - ( clamp != nullptr ? clamp->position[ 1 ] : Job.input.messenger.y );
}

// do obrotu od temperatury bez składania (turn_suspension): oś, promień i kąt jak w swing_cantilever
void
mark_turnable( cantilever_job const &Job, cantilever_swing const &Swing ) {
    auto &Suspension { Job.suspension };
    Suspension.turnable = false;
    Suspension.turn_parts.clear();
    glm::dvec3 turnshift;
    if( Swing.hinge == nullptr || Job.dismantled != 0 || Swing.loose || false == swing_shift( Suspension, turnshift ) ) { return; }
    auto const axis { cantilever_axis( 0, Job.heading ) };
    auto const radius { swing_radius( Job, *Swing.hinge ) };
    if( false == ( radius > 0.3 ) ) { return; }
    auto const along { turnshift.x * axis[ 0 ] + turnshift.z * axis[ 2 ] };
    Suspension.turnable = true;
    Suspension.turn_hinge[ 0 ] = Swing.hinge->position[ 0 ];
    Suspension.turn_hinge[ 1 ] = Swing.hinge->position[ 1 ];
    Suspension.turn_heading = Job.heading;
    Suspension.turn_wire = Job.wire;
    Suspension.turn_radius = radius;
    Suspension.turn_axis[ 0 ] = axis[ 0 ];
    Suspension.turn_axis[ 1 ] = axis[ 2 ];
    Suspension.turn_messenger = Job.input.messenger.y;
    Suspension.turn_by_temperature = glm::length( turnshift ) > 1e-4 ? std::asin( std::clamp( along / radius, -0.5, 0.5 ) ) : 0.0;
    Suspension.turn_extra = Suspension.data.turn_by_hand * std::numbers::pi / 180.0;
}

// what the suspension keeps of the turn: the angle, how far the wire and the messenger went with it
void
keep_swing( cantilever_job const &Job, cantilever_swing const &Swing, double const Degrees ) {
    auto &Suspension { Job.suspension };
    Suspension.swing = Degrees;
    // przesunięcie przewodu (zero układu) i liny nośnej z wysięgnikiem, do końców przęseł
    auto const moved = [ &Job, &Swing ]( double const Y, double *Target ) {
        catenary::cantilever_placement at;
        Swing.turn( 0.0, Y, at.position[ 0 ], at.position[ 1 ] );
        at.position[ 1 ] -= Y;
        auto const part { catenary::cantilever_to_scene( at, Job.heading ) };
        std::ranges::copy( part.offset, Target );
    };
    moved( 0.0, Suspension.swing_wire.data() );
    moved( Job.input.messenger.y, Suspension.swing_rope.data() );
}

void
swing_cantilever( cantilever_job &Job, cantilever_swing &Swing, glm::dvec3 const &Shift, bool const Bytemperature ) {
    auto const &data { Job.suspension.data };
    // oś X wysięgnika w scenerii (wzdłuż toru)
    auto const axis { cantilever_axis( 0, Job.heading ) };
    auto const along { Bytemperature ? Shift.x * axis[ 0 ] + Shift.z * axis[ 2 ] : 0.0 };
    auto const radius { swing_radius( Job, *Swing.hinge ) };
    if( false == ( radius > 0.3 ) ) { return; }
    // od temperatury (przesuw liny wzdłuż toru) plus ręczny obrót z wpisu (turn_by_hand)
    auto const angle { std::asin( std::clamp( along / radius, -0.5, 0.5 ) ) + ( data.turn_by_hand + Swing.loose_angle ) * std::numbers::pi / 180.0 };
    Swing.sine = std::sin( angle );
    Swing.cosine = std::cos( angle );
    Swing.x = Swing.hinge->position[ 0 ];
    Swing.y = Swing.hinge->position[ 1 ];
    if( false == Swing.unswung.empty() ) {
        auto &suspension { Job.suspension };
        suspension.loose_hinge[ 0 ] = Swing.x;
        suspension.loose_hinge[ 1 ] = Swing.y;
        suspension.loose_angle = data.turn_by_hand + Swing.loose_angle;
        suspension.loose_heading = Job.heading;
        suspension.loose_wire = Job.wire;
    }
    for( auto &placement : Job.result.parts ) {
        if( swing_fixed( placement.role ) ) { continue; }
        Swing.turn( placement.position[ 0 ], placement.position[ 1 ], placement.position[ 0 ], placement.position[ 1 ] );
        rotate_placement( placement, Swing.sine, Swing.cosine );
    }
    auto const degrees { std::asin( Swing.sine ) * 180.0 / std::numbers::pi };
    // kontrola obrotu wysięgnika (Głowacki: najwyżej 12° na skrajnych słupach odcinka)
    if( Job.dismantled == 0 && std::abs( degrees - data.turn_by_hand ) > 12.0 ) {
        Job.result.warnings.push_back( std::format( "cantilever of suspension \"{}\" swings {} deg at {} C, more than 12 deg allowed; the middle anchor is too far away",
                                                    data.name, text_number( std::abs( degrees ), 1 ), text_number( Global.AirTemperature, 1 ) ) );
    }
    if( Job.probe == nullptr ) { keep_swing( Job, Swing, degrees ); }
}

// the parts taken off a dismantled net and the turn on the hinges
void
job_swing( cantilever_job &Job, cantilever_swing &Swing ) {
    auto const &data { Job.suspension.data };
    if( Job.probe == nullptr ) { reset_swing( Job.suspension ); }
    // rozbiórka: części zdjęte, wysięgnik przechylny obrócony luźno na zawiasach (bez drutu nic go nie trzyma)
    Job.dismantled = Job.solved ? suspension_dismantled( Job.suspension ) : 0;
    auto const turned { Job.solved ? dismantle( Job.result, data, data.name + "@" + text_number( data.pole[ 0 ], 1 ) + " " + text_number( data.pole[ 2 ], 1 ), Job.dismantled ) : std::numeric_limits<double>::quiet_NaN() };
    Swing.loose = false == std::isnan( turned );
    Swing.loose_angle = Swing.loose ? turned : 0.0;
    glm::dvec3 shift;
    Swing.hinge = Job.solved && Job.pole != nullptr ? Job.result.find( "strut_hinge" ) : nullptr;
    auto const bytemperature { Swing.hinge != nullptr && Job.dismantled == 0 && swing_shift( Job.suspension, shift ) && glm::length( shift ) > 1e-4 };
    if( Job.probe == nullptr ) { mark_turnable( Job, Swing ); }
    if( Swing.hinge == nullptr ) { return; }
    // wysięgnik luźny: położenie części przed obrotem, do kołysania (te same części, które obraca zawias)
    if( Swing.loose && Job.probe == nullptr ) { Swing.unswung = Job.result.parts; }
    if( bytemperature || data.turn_by_hand != 0.0 || Swing.loose ) { swing_cantilever( Job, Swing, shift, bytemperature ); }
}

// obrotowy uchwyt liny 4170 (przęsła naprężenia, teowniki): głowica obrócona wokół pionu w kierunek liny nośnej łańcucha
// (model stoi wzdłuż toru, czyli wzdłuż X wysięgnika); podstawa zostaje
void
turn_rope_clamps( cantilever_job &Job ) {
    glm::dvec2 direction;
    for( auto &placement : Job.result.parts ) {
        if( placement.role != "messenger_clamp" || placement.part.compare( 0, 4, "4170" ) != 0 ) { continue; }
        if( false == rope_direction( Job.suspension, direction ) ) { break; }
        auto const ax { cantilever_axis( 0, Job.heading ) };
        auto const ay { cantilever_axis( 1, Job.heading ) };
        auto const x { direction.x * ax[ 0 ] + direction.y * ax[ 2 ] };
        auto const y { direction.x * ay[ 0 ] + direction.y * ay[ 2 ] };
        auto angle { std::atan2( y, x ) };
        // głowica symetryczna: najwyżej ćwierć obrotu w którąkolwiek stronę
        if( angle > 0.5 * std::numbers::pi ) { angle -= std::numbers::pi; }
        if( angle < -0.5 * std::numbers::pi ) { angle += std::numbers::pi; }
        rotate_placement( placement, std::sin( angle ), std::cos( angle ) );
    }
}

// druga sieć: punkty eksportowane przez klocki (y, z w układzie wysięgnika, zero w przewodzie A) do scenerii
bool
second_net_point( cantilever_job const &Job, cantilever_swing const &Swing, std::string const &Name, double *Target ) {
    auto const &values { Job.result.values };
    auto const y { values.find( Name + ".y" ) };
    auto const z { values.find( Name + ".z" ) };
    if( false == Job.solved || y == values.end() || z == values.end() ) { return false; }
    catenary::cantilever_placement at;
    Swing.turn( 0.0, y->second, at.position[ 0 ], at.position[ 1 ] );
    at.position[ 2 ] = z->second;
    auto const point { placement_in_scene( Job, at ) };
    Target[ 0 ] = point.x;
    Target[ 1 ] = point.y;
    Target[ 2 ] = point.z;
    return true;
}

void
second_net_points( cantilever_job &Job, cantilever_swing const &Swing ) {
    auto &Suspension { Job.suspension };
    // (wire_a / wire_b 102x, 0120, 120x to dwa przewody jednej sieci 2C, nie druga sieć)
    Suspension.has_net_b_wire = second_net_point( Job, Swing, "second_wire", Suspension.net_b_wire.data() );
    Suspension.has_net_b_rope = second_net_point( Job, Swing, "messenger_clamp_b", Suspension.net_b_rope.data() );
    // the tees with two networks (0181 - 0184, 0192 - 0194) tell their points by other names
    if( false == Suspension.has_net_b_rope ) {
        Suspension.has_net_b_rope = second_net_point( Job, Swing, "messenger_b_at", Suspension.net_b_rope.data() ) || second_net_point( Job, Swing, "messenger_b", Suspension.net_b_rope.data() );
        if( Suspension.has_net_b_rope && false == Suspension.has_net_b_wire ) { Suspension.has_net_b_wire = second_net_point( Job, Swing, "wire_b", Suspension.net_b_wire.data() ); }
    }
    Suspension.has_low_rope = second_net_point( Job, Swing, "messenger_clamp_low", Suspension.low_rope.data() );
    Suspension.has_wire_pair = second_net_point( Job, Swing, "wire_a", Suspension.wire_pair[ 0 ].data() ) && second_net_point( Job, Swing, "wire_b", Suspension.wire_pair[ 1 ].data() );
}

void
report_remarks( cantilever_job const &Job ) {
    auto const &name { Job.suspension.data.name };
    // uwagi solvera to informacja o dopasowaniu części, nie błąd scenerii; błędem jest dopiero wysięgnik, którego nie da się złożyć
    for( auto const &warning : Job.result.warnings ) {
        if( false == Job.solved ) { ErrorLog( Job.label + "can't be assembled: " + warning ); }
        else if( loading().notes.insert( warning ).second ) { WriteLog( ( "Catenary: " + warning + " (first seen in suspension \"" + ( name.empty() ? std::string( "none" ) : name ) + "\")" ).c_str() ); }
    }
}

// what the drawing of an assembled cantilever goes by
struct cord_end_seen { glm::dvec3 at; glm::dvec3 into; };
struct cantilever_drawing {
    scene_chain *carrying { nullptr };  // łańcuch, w którym jest podwieszenie: linki z bryłą proceduralną rysuje jego przęsło
    std::string fittingskin;
    std::string arresterskin;
    std::string arresterskin_default;   // tekstura odgromnika z wpisu ("skin"), jak przy wysięgnikach 6130; pusta - tekstura osprzętu
    bool pulloff { false };             // odciąg sieci (karty 0311-0326, złożenia pulloff*)
    double passlift { 0.0 };            // odciąg pośredni: zacisk 5640 na linie nośnej zamiast owinięcia
    bool passfrom { false };            // odciąg dalszy: lina z otworu zacisku 5640 odciągu, od którego idzie - bez kauszy na początku
    std::vector<cord_end_seen> cordends;
    std::vector<catenary::cantilever_placement> cordfittings;
    std::vector<glm::dvec3> thimbles;   // ucha z wkładką: druga w tym samym uchu (para lin ramion) obok, wzdłuż sworznia
    int cordstate { 0 };                // stan linek (Jan 2026-12-04: kausze i złączki jak linka, do której należą)
};

// Jan 2026-11-01: wysięgnik (także na bramce) zawsze z tekstur siec_trakcyjna/siec*; dawne wpisy na bramkach mają w `skin`
// teksturę bramki (dla zwisu) - taka idzie do zwisu, a wysięgnik dostaje domyślną
bool
fitting_named( std::string_view const Skin ) {
    return Skin.compare( 0, 19, "siec_trakcyjna/siec" ) == 0;
}

std::string
job_pole_skin( cantilever_job const &Job, std::string const &Pole ) {
    auto const &Suspension { Job.suspension };
    auto const &data { Suspension.data };
    auto const *poletype { Job.catalog.pole( Pole ) };
    // zwis z własną teksturą w katalogu (stare bramki): tekstura bramki do niego nie pasuje, tylko te z jego zestawu (jak na liście w edytorze)
    if( poletype != nullptr && false == poletype->drop.empty() && false == poletype->skin.empty() ) {
        return catenary::skin_set( data.pole_skin ) == catenary::skin_set( poletype->skin ) ? data.pole_skin : poletype->skin;
    }
    if( false == data.pole_skin.empty() ) { return data.pole_skin; }
    if( poletype != nullptr && false == poletype->drop.empty() ) {
        // zwis: tekstura bramki, na której wisi
        if( false == data.skin.empty() && false == fitting_named( data.skin ) ) { return data.skin; }
        if( auto const *gantry { drop_gantry( data, *poletype ) }; gantry != nullptr && false == gantry->data.skin.empty() ) { return gantry->data.skin; }
        if( false == Suspension.skin.empty() && false == fitting_named( Suspension.skin ) ) { return Suspension.skin; }
        return std::string( "none" );
    }
    return poletype != nullptr && false == poletype->skin.empty() ? poletype->skin : std::string( "none" );
}

void
reset_solids( scene_suspension &Suspension ) {
    Suspension.has_saddle = false;
    Suspension.copper.clear();
    Suspension.steel.clear();
    Suspension.guy_ends.clear();
    Suspension.cord_lines.clear();
    Suspension.cords_on_span = false;
    Suspension.has_arrester_earth = false;
    Suspension.has_arrester_lead = false;
}

// the chain the suspension is in
scene_chain *
carrying_chain( scene_suspension const &Suspension ) {
    auto const &name { Suspension.data.name };
    if( name.empty() ) { return nullptr; }
    auto const found { std::ranges::find_if( Chains, [ &Suspension, &name ]( scene_chain const &Chain ) {
        return false == Chain.removed && Chain.file == Suspension.file
            && std::ranges::find( Chain.data.suspensions, name ) != Chain.data.suspensions.end(); } ) };
    return found != Chains.end() ? std::to_address( found ) : nullptr;
}

// słup postawiony przez ten wpis; nullptr - stawia go inny
catenary::cantilever_placement const *
standing_pole( catenary::cantilever_result const &Result ) {
    auto const found { std::ranges::find_if( Result.parts, []( catenary::cantilever_placement const &Placement ) { return Placement.role == "pole"; } ) };
    return found != Result.parts.end() ? std::to_address( found ) : nullptr;
}

// odgromnik rożkowy 7310 (karty 0681/0683/0684, użytkownik 2026-11-21): przy szczycie słupa od strony toru, mocowanie wg głębokości
// słupa (tył regulowany po drugiej stronie, jak 6130-00), linka 9812-6 (4 m) łukiem do liny nośnej. Układ jak w mocowaniach: zero na
// płaszczyźnie przylegania, słup w +Y; słup przechylony - odgromnik z nim (obrót części słupa)
struct arrester_frame {
    // kopia: części odgromnika dokładane do result.parts przenoszą ich tablicę w pamięci
    catenary::cantilever_placement standing;
    catenary::earthing_arm const &arm;
    bool away;              // na drugiej stronie słupa
    double height;
    double face;
    double sine;            // obrót modelu z wpisu ("turn")
    double cosine;
};

// punkt w układzie słupa (zero w osi na wysokości główki szyny, -Y do toru) do układu wysięgnika
catenary::cantilever_placement
arrester_local( arrester_frame const &Frame, double const X, double const Y, double const Z ) {
    auto const &standing { Frame.standing };
    catenary::cantilever_placement placement;
    std::ranges::copy( standing.rotation, placement.rotation.begin() );
    // na drugiej stronie słupa: X i Y modelu odwrócone (obrót o 180° wokół osi słupa), punkty też
    std::array<double, 3> const in { Frame.away ? -X : X, Frame.away ? -Y : Y, Z };
    for( int row = 0; row < 3; ++row ) {
        placement.position[ row ] = standing.position[ row ];
        for( int column = 0; column < 3; ++column ) { placement.position[ row ] += standing.rotation[ row * 3 + column ] * in[ column ]; }
        if( Frame.away ) {
            placement.rotation[ row * 3 + 0 ] = -standing.rotation[ row * 3 + 0 ];
            placement.rotation[ row * 3 + 1 ] = -standing.rotation[ row * 3 + 1 ];
        }
    }
    return placement;
}

// obrót modelu wokół pionu z wpisu ("turn"): model ułożony inaczej niż mocowania (użytkownik 2026-11-21: obrócony o 90°)
void
arrester_turn( catenary::cantilever_placement &Placement, double const Turn ) {
    if( Turn == 0.0 ) { return; }
    auto const angle { Turn * std::numbers::pi / 180.0 };
    auto const c { std::cos( angle ) };
    auto const sn { std::sin( angle ) };
    std::array<double, 9> const spin { c, -sn, 0.0, sn, c, 0.0, 0.0, 0.0, 1.0 };
    std::array<double, 9> rotated;
    for( int cell = 0; cell < 9; ++cell ) {
        rotated[ cell ] = 0.0;
        for( int k = 0; k < 3; ++k ) { rotated[ cell ] += Placement.rotation[ cell / 3 * 3 + k ] * spin[ k * 3 + cell % 3 ]; }
    }
    std::ranges::copy( rotated, Placement.rotation.begin() );
}

// punkt modelu odgromnika w scenerii
glm::dvec3
arrester_point( cantilever_job const &Job, arrester_frame const &Frame, double const *Point ) {
    return placement_in_scene( Job, arrester_local( Frame, Frame.cosine * Point[ 0 ] - Frame.sine * Point[ 1 ], Frame.face + Frame.sine * Point[ 0 ] + Frame.cosine * Point[ 1 ], Frame.height + Point[ 2 ] ) );
}

// the parts of the arrester and where its leads begin
void
put_arrester( cantilever_job &Job, cantilever_drawing &Drawing, arrester_frame const &Frame, std::string_view const Mount, double const Depth, bool const Earthed ) {
    auto &Suspension { Job.suspension };
    auto const &arm { Frame.arm };
    auto front { arrester_local( Frame, 0.0, Frame.face, Frame.height ) };
    front.role = "arrester";
    front.part = Mount;
    arrester_turn( front, arm.turn );
    Job.result.parts.push_back( front );
    if( false == arm.back.empty() ) {
        auto back { arrester_local( Frame, 0.0, Frame.face + Depth, Frame.height ) };
        back.role = "arrester";
        back.part = arm.back;
        arrester_turn( back, arm.turn + arm.back_turn );
        Job.result.parts.push_back( back );
    }
    Drawing.arresterskin = arm.skin;
    Drawing.arresterskin_default = arm.skin_default;
    // linka 9812-6: od punktu "wire" odgromnika łukiem do uchwytu równoległego na linie nośnej 1 m od słupa (karty 0683 / 0684;
    // uchwyt wg przekroju liny - arrester_clamp_part). Uchwyt i linkę rysuje przęsło (arrester_lead) z linii tak, jak ją
    // rysuje (Jan 2026-12-06: liczone tu z punktu uchwytu liny przy wysięgniku nie trafiały w linę - na metrze lina już opada
    // ze zwisu i ucieka w bok na łuku). Tu tylko przyłącze odgromnika: wire_2 i kierunek wire_2_end modelu, w scenerii
    if( Drawing.carrying != nullptr ) {
        auto const lug { arrester_point( Job, Frame, arm.wire.data() ) };
        Suspension.arrester_lead[ 0 ] = lug;
        Suspension.arrester_lead[ 1 ] = arm.has_wire_end ? arrester_point( Job, Frame, arm.wire_end.data() ) : lug + glm::dvec3 { 0.0, -0.1, 0.0 };
        auto const &chaintype { Drawing.carrying->data.type };
        Suspension.arrester_clamp = arrester_clamp_part( chaintype.empty() ? nullptr : catenary::types().find( chaintype ) );
        Suspension.has_arrester_lead = true;
    }
    // przyłącze do uszynienia: punkty w scenerii, linkę do liny uszynienia dorysuje przęsło z tą liną. Tylko jako opcja na
    // słupach, które ją dopuszczają (betonowe; Jan 2026-12-06: na stalowych tej linki nie ma)
    if( arm.has_earth && Earthed ) {
        Suspension.arrester_earth[ 0 ] = arrester_point( Job, Frame, arm.earth.data() );
        Suspension.arrester_earth[ 1 ] = arrester_point( Job, Frame, arm.earth_end.data() );
        Suspension.has_arrester_earth = true;
    }
}

// czemu odgromnika nie da się postawić; pusty - da się
std::string
arrester_problem( catenary::suspension const &Data, catenary::cantilever_pole const *Pole, catenary::earthing_arm const *Arm, catenary::cantilever_placement const *Standing ) {
    if( Pole == nullptr || Arm == nullptr ) { return "pole " + Data.pole_type + " takes no lightning arrester (\"arrester\" in traction_supports.txt)"; }
    if( false == Pole->drop.empty() || Pole->gantry ) { return "lightning arresters on gantries (7310-04) aren't done yet"; }
    if( Standing == nullptr ) { return "the pole of suspension \"" + Data.name + "\" is put by another entry - the arrester goes on that one"; }
    return {};
}

void
job_arrester( cantilever_job &Job, cantilever_drawing &Drawing ) {
    auto const &data { Job.suspension.data };
    if( false == data.arrester || false == data.has_pole ) { return; }
    // wysokości od zera modelu słupa (standing), które już stoi o "pole_lift" wyżej / niżej: słup z katalogu, nie podniesiony
    // (podniesiony liczył przesunięcie drugi raz)
    auto const *pole { Job.catalog.pole( data.pole_type ) };
    auto const *arm { pole != nullptr && false == pole->arrester.empty() ? Job.catalog.arrester( pole->arrester ) : nullptr };
    auto const *standing { standing_pole( Job.result ) };
    // z pustym opisem są wszystkie trzy (arrester_problem)
    if( auto const problem { arrester_problem( data, pole, arm, standing ) }; pole == nullptr || arm == nullptr || standing == nullptr || false == problem.empty() ) {
        note_once( problem );
        return;
    }
    auto const height { ( pole->top > 0.0 ? pole->top - arm->plate : pole->mount_max + 0.3 ) - data.arrester_drop };
    auto const depth { pole->depth( height ) };
    auto const mount { arm->mount_for( depth, pole->width ) };
    if( mount.empty() ) {
        if( loading().notes.insert( "arrester " + arm->name + " doesn't fit pole " + data.pole_type ).second ) { WriteLog( ( "Catenary: the bolts of arrester " + arm->name + " are too short for pole " + data.pole_type ).c_str() ); }
        return;
    }
    auto const angle { arm->turn * std::numbers::pi / 180.0 };
    put_arrester( Job, Drawing, { *standing, *arm, data.arrester_away, height, -0.5 * depth, std::sin( angle ), std::cos( angle ) }, mount, depth, pole->arrester_earth && data.arrester_earth );
}

// odciągi słupa do ziemi (Jan 2026-12-01): przy wpisie, który stawia słup; bryły jak linki (rysuje je przęsło łańcucha)
void
job_guys( cantilever_job const &Job, bool const Inchain ) {
    auto &Suspension { Job.suspension };
    auto const &data { Suspension.data };
    if( data.guys.empty() || Job.pole == nullptr ) { return; }
    auto const *standing { standing_pole( Job.result ) };
    if( standing == nullptr ) {
        note_once( "the pole of suspension \"" + data.name + "\" is put by another entry - its guys go on that one" );
        return;
    }
    if( false == Inchain ) {
        note_once( "suspension \"" + data.name + "\" isn't in a chain, its guys aren't drawn" );
        return;
    }
    guy_pole frame;
    frame.pole = Job.pole;
    frame.base = placement_in_scene( Job, *standing );
    for( int axis = 0; axis < 3; ++axis ) {
        auto unit { *standing };
        for( int row = 0; row < 3; ++row ) { unit.position[ row ] += standing->rotation[ row * 3 + axis ]; }
        frame.axes[ axis ] = placement_in_scene( Job, unit ) - frame.base;
    }
    pole_guys( frame, data.guys, "suspension \"" + data.name + "\": ", loading().notes, Suspension.steel, Suspension.cord_lines, Suspension.guy_ends );
}

// odciągi nóg bramki, na której stoi ten wysięgnik, gdy to on je niesie (Jan 2026-12-03)
void
job_gantry_guys( scene_suspension &Suspension ) {
    auto const own { static_cast<std::size_t>( &Suspension - Suspensions.data() ) };
    if( own >= Suspensions.size() ) { return; }
    for( auto const g : gantries_carried( own ) ) { gantry_guys( Gantries[ g ], loading().notes, Suspension.steel, Suspension.cord_lines, Suspension.guy_ends ); }
}

// linka z bryłą proceduralną z katalogu; nullptr - zwykła część (albo podwieszenie nie w łańcuchu)
catenary::cantilever_part const *
cord_part( cantilever_job const &Job, cantilever_drawing const &Drawing, catenary::cantilever_placement const &Placement ) {
    auto const *catalogued { Drawing.carrying != nullptr ? Job.catalog.part( Placement.part ) : nullptr };
    return catalogued != nullptr && catalogued->solid > 0.0 ? catalogued : nullptr;
}

void
see_cord_ends( cantilever_job const &Job, cantilever_drawing &Drawing ) {
    for( auto const &placement : Job.result.parts ) {
        auto const *catalogued { cord_part( Job, Drawing, placement ) };
        if( catalogued == nullptr ) { continue; }
        glm::dvec3 from;
        glm::dvec3 to;
        cord_ends( placement, *catalogued, from, to );
        if( glm::length( to - from ) < 1e-6 ) { continue; }
        Drawing.cordends.emplace_back( from, glm::normalize( to - from ) );
        Drawing.cordends.emplace_back( to, glm::normalize( from - to ) );
    }
}

// koniec przechodzi w inną linkę (lina odciągu w uchwycie ramion 4270): inny koniec w tym samym miejscu, linka idzie dalej, choćby
// załamana (Jan 2026-12-05: lina w 4270 łamie się w górę do liny nośnej - przy -0,7 dostawała tam kauszę "w nic")
bool
passes_on( cantilever_drawing const &Drawing, glm::dvec3 const &At, glm::dvec3 const &Into ) {
    return std::ranges::any_of( Drawing.cordends, [ &At, &Into ]( cord_end_seen const &Other ) {
        return glm::length( Other.at - At ) < 0.02 && glm::dot( Other.into, Into ) < 0.0; } );
}

// whether Other is a pull-off which goes on from the suspension. Its "pull_from" is looked at first: almost no suspension has one, and
// this is asked of all of them for every suspension
bool
pulled_from( scene_suspension const &Other, scene_suspension const &Suspension ) {
    return false == Other.data.pull_from.empty() && Other.data.pull_from == Suspension.data.name && false == Other.removed && Other.file == Suspension.file;
}

bool
pulled_further( scene_suspension const &Suspension ) {
    return std::ranges::any_of( Suspensions, [ &Suspension ]( scene_suspension const &Other ) { return pulled_from( Other, Suspension ); } );
}

void
see_pulloff( cantilever_job const &Job, cantilever_drawing &Drawing ) {
    auto const &Suspension { Job.suspension };
    auto const &data { Suspension.data };
    auto const *pulloffscheme { Drawing.carrying != nullptr ? Job.catalog.scheme( data.card, data.execution ) : nullptr };
    Drawing.pulloff = pulloffscheme != nullptr && pulloffscheme->assembly.rfind( "pulloff", 0 ) == 0;
    if( false == Drawing.pulloff ) { return; }
    // odciąg pośredni: lina idzie dalej (inny odciąg ma "pull_from" na ten) - na linie nośnej zacisk 5640 zamiast owinięcia
    if( pulled_further( Suspension ) ) { Drawing.passlift = pass_clamp_lift(); }
    Drawing.passfrom = false == data.pull_from.empty() && false == data.has_pole && pass_clamp_lift() > 0.0;
}

// one cord of the cantilever, from end to end
struct cantilever_cord {
    glm::dvec3 from { 0.0 };
    glm::dvec3 to { 0.0 };
    double span { 0.0 };
    double rope { 0.0 };
    cord_end_style style {};
    std::string role {};
    bool dressed { false };         // kausze i końcówki na końcach
    bool bare_start { false };      // koniec "from" goły
    bool pulloffrope { false };     // lina odciągu sieci przy słupie: kausza i 2 x 5270-3 (karty 43-0361 / 0362 / 0371 / 0372)
    bool flat { false };            // kausze na płasko (thimble_at)
};

cantilever_cord
cord_of( cantilever_job const &Job, cantilever_drawing const &Drawing, catenary::cantilever_placement const &Placement, catenary::cantilever_part const &Part ) {
    auto const &Suspension { Job.suspension };
    auto const &data { Suspension.data };
    cantilever_cord cord;
    cord_ends( Placement, Part, cord.from, cord.to );
    cord.span = glm::length( cord.to - cord.from );
    cord.rope = Part.solid;
    cord.style = cord_end_style_of( cord.rope, Part.steel );
    cord.role = Placement.role.substr( 0, Placement.role.find( '.' ) );
    // kausze i końcówki: linki Cu / brąz (6301 + 6311) i liny stalowe 10 mm (6305 + 2 x 5290), dość długie na dwa końce, bez łącznika lin
    auto const reserve { catenary_crimp_at( cord.style.tip ) + 0.07 + ( cord.style.steel ? kSteelClipGap : 0.0 ) };
    // naddatek linki podwiązanego odciągu (w budowie) goły; sama linka podwiązania z kauszą tylko przy uchwycie liny - przy obejmie
    // 4210 owinięta luźno (Jan 2026-12-05)
    // linka z kauszą na jednym końcu (podwiązanie w budowie) potrzebuje miejsca tylko na nią (Jan 2026-12-06: przy krótkiej linkce kauszy
    // nie było)
    cord.bare_start = ( Job.dismantled == 4 || Job.dismantled == 5 ) && cord.role == "cord";
    cord.dressed = ( false == Part.steel || cord.style.steel ) && cord.role != "rope_tie" && cord.role != "cord_slack"
                && cord.span > ( cord.bare_start ? 1.0 : 2.0 ) * reserve + 0.05;
    auto const pulled { cord.role == "rope" || cord.role == "rope_upper" };
    if( Drawing.passfrom && pulled ) {
        glm::dvec3 const start { Suspension.has_pull_upper && cord.role == "rope_upper" ? Suspension.pull_upper : glm::dvec3 { data.attach[ 0 ], data.attach[ 1 ], data.attach[ 2 ] } };
        cord.bare_start = cord.bare_start || glm::length( point_in_scene( Job, cord.from ) - start ) < 0.05;
    }
    cord.pulloffrope = Drawing.pulloff && pulled;
    // lina do łapki rurowych rozjazdowych (105x, 125x, 127x): kausze na płasko na obu końcach (Jan 2026-12-26)
    cord.flat = cord.pulloffrope || ( cord.role == "rope" && Job.scheme->assembly.starts_with( "rope_arms" ) );
    return cord;
}

// kausza na końcu linki w Eye, linka od niej w stronę Into
std::vector<glm::dvec3>
thimble_at( cantilever_drawing &Drawing, cantilever_cord const &Cord, glm::dvec3 const &Eye, glm::dvec3 const &Into, bool const Flat ) {
    auto frame { cord_end_at( Eye, Into ) };
    // na płasko: wkładka obrócona o 90 stopni wokół linki (Jan 2026-12-06: kausza liny odciągu przy uchu izolatora)
    if( Flat ) {
        auto const crossed { glm::cross( frame.into, frame.side ) };
        if( glm::length( crossed ) > 1e-6 ) { frame.side = glm::normalize( crossed ); }
    }
    // drugie ucho w tym samym miejscu: przesunięte wzdłuż sworznia o grubość wkładki
    auto const pin { glm::cross( frame.into, frame.side ) };
    auto const taken { std::ranges::count_if( Drawing.thimbles, [ &Eye ]( glm::dvec3 const &Other ) { return glm::length( Other - Eye ) < 0.01; } ) };
    frame.eye = Eye + pin * ( Cord.style.width * static_cast<double>( taken ) );
    Drawing.thimbles.push_back( Eye );
    if( Cord.pulloffrope ) {
        auto style { Cord.style };
        style.steel = true;
        return cord_thimble( frame, Cord.rope, style, Drawing.cordfittings, "5270-03" );
    }
    return cord_thimble( frame, Cord.rope, Cord.style, Drawing.cordfittings );
}

// the way of the cord in the axes of the cantilever, its fittings at the ends
std::vector<glm::dvec3>
cord_path( cantilever_drawing &Drawing, cantilever_cord const &Cord ) {
    auto const &from { Cord.from };
    auto const &to { Cord.to };
    std::vector<glm::dvec3> path;
    auto const into { Cord.span > 1e-6 ? ( to - from ) / Cord.span : glm::dvec3 { 0.0, 0.0, -1.0 } };
    if( Cord.dressed && false == Cord.bare_start && false == passes_on( Drawing, from, into ) ) { path = thimble_at( Drawing, Cord, from, into, Cord.flat ); }
    else { path.push_back( from ); }
    if( auto const onrope { Cord.dressed && ( Cord.role == "rope_end" || Cord.role == "rope_upper" ) }; onrope && Drawing.passlift > 0.0 ) {
        // odciąg pośredni: lina w otwór zacisku 5640 nad liną nośną, dalej idzie lina następnego odciągu
        catenary::cantilever_placement clamp;
        clamp.role = "cord_fitting";
        clamp.part = kPassClamp;
        for( int row = 0; row < 3; ++row ) { clamp.position[ row ] = axis_of( to, row ); }
        clamp.rotation[ 8 ] = 1.0;
        clamp.rotation[ 4 ] = 1.0;
        clamp.rotation[ 0 ] = 1.0;
        Drawing.cordfittings.push_back( clamp );
        path.push_back( to + glm::dvec3 { 0.0, 0.0, Drawing.passlift } );
    }
    else if( onrope ) {
        // lina odciągu na linie nośnej
        auto const tail { cord_on_messenger( to, from, Cord.rope, Drawing.cordfittings ) };
        path.insert( path.end(), tail.begin(), tail.end() );
    }
    else if( Cord.dressed && false == passes_on( Drawing, to, into * -1.0 ) ) {
        // lina odciągu sieci: kausza na płasko na obu końcach (sworzeń mocowania 4630 stoi pionowo)
        auto end { thimble_at( Drawing, Cord, to, into * -1.0, Cord.flat ) };
        path.insert( path.end(), end.rbegin(), end.rend() );
    }
    else { path.push_back( to ); }
    return path;
}

void
draw_cord( cantilever_job const &Job, cantilever_drawing &Drawing, catenary::cantilever_placement const &Placement, catenary::cantilever_part const &Part ) {
    auto &Suspension { Job.suspension };
    auto const cord { cord_of( Job, Drawing, Placement, Part ) };
    auto const path { cord_path( Drawing, cord ) };
    std::vector<glm::dvec3> scenepath;
    scenepath.reserve( path.size() );
    for( auto const &point : path ) { scenepath.push_back( point_in_scene( Job, point ) ); }
    // z bliska bryła (stalowe w kolorze stali, Cu w kolorze przewodów), z daleka odcinek w liniach przęsła
    auto &solid { Part.steel ? Suspension.steel : Suspension.copper };
    add_tube( solid, scenepath, cord.rope );
    auto const a { point_in_scene( Job, cord.from ) };
    auto const b { point_in_scene( Job, cord.to ) };
    Suspension.cord_lines.emplace_back( a.x, a.y, a.z );
    Suspension.cord_lines.emplace_back( b.x, b.y, b.z );
}

// linki (bryły) podwieszenia w łańcuchu i płaskownik wskaźnika We
void
draw_cords( cantilever_job const &Job, cantilever_drawing &Drawing ) {
    auto &Suspension { Job.suspension };
    auto &carrying { *Drawing.carrying };
    auto const &result { Job.result };
    // stan linek (Jan 2026-12-04: kausze i złączki jak linka, do której należą): bryły linek rysuje przęsło za podwieszeniem (przy
    // ostatnim - przęsło przed nim), w jego stanie
    Drawing.cordstate = carrying.data.state;
    auto const &names { carrying.data.suspensions };
    auto const offset { carrying.data.anchor_start.empty() ? 0u : 1u };
    auto const position { static_cast<std::size_t>( std::ranges::find( names, Suspension.data.name ) - names.begin() ) };
    // linka 0167: lina nad nim zmienia się razem z przęsłami
    if( Job.scheme->assembly == "aux_steady" ) { Suspension.cords_on_span = true; }
    // linka V wysięgu pomocniczego: jedna linka przez kauszę na dole, końce na linie przęseł (Jan 2026-12-04)
    auto const veeparts { vee_cords( result, Job.catalog, vee_frame { Job.wire, Job.heading, glm::dvec3 { 0.0, Job.input.messenger.y, Job.input.messenger.z } }, carrying, position + offset, Suspension, Drawing.cordfittings ) };
    auto const point { position + offset };
    if( auto const span { point + 1 < chain_points( carrying ) ? point : point - 1 }; span < carrying.spans.size() && carrying.spans[ span ] != nullptr ) { Drawing.cordstate = carrying.spans[ span ]->DamageFlag; }
    for( std::size_t index = 0; index < result.parts.size(); ++index ) {
        auto const &placement { result.parts[ index ] };
        if( auto const *catalogued { cord_part( Job, Drawing, placement ) }; catalogued != nullptr && false == veeparts.contains( index ) ) { draw_cord( Job, Drawing, placement, *catalogued ); }
    }
    // płaskownik wskaźnika We: bryła stalowa jak linki (rysuje ją przęsło łańcucha)
    auto const inscene = [ &Job ]( glm::dvec3 const &At ) { return point_in_scene( Job, At ); };
    for( auto const &placement : result.parts ) {
        if( placement.role == "sign_bar" ) { sign_bar_solid( placement, inscene, Suspension.steel ); }
    }
}

// koniec wpisu node model części: kąty, skala (gdy inna niż 1)
std::string
placement_tail( catenary::cantilever_scene_part const &Part ) {
    std::string entry { " angles " + text_number( Part.angles[ 0 ] ) + " " + text_number( Part.angles[ 1 ] ) + " " + text_number( Part.angles[ 2 ] ) };
    if( Part.scale[ 0 ] != 1.0 || Part.scale[ 1 ] != 1.0 || Part.scale[ 2 ] != 1.0 ) {
        entry += " scale " + text_number( Part.scale[ 0 ], 5 ) + " " + text_number( Part.scale[ 1 ], 5 ) + " " + text_number( Part.scale[ 2 ], 5 );
    }
    return entry + " endmodel";
}

// wkładki, złączki i uchwyty linek: modele w teksturze osprzętu przewodów wg stanu linek (przęsła, które je rysuje), nie wysięgnika
// (Jan 2026-12-04), widoczne z bliska
std::size_t
put_cord_fittings( cantilever_job const &Job, cantilever_drawing const &Drawing ) {
    auto &Suspension { Job.suspension };
    auto const &data { Suspension.data };
    std::size_t count { 0 };
    for( auto const &fitting : Drawing.cordfittings ) {
        auto const part { catenary::cantilever_to_scene( fitting, Job.heading ) };
        auto const entry {
            "node " + text_number( data.range_max < 0.0 ? 120.0 : std::min( data.range_max, 120.0 ), 1 ) + " " + text_number( data.range_min, 1 ) + " none model 0 0 0 0 "
            + Job.catalog.models() + fitting.part + ".t3d " + cord_fitting_skin( Drawing.cordstate ) + placement_tail( part ) };
        glm::dvec3 const position { Job.wire.x + part.offset[ 0 ], Job.wire.y + part.offset[ 1 ], Job.wire.z + part.offset[ 2 ] };
        if( auto *model { part_model( entry, position ) }; model != nullptr ) {
            catenary_part_detach( model );
            part_rail_near( model, Suspension.file, position );
            Suspension.parts.push_back( model );
            if( Suspension.turnable ) { Suspension.turn_parts.emplace_back( model, fitting ); }
            ++count;
        }
    }
    return count;
}

// tekstura: słup swoja, fundament stała z modelu, odgromnik i części na własnym atlasie (izolatory z tworzywa, "skin" części
// w katalogu) - nazwa z wpisu z dopiskiem zużycia wysięgnika, reszta - tekstura wysięgnika
std::string
part_skin( cantilever_job const &Job, cantilever_drawing const &Drawing, catenary::cantilever_placement const &Placement ) {
    auto const &data { Job.suspension.data };
    if( Placement.role == "pole" ) { return job_pole_skin( Job, Placement.part ); }
    if( Placement.role == "foundation" ) {
        // fundament wylewany z teksturą z danych słupa (Jan 2026-12-02, fundamenty_lane_N), w wykonaniu i z teksturą wybranymi
        // w podwieszeniu; inne - z modelu
        auto const *standing { Job.catalog.pole( data.pole_type ) };
        return ( standing != nullptr && false == standing->foundation_skin.empty() ? foundation_variant( standing->foundation_skin, data.foundation_skin, false ) : std::string( "none" ) );
    }
    if( Placement.role == "arrester" ) { return arrester_skin( Drawing.fittingskin, Drawing.arresterskin, Drawing.arresterskin_default ); }
    if( Placement.role == "sign" ) { return sign_skin( data.sign, data.sign_skin ); }
    if( Placement.role == "sign2" ) { return sign_skin( data.sign2, data.sign2_skin ); }
    if( auto const *own { Job.catalog.part( Placement.part ) }; own != nullptr && false == own->skin.empty() ) { return arrester_skin( Drawing.fittingskin, own->skin, own->skin_default ); }
    return Drawing.fittingskin;
}

// siodło liny nośnej: obejma liny kotwienia środkowego staje obok niego
void
keep_saddle( cantilever_job const &Job, catenary::cantilever_placement const &Placement ) {
    auto &Suspension { Job.suspension };
    if( Suspension.has_saddle || Placement.role != "messenger_clamp" ) { return; }
    Suspension.has_saddle = true;
    Suspension.saddle = Placement;
    Suspension.saddle_model = ( Placement.model.empty() ? Job.catalog.models() + Placement.part : Placement.model );
    Suspension.saddle_heading = Job.heading;
    Suspension.saddle_origin = Job.wire;
}

// każda część to zwykły egzemplarz modelu, taki sam jak z wpisu node model; nullptr - modelu nie ma
TAnimModel *
put_part( cantilever_job const &Job, cantilever_drawing const &Drawing, catenary::cantilever_placement const &Placement ) {
    auto const &data { Job.suspension.data };
    auto const part { catenary::cantilever_to_scene( Placement, Job.heading ) };
    auto const skin { part_skin( Job, Drawing, Placement ) };
    auto modelfile { Placement.model.empty() ? Job.catalog.models() + Placement.part : Placement.model };
    auto const castfoundation { Placement.role == "foundation" && skin != "none" };
    if( castfoundation ) { modelfile = foundation_variant( modelfile, data.foundation_variant, true ); }
    auto const entry {
        "node " + text_number( Placement.role == "pole" ? support_range( data.range_max, modelfile ) : data.range_max, 1 ) + " " + text_number( data.range_min, 1 ) + " none model 0 0 0 0 "
        + modelfile + ".t3d "
        + skin
        + placement_tail( part ) };
    // fundament wylewany wyżej / niżej niż słup (wpis "foundation_lift")
    glm::dvec3 const position { Job.wire.x + part.offset[ 0 ], Job.wire.y + part.offset[ 1 ] + ( castfoundation ? data.foundation_lift : 0.0 ), Job.wire.z + part.offset[ 2 ] };
    auto *model { part_model( entry, position ) };
    if( model == nullptr ) { return nullptr; }
    // części należą do pliku sieci, nie do pliku scenerii: zapis scenerii w edytorze ich nie przepisuje
    catenary_part_detach( model );
    // zwis bramki: punkt wpisu jest w spodzie dźwigara, nie na wysokości główki szyny
    auto const *pole { data.has_pole ? Job.catalog.pole( data.pole_type ) : nullptr };
    // pył: zero słupa (oś słupa na wysokości główki szyny); zwis bramki (punkt w spodzie dźwigara) i wpis bez słupa -
    // słup w pobliżu (noga bramki), o ile jest
    if( auto const hanging { pole != nullptr && false == pole->drop.empty() }; data.has_pole && false == hanging ) { catenary_part_rail( model, data.pole[ 1 ] ); }
    else { part_rail_near( model, Job.suspension.file, position ); }
    return model;
}

std::size_t
put_parts( cantilever_job const &Job, cantilever_drawing const &Drawing, cantilever_swing const &Swing ) {
    auto &Suspension { Job.suspension };
    auto const &parts { Job.result.parts };
    std::size_t count { 0 };
    for( std::size_t index = 0; index < parts.size(); ++index ) {
        auto const &placement { parts[ index ] };
        if( cord_part( Job, Drawing, placement ) != nullptr || placement.role == "sign_bar" ) { continue; }    // bryła, nie model
        keep_saddle( Job, placement );
        auto *model { put_part( Job, Drawing, placement ) };
        if( model == nullptr ) { continue; }
        Suspension.parts.push_back( model );
        // część luźnego wysięgnika: kołysze się razem z nim
        if( index < Swing.unswung.size() && false == swing_fixed( placement.role ) ) { Suspension.loose_parts.emplace_back( model, Swing.unswung[ index ] ); }
        if( Suspension.turnable && false == swing_fixed( placement.role ) ) { Suspension.turn_parts.emplace_back( model, placement ); }
        ++count;
    }
    return count;
}

// Probe: tylko złożenie bez wstawiania części, wynik solvera trafia tam (zwraca 1, gdy się złożył)
std::size_t
assemble( scene_suspension &Suspension, catenary::cantilever_catalog const &Catalog, glm::dvec3 const &Wire, glm::dvec3 const *Rope, glm::dvec3 const &Attach,
    catenary::cantilever_umbrella const *Umbrella = nullptr, catenary::cantilever_result *Probe = nullptr ) {

    auto const &data { Suspension.data };
    cantilever_job job { Suspension, Catalog, Wire, Rope, Attach, Umbrella, Probe };
    job.label = "Bad scenario: suspension \"" + ( data.name.empty() ? std::string( "none" ) : data.name ) + "\" ";
    if( false == job_plane( job ) ) { return 0; }
    job_mounts( job );
    job_insulator_set( job );
    job_overrides( job );
    if( false == job_pole( job ) ) { return 0; }
    job_fit( job );
    cantilever_swing swing;
    job_swing( job, swing );
    if( Probe != nullptr ) { *Probe = job.result; return ( job.solved ? 1 : 0 ); }
    if( job.solved ) { turn_rope_clamps( job ); }
    second_net_points( job, swing );
    report_remarks( job );
    if( false == job.solved ) { return 0; }

    // ramiona 6207/6208 trzymają przewody 0,10 m od siebie (rozstaw przechodzi w 8 cm do pierwszego wieszaka)
    auto const spreads = []( catenary::cantilever_placement const &Placement ) { return Placement.part.compare( 0, 5, "6207-" ) == 0 || Placement.part.compare( 0, 5, "6208-" ) == 0; };
    Suspension.contact_spread = std::ranges::any_of( job.result.parts, spreads ) ? 0.10 : 0.0;
    reset_solids( Suspension );
    cantilever_drawing drawing;
    // jedna tekstura na cały wysięgnik (żeby nie wymienić jednej rurki na nową); słup swoją, fundament - stałą z modelu
    drawing.fittingskin = fitting_skin( data.skin );
    Suspension.steel_look = rope_look( drawing.fittingskin );
    // linki z bryłą proceduralną (Cu 9811) rysuje przęsło łańcucha - tylko gdy podwieszenie jest w łańcuchu, inaczej model linki
    drawing.carrying = carrying_chain( Suspension );
    job_arrester( job, drawing );
    Suspension.guy_steel.from = Suspension.steel.size();
    Suspension.guy_lines.from = Suspension.cord_lines.size();
    job_guys( job, drawing.carrying != nullptr );
    if( drawing.carrying != nullptr ) { job_gantry_guys( Suspension ); }
    Suspension.guy_steel.to = Suspension.steel.size();
    Suspension.guy_lines.to = Suspension.cord_lines.size();
    if( drawing.carrying != nullptr ) {
        see_cord_ends( job, drawing );
        see_pulloff( job, drawing );
        draw_cords( job, drawing );
    }
    auto const fittings { put_cord_fittings( job, drawing ) };
    return fittings + put_parts( job, drawing, swing );
}


// tekstura części na własnym atlasie (wysięgnik 6130, odgromnik 7310): nazwa pliku tekstury osprzętu z "siec" na początku zamienionym
// na nazwę z wpisu, dopisek zużycia zostaje (siec_trakcyjna/siec_used -> siec_trakcyjna/uszynienia_used); przy samej "siec" - wariant
// domyślny; bez nazwy we wpisie - tekstura osprzętu
std::string
arrester_skin( std::string const &Fitting, std::string const &Skin, std::string const &Default ) {
    if( Skin.empty() ) { return Fitting; }
    auto const slash { Fitting.find_last_of( "/\\" ) };
    auto const folder { slash == std::string::npos ? std::string() : Fitting.substr( 0, slash + 1 ) };
    auto const file { slash == std::string::npos ? Fitting : Fitting.substr( slash + 1 ) };
    if( file == "siec" && false == Default.empty() ) { return folder + Default; }
    auto const suffix { file.compare( 0, 4, "siec" ) == 0 ? file.substr( 4 ) : std::string() };
    return folder + Skin + suffix;
}

std::vector<glm::dvec3>
stiff_cable( glm::dvec3 const &A, glm::dvec3 const &TowardA, glm::dvec3 const &B, glm::dvec3 const &IntoB ) {
    auto const span { glm::length( B - A ) };
    auto const direction = []( glm::dvec3 const &V, glm::dvec3 const &Fallback ) { return glm::length( V ) > 1e-6 ? glm::normalize( V ) : Fallback; };
    auto const chord { direction( B - A, glm::dvec3 { 0.0, -1.0, 0.0 } ) };
    // ramiona krzywej ok. 40% cięciwy: linka łagodnie odchodzi od kierunków na końcach
    auto const reach { 0.4 * span };
    std::array<glm::dvec3, 4> const control { A, A + direction( TowardA, chord ) * reach, B - direction( IntoB, chord ) * reach, B };
    auto const sag { std::min( 0.15, 0.04 * span ) };   // linka sztywna - zwis mały
    std::vector<glm::dvec3> points;
    for( int step = 0; step <= 20; ++step ) {
        auto const t { step / 20.0 };
        auto const u { 1.0 - t };
        points.push_back( control[ 0 ] * ( u * u * u ) + control[ 1 ] * ( 3.0 * u * u * t ) + control[ 2 ] * ( 3.0 * u * t * t ) + control[ 3 ] * ( t * t * t )
            - glm::dvec3 { 0.0, sag * 4.0 * t * u, 0.0 } );
    }
    return points;
}

// punkty wpisu z punktami podanymi wprost; Attach to oś słupa (wpis ze słupem) albo pion przez zaczepy
// wysięgniki jednego słupa (użytkownik 2026-11-18: parasol, rozstawione, zagnieżdżone itd. każde swoim tokiem, wspólne tylko słup /
// zwis, konsole): wpisy z punktami i słupem tego samego typu w tym samym miejscu (do 0,05 m), z tego samego pliku, rosnąco.
// Słup stawia pierwszy z nich
std::vector<std::size_t>
pole_group( std::size_t const Index ) {
    std::vector<std::size_t> list;
    if( Index >= Suspensions.size() || Suspensions[ Index ].removed ) { return list; }
    auto const &own { Suspensions[ Index ] };
    if( false == own.data.has_pole || false == own.data.has_at ) { list.push_back( Index ); return list; }
    auto const same_pole = [ &own ]( scene_suspension const &Other ) {
        if( Other.removed || Other.file != own.file || false == Other.data.has_pole || false == Other.data.has_at || Other.data.pole_type != own.data.pole_type ) { return false; }
        auto const dx { Other.data.pole[ 0 ] - own.data.pole[ 0 ] };
        auto const dz { Other.data.pole[ 2 ] - own.data.pole[ 2 ] };
        return dx * dx + dz * dz <= 0.05 * 0.05;
    };
    if( current_poles() != nullptr ) {
        for( auto const &entry : current_poles()->around( glm::dvec3 { own.data.pole[ 0 ], own.data.pole[ 1 ], own.data.pole[ 2 ] } ) ) {
            if( entry.kind == pole_grid::owner::suspension && same_pole( Suspensions[ entry.index ] ) ) { list.push_back( entry.index ); }
        }
        return list;
    }
    for( std::size_t index = 0; index < Suspensions.size(); ++index ) {
        if( same_pole( Suspensions[ index ] ) ) { list.push_back( index ); }
    }
    return list;
}

void rope_of( catenary::suspension const &Data, double *Rope );

void
entry_points( catenary::suspension const &Data, glm::dvec3 &Wire, glm::dvec3 &Rope, glm::dvec3 &Attach ) {
    Wire = { Data.at[ 0 ], Data.at[ 1 ], Data.at[ 2 ] };
    Rope = { Data.rope[ 0 ], Data.rope[ 1 ], Data.rope[ 2 ] };
    if( Data.rope_shift != 0.0 ) { std::array<double, 3> rope; rope_of( Data, rope.data() ); Rope = { rope[ 0 ], rope[ 1 ], rope[ 2 ] }; }
    Attach = ( Data.has_pole ? glm::dvec3 { Data.pole[ 0 ], Data.pole[ 1 ], Data.pole[ 2 ] } : glm::dvec3 { Data.attach[ 0 ], Data.attach[ 1 ], Data.attach[ 2 ] } );
}

bool held_rope_at( std::size_t Index, glm::dvec3 &Rope );
std::size_t suspension_named( std::string_view File, std::string_view Name );
void rope_of( catenary::suspension const &Data, double *Rope );

// odciąg wielotorowy: skąd idą liny odciągu z "pull_from" - z odciągu na sąsiednim torze. Pojedynczy: lina od jego liny nośnej
// (zacisk 5640); podwójny: dolna lina od jego uchwytu ramion 4270, górna od liny nośnej (Głowacki rys. 13.8). false, gdy tamtego
// odciągu nie ma
bool
pull_start( scene_suspension const &Suspension, glm::dvec3 &Lower, glm::dvec3 &Upper, bool &HasUpper ) {
    HasUpper = false;
    auto const index { suspension_named( Suspension.file, Suspension.data.pull_from ) };
    if( index >= Suspensions.size() || false == Suspensions[ index ].data.has_at ) { return false; }
    auto const &previous { Suspensions[ index ].data };
    std::array<double, 3> rope;
    rope_of( previous, rope.data() );
    // lina wychodzi z otworu zacisku 5640 nad liną nośną tamtego odciągu
    glm::dvec3 const messenger { rope[ 0 ], rope[ 1 ] + pass_clamp_lift(), rope[ 2 ] };
    Lower = messenger;
    auto const *catalog { cantilevers() };
    if( auto const *scheme { catalog != nullptr ? catalog->scheme( Suspension.data.card, Suspension.data.execution ) : nullptr }; scheme == nullptr || false == scheme->upper_mounted ) { return true; }
    // uchwyt ramion tamtego odciągu: punkt "holder" jego ramion, w płaszczyźnie od przewodu do jego słupa (albo początku liny)
    auto const *own { catalog->scheme( previous.card, previous.execution ) };
    auto const arms { own != nullptr ? own->roles.find( "arms" ) : decltype( own->roles.end() )() };
    auto const *set { own != nullptr && arms != own->roles.end() ? catalog->part( arms->second ) : nullptr };
    auto const holder { set != nullptr ? set->points.find( "holder" ) : decltype( set->points.end() )() };
    glm::dvec3 const wire { previous.at[ 0 ], previous.at[ 1 ], previous.at[ 2 ] };
    glm::dvec3 const start { previous.has_pole ? glm::dvec3 { previous.pole[ 0 ], previous.pole[ 1 ], previous.pole[ 2 ] } : glm::dvec3 { previous.attach[ 0 ], previous.attach[ 1 ], previous.attach[ 2 ] } };
    glm::dvec2 toward { start.x - wire.x, start.z - wire.z };
    if( set == nullptr || holder == set->points.end() || glm::length( toward ) < 0.1 ) { return true; }
    toward = glm::normalize( toward );
    Lower = wire + glm::dvec3 { toward.x * holder->second.first, holder->second.second, toward.y * holder->second.first };
    Upper = messenger;
    HasUpper = true;
    return true;
}

// składa wysięgnik wpisu z punktami, bez parasola; zwraca liczbę wstawionych części
std::size_t
assemble_alone( std::size_t const Index, catenary::cantilever_catalog const &Catalog ) {
    auto &suspension { Suspensions[ Index ] };
    // the wires are held by something else than a cantilever of the catalogue
    if( suspension.data.clamp_only ) { return 0; }
    // odciąg wielotorowy: początek liny z odciągu na sąsiednim torze (bez słupa)
    if( false == suspension.data.pull_from.empty() && false == suspension.data.has_pole ) {
        glm::dvec3 lower;
        glm::dvec3 upper;
        bool hasupper;
        if( pull_start( suspension, lower, upper, hasupper ) ) {
            suspension.data.has_attach = true;
            suspension.data.attach[ 0 ] = lower.x; suspension.data.attach[ 1 ] = lower.y; suspension.data.attach[ 2 ] = lower.z;
            suspension.has_pull_upper = hasupper;
            suspension.pull_upper = upper;
        }
        else { ErrorLog( "Bad scenario: pull-off \"" + suspension.data.name + "\" goes on from \"" + suspension.data.pull_from + "\", which isn't in the file" ); }
    }
    glm::dvec3 wire;
    glm::dvec3 rope;
    glm::dvec3 attach;
    entry_points( suspension.data, wire, rope, attach );
    // linę nośną łańcucha w tym miejscu trzyma inny wysięgnik: linki i zaczepy celują w nią
    auto const held { held_rope_at( Index, rope ) };
    auto const *ropepoint { held || suspension.data.has_rope || suspension.data.rope_shift != 0.0 ? &rope : nullptr };
    // słup stawia inny wpis (trzeci wysięgnik przy rozstawionych)
    catenary::cantilever_umbrella own;
    own.pole = pole_group( Index ).front() == Index;
    if( suspension.data.has_spread ) {
        // sam jeden na konsoli: płaszczyzna wysięgnika przez punkt mocowania na konsoli, konsole stawia on
        auto const &point { suspension.data.spread };
        glm::dvec3 const plane { point[ 0 ], attach.y, point[ 2 ] };
        auto const heading { std::atan2( plane.x - wire.x, plane.z - wire.z ) };
        own.spread = true;
        own.console_x = glm::dot( attach - plane, glm::dvec3 { -std::cos( heading ), 0.0, std::sin( heading ) } );
        return assemble( suspension, Catalog, wire, ropepoint, plane, &own );
    }
    return assemble( suspension, Catalog, wire, ropepoint, attach, ( own.pole ? nullptr : &own ) );
}

// wysięgniki jednego słupa składane razem (assemble_group): punkty i to, co który niesie
struct group_members {
    explicit group_members( std::vector<std::size_t> const &List ) :
        list( List ), wires( List.size() ), ropes( List.size() ), attach( List.size() ), held( List.size(), false ), sides( List.size(), 0 ), probes( List.size() ), own( List.size() ) {}
    std::vector<std::size_t> const &list;                   // numery podwieszeń
    std::vector<glm::dvec3> wires;
    std::vector<glm::dvec3> ropes;
    std::vector<glm::dvec3> attach;
    std::vector<bool> held;                                 // lina w swoim miejscu
    std::vector<int> sides;                                 // strona słupa względem pierwszego wpisu
    std::vector<catenary::cantilever_result> probes;        // każdy złożony osobno
    std::vector<catenary::cantilever_umbrella> own;
    glm::dvec3 axis {};                                     // oś słupa
    glm::dvec2 reference { 0.0 };                           // od niej do przewodu pierwszego wpisu
};

// odległość przewodu od osi słupa w planie
double
group_reach( group_members const &Group, std::size_t const K ) {
    return glm::length( glm::dvec2 { Group.wires[ K ].x - Group.axis.x, Group.wires[ K ].z - Group.axis.z } );
}

std::size_t
assemble_member( group_members const &Group, catenary::cantilever_catalog const &Catalog, std::size_t const K, catenary::cantilever_result *Probe ) {
    return assemble( Suspensions[ Group.list[ K ] ], Catalog, Group.wires[ K ], ( Group.held[ K ] ? &Group.ropes[ K ] : nullptr ), Group.attach[ K ], &Group.own[ K ], Probe );
}

// punkty wysięgnika K i złożenie go osobno, żeby poznać wysokości mocowań
void
probe_member( group_members &Group, catenary::cantilever_catalog const &Catalog, std::size_t const K ) {
    auto const &data { Suspensions[ Group.list[ K ] ].data };
    auto const &wire { Group.wires[ K ] };
    auto &axis { Group.axis };
    auto &own { Group.own[ K ] };
    glm::dvec3 polepoint;
    entry_points( data, Group.wires[ K ], Group.ropes[ K ], polepoint );
    if( K == 0 ) { axis = polepoint; }
    Group.held[ K ] = held_rope_at( Group.list[ K ], Group.ropes[ K ] ) || data.has_rope || data.rope_shift != 0.0;
    glm::dvec2 const out { wire.x - axis.x, wire.z - axis.z };
    if( K == 0 ) { Group.reference = out; }
    Group.sides[ K ] = ( out.x * Group.reference.x + out.y * Group.reference.y >= 0.0 ? 0 : 1 );
    Group.attach[ K ] = axis;
    own.pole = false;
    own.console_parts = false;
    if( data.has_spread ) {
        // płaszczyzna wysięgnika przez punkt mocowania na konsoli; oś słupa przesunięta od niej wzdłuż osi X wysięgnika
        auto const &point { data.spread };
        glm::dvec3 const plane { point[ 0 ], axis.y, point[ 2 ] };
        Group.attach[ K ] = plane;
        auto const heading { std::atan2( plane.x - wire.x, plane.z - wire.z ) };
        glm::dvec3 const xaxis { -std::cos( heading ), 0.0, std::sin( heading ) };
        own.spread = true;
        own.console_x = glm::dot( axis - plane, xaxis );
    }
    if( assemble_member( Group, Catalog, K, &Group.probes[ K ] ) == 0 ) {
        Group.probes[ K ].values.clear();     // nie złożył się: niczego nie dzieli
    }
}

// rozstawieni po jednej stronie: po dwóch na konsoli, kolejno
void
share_consoles( group_members &Group, catenary::cantilever_pole const &Pole ) {
    auto &own { Group.own };
    for( int side = 0; side < 2; ++side ) {
        std::vector<std::size_t> spread;
        for( std::size_t k = 0; k < own.size(); ++k ) { if( Group.sides[ k ] == side && own[ k ].spread ) { spread.push_back( k ); } }
        for( std::size_t n = 0; n + 1 < spread.size(); n += 2 ) {
            catenary::spread_mounts( Pole, Group.probes[ spread[ n ] ], Group.probes[ spread[ n + 1 ] ], own[ spread[ n ] ], own[ spread[ n + 1 ] ] );
        }
        if( false == spread.empty() ) { own[ spread.front() ].console_parts = true; }
    }
}

// w osi słupa po obu stronach: pary od najdłuższego wysięgu z każdej strony
void
share_umbrellas( group_members &Group, catenary::cantilever_catalog const &Catalog, catenary::cantilever_pole const &Pole ) {
    auto &own { Group.own };
    std::array<std::vector<std::size_t>, 2> axial;
    for( std::size_t k = 0; k < own.size(); ++k ) { if( false == own[ k ].spread ) { axial[ Group.sides[ k ] ].push_back( k ); } }
    for( auto &list : axial ) {
        std::ranges::stable_sort( list, [ &Group ]( std::size_t const L, std::size_t const R ) { return group_reach( Group, L ) > group_reach( Group, R ); } );
    }
    for( std::size_t n = 0; n < std::min( axial[ 0 ].size(), axial[ 1 ].size() ); ++n ) {
        auto const a { axial[ 0 ][ n ] };
        auto const b { axial[ 1 ][ n ] };
        if( Group.probes[ a ].values.empty() || Group.probes[ b ].values.empty() ) { continue; }
        catenary::umbrella_mounts( Catalog, Pole, Group.probes[ a ], Group.probes[ b ], own[ a ], own[ b ] );
    }
}

// Count - złożone wysięgniki i ich części
void
count_assembled( std::size_t const Count, std::size_t &Assembled, std::size_t &Parts ) {
    if( Count > 0 ) { ++Assembled; Parts += Count; }
}

// wszystkie wysięgniki jednego słupa (pole_group) razem (użytkownik 2026-11-18): każdy liczony najpierw osobno, żeby poznać
// wysokości mocowań, potem razem. Wspólne są tylko słup / zwis (stawia go pierwszy wpis) i konsola rozstawionych na każdej
// stronie (stawia ją pierwszy rozstawiony z tej strony). Strona - od słupa do przewodów, względem pierwszego wpisu. Mocowania
// wspólne: rozstawieni po jednej stronie (konsola) - po dwóch, kolejno; wysięgniki w osi słupa po obu stronach (parasol) -
// kolejno od najdłuższego, każdy z każdej strony najwyżej raz (mocowania dwustronne 4640-4670). Zagnieżdżone (dwa w osi po
// jednej stronie) niczego nie dzielą - ich mocowania wpasowuje edytor
void
assemble_group( std::vector<std::size_t> const &List, catenary::cantilever_catalog const &Catalog, std::size_t &Assembled, std::size_t &Parts ) {
    auto const *pole { List.size() < 2 ? nullptr : Catalog.pole( Suspensions[ List.front() ].data.pole_type ) };
    if( pole == nullptr ) {
        for( auto const index : List ) { count_assembled( assemble_alone( index, Catalog ), Assembled, Parts ); }
        return;
    }
    group_members group { List };
    for( std::size_t k = 0; k < List.size(); ++k ) { probe_member( group, Catalog, k ); }
    share_consoles( group, *pole );
    share_umbrellas( group, Catalog, *pole );
    group.own[ 0 ].pole = true;
    for( std::size_t k = 0; k < List.size(); ++k ) { count_assembled( assemble_member( group, Catalog, k, nullptr ), Assembled, Parts ); }
}

// usuwa ze scenerii części wysięgnika podwieszenia
void
drop_parts( scene_suspension &Suspension ) {
    for( auto *part : Suspension.parts ) { catenary_part_delete( part ); }
    Suspension.parts.clear();
    Suspension.turn_parts.clear();
    Suspension.turnable = false;
    Suspension.copper.clear();
    Suspension.steel.clear();
    Suspension.guy_ends.clear();
    Suspension.cord_lines.clear();
}

// obrót wysięgnika o Angle [rad] wokół pionowej osi zawiasu: w układzie wysięgnika (położenie i obrót części) i w scenerii (punkty,
// wektory - bryły linek, przyłącza)
struct turn_frame {
    double c { 1.0 };
    double s { 0.0 };
    std::array<double, 2> hinge { 0.0, 0.0 };
    glm::dvec3 origin { 0.0 };     // zawias w scenerii
    std::array<glm::dvec3, 3> axes;          // osie układu wysięgnika w scenerii

    turn_frame( scene_suspension const &Suspension, double const Angle ) : c { std::cos( Angle ) }, s { std::sin( Angle ) } {
        hinge[ 0 ] = Suspension.turn_hinge[ 0 ];
        hinge[ 1 ] = Suspension.turn_hinge[ 1 ];
        for( int k = 0; k < 3; ++k ) {
            catenary::cantilever_placement unit;
            unit.position[ k ] = 1.0;
            auto const scene { catenary::cantilever_to_scene( unit, Suspension.turn_heading ) };
            axes[ k ] = glm::dvec3 { scene.offset[ 0 ], scene.offset[ 1 ], scene.offset[ 2 ] };
        }
        origin = Suspension.turn_wire + axes[ 0 ] * hinge[ 0 ] + axes[ 1 ] * hinge[ 1 ];
    }
    void placement( catenary::cantilever_placement &Placement ) const {
        auto const dx { Placement.position[ 0 ] - hinge[ 0 ] };
        auto const dy { Placement.position[ 1 ] - hinge[ 1 ] };
        Placement.position[ 0 ] = hinge[ 0 ] + c * dx - s * dy;
        Placement.position[ 1 ] = hinge[ 1 ] + s * dx + c * dy;
        auto &r { Placement.rotation };
        for( int column = 0; column < 3; ++column ) {
            auto const x { r[ 0 + column ] };
            auto const y { r[ 3 + column ] };
            r[ 0 + column ] = c * x - s * y;
            r[ 3 + column ] = s * x + c * y;
        }
    }
    glm::dvec3 vector( glm::dvec3 const &V ) const {
        auto const u { glm::dot( V, axes[ 0 ] ) };
        auto const v { glm::dot( V, axes[ 1 ] ) };
        auto const w { glm::dot( V, axes[ 2 ] ) };
        return axes[ 0 ] * ( c * u - s * v ) + axes[ 1 ] * ( s * u + c * v ) + axes[ 2 ] * w;
    }
    glm::dvec3 point( glm::dvec3 const &P ) const { return origin + vector( P - origin ); }
    void point( double *P ) const {
        auto const turned { point( glm::dvec3 { P[ 0 ], P[ 1 ], P[ 2 ] } ) };
        P[ 0 ] = turned.x; P[ 1 ] = turned.y; P[ 2 ] = turned.z;
    }
    void solid( std::span<catenary::solid_vertex> const Vertices ) const {
        for( auto &vertex : Vertices ) {
            auto const p { point( glm::dvec3 { vertex.position.x, vertex.position.y, vertex.position.z } ) };
            auto const n { vector( glm::dvec3 { vertex.normal.x, vertex.normal.y, vertex.normal.z } ) };
            vertex.position = catenary::vec3 { p.x, p.y, p.z };
            vertex.normal = catenary::vec3 { n.x, n.y, n.z };
        }
    }
    void lines( std::span<catenary::vec3> const Points ) const {
        for( auto &line : Points ) {
            auto const p { point( glm::dvec3 { line.x, line.y, line.z } ) };
            line = catenary::vec3 { p.x, p.y, p.z };
        }
    }
};

// wysięgnik łańcucha z kotwieniem środkowym obrócony od temperatury bez składania od nowa (Jan 2026-12-05: składanie każdego od nowa
// zamrażało grę na 2-3 s na jednej stacji): kąt jak w assemble, części obrócone na miejscu, linki, przyłącza i siodło za nimi,
// przesunięcie końców przęseł od nowa. false - trzeba złożyć od nowa (reassemble)
bool
turn_suspension( scene_suspension &Suspension ) {
    if( false == Suspension.turnable || Suspension.removed ) { return false; }
    glm::dvec3 shift;
    if( false == swing_shift( Suspension, shift ) ) { return false; }
    auto const along { shift.x * Suspension.turn_axis[ 0 ] + shift.z * Suspension.turn_axis[ 1 ] };
    auto const angle { glm::length( shift ) > 1e-4 ? std::asin( std::clamp( along / Suspension.turn_radius, -0.5, 0.5 ) ) : 0.0 };
    turn_frame const turn { Suspension, angle - Suspension.turn_by_temperature };
    Suspension.turn_by_temperature = angle;
    for( auto &part : Suspension.turn_parts ) {
        turn.placement( part.placement );
        auto const scene { catenary::cantilever_to_scene( part.placement, Suspension.turn_heading ) };
        catenary_part_place( part.model, Suspension.turn_wire + glm::dvec3 { scene.offset[ 0 ], scene.offset[ 1 ], scene.offset[ 2 ] },
                             glm::dvec3 { scene.angles[ 0 ], scene.angles[ 1 ], scene.angles[ 2 ] } );
    }
    // the cords go with the cantilever, the guys between them stay in the ground
    std::span const steel { Suspension.steel };
    turn.solid( steel.first( Suspension.guy_steel.from ) );
    turn.solid( steel.subspan( Suspension.guy_steel.to ) );
    turn.solid( Suspension.copper );
    std::span const cordlines { Suspension.cord_lines };
    turn.lines( cordlines.first( Suspension.guy_lines.from ) );
    turn.lines( cordlines.subspan( Suspension.guy_lines.to ) );
    if( Suspension.has_wire_pair ) {
        turn.point( Suspension.wire_pair[ 0 ].data() );
        turn.point( Suspension.wire_pair[ 1 ].data() );
    }
    if( Suspension.has_net_b_wire ) { turn.point( Suspension.net_b_wire.data() ); }
    if( Suspension.has_net_b_rope ) { turn.point( Suspension.net_b_rope.data() ); }
    if( Suspension.has_low_rope ) { turn.point( Suspension.low_rope.data() ); }
    if( Suspension.has_saddle && false == swing_fixed( Suspension.saddle.role ) ) { turn.placement( Suspension.saddle ); }
    // kąt całkowity (z ręcznym obrotem) - przesunięcie przewodu i liny nośnej do końców przęseł, jak w assemble
    auto const total { angle + Suspension.turn_extra };
    Suspension.swing = std::asin( std::sin( total ) ) * 180.0 / std::numbers::pi;
    turn_frame const whole { Suspension, total };
    auto const moved = [ &whole, &Suspension ]( double const Y, double *Target ) {
        catenary::cantilever_placement at;
        at.position[ 1 ] = Y;
        whole.placement( at );
        at.position[ 1 ] -= Y;
        auto const part { catenary::cantilever_to_scene( at, Suspension.turn_heading ) };
        std::ranges::copy( part.offset, Target );
    };
    if( total == 0.0 ) {
        std::ranges::fill( Suspension.swing_wire, 0.0 );
        std::ranges::fill( Suspension.swing_rope, 0.0 );
    }
    else {
        moved( 0.0, Suspension.swing_wire.data() );
        moved( Suspension.turn_messenger, Suspension.swing_rope.data() );
    }
    return true;
}

} // namespace

// końce spodu dźwigara bramki: każdy przy ścianie swojego słupa (oś słupa przesunięta o jego offset w stronę drugiego słupa),
// na prześwicie tego słupa (dolne albo górne mocowanie)
void
gantry_beam_ends( catenary::gantry const &Data, catenary::gantry_mast const &First, catenary::gantry_mast const *Second, double const Span, double *From, double *To ) {
    glm::dvec3 const a { Data.points[ 0 ][ 0 ], Data.points[ 0 ][ 1 ], Data.points[ 0 ][ 2 ] };
    glm::dvec3 const b { Data.points[ 1 ][ 0 ], Data.points[ 1 ][ 1 ], Data.points[ 1 ][ 2 ] };
    auto const plan { glm::dvec3 { b.x - a.x, 0.0, b.z - a.z } };
    auto const length { std::max( glm::length( plan ), 1e-6 ) };
    auto const inward { plan * ( 1.0 / length ) };
    if( First.semi > 0.0 ) {
        // półbramka: dźwigar od ściany słupa (offset od osi) na swoją długość Beam_out (Jan 2026-10-30), bramka T na obie strony; zwisy na Hk
        auto const hk { glm::dvec3 { 0.0, First.mount_low, 0.0 } };
        auto const from { a + hk - ( First.sides > 1 ? inward * ( First.offset + First.semi ) : inward * First.offset ) };
        auto const to { a + hk + inward * ( First.offset + First.semi ) };
        From[ 0 ] = from.x; From[ 1 ] = from.y; From[ 2 ] = from.z;
        To[ 0 ] = to.x; To[ 1 ] = to.y; To[ 2 ] = to.z;
        return;
    }
    auto const from { a + inward * First.offset + glm::dvec3 { 0.0, Data.high ? First.mount_high : First.mount_low, 0.0 } };
    // pojedynczy element (bez drugiego słupa): poziomo od ściany słupa na swoją długość
    glm::dvec3 to;
    if( Second != nullptr ) { to = b - inward * Second->offset + glm::dvec3 { 0.0, Data.high ? Second->mount_high : Second->mount_low, 0.0 }; }
    else { to = from + inward * Span; }
    From[ 0 ] = from.x; From[ 1 ] = from.y; From[ 2 ] = from.z;
    To[ 0 ] = to.x; To[ 1 ] = to.y; To[ 2 ] = to.z;
}

namespace {
// Jan 2026-10-26: przy skosie bramki do toru do ok. 2° zwis wisi skośnie względem dźwigara (w płaszczyźnie wysięgnika), powyżej
// stoi równo z dźwigarem, a wysięgnik obraca się na zawiasach (tak jak wysięgniki obrotowe)
double constexpr kDropSkewLimit { 2.0 };

pole_grid::beam_line
gantry_beam_line( catenary::gantry const &Data, catenary::cantilever_catalog const &Catalog ) {
    pole_grid::beam_line line;
    auto const *first { Catalog.mast( Data.masts[ 0 ] ) };
    auto const single { Data.masts[ 1 ].empty() };
    auto const *second { single ? nullptr : Catalog.mast( Data.masts[ 1 ] ) };
    auto const *beam { Catalog.beam( Data.beam ) };
    if( first == nullptr || ( second == nullptr && false == single ) || beam == nullptr ) { return line; }
    line.beam = beam;
    gantry_beam_ends( Data, *first, second, beam->span, line.from.data(), line.to.data() );
    return line;
}

// the same, kept in the grid of the poles while there is one (the gantries don't change meanwhile)
pole_grid::beam_line
gantry_beam_line( std::size_t const Index, catenary::cantilever_catalog const &Catalog ) {
    if( current_poles() == nullptr ) { return gantry_beam_line( Gantries[ Index ].data, Catalog ); }
    auto &line { current_poles()->beam( Index ) };
    if( false == line.has_value() ) { line = gantry_beam_line( Gantries[ Index ].data, Catalog ); }
    return *line;
}

// whether the top of a drop is on the beam: 0.30 m in plan, 1.0 m in height
bool
drop_on_beam( catenary::suspension const &Data, pole_grid::beam_line const &Line ) {
    auto const &from { Line.from };
    auto const &to { Line.to };
    auto const ux { to[ 0 ] - from[ 0 ] };
    auto const uz { to[ 2 ] - from[ 2 ] };
    auto const length2 { ux * ux + uz * uz };
    if( length2 < 1e-6 ) { return false; }
    auto const along { std::clamp( ( ( Data.pole[ 0 ] - from[ 0 ] ) * ux + ( Data.pole[ 2 ] - from[ 2 ] ) * uz ) / length2, 0.0, 1.0 ) };
    auto const dx { from[ 0 ] + ux * along - Data.pole[ 0 ] };
    auto const dz { from[ 2 ] + uz * along - Data.pole[ 2 ] };
    auto const bottom { from[ 1 ] + ( to[ 1 ] - from[ 1 ] ) * along };
    return dx * dx + dz * dz <= 0.09 && std::abs( bottom - Data.pole[ 1 ] ) <= 1.0;
}

scene_gantry const *
drop_gantry( catenary::suspension const &Data, catenary::cantilever_pole const &Pole ) {
    if( Pole.drop.empty() || false == Data.has_pole ) { return nullptr; }
    auto const *catalog { cantilevers() };
    if( catalog == nullptr ) { return nullptr; }
    for( std::size_t index = 0; index < Gantries.size(); ++index ) {
        auto const &gantry { Gantries[ index ] };
        if( gantry.removed ) { continue; }
        if( auto const line { gantry_beam_line( index, *catalog ) }; line.beam != nullptr && catenary::cantilever_catalog::drop_fits( *line.beam, Pole.drop ) && drop_on_beam( Data, line ) ) { return &gantry; }
    }
    return nullptr;
}

// główka szyny pod zwisem bramki: średnia nóg bramki, na której wisi (punkty nóg są na główce szyny); pojedynczy wspornik - jego słup
bool
drop_rail( catenary::suspension const &Data, catenary::cantilever_pole const &Pole, double &Rail ) {
    auto const *gantry { drop_gantry( Data, Pole ) };
    if( gantry == nullptr || gantry->data.masts[ 0 ].empty() ) { return false; }
    Rail = gantry->data.masts[ 1 ].empty() ? gantry->data.points[ 0 ][ 1 ] : 0.5 * ( gantry->data.points[ 0 ][ 1 ] + gantry->data.points[ 1 ][ 1 ] );
    return true;
}

double
drop_turn( catenary::suspension const &Data, catenary::cantilever_pole const &Pole, double const Heading ) {
    auto const turn { drop_beam_turn( Data, Pole, Heading ) };
    return ( std::abs( turn ) > kDropSkewLimit ? turn : 0.0 );
}

double
drop_beam_turn( catenary::suspension const &Data, catenary::cantilever_pole const &Pole, double const Heading ) {
    auto const *gantry { drop_gantry( Data, Pole ) };
    if( gantry == nullptr ) { return 0.0; }
    auto const *catalog { cantilevers() };
    auto const *first { catalog->mast( gantry->data.masts[ 0 ] ) };
    auto const *second { gantry->data.masts[ 1 ].empty() ? nullptr : catalog->mast( gantry->data.masts[ 1 ] ) };
    auto const *beam { catalog->beam( gantry->data.beam ) };
    std::array<double, 3> from;
    std::array<double, 3> to;
    gantry_beam_ends( gantry->data, *first, second, beam->span, from.data(), to.data() );
    auto const ux { to[ 0 ] - from[ 0 ] };
    auto const uz { to[ 2 ] - from[ 2 ] };
    // kierunek dźwigara w układzie wysięgnika: Y (do konstrukcji) = (sin h, cos h), X (wzdłuż toru) = (-cos h, sin h)
    auto const length { std::sqrt( ux * ux + uz * uz ) };
    auto const bx { ux / length };
    auto const bz { uz / length };
    auto alongx { -bx * std::cos( Heading ) + bz * std::sin( Heading ) };
    auto alongy { bx * std::sin( Heading ) + bz * std::cos( Heading ) };
    if( alongy < 0.0 ) { alongx = -alongx; alongy = -alongy; }
    return std::atan2( -alongx, alongy ) * 180.0 / std::numbers::pi;
}

// bramka, na której stoi wysięgnik wpisu: zwis na jej dźwigarze albo wprost jej słup; nullptr - żadna
scene_gantry const *
suspension_gantry( catenary::suspension const &Data ) {
    auto const *catalog { cantilevers() };
    auto const *pole { ( catalog != nullptr && Data.has_pole ) ? catalog->pole( Data.pole_type ) : nullptr };
    if( pole == nullptr ) { return nullptr; }
    if( false == pole->drop.empty() ) { return drop_gantry( Data, *pole ); }
    if( false == pole->gantry ) { return nullptr; }
    auto const *data { gantry_at_mast( Data.pole_type, Data.pole.data() ) };
    auto const found { std::ranges::find_if( Gantries, [ data ]( scene_gantry const &Gantry ) { return &Gantry.data == data; } ) };
    return found != Gantries.end() ? std::to_address( found ) : nullptr;
}

bool
suspension_in_chain( scene_suspension const &Suspension ) {
    auto const &name { Suspension.data.name };
    return false == name.empty() && std::ranges::any_of( Chains, [ &Suspension, &name ]( scene_chain const &Chain ) {
        return false == Chain.removed && Chain.file == Suspension.file && std::ranges::find( Chain.data.suspensions, name ) != Chain.data.suspensions.end(); } );
}

bool
gantry_has_guys( scene_gantry const &Gantry ) {
    return std::ranges::any_of( Gantry.data.guys, []( std::vector<catenary::pole_guy> const &Guys ) { return false == Guys.empty(); } );
}

// podwieszenie, które niesie odciągi bramki (pierwsze w łańcuchu, które na niej stoi); rozmiar Suspensions - żadne
std::size_t
gantry_guy_carrier( scene_gantry const &Gantry ) {
    for( std::size_t index = 0; index < Suspensions.size(); ++index ) {
        auto const &suspension { Suspensions[ index ] };
        if( suspension.removed || suspension.file != Gantry.file ) { continue; }
        if( suspension_gantry( suspension.data ) == &Gantry && suspension_in_chain( suspension ) ) { return index; }
    }
    return Suspensions.size();
}

std::vector<std::size_t>
gantries_carried( std::size_t const Index ) {
    std::vector<std::size_t> result;
    for( std::size_t g = 0; g < Gantries.size(); ++g ) {
        if( Gantries[ g ].removed || false == gantry_has_guys( Gantries[ g ] ) ) { continue; }
        if( gantry_guy_carrier( Gantries[ g ] ) == Index ) { result.push_back( g ); }
    }
    return result;
}

// słup bramki jako słup dla odciągów: oś na wysokości główki szyny, X modelu wzdłuż toru (szerokość), Y wzdłuż dźwigara (długość);
// bez otworów w danych - obejma 1550 na licu
void
gantry_guys( scene_gantry const &Gantry, std::set<std::string, std::less<>> &Remarks, std::vector<catenary::solid_vertex> &Steel, std::vector<catenary::vec3> &Lines, std::vector<glm::dvec3> &Ends ) {
    auto const *catalog { cantilevers() };
    if( catalog == nullptr ) { return; }
    auto const &data { Gantry.data };
    glm::dvec3 const a { data.points[ 0 ][ 0 ], data.points[ 0 ][ 1 ], data.points[ 0 ][ 2 ] };
    glm::dvec3 const b { data.points[ 1 ][ 0 ], data.points[ 1 ][ 1 ], data.points[ 1 ][ 2 ] };
    auto plan { glm::dvec3 { b.x - a.x, 0.0, b.z - a.z } };
    if( glm::length( plan ) < 1e-6 ) { return; }
    plan = glm::normalize( plan );
    for( std::size_t k = 0; k < 2; ++k ) {
        auto const &guys { data.guys[ k ] };
        auto const *mast { data.masts[ k ].empty() ? nullptr : catalog->mast( data.masts[ k ] ) };
        if( guys.empty() || mast == nullptr ) { continue; }
        catenary::cantilever_pole stand;
        stand.name = mast->name;
        stand.top = mast->height;
        stand.length = 1.0;
        stand.width = mast->width;
        stand.depth_top = mast->length;
        stand.depth_base = mast->length;
        guy_pole frame;
        frame.pole = &stand;
        frame.base = k == 0 ? a : b;
        auto const inward { k == 0 ? plan : -plan };
        frame.axes[ 0 ] = glm::dvec3 { -inward.z, 0.0, inward.x };
        frame.axes[ 1 ] = inward;
        frame.axes[ 2 ] = glm::dvec3 { 0.0, 1.0, 0.0 };
        pole_guys( frame, guys, std::format( "gantry \"{}\" mast {}: ", data.name, k + 1 ), Remarks, Steel, Lines, Ends );
    }
}
} // namespace

namespace {

// what a gantry is made of, from the catalogue (assemble_gantry)
struct gantry_design {
    catenary::gantry_mast const *first { nullptr };
    catenary::gantry_mast const *second { nullptr };        // brak - półbramka
    catenary::gantry_beam const *beam { nullptr };
    std::string label;                                      // początek komunikatów
    bool single { false };
    double heading { 0.0 };                                 // od pierwszego słupa do drugiego
    double distance { 0.0 };                                // osie słupów w planie
};

// słupy i dźwigar z katalogu; false - nie ma ich albo nie pasują do siebie (zgłoszone)
bool
find_gantry_design( catenary::gantry const &Data, catenary::cantilever_catalog const &Catalog, gantry_design &Design ) {
    Design.label = "Bad scenario: gantry \"" + ( Data.name.empty() ? std::string( "none" ) : Data.name ) + "\" ";
    Design.single = Data.masts[ 1 ].empty();
    Design.first = Catalog.mast( Data.masts[ 0 ] );
    Design.second = Design.single ? nullptr : Catalog.mast( Data.masts[ 1 ] );
    Design.beam = Catalog.beam( Data.beam );
    auto const single { Design.single };
    auto const *first { Design.first };
    auto const *beam { Design.beam };
    if( first == nullptr || ( Design.second == nullptr && false == single ) || beam == nullptr ) {
        ErrorLog( Design.label + "uses a mast or a beam which isn't in the supports catalogue (traction_supports.txt)" );
        return false;
    }
    if( single != beam->single ) {
        ErrorLog( Design.label + ( single ? "has one mast, but beam \"" + beam->name + "\" isn't a single element" : "has two masts, but beam \"" + beam->name + "\" is a single element" ) );
        return false;
    }
    if( single && false == first->through && first->semi <= 0.0 ) {
        ErrorLog( Design.label + "has a single beam element on mast \"" + first->name + "\", which is an end mast; it goes on a through mast" );
    }
    return true;
}

// układ jak wysięgnika: Y wzdłuż dźwigara (od pierwszego słupa do drugiego), X wzdłuż toru, Z w górę; false - słupy w jednym
// miejscu (zgłoszone)
bool
measure_gantry( catenary::gantry const &Data, gantry_design &Design ) {
    auto const single { Design.single };
    auto const dx { Data.points[ 1 ][ 0 ] - Data.points[ 0 ][ 0 ] };
    auto const dz { Data.points[ 1 ][ 2 ] - Data.points[ 0 ][ 2 ] };
    auto const distance { std::sqrt( dx * dx + dz * dz ) };
    if( distance < ( single ? 0.1 : 1.0 ) ) { ErrorLog( Design.label + ( single ? "has no direction of its single beam element" : "has its masts less than 1 m apart" ) ); return false; }
    // między ścianami słupów jest o 0,20 m mniej niż numer dźwigara (E101: 9,9 m - użytkownik), osie słupów o offset każdego dalej
    if( false == single && std::abs( distance - catenary::gantry_spacing( *Design.beam, *Design.first, *Design.second ) ) > 0.05 ) {
        WriteLog( ( "Catenary: gantry \"" + Data.name + "\" has its masts " + text_number( distance, 3 ) + " m apart, beam \"" + Design.beam->name + "\" with these masts needs "
            + text_number( catenary::gantry_spacing( *Design.beam, *Design.first, *Design.second ), 3 ) + " m" ).c_str() );
    }
    Design.distance = distance;
    Design.heading = std::atan2( dx, dz );
    return true;
}

// słup bramki w odległości Y od pierwszego i na wysokości Z
catenary::cantilever_placement
gantry_mast_placement( gantry_design const &Design, std::string_view const Model, double const Y, double const Z ) {
    catenary::cantilever_placement placement;
    placement.model = Model;
    placement.position[ 0 ] = 0.0;
    placement.position[ 1 ] = Y;
    placement.position[ 2 ] = Z;
    // słup: X modelu (szerokość) wzdłuż dźwigara, jak dźwigar; półbramka obrócona dodatkowo o swój "turn"
    // (Jan 2026-12-01: także słup bez dźwigara w modelu, np. ESN-541 z mocowaniem dźwigara po -X)
    auto const &own { Design.second == nullptr || Model == Design.first->model ? *Design.first : *Design.second };
    auto const extra { own.turn * std::numbers::pi / 180.0 };
    auto const c { std::cos( extra ) };
    auto const s { std::sin( extra ) };
    // the Rz(extra) rotation times the matrix with rows (0, -1, 0), (1, 0, 0), (0, 0, 1)
    std::array<double, 9> const turned { -s, -c, 0.0, c, -s, 0.0, 0.0, 0.0, 1.0 };
    std::ranges::copy( turned, placement.rotation.begin() );
    return placement;
}

// bramka wieloprzęsłowa: dźwigary z obu stron może mieć tylko słup przelotowy
void
check_gantry_masts( catenary::gantry const &Data, gantry_design const &Design, std::size_t const Index ) {
    if( Index >= Gantries.size() ) { return; }
    for( int k = 0; k < 2; ++k ) {
        if( auto const *type { k == 0 ? Design.first : Design.second }; type != nullptr && false == type->through && false == gantries_at( Data.points[ k ].data(), Index ).empty() ) {
            ErrorLog( Design.label + "has beams on both sides of mast \"" + type->name + "\", which is an end mast; a through mast is needed there" );
        }
    }
}

// dźwigar: każdy koniec na mocowaniu swojego słupa (przesunięcie wzdłuż toru i prześwit), więc przy słupach różnej
// szerokości albo prześwitu leży lekko skośnie; Ends - jego końce, zwraca też jego kierunek w planie
std::pair<catenary::cantilever_placement, double>
gantry_beam_placement( std::string_view const Model, double const Turn, std::array<glm::dvec3, 2> const &Ends ) {
    auto const beamx { Ends[ 1 ].x - Ends[ 0 ].x };
    auto const beamz { Ends[ 1 ].z - Ends[ 0 ].z };
    auto const pitch { std::atan2( Ends[ 1 ].y - Ends[ 0 ].y, std::sqrt( beamx * beamx + beamz * beamz ) ) };
    catenary::cantilever_placement placement;
    placement.model = Model;
    auto const c { std::cos( pitch ) };
    auto const s { std::sin( pitch ) };
    std::array<double, 9> const turned { 0.0, -1.0, 0.0, c, 0.0, -s, s, 0.0, c };
    // obrót modelu dźwigara wokół jego pionu (beam "turn"): turned * Rz(turn)
    auto const angle { Turn * std::numbers::pi / 180.0 };
    auto const tc { std::cos( angle ) };
    auto const ts { std::sin( angle ) };
    std::array<double, 9> const spin { tc, -ts, 0.0, ts, tc, 0.0, 0.0, 0.0, 1.0 };
    for( int row = 0; row < 3; ++row ) {
        for( int column = 0; column < 3; ++column ) {
            placement.rotation[ row * 3 + column ] = turned[ row * 3 ] * spin[ column ] + turned[ row * 3 + 1 ] * spin[ 3 + column ] + turned[ row * 3 + 2 ] * spin[ 6 + column ];
        }
    }
    return { placement, std::atan2( beamx, beamz ) };
}

// stawia model części bramki, obrócony o Heading, od punktu Origin; false - nie udało się
bool
put_gantry_part( scene_gantry &Gantry, catenary::cantilever_placement const &Placement, double const Heading, glm::dvec3 const &Origin ) {
    auto const &data { Gantry.data };
    auto const *catalog { cantilevers() };
    auto const *mast { catalog != nullptr ? catalog->mast( data.masts[ 0 ] ) : nullptr };
    auto skin { mast != nullptr ? mast->skin_for( data.skin ) : data.skin };
    if( skin.empty() ) { skin = "none"; }
    auto const part { catenary::cantilever_to_scene( Placement, Heading ) };
    auto const entry {
        "node " + text_number( support_range( data.range_max, Placement.model ), 1 ) + " " + text_number( data.range_min, 1 ) + " none model 0 0 0 0 " + Placement.model + ".t3d " + skin
        + " angles " + text_number( part.angles[ 0 ] ) + " " + text_number( part.angles[ 1 ] ) + " " + text_number( part.angles[ 2 ] ) + " endmodel" };
    glm::dvec3 const position { Origin.x + part.offset[ 0 ], Origin.y + part.offset[ 1 ], Origin.z + part.offset[ 2 ] };
    auto *model { part_model( entry, position ) };
    if( model == nullptr ) { return false; }
    catenary_part_detach( model );
    // pył: zero bliższego słupa bramki (osie słupów na wysokości główki szyny)
    part_rail_near( model, Gantry.file, position );
    Gantry.parts.push_back( model );
    return true;
}

// stawia dźwigar składany z części; zero części leży względem osi słupa, a Ends to ściany słupów. zwraca liczbę wstawionych modeli
std::size_t
put_gantry_girder( scene_gantry &Gantry, gantry_design const &Design, std::array<glm::dvec3, 2> const &Ends ) {
    auto const *start { Design.first };
    auto const *finish { Design.second };
    // such a beam goes between two masts
    if( start == nullptr || finish == nullptr ) { return 0; }
    if( Gantry.data.reversed ) { std::swap( start, finish ); }
    auto const along { glm::normalize( Ends[ 1 ] - Ends[ 0 ] ) };
    auto const origin { Ends[ 0 ] - along * start->offset };
    std::size_t count { 0 };
    for( auto const &piece : catenary::gantry_pieces( *Design.beam->girder, start->socket, finish->socket ) ) {
        auto const [ placement, heading ] { gantry_beam_placement( piece.model, piece.reversed ? 180.0 : 0.0, Ends ) };
        if( put_gantry_part( Gantry, placement, heading, origin + along * piece.position ) ) { ++count; }
    }
    return count;
}

// wstawia słupy i dźwigar bramki (albo usuwa, gdy bramka usunięta). zwraca liczbę wstawionych modeli
std::size_t
assemble_gantry( scene_gantry &Gantry ) {
    for( auto *part : Gantry.parts ) { catenary_part_delete( part ); }
    Gantry.parts.clear();
    if( Gantry.removed ) { return 0; }
    auto const *catalog { cantilevers() };
    if( catalog == nullptr ) { return 0; }
    auto const &data { Gantry.data };
    gantry_design design;
    if( false == find_gantry_design( data, *catalog, design ) || false == measure_gantry( data, design ) ) { return 0; }
    auto const index { static_cast<std::size_t>( &Gantry - Gantries.data() ) };
    check_gantry_masts( data, design, index );
    // bramka wieloprzęsłowa: wspólny słup stawia tylko jedno przęsło
    auto const shared = [ index ]( int const K ) { return index < Gantries.size() && mast_shared_earlier( index, K ); };
    glm::dvec3 const a { data.points[ 0 ][ 0 ], data.points[ 0 ][ 1 ], data.points[ 0 ][ 2 ] };
    std::size_t count { 0 };
    if( false == shared( 0 ) && put_gantry_part( Gantry, gantry_mast_placement( design, design.first->model, 0.0, 0.0 ), design.heading, a ) ) { ++count; }
    if( design.second != nullptr && false == shared( 1 )
        && put_gantry_part( Gantry, gantry_mast_placement( design, design.second->model, design.distance, data.points[ 1 ][ 1 ] - a.y ), design.heading, a ) ) { ++count; }
    if( design.beam->model.empty() && false == design.beam->girder.has_value() ) { return count; }   // dźwigar półbramki jest w modelu słupa
    std::array<double, 3> from;
    std::array<double, 3> to;
    gantry_beam_ends( data, *design.first, design.second, design.beam->span, from.data(), to.data() );
    std::array<glm::dvec3, 2> ends { { { from[ 0 ], from[ 1 ], from[ 2 ] }, { to[ 0 ], to[ 1 ], to[ 2 ] } } };
    // dźwigar obrócony o 180 stopni: model od drugiego końca do pierwszego, ta sama linia między mocowaniami
    if( data.reversed && false == design.single ) { std::swap( ends[ 0 ], ends[ 1 ] ); }
    if( design.beam->girder.has_value() ) { return count + put_gantry_girder( Gantry, design, ends ); }
    auto const [ placement, heading ] { gantry_beam_placement( design.beam->model, design.beam->turn, ends ) };
    if( auto const gap { design.beam->gap == 0.0 ? glm::dvec3 { 0.0 } : glm::normalize( ends[ 1 ] - ends[ 0 ] ) * design.beam->gap };
        put_gantry_part( Gantry, placement, heading, ends[ 0 ] + gap ) ) { ++count; }
    return count;
}

std::size_t suspension_named( std::string_view File, std::string_view Name );
// czy łańcuch kończy się na tym kotwieniu (lina z całością albo same przewody: anchor_*_contact); Start - na początku łańcucha
inline bool
anchors_chain( catenary::chain const &Chain, std::string_view const Name, bool *Start = nullptr ) {
    if( Name.empty() ) { return false; }
    auto const start { Chain.anchor_start == Name || Chain.anchor_start_contact == Name };
    if( Start != nullptr ) { *Start = start; }
    return start || Chain.anchor_end == Name || Chain.anchor_end_contact == Name;
}
void follow_anchor( scene_anchor const &Anchor, bool Whole = true );
void add_tube( std::vector<catenary::solid_vertex> &Triangles, std::vector<glm::dvec3> const &Points, double Radius );
void rope_of( catenary::suspension const &Data, double *Rope );

// urządzenia naprężające (traction_tensioners.txt); czytane przy pierwszym użyciu
catenary::tensioner_catalog const *
tensioners() {

    static catenary::tensioner_catalog catalog;
    static bool loaded { false };
    static bool good { false };
    if( false == loaded ) {
        loaded = true;
        std::vector<std::string> errors;
        auto const filename { data_directory() + "traction_tensioners.txt" };
        good = catalog.load( filename, errors );
        catalog.add_halves();
        if( false == good ) { ErrorLog( "Catenary: file \"" + filename + "\" is missing, anchors won't be assembled" ); }
        for( auto const &error : errors ) { ErrorLog( error ); }
    }
    return ( good ? &catalog : nullptr );
}

// ---- rozbiórka: kotwienia łańcuchów rozebranej sieci (Jan 2026-11-24) -----------------------------------------------------------
namespace {

enum class anchor_wreck : int { none = -1, intact = 0, cut = 1, looted = 2, gone = 3, construction = 4 };

// najdalej posunięty stan rozbiórki łańcuchów, które się na tym kotwieniu kończą (0 - sieć cała)
int
anchor_chain_dismantled( scene_anchor const &Anchor ) {
    auto state { 0 };
    for( auto const &chain : Chains ) {
        if( chain.removed || chain.file != Anchor.file || false == anchors_chain( chain.data, Anchor.data.name ) ) { continue; }
        state = std::max( state, chain.data.dismantled );
    }
    return state;
}

// klucz losowania kotwienia: nazwa i położenie słupa (kotwienia bez nazwy nie losują wszystkie tak samo)
std::string
anchor_wreck_key( catenary::anchor const &Data ) {
    return std::format( "{}@{} {}", Data.name, static_cast<long long>( std::floor( Data.pole[ 0 ] * 10.0 ) ), static_cast<long long>( std::floor( Data.pole[ 2 ] * 10.0 ) ) );
}

// co zostało z kotwienia: wpis kotwienia, a bez niego wg łańcucha (wires - całe albo ucięte losowo, looted - rozkradzione,
// poles - nic, construction - w budowie); sieć cała - anchor_wreck::none
anchor_wreck
wreck_state( int const Explicit, int const Chain, std::string const &Key ) {
    using enum anchor_wreck;
    if( Chain <= 0 ) { return none; }
    // "working" (Jan 2026-12-06, sama lina nośna): kotwienie z ciężarami jak w całej sieci
    if( Explicit == 5 ) { return none; }
    if( Explicit >= 0 ) { return static_cast<anchor_wreck>( Explicit ); }
    switch( Chain ) {
    case 1: return dismantle_random( Key, 6 ) < 0.5 ? intact : cut;
    case 2: return looted;
    case 3: return gone;
    default: return construction;
    }
}

anchor_wreck
anchor_wreck_state( catenary::anchor const &Data, int const Chain ) {
    return wreck_state( Data.dismantled, Chain, anchor_wreck_key( Data ) );
}

// rola części bez przedrostka urządzenia przewodów (kotwienie rozdzielone)
std::string
anchor_role_base( std::string const &Role ) {
    static std::string const device { "contact_device." };
    return Role.compare( 0, device.size(), device ) == 0 ? Role.substr( device.size() ) : Role;
}

bool
role_starts( std::string_view const Role, std::string_view const Head ) {
    return Role.compare( 0, Head.size(), Head ) == 0;
}

// część stosu: ciężary, pręt, łączniki z liną i pierścień prowadzący na stosie
bool
anchor_stack_part( std::string const &Base ) {
    return role_starts( Base, "weight." ) || Base == "rod" || role_starts( Base, "hanger." ) || Base == "ring";
}

// część po stronie drutów: łańcuchy z izolatorami, wyrównywacze i uchwyty krańcowe (nie uchwyty do słupa "bracket_...")
bool
anchor_wire_part( std::string const &Base ) {
    return role_starts( Base, "messenger" ) || role_starts( Base, "contact" ) || Base == "equalizer";
}

// osie części w macierzy obrotu (wierszami, kolumny to osie części)
void
anchor_set_axes( catenary::tensioner_placement &Part, glm::dvec3 const &X, glm::dvec3 const &Y, glm::dvec3 const &Z ) {
    std::array<glm::dvec3, 3> const axes { X, Y, Z };
    for( int column = 0; column < 3; ++column ) {
        Part.rotation[ column ] = axes[ column ].x;
        Part.rotation[ 3 + column ] = axes[ column ].y;
        Part.rotation[ 6 + column ] = axes[ column ].z;
    }
}

// stos jednego urządzenia (Prefix: "" albo "contact_device.") na ziemi: zsunięty po prowadnicy w dół albo rozsypany u stopy słupa;
// lina urządzenia schodzi za nim (luźno, do ziemi). ZAŁOŻENIE: rolki, dźwignia i zabezpieczenie zostają tam, gdzie były
struct fallen_stack {
    catenary::tensioner_result &result;
    std::vector<std::vector<double>> &rope;
    std::string prefix;
    double ground { -0.5 };
    bool scattered { false };
    std::string key;
    double lift { 0.0 };        // rozsypane wyżej (+) / niżej (−) o tyle

    // zsunięty: do najniższego położenia na prowadnicy (pierścień na jej dolnym końcu), bez prowadnicy do gruntu (Jan 2026-11-25)
    void apply() const {
        auto const rod { std::ranges::find_if( result.parts, [ this ]( catenary::tensioner_placement const &Part ) { return Part.role == prefix + "rod"; } ) };
        if( rod == result.parts.end() ) { return; }
        glm::dvec3 const column { rod->position[ 0 ], rod->position[ 1 ], rod->position[ 2 ] };
        if( scattered ) { scatter( column, ground + lift ); }
        else { slide( column.z - std::max( ground, result.lowest ) ); }
    }

    bool own( catenary::tensioner_placement const &Part ) const {
        return role_starts( Part.role, prefix ) && ( prefix.empty() == false || false == role_starts( Part.role, "contact_device." ) )
            && anchor_stack_part( Part.role.substr( prefix.size() ) );
    }

    void slide( double const Drop ) const {
        if( Drop <= 0.0 ) { return; }
        for( auto &part : result.parts ) {
            if( own( part ) ) { part.position[ 2 ] -= Drop; }
        }
        if( false == rope.empty() && rope.back().size() >= 3 ) { rope.back()[ 2 ] -= Drop; }
    }

    void scatter( glm::dvec3 const &Column, double const Ground ) const {
        auto const start { dismantle_random( key, 7 ) * 2.0 * std::numbers::pi };
        auto const lying { start + 0.5 * std::numbers::pi + ( dismantle_random( key, 8 ) - 0.5 ) };
        glm::dvec3 const along { std::cos( lying ), std::sin( lying ), 0.0 };
        int count { 0 };
        for( auto &part : result.parts ) {
            if( false == own( part ) ) { continue; }
            if( auto const base { part.role.substr( prefix.size() ) }; base == "rod" || role_starts( base, "hanger." ) ) {
                // pręt i łączniki leżą na ziemi, wzdłuż jednego kierunku obok stosu
                auto const at { Column + along * ( base == "rod" ? 0.0 : 0.9 ) + glm::dvec3 { 0.25 * std::cos( start ), 0.25 * std::sin( start ), 0.0 } };
                part.position[ 0 ] = at.x; part.position[ 1 ] = at.y; part.position[ 2 ] = Ground + 0.02;
                anchor_set_axes( part, glm::dvec3 { 0.0, 0.0, 1.0 }, glm::dvec3 { along.y, -along.x, 0.0 }, along );
                continue;
            }
            // ciężary i pierścień: płasko na ziemi po spirali wokół osi stosu, każdy obrócony i lekko przechylony
            ++count;
            auto const salt { static_cast<std::uint32_t>( 100 + count ) };
            auto const angle { start + count * 2.39996 };
            auto const reach { 0.30 + 0.24 * std::sqrt( static_cast<double>( count ) ) };
            auto const yaw { dismantle_random( key, salt ) * 2.0 * std::numbers::pi };
            auto const tilt { ( dismantle_random( key, salt + 1000 ) - 0.5 ) * 0.3 };
            part.position[ 0 ] = Column.x + reach * std::cos( angle );
            part.position[ 1 ] = Column.y + reach * std::sin( angle );
            part.position[ 2 ] = Ground + 0.03 * std::abs( std::sin( tilt ) ) * 10.0;
            glm::dvec3 const x { std::cos( yaw ), std::sin( yaw ), 0.0 };
            glm::dvec3 const y { -std::sin( yaw ) * std::cos( tilt ), std::cos( yaw ) * std::cos( tilt ), std::sin( tilt ) };
            anchor_set_axes( part, x, y, glm::cross( x, y ) );
        }
        // koniec liny urządzenia leży na ziemi przy pręcie
        if( false == rope.empty() && rope.back().size() >= 3 ) {
            auto const end { Column + glm::dvec3 { 0.25 * std::cos( start ), 0.25 * std::sin( start ), 0.0 } };
            rope.back() = { end.x, end.y, Ground + 0.02 };
        }
    }
};

// końcówka drutu uciętego tuż za uchwytem krańcowym: krótki kawałek w stronę przęsła, opadający; współrzędne urządzenia
void
anchor_wire_stub( glm::dvec3 const &End, glm::dvec3 const &Toward, double const Radius, double const Length, double const Sag, std::vector<catenary::tensioner_vertex> &Tube ) {
    catenary::tensioner_result stub;
    auto way { Toward };
    // Sag < 0: końcówka zwisa pionowo (urządzenie zwisa z przegubu)
    if( Sag >= 0.0 ) { way.z = 0.0; }
    way = glm::length( way ) > 1e-6 ? glm::normalize( way ) : glm::dvec3 { 1.0, 0.0, 0.0 };
    for( int k = 0; k <= 6; ++k ) {
        auto const t { k / 6.0 };
        auto const at { End + way * ( Length * t ) - glm::dvec3 { 0.0, 0.0, std::max( Sag, 0.0 ) * Length * t * t } };
        stub.rope.push_back( { at.x, at.y, at.z } );
    }
    catenary::tensioner_rope_solid( stub, Radius, 6, {}, Tube );
}

// przekroje drutów kotwienia do końcówek (promienie, m) - z pliku typu sieci, bez niego zwykłe
struct anchor_wire_sizes {
    double messenger { 0.0070 };
    double contact { 0.0060 };
};

// końcówki wszystkich lin i przewodów uciętych za kotwieniem
struct wire_stubs_input {
    catenary::tensioner_result const &result;
    catenary::tensioner_input const &input;
    anchor_wire_sizes sizes;
    std::string key;
    bool hanging { false };     // urządzenie zwisa z przegubu: końcówki pionowo w dół
};

void
anchor_wire_stubs( wire_stubs_input const &Input, std::vector<catenary::tensioner_vertex> &Tube ) {
    auto const &result { Input.result };
    auto const toward = [ &Input ]( double const *Target, glm::dvec3 const &From ) {
        if( Input.hanging ) { return glm::dvec3 { 0.0, 0.0, -1.0 }; }
        return Input.input.aimed ? glm::dvec3 { Target[ 0 ], Target[ 1 ], Target[ 2 ] } - From : glm::dvec3 { 1.0, 0.0, 0.0 };
    };
    auto salt { 200u };
    auto const stub = [ &Input, &Tube, &salt ]( glm::dvec3 const &End, glm::dvec3 const &Way, double const Radius, double const Sag ) {
        auto const length { 0.25 + 0.45 * dismantle_random( Input.key, salt++ ) };
        anchor_wire_stub( End, Way, Radius, length, Input.hanging ? -1.0 : Sag, Tube );
    };
    if( glm::dvec3 const messenger { result.messenger_end[ 0 ], result.messenger_end[ 1 ], result.messenger_end[ 2 ] }; glm::length( messenger ) > 1e-6 ) { stub( messenger, toward( Input.input.messenger_target.data(), messenger ), Input.sizes.messenger, 0.5 ); }
    if( glm::dvec3 const second { result.messenger2_end[ 0 ], result.messenger2_end[ 1 ], result.messenger2_end[ 2 ] }; Input.input.messengers >= 2 && glm::length( second ) > 1e-6 ) { stub( second, toward( Input.input.messenger_target.data(), second ), Input.sizes.messenger, 0.5 ); }
    for( auto const &end : result.contact_ends ) {
        if( end.size() < 3 ) { continue; }
        glm::dvec3 const at { end[ 0 ], end[ 1 ], end[ 2 ] };
        stub( at, toward( Input.input.contact_target.data(), at ), Input.sizes.contact, 0.3 );
    }
}

// część zwisająca z przegubu "*" urządzenia ciężarowego: wszystko poza uchwytami do konstrukcji, stosem i prowadnicą
bool
anchor_swinging_part( std::string const &Base ) {
    return false == role_starts( Base, "bracket_" ) && false == anchor_stack_part( Base ) && Base != "guide"
        && false == role_starts( Base, "old_ring." ) && false == role_starts( Base, "old_rod." );
}

// czy część należy do grupy przegubu (tensioner_hinge)
bool
anchor_hinge_member( std::string const &Group, std::string const &Role ) {
    static std::string const device { "contact_device." };
    auto const separate { role_starts( Group, device ) };
    if( separate != role_starts( Role, device ) ) { return false; }
    auto const group { separate ? Group.substr( device.size() ) : Group };
    auto const base { separate ? Role.substr( device.size() ) : Role };
    return group == "*" ? anchor_swinging_part( base ) : role_starts( base, group );
}

// obrót (macierz wierszami) przeprowadzający kierunek From na kierunek To (Rodrigues)
std::array<double, 9>
anchor_turn_down( glm::dvec3 const &From, glm::dvec3 const &To ) {
    std::array<double, 9> turn { 1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0 };
    if( glm::length( From ) < 1e-6 || glm::length( To ) < 1e-6 ) { return turn; }
    auto const u { glm::normalize( From ) };
    auto const v { glm::normalize( To ) };
    auto const k { glm::cross( u, v ) };
    auto const s { glm::length( k ) };
    auto const c { glm::dot( u, v ) };
    if( s < 1e-9 ) {
        if( c < 0.0 ) { turn = { -1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, -1.0 }; }   // na wprost przeciwnie: pół obrotu wokół Y
        return turn;
    }
    auto const n { k / s };
    std::array<double, 9> const cross { 0.0, -n.z, n.y, n.z, 0.0, -n.x, -n.y, n.x, 0.0 };
    std::array<double, 3> const axis { n.x, n.y, n.z };
    for( int i = 0; i < 3; ++i ) {
        for( int j = 0; j < 3; ++j ) { turn[ i * 3 + j ] = ( i == j ? c : 0.0 ) + s * cross[ i * 3 + j ] + ( 1.0 - c ) * axis[ i ] * axis[ j ]; }
    }
    return turn;
}

struct anchor_hinge_turn {
    glm::dvec3 pivot;
    std::array<double, 9> turn;

    glm::dvec3 apply( glm::dvec3 const &V ) const {
        return glm::dvec3 { turn[ 0 ] * V.x + turn[ 1 ] * V.y + turn[ 2 ] * V.z, turn[ 3 ] * V.x + turn[ 4 ] * V.y + turn[ 5 ] * V.z, turn[ 6 ] * V.x + turn[ 7 ] * V.y + turn[ 8 ] * V.z };
    }
    void point( double *P ) const {
        auto const moved { pivot + apply( glm::dvec3 { P[ 0 ], P[ 1 ], P[ 2 ] } - pivot ) };
        P[ 0 ] = moved.x; P[ 1 ] = moved.y; P[ 2 ] = moved.z;
    }
    void part( catenary::tensioner_placement &Part ) const {
        point( Part.position.data() );
        std::array<double, 9> rotated {};
        for( int row = 0; row < 3; ++row ) {
            for( int column = 0; column < 3; ++column ) {
                rotated[ row * 3 + column ] = turn[ row * 3 ] * Part.rotation[ column ] + turn[ row * 3 + 1 ] * Part.rotation[ 3 + column ] + turn[ row * 3 + 2 ] * Part.rotation[ 6 + column ];
            }
        }
        std::ranges::copy( rotated, std::begin( Part.rotation ) );
    }
};

// gdzie grupa przegubu kończy się przy drutach (średnia końców lin i przewodów, które do niej należą); false bez końców
bool
anchor_hinge_end( catenary::tensioner_result const &Result, std::string const &Group, glm::dvec3 &End ) {
    static std::string const device { "contact_device." };
    auto const separate { role_starts( Group, device ) };
    auto const group { separate ? Group.substr( device.size() ) : Group };
    glm::dvec3 sum { 0.0, 0.0, 0.0 };
    int count { 0 };
    auto const add = [ &sum, &count ]( double const *P ) {
        if( std::abs( P[ 0 ] ) + std::abs( P[ 1 ] ) + std::abs( P[ 2 ] ) < 1e-9 ) { return; }
        sum = sum + glm::dvec3 { P[ 0 ], P[ 1 ], P[ 2 ] };
        ++count;
    };
    // urządzenie rozdzielone: lina na urządzeniu liny, przewody na urządzeniu przewodów
    auto const messengers { false == separate && ( group == "*" || group == "messenger" ) };
    auto const contacts { separate || group == "contact" || ( group == "*" && Result.rope2.empty() ) };
    if( messengers ) {
        add( Result.messenger_end.data() );
        add( Result.messenger2_end.data() );
    }
    if( contacts ) {
        for( auto const &end : Result.contact_ends ) {
            if( end.size() >= 3 ) { add( end.data() ); }
        }
    }
    if( count == 0 ) { return false; }
    End = sum * ( 1.0 / count );
    return true;
}

// obrót o Angle (radiany) wokół osi Axis (jednostkowej), macierz wierszami
std::array<double, 9>
anchor_axis_turn( glm::dvec3 const &Axis, double const Angle ) {
    auto const c { std::cos( Angle ) };
    auto const s { std::sin( Angle ) };
    std::array<double, 3> const n { Axis.x, Axis.y, Axis.z };
    std::array<double, 9> const cross { 0.0, -Axis.z, Axis.y, Axis.z, 0.0, -Axis.x, -Axis.y, Axis.x, 0.0 };
    std::array<double, 9> turn {};
    for( int i = 0; i < 3; ++i ) {
        for( int j = 0; j < 3; ++j ) { turn[ i * 3 + j ] = ( i == j ? c : 0.0 ) + s * cross[ i * 3 + j ] + ( 1.0 - c ) * n[ i ] * n[ j ]; }
    }
    return turn;
}

// złożenie obrotów: najpierw Second, potem First
std::array<double, 9>
anchor_turn_after( std::array<double, 9> const &First, std::array<double, 9> const &Second ) {
    std::array<double, 9> turn {};
    for( int i = 0; i < 3; ++i ) {
        for( int j = 0; j < 3; ++j ) {
            for( int k = 0; k < 3; ++k ) { turn[ i * 3 + j ] += First[ i * 3 + k ] * Second[ k * 3 + j ]; }
        }
    }
    return turn;
}

glm::dvec3
anchor_point_of( double const *P ) {
    return glm::dvec3 { P[ 0 ], P[ 1 ], P[ 2 ] };
}

catenary::tensioner_placement const *
anchor_part_of( catenary::tensioner_result const &Result, std::string const &Role ) {
    auto const found { std::ranges::find( Result.parts, Role, &catenary::tensioner_placement::role ) };
    return found != Result.parts.end() ? std::to_address( found ) : nullptr;
}

// przegub w uchwytach przy konstrukcji (pierwszy człon: 4430 / 4450 / uchwyt 5040) zostaje prosto w mocowaniu, grupa zwisa z jego
// drugiego końca (Jan 2026-12-05: wyginało się o jeden człon za dużo). Pivot - przegub, wychodzi koniec członu; zwraca rolę członu
// (pusta - grupa bez takiego członu, zwisa z przegubu jak dotąd)
std::string
anchor_hinge_link( catenary::tensioner_result const &Result, std::string const &Group, glm::dvec3 &Pivot ) {
    static std::string const device { "contact_device." };
    auto const separate { role_starts( Group, device ) };
    auto const group { separate ? Group.substr( device.size() ) : Group };
    auto const stem { ( separate ? device : std::string() ) + ( group == "*" ? std::string( "mount" ) : group ) };
    auto const *first { anchor_part_of( Result, stem + ".1" ) };
    auto const *second { anchor_part_of( Result, stem + ".2" ) };
    if( first == nullptr || second == nullptr || glm::length( anchor_point_of( first->position.data() ) - Pivot ) > 1e-3 ) { return {}; }
    if( false == role_starts( first->part, "4430" ) && false == role_starts( first->part, "4450" ) && false == role_starts( first->part, "5040" ) ) { return {}; }
    Pivot = anchor_point_of( second->position.data() );
    return first->role;
}

// rolki urządzenia ciężarowego (rola pulley_*): środek i promień zewnętrzny
struct anchor_pulley {
    std::string role;
    glm::dvec3 center;
    double radius { 0.0 };
};
double constexpr kPulleyFlange { 0.03 };    // od dna rowka do brzegu tarczy (ZAŁOŻENIE)
double constexpr kPulleyClearance { 0.03 }; // luz tarczy od ściany konstrukcji (ZAŁOŻENIE)

std::vector<anchor_pulley>
anchor_pulleys( catenary::tensioner_result const &Result, std::string const &Prefix ) {
    std::vector<anchor_pulley> list;
    auto const *catalog { tensioners() };
    for( auto const &part : Result.parts ) {
        if( false == role_starts( part.role, Prefix + "pulley_" ) ) { continue; }
        auto const *pulley { catalog != nullptr ? catalog->pulley( part.part ) : nullptr };
        list.emplace_back( part.role, anchor_point_of( part.position.data() ), ( pulley != nullptr ? 0.5 * pulley->diameter : 0.11 ) + kPulleyFlange );
    }
    return list;
}

// kąt zwisu od poziomu: jak najbliżej Angle, ale tak, żeby rolki nie weszły w konstrukcję (ściana x = 0 układu urządzenia, Jan
// 2026-12-05: duża rolka przy słupie wbijała się w słup). Rolki szeregowe: wózek (rolki ruchome) wisi potem pionowo pod małą rolką
// stałą (anchor_hang_carriage), więc i jego tarcze muszą się zmieścić pod nią. Co 1°, najwyżej do 30° od poziomu
double
anchor_clear_angle( std::vector<anchor_pulley> const &Pulleys, glm::dvec3 const &Pivot, glm::dvec3 const &From, glm::dvec3 const &Flat, double const Angle ) {
    auto const carried { std::ranges::find( Pulleys, std::string( "pulley_fixed_small" ), &anchor_pulley::role ) };
    auto const *carrier { carried != Pulleys.end() ? std::to_address( carried ) : nullptr };
    auto const fits = [ &Pulleys, &Pivot, &From, &Flat, carrier ]( double const Degrees ) {
        auto const angle { Degrees * std::numbers::pi / 180.0 };
        anchor_hinge_turn const hang { Pivot, anchor_turn_down( From, Flat * std::cos( angle ) + glm::dvec3 { 0.0, 0.0, -std::sin( angle ) } ) };
        for( auto const &pulley : Pulleys ) {
            auto at { Pivot + hang.apply( pulley.center - Pivot ) };
            if( carrier != nullptr && role_starts( pulley.role, "pulley_moving" ) ) { at = Pivot + hang.apply( carrier->center - Pivot ); }
            if( at.x - pulley.radius < kPulleyClearance ) { return false; }
        }
        return true;
    };
    auto degrees { Angle };
    while( degrees > 30.0 && false == fits( degrees ) ) { degrees -= 1.0; }
    return degrees;
}

// rolki szeregowe (4 rolki): wózek z rolkami ruchomymi, dźwignią, zabezpieczeniem 4600 i łańcuchami do drutów wisi na linie pionowo
// pod małą rolką stałą (Jan 2026-12-05: wisiał skośnie razem z resztą); część dalej od niej niż połowa odległości do małej rolki
// ruchomej, zabezpieczenie całe (ramię przy rolce stałej obraca się wokół jej osi)
void
anchor_hang_carriage( catenary::tensioner_result &Result ) {
    auto const *fixed { anchor_part_of( Result, "pulley_fixed_small" ) };
    auto const *moving { anchor_part_of( Result, "pulley_moving" ) };
    if( fixed == nullptr || moving == nullptr ) { return; }
    auto const pivot { anchor_point_of( fixed->position.data() ) };
    auto const axis { anchor_point_of( moving->position.data() ) - pivot };
    auto const reach { glm::length( axis ) };
    if( reach < 1e-3 ) { return; }
    auto const way { axis / reach };
    auto const beyond = [ &pivot, &way, reach ]( glm::dvec3 const &P ) { return glm::dot( P - pivot, way ) > 0.5 * reach; };
    anchor_hinge_turn const plumb { pivot, anchor_turn_down( axis, glm::dvec3 { 0.0, 0.0, -1.0 } ) };
    for( auto &part : Result.parts ) {
        if( false == anchor_swinging_part( part.role ) ) { continue; }
        if( role_starts( part.role, "safety_" ) || beyond( anchor_point_of( part.position.data() ) ) ) { plumb.part( part ); }
    }
    for( std::size_t k = 0; k + 1 < Result.rope.size(); ++k ) {
        if( Result.rope[ k ].size() >= 3 && beyond( anchor_point_of( Result.rope[ k ].data() ) ) ) { plumb.point( Result.rope[ k ].data() ); }
    }
    auto const set = []( double const *P ) { return std::abs( P[ 0 ] ) + std::abs( P[ 1 ] ) + std::abs( P[ 2 ] ) > 1e-9; };
    for( auto *end : { Result.messenger_end.data(), Result.messenger2_end.data() } ) {
        if( set( end ) ) { plumb.point( end ); }
    }
    for( auto &item : Result.contact_ends ) {
        if( item.size() >= 3 ) { plumb.point( item.data() ); }
    }
}

// obrót urządzenia z dodatkowym obrotem Skew (anchor_hang); Flat - kierunek drutów
std::array<double, 9>
anchor_skewed( std::array<double, 9> const &Turn, glm::dvec3 const &Flat, std::array<double, 2> const &Skew ) {
    if( Skew[ 0 ] == 0.0 && Skew[ 1 ] == 0.0 ) { return Turn; }
    auto const radians { std::numbers::pi / 180.0 };
    auto const turn { anchor_turn_after( anchor_axis_turn( Flat, Skew[ 1 ] * radians ), Turn ) };
    return anchor_turn_after( anchor_axis_turn( glm::dvec3 { 0.0, 0.0, 1.0 }, Skew[ 0 ] * radians ), turn );
}

// lina urządzenia za obracaną grupą (bez ostatniego punktu - ten zostaje przy stosie)
template <typename Rope_>
void
anchor_hang_rope( anchor_hinge_turn const &Hang, Rope_ &Rope ) {
    for( std::size_t k = 0; k + 1 < Rope.size(); ++k ) {
        if( Rope[ k ].size() >= 3 ) { Hang.point( Rope[ k ].data() ); }
    }
}

// końce drutów za obracaną grupą Group; Separate - urządzenie samych przewodów
void
anchor_hang_ends( anchor_hinge_turn const &Hang, catenary::tensioner_result &Result, std::string_view const Group, bool const Separate ) {
    auto const set = []( double const *P ) { return std::abs( P[ 0 ] ) + std::abs( P[ 1 ] ) + std::abs( P[ 2 ] ) > 1e-9; };
    if( false == Separate && ( Group == "*" || Group == "messenger" ) ) {
        if( set( Result.messenger_end.data() ) ) { Hang.point( Result.messenger_end.data() ); }
        if( set( Result.messenger2_end.data() ) ) { Hang.point( Result.messenger2_end.data() ); }
    }
    if( Separate || Group == "contact" || ( Group == "*" && Result.rope2.empty() ) ) {
        for( auto &item : Result.contact_ends ) {
            if( item.size() >= 3 ) { Hang.point( item.data() ); }
        }
    }
}

// jeden przegub urządzenia; zwraca, czy zwisa z nim wózek z rolkami
bool
anchor_hang_hinge( catenary::tensioner_result &Result, catenary::tensioner_hinge const &Hinge, double const Angle, std::array<double, 2> const &Skew ) {
    glm::dvec3 end;
    if( false == anchor_hinge_end( Result, Hinge.group, end ) ) { return false; }
    glm::dvec3 pivot { Hinge.at[ 0 ], Hinge.at[ 1 ], Hinge.at[ 2 ] };
    auto const straight { anchor_hinge_link( Result, Hinge.group, pivot ) };
    auto const from { end - pivot };
    glm::dvec3 flat { from.x, from.y, 0.0 };
    flat = glm::length( flat ) > 1e-6 ? glm::normalize( flat ) : glm::dvec3 { 1.0, 0.0, 0.0 };
    auto const separate { role_starts( Hinge.group, "contact_device." ) };
    auto const group { separate ? Hinge.group.substr( 15 ) : Hinge.group };
    auto degrees { Angle };
    auto carriage { false };
    if( group == "*" ) {
        auto const pulleys { anchor_pulleys( Result, separate ? "contact_device." : "" ) };
        degrees = anchor_clear_angle( pulleys, pivot, from, flat, Angle );
        carriage = false == separate && std::ranges::any_of( pulleys, []( anchor_pulley const &P ) { return P.role == "pulley_fixed_small"; } );
    }
    auto const angle { degrees * std::numbers::pi / 180.0 };
    auto const down { anchor_turn_down( from, flat * std::cos( angle ) + glm::dvec3 { 0.0, 0.0, -std::sin( angle ) } ) };
    anchor_hinge_turn const hang { pivot, anchor_skewed( down, flat, Skew ) };
    for( auto &part : Result.parts ) {
        if( part.role != straight && anchor_hinge_member( Hinge.group, part.role ) ) { hang.part( part ); }
    }
    if( group == "*" ) { anchor_hang_rope( hang, separate ? Result.rope2 : Result.rope ); }
    anchor_hang_ends( hang, Result, group, separate );
    return carriage;
}

// druty ucięte (Jan 2026-11-25): urządzenie bez naciągu zwisa z przegubu przy słupie w dół - części grupy, końce drutów i lina
// urządzenia (bez ostatniego punktu - ten zostaje przy stosie). Angle - kąt od poziomu w stronę, w którą szły druty (90 - pionowo;
// kotwienie środkowe 75-80, Jan: lina jeszcze trochę ciągnie); z rolkami najwyżej tyle, żeby nie weszły w słup (anchor_clear_angle)
// Skew (Jan 2026-12-03, kotwienia łańcuchów rozebranych): dźwignia nie wisi idealnie równo - dodatkowy obrót całości wokół pionu
// [0] i wokół kierunku drutów [1], stopnie
void
anchor_hang( catenary::tensioner_result &Result, double const Angle = 90.0, std::array<double, 2> const &Skew = { 0.0, 0.0 } ) {
    auto carriage { false };
    for( auto const &hinge : Result.hinges ) { carriage |= anchor_hang_hinge( Result, hinge, Angle, Skew ); }
    if( carriage ) { anchor_hang_carriage( Result ); }
}

// łańcuchy od dźwigni (albo od przegubu kotwienia stałego) do drutów w zwisającym urządzeniu (Jan 2026-12-03): każdy wisi pionowo
// ze swojego zaczepu, jak wahadło - izolatory nie trzymają się kierunku dźwigni. Łańcuch: człony Wire.N, wyrównywacz, gałęzie i
// uchwyty krańcowe (role Wire_*), końce drutów; obrót wokół początku pierwszego członu tak, że kierunek do końców drutów idzie w dół
struct anchor_plumb_chain {
    catenary::tensioner_result &result;
    std::string prefix;     // "" albo "contact_device."
    std::string wire;       // messenger / messenger2 / contact

    bool member( std::string const &Role ) const {
        if( false == role_starts( Role, prefix ) ) { return false; }
        auto const base { Role.substr( prefix.size() ) };
        if( role_starts( base, wire + "." ) || role_starts( base, wire + "_" ) ) { return true; }
        // wyrównywacz i uchwyty przewodów urządzenia ciężarowego
        return wire == "contact" && ( base == "equalizer" || role_starts( base, "equalizer." ) );
    }
    std::vector<double *> ends() const {
        auto const set = []( double const *P ) { return std::abs( P[ 0 ] ) + std::abs( P[ 1 ] ) + std::abs( P[ 2 ] ) > 1e-9; };
        std::vector<double *> list;
        if( wire == "contact" ) {
            for( auto &item : result.contact_ends ) { if( item.size() >= 3 ) { list.push_back( item.data() ); } }
            return list;
        }
        if( wire == "messenger2" ) {
            if( set( result.messenger2_end.data() ) ) { list.push_back( result.messenger2_end.data() ); }
            return list;
        }
        if( set( result.messenger_end.data() ) ) { list.push_back( result.messenger_end.data() ); }
        // dwie liny z jednego urządzenia (wyrównywacz liny): druga też na tym łańcuchu
        if( auto const pair { std::ranges::any_of( result.parts, [ this ]( catenary::tensioner_placement const &Part ) {
            return role_starts( Part.role, prefix + wire + "_equalizer" ) || role_starts( Part.role, prefix + wire + "_each." ); } ) }; pair && set( result.messenger2_end.data() ) ) { list.push_back( result.messenger2_end.data() ); }
        return list;
    }
    void apply() {
        auto first { std::ranges::find_if( result.parts, [ this ]( catenary::tensioner_placement const &Part ) { return Part.role == prefix + wire + ".1"; } ) };
        auto const points { ends() };
        if( first == result.parts.end() || points.empty() ) { return; }
        // kotwienie stałe: pierwszy człon to przegub w uchwytach - zostaje prosto, łańcuch wisi od jego końca (Jan 2026-12-05)
        std::string straight;
        for( auto const &hinge : result.hinges ) {
            glm::dvec3 pivot { hinge.at[ 0 ], hinge.at[ 1 ], hinge.at[ 2 ] };
            if( glm::length( pivot - anchor_point_of( first->position.data() ) ) > 1e-3 ) { continue; }
            straight = anchor_hinge_link( result, hinge.group, pivot );
        }
        if( false == straight.empty() ) {
            first = std::ranges::find_if( result.parts, [ this ]( catenary::tensioner_placement const &Part ) { return Part.role == prefix + wire + ".2"; } );
            if( first == result.parts.end() ) { return; }
        }
        glm::dvec3 const start { first->position[ 0 ], first->position[ 1 ], first->position[ 2 ] };
        glm::dvec3 end { 0.0 };
        for( auto const *point : points ) { end = end + glm::dvec3 { point[ 0 ], point[ 1 ], point[ 2 ] }; }
        end = end * ( 1.0 / static_cast<double>( points.size() ) );
        if( glm::length( end - start ) < 1e-3 ) { return; }
        anchor_hinge_turn const plumb { start, anchor_turn_down( end - start, glm::dvec3 { 0.0, 0.0, -1.0 } ) };
        for( auto &part : result.parts ) {
            if( part.role != straight && member( part.role ) ) { plumb.part( part ); }
        }
        for( auto *point : points ) { plumb.point( point ); }
    }
};

// lina kotwienia środkowego łańcucha rozebranego (Jan 2026-11-24), współrzędne scenerii (Y w górę). Została: lina przypięta tylko
// na sąsiednim słupie zwisa z urządzenia pionowo i reszta długości leży na ziemi w stronę słupa środkowego; ucięta: krótka
// końcówka zwisa z urządzenia; rozkradzione i w budowie - bez liny
struct middle_wreck_input {
    anchor_wreck wreck { anchor_wreck::none };
    glm::dvec3 end;         // koniec liny na urządzeniu (sąsiedni słup)
    glm::dvec3 clamp;       // gdzie była zaciśnięta na linie nośnej
    double ground { 0.0 };  // grunt pod urządzeniem
    std::string key;
    // grunt co kMiddleGroundStep od słupa sąsiada (wpis middle_ground, już w scenerii); pusty - wszędzie jak pod urządzeniem
    std::vector<double> profile;
};

// grunt pod liną w odległości Along (w poziomie od urządzenia): liniowo między próbkami, za ostatnią jak ostatnia
double
middle_ground_at( middle_wreck_input const &Input, double const Along ) {
    auto const &profile { Input.profile };
    if( profile.empty() ) { return Input.ground; }
    auto const at { std::max( 0.0, Along ) / catenary::kMiddleGroundStep };
    auto const k { static_cast<std::size_t>( at ) };
    if( k + 1 >= profile.size() ) { return profile.back(); }
    return std::lerp( profile[ k ], profile[ k + 1 ], at - static_cast<double>( k ) );
}

void
middle_wreck_rope( middle_wreck_input const &Input, std::vector<catenary::solid_vertex> &Solid ) {
    double const radius { 0.0045 };   // lina 9831-5 jak w assemble_middle
    auto const &end { Input.end };
    std::vector<glm::dvec3> points;
    if( Input.wreck == anchor_wreck::cut ) {
        auto const length { 0.25 + 0.45 * dismantle_random( Input.key, 9 ) };
        for( int k = 0; k <= 4; ++k ) { points.push_back( end - glm::dvec3 { 0.0, length * k / 4.0, 0.0 } ); }
        add_tube( Solid, points, radius );
        return;
    }
    if( Input.wreck != anchor_wreck::intact ) { return; }
    glm::dvec3 way { Input.clamp.x - end.x, 0.0, Input.clamp.z - end.z };
    auto const along { glm::length( way ) };
    if( along < 0.5 || end.y <= Input.ground + 0.1 ) { return; }
    way = way / along;
    auto const drop { end.y - Input.ground };
    // pion do ziemi, łuk ok. 0,4 m przy ziemi, dalej po ziemi; całość tyle, ile lina miała do zacisku
    auto const bend { std::min( 0.4, 0.5 * drop ) };
    for( int k = 0; k <= 4; ++k ) { points.push_back( end - glm::dvec3 { 0.0, ( drop - bend ) * k / 4.0, 0.0 } ); }
    for( int k = 1; k <= 4; ++k ) {
        auto const a { 0.5 * std::numbers::pi * k / 4.0 };
        points.push_back( glm::dvec3 { end.x, Input.ground + bend, end.z } + way * ( bend * ( 1.0 - std::cos( a ) ) ) - glm::dvec3 { 0.0, bend * std::sin( a ), 0.0 } );
    }
    auto const lying { std::max( 0.0, along - drop - bend ) };
    auto const start { points.back() };
    // leży nie całkiem prosto: lekkie fale w poprzek (ZAŁOŻENIE na oko)
    glm::dvec3 const across { -way.z, 0.0, way.x };
    int const steps { std::max( 2, static_cast<int>( lying / 2.0 ) ) };
    auto const phase { dismantle_random( Input.key, 10 ) * 2.0 * std::numbers::pi };
    // po ziemi: wysokość gruntu z próbek wpisu middle_ground (bez nich jak pod urządzeniem)
    for( int k = 1; k <= steps; ++k ) {
        auto const t { lying * k / steps };
        auto const rise { middle_ground_at( Input, bend + t ) - Input.ground };
        points.push_back( start + way * t + across * ( 0.3 * std::sin( phase + t / 3.0 ) * std::min( 1.0, t / 3.0 ) ) + glm::dvec3 { 0.0, rise, 0.0 } );
    }
    add_tube( Solid, points, radius );
}

// rozkradzione / nic / w budowie: części, których nie ma
void
anchor_strip( catenary::tensioner_result &Result, anchor_wreck const Wreck ) {
    std::erase_if( Result.parts, [ Wreck ]( catenary::tensioner_placement const &Part ) {
        auto const base { anchor_role_base( Part.role ) };
        if( Wreck == anchor_wreck::gone ) { return true; }
        if( Wreck == anchor_wreck::looted ) { return false == role_starts( base, "bracket_" ); }
        return anchor_stack_part( base ) || anchor_wire_part( base );
    } );
}

// lina urządzenia w budowie: bez ciężarów zwisa z rolki pół metra (ZAŁOŻENIE)
void
anchor_rope_unloaded( std::vector<std::vector<double>> &Rope ) {
    if( Rope.size() < 2 || Rope.back().size() < 3 || Rope[ Rope.size() - 2 ].size() < 3 ) { return; }
    auto const &before { Rope[ Rope.size() - 2 ] };
    glm::dvec3 const from { before[ 0 ], before[ 1 ], before[ 2 ] };
    glm::dvec3 const to { Rope.back()[ 0 ], Rope.back()[ 1 ], Rope.back()[ 2 ] };
    auto const span { glm::length( to - from ) };
    if( span <= 0.5 ) { return; }
    auto const end { from + ( to - from ) * ( 0.5 / span ) };
    Rope.back() = { end.x, end.y, end.z };
}

// zmienia złożone urządzenie wg stanu rozbiórki; zwraca bryły końcówek drutów (układ urządzenia)
struct anchor_wreck_input {
    anchor_wreck wreck { anchor_wreck::none };
    bool messenger_only { false };  // łańcuch z samą liną nośną: lina naciągnięta, urządzenie nie zwisa
    int weights { 0 };
    double ground { -0.5 };
    std::string key;
    anchor_wire_sizes sizes;
    double lift { 0.0 };
};

void
anchor_apply_wreck( anchor_wreck_input const &Wreck, catenary::tensioner_input const &Input, catenary::tensioner_result &Result, std::vector<catenary::tensioner_vertex> &Stubs ) {
    // druty ucięte: bez naciągu urządzenie zwisa z przegubu przy słupie (Jan 2026-11-25); użytkownik 2026-11-28: nie pionowo, 80-85
    // stopni od poziomu w stronę przęsła (losowo na kotwieniu), urządzenie wyprostowane (tensioner_input::slack)
    // Jan 2026-12-03: dźwignia lekko skręcona i przekrzywiona (losowo), łańcuchy z izolatorami pionowo ze swoich zaczepów
    // sama lina nośna (Jan 2026-12-06): urządzenie w budowie naciągnięte liną - w jej kierunku, nie zwisa
    if( Wreck.wreck == anchor_wreck::intact || Wreck.wreck == anchor_wreck::cut || ( Wreck.wreck == anchor_wreck::construction && false == Wreck.messenger_only ) ) {
        std::array<double, 2> const skew { 24.0 * ( dismantle_random( Wreck.key, 13 ) - 0.5 ), 12.0 * ( dismantle_random( Wreck.key, 14 ) - 0.5 ) };
        anchor_hang( Result, 80.0 + 5.0 * dismantle_random( Wreck.key, 12 ), skew );
        for( auto const *prefix : { "", "contact_device." } ) {
            for( auto const *wire : { "messenger", "messenger2", "contact" } ) { anchor_plumb_chain { Result, prefix, wire }.apply(); }
        }
    }
    switch( Wreck.wreck ) {
    case anchor_wreck::intact:
        anchor_wire_stubs( wire_stubs_input { Result, Input, Wreck.sizes, Wreck.key, true }, Stubs );
        break;
    case anchor_wreck::cut: {
        fallen_stack { Result, Result.rope, "", Wreck.ground, Wreck.weights >= 1, Wreck.key, Wreck.lift }.apply();
        fallen_stack { Result, Result.rope2, "contact_device.", Wreck.ground, Wreck.weights >= 1, Wreck.key + "/2", Wreck.lift }.apply();
        if( Wreck.weights == 2 ) {
            // rozsypane, a stal poszła na złom (Jan 2026-11-25): zostają ciężary i uchwyty przykręcone do słupa, bez liny i drutów
            std::erase_if( Result.parts, []( catenary::tensioner_placement const &Part ) {
                auto const base { anchor_role_base( Part.role ) };
                return false == role_starts( base, "bracket_" ) && false == role_starts( base, "weight." ); } );
            Result.rope.clear();
            Result.rope2.clear();
            break;
        }
        anchor_wire_stubs( wire_stubs_input { Result, Input, Wreck.sizes, Wreck.key, true }, Stubs );
        break;
    }
    case anchor_wreck::looted:
    case anchor_wreck::gone:
        anchor_strip( Result, Wreck.wreck );
        Result.rope.clear();
        Result.rope2.clear();
        break;
    case anchor_wreck::construction:
        anchor_strip( Result, Wreck.wreck );
        anchor_rope_unloaded( Result.rope );
        anchor_rope_unloaded( Result.rope2 );
        break;
    default:
        break;
    }
}

} // namespace

// tekstura części na dźwigarze nad zwisem podwieszenia Index (uchwyty 4590 kotwień 0416 / 0463): jak słupa zwisu - dawny wpis z teksturą
// bramki w `skin`, potem bramka, na której wisi; bez nich z modelu
std::string
drop_beam_skin( std::size_t const Index ) {
    auto const *catalog { cantilevers() };
    if( Index >= Suspensions.size() || catalog == nullptr ) { return "none"; }
    auto const &suspension { Suspensions[ Index ] };
    if( false == suspension.data.skin.empty() && suspension.data.skin.compare( 0, 19, "siec_trakcyjna/siec" ) != 0 ) { return suspension.data.skin; }
    auto const *pole { catalog->pole( suspension.data.pole_type ) };
    if( auto const *gantry { pole != nullptr ? drop_gantry( suspension.data, *pole ) : nullptr }; gantry != nullptr && false == gantry->data.skin.empty() ) { return gantry->data.skin; }
    return "none";
}

// uchwyt 4590 bez ucha (Jan 2026-12-05: 4590-03) - na rozkradzionej sieci zostaje sam uchwyt (ZAŁOŻENIE: ucha i szakle zabrane)
std::string const kBeamClampBare { "4590-03" };

// punkt układu urządzenia (X od słupa w stronę drutów, Y w lewo, Z w górę) w scenerii; na przechylonym słupie obrócony z nim
struct device_frame {
    glm::dvec3 origin { 0.0 };
    double heading { 0.0 };
    glm::dvec3 base { 0.0 };                // zero i osie układu w scenerii
    std::array<glm::dvec3, 3> axes {};
    bool tilted { false };
    glm::dvec3 foot { 0.0 };                // podstawa przechylonego słupa
    std::array<std::array<double, 3>, 3> tilt { { { 1.0, 0.0, 0.0 }, { 0.0, 1.0, 0.0 }, { 0.0, 0.0, 1.0 } } };
};

glm::dvec3
turned_by( std::array<std::array<double, 3>, 3> const &M, glm::dvec3 const &V ) {
    return glm::dvec3 { M[ 0 ][ 0 ] * V.x + M[ 0 ][ 1 ] * V.y + M[ 0 ][ 2 ] * V.z, M[ 1 ][ 0 ] * V.x + M[ 1 ][ 1 ] * V.y + M[ 1 ][ 2 ] * V.z, M[ 2 ][ 0 ] * V.x + M[ 2 ][ 1 ] * V.y + M[ 2 ][ 2 ] * V.z };
}

glm::dvec3
device_point( device_frame const &Frame, std::array<double, 3> const &Point ) {
    catenary::cantilever_placement placement;
    std::ranges::copy( Point, placement.position.begin() );
    auto const part { catenary::cantilever_to_scene( placement, Frame.heading ) };
    glm::dvec3 const at { Frame.origin.x + part.offset[ 0 ], Frame.origin.y + part.offset[ 1 ], Frame.origin.z + part.offset[ 2 ] };
    return Frame.tilted ? Frame.foot + turned_by( Frame.tilt, at - Frame.foot ) : at;
}

// zero i osie układu urządzenia w scenerii
void
set_device_axes( device_frame &Frame ) {
    Frame.base = device_point( Frame, { 0.0, 0.0, 0.0 } );
    for( std::size_t a = 0; a < 3; ++a ) {
        std::array<double, 3> unit { 0.0, 0.0, 0.0 };
        unit[ a ] = 1.0;
        Frame.axes[ a ] = device_point( Frame, unit ) - Frame.base;
    }
}

device_frame
device_frame_at( glm::dvec3 const &Origin, double const Heading ) {
    device_frame frame;
    frame.origin = Origin;
    frame.heading = Heading;
    set_device_axes( frame );
    return frame;
}

// punkt sceny -> układ urządzenia (prostokątny)
std::array<double, 3>
to_device( device_frame const &Frame, glm::dvec3 const &Point ) {
    auto const d { Point - Frame.base };
    return { glm::dot( d, Frame.axes[ 0 ] ), glm::dot( d, Frame.axes[ 1 ] ), glm::dot( d, Frame.axes[ 2 ] ) };
}

glm::dvec3
vector_of( std::array<double, 3> const &Point ) {
    return vector_of( Point.data() );
}

// the pole an anchor stands on
struct anchor_pole {
    std::string type;
    std::array<double, 3> point { 0.0, 0.0, 0.0 };
    std::array<double, 2> cantilever { 0.0, 0.0 };   // na istniejącym słupie: kierunek jego wysięgnika w planie
    double lean { 0.0 };                    // na istniejącym słupie: jego przechył w stronę toru [rad] (Jan 2026-10-31)
    double lift { 0.0 };                    // słup wyżej / niżej (Jan 2026-12-01)
    bool ongantry { false };                // na nodze bramki
};

// an anchor being assembled (assemble_anchor)
struct anchor_job {
    scene_anchor &anchor;
    catenary::cantilever_catalog const &catalog;
    catenary::tensioner_catalog const &devices;
    catenary::tensioner_device const *device;
    std::string label;
    anchor_wreck wreck;
    int chaindismantled;
    anchor_pole stand {};
    catenary::cantilever_pole liftedpole {};
    catenary::cantilever_pole const *pole { nullptr };  // z katalogu albo liftedpole
    bool beam { false };        // pod dźwigarem bramki
    std::string beamskin {};
    catenary::tensioner_input input {};
    anchor_wire_sizes wiresizes {};
    glm::dvec2 along { 0.0 };   // kierunek drutów w planie
    device_frame frame {};
};

// na istniejącym słupie: typ i punkt z podwieszenia, które go stawia
bool
stand_on_suspension( anchor_job &Job ) {
    auto const &on { Job.anchor.data.on };
    auto &stand { Job.stand };
    auto const index { suspension_named( anchor_pole_file( Job.anchor ), on ) };
    if( index >= Suspensions.size() || false == Suspensions[ index ].data.has_pole ) {
        // słup w innym pliku: przed jego wczytaniem kotwienie czeka bez błędu (składa je od nowa attach_foreign_anchors)
        if( awaits_pole_file( Job.anchor ) ) { return false; }
        auto const &file { Job.anchor.data.file };
        ErrorLog( Job.label + "is on the pole of suspension \"" + on + "\", which isn't in the file or has no pole"
            + ( file.empty() ? std::string() : std::format( " (file \"{}\")", file ) ) );
        return false;
    }
    auto const &owner { Suspensions[ index ].data };
    stand.type = owner.pole_type;
    std::ranges::copy( owner.pole, stand.point.begin() );
    // płaszczyzna wysięgnika tego słupa (od słupa do drutu): oś słupa wzdłuż toru jest do niej prostopadła
    if( owner.has_at ) {
        stand.cantilever[ 0 ] = owner.at[ 0 ] - stand.point[ 0 ];
        stand.cantilever[ 1 ] = owner.at[ 2 ] - stand.point[ 2 ];
    }
    // przechył słupa: jak w solve_cantilever_on_pole (bez parasoli, słupów dzielonych i słupów bramek)
    if( auto const *ownerpole { Job.catalog.pole( owner.pole_type ) }; owner.lean != 0.0 && pole_group( index ).size() <= 1 && ownerpole != nullptr && false == ownerpole->gantry ) {
        stand.lean = owner.lean * std::numbers::pi / 180.0;
    }
    stand.lift = pole_owner( Suspensions[ index ] ).pole_lift;
    return true;
}

// na nodze bramki: typ i punkt jej słupa, płaszczyzna jak wysięgnika na nim - wzdłuż dźwigara (Jan 2026-10-31; karta 0455 wyk. 4/5)
bool
stand_on_gantry( anchor_job &Job ) {
    auto const &anchor { Job.anchor };
    auto const &data { anchor.data };
    auto &stand { Job.stand };
    auto const polefile { anchor_pole_file( anchor ) };
    auto const found { std::ranges::find_if( Gantries, [ &polefile, &data ]( scene_gantry const &Gantry ) {
        return false == Gantry.removed && Gantry.file == polefile && Gantry.data.name == data.gantry; } ) };
    if( found == Gantries.end() || found->data.masts[ data.mast ].empty() ) {
        // bramka w innym pliku: jak słup w innym pliku
        if( awaits_pole_file( anchor ) ) { return false; }
        ErrorLog( std::format( "{}is on mast {} of gantry \"{}\", which isn't in the file or has no such mast", Job.label, data.mast + 1, data.gantry ) );
        return false;
    }
    stand.ongantry = true;
    stand.type = found->data.masts[ data.mast ];
    std::ranges::copy( found->data.points[ data.mast ], stand.point.begin() );
    auto const &other { found->data.points[ 1 - data.mast ] };
    stand.cantilever[ 0 ] = other[ 0 ] - stand.point[ 0 ];
    stand.cantilever[ 1 ] = other[ 2 ] - stand.point[ 2 ];
    return true;
}

bool
stand_anchor( anchor_job &Job ) {
    if( auto const &data { Job.anchor.data }; false == data.on.empty() ) {
        if( false == stand_on_suspension( Job ) ) { return false; }
    }
    else if( false == data.gantry.empty() ) {
        if( false == stand_on_gantry( Job ) ) { return false; }
    }
    else {
        Job.stand.type = data.pole_type;
        std::ranges::copy( data.pole, Job.stand.point.begin() );
        Job.stand.lift = data.pole_lift;
    }
    Job.pole = entry_pole( Job.catalog, Job.stand.type, Job.stand.lift, Job.liftedpole );
    if( Job.pole == nullptr ) { ErrorLog( Job.label + "uses pole \"" + Job.stand.type + "\" which isn't in the supports catalogue" ); return false; }
    return true;
}

// kotwienie stałe na zwisie bramki (karta 43-0463, Jan 2026-12-05): pod dźwigarem uchwyt 4590 (zero w spodzie dźwigara - punkt
// słupa zwisu), oba łańcuchy z jego ucha; bez modelu uchwytu - ucho z urządzenia
void
hang_under_beam( anchor_job &Job ) {
    auto const &data { Job.anchor.data };
    Job.beam = Job.device->fixed && false == data.on.empty() && false == Job.pole->drop.empty();
    if( false == Job.beam ) { return; }
    Job.beamskin = drop_beam_skin( suspension_named( anchor_pole_file( Job.anchor ), data.on ) );
    Job.input.beam = true;
    glm::dvec3 eye { 0.0 };
    if( CatenaryFittings.point != nullptr && CatenaryFittings.point( Job.catalog.models() + Job.device->beam.clamp + ".t3d", "eye", eye ) && std::abs( eye.z ) > 1e-3 ) {
        Job.input.beam_reach = std::abs( eye.z );
    }
}

// łańcuch kończy się na tym kotwieniu; Start - na jego początku
bool
chain_ends_at( scene_chain const &Chain, scene_anchor const &Anchor, bool &Start ) {
    return false == Chain.removed && Chain.file == Anchor.file && false == Anchor.data.name.empty() && anchors_chain( Chain.data, Anchor.data.name, &Start );
}

// typ sieci: łańcucha, który się na tym kotwieniu kończy (zmiana typu w łańcuchu zmienia kotwienie), inaczej z wpisu; one pair of its
// wires, when only that reaches the anchoring
std::string
anchor_network( scene_anchor const &Anchor ) {
    bool start { false };
    auto const found { std::ranges::find_if( Chains, [ &Anchor, &start ]( scene_chain const &Chain ) {
        return false == Chain.data.type.empty() && chain_ends_at( Chain, Anchor, start ); } ) };
    if( found == Chains.end() ) { return Anchor.data.network; }
    return std::ranges::any_of( found->data.pairs, [ start ]( auto const &Pair ) { return Pair.end != start; } ) ? catenary::type_registry::pair_symbol( found->data.type ) : found->data.type;
}

// urządzenie bez danych dla tego typu (np. 0461 dla dwóch lin nośnych, 0403 dla sieci 32): najpierw z tej samej karty
// (nazwa do "-": 0461-2x2, 0403-32), potem dowolne tego samego rodzaju (ciężarowe / stałe); nullptr - nie ma takiego
catenary::tensioner_device const *
device_for_network( catenary::tensioner_catalog const &Devices, catenary::tensioner_device const &Device, std::string_view const Name, int const Type ) {
    auto const card { Name.substr( 0, Name.find( '-' ) ) };
    catenary::tensioner_device const *kind { nullptr };
    for( auto const &other : Devices.devices() ) {
        if( other.fixed != Device.fixed || other.split.only != Device.split.only || other.type( Type ) == nullptr ) { continue; }
        if( std::string_view( other.name ).substr( 0, other.name.find( '-' ) ) == card ) { return &other; }
        if( kind == nullptr ) { kind = &other; }
    }
    return kind;
}

void
anchor_network_input( anchor_job &Job ) {
    std::string const network { anchor_network( Job.anchor ) };
    if( network.empty() ) { return; }
    auto const *type { catenary::types().find( network ) };
    if( type == nullptr ) { ErrorLog( Job.label + "uses network type \"" + network + "\" which has no file" ); return; }
    auto &input { Job.input };
    auto const &net { type->type };
    input.type = Job.devices.code_for( net.symbol, net.code );
    input.contacts = net.contact_count;
    input.messengers = net.messenger_count;
    input.messenger_stack = net.messenger_stack;
    // sztywności i ciężar sieci do skracania przy brakujących ciężarach (przekrój i moduł z traction_tables.txt)
    input.messenger_stiffness = net.messenger_count * type->messenger_wire.area * type->messenger_wire.modulus * 0.1;
    input.contact_stiffness = net.contact_count * type->contact_wire.area * type->contact_wire.modulus * 0.1;
    input.load = ( net.messenger_count * net.messenger_mass + net.contact_count * net.contact_mass ) * input.weight_of_kilogram;
    if( type->messenger_wire.diameter > 0.0 ) { Job.wiresizes.messenger = 0.5 * type->messenger_wire.diameter; }
    if( type->contact_wire.diameter > 0.0 ) { Job.wiresizes.contact = 0.5 * type->contact_wire.diameter; }
    if( Job.device->type( input.type ) != nullptr ) { return; }
    if( auto const *other { device_for_network( Job.devices, *Job.device, Job.anchor.data.device, input.type ) }; other != nullptr ) { Job.device = other; }
    // nikt nie ma danych dla tej sieci (brak wpisu "network ... as"): pierwsze dane urządzenia, żeby kotwienie stało
    auto const &device { *Job.device };
    if( device.type( input.type ) == nullptr && false == device.types.empty() ) {
        WriteLog( std::format( "{}network type \"{}\" has no data in the anchor devices; device {} uses the data of network type {}", Job.label, network, device.name, device.types.front().code ).c_str() );
        input.type = device.types.front().code;
    }
}

// wysokość rolek: z wpisu, inaczej z tablicy urządzenia; z przesunięciem urządzenia z wpisu
double
roller_height( anchor_job const &Job ) {
    auto const &data { Job.anchor.data };
    if( data.height > 0.0 ) { return data.height + data.shift; }
    auto const *table { Job.devices.table( Job.device->table ) };
    return ( table != nullptr ? table->height : 6.7 ) + data.shift;
}

void
anchor_entry_input( anchor_job &Job ) {
    auto const &data { Job.anchor.data };
    auto &input { Job.input };
    auto const *pole { Job.pole };
    input.temperature = Global.AirTemperature;
    input.distance = data.distance;
    input.elongation = data.elongation;
    input.missing = data.missing;
    input.ground = data.ground;
    input.height = data.height;
    input.rope_height = data.rope_height;
    input.shift = data.shift;
    // uchwyty do słupa: tył po drugiej stronie słupa; zero urządzenia na czole przy wysokości rolek, słup zbieżny
    input.pole = Job.stand.type;
    // słup z szerokością wzdłuż toru (161x): urządzenie i uchwyty na ścianach wzdłuż drutów, śruby przez szerokość
    input.depth = [ pole, rollers = roller_height( Job ) ]( double const Height ) { return pole->width > 0.0 ? pole->width : 0.5 * pole->depth( rollers ) + 0.5 * pole->depth( Height ); };
    if( Job.stand.ongantry ) {
        // noga bramki z dwóch ceowników: uchwyty 4520-4/-5 chwytają jeden ceownik (Jan 2026-10-31), jego półkę (śruby 0,107 / 0,127); ZAŁOŻENIE: półka
        // 75 mm (C160-200, wyk. 4), 85 mm (C240, wyk. 5)
        // wymiar ceownika (wysokość) z danych masztu - słup bramki w katalogu słupów nie ma szerokości
        auto const *mast { Job.catalog.mast( Job.stand.type ) };
        auto const channel { mast != nullptr ? mast->width : pole->width };
        auto const flange { channel >= 0.235 ? 0.085 : 0.075 };
        input.depth = [ flange ]( double ) { return flange; };
    }
    input.color = data.color;
    input.top_color = data.top_color;
}

// łańcuch z kotwieniem środkowym: odległość od niego do kotwienia w Pole liczona wzdłuż łańcucha (podwieszenia aż do słupa
// kotwienia); false - nie ma go albo któreś podwieszenie nie ma punktu
bool
distance_from_middle( scene_chain const &Chain, bool const Start, std::array<double, 3> const &Pole, double &Distance ) {
    auto const &names { Chain.data.suspensions };
    if( Chain.data.middle.empty() ) { return false; }
    auto const middle { std::ranges::find( names, Chain.data.middle ) };
    if( middle == names.end() ) { return false; }
    // od podwieszenia środkowego do końca łańcucha po stronie kotwienia
    std::vector<std::string> way { Start ? names.begin() : middle, Start ? middle + 1 : names.end() };
    if( Start ) { std::ranges::reverse( way ); }
    double along { 0.0 };
    std::array<double, 2> previous {};
    for( std::size_t k = 0; k < way.size(); ++k ) {
        auto const index { suspension_named( Chain.file, way[ k ] ) };
        if( index >= Suspensions.size() || false == Suspensions[ index ].data.has_at ) { return false; }
        auto const &at { Suspensions[ index ].data.at };
        if( k > 0 ) { along += std::hypot( at[ 0 ] - previous[ 0 ], at[ 2 ] - previous[ 1 ] ); }
        previous = { at[ 0 ], at[ 2 ] };
    }
    Distance = along + std::hypot( Pole[ 0 ] - previous[ 0 ], Pole[ 2 ] - previous[ 1 ] );
    return true;
}

// średnia rozpiętość przęseł łańcucha między podwieszeniami; false - nie ma takich
bool
mean_span( scene_chain const &Chain, double &Span ) {
    double total { 0.0 };
    int spans { 0 };
    std::array<double, 2> previous {};
    bool has { false };
    for( auto const &name : Chain.data.suspensions ) {
        auto const index { suspension_named( Chain.file, name ) };
        if( index >= Suspensions.size() || false == Suspensions[ index ].data.has_at ) { has = false; continue; }
        auto const &at { Suspensions[ index ].data.at };
        if( has ) { total += std::hypot( at[ 0 ] - previous[ 0 ], at[ 2 ] - previous[ 1 ] ); ++spans; }
        previous = { at[ 0 ], at[ 2 ] };
        has = true;
    }
    if( spans == 0 ) { return false; }
    Span = total / spans;
    return true;
}

// stare złożenie: łańcuch z tym kotwieniem ma druty zaśniedziałe (stan 1); średnia rozpiętość jego przęseł między podwieszeniami
void
anchor_chain_input( anchor_job &Job ) {
    auto const &anchor { Job.anchor };
    auto const &data { anchor.data };
    auto &input { Job.input };
    for( auto const &chain : Chains ) {
        bool start { false };
        if( false == chain_ends_at( chain, anchor, start ) ) { continue; }
        input.old_fittings = ( chain.data.state == 1 );
        if( double distance { 0.0 }; distance_from_middle( chain, start, Job.stand.point, distance ) ) { input.distance = distance; }
        if( double span { 0.0 }; mean_span( chain, span ) ) { input.span = span; }
    }
    // izolatory: rolkowe ESN-2025 z wyboru, a bez wyboru przy drutach zaśniedziałych (jak uchwyty 5110)
    if( data.insulators.empty() ) {
        input.old_contact = input.old_fittings;
        input.old_messenger = input.old_fittings;
    }
    else {
        input.old_messenger = ( data.insulators == "old" || data.insulators == "messenger" );
        input.old_contact = ( data.insulators == "old" || data.insulators == "contact" );
    }
    input.old_guide = data.old_guide;
    input.safety_up = data.safety_up;
    input.two_arms_messenger = ( data.limiter == "messenger" || data.limiter == "both" );
    input.two_arms_contact = ( data.limiter == "contact" || data.limiter == "both" );
}

// czoło: kotwienie ciągnie wzdłuż toru, więc słup kratowy z szerokością wzdłuż toru ma czoło w połowie szerokości
double
anchor_face( anchor_job const &Job ) {
    if( Job.beam ) { return 0.0; }
    // noga bramki: dwa ceowniki rozstawione wzdłuż toru o "length" z masztu (wzdłuż dźwigara noga ma 2 x offset); uchwyty na zewnętrznej
    // ścianie ceownika bliższego kotwionemu przęsłu, nie w osi kratownicy (Jan 2026-11-01)
    if( Job.stand.ongantry ) {
        if( auto const *mast { Job.catalog.mast( Job.stand.type ) }; mast != nullptr && mast->length > 0.0 ) { return 0.5 * mast->length; }
    }
    return Job.pole->width > 0.0 ? 0.5 * Job.pole->width : 0.5 * Job.pole->depth( roller_height( Job ) );
}

// przechylony słup: urządzenie obraca się z nim wokół jego podstawy (oś wzdłuż toru), góra w stronę wysięgnika
// macierz obrotu wierszami (Rodrigues wokół osi u przez podstawę słupa)
void
tilt_device_frame( device_frame &Frame, anchor_pole const &Stand ) {
    if( Stand.lean == 0.0 ) { return; }
    auto const &cantilever { Stand.cantilever };
    auto const reach { std::hypot( cantilever[ 0 ], cantilever[ 1 ] ) };
    std::array<double, 3> const u { cantilever[ 1 ] / reach, 0.0, -cantilever[ 0 ] / reach };   // u x góra = kierunek wysięgnika
    auto const c { std::cos( Stand.lean ) };
    auto const s { std::sin( Stand.lean ) };
    std::array<std::array<double, 3>, 3> const cross { { { 0.0, -u[ 2 ], u[ 1 ] }, { u[ 2 ], 0.0, -u[ 0 ] }, { -u[ 1 ], u[ 0 ], 0.0 } } };
    for( std::size_t i = 0; i < 3; ++i ) {
        for( std::size_t j = 0; j < 3; ++j ) { Frame.tilt[ i ][ j ] = ( i == j ? c : 0.0 ) + s * cross[ i ][ j ] + ( 1.0 - c ) * u[ i ] * u[ j ]; }
    }
    Frame.tilted = true;
}

// kierunek drutów w planie; zero urządzenia na czole słupa. false - punkt "toward" za blisko
bool
anchor_frame( anchor_job &Job ) {
    auto const &toward { Job.anchor.data.toward };
    auto const &cantilever { Job.stand.cantilever };
    auto const axis { vector_of( Job.stand.point ) };
    auto dx { toward[ 0 ] - axis.x };
    auto dz { toward[ 2 ] - axis.z };
    auto const distance { std::sqrt( dx * dx + dz * dz ) };
    if( distance < 1.0 ) { ErrorLog( Job.label + "has its \"toward\" point less than 1 m from the pole" ); return false; }
    dx /= distance;
    dz /= distance;
    auto const face { anchor_face( Job ) };
    // oś słupa wzdłuż toru (w stronę kotwionego przęsła): własny słup kotwowy stoi w linii drutów; istniejący - prostopadle
    // do swojego wysięgnika. Uchwyty, prowadnica i stos są przy słupie, urządzenie od przegubu ciągnie do drutów
    auto ax { dx };
    auto az { dz };
    if( auto const reach { std::hypot( cantilever[ 0 ], cantilever[ 1 ] ) }; reach > 0.1 ) {
        ax = -cantilever[ 1 ] / reach;
        az = cantilever[ 0 ] / reach;
        if( ax * dx + az * dz < 0.0 ) { ax = -ax; az = -az; }
    }
    glm::dvec3 const origin { axis.x + ax * face, axis.y, axis.z + az * face };
    // urządzenie od czoła w stronę ostatniego podwieszenia
    auto const ex { toward[ 0 ] - origin.x };
    auto const ez { toward[ 2 ] - origin.z };
    if( auto const reach { std::hypot( ex, ez ) }; reach > 0.5 ) { dx = ex / reach; dz = ez / reach; }
    Job.along = { dx, dz };
    auto &frame { Job.frame };
    frame.origin = origin;
    frame.heading = std::atan2( dz, -dx );
    frame.foot = axis;
    tilt_device_frame( frame, Job.stand );
    set_device_axes( frame );
    // oś słupa w układzie urządzenia
    glm::dvec3 const structure { ax, 0.0, az };
    Job.input.structure_angle = Job.beam ? 0.0 : std::atan2( glm::dot( structure, frame.axes[ 1 ] ), glm::dot( structure, frame.axes[ 0 ] ) );
    return true;
}

// łańcuchy do drutów wycelowane w ostatnie podwieszenie przed kotwieniem (przewody podchodzą pod kątem)
void
aim_anchor( anchor_job &Job ) {
    auto const &anchor { Job.anchor };
    bool start { false };
    auto const found { std::ranges::find_if( Chains, [ &anchor, &start ]( scene_chain const &Chain ) {
        start = false;
        return false == Chain.data.suspensions.empty() && chain_ends_at( Chain, anchor, start ); } ) };
    if( found == Chains.end() ) { return; }
    auto const &names { found->data.suspensions };
    // lina kotwiona na słupie wysięgnika samych przewodów: idzie do niego od podwieszenia przed nim
    auto const early { anchor.data.name == ( start ? found->data.anchor_start : found->data.anchor_end ) && messenger_ends_early( *found, start ? 0 : 1 ) };
    std::size_t const skipped { early ? 1u : 0u };
    auto const index { suspension_named( anchor.file, names[ start ? skipped : names.size() - 1 - skipped ] ) };
    if( index >= Suspensions.size() || false == Suspensions[ index ].data.has_at ) { return; }
    auto const &neighbour { Suspensions[ index ].data };
    std::array<double, 3> rope;
    rope_of( neighbour, rope.data() );
    Job.input.contact_target = to_device( Job.frame, vector_of( neighbour.at ) );
    Job.input.messenger_target = to_device( Job.frame, vector_of( rope ) );
    Job.input.aimed = true;
}

// the device solved, a dismantled one changed the way its state says; Stubs - the ends of cut wires
bool
solve_anchor( anchor_job &Job, std::vector<catenary::tensioner_vertex> &Stubs ) {
    using enum anchor_wreck;
    auto const &data { Job.anchor.data };
    auto &input { Job.input };
    auto &result { Job.anchor.result };
    auto const wreck { Job.wreck };
    // bez naciągu drutów (całe, ucięte, w budowie): urządzenie zwisa wyprostowane (2026-11-28)
    input.slack = ( wreck == intact || wreck == cut || ( wreck == construction && Job.chaindismantled != 5 ) );
    input.messenger_only = ( Job.chaindismantled == 5 );
    if( false == catenary::solve_tensioner( Job.devices, *Job.device, input, result ) ) {
        for( auto const &warning : result.warnings ) { ErrorLog( Job.label + "can't be assembled: " + warning ); }
        return false;
    }
    for( auto const &warning : result.warnings ) {
        if( loading().notes.insert( warning ).second ) { WriteLog( ( "Catenary: " + warning + " (first seen in anchor \"" + data.name + "\")" ).c_str() ); }
    }
    // rozebrana sieć: końce drutów do końcówek zapamiętane przed zmianami (przęsło do kotwienia ich nie używa - nie ma drutów)
    if( wreck != none ) {
        anchor_apply_wreck( anchor_wreck_input { wreck, Job.chaindismantled == 5, data.dismantled_weights, input.ground, anchor_wreck_key( data ), Job.wiresizes, data.dismantled_lift }, input, result, Stubs );
    }
    return true;
}

// lina: ucha jako części, reszta jedną bryłą proceduralną (bez łączeń na łukach rolek), przeliczoną na scenerię;
// rysuje ją z bliska przęsło dochodzące do kotwienia (rebuild_span)
void
draw_anchor_rope( anchor_job const &Job, std::vector<catenary::tensioner_vertex> const &Stubs ) {
    auto &Anchor { Job.anchor };
    auto &result { Anchor.result };
    auto const *device { Job.device };
    std::vector<catenary::tensioner_vertex> tube;
    // rozebrana sieć: lina bez uch i przekładki (Jan 2026-11-25)
    catenary::rope_ends ends;
    if( Job.wreck == anchor_wreck::none ) { ends = { device->rope.eye, device->rope.eye_length, device->rope.spacer, device->rope.spacer_length }; }
    catenary::tensioner_rope_solid( result, 0.5 * device->rope.diameter, 8, ends, tube );
    // kotwienie rozdzielone: druga lina (urządzenie przewodów), z uchami
    if( false == result.rope2.empty() ) {
        catenary::tensioner_result second;
        second.rope = result.rope2;
        catenary::tensioner_rope_solid( second, 0.5 * device->rope.diameter, 8, ends, tube );
        for( auto part : second.parts ) { part.role = "contact_device." + part.role; result.parts.push_back( part ); }
    }
    tube.insert( tube.end(), Stubs.begin(), Stubs.end() );
    // przeliczenie na scenerię może odbijać (zamiana osi): wtedy odwrócić kolejność wierzchołków trójkątów
    auto const &axisx { Job.frame.axes[ 0 ] };
    auto const &axisy { Job.frame.axes[ 1 ] };
    auto const &axisz { Job.frame.axes[ 2 ] };
    auto const mirrored { axisx.x * ( axisy.y * axisz.z - axisy.z * axisz.y ) + axisx.y * ( axisy.z * axisz.x - axisy.x * axisz.z ) + axisx.z * ( axisy.x * axisz.y - axisy.y * axisz.x ) < 0.0 };
    Anchor.rope.clear();
    Anchor.rope.reserve( tube.size() );
    for( std::size_t k = 0; k < tube.size(); ++k ) {
        auto const &item { tube[ mirrored ? ( k - k % 3 ) + ( 2 - k % 3 ) : k ] };
        auto const at { device_point( Job.frame, item.position ) };
        catenary::solid_vertex vertex;
        vertex.position = catenary::vec3 { at.x, at.y, at.z };
        vertex.normal = catenary::vec3 {
            axisx.x * item.normal[ 0 ] + axisy.x * item.normal[ 1 ] + axisz.x * item.normal[ 2 ],
            axisx.y * item.normal[ 0 ] + axisy.y * item.normal[ 1 ] + axisz.y * item.normal[ 2 ],
            axisx.z * item.normal[ 0 ] + axisy.z * item.normal[ 1 ] + axisz.z * item.normal[ 2 ] };
        Anchor.rope.push_back( vertex );
    }
}

template <typename Target_>
void
store_point( glm::dvec3 const &Point, Target_ &Target ) {
    Target[ 0 ] = Point.x;
    Target[ 1 ] = Point.y;
    Target[ 2 ] = Point.z;
}

// where the wires end on the anchor and its outline for the editor
void
keep_anchor_ends( anchor_job const &Job ) {
    auto &Anchor { Job.anchor };
    auto const &result { Anchor.result };
    auto const &frame { Job.frame };
    store_point( device_point( frame, result.messenger_end ), Anchor.messenger );
    // druga lina nośna: koniec na jej uchwycie krańcowym, przęsło do kotwienia dociąga tam dolną linę (dopisek "rope2")
    auto const second { result.messenger2_end[ 0 ] != 0.0 || result.messenger2_end[ 1 ] != 0.0 || result.messenger2_end[ 2 ] != 0.0 };
    Anchor.has_messenger2 = second && Job.input.messengers >= 2;
    if( Anchor.has_messenger2 ) { store_point( device_point( frame, result.messenger2_end ), Anchor.messenger2 ); }
    glm::dvec3 contact { 0.0 };
    for( auto const &end : result.contact_ends ) { contact += device_point( frame, { end[ 0 ], end[ 1 ], end[ 2 ] } ); }
    auto const ends { static_cast<double>( std::max<std::size_t>( 1, result.contact_ends.size() ) ) };
    store_point( contact / ends, Anchor.contact );
    // obrys dla edytora: czoło słupa i rolka ruchoma na wysokości rolek, kolumna ciężarów od wolnego końca liny do spodu
    auto const column { result.rope.empty() ? std::vector<double> { 0.0, 0.0, result.height } : result.rope.back() };
    std::array<std::array<double, 3>, 4> const points { {
        { 0.0, 0.0, result.height },
        { result.b, 0.0, result.height },
        { column[ 0 ], column[ 1 ], column[ 2 ] },
        { column[ 0 ], column[ 1 ], result.s } } };
    for( std::size_t k = 0; k < 4; ++k ) { store_point( device_point( frame, points[ k ] ), Anchor.shape[ k ] ); }
}

// a model of the anchor put in the scenery; Skin empty - the skin of the fittings
void
place_anchor_model( anchor_job const &Job, std::string const &Model, catenary::cantilever_placement const &Placement, double const Heading, glm::dvec3 const &Origin, std::string const &Skin ) {
    auto &Anchor { Job.anchor };
    auto const &data { Anchor.data };
    auto const part { catenary::cantilever_to_scene( Placement, Heading ) };
    auto const entry {
        "node " + text_number( Model == Job.pole->model ? support_range( data.range_max, Model ) : data.range_max, 1 ) + " " + text_number( data.range_min, 1 ) + " none model 0 0 0 0 " + Model + ".t3d " + ( Skin.empty() ? fitting_skin( data.skin ) : Skin )
        + placement_tail( part ) };
    glm::dvec3 const position { Origin.x + part.offset[ 0 ], Origin.y + part.offset[ 1 ], Origin.z + part.offset[ 2 ] };
    if( auto *model { part_model( entry, position ) }; model != nullptr ) {
        catenary_part_detach( model );
        // pył: zero słupa kotwowego (także cudzego - podwieszenia albo bramki, na którym kotwienie stoi); pod dźwigarem - szyna
        // z nóg bramki (punkt zwisu jest w spodzie dźwigara)
        if( Job.beam ) { part_rail_near( model, Anchor.file, position ); }
        else { catenary_part_rail( model, Job.stand.point[ 1 ] ); }
        Anchor.parts.push_back( model );
    }
}

bool anchor_pole_shared_earlier( scene_anchor const &Anchor );

// słup: Y wysięgnika od toru do słupa (słup po tej stronie drutów, po której stoi względem punktu "toward");
// istniejący słup stawia jego podwieszenie
void
put_anchor_pole( anchor_job const &Job ) {
    auto &Anchor { Job.anchor };
    auto const &data { Anchor.data };
    auto const *pole { Job.pole };
    auto const axis { vector_of( Job.stand.point ) };
    double sidex { Job.along.y };
    double sidez { -Job.along.x };
    if( ( axis.x - data.toward[ 0 ] ) * sidex + ( axis.z - data.toward[ 2 ] ) * sidez < 0.0 ) { sidex = -sidex; sidez = -sidez; }
    auto const poleheading { std::atan2( sidex, sidez ) };
    catenary::cantilever_placement placement;
    if( pole->turn != 0.0 ) {
        auto const angle { pole->turn * std::numbers::pi / 180.0 };
        auto const c { std::cos( angle ) };
        auto const s { std::sin( angle ) };
        std::array<double, 9> const turned { c, -s, 0.0, s, c, 0.0, 0.0, 0.0, 1.0 };
        std::ranges::copy( turned, placement.rotation.begin() );
    }
    glm::dvec3 const base { axis.x, axis.y + pole->lift, axis.z };
    // słup dzielony z kotwieniem wcześniejszym: jego model już stoi, tu tylko układ dla odciągów
    auto const shared { anchor_pole_shared_earlier( Anchor ) };
    if( false == shared ) { place_anchor_model( Job, pole->model, placement, poleheading, base, pole->skin.empty() ? std::string( "none" ) : pole->skin ); }
    if( false == shared && false == pole->foundation.empty() ) {
        if( pole->foundation_skin.empty() ) { place_anchor_model( Job, pole->foundation, placement, poleheading, base, "none" ); }
        else {
            place_anchor_model( Job, foundation_variant( pole->foundation, data.foundation_variant, true ), placement, poleheading, base + glm::dvec3 { 0.0, data.foundation_lift, 0.0 },
                   foundation_variant( pole->foundation_skin, data.foundation_skin, false ) );
        }
    }
    if( data.guys.empty() ) { return; }
    // odciągi własnego słupa kotwowego (na cudzym słupie - wpis podwieszenia, które go stawia); rysuje je przęsło do kotwienia, jak linę
    guy_pole frame;     // układ modelu dla odciągów (Jan 2026-12-01)
    frame.pole = pole;
    frame.base = base;
    for( int a = 0; a < 3; ++a ) {
        auto unit { placement };
        for( int row = 0; row < 3; ++row ) { unit.position[ row ] = placement.rotation[ row * 3 + a ]; }
        auto const offset { catenary::cantilever_to_scene( unit, poleheading ).offset };
        frame.axes[ a ] = glm::dvec3 { offset[ 0 ], offset[ 1 ], offset[ 2 ] };
    }
    std::vector<catenary::vec3> lines;
    pole_guys( frame, data.guys, "anchor \"" + data.name + "\": ", loading().notes, Anchor.rope, lines, Anchor.guy_ends );
}

// przechył w układzie urządzenia (osie urządzenia w scenie bez przechyłu), punkt obrotu - podstawa słupa
struct device_tilt {
    std::array<std::array<double, 3>, 3> turn { { { 1.0, 0.0, 0.0 }, { 0.0, 1.0, 0.0 }, { 0.0, 0.0, 1.0 } } };
    glm::dvec3 pivot { 0.0 };
};

device_tilt
tilt_in_device( device_frame const &Frame ) {
    device_tilt tilt;
    if( false == Frame.tilted ) { return tilt; }
    auto const flat { device_frame_at( Frame.origin, Frame.heading ) };
    for( std::size_t i = 0; i < 3; ++i ) {
        for( std::size_t j = 0; j < 3; ++j ) { tilt.turn[ i ][ j ] = glm::dot( flat.axes[ i ], turned_by( Frame.tilt, flat.axes[ j ] ) ); }
    }
    auto const foot { Frame.foot - flat.base };
    tilt.pivot = { glm::dot( foot, flat.axes[ 0 ] ), glm::dot( foot, flat.axes[ 1 ] ), glm::dot( foot, flat.axes[ 2 ] ) };
    return tilt;
}

void
tilt_placement( device_tilt const &Tilt, catenary::cantilever_placement &Placement ) {
    store_point( Tilt.pivot + turned_by( Tilt.turn, vector_of( Placement.position ) - Tilt.pivot ), Placement.position );
    // obrót części: wierszami, kolumny to osie części w układzie urządzenia
    std::array<double, 9> rotated;
    for( std::size_t cell = 0; cell < 9; ++cell ) {
        double sum { 0.0 };
        for( std::size_t k = 0; k < 3; ++k ) { sum += Tilt.turn[ cell / 3 ][ k ] * Placement.rotation[ k * 3 + cell % 3 ]; }
        rotated[ cell ] = sum;
    }
    std::ranges::copy( rotated, Placement.rotation.begin() );
}

void
put_anchor_device( anchor_job const &Job ) {
    auto const &catalog { Job.catalog };
    auto const &frame { Job.frame };
    auto const tilt { tilt_in_device( frame ) };
    for( auto const &item : Job.anchor.result.parts ) {
        catenary::cantilever_placement placement;
        std::ranges::copy( item.position, placement.position.begin() );
        std::ranges::copy( item.rotation, placement.rotation.begin() );
        std::ranges::copy( item.scale, placement.scale.begin() );
        if( frame.tilted ) { tilt_placement( tilt, placement ); }
        // uchwyt pod dźwigarem: tekstura bramki; na rozkradzionej sieci bez ucha
        if( item.role == "bracket_beam" ) {
            place_anchor_model( Job, catalog.models() + ( Job.wreck == anchor_wreck::looted ? kBeamClampBare : item.part ), placement, frame.heading, frame.origin, Job.beamskin );
            continue;
        }
        auto const *part { catalog.part( item.part ) };
        auto const model { catalog.models() + ( part != nullptr && false == part->model.empty() ? part->model : item.part ) };
        place_anchor_model( Job, model, placement, frame.heading, frame.origin, {} );
    }
}

// składa kotwienie: słup i urządzenie naprężające przy temperaturze powietrza; zapamiętuje końce drutów.
// Układ urządzenia (X od słupa w stronę drutów, Y w lewo, Z w górę) to układ wysięgnika obrócony tak, że jego X leży
// dwa kotwienia z dwóch stron na jednym słupie kotwowym (użytkownik 2026-12-19): własne słupy tego samego typu w tym samym punkcie
// (w planie do 5 cm, jak wspólne słupy bramek). Model słupa stawia kotwienie wcześniejsze na liście, drugie dokłada tylko urządzenie
// (i swoje odciągi, gdy je ma - domyślnie żadnych, siły się znoszą)
bool
anchor_own_pole( catenary::anchor const &Data ) {
    return Data.on.empty() && Data.gantry.empty();
}

bool
anchor_pole_shared_earlier( scene_anchor const &Anchor ) {
    if( false == anchor_own_pole( Anchor.data ) ) { return false; }
    for( auto const &other : Anchors ) {
        if( &other == &Anchor ) { return false; }
        if( other.removed || false == anchor_own_pole( other.data ) || other.data.pole_type != Anchor.data.pole_type ) { continue; }
        auto const dx { other.data.pole[ 0 ] - Anchor.data.pole[ 0 ] };
        auto const dz { other.data.pole[ 2 ] - Anchor.data.pole[ 2 ] };
        if( dx * dx + dz * dz < 0.0025 ) { return true; }
    }
    return false;
}

std::size_t assemble_anchor( scene_anchor &Anchor );

// kotwienia z własnym słupem w tym punkcie poza Except: po zmianie albo usunięciu jednego z nich model słupa może przejść na inne
void
reassemble_anchor_poles_at( double const *Point, std::size_t const Except ) {
    for( std::size_t k = 0; k < Anchors.size(); ++k ) {
        auto &other { Anchors[ k ] };
        if( k == Except || other.removed || false == anchor_own_pole( other.data ) ) { continue; }
        auto const dx { other.data.pole[ 0 ] - Point[ 0 ] };
        auto const dz { other.data.pole[ 2 ] - Point[ 2 ] };
        if( dx * dx + dz * dz < 0.0025 ) { assemble_anchor( other ); }
    }
}

// wzdłuż kierunku drutów - części eksportowane wzdłuż toru (Jan 2026-10-23) stoją wtedy w nim wprost
std::size_t
assemble_anchor( scene_anchor &Anchor ) {
    for( auto *part : Anchor.parts ) { catenary_part_delete( part ); }
    Anchor.parts.clear();
    Anchor.solved = false;
    Anchor.guy_ends.clear();
    if( Anchor.removed ) { return 0; }
    auto const &data { Anchor.data };
    // kotwienie łańcucha rozebranej sieci (Jan 2026-11-24): co z niego zostało; "nic" na słupach zabranych albo cudzych - bez niczego
    auto const chaindismantled { anchor_chain_dismantled( Anchor ) };
    auto const wreck { anchor_wreck_state( data, chaindismantled ) };
    if( wreck == anchor_wreck::gone && ( chaindismantled >= 3 || false == data.on.empty() || false == data.gantry.empty() ) ) { return 0; }
    auto const label { "Bad scenario: anchor \"" + ( data.name.empty() ? std::string( "none" ) : data.name ) + "\" " };
    auto const *catalog { cantilevers() };
    auto const *devices { tensioners() };
    if( catalog == nullptr || devices == nullptr ) { return 0; }
    auto const *device { devices->device( data.device ) };
    if( device == nullptr ) { ErrorLog( label + "uses device \"" + data.device + "\" which isn't in traction_tensioners.txt" ); return 0; }
    anchor_job job { Anchor, *catalog, *devices, device, label, wreck, chaindismantled };
    if( false == stand_anchor( job ) ) { return 0; }
    hang_under_beam( job );
    anchor_network_input( job );
    anchor_entry_input( job );
    anchor_chain_input( job );
    if( false == anchor_frame( job ) ) { return 0; }
    aim_anchor( job );
    std::vector<catenary::tensioner_vertex> stubs;
    if( false == solve_anchor( job, stubs ) ) { return 0; }
    draw_anchor_rope( job, stubs );
    Anchor.temperature = Global.AirTemperature;
    keep_anchor_ends( job );
    Anchor.solved = true;
    Anchor.rope_look = rope_look( fitting_skin( data.skin ) );
    if( data.on.empty() && data.gantry.empty() ) { put_anchor_pole( job ); }
    put_anchor_device( job );
    return Anchor.parts.size();
}

// kotwienie o podanej nazwie z podanego pliku; nullptr gdy nie ma
scene_anchor *
anchor_named( std::string_view const File, std::string_view const Name ) {
    if( Name.empty() ) { return nullptr; }
    for( auto &anchor : Anchors ) {
        if( false == anchor.removed && anchor.file == File && anchor.data.name == Name ) { return &anchor; }
    }
    return nullptr;
}

// file -> name -> the first suspension of that name in that file that isn't removed. The chains look their points up by name
// for every point of every span, which with a scan of all suspensions made loading O(N^2). Suspensions appended since are
// taken in on the next look-up (in order, so the first one of a name stays); a change of a name, a file or of "removed" has
// to call forget_suspension_names()
struct suspension_name_index {
    std::map<std::string, std::map<std::string, std::size_t, std::less<>>, std::less<>> files;
    std::size_t counted { 0 };      // Suspensions [0, counted) are in files
    bool valid { false };
};
suspension_name_index &
named_suspensions() {
    static suspension_name_index index;
    return index;
}

void
forget_suspension_names() {
    named_suspensions().valid = false;
}

// numer podwieszenia o podanej nazwie z podanego pliku; Suspensions.size() gdy nie ma
std::size_t
suspension_named( std::string_view const File, std::string_view const Name ) {
    auto &names { named_suspensions() };
    if( false == names.valid || names.counted > Suspensions.size() ) {
        names.files.clear();
        names.counted = 0;
        names.valid = true;
    }
    for( ; names.counted < Suspensions.size(); ++names.counted ) {
        if( auto const &suspension { Suspensions[ names.counted ] }; false == suspension.removed ) {
            names.files[ suspension.file ].try_emplace( suspension.data.name, names.counted );
        }
    }
    auto const file { names.files.find( File ) };
    if( file == names.files.end() ) { return Suspensions.size(); }
    auto const found { file->second.find( Name ) };
    return ( found != file->second.end() ? found->second : Suspensions.size() );
}

std::string
point_text( double const *Point ) {
    return text_number( Point[ 0 ], 3 ) + " " + text_number( Point[ 1 ], 3 ) + " " + text_number( Point[ 2 ], 3 );
}

// lina nośna podwieszenia: podana wprost albo nad przewodem na wysokości konstrukcyjnej karty
void
rope_of( catenary::suspension const &Data, double *Rope ) {
    if( Data.has_rope ) { for( int i = 0; i < 3; ++i ) { Rope[ i ] = Data.rope[ i ]; } }
    else {
        auto const *catalog { cantilevers() };
        auto const *scheme { catalog != nullptr ? catalog->scheme( Data.card, Data.execution ) : nullptr };
        Rope[ 0 ] = Data.at[ 0 ];
        Rope[ 1 ] = Data.at[ 1 ] + ( scheme != nullptr ? scheme->height : 1.70 );
        Rope[ 2 ] = Data.at[ 2 ];
    }
    // lina przesunięta wzdłuż wysięgnika (korekta z terenu, użytkownik 2026-11-18): poziomo od przewodów w stronę konstrukcji
    if( Data.rope_shift != 0.0 ) {
        double const *toward { nullptr };
        if( Data.has_pole ) { toward = Data.pole.data(); }
        else if( Data.has_attach ) { toward = Data.attach.data(); }
        if( toward != nullptr ) {
            auto const dx { toward[ 0 ] - Data.at[ 0 ] };
            auto const dz { toward[ 2 ] - Data.at[ 2 ] };
            auto const length { std::hypot( dx, dz ) };
            if( length > 1e-3 ) { Rope[ 0 ] += Data.rope_shift * dx / length; Rope[ 2 ] += Data.rope_shift * dz / length; }
        }
    }
}

// punkty końca przęsła: przewód jezdny i lina nośna. Miejsce k w łańcuchu z kotwieniami: najpierw kotwienie początkowe (gdy
// jest), potem podwieszenia, na końcu kotwienie końcowe. false, gdy brakuje wpisu albo kotwienie się nie złożyło
std::size_t
chain_points( scene_chain const &Chain ) {
    return Chain.data.suspensions.size() + ( Chain.data.anchor_start.empty() ? 0 : 1 ) + ( Chain.data.anchor_end.empty() ? 0 : 1 );
}

bool held_rope( scene_chain const &Chain, std::size_t Position, double *Rope );
bool second_net( scene_chain const &Chain, std::size_t Point );
bool raw_point( scene_chain const &Chain, std::size_t Point, double *Wire, double *Rope, bool &Anchored, bool &WireKnown, bool &RopeKnown );
bool raw_held_point( scene_chain const &Chain, std::size_t Point, double *Wire, double *Rope, bool &Anchored, bool &WireKnown, bool &RopeKnown );
bool single_contact( scene_chain const &Chain );

// the suspension at the point Point of the chain (with the anchorings); empty - an anchoring
std::string_view
listed_at( scene_chain const &Chain, std::size_t const Point ) {
    auto const offset { Chain.data.anchor_start.empty() ? 0u : 1u };
    if( Point < offset || Point - offset >= Chain.data.suspensions.size() ) { return {}; }
    return Chain.data.suspensions[ Point - offset ];
}

// the suspension at the point Point lets go of the messenger wire (Messenger) or of the contact wires: the entry "free"
bool
wire_free( scene_chain const &Chain, std::size_t const Point, bool const Messenger ) {
    if( Chain.data.free_wires.empty() ) { return false; }
    auto const name { listed_at( Chain, Point ) };
    return false == name.empty() && std::ranges::any_of( Chain.data.free_wires, [ &name, Messenger ]( auto const &Free ) { return Free.second == Messenger && Free.first == name; } );
}

// the number of the pair of wires which goes on alone in the span Span (the entry "pair"); 0 - all the wires do
int
span_pair( scene_chain const &Chain, std::size_t const Span ) {
    for( auto const &pair : Chain.data.pairs ) {
        auto const &names { Chain.data.suspensions };
        auto const found { std::ranges::find( names, pair.from ) };
        if( found == names.end() ) { continue; }
        auto const point { static_cast<std::size_t>( found - names.begin() ) + ( Chain.data.anchor_start.empty() ? 0u : 1u ) };
        if( pair.end ? Span >= point : Span < point ) { return pair.number; }
    }
    return 0;
}

// a section break at an end of the chain (the entry "section_break"): the point of its mast P1, the span with the insulators in the contact
// wires, and the one past them, where the wires go on to the clamp on those of the other chain
struct break_layout {
    std::size_t end { 0 };
    std::size_t pole { 0 };
    std::size_t insulated { 0 };
    std::size_t clamped { 0 };
};
std::optional<break_layout>
section_break_at( scene_chain const &Chain, std::size_t const End ) {
    auto const &met { Chain.data.section_break[ End ] };
    auto const &names { Chain.data.suspensions };
    if( met.pole.empty() || false == ( End == 0 ? Chain.data.anchor_start : Chain.data.anchor_end ).empty() ) { return std::nullopt; }
    auto const found { std::ranges::find( names, met.pole ) };
    if( found == names.end() ) { return std::nullopt; }
    auto const point { static_cast<std::size_t>( found - names.begin() ) + ( Chain.data.anchor_start.empty() ? 0u : 1u ) };
    auto const points { chain_points( Chain ) };
    if( End == 0 ) { return point == 1 && points > 3 ? std::optional { break_layout { End, point, 1, 0 } } : std::nullopt; }
    return point + 4 == points ? std::optional { break_layout { End, point, points - 3, points - 2 } } : std::nullopt;
}

// the span has only the contact wires: past the mast on which the messenger wire ends at a section break
bool
break_contact_only( scene_chain const &Chain, std::size_t const Span ) {
    auto const start { section_break_at( Chain, 0 ) };
    auto const end { section_break_at( Chain, 1 ) };
    return ( start.has_value() && Span < start->pole ) || ( end.has_value() && Span >= end->pole );
}

// past the insulator of a section break the pair of the contact wires goes on as a single wire, to its clamp on those of the other chain
bool
break_clamped( scene_chain const &Chain, std::size_t const Span ) {
    auto const start { section_break_at( Chain, 0 ) };
    auto const end { section_break_at( Chain, 1 ) };
    return ( start.has_value() && Span == start->clamped ) || ( end.has_value() && Span == end->clamped );
}

// the chain met at a section break; nullptr - there is none
scene_chain const *
break_other( scene_chain const &Chain, std::size_t const End ) {
    auto const &name { Chain.data.section_break[ End ].other };
    auto const found { std::ranges::find_if( Chains, [ &Chain, &name ]( scene_chain const &Other ) { return false == Other.removed && &Other != &Chain && Other.file == Chain.file && Other.data.name == name; } ) };
    return name.empty() || found == Chains.end() ? nullptr : std::to_address( found );
}

// the type of the catenary of the span: that of the chain, or one pair of it
std::string
span_type( scene_chain const &Chain, std::size_t const Span ) {
    if( Chain.data.type.empty() || ( span_pair( Chain, Span ) == 0 && false == break_clamped( Chain, Span ) ) ) { return Chain.data.type; }
    return catenary::type_registry::pair_symbol( Chain.data.type );
}

// przewód (ForWire) albo lina najbliższego punktu łańcucha przed Point (Step -1) albo za nim (Step 1), który je ma; false - nie ma takiego
bool
chain_neighbour_point( scene_chain const &Chain, std::size_t const Point, int const Step, bool const ForWire, glm::dvec3 &Found ) {
    for( auto point { static_cast<long>( Point ) + Step }; point >= 0 && point < static_cast<long>( chain_points( Chain ) ); point += Step ) {
        std::array<double, 3> w;
        std::array<double, 3> r;
        bool anchored;
        bool knownwire;
        bool knownrope;
        if( false == raw_point( Chain, static_cast<std::size_t>( point ), w.data(), r.data(), anchored, knownwire, knownrope ) ) { return false; }
        if( ForWire ? false == knownwire : false == knownrope ) { continue; }
        Found = ForWire ? glm::dvec3 { w[ 0 ], w[ 1 ], w[ 2 ] } : glm::dvec3 { r[ 0 ], r[ 1 ], r[ 2 ] };
        return true;
    }
    return false;
}

// punkt na prostej między sąsiadami punktu Point, w miejscu Near (rzut w planie); bez jednego z sąsiadów - bez zmiany
bool
chain_point_between( scene_chain const &Chain, std::size_t const Point, bool const ForWire, glm::dvec3 const &Near, double *Target ) {
    glm::dvec3 a;
    glm::dvec3 b;
    if( false == chain_neighbour_point( Chain, Point, -1, ForWire, a ) || false == chain_neighbour_point( Chain, Point, 1, ForWire, b ) ) { return false; }
    auto const along { glm::dvec2 { b.x - a.x, b.z - a.z } };
    auto const t { std::clamp( glm::dot( glm::dvec2 { Near.x - a.x, Near.z - a.z }, along ) / std::max( glm::dot( along, along ), 1e-9 ), 0.0, 1.0 ) };
    auto const point { a + ( b - a ) * t };
    Target[ 0 ] = point.x; Target[ 1 ] = point.y; Target[ 2 ] = point.z;
    return true;
}

// lina nośna kończy się wcześniej niż przewody (Jan 2026-12-21, z gruntu): zakotwiona na słupie ostatniego podwieszenia (079x - same
// przewody jezdne), a przewody idą przez nie dalej do swojego kotwienia na następnym słupie. Poznawane po wpisach: przewody zakotwione
// osobno, a kotwienie liny stoi na słupie (albo na nodze bramki) skrajnego podwieszenia listy. End: 0 - początek łańcucha, 1 - koniec
bool
messenger_ends_early( scene_chain const &Chain, std::size_t const End ) {
    auto const &data { Chain.data };
    if( data.suspensions.size() < 2 || ( End == 0 ? data.anchor_start_contact : data.anchor_end_contact ).empty() ) { return false; }
    auto const *anchor { anchor_named( Chain.file, End == 0 ? data.anchor_start : data.anchor_end ) };
    if( anchor == nullptr || anchor_pole_file( *anchor ) != Chain.file ) { return false; }
    auto const &name { End == 0 ? data.suspensions.front() : data.suspensions.back() };
    if( anchor->data.on == name ) { return true; }
    auto const index { suspension_named( Chain.file, name ) };
    if( index >= Suspensions.size() || false == Suspensions[ index ].data.has_pole ) { return false; }
    if( anchor->data.on.empty() ) {
        auto const *gantry { suspension_gantry( Suspensions[ index ].data ) };
        return gantry != nullptr && false == anchor->data.gantry.empty() && gantry->data.name == anchor->data.gantry;
    }
    // inny wysięgnik tego samego słupa
    auto const standing { suspension_named( Chain.file, anchor->data.on ) };
    if( standing >= Suspensions.size() || false == Suspensions[ standing ].data.has_pole ) { return false; }
    auto const &a { Suspensions[ standing ].data.pole };
    auto const &b { Suspensions[ index ].data.pole };
    return std::hypot( a[ 0 ] - b[ 0 ], a[ 2 ] - b[ 2 ] ) < 0.05;
}

// przęsło, w którym lina schodzi do takiego kotwienia (End jak wyżej): przewody idą obok niej do wysięgnika samych przewodów
bool
messenger_drop_span( scene_chain const &Chain, std::size_t const Span, std::size_t const End ) {
    return messenger_ends_early( Chain, End ) && ( End == 0 ? Span == 1 : Span + 3 == chain_points( Chain ) );
}

// przęsło za nim, od wysięgnika samych przewodów do ich kotwienia: bez liny nośnej
bool
contact_only_span( scene_chain const &Chain, std::size_t const Span ) {
    return ( Span == 0 && messenger_ends_early( Chain, 0 ) ) || ( Span + 2 == chain_points( Chain ) && messenger_ends_early( Chain, 1 ) );
}

// lina w punktach takiego końca łańcucha: przy wysięgniku samych przewodów - koniec przy jej urządzeniu, przy kotwieniu przewodów -
// nad nimi (tam nierysowana)
void
early_messenger_point( scene_chain const &Chain, std::size_t const Point, double const *Wire, double *Rope ) {
    auto const points { chain_points( Chain ) };
    for( std::size_t end = 0; end < 2; ++end ) {
        auto const fromend { end == 0 ? Point : points - 1 - Point };
        if( fromend > 1 || false == messenger_ends_early( Chain, end ) ) { continue; }
        if( fromend == 0 ) {
            Rope[ 0 ] = Wire[ 0 ]; Rope[ 1 ] = Wire[ 1 ] + 1.0; Rope[ 2 ] = Wire[ 2 ];
        }
        else if( auto const *anchor { anchor_named( Chain.file, end == 0 ? Chain.data.anchor_start : Chain.data.anchor_end ) }; anchor != nullptr && anchor->solved ) {
            std::ranges::copy( anchor->messenger, Rope );
        }
    }
}

// the contact wires at the point: held there, or straight between those beside it; false - there is no such point
bool
chain_wire( scene_chain const &Chain, std::size_t const Point, double *Wire ) {
    std::array<double, 3> rope;
    bool anchored;
    bool wireknown;
    if( bool ropeknown; false == raw_point( Chain, Point, Wire, rope.data(), anchored, wireknown, ropeknown ) ) { return false; }
    if( false == wireknown ) { chain_point_between( Chain, Point, true, glm::dvec3 { Wire[ 0 ], Wire[ 1 ], Wire[ 2 ] }, Wire ); }
    return true;
}

bool free_rope( scene_chain const &Chain, std::size_t Point, double *Rope );

bool
chain_point( scene_chain const &Chain, std::size_t Point, double *Wire, double *Rope, bool &Anchored ) {
    bool wireknown;
    bool ropeknown;
    if( false == raw_point( Chain, Point, Wire, Rope, Anchored, wireknown, ropeknown ) ) { return false; }
    if( wireknown && ropeknown ) { early_messenger_point( Chain, Point, Wire, Rope ); return true; }
    // druga sieć bez uchwytu przewodu albo liny w tym miejscu: przewód / lina idą prosto między sąsiednimi punktami, które je mają
    // (102x - wysięgnik trzyma tylko drugą linę, przewody sieci B przechodzą między słupami B; 117x/118x - tylko drugi przewód)
    auto const height { Rope[ 1 ] - Wire[ 1 ] };
    if( false == ropeknown && wire_free( Chain, Point, true ) && free_rope( Chain, Point, Rope ) ) { ropeknown = true; }
    if( false == wireknown ) { chain_point_between( Chain, Point, true, glm::dvec3 { Wire[ 0 ], Wire[ 1 ], Wire[ 2 ] }, Wire ); }
    if( false == ropeknown && false == chain_point_between( Chain, Point, false, glm::dvec3 { Wire[ 0 ], Wire[ 1 ], Wire[ 2 ] }, Rope ) ) {
        // bez sąsiada z liną z obu stron: nad przewodem, na wysokości konstrukcyjnej
        Rope[ 0 ] = Wire[ 0 ]; Rope[ 1 ] = Wire[ 1 ] + ( height > 0.2 ? height : 1.70 ); Rope[ 2 ] = Wire[ 2 ];
    }
    return true;
}

// odciąg sieci (karty 0311-0326): ustala tylko odsuw, nie podwiesza sieci
bool
pulloff_entry( catenary::suspension const &Data ) {
    auto const *catalog { cantilevers() };
    auto const *scheme { catalog != nullptr ? catalog->scheme( Data.card, Data.execution ) : nullptr };
    return scheme != nullptr && scheme->pulloff;
}

// punkt Point łańcucha (z kotwieniami) to odciąg sieci
bool
pulloff_point( scene_chain const &Chain, std::size_t const Point ) {
    auto const offset { Chain.data.anchor_start.empty() ? 0u : 1u };
    if( Point < offset || Point - offset >= Chain.data.suspensions.size() ) { return false; }
    auto const index { suspension_named( Chain.file, Chain.data.suspensions[ Point - offset ] ) };
    return index < Suspensions.size() && pulloff_entry( Suspensions[ index ].data );
}

// the messenger wire goes past the point Point: a pull-off, or a suspension which lets go of it
bool
rope_passes( scene_chain const &Chain, std::size_t const Point ) { return pulloff_point( Chain, Point ) || wire_free( Chain, Point, true ); }

// rozpiętość między podwieszeniami, w której leży przęsło Span przedzielone odciągami: pierwszy i ostatni punkt (podwieszenia albo
// kotwienia), początek przęsła od pierwszego punktu i długość całości wzdłuż przewodu w planie. false, gdy żaden koniec przęsła nie
// jest odciągiem albo brakuje punktu
bool
pulloff_run( scene_chain const &Chain, std::size_t const Span, std::size_t &First, std::size_t &Last, double &Offset, double &Full ) {
    auto const points { chain_points( Chain ) };
    if( Span + 1 >= points || ( false == rope_passes( Chain, Span ) && false == rope_passes( Chain, Span + 1 ) ) ) { return false; }
    First = Span;
    while( First > 0 && rope_passes( Chain, First ) ) { --First; }
    Last = Span + 1;
    while( Last + 1 < points && rope_passes( Chain, Last ) ) { ++Last; }
    if( rope_passes( Chain, First ) || rope_passes( Chain, Last ) ) { return false; }   // odciąg na końcu łańcucha
    Full = 0.0;
    Offset = 0.0;
    std::array<double, 3> previous;
    for( auto point { First }; point <= Last; ++point ) {
        std::array<double, 3> wire;
        if( false == chain_wire( Chain, point, wire.data() ) ) { return false; }
        if( point > First ) { Full += std::hypot( wire[ 0 ] - previous[ 0 ], wire[ 2 ] - previous[ 2 ] ); }
        if( point == Span ) { Offset = Full; }
        std::copy( wire.data(), wire.data() + 3, previous.data() );
    }
    return Full > 1.0;
}

// rozpiętość między podwieszeniami, przedzielona odciągami: jej skrajne punkty łańcucha i druty w nich
struct pulloff_length {
    std::size_t first { 0 };
    std::size_t last { 0 };
    double full { 0.0 };            // długość w planie
    std::array<double, 3> wirea {};
    std::array<double, 3> wireb {};
    std::array<double, 3> ropea {};
    std::array<double, 3> ropeb {};
};

// lina nad przewodem wzdłuż całej rozpiętości: rozwiązanie przęsła tej długości (wieszaki z tablicy); pusta - bez typu sieci albo
// nie do rozwiązania
std::vector<catenary::point2>
pulloff_messenger( catenary::network_definition const *Definition, pulloff_length const &Length ) {
    if( Definition == nullptr ) { return {}; }
    catenary::span_input input;
    input.length = Length.full;
    input.hanger_gaps = catenary::types().hanger_gaps( Definition->hanger_table, Length.full );
    input.height_start = std::max( 0.0, Length.ropea[ 1 ] - Length.wirea[ 1 ] );
    input.height_end = std::max( 0.0, Length.ropeb[ 1 ] - Length.wireb[ 1 ] );
    input.y_at_end = Definition->type.y_tension > 0.0;
    input.y_at_start = input.y_at_end;
    std::vector<catenary::point2> messenger;
    int attempt { 0 };
    while( attempt < 2 && messenger.empty() ) {
        try { messenger = catenary::SolveSpanAbove( Definition->type, input, 1.0 ).messenger; }
        catch( std::exception const & ) {
            input.y_at_end = false;
            input.y_at_start = false;
        }
        ++attempt;
    }
    return messenger;
}

// wysokość liny nad przewodem w odległości Along od początku rozpiętości
double
pulloff_rope_height( pulloff_length const &Length, std::vector<catenary::point2> const &Messenger, double const Along ) {
    auto const &full { Length.full };
    if( Messenger.size() > 1 ) {
        std::size_t k { 1 };
        while( Messenger[ k ].x < Along && k + 1 < Messenger.size() ) { ++k; }
        auto const &a { Messenger[ k - 1 ] };
        auto const &b { Messenger[ k ] };
        auto const u { b.x - a.x > 1e-9 ? std::clamp( ( Along - a.x ) / ( b.x - a.x ), 0.0, 1.0 ) : 0.0 };
        return a.y + ( b.y - a.y ) * u;
    }
    // bez typu sieci: parabola, zwis ok. 0,30 m na 72 m (rośnie z kwadratem rozpiętości)
    auto const t { std::clamp( Along / full, 0.0, 1.0 ) };
    auto const chord { ( Length.ropea[ 1 ] - Length.wirea[ 1 ] ) * ( 1.0 - t ) + ( Length.ropeb[ 1 ] - Length.wireb[ 1 ] ) * t };
    return chord - 4.0 * 0.30 * ( full / 72.0 ) * ( full / 72.0 ) * t * ( 1.0 - t );
}

// punkt "rope" odciągu z liną na tej wysokości nad przewodem; false - już taki był
bool
set_pulloff_rope( catenary::suspension &Data, double const Height ) {
    std::array<double, 3> rope { Data.at[ 0 ], Data.at[ 1 ] + std::max( Height, 0.05 ), Data.at[ 2 ] };
    if( Data.has_rope ) { rope[ 0 ] = Data.rope[ 0 ]; rope[ 2 ] = Data.rope[ 2 ]; }
    if( Data.has_rope && false == ( std::abs( Data.rope[ 1 ] - rope[ 1 ] ) > 0.001 ) ) { return false; }
    Data.has_rope = true;
    Data.rope = rope;
    return true;
}

// odciągi jednej rozpiętości; numery podwieszeń ze zmienioną liną - do Changed
void
set_pulloff_length( scene_chain const &Chain, pulloff_length const &Length, std::vector<catenary::point2> const &Messenger, std::vector<std::size_t> &Changed ) {
    auto const offset { Chain.data.anchor_start.empty() ? 0u : 1u };
    double along { 0.0 };
    auto previous { Length.wirea };
    for( auto point { Length.first + 1 }; point < Length.last; ++point ) {
        auto const index { suspension_named( Chain.file, Chain.data.suspensions[ point - offset ] ) };
        if( index >= Suspensions.size() ) { continue; }
        auto &data { Suspensions[ index ].data };
        // a suspension which lets go of the messenger wire keeps the points of its cantilever (free_rope())
        if( wire_free( Chain, point, true ) ) {
            if( std::array<double, 3> wire; chain_wire( Chain, point, wire.data() ) ) {
                along += std::hypot( wire[ 0 ] - previous[ 0 ], wire[ 2 ] - previous[ 2 ] );
                previous = wire;
            }
            continue;
        }
        along += std::hypot( data.at[ 0 ] - previous[ 0 ], data.at[ 2 ] - previous[ 2 ] );
        std::ranges::copy( data.at, previous.data() );
        if( set_pulloff_rope( data, pulloff_rope_height( Length, Messenger, along ) ) ) { Changed.push_back( index ); }
    }
}

// lina nośna w miejscu odciągów: na wysokości z całej rozpiętości między podwieszeniami (odciąg nie niesie sieci; Głowacki 13.6 - zwis
// liczony dla odległości między podwieszeniami). Zapisuje ją w punkcie "rope" odciągu; zwraca numery podwieszeń, którym się zmieniła
std::vector<std::size_t>
pulloff_ropes( scene_chain const &Chain ) {
    std::vector<std::size_t> changed;
    auto const *definition { Chain.data.type.empty() ? nullptr : catenary::types().find( Chain.data.type ) };
    auto const points { chain_points( Chain ) };
    for( std::size_t span = 0; span + 1 < points; ++span ) {
        pulloff_length length;
        if( double start; false == pulloff_run( Chain, span, length.first, length.last, start, length.full ) || span != length.first ) { continue; }
        bool anchored;
        bool wk;
        if( bool rk; false == raw_point( Chain, length.first, length.wirea.data(), length.ropea.data(), anchored, wk, rk ) || false == raw_point( Chain, length.last, length.wireb.data(), length.ropeb.data(), anchored, wk, rk ) ) { continue; }
        set_pulloff_length( Chain, length, pulloff_messenger( definition, length ), changed );
    }
    return changed;
}

// the wires at a point which holds the messenger wire; false - there are none, or it doesn't
bool
rope_held_point( scene_chain const &Chain, std::size_t const Point, std::array<double, 3> &Wire, std::array<double, 3> &Rope ) {
    bool anchored;
    bool wireknown;
    bool ropeknown;
    return raw_point( Chain, Point, Wire.data(), Rope.data(), anchored, wireknown, ropeknown ) && ropeknown;
}

// the messenger wire at the point Point which lets go of it: where the wire hung between the suspensions holding it goes past; false - there is no
// such length
bool
free_rope( scene_chain const &Chain, std::size_t const Point, double *Rope ) {
    pulloff_length length;
    double before;
    if( Point == 0 || false == pulloff_run( Chain, Point - 1, length.first, length.last, before, length.full ) ) { return false; }
    if( false == rope_held_point( Chain, length.first, length.wirea, length.ropea ) || false == rope_held_point( Chain, length.last, length.wireb, length.ropeb ) ) { return false; }
    std::array<double, 3> previous;
    std::array<double, 3> here;
    if( false == chain_wire( Chain, Point - 1, previous.data() ) || false == chain_wire( Chain, Point, here.data() ) ) { return false; }
    auto const along { before + std::hypot( here[ 0 ] - previous[ 0 ], here[ 2 ] - previous[ 2 ] ) };
    auto const *definition { Chain.data.type.empty() ? nullptr : catenary::types().find( Chain.data.type ) };
    auto const t { std::clamp( along / length.full, 0.0, 1.0 ) };
    // the height over the straight line of the contact wires of the whole length: a clamp of the contact wires doesn't lift the messenger wire
    Rope[ 0 ] = std::lerp( length.ropea[ 0 ], length.ropeb[ 0 ], t );
    Rope[ 1 ] = std::lerp( length.wirea[ 1 ], length.wireb[ 1 ], t ) + pulloff_rope_height( length, pulloff_messenger( definition, length ), along );
    Rope[ 2 ] = std::lerp( length.ropea[ 2 ], length.ropeb[ 2 ], t );
    return true;
}

// wysięgnik samej liny nośnej (1002-1015, 1290-1297)
bool
messenger_only_entry( catenary::suspension const &Data ) {
    auto const *catalog { cantilevers() };
    auto const *scheme { catalog != nullptr ? catalog->scheme( Data.card, Data.execution ) : nullptr };
    return scheme != nullptr && ( scheme->assembly == "messenger_only" || ( scheme->card >= 1002 && scheme->card <= 1015 ) );
}

// wysięgnik albo odciąg samych przewodów jezdnych: odciąg sieci (031x, 032x), wysięg pomocniczy bez ukośnika i odciągu (0167), 079x
bool
wires_only_entry( catenary::suspension const &Data ) {
    auto const *catalog { cantilevers() };
    auto const *scheme { catalog != nullptr ? catalog->scheme( Data.card, Data.execution ) : nullptr };
    return scheme != nullptr && ( scheme->pulloff || scheme->assembly == "level_contact" || scheme->assembly == "aux_steady" );
}

// wysięg pomocniczy (0167) nie niesie liny nośnej, tylko wisi na niej linką
bool
steady_only_entry( catenary::suspension const &Data ) {
    auto const *catalog { cantilevers() };
    auto const *scheme { catalog != nullptr ? catalog->scheme( Data.card, Data.execution ) : nullptr };
    return scheme != nullptr && scheme->assembly == "aux_steady";
}

// podwieszenie tego samego słupa co Position, stojące na liście łańcucha obok niego (bez przerwy), które spełnia Wanted - rozstawione
// odciągi z wysięgnikiem samej liny w osi słupa (Jan 2026-12-22); nullptr, gdy nie ma. Druga sieć wysięgnika się nie liczy
template <typename Wanted_>
catenary::suspension const *
pole_neighbour( scene_chain const &Chain, std::size_t const Position, Wanted_ const &Wanted ) {
    auto const &names { Chain.data.suspensions };
    auto const entry = [ &Chain, &names ]( std::size_t const K ) -> catenary::suspension const * {
        auto const index { K < names.size() && false == second_net( Chain, K ) ? suspension_named( Chain.file, names[ K ] ) : Suspensions.size() };
        return index < Suspensions.size() && Suspensions[ index ].data.has_pole ? &Suspensions[ index ].data : nullptr;
    };
    auto const *own { entry( Position ) };
    if( own == nullptr ) { return nullptr; }
    for( auto const step : { -1, 1 } ) {
        auto k { static_cast<long>( Position ) + step };
        auto const *other { k >= 0 ? entry( static_cast<std::size_t>( k ) ) : nullptr };
        while( other != nullptr && std::hypot( other->pole[ 0 ] - own->pole[ 0 ], other->pole[ 2 ] - own->pole[ 2 ] ) < 0.05 ) {
            if( Wanted( *other ) ) { return other; }
            k += step;
            other = ( k >= 0 ? entry( static_cast<std::size_t>( k ) ) : nullptr );
        }
    }
    return nullptr;
}

// podwieszenie, które trzyma linę w miejscu Position listy: z wpisu messenger_from, a bez niego przy odciągu albo wysięgu samych
// przewodów - wysięgnik samej liny stojący obok niego na liście na tym samym słupie
std::string const &
rope_holder( scene_chain const &Chain, std::size_t const Position ) {
    auto const &name { Chain.data.suspensions[ Position ] };
    if( auto const &holder { catenary::messenger_holder( Chain.data, name ) }; holder != name ) { return holder; }
    if( auto const index { suspension_named( Chain.file, name ) }; index >= Suspensions.size() || false == wires_only_entry( Suspensions[ index ].data ) ) { return name; }
    auto const *holding { pole_neighbour( Chain, Position, messenger_only_entry ) };
    return holding != nullptr ? holding->name : name;
}

// przewody mijają wysięgnik samej liny: na tym słupie trzymają je inne wysięgniki łańcucha
bool
wires_pass( scene_chain const &Chain, std::size_t const Position, catenary::suspension const &Data ) {
    return messenger_only_entry( Data ) && pole_neighbour( Chain, Position, []( catenary::suspension const &Other ) { return false == messenger_only_entry( Other ); } ) != nullptr;
}

// druty na kotwieniu łańcucha; przewody zakotwione osobno: ich koniec z drugiego kotwienia (Contactname)
bool
raw_anchor_point( std::string const &File, std::string const &Name, std::string const &Contactname, double *Wire, double *Rope ) {
    auto const *anchor { anchor_named( File, Name ) };
    if( anchor == nullptr || false == anchor->solved ) { return false; }
    auto const *contact { Contactname.empty() ? anchor : anchor_named( File, Contactname ) };
    if( contact == nullptr || false == contact->solved ) { return false; }
    std::ranges::copy( contact->contact, Wire );
    std::ranges::copy( anchor->messenger, Rope );
    return true;
}

// druga sieć wysięgnika: drugi uchwyt przewodu (117x/118x, przerwy izolacyjne), drugi uchwyt liny (102x) albo lina z wysięgnika
// samej liny; czego wysięgnik nie trzyma, przechodzi swobodnie (chain_point)
void
raw_second_net_point( scene_chain const &Chain, std::size_t const Point, scene_suspension const &Suspension, double *Wire, double *Rope, bool &WireKnown, bool &RopeKnown ) {
    WireKnown = Suspension.has_net_b_wire;
    if( WireKnown ) { std::ranges::copy( Suspension.net_b_wire, Wire ); }
    else if( Suspension.has_wire_pair && single_contact( Chain ) ) {
        // dwa uchwyty przewodu i sieć z jednym przewodem: drugi uchwyt jest jej
        WireKnown = true;
        std::ranges::copy( Suspension.wire_pair[ 1 ], Wire );
    }
    if( held_rope( Chain, Point, Rope ) ) { return; }
    rope_of( Suspension.data, Rope );
    RopeKnown = Suspension.has_net_b_rope;
    if( RopeKnown ) { std::ranges::copy( Suspension.net_b_rope, Rope ); }
}

// druga sieć podwieszenia, z jednym przewodem, w innym łańcuchu
bool
single_second_net( scene_suspension const &Suspension ) {
    auto const other { std::ranges::find_if( Chains, [ &Suspension ]( scene_chain const &C ) {
        return false == C.removed && C.file == Suspension.file && std::ranges::find( C.data.second_net, Suspension.data.name ) != C.data.second_net.end(); } ) };
    return other != Chains.end() && single_contact( *other );
}

// punkt podwieszenia, na którym łańcuch jest pierwszą siecią (Wire - uchwyt przewodów wysięgnika)
void
raw_first_net_point( scene_chain const &Chain, std::size_t const Point, scene_suspension const &Suspension, double *Wire, double *Rope, bool &WireKnown ) {
    // pierwsza sieć z jednym przewodem na wysięgniku z dwoma uchwytami przewodu, którego drugą sieć (też z jednym przewodem) ma inny
    // łańcuch: przewód w pierwszym uchwycie
    if( Suspension.has_wire_pair && single_contact( Chain ) && single_second_net( Suspension ) ) { std::ranges::copy( Suspension.wire_pair[ 0 ], Wire ); }
    if( wires_pass( Chain, Point, Suspension.data ) ) { WireKnown = false; }
    // lina nośna z innego wysięgnika (rozstawione, sama lina): gdy go nie ma, z tego samego (obróconego z temperaturą)
    if( held_rope( Chain, Point, Rope ) ) { return; }
    rope_of( Suspension.data, Rope );
    for( int i = 0; i < 3; ++i ) { Rope[ i ] += Suspension.swing_rope[ i ]; }
}

// the clamped end of the contact wires at a section break (the point Point of the chain): by the wires of the other chain, wherever they run now,
// on the side of the lifted end; anywhere else Wire stays as it is
double constexpr kBreakClampBeside { 0.08 };    // m, the holes of the clamp 5320 are that far apart
// ... from the nearer one of two wires; from the middle of the wires of the chain
double
break_beside( scene_chain const &Chain ) {
    auto const *type { Chain.data.type.empty() ? nullptr : catenary::types().find( Chain.data.type ) };
    return kBreakClampBeside + ( type != nullptr && type->type.contact_count > 1 ? 0.5 * type->contact_spacing : 0.0 );
}

// ... the contact wires at a point of a chain as it holds them, with no wires hung between its neighbours and nothing moved by a section break
// (the clamped ends of the two chains would ask each other, without an end when a file has both breaks at the same end)
bool
break_wire( scene_chain const &Chain, std::size_t const Point, std::array<double, 3> &Wire ) {
    std::array<double, 3> rope;
    bool anchored;
    bool wireknown;
    bool ropeknown;
    return raw_held_point( Chain, Point, Wire.data(), rope.data(), anchored, wireknown, ropeknown );
}

// how far past the mast the clamp of the lifted wires is: where they come beside the wires of the other chain going straight on from the break, on
// their own side of them, so that on a curve they don't cross them (Jan 2027-01-01); going away from them - at Farthest. Gap: the distance of the
// lifted wires from those at the mast, Closing: by how much a metre they come nearer, Beside: where they are clamped
double
break_clamp_distance( double const Gap, double const Closing, double const Beside, double const Farthest ) {
    double constexpr nearest { 8.0 };       // m, the cord and the dropper before the clamp fit (an ASSUMPTION)
    if( Gap > Beside && Closing * Farthest < Gap - Beside ) { return Farthest; }
    return std::min( Farthest, Gap > Beside ? std::max( nearest, ( Gap - Beside ) / Closing ) : nearest );
}

// the wires about the mast where they are lifted to those of the other chain: the lifted ones there and at the mast before it, and the ends of the
// span of the other chain which begins at that mast
struct break_lift {
    std::array<double, 3> lifted;
    std::array<double, 3> before;
    std::array<double, 3> from;
    std::array<double, 3> to;
};
std::optional<break_lift>
break_lift_at( scene_chain const &Chain, scene_chain const &Other, break_layout const &Met ) {
    auto const first { Met.end == 0 };
    auto const mast { first ? Met.pole : Met.clamped };
    auto const &names { Other.data.suspensions };
    auto const found { std::ranges::find( names, Chain.data.suspensions[ mast - ( Chain.data.anchor_start.empty() ? 0u : 1u ) ] ) };
    if( found == names.end() ) { return std::nullopt; }
    auto const met_at { static_cast<std::size_t>( found - names.begin() ) + ( Other.data.anchor_start.empty() ? 0u : 1u ) };
    if( first && met_at == 0 ) { return std::nullopt; }
    break_lift lift;
    if( false == break_wire( Chain, mast, lift.lifted ) || false == break_wire( Chain, first ? Met.pole + 2 : Met.pole, lift.before )
     || false == break_wire( Other, met_at, lift.from ) || false == break_wire( Other, first ? met_at - 1 : met_at + 1, lift.to ) ) { return std::nullopt; }
    return lift;
}

// the clamp is in the span of the other chain which begins at the mast where the wires are lifted
void
break_clamp_on( scene_chain const &Other, break_lift const &Lift, double *Wire ) {
    auto const plan = []( std::array<double, 3> const &P ) { return glm::dvec2 { P[ 0 ], P[ 2 ] }; };
    auto const &[ lifted, before, a, b ] { Lift };
    auto const length { glm::length( plan( b ) - plan( a ) ) };
    auto const run { plan( lifted ) - plan( before ) };
    if( length < 1.0 || glm::length( run ) < 1.0 ) { return; }
    auto const way { ( plan( b ) - plan( a ) ) / length };
    glm::dvec2 const across { -way.y, way.x };
    auto const gap { glm::dot( plan( lifted ) - plan( a ), across ) };
    auto const side { gap < 0.0 ? -1.0 : 1.0 };
    auto const closing { -side * glm::dot( run, across ) / std::max( 1.0, glm::dot( run, way ) ) };
    // (the place of the card, before the clamps of the next mast)
    auto const farthest { std::min( glm::dot( glm::dvec2 { Wire[ 0 ], Wire[ 2 ] } - plan( a ), way ), std::max( 0.5 * length, length - 3.0 ) ) };
    auto const t { break_clamp_distance( std::abs( gap ), closing, break_beside( Other ), farthest ) / length };
    auto const beside { side * break_beside( Other ) };
    Wire[ 0 ] = std::lerp( a[ 0 ], b[ 0 ], t ) + across.x * beside;
    Wire[ 1 ] = std::lerp( a[ 1 ], b[ 1 ], t );
    Wire[ 2 ] = std::lerp( a[ 2 ], b[ 2 ], t ) + across.y * beside;
}

void
break_clamp_point( scene_chain const &Chain, std::size_t const Point, double *Wire ) {
    for( std::size_t end = 0; end < 2; ++end ) {
        auto const met { section_break_at( Chain, end ) };
        if( false == met.has_value() || Point != ( end == 0 ? 0 : met->clamped + 1 ) ) { continue; }
        auto const *other { break_other( Chain, end ) };
        if( other == nullptr ) { return; }
        if( auto const lift { break_lift_at( Chain, *other, *met ) }; lift.has_value() ) { break_clamp_on( *other, *lift, Wire ); }
        return;
    }
}

// the contact wires of a section break halfway between its masts: in the plan straight between them, at the height of the point
void
break_middle_point( scene_chain const &Chain, std::size_t const Point, double *Wire ) {
    for( std::size_t end = 0; end < 2; ++end ) {
        auto const met { section_break_at( Chain, end ) };
        if( false == met.has_value() || Point != met->pole + 1 ) { continue; }
        std::array<double, 3> a;
        std::array<double, 3> b;
        if( false == break_wire( Chain, met->pole, a ) || false == break_wire( Chain, met->pole + 2, b ) ) { return; }
        glm::dvec2 const from { a[ 0 ], a[ 2 ] };
        auto const way { glm::dvec2 { b[ 0 ], b[ 2 ] } - from };
        if( glm::length( way ) < 1.0 ) { return; }
        auto const t { std::clamp( glm::dot( glm::dvec2 { Wire[ 0 ], Wire[ 2 ] } - from, way ) / glm::dot( way, way ), 0.0, 1.0 ) };
        Wire[ 0 ] = from.x + way.x * t;
        Wire[ 2 ] = from.y + way.y * t;
        return;
    }
}

// punkt łańcucha bez rozwiązywania przewodu i liny przechodzących swobodnie: WireKnown / RopeKnown - false, gdy w tym miejscu nic ich
// nie trzyma (druga sieć wysięgnika bez tego uchwytu); Wire i Rope są wtedy przybliżone (w punkcie A wysięgnika). Without what a section
// break moves (raw_point)
bool
raw_held_point( scene_chain const &Chain, std::size_t Point, double *Wire, double *Rope, bool &Anchored, bool &WireKnown, bool &RopeKnown ) {
    auto const &data { Chain.data };
    Anchored = false;
    RopeKnown = true;
    WireKnown = true;
    std::string const *anchor { nullptr };
    if( false == data.anchor_start.empty() ) {
        if( Point == 0 ) { anchor = &data.anchor_start; }
        else { --Point; }
    }
    if( anchor == nullptr && Point >= data.suspensions.size() ) {
        if( Point != data.suspensions.size() || data.anchor_end.empty() ) { return false; }
        anchor = &data.anchor_end;
    }
    if( anchor != nullptr ) {
        Anchored = true;
        return raw_anchor_point( Chain.file, *anchor, Point == 0 && false == data.anchor_start.empty() ? data.anchor_start_contact : data.anchor_end_contact, Wire, Rope );
    }
    auto const index { suspension_named( Chain.file, data.suspensions[ Point ] ) };
    if( index >= Suspensions.size() || false == Suspensions[ index ].data.has_at ) { return false; }
    auto const &suspension { Suspensions[ index ] };
    std::ranges::copy( suspension.data.at, Wire );
    // wysięgnik obrócony od temperatury: uchwyt przewodów poszedł z nim
    for( int i = 0; i < 3; ++i ) { Wire[ i ] += suspension.swing_wire[ i ]; }
    if( second_net( Chain, Point ) ) { raw_second_net_point( Chain, Point, suspension, Wire, Rope, WireKnown, RopeKnown ); }
    else { raw_first_net_point( Chain, Point, suspension, Wire, Rope, WireKnown ); }
    return true;
}

// ... with the points of a section break where the other wires put them, and without the wires which the suspension lets go of
bool
raw_point( scene_chain const &Chain, std::size_t const Point, double *Wire, double *Rope, bool &Anchored, bool &WireKnown, bool &RopeKnown ) {
    if( false == raw_held_point( Chain, Point, Wire, Rope, Anchored, WireKnown, RopeKnown ) ) { return false; }
    if( Anchored ) { return true; }
    // a section break: the messenger wire of the outgoing chain begins in the clamp of the mast P1, the clamped end lies by the wires it is clamped to
    if( auto const start { section_break_at( Chain, 0 ) }; start.has_value() && Point == start->pole && false == RopeKnown ) {
        if( auto const index { suspension_named( Chain.file, listed_at( Chain, Point ) ) }; index < Suspensions.size() ) { rope_of( Suspensions[ index ].data, Rope ); }
        RopeKnown = true;
    }
    glm::dvec3 const listedwire { Wire[ 0 ], Wire[ 1 ], Wire[ 2 ] };
    break_clamp_point( Chain, Point, Wire );
    // the messenger wire of the span isn't drawn; over the clamp, so that none of it is left past the end of the contact wires
    Rope[ 0 ] += Wire[ 0 ] - listedwire.x;
    Rope[ 1 ] += Wire[ 1 ] - listedwire.y;
    Rope[ 2 ] += Wire[ 2 ] - listedwire.z;
    break_middle_point( Chain, Point, Wire );
    if( wire_free( Chain, Point, false ) ) { WireKnown = false; }
    if( wire_free( Chain, Point, true ) ) { RopeKnown = false; }
    return true;
}

// sieć łańcucha z jednym przewodem jezdnym (typ sieci znany)
bool
single_contact( scene_chain const &Chain ) {
    auto const *type { Chain.data.type.empty() ? nullptr : catenary::types().find( Chain.data.type ) };
    return type != nullptr && type->type.contact_count == 1;
}

// punkt Point łańcucha (miejsce na liście podwieszeń, bez kotwień) to druga sieć wysięgnika
bool
second_net( scene_chain const &Chain, std::size_t const Point ) {
    auto const &names { Chain.data.suspensions };
    return Point < names.size() && std::ranges::find( Chain.data.second_net, names[ Point ] ) != Chain.data.second_net.end();
}

// lina w miejscu Position, gdy jej wysięgnik (numer Holder) stoi na liście obok (rozstawione odciągi, Jan 2026-12-22): na prostej od
// niego do najbliższego punktu liny po tej samej stronie, za odciągami trzymanymi przez ten sam wysięgnik; false - nie stoi na liście
// albo dalej nie ma punktu
bool
rope_beside_holder( scene_chain const &Chain, std::size_t const Position, std::size_t const Holder, double *Rope ) {
    auto const &names { Chain.data.suspensions };
    auto const &holding { Suspensions[ Holder ] };
    auto const listed { std::ranges::find( names, holding.data.name ) };
    if( listed == names.end() ) { return false; }
    auto const step { listed - names.begin() > static_cast<std::ptrdiff_t>( Position ) ? -1 : 1 };
    auto outer { static_cast<long>( Position ) + step };
    while( outer >= 0 && outer < static_cast<long>( names.size() ) && rope_holder( Chain, static_cast<std::size_t>( outer ) ) == holding.data.name ) { outer += step; }
    auto const point { outer + ( Chain.data.anchor_start.empty() ? 0 : 1 ) };
    if( point < 0 || point >= static_cast<long>( chain_points( Chain ) ) ) { return false; }
    std::array<double, 3> wire { 0.0, 0.0, 0.0 };
    std::array<double, 3> ropenext { 0.0, 0.0, 0.0 };
    if( outer >= 0 && outer < static_cast<long>( names.size() ) ) {
        // punkt liny jego wysięgnika wprost (nie przez raw_point: dwa takie słupy obok siebie pytałyby się nawzajem)
        auto const index { suspension_named( Chain.file, rope_holder( Chain, static_cast<std::size_t>( outer ) ) ) };
        if( index >= Suspensions.size() || false == Suspensions[ index ].data.has_at ) { return false; }
        rope_of( Suspensions[ index ].data, ropenext.data() );
        std::ranges::copy( Suspensions[ index ].data.at, wire.begin() );
    }
    else {
        bool anchored;
        bool wireknown;
        if( bool ropeknown; false == raw_point( Chain, static_cast<std::size_t>( point ), wire.data(), ropenext.data(), anchored, wireknown, ropeknown ) ) { return false; }
    }
    early_messenger_point( Chain, static_cast<std::size_t>( point ), wire.data(), ropenext.data() );
    std::array<double, 3> ropehere;
    rope_of( holding.data, ropehere.data() );
    glm::dvec2 const way { ropenext[ 0 ] - ropehere[ 0 ], ropenext[ 2 ] - ropehere[ 2 ] };
    auto const own { suspension_named( Chain.file, names[ Position ] ) };
    auto const &at { Suspensions[ own ].data.at };
    auto const t { std::clamp( glm::dot( glm::dvec2 { at[ 0 ] - ropehere[ 0 ], at[ 2 ] - ropehere[ 2 ] }, way ) / std::max( glm::dot( way, way ), 1e-9 ), 0.0, 1.0 ) };
    for( std::size_t i = 0; i < 3; ++i ) { Rope[ i ] = ropehere[ i ] + ( ropenext[ i ] - ropehere[ i ] ) * t; }
    return true;
}

// lina nośna łańcucha w miejscu Position listy, gdy trzyma ją inny wysięgnik (messenger_from): punkt liny trzymającego,
// przesunięty wzdłuż łańcucha do miejsca tego podwieszenia, na wysokości liny trzymającego (rozstawione wysięgi pomocnicze
// 0167 i wysięgnik samej liny w osi słupa między nimi: lina idzie prosto przez siodło, linki obu wysięgów trafiają w nią).
// false, gdy linę trzyma to samo podwieszenie
bool
held_rope( scene_chain const &Chain, std::size_t const Position, double *Rope ) {
    auto const &names { Chain.data.suspensions };
    if( Position >= names.size() ) { return false; }
    auto const &holder { rope_holder( Chain, Position ) };
    if( holder == names[ Position ] ) { return false; }
    auto const own { suspension_named( Chain.file, names[ Position ] ) };
    auto const other { suspension_named( Chain.file, holder ) };
    if( own >= Suspensions.size() || other >= Suspensions.size() || false == Suspensions[ other ].data.has_at ) { return false; }
    auto const &listed { Suspensions[ own ].data };
    auto const &holding { Suspensions[ other ].data };
    if( rope_beside_holder( Chain, Position, other, Rope ) ) { return true; }
    rope_of( holding, Rope );
    // przesunięcie tylko, gdy ten sam wysięgnik trzyma linę także w sąsiednim punkcie listy (para wysięgów pomocniczych z
    // wysięgnikiem samej liny między nimi); sam jeden (rozstawione na konsoli) - lina łamie się w punkcie trzymającego
    if( auto const sameholder = [ & ]( std::size_t const K ) { return K < names.size() && K != Position && rope_holder( Chain, K ) == holder; }; false == sameholder( Position + 1 ) && ( Position == 0 || false == sameholder( Position - 1 ) ) ) { return true; }
    // kierunek łańcucha w tym miejscu: od poprzedniego do następnego podwieszenia listy
    auto const at = [ & ]( std::size_t const K ) {
        auto const index { suspension_named( Chain.file, names[ K ] ) };
        auto const &data { index < Suspensions.size() && Suspensions[ index ].data.has_at ? Suspensions[ index ].data : listed };
        return glm::dvec2 { data.at[ 0 ], data.at[ 2 ] };
    };
    auto const way { at( Position + 1 < names.size() ? Position + 1 : Position ) - at( Position > 0 ? Position - 1 : Position ) };
    if( glm::length( way ) < 0.1 ) { return true; }
    auto const along { glm::normalize( way ) };
    auto const shift { along * glm::dot( glm::dvec2 { listed.at[ 0 ] - holding.at[ 0 ], listed.at[ 2 ] - holding.at[ 2 ] }, along ) };
    Rope[ 0 ] += shift.x;
    Rope[ 2 ] += shift.y;
    return true;
}

// to samo dla podwieszenia Index (pierwszy łańcuch jego pliku, w którym linę w jego miejscu trzyma inny wysięgnik)
bool
held_rope_at( std::size_t const Index, glm::dvec3 &Rope ) {
    if( Index >= Suspensions.size() || Suspensions[ Index ].data.name.empty() ) { return false; }
    auto const &name { Suspensions[ Index ].data.name };
    for( auto const &chain : Chains ) {
        if( chain.removed || chain.file != Suspensions[ Index ].file ) { continue; }
        auto const &names { chain.data.suspensions };
        auto const found { std::ranges::find( names, name ) };
        if( found == names.end() ) { continue; }
        // łańcuch drugiej sieci: jego lina nie jest liną, którą składa ten wysięgnik
        if( std::ranges::find( chain.data.second_net, name ) != chain.data.second_net.end() ) { continue; }
        std::array<double, 3> point;
        if( held_rope( chain, static_cast<std::size_t>( found - names.begin() ), point.data() ) ) {
            // uchwyt liny wyżej (wysięgnik samej liny ponad tym, "Messenger holder higher"): ten wysięgnik zostaje przy swojej linie;
            // inaczej sięgałby liną o tyle w górę i rozjeżdżał się (Jan 2026-10-30). Tylko trzymający na tej samej wysokości
            // (rozstawione, wysięgi pomocnicze) prowadzi linki tego. Linka 0167 idzie do liny, jakkolwiek wysoko ona wisi (Jan 2026-12-26)
            std::array<double, 3> own;
            rope_of( Suspensions[ Index ].data, own.data() );
            if( std::abs( point[ 1 ] - own[ 1 ] ) > 0.15 && false == steady_only_entry( Suspensions[ Index ].data ) ) { continue; }
            Rope = glm::dvec3 { point[ 0 ], point[ 1 ], point[ 2 ] };
            return true;
        }
    }
    return false;
}

// odległości punktów łańcucha od jego początku; false - któregoś punktu nie ma
bool
chain_distances( scene_chain const &Chain, std::vector<double> &Along ) {
    std::array<double, 3> previous;
    std::array<double, 3> wire;
    std::array<double, 3> rope;
    bool anchored;
    for( std::size_t point = 0; point < Along.size(); ++point ) {
        if( false == chain_point( Chain, point, wire.data(), rope.data(), anchored ) ) { return false; }
        if( point > 0 ) { Along[ point ] = Along[ point - 1 ] + std::hypot( wire[ 0 ] - previous[ 0 ], wire[ 2 ] - previous[ 2 ] ); }
        std::ranges::copy( wire, previous.begin() );
    }
    return true;
}

// punkt łańcucha z kotwieniem środkowym; bez niego - Points
std::size_t
chain_centre( scene_chain const &Chain, std::size_t const Points ) {
    if( Chain.data.middle.empty() ) { return Points; }
    auto const &names { Chain.data.suspensions };
    auto const found { std::ranges::find( names, Chain.data.middle ) };
    if( found == names.end() ) { return Points; }
    return static_cast<std::size_t>( found - names.begin() ) + ( Chain.data.anchor_start.empty() ? 0u : 1u );
}

// kotwienie z niepełnym stosem ciężarów na końcu łańcucha; brak - nullptr
scene_anchor const *
pulling_anchor( scene_chain const &Chain, std::string const &Name ) {
    if( Name.empty() ) { return nullptr; }
    auto const *anchor { anchor_named( Chain.file, Name ) };
    return anchor != nullptr && anchor->solved && false == anchor->result.grounded && false == ( anchor->result.nominal_tension <= 0.0 ) ? anchor : nullptr;
}

// naciąg przęsła k jako część naciągu typu sieci, wg bliższego kotwienia z niepełnym stosem ciężarów; Along - odległości punktów
// łańcucha od jego początku
double
span_tension_ratio( scene_chain const &Chain, std::size_t const Span, std::vector<double> const &Along ) {
    // odległości wzdłuż łańcucha od początku do środka przęsła i od środka przęsła do końca
    auto const middle { 0.5 * ( Along[ Span ] + Along[ Span + 1 ] ) };
    // kotwienie środkowe dzieli łańcuch: przęsło dostaje naciąg tylko od kotwienia po swojej stronie
    auto const centre { chain_centre( Chain, Along.size() ) };
    double best { 1e30 };
    double ratio { 1.0 };
    for( auto const end : { 0, 1 } ) {
        if( centre < Along.size() && ( end == 0 ? Span >= centre : Span + 1 <= centre ) ) { continue; }
        auto const *anchor { pulling_anchor( Chain, end == 0 ? Chain.data.anchor_start : Chain.data.anchor_end ) };
        if( anchor == nullptr ) { continue; }
        auto const reach { end == 0 ? middle : Along.back() - middle };
        if( reach > anchor->data.distance || reach >= best ) { continue; }
        best = reach;
        ratio = anchor->result.tension / anchor->result.nominal_tension;
    }
    return ratio;
}

// naciąg przęsła k łańcucha od kotwienia z niepełnym stosem ciężarów (daN): przęsła od tego kotwienia do kotwienia
// środkowego albo stałego (distance wzdłuż łańcucha); false, gdy przęsło ma naciąg typu sieci. Bliższe kotwienie wygrywa,
// ciężary na gruncie zostawiają naciąg typu (sieć bez naciągu urządzenia nie da się policzyć)
bool
span_tension( scene_chain const &Chain, std::size_t const Span, double &Messenger, double &Contact ) {
    auto const *type { Chain.data.type.empty() ? nullptr : catenary::types().find( span_type( Chain, Span ) ) };
    if( type == nullptr ) { return false; }
    auto const points { chain_points( Chain ) };
    if( Span + 1 >= points ) { return false; }
    std::vector along( points, 0.0 );
    if( false == chain_distances( Chain, along ) ) { return false; }
    auto const ratio { span_tension_ratio( Chain, Span, along ) };
    if( std::abs( ratio - 1.0 ) < 1e-3 || ratio <= 0.0 ) { return false; }
    Messenger = 0.1 * type->type.messenger_tension * ratio;
    Contact = 0.1 * type->type.contact_tension * ratio;
    return true;
}

std::string span_parallel( scene_chain const &Chain, std::size_t Span, double const *WireA, double const *WireB );
std::string span_name( scene_chain const &Chain, std::size_t Span );
// bieżnia wspólna ustawiona ręcznie dla przęsła k (wpis "shared"): 1 włączona, 0 wyłączona, -1 bez wpisu (wykrywana sama)
int
span_shared( scene_chain const &Chain, std::size_t const Span ) {
    auto const &data { Chain.data };
    if( data.shared.empty() ) { return -1; }
    auto const offset { data.anchor_start.empty() ? std::size_t { 0 } : std::size_t { 1 } };
    std::string key;
    if( Span < offset ) { key = "start"; }
    else if( Span - offset < data.suspensions.size() ) { key = data.suspensions[ Span - offset ]; }
    for( auto const &[ point, shared ] : data.shared ) { if( point == key ) { return shared ? 1 : 0; } }
    return -1;
}
std::string section_gap_text( scene_chain const &Chain, std::size_t Span, double const *WireA, double const *WireB );
bool point_no_y( scene_chain const &Chain, std::size_t Point );
// izolatory sekcyjne: przęsła za przęsłem z izolatorem zasila jego zasilacz (przęsło z izolatorem jeszcze ten sprzed niego -
// ZAŁOŻENIE: przęsło nie jest dzielone, granica elektryczna na jego końcu)
std::string
span_power( catenary::chain const &Data, std::size_t const Span ) {
    auto power { Data.power };
    auto const offset { Data.anchor_start.empty() ? 0u : 1u };
    std::size_t last { 0 };
    for( auto const &insulator : Data.insulators ) {
        auto const found { std::ranges::find( Data.suspensions, insulator.after ) };
        if( found == Data.suspensions.end() ) { continue; }
        auto const span { static_cast<std::size_t>( found - Data.suspensions.begin() ) + offset };
        // the nearest insulator before the span, whatever the order of the entries; one which gives no supply goes back to that of the
        // chain (catenary::chain::section_insulator), as the editor shows it (catenary_chain_insulators())
        if( span < Span && span >= last ) {
            power = ( insulator.power.empty() ? Data.power : insulator.power );
            last = span;
        }
    }
    return power;
}

// ramiona 6207/6208 na końcu przęsła: przewody szerzej w uchwytach (pierwsza sieć wysięgnika, sieć dwuprzewodowa)
std::string
span_spread_text( scene_chain const &Chain, std::size_t const Span ) {
    if( single_contact( Chain ) || span_pair( Chain, Span ) != 0 ) { return {}; }
    auto const &data { Chain.data };
    auto const offset { data.anchor_start.empty() ? 0u : 1u };
    std::string text;
    for( auto const end : { 0, 1 } ) {
        auto const point { Span + end };
        if( point < offset || point - offset >= data.suspensions.size() || second_net( Chain, point - offset ) ) { continue; }
        auto const index { suspension_named( Chain.file, data.suspensions[ point - offset ] ) };
        if( index < Suspensions.size() && Suspensions[ index ].contact_spread > 0.0 ) {
            text += std::string( " spread " ) + ( end == 0 ? "start " : "end " ) + text_number( Suspensions[ index ].contact_spread, 3 );
        }
    }
    return text;
}

// the suspension at the point Point of a chain with two messenger wires, where the lower one has a clamp of its own; nullptr - it has none
scene_suspension const *
low_rope_at( scene_chain const &Chain, std::size_t const Point ) {
    auto const name { listed_at( Chain, Point ) };
    if( name.empty() || Chain.data.type.empty() ) { return nullptr; }
    auto const index { suspension_named( Chain.file, name ) };
    if( index >= Suspensions.size() || false == Suspensions[ index ].has_low_rope ) { return nullptr; }
    auto const *type { catenary::types().find( Chain.data.type ) };
    return type != nullptr && type->type.messenger_count > 1 ? &Suspensions[ index ] : nullptr;
}

// kotwienie z dwiema liniami: dolna lina przęsła kończy się na swoim uchwycie krańcowym. End: 0 - początek łańcucha, 1 - koniec;
// Anchored - przęsło dochodzi tam do kotwienia
std::string
span_rope2_text( scene_chain const &Chain, std::size_t const Span, std::size_t const End, bool const Anchored ) {
    // a suspension with a clamp of its own for the lower messenger wire
    if( auto const *held { low_rope_at( Chain, Span + End ) }; held != nullptr && span_pair( Chain, Span ) == 0 ) {
        return std::format( " rope2 {} {}", End == 0 ? "start" : "end", point_text( held->low_rope.data() ) );
    }
    if( false == ( messenger_ends_early( Chain, End ) ? messenger_drop_span( Chain, Span, End ) : Anchored ) ) { return {}; }
    auto const *anchor { anchor_named( Chain.file, End == 0 ? Chain.data.anchor_start : Chain.data.anchor_end ) };
    if( anchor == nullptr || false == anchor->has_messenger2 || span_pair( Chain, Span ) != 0 ) { return {}; }
    return std::format( " rope2 {} {}", End == 0 ? "start" : "end", point_text( anchor->messenger2.data() ) );
}

// the end of a span with one pair of the wires alone, at the suspension from which it goes on: its wires as they lie beside those of the other pair
void
pair_point( scene_chain const &Chain, std::size_t const Span, std::size_t const Point, glm::dvec2 const &Way, double *Wire, double *Rope ) {
    auto const number { span_pair( Chain, Span ) };
    if( auto const name { listed_at( Chain, Point ) }; number == 0 || std::ranges::none_of( Chain.data.pairs, [ &name ]( auto const &Pair ) { return Pair.from == name; } ) ) { return; }
    auto const *type { catenary::types().find( Chain.data.type ) };
    if( type == nullptr || glm::length( Way ) < 1e-6 ) { return; }
    auto const side { glm::normalize( glm::dvec2 { Way.y, -Way.x } ) * ( number == 1 ? -0.5 : 0.5 ) * type->contact_spacing };
    Wire[ 0 ] += side.x;
    Wire[ 2 ] += side.y;
    if( number == 2 ) { Rope[ 1 ] -= type->type.messenger_stack; }
}

// the power supply of the span: past the insulators of a section break the wires belong to the other chain
std::string
break_power( scene_chain const &Chain, std::size_t const Span ) {
    for( std::size_t end = 0; end < 2; ++end ) {
        if( auto const met { section_break_at( Chain, end ) }; met.has_value() && met->clamped == Span ) {
            if( auto const *other { break_other( Chain, end ) }; other != nullptr ) { return span_power( other->data, end == 0 ? chain_points( *other ) : 0 ); }
        }
    }
    return span_power( Chain.data, Span );
}

// treść wpisu node traction dla przęsła k łańcucha; pusta, gdy brakuje podwieszenia. Przęsło do kotwienia bez wieszaków
std::string
span_body( scene_chain const &Chain, std::size_t const Span ) {
    auto const &data { Chain.data };
    if( Span + 1 >= chain_points( Chain ) ) { return {}; }
    std::array<double, 3> wirea;
    std::array<double, 3> wireb;
    std::array<double, 3> ropea;
    std::array<double, 3> ropeb;
    bool anchoreda;
    bool anchoredb;
    if( false == chain_point( Chain, Span, wirea.data(), ropea.data(), anchoreda ) || false == chain_point( Chain, Span + 1, wireb.data(), ropeb.data(), anchoredb ) ) { return {}; }
    auto const paired { span_pair( Chain, Span ) != 0 };
    if( glm::dvec2 const way { wireb[ 0 ] - wirea[ 0 ], wireb[ 2 ] - wirea[ 2 ] }; paired ) {
        pair_point( Chain, Span, Span, way, wirea.data(), ropea.data() );
        pair_point( Chain, Span, Span + 1, way, wireb.data(), ropeb.data() );
    }
    std::string body { std::format( "{} {} {} {} {} {} {}\n", break_power( Chain, Span ), text_number( data.voltage, 1 ), text_number( data.current, 1 ), text_number( data.resistivity, 4 ),
                                 data.material, text_number( data.thickness, 2 ), data.state ) };
    body += point_text( wirea.data() ) + "\n" + point_text( wireb.data() ) + "\n" + point_text( ropea.data() ) + "\n" + point_text( ropeb.data() ) + "\n";
    // do kotwienia (także samej liny, na słupie wysięgnika samych przewodów) bez wieszaków
    auto const dropping { messenger_drop_span( Chain, Span, 0 ) || messenger_drop_span( Chain, Span, 1 ) };
    auto const contactonly { contact_only_span( Chain, Span ) || break_contact_only( Chain, Span ) };
    auto const spacing { anchoreda || anchoredb || dropping || break_contact_only( Chain, Span ) ? 0.0 : data.hangers[ 1 ] };
    body += std::format( "{} {} {} {} vis", text_number( data.hangers[ 0 ], 3 ), text_number( spacing, 3 ), paired || break_clamped( Chain, Span ) ? 1 : static_cast<int>( data.hangers[ 2 ] ), text_number( data.hangers[ 3 ], 3 ) );
    if( false == data.type.empty() ) {
        body += " type " + span_type( Chain, Span );
        // brakujące ciężary w kotwieniu: mniejszy naciąg, większy zwis (starsze wersje symulatora pomijają ten dopisek)
        double messenger;
        double contact;
        if( span_tension( Chain, Span, messenger, contact ) ) { body += " tension " + text_number( messenger, 0 ) + " " + text_number( contact, 0 ); }
    }
    // bieżnia wspólna: przęsło naprężenia (drugi łańcuch obok) i przewody nad rozjazdem (drugi łańcuch krzyżuje się z tym w zasięgu
    // ślizgu), także przęsła do kotwienia; ręcznie wpisem "shared" (on - choćby samo ze sobą, off - nigdy)
    auto parallel { span_parallel( Chain, Span, wirea.data(), wireb.data() ) };
    if( parallel.empty() && span_shared( Chain, Span ) == 1 ) { parallel = span_name( Chain, Span ); }
    if( false == parallel.empty() ) { body += " parallel " + parallel; }
    body += span_spread_text( Chain, Span );
    // słup bez Y na końcu przęsła
    if( point_no_y( Chain, Span ) ) { body += " noy start"; }
    if( point_no_y( Chain, Span + 1 ) ) { body += " noy end"; }
    // przęsło przedzielone odciągiem sieci: wieszaki i linka Y wg całej rozpiętości między podwieszeniami
    std::size_t first;
    std::size_t last;
    double start;
    if( double full; pulloff_run( Chain, Span, first, last, start, full ) ) { body += " pull " + text_number( start, 3 ) + " " + text_number( full, 3 ); }
    body += span_rope2_text( Chain, Span, 0, anchoreda );
    body += span_rope2_text( Chain, Span, 1, anchoredb );
    // droppers by the last suspension of a long span to an anchoring, where both the messenger and the contact wires go to it
    if( auto const length { std::hypot( wireb[ 0 ] - wirea[ 0 ], wireb[ 2 ] - wirea[ 2 ] ) }; anchoreda != anchoredb && false == dropping && false == contact_only_span( Chain, Span )
     && false == catenary::anchor_dropper_places( length, anchoreda ).empty() ) {
        body += anchoreda ? " anchored start" : " anchored end";
    }
    // izolator sekcyjny: przewody i lina nie rysowane w jego miejscu
    body += section_gap_text( Chain, Span, wirea.data(), wireb.data() );
    // za wysięgnikiem samych przewodów liny już nie ma: w całości w przerwie (ostatni dopisek "gap messenger" się liczy)
    if( contactonly ) {
        body += " gap messenger -10 " + text_number( std::hypot( wireb[ 0 ] - wirea[ 0 ], wireb[ 2 ] - wirea[ 2 ] ) + 10.0, 3 );
    }
    return body + " endtraction";
}

std::string
span_name( scene_chain const &Chain, std::size_t const Span ) {
    if( Chain.data.name.empty() ) { return std::string( "none" ); }
    // małymi literami (użytkownik 2026-12-13: łańcuch nazwany "Turow-Kucelinka_T1_L2" - przęsło naprężenia go nie znajdowało): wskazanie
    // "parallel" innego przęsła parser czyta małymi literami, a przęsło nazwane z wielkimi nie było pod tą nazwą
    auto name { std::format( "{}_{}", Chain.data.name, Span + 1 ) };
    std::ranges::transform( name, name.begin(), []( unsigned char const C ) { return static_cast<char>( std::tolower( C ) ); } );
    return name;
}

// przęsła naprężenia: przęsło innego łańcucha biegnące przy tym to część wspólna - bieżnia wspólna ("parallel"). Szukane wśród gotowych
// przęseł (TTraction) łańcuchów. Oba końce przewodu tego przęsła do kOverlapReach w poprzek od przewodu tamtego (w planie) i do 1 m
// w pionie, a przęsła zachodzą na siebie wzdłuż co najmniej w kOverlapAlong krótszego. Końce nie muszą być naprzeciw siebie: przy
// wysięgnikach rozstawionych (konsola 4890) punkty zawieszenia obu łańcuchów są przesunięte wzdłuż toru (Jan 2026-10-30: przęsło
// naprężenia się nie wykrywało)
double constexpr kOverlapReach { 0.8 };
double constexpr kOverlapAlong { 0.5 };   // Jan 2026-12-06: było 0,7 - bieżnie wspólne na lk61 zachodzą na ok. 63%

struct overlap_fit {
    double across { 1e9 };      // większa z odległości w poprzek obu końców, m
    double height { 1e9 };      // większa z różnic wysokości, m
    double along { 0.0 };       // część krótszego przęsła, na której zachodzą na siebie
};

overlap_fit
overlap_measure( glm::dvec3 const &A1, glm::dvec3 const &A2, glm::dvec3 const &B1, glm::dvec3 const &B2 ) {
    overlap_fit fit;
    glm::dvec2 const b1 { B1.x, B1.z };
    glm::dvec2 const b2 { B2.x, B2.z };
    glm::dvec2 const a1 { A1.x, A1.z };
    glm::dvec2 const a2 { A2.x, A2.z };
    auto const db { b2 - b1 };
    auto const lengthb { glm::length( db ) };
    auto const lengtha { glm::length( a2 - a1 ) };
    if( lengthb < 1.0 || lengtha < 1.0 ) { return fit; }
    auto const dir { db / lengthb };
    fit.across = 0.0; fit.height = 0.0;
    std::array<double, 2> t;
    int k { 0 };
    for( auto const *point : { &A1, &A2 } ) {
        glm::dvec2 const p { point->x, point->z };
        auto const along { glm::dot( p - b1, dir ) };
        auto const across { std::abs( dir.x * ( p.y - b1.y ) - dir.y * ( p.x - b1.x ) ) };
        auto const u { std::clamp( along / lengthb, 0.0, 1.0 ) };
        fit.across = std::max( fit.across, across );
        fit.height = std::max( fit.height, std::abs( point->y - ( B1.y + ( B2.y - B1.y ) * u ) ) );
        t[ k++ ] = along;
    }
    auto const shared { std::min( std::max( t[ 0 ], t[ 1 ] ), lengthb ) - std::max( std::min( t[ 0 ], t[ 1 ] ), 0.0 ) };
    fit.along = std::max( shared, 0.0 ) / std::min( lengtha, lengthb );
    return fit;
}

bool
overlap_ends( glm::dvec3 const &A1, glm::dvec3 const &A2, glm::dvec3 const &B1, glm::dvec3 const &B2 ) {
    auto const fit { overlap_measure( A1, A2, B1, B2 ) };
    return fit.across < kOverlapReach && fit.height < 1.0 && fit.along >= kOverlapAlong;
}

// nad rozjazdem / skrzyżowaniem sieci: przewody dwóch przęseł zbliżają się w planie na zasięg ślizgu (kCrossingReach, pół ślizgu 1,95 m)
// przy różnicy wysokości do kCrossingHeight. Wtedy pantograf może przejść z jednego na drugi i musi co chwilę szukać najniższego;
// bez tego trzymał się przewodu uciekającego w górę do kotwienia, dopóki nie wyjechał spod ślizgu (Jan 2026-11-04: „prawie łamie”)
double constexpr kCrossingReach { 0.98 };
double constexpr kCrossingHeight { 1.0 };

bool
crossing_ends( glm::dvec3 const &A1, glm::dvec3 const &A2, glm::dvec3 const &B1, glm::dvec3 const &B2 ) {
    glm::dvec2 const b1 { B1.x, B1.z };
    glm::dvec2 const b2 { B2.x, B2.z };
    auto const db { b2 - b1 };
    auto const lengthb2 { glm::dot( db, db ) };
    if( lengthb2 < 1.0 ) { return false; }
    // obwiednie w planie z zapasem: większość par odpada od razu
    auto const lo = []( double P, double Q ) { return std::min( P, Q ) - kCrossingReach; };
    if( auto const hi = []( double P, double Q ) { return std::max( P, Q ) + kCrossingReach; };
        std::max( A1.x, A2.x ) < lo( B1.x, B2.x ) || std::min( A1.x, A2.x ) > hi( B1.x, B2.x )
     || std::max( A1.z, A2.z ) < lo( B1.z, B2.z ) || std::min( A1.z, A2.z ) > hi( B1.z, B2.z ) ) { return false; }
    auto const length { glm::length( glm::dvec2 { A2.x - A1.x, A2.z - A1.z } ) };
    auto const steps { std::max( 4, static_cast<int>( length / 0.5 ) ) };
    for( int k = 0; k <= steps; ++k ) {
        auto const point { A1 + ( A2 - A1 ) * ( static_cast<double>( k ) / steps ) };
        glm::dvec2 const p { point.x, point.z };
        auto const u { std::clamp( glm::dot( p - b1, db ) / lengthb2, 0.0, 1.0 ) };
        if( glm::length( p - ( b1 + db * u ) ) < kCrossingReach && std::abs( point.y - ( B1.y + ( B2.y - B1.y ) * u ) ) < kCrossingHeight ) { return true; }
    }
    return false;
}

// whether the wires from A1 to A2 and from B1 to B2 can't come within Reach of each other in plan, by their bounding boxes.
// Neither overlap_ends() nor crossing_ends() holds for such: both need a point of one wire that close to the other
bool
apart_in_plan( glm::dvec3 const &A1, glm::dvec3 const &A2, glm::dvec3 const &B1, glm::dvec3 const &B2, double const Reach ) {
    return std::max( A1.x, A2.x ) + Reach < std::min( B1.x, B2.x ) || std::min( A1.x, A2.x ) - Reach > std::max( B1.x, B2.x )
        || std::max( A1.z, A2.z ) + Reach < std::min( B1.z, B2.z ) || std::min( A1.z, A2.z ) - Reach > std::max( B1.z, B2.z );
}

// a margin over the reaches of both
double constexpr kApartReach { std::max( kOverlapReach, kCrossingReach ) + 1.0 };

// no span of the chain can overlap or cross the wire from A to B
bool
spans_apart( scene_chain const &Chain, glm::dvec3 const &A, glm::dvec3 const &B ) {
    return apart_in_plan( A, B, Chain.spans_low, Chain.spans_high, kApartReach );
}

// the box of the spans as they are now, after one of them was made or read anew
void
measure_spans( scene_chain &Chain ) {
    Chain.spans_low = glm::dvec3 { std::numeric_limits<double>::max() };
    Chain.spans_high = glm::dvec3 { std::numeric_limits<double>::lowest() };
    for( auto const *span : Chain.spans ) {
        if( span == nullptr ) { continue; }
        for( auto const end : { 0, 1 } ) {
            Chain.spans_low = glm::min( Chain.spans_low, span->SceneryPoint( end ) );
            Chain.spans_high = glm::max( Chain.spans_high, span->SceneryPoint( end ) );
        }
    }
}

// przęsła innych łańcuchów, które w planie zbliżają się do przewodu danego przęsła (skrzyżowania nad rozjazdami, ogranicznik 33-0561;
// sam ogranicznik i warunek wysokości 0-3 cm liczy przęsło z prawdziwego przebiegu przewodów)
std::vector<TTraction *>
crossing_candidates( TTraction const &Span ) {
    std::vector<TTraction *> result;
    for( auto const &chain : Chains ) {
        if( chain.removed || chain.data.dismantled > 0 || spans_apart( chain, Span.SceneryPoint( 0 ), Span.SceneryPoint( 1 ) )
         || std::ranges::find( chain.spans, &Span ) != chain.spans.end() ) { continue; }
        for( auto *other : chain.spans ) {
            if( other == nullptr ) { continue; }
            if( crossing_ends( Span.SceneryPoint( 0 ), Span.SceneryPoint( 1 ), other->SceneryPoint( 0 ), other->SceneryPoint( 1 ) ) ) { result.push_back( other ); }
        }
    }
    return result;
}
bool const CrossingCandidatesSet { []() { catenary_crossing_hook() = &crossing_candidates; return true; }() };

// przęsło innego łańcucha biegnące przy przewodzie od A do B (przęsło naprężenia) albo krzyżujące się z nim w zasięgu ślizgu (rozjazd);
// nullptr gdy żadne. Except: łańcuch, którego się nie bierze. Crossing: także krzyżujące się (dla bieżni wspólnej; przęsła wyłączone
// ręcznie "shared ... off" pomijane); bez niego tylko przęsła naprężenia (łączniki, panel)
TTraction *
overlap_span( glm::dvec3 const &A, glm::dvec3 const &B, std::size_t const Except, bool const Crossing = false ) {
    TTraction *crossing { nullptr };
    for( std::size_t chain = 0; chain < Chains.size(); ++chain ) {
        if( chain == Except || Chains[ chain ].removed || Chains[ chain ].data.dismantled > 0 || spans_apart( Chains[ chain ], A, B ) ) { continue; }
        for( std::size_t index = 0; index < Chains[ chain ].spans.size(); ++index ) {
            auto *span { Chains[ chain ].spans[ index ] };
            if( span == nullptr || ( Crossing && span_shared( Chains[ chain ], index ) == 0 ) ) { continue; }
            if( apart_in_plan( A, B, span->SceneryPoint( 0 ), span->SceneryPoint( 1 ), kApartReach ) ) { continue; }
            if( overlap_ends( A, B, span->SceneryPoint( 0 ), span->SceneryPoint( 1 ) ) ) { return span; }
            if( Crossing && crossing == nullptr && crossing_ends( A, B, span->SceneryPoint( 0 ), span->SceneryPoint( 1 ) ) ) { crossing = span; }
        }
    }
    return crossing;
}

// A shortened tension overlap on a curve (Jan 2026-12-26, lk61: 4.5 m between the two crossing poles): the wires pass each other
// askew, so by the distances alone it looks like the wires of a switch. What tells it apart: both chains leave to their anchors
// here, the spans are the first ones from those anchors, and from here the chains go opposite ways
double constexpr kOppositeWays { -0.87 };   // the cosine of the angle between the ways of the chains, at most (150 degrees)

// the ways into the chain, in plan, from its anchors the span is the first one from (after the span to the anchor itself)
std::vector<glm::dvec2>
ways_from_anchors( scene_chain const &Chain, std::size_t const Span, glm::dvec3 const &A, glm::dvec3 const &B ) {
    std::vector<glm::dvec2> ways;
    glm::dvec2 const way { B.x - A.x, B.z - A.z };
    if( glm::length( way ) < 1.0 ) { return ways; }
    if( false == Chain.data.anchor_start.empty() && Span == 1 ) { ways.push_back( glm::normalize( way ) ); }
    if( false == Chain.data.anchor_end.empty() && Span + 2 == Chain.spans.size() ) { ways.push_back( -glm::normalize( way ) ); }
    return ways;
}

bool
opposite_ways( std::vector<glm::dvec2> const &First, std::vector<glm::dvec2> const &Second ) {
    return std::ranges::any_of( First, [ &Second ]( glm::dvec2 const &Way ) {
        return std::ranges::any_of( Second, [ &Way ]( glm::dvec2 const &Other ) { return glm::dot( Way, Other ) < kOppositeWays; } ); } );
}

// the span of another chain in a shortened tension overlap with this span, whose wire goes from A to B; null: none
TTraction *
short_overlap_span( scene_chain const &Chain, std::size_t const Span, glm::dvec3 const &A, glm::dvec3 const &B ) {
    auto const ways { ways_from_anchors( Chain, Span, A, B ) };
    if( ways.empty() ) { return nullptr; }
    for( auto const &other : Chains ) {
        if( &other == &Chain || other.removed || other.data.dismantled > 0 || spans_apart( other, A, B ) ) { continue; }
        for( std::size_t index = 0; index < other.spans.size(); ++index ) {
            auto *span { other.spans[ index ] };
            if( span == nullptr ) { continue; }
            auto const &from { span->SceneryPoint( 0 ) };
            auto const &to { span->SceneryPoint( 1 ) };
            if( opposite_ways( ways, ways_from_anchors( other, index, from, to ) ) && crossing_ends( A, B, from, to ) ) { return span; }
        }
    }
    return nullptr;
}

// the span of another chain in a tension overlap with this span, a shortened one too
TTraction *
shared_span( scene_chain const &Chain, std::size_t const Span, glm::dvec3 const &A, glm::dvec3 const &B ) {
    auto *found { overlap_span( A, B, static_cast<std::size_t>( &Chain - Chains.data() ) ) };
    return found != nullptr ? found : short_overlap_span( Chain, Span, A, B );
}

// przęsło bieżni wspólnej dla przęsła k łańcucha: podane w łańcuchu albo wykryte w przęśle naprężenia; puste gdy brak.
// Przy wczytywaniu scenerii (przed inicjalizacją) przęsła łańcuchów łączy raz catenary_scene_loaded()
std::string
span_parallel( scene_chain const &Chain, std::size_t const Span, double const *WireA, double const *WireB ) {
    if( false == Chain.data.parallel.empty() ) { return Chain.data.parallel; }
    if( span_shared( Chain, Span ) == 0 ) { return {}; }
    if( false == loading().initialized ) { return {}; }
    auto const index { static_cast<std::size_t>( &Chain - Chains.data() ) };
    auto const *other { overlap_span( { WireA[ 0 ], WireA[ 1 ], WireA[ 2 ] }, { WireB[ 0 ], WireB[ 1 ], WireB[ 2 ] }, index, true ) };
    return ( other != nullptr ? other->name() : std::string() );
}

// prostopadłościan (bryła zastępcza osprzętu bez modelu): środek, oś wzdłuż Along, długość i przekrój
void
add_box( std::vector<catenary::solid_vertex> &Triangles, glm::dvec3 const &Center, glm::dvec3 Along, double const Length, double const Size ) {
    Along = glm::length( Along ) > 1e-9 ? glm::normalize( Along ) : glm::dvec3 { 1.0, 0.0, 0.0 };
    auto side { glm::cross( Along, glm::dvec3 { 0.0, 1.0, 0.0 } ) };
    if( glm::length( side ) < 1e-6 ) { side = glm::dvec3 { 1.0, 0.0, 0.0 }; }
    side = glm::normalize( side );
    // trójka (Along, side, up) prawoskrętna, żeby u x v ściany było jej normalną (Jan 2026-12-06: bryły zastępcze miały odbite
    // normalne - przy up = side x Along ściany obiegały się zgodnie z ruchem wskazówek i świeciły od środka)
    auto const up { glm::normalize( glm::cross( Along, side ) ) };
    std::array<glm::dvec3, 3> const axes { Along * ( 0.5 * Length ), side * ( 0.5 * Size ), up * ( 0.5 * Size ) };
    // sześć ścian: dla każdej osi strona + i -; wierzchołki przeciwnie do ruchu wskazówek patrząc z zewnątrz
    for( int a = 0; a < 3; ++a ) {
        for( auto const sign : { 1.0, -1.0 } ) {
            auto const normal { axes[ a ] * sign };
            auto const &u { axes[ ( a + 1 ) % 3 ] };
            auto const &v { axes[ ( a + 2 ) % 3 ] };
            auto const c { Center + normal };
            std::array<glm::dvec3, 4> const corner { c - u - v, c + u - v, c + u + v, c - u + v };
            std::array<std::array<int, 6>, 2> const order { { { 0, 1, 2, 0, 2, 3 }, { 0, 2, 1, 0, 3, 2 } } };
            auto const n { glm::normalize( normal ) };
            for( auto const k : order[ sign > 0.0 ? 0 : 1 ] ) {
                catenary::solid_vertex vertex;
                vertex.position = catenary::vec3 { corner[ k ].x, corner[ k ].y, corner[ k ].z };
                vertex.normal = catenary::vec3 { n.x, n.y, n.z };
                Triangles.push_back( vertex );
            }
        }
    }
}

// czworokąt A, B, C, D z normalną na zewnątrz (od Inside)
void
add_quad_outward( std::vector<catenary::solid_vertex> &Triangles, std::array<glm::dvec3, 4> const &Corners, glm::dvec3 const &Inside ) {
    auto normal { glm::cross( Corners[ 1 ] - Corners[ 0 ], Corners[ 2 ] - Corners[ 0 ] ) };
    if( glm::length( normal ) < 1e-12 ) { return; }
    normal = glm::normalize( normal );
    auto const flip { glm::dot( normal, Corners[ 0 ] - Inside ) < 0.0 };
    if( flip ) { normal = normal * -1.0; }
    std::array<std::size_t, 6> constexpr outward { 0, 1, 2, 0, 2, 3 };
    std::array<std::size_t, 6> constexpr reversed { 0, 2, 1, 0, 3, 2 };
    for( auto const k : flip ? reversed : outward ) {
        catenary::solid_vertex vertex;
        vertex.position = catenary::vec3 { Corners[ k ].x, Corners[ k ].y, Corners[ k ].z };
        vertex.normal = catenary::vec3 { normal.x, normal.y, normal.z };
        Triangles.push_back( vertex );
    }
}

void
sign_bar_solid( catenary::cantilever_placement const &Bar, std::function<glm::dvec3( glm::dvec3 const & )> const &ToScene, std::vector<catenary::solid_vertex> &Steel ) {
    double constexpr half { 0.010 };            // m, pół szerokości
    double constexpr thick { 0.001 };           // m, pół grubości
    double constexpr tail { 0.025 };            // m, koniec haka za prętem w dół
    int constexpr steps { 5 };                  // odcinki łuku haka
    auto const radius { Bar.scale[ 0 ] };       // oś haka od osi pręta; 0 - bez haka
    auto const column = [ &Bar ]( int const Axis ) { return glm::dvec3 { Bar.rotation[ Axis ], Bar.rotation[ 3 + Axis ], Bar.rotation[ 6 + Axis ] }; };
    auto const across { column( 0 ) };
    auto const inward { column( 1 ) };          // od lica do pręta
    auto const up { column( 2 ) };
    auto const origin { vector_of( Bar.position.data() ) };
    // przekroje: środek, na zewnątrz (grubość) i pół szerokości (przy pręcie wzdłuż niego, choćby pochyłego)
    struct section { glm::dvec3 center; glm::dvec3 out; glm::dvec3 side; };
    auto const flat { across * half };
    std::vector<section> sections { { origin, inward * -1.0, flat } };
    if( radius <= 0.0 ) { sections.emplace_back( origin + up * Bar.scale[ 2 ], inward * -1.0, flat ); }
    else {
        auto const rod { origin + up * Bar.scale[ 2 ] + inward * radius };
        auto const slanted { flat + up * ( half * Bar.scale[ 1 ] ) };
        sections.emplace_back( rod - inward * radius - up * 0.03, inward * -1.0, flat );
        for( int step = 0; step <= steps; ++step ) {
            auto const angle { std::numbers::pi * step / steps };
            auto const out { inward * -std::cos( angle ) + up * std::sin( angle ) };
            sections.emplace_back( rod + out * radius, out, slanted );
        }
        sections.emplace_back( rod + inward * radius - up * tail, inward, slanted );
    }
    auto const corners = [ &ToScene ]( section const &At ) {
        std::array<glm::dvec3, 4> const points { ToScene( At.center + At.side + At.out * thick ), ToScene( At.center - At.side + At.out * thick ),
            ToScene( At.center - At.side - At.out * thick ), ToScene( At.center + At.side - At.out * thick ) };
        return points;
    };
    for( std::size_t k = 0; k + 1 < sections.size(); ++k ) {
        auto const a { corners( sections[ k ] ) };
        auto const b { corners( sections[ k + 1 ] ) };
        auto const inside { ToScene( ( sections[ k ].center + sections[ k + 1 ].center ) * 0.5 ) };
        for( std::size_t edge = 0; edge < 4; ++edge ) {
            auto const next { ( edge + 1 ) % 4 };
            std::array<glm::dvec3, 4> const face { a[ edge ], a[ next ], b[ next ], b[ edge ] };
            add_quad_outward( Steel, face, inside );
        }
        if( k == 0 ) { add_quad_outward( Steel, a, inside ); }
        if( k + 2 == sections.size() ) { add_quad_outward( Steel, b, inside ); }
    }
}

// rura po łamanej (lina kotwienia środkowego, ramiona V), współrzędne scenerii
void
add_tube( std::vector<catenary::solid_vertex> &Triangles, std::vector<glm::dvec3> const &Points, double const Radius ) {
    catenary::tensioner_result path;
    for( auto const &point : Points ) { path.rope.push_back( { point.x, point.y, point.z } ); }
    std::vector<catenary::tensioner_vertex> tube;
    catenary::tensioner_rope_solid( path, Radius, 6, {}, tube );
    for( auto const &item : tube ) {
        catenary::solid_vertex vertex;
        vertex.position = catenary::vec3 { item.position[ 0 ], item.position[ 1 ], item.position[ 2 ] };
        vertex.normal = catenary::vec3 { item.normal[ 0 ], item.normal[ 1 ], item.normal[ 2 ] };
        Triangles.push_back( vertex );
    }
}

// podwieszenie Point łańcucha (punkt przęsła) to słup bez Y ("no_y" podwieszenia; użytkownik 2026-12-13)
bool
point_no_y( scene_chain const &Chain, std::size_t const Point ) {
    auto const &data { Chain.data };
    auto const offset { data.anchor_start.empty() ? 0u : 1u };
    if( Point < offset || Point - offset >= data.suspensions.size() ) { return false; }
    auto const index { suspension_named( Chain.file, data.suspensions[ Point - offset ] ) };
    return ( index < Suspensions.size() && Suspensions[ index ].data.no_y ) || low_rope_at( Chain, Point ) != nullptr;
}

// długość linki Y przęsła k łańcucha przy końcu End (0: punkt k, 1: punkt k+1), 0 gdy jej tam nie ma - tak samo jak y_at
// w catenary_span.cpp: oba przęsła przy podwieszeniu mają wieszaki i tę samą długość Y z tablicy typu (przy wysokości
// konstrukcyjnej poniżej 1 m najkrótszą), słup nie jest bez Y
double
span_y_length( scene_chain const &Chain, catenary::network_definition const &Type, std::size_t const Span, int const End ) {
    if( Type.type.y_tension <= 0.0 ) { return 0.0; }
    auto const point { Span + static_cast<std::size_t>( End ) };
    if( point_no_y( Chain, point ) ) { return 0.0; }
    auto const ylength = [ &Chain, &Type, point ]( std::size_t const K, double &Out ) {
        if( K + 1 >= chain_points( Chain ) || span_pair( Chain, K ) != 0 ) { return false; }
        std::array<double, 3> wirea;
        std::array<double, 3> ropea;
        std::array<double, 3> wireb;
        std::array<double, 3> ropeb;
        bool anchoreda;
        bool anchoredb;
        if( false == chain_point( Chain, K, wirea.data(), ropea.data(), anchoreda ) || false == chain_point( Chain, K + 1, wireb.data(), ropeb.data(), anchoredb ) ) { return false; }
        if( anchoreda || anchoredb || Chain.data.hangers[ 1 ] <= 0.0 ) { return false; }  // przęsło bez wieszaków
        auto const length { std::hypot( wireb[ 0 ] - wirea[ 0 ], wireb[ 2 ] - wirea[ 2 ] ) };
        auto const height { point == K ? ropea[ 1 ] - wirea[ 1 ] : ropeb[ 1 ] - wireb[ 1 ] };
        auto const y { Type.type.y_length( length, height ) };
        Out = ( y < length ? y : 0.0 );
        return Out > 0.0;
    };
    double mine;
    double other;
    if( false == ylength( Span, mine ) ) { return 0.0; }
    if( End == 0 && Span == 0 ) { return 0.0; }
    if( false == ylength( End == 0 ? Span - 1 : Span + 1, other ) ) { return 0.0; }
    return ( std::abs( mine - other ) <= 0.01 ? mine : 0.0 );
}

bool
span_y_at( scene_chain const &Chain, catenary::network_definition const &Type, std::size_t const Span, int const End ) {
    return span_y_length( Chain, Type, Span, End ) > 0.0;
}

// kotwienie środkowe łańcucha (karty 63-0406 / 0408): przy podwieszeniu "middle" lina kotwienia zaciśnięta na linie nośnej 1,00 m
// z każdej strony, dalej do słupów sąsiednich podwieszeń (tam 4430 w uchwytach i łańcuch z izolatorem - urządzenie <karta>
// i <karta>-2 z regulacją), w połowie obu przęseł V 1,50 + 1,50 m do przewodu jezdnego. Lina, V i zaciski jako bryły (bez modeli)
// uchwyt równoległy liny kotwienia środkowego na linie nośnej wg kodu sieci (karta 63-0406 poz. 8: 5560-5 w sieciach 4 i 10, 5570-5
// w pozostałych). Modele Jana 5560-01 / 5570-01 (5570-02 - nieużyty): lina nośna wzdłuż X modelu od zera do "wire_1_end" (9 cm),
// lina kotwienia pod nią od "wire_2_start" (3 cm niżej)
std::string
middle_clamp_part( int const Code ) {
    return ( Code == 4 || Code == 10 ) ? "5560-01" : "5570-01";
}

// kierunek w planie (bez składowej pionowej); zero, gdy pionowy
glm::dvec3
plan_direction( glm::dvec3 const &Along ) {
    glm::dvec3 const along { Along.x, 0.0, Along.z };
    return glm::length( along ) < 1e-6 ? glm::dvec3 { 0.0 } : glm::normalize( along );
}

// część osprzętu z modelu ustawiona osiami w scenerii: X / Y / Z modelu (Blender) jako kierunki w scenerii (y w górę) - wpis node
// i położenie zera modelu
std::string
scene_axes_entry( std::string const &Model, std::string const &Skin, double const RangeMax, double const RangeMin, std::array<glm::dvec3, 3> const &Axes ) {
    // układ wysięgnika przy kierunku 0: x scenerii = -X, y = Z, z = Y
    catenary::cantilever_placement placement;
    for( int column = 0; column < 3; ++column ) {
        auto const &axis { Axes[ static_cast<std::size_t>( column ) ] };
        placement.rotation[ 0 * 3 + column ] = -axis.x;
        placement.rotation[ 1 * 3 + column ] = axis.z;
        placement.rotation[ 2 * 3 + column ] = axis.y;
    }
    auto const scened { catenary::cantilever_to_scene( placement, 0.0 ) };
    return "node " + text_number( RangeMax, 1 ) + " " + text_number( RangeMin, 1 ) + " none model 0 0 0 0 " + Model + ".t3d " + Skin
        + " angles " + text_number( scened.angles[ 0 ] ) + " " + text_number( scened.angles[ 1 ] ) + " " + text_number( scened.angles[ 2 ] ) + " endmodel";
}

// część kotwienia środkowego z modelu Part: zero modelu w Origin, X modelu wzdłuż Along (w planie), Z w górę
void
middle_part( scene_chain &Chain, std::string const &Part, glm::dvec3 const &Origin, glm::dvec3 const &Along, std::string const &Skin = {} ) {
    auto const *catalog { cantilevers() };
    if( catalog == nullptr ) { return; }
    glm::dvec3 const up { 0.0, 1.0, 0.0 };
    auto const &data { Chain.data };
    auto const entry { scene_axes_entry( catalog->models() + Part, Skin.empty() ? cord_fitting_skin( data.state ) : Skin, data.range_max > 0.0 ? data.range_max : 1000.0, data.range_min,
        { Along, glm::cross( up, Along ), up } ) };
    if( auto *model3d { part_model( entry, Origin ) }; model3d != nullptr ) {
        catenary_part_detach( model3d );
        part_rail_near( model3d, Chain.file, Origin );
        Chain.middle_parts.push_back( model3d );
    }
}

// część kotwienia środkowego w Origin z osią X modelu wzdłuż Along (dowolny kierunek, nie tylko poziomo), Z możliwie w górę
void
middle_part_along( scene_chain &Chain, std::string const &Part, glm::dvec3 const &Origin, glm::dvec3 const &Along ) {
    auto const *catalog { cantilevers() };
    if( catalog == nullptr || glm::length( Along ) < 1e-9 ) { return; }
    glm::dvec3 const up { 0.0, 1.0, 0.0 };
    auto const x { glm::normalize( Along ) };
    auto y { glm::cross( up, x ) };
    y = glm::length( y ) > 1e-6 ? glm::normalize( y ) : glm::dvec3 { 0.0, 0.0, 1.0 };
    auto const z { glm::cross( x, y ) };
    auto const &data { Chain.data };
    auto const entry { scene_axes_entry( catalog->models() + Part, cord_fitting_skin( data.state ), data.range_max > 0.0 ? data.range_max : 1000.0, data.range_min, { x, y, z } ) };
    if( auto *model3d { part_model( entry, Origin ) }; model3d != nullptr ) {
        catenary_part_detach( model3d );
        part_rail_near( model3d, Chain.file, Origin );
        Chain.middle_parts.push_back( model3d );
    }
}

// kotwienie środkowe do dźwigara bramki (63-0416, zamocowanie 43-0466; Jan 2026-12-05: modele 4590-01 - dwa ucha "eye_1" / "eye_2",
// 4590-02 - jedno "eye", 4590-03 - bez ucha, na rozkradzionej sieci): uchwyt 4590 pod dźwigarem w Beam (zero modelu w spodzie dźwigara,
// ucha wzdłuż toru, Y modelu w stronę pierwszej strony) w teksturze bramki, na której wisi zwis; z ucha bliżej zacisku na linie nośnej Clamp
// szakla 4720-1 i izolator 7150-1 w jego stronę; zwraca koniec izolatora - tam zaczyna się lina. Bez modelu 4590 - Beam (bryły zastępcze)
std::string const kBeamClamp { "4590-01" };
bool
beam_anchor_models() {
    auto const *catalog { cantilevers() };
    glm::dvec3 point;
    return catalog != nullptr && CatenaryFittings.point != nullptr && CatenaryFittings.point( catalog->models() + kBeamClamp + ".t3d", "eye_1", point );
}

// tekstura uchwytu 4590: bramki, na której wisi zwis podwieszenia Middle (jak słup zwisu); bez niej - wymienna wpisu, inaczej z modelu
std::string
beam_clamp_skin( scene_chain const &Chain ) {
    return drop_beam_skin( suspension_named( Chain.file, Chain.data.middle ) );
}

glm::dvec3
beam_anchor_side( scene_chain &Chain, glm::dvec3 const &Beam, glm::dvec3 const &Clamp, bool const First ) {
    if( false == beam_anchor_models() ) { return Beam; }
    auto track { Clamp - Beam };
    track.y = 0.0;
    if( glm::length( track ) < 1e-3 ) { return Beam; }
    track = glm::normalize( track );
    glm::dvec3 const up { 0.0, 1.0, 0.0 };
    // uchwyt raz (przy pierwszej stronie): X wzdłuż dźwigara (w poprzek toru), Y w stronę pierwszej strony - kierunek zapamiętany
    // w uchwycie, druga strona bierze ucho bliżej swojego zacisku
    if( First ) {
        Chain.beam_track = track;
        middle_part( Chain, kBeamClamp, Beam, glm::cross( track, up ), beam_clamp_skin( Chain ) );
    }
    auto const yaxis { glm::length( Chain.beam_track ) > 0.5 ? Chain.beam_track : track };
    auto const file { cantilevers()->models() + kBeamClamp + ".t3d" };
    // ucha w układzie silnika (x = -X, y = Z, z = Y Blendera): w scenerii Y modelu wzdłuż yaxis, Z w górę
    auto best { Beam };
    auto bestdistance { std::numeric_limits<double>::infinity() };
    for( auto const *name : { "eye_1", "eye_2" } ) {
        glm::dvec3 eye { 0.0 };
        CatenaryFittings.point( file, name, eye );
        auto const at { Beam + glm::cross( yaxis, up ) * -eye.x + yaxis * eye.z + up * eye.y };
        if( auto const distance { glm::length( at - Clamp ) }; distance < bestdistance ) {
            best = at;
            bestdistance = distance;
        }
    }
    auto const &pin { best };
    auto const down { Clamp - pin };
    if( glm::length( down ) < 1.0 ) { return Beam; }
    auto const way { glm::normalize( down ) };
    // szakla 4720 (zero w sworzniu, "hole_1" 0,10 m dalej) i izolator 7150 (zero w otworze, "hole_1" 0,83 m dalej): X modelu od końca
    // łańcucha ku zeru, czyli przeciw kierunkowi liny
    auto const hole = []( std::string const &Part, double const Fallback ) {
        glm::dvec3 point { 0.0 };
        if( CatenaryFittings.point == nullptr || false == CatenaryFittings.point( cantilevers()->models() + Part + ".t3d", "hole_1", point ) ) { return Fallback; }
        return std::abs( point.x ) > 1e-3 ? std::abs( point.x ) : Fallback;
    };
    auto const shackle { hole( "4720-01", 0.10 ) };
    auto const insulator { hole( "7150-01", 0.8324 ) };
    middle_part_along( Chain, "4720-01", pin, way * -1.0 );
    middle_part_along( Chain, "7150-01", pin + way * shackle, way * -1.0 );
    return pin + way * ( shackle + insulator );
}

// uchwyt równoległy Part na linie nośnej w punkcie At (środek uchwytu na osi liny nośnej), lina wzdłuż Along (w planie). Zwraca
// końce otworu liny kotwienia ("wire_2_start" / "wire_2_end" modelu, 3 cm pod liną nośną): [ 0 ] od strony -Along, [ 1 ] +Along
// (Jan 2026-12-05: esowania wchodziły w otwór liny nośnej)
std::array<glm::dvec3, 2>
middle_clamp( scene_chain &Chain, std::string const &Part, glm::dvec3 const &At, glm::dvec3 const &Along ) {
    auto const *catalog { cantilevers() };
    auto const along { plan_direction( Along ) };
    if( catalog == nullptr || glm::length( along ) < 0.5 ) { return { At, At }; }
    auto const model { catalog->models() + Part + ".t3d" };
    // punkty w układzie modelu silnika (x = -X Blendera, y = Z, z = Y); X Blendera wzdłuż Along, Y = up × Along, Z w górę
    glm::dvec3 end { -kParallelLength, 0.0, 0.0 };
    glm::dvec3 holestart { 0.0, -kParallelDrop, 0.0 };
    glm::dvec3 holeend { -kParallelLength, -kParallelDrop, 0.0 };
    if( CatenaryFittings.point != nullptr ) {
        glm::dvec3 point;
        if( CatenaryFittings.point( model, "wire_1_end", point ) && std::abs( point.x ) > 1e-3 ) { end = point; }
        if( CatenaryFittings.point( model, "wire_2_start", point ) ) { holestart = point; }
        if( CatenaryFittings.point( model, "wire_2_end", point ) ) { holeend = point; }
    }
    glm::dvec3 const up { 0.0, 1.0, 0.0 };
    auto const beside { glm::cross( up, along ) };
    auto const offset = [ &along, &beside, &up ]( glm::dvec3 const &Point ) { return along * -Point.x + beside * Point.z + up * Point.y; };
    // zero modelu tak, żeby środek otworu liny nośnej był w At
    auto const origin { At - offset( end ) * 0.5 };
    middle_part( Chain, Part, origin, along );
    auto const first { origin + offset( holestart ) };
    auto const second { origin + offset( holeend ) };
    return glm::dot( second - first, along ) >= 0.0 ? std::array<glm::dvec3, 2> { first, second } : std::array<glm::dvec3, 2> { second, first };
}

// uchwyt równoległy 6410 przewodu jezdnego Djp100 z liną kotwienia (karta 63-0406 poz. 9: 6410-5, KUCA 6410-5 = L70-Djp100) na
// dole V. Model Jana 6410-05: zero w osi przewodu jezdnego, przewód wzdłuż X, lina kotwienia nad nim od "wire_start" do "wire_end"
// (±4,5 cm, 3,04 cm wyżej). Zwraca końce liny w uchwycie (wejście od strony Along ujemnej, wyjście dodatniej)
double constexpr kWireParallelHalf { 0.045 };
double constexpr kWireParallelRise { 0.03038 };
std::array<glm::dvec3, 2>
wire_parallel_clamp( scene_chain &Chain, glm::dvec3 const &Wire, glm::dvec3 const &Along ) {
    std::string const part { "6410-05" };
    auto half { kWireParallelHalf };
    auto rise { kWireParallelRise };
    if( auto const *catalog { cantilevers() }; catalog != nullptr && CatenaryFittings.point != nullptr ) {
        glm::dvec3 end;
        if( CatenaryFittings.point( catalog->models() + part + ".t3d", "wire_end", end ) && std::abs( end.x ) > 1e-3 ) {
            half = std::abs( end.x );
            rise = end.y;
        }
    }
    auto const along { plan_direction( Along ) };
    glm::dvec3 const lift { 0.0, rise, 0.0 };
    if( glm::length( along ) < 0.5 ) { return { Wire + lift, Wire + lift }; }
    middle_part( Chain, part, Wire, along );
    return { Wire + lift - along * half, Wire + lift + along * half };
}

// punkt liny nośnej (Messenger) albo przewodu jezdnego nr Index (-1: średnia przewodów) przęsła Span tak, jak je rysuje przęsło, w ułamku
// T przęsła (w planie) licząc od końca przy podwieszeniu środkowym Middle (Jan 2026-12-04: uchwyty 5560 / 5570 i 6410 liczone z cięciwy
// i z osobnego rozwiązania nie trafiały w linę ani w przewód). false - przęsła nie ma albo nie jest liczone wg typu sieci
bool
middle_span_at( TTraction const *Span, glm::dvec3 const &Middle, double const T, bool const Messenger, int const Index, glm::dvec3 &Point ) {
    if( Span == nullptr ) { return false; }
    auto const dx { Span->SceneryPoint( 1 ).x - Span->SceneryPoint( 0 ).x };
    auto const dz { Span->SceneryPoint( 1 ).z - Span->SceneryPoint( 0 ).z };
    auto const plan { std::hypot( dx, dz ) };
    if( plan < 1.0 ) { return false; }
    auto const along { ( ( Middle.x - Span->SceneryPoint( 0 ).x ) * dx + ( Middle.z - Span->SceneryPoint( 0 ).z ) * dz ) / plan };
    auto const target { along < 0.5 * plan ? T * plan : ( 1.0 - T ) * plan };
    return catenary_span_point( *Span, std::clamp( target, 0.0, plan ), Messenger, Point, Index );
}

double constexpr kMiddleLoop { 0.10 };   // zwis liny kotwienia środkowego pod liną nośną przy słupie środkowym
double constexpr kMiddleSag { 0.04 };    // najmniejszy zwis jej odcinka między uchwytami po obu stronach słupa

// a middle anchor being assembled (assemble_middle): the chain with its poles around the anchor, what the ropes go through
struct middle_site {
    scene_chain &chain;
    catenary::cantilever_catalog const &catalog;
    catenary::tensioner_catalog const &devices;
    catenary::network_definition const *type;
    anchor_wreck wreck;
    std::string label;
    std::size_t position;       // miejsce podwieszenia środkowego wśród podwieszeń łańcucha
    std::size_t first;          // przęsło przed nim
    std::array<std::array<double, 3>, 3> wires {};      // punkty łańcucha: poprzedni, środkowy, następny
    std::array<std::array<double, 3>, 3> ropes {};
    glm::dvec3 middlerope { 0.0 };
    bool tobeam { false };      // 63-0416 do dźwigara bramki
    glm::dvec3 beam { 0.0 };
    bool tee { false };         // wysięgnik teowy na słupie środkowym
    glm::dvec3 collar { 0.0 };  // przez nią przechodzi lina kotwienia przy teowniku
    glm::dvec3 loopstart { 0.0 };   // uchwyt przy słupie środkowym od pierwszej strony
};

double constexpr kMiddleRope { 0.0045 };  // promień liny 9831-5 - ZAŁOŻENIE (przekroju brak)

double
plan_distance( glm::dvec3 const &A, glm::dvec3 const &B ) {
    return glm::length( glm::dvec2 { A.x - B.x, A.z - B.z } );
}

// miejsce podwieszenia środkowego wśród podwieszeń łańcucha; false (z błędem w logu) - nie ma go tam albo stoi na końcu
bool
middle_position( catenary::chain const &Data, std::string const &Label, std::size_t &Position ) {
    auto const found { std::ranges::find( Data.suspensions, Data.middle ) };
    if( found == Data.suspensions.end() ) { ErrorLog( Label + "has its middle anchor at \"" + Data.middle + "\", which isn't in the chain" ); return false; }
    Position = static_cast<std::size_t>( found - Data.suspensions.begin() );
    if( Position == 0 || Position + 1 >= Data.suspensions.size() ) { ErrorLog( Label + "has its middle anchor at an end of the chain; it needs a pole on each side" ); return false; }
    return true;
}

// a model of the middle anchor put in the scenery, kept by the chain
void
put_middle_model( scene_chain &Chain, std::string const &Entry, glm::dvec3 const &At ) {
    if( auto *model3d { part_model( Entry, At ) }; model3d != nullptr ) {
        catenary_part_detach( model3d );
        part_rail_near( model3d, Chain.file, At );
        Chain.middle_parts.push_back( model3d );
    }
}

std::string
middle_model_entry( catenary::chain const &Data, std::string const &Model, std::string const &Skin, std::array<double, 3> const &Angles ) {
    return "node " + text_number( Data.range_max > 0.0 ? Data.range_max : 1000.0, 1 ) + " " + text_number( Data.range_min, 1 ) + " none model 0 0 0 0 " + Model + ".t3d " + Skin
        + " angles " + text_number( Angles[ 0 ] ) + " " + text_number( Angles[ 1 ] ) + " " + text_number( Angles[ 2 ] ) + " endmodel";
}

// 63-0416 do dźwigara bramki: podwieszenie środkowe na zwisie, liny od dźwigara (4590 na jego spodzie, nad liną nośną) do
// zacisków na linie nośnej ok. 3,00 m z obu stron; bez urządzeń na słupach sąsiednich
void
find_middle_beam( middle_site &Site ) {
    auto const &data { Site.chain.data };
    Site.tobeam = data.middle_device == "0416";
    Site.beam = Site.middlerope;
    if( false == Site.tobeam ) { return; }
    auto const index { suspension_named( Site.chain.file, data.middle ) };
    auto const *own { index < Suspensions.size() && Suspensions[ index ].data.has_pole ? Site.catalog.pole( Suspensions[ index ].data.pole_type ) : nullptr };
    if( own == nullptr || own->drop.empty() ) {
        ErrorLog( Site.label + "has a middle anchor to a gantry beam (0416) at \"" + data.middle + "\", which doesn't hang on a drop of a gantry; anchored to the poles next to it instead (0406)" );
        Site.tobeam = false;
    }
    else { Site.beam.y = Suspensions[ index ].data.pole[ 1 ]; }  // spód dźwigara (zero zwisu)
}

// wysięgnik teowy na słupie środkowym: lina kotwienia idzie przez obejmę na wysięgniku (4160, stare karty 33-0418, kolprojekt1
// s. 156 poz. 1), bez zacisków 1,00 m od słupa (Jan 2026-10-23: zaciski rozstawione o 1 m tylko przy rurowych). ZAŁOŻENIE:
// obejmą jest 4160-1 z karty, lina przechodzi przez nią na wysokości liny nośnej
void
find_middle_tee( middle_site &Site ) {
    auto const &data { Site.chain.data };
    Site.collar = Site.middlerope;
    if( Site.tobeam ) { return; }
    auto const index { suspension_named( Site.chain.file, data.middle ) };
    if( index >= Suspensions.size() ) { return; }
    auto const &own { Suspensions[ index ] };
    auto const *scheme { Site.catalog.scheme( own.data.card, own.data.execution ) };
    Site.tee = scheme != nullptr && scheme->assembly.rfind( "tee_", 0 ) == 0;
    if( false == Site.tee || false == own.has_saddle || Site.wreck != anchor_wreck::none ) { return; }
    // obejma 4160 na teowniku obok siodła liny nośnej, w stronę słupa (Jan 2026-10-26: lina kotwienia ma swoje mocowanie
    // obok, nie w siodle liny); odstęp 0,15 m - ZAŁOŻENIE na oko
    double const beside { 0.15 };
    auto placement { own.saddle };
    placement.position[ 1 ] += beside;
    auto const scened { catenary::cantilever_to_scene( placement, own.saddle_heading ) };
    glm::dvec3 const at { own.saddle_origin.x + scened.offset[ 0 ], own.saddle_origin.y + scened.offset[ 1 ], own.saddle_origin.z + scened.offset[ 2 ] };
    put_middle_model( Site.chain, middle_model_entry( data, own.saddle_model, fitting_default(), scened.angles ), at );
    // przesunięcie o tyle samo w stronę konstrukcji (oś Y wysięgnika w scenerii)
    auto const toward { cantilever_axis( 1, own.saddle_heading ) };
    Site.collar = Site.middlerope + glm::dvec3 { toward[ 0 ], toward[ 1 ], toward[ 2 ] } * beside;
}

// one side of the middle anchor: the span to the neighbouring pole, the clamp and the end of the rope on that pole
struct middle_side {
    int side { 0 };
    std::size_t neighbour { 0 };    // punkt sąsiada w middle_site
    glm::dvec3 towards { 0.0 };
    double clampdistance { 0.0 };
    double spanlength { 0.0 };
    catenary::span_solution solution {};
    bool solved { false };
    TTraction *drawn { nullptr };
    glm::dvec3 clamp { 0.0 };       // zacisk na linie nośnej
    std::size_t index { 0 };        // podwieszenie sąsiednie
    glm::dvec3 ropeend { 0.0 };     // koniec liny na słupie sąsiednim
    std::string key {};             // do losowania w rozbiórce
};

// lina nośna w przęśle tak, jak ją rysuje przęsło: solver sieci z odstępami wieszaków z tablicy typu (t - ułamek
// przęsła od podwieszenia środkowego); bez typu - prosto między podwieszeniami
void
solve_middle_span( middle_site const &Site, middle_side &Side ) {
    if( Site.type == nullptr ) { return; }
    auto const &type { *Site.type };
    // przęsło liczone dokładnie jak rysowane: w jego kierunku (od punktu k do k+1), z tym samym naciągiem (dopisek
    // tension) i z linkami Y tylko tam, gdzie przęsło je dostaje (sąsiednie przęsło z wieszakami i tą samą długością Y)
    auto const span { Site.first + Side.side };
    auto definition { type };
    double messengertension;
    if( double contacttension; span_tension( Site.chain, span, messengertension, contacttension ) ) {
        if( messengertension > 0.0 ) { definition.type.messenger_tension = 10.0 * messengertension; }
        if( contacttension > 0.0 && definition.type.contact_tension > 0.0 ) { definition.type.contact_tension = 10.0 * contacttension; }
    }
    auto const &wires { Site.wires };
    auto const &ropes { Site.ropes };
    auto const first { Side.side == 0 ? Side.neighbour : 1 };
    auto const second { Side.side == 0 ? 1 : Side.neighbour };
    catenary::span_points points;
    points.contact_start = catenary::vec3 { wires[ first ][ 0 ], wires[ first ][ 1 ], wires[ first ][ 2 ] };
    points.contact_end = catenary::vec3 { wires[ second ][ 0 ], wires[ second ][ 1 ], wires[ second ][ 2 ] };
    points.messenger_start = catenary::vec3 { ropes[ first ][ 0 ], ropes[ first ][ 1 ], ropes[ first ][ 2 ] };
    points.messenger_end = catenary::vec3 { ropes[ second ][ 0 ], ropes[ second ][ 1 ], ropes[ second ][ 2 ] };
    points.y_length[ 0 ] = span_y_length( Site.chain, type, span, 0 );
    points.y_length[ 1 ] = span_y_length( Site.chain, type, span, 1 );
    std::string error;
    auto const gaps { catenary::types().hanger_gaps( type.hanger_table, Side.spanlength ) };
    Side.solved = catenary::solve_span_points( definition, gaps, points, points.y_length[ 0 ] > 0.0, points.y_length[ 1 ] > 0.0, Side.solution, error )
          && Side.solution.result.messenger.size() >= 2;
}

// height over the first support of the messenger of a solved span at X from its start
double
messenger_height_at( catenary::span_solution const &Solution, double const X ) {
    auto const &line { Solution.result.messenger };
    for( std::size_t k = 1; k < line.size(); ++k ) {
        if( line[ k ].x >= X ) {
            auto const f { line[ k ].x > line[ k - 1 ].x ? ( X - line[ k - 1 ].x ) / ( line[ k ].x - line[ k - 1 ].x ) : 0.0 };
            return line[ k - 1 ].y + ( line[ k ].y - line[ k - 1 ].y ) * f;
        }
    }
    return line.back().y;
}

// punkt liny nośnej jak w przęśle: w planie na cięciwie liny (nie nad osią przewodu jezdnego, który idzie zygzakiem),
// w pionie nad prostą przewodu jezdnego o wysokość z solvera; wprost z narysowanego przęsła (catenary_span_point), gdy jest
glm::dvec3
middle_rope_at( middle_site const &Site, middle_side const &Side, double const T ) {
    if( glm::dvec3 point; middle_span_at( Side.drawn, Site.middlerope, T, true, -1, point ) ) { return point; }
    auto const chord { vector_of( Site.ropes[ 1 ] ) + ( vector_of( Site.ropes[ Side.neighbour ] ) - vector_of( Site.ropes[ 1 ] ) ) * T };
    if( false == Side.solved ) { return chord; }
    auto const wirey { Site.wires[ 1 ][ 1 ] + ( Site.wires[ Side.neighbour ][ 1 ] - Site.wires[ 1 ][ 1 ] ) * T };
    auto const x { ( Side.side == 0 ? 1.0 - T : T ) * Side.solution.length };  // przęsło przed środkowym liczone od sąsiada
    return glm::dvec3 { chord.x, wirey + messenger_height_at( Side.solution, x ), chord.z };
}

// the pole next to the middle one with the device of the anchor on it
struct middle_pole {
    catenary::suspension const &suspension;
    catenary::cantilever_pole const &pole;
    catenary::gantry_mast const *mast;      // noga bramki; nullptr - zwykły słup
    glm::dvec2 structure { 0.0 };           // oś słupa wzdłuż toru, w stronę środkowego słupa
    double face { 0.0 };
};

// noga bramki: jak przy kotwieniu końcowym na bramce (assemble_anchor) - uchwyty na zewnętrznej ścianie ceownika
// bliższego środkowemu słupowi, nie w osi kratownicy; oś wzdłuż toru prostopadle do dźwigara, czoło ½ "length"
// masztu, uchwyty obejmują półkę ceownika (Jan 2026-11-04)
void
turn_to_gantry( middle_pole &Pole, glm::dvec3 const &Axis, glm::dvec2 const &Tomiddle ) {
    auto const &suspension { Pole.suspension };
    auto const *gantry { gantry_at_mast( suspension.pole_type, suspension.pole.data() ) };
    if( gantry == nullptr ) { return; }
    auto const k { gantry->masts[ 0 ] == suspension.pole_type
                   && std::hypot( gantry->points[ 0 ][ 0 ] - Axis.x, gantry->points[ 0 ][ 2 ] - Axis.z ) < 0.1 ? 0 : 1 };
    if( gantry->masts[ 1 - k ].empty() ) { return; }
    glm::dvec2 const beamway { gantry->points[ 1 - k ][ 0 ] - Axis.x, gantry->points[ 1 - k ][ 2 ] - Axis.z };
    if( false == ( glm::length( beamway ) > 0.1 ) ) { return; }
    Pole.structure = glm::dvec2 { -beamway.y, beamway.x } / glm::length( beamway );
    if( glm::dot( Pole.structure, Tomiddle ) < 0.0 ) { Pole.structure = -Pole.structure; }
}

// oś słupa wzdłuż toru, prostopadle do jego wysięgnika, w stronę środkowego słupa
void
face_middle_pole( middle_pole &Pole, glm::dvec3 const &Axis, glm::dvec3 const &Clamp, double const Ropeheight ) {
    auto const &suspension { Pole.suspension };
    glm::dvec2 const cantilever { suspension.has_at ? glm::dvec2 { suspension.at[ 0 ] - Axis.x, suspension.at[ 2 ] - Axis.z } : glm::dvec2 { 0.0, 0.0 } };
    glm::dvec2 const tomiddle { Clamp.x - Axis.x, Clamp.z - Axis.z };
    Pole.structure = glm::length( cantilever ) > 0.1 ? glm::dvec2 { -cantilever.y, cantilever.x } / glm::length( cantilever ) : glm::normalize( tomiddle );
    if( glm::dot( Pole.structure, tomiddle ) < 0.0 ) { Pole.structure = -Pole.structure; }
    Pole.face = Pole.pole.width > 0.0 ? 0.5 * Pole.pole.width : 0.5 * Pole.pole.depth( Ropeheight - Axis.y );
    if( Pole.mast == nullptr ) { return; }
    turn_to_gantry( Pole, Axis, tomiddle );
    if( Pole.mast->length > 0.0 ) { Pole.face = 0.5 * Pole.mast->length; }
}

catenary::tensioner_input
middle_device_input( middle_site const &Site, middle_side const &Side, middle_pole const &Pole, device_frame const &Frame, catenary::tensioner_device const &Device ) {
    auto const &data { Site.chain.data };
    catenary::tensioner_input input;
    if( auto const *type { Site.type }; type != nullptr ) {
        input.type = Site.devices.code_for( type->type.symbol, type->type.code );
        input.contacts = type->type.contact_count;
        input.messengers = type->type.messenger_count;
    }
    if( Device.type( input.type ) == nullptr && false == Device.types.empty() ) { input.type = Device.types.front().code; }
    input.pole = Pole.suspension.pole_type;
    input.depth = [ pole = &Pole.pole ]( double const Height ) { return pole->width > 0.0 ? pole->width : pole->depth( Height ); };
    if( Pole.mast != nullptr ) {
        // półka ceownika: 75 mm (C160-200), 85 mm (C240) - ZAŁOŻENIE jak w assemble_anchor
        auto const flange { Pole.mast->width >= 0.235 ? 0.085 : 0.075 };
        input.depth = [ flange ]( double ) { return flange; };
    }
    glm::dvec3 const structure { Pole.structure.x, 0.0, Pole.structure.y };
    input.structure_angle = std::atan2( glm::dot( structure, Frame.axes[ 1 ] ), glm::dot( structure, Frame.axes[ 0 ] ) );
    input.aimed = true;
    auto const &wire { Site.wires[ Side.neighbour ] };
    auto const ground { Pole.suspension.pole[ 1 ] };
    auto const ownheight { data.middle_heights[ Side.side ] };
    input.messenger_target = to_device( Frame, Side.clamp );
    input.contact_target = to_device( Frame, vector_of( wire ) );
    input.rope_height = ownheight > 0.0 ? ownheight : Site.ropes[ Side.neighbour ][ 1 ] - ground;
    input.height = wire[ 1 ] - ground;
    // lina kotwienia środkowego została / ucięta: urządzenie bez naciągu, wyprostowane (2026-11-28)
    input.slack = ( Site.wreck == anchor_wreck::intact || Site.wreck == anchor_wreck::cut );
    return input;
}

void
put_middle_device( middle_site const &Site, catenary::tensioner_result const &Result, device_frame const &Frame ) {
    auto const &data { Site.chain.data };
    // tekstura z wpisu łańcucha "middle_skin" (Jan 2026-11-25), bez niej domyślna osprzętu
    auto const skin { fitting_skin( data.middle_skin ) };
    for( auto const &item : Result.parts ) {
        catenary::cantilever_placement placement;
        std::ranges::copy( item.position, placement.position.begin() );
        std::ranges::copy( item.rotation, placement.rotation.begin() );
        std::ranges::copy( item.scale, placement.scale.begin() );
        auto const *part { Site.catalog.part( item.part ) };
        auto const model { Site.catalog.models() + ( part != nullptr && false == part->model.empty() ? part->model : item.part ) };
        auto const scened { catenary::cantilever_to_scene( placement, Frame.heading ) };
        glm::dvec3 const at { Frame.origin.x + scened.offset[ 0 ], Frame.origin.y + scened.offset[ 1 ], Frame.origin.z + scened.offset[ 2 ] };
        put_middle_model( Site.chain, middle_model_entry( data, model, skin, scened.angles ), at );
    }
}

// koniec liny na słupie sąsiedniego podwieszenia: urządzenie kotwienia stałego tylko z liną
void
anchor_middle_side( middle_site const &Site, middle_side &Side ) {
    auto const &data { Site.chain.data };
    if( Site.tobeam || Side.index >= Suspensions.size() || false == Suspensions[ Side.index ].data.has_pole ) { return; }
    auto const &suspension { Suspensions[ Side.index ].data };
    auto const *pole { Site.catalog.pole( suspension.pole_type ) };
    auto const *device { Site.devices.device( data.middle_device + ( Side.side == 0 ? "" : "-2" ) ) };
    if( device == nullptr ) { device = Site.devices.device( data.middle_device ); }
    if( pole == nullptr || device == nullptr ) { return; }
    glm::dvec3 const axis { suspension.pole[ 0 ], suspension.pole[ 1 ], suspension.pole[ 2 ] };
    middle_pole place { suspension, *pole, pole->gantry ? Site.catalog.mast( suspension.pole_type ) : nullptr };
    face_middle_pole( place, axis, Side.clamp, Site.ropes[ Side.neighbour ][ 1 ] );
    glm::dvec3 const origin { axis.x + place.structure.x * place.face, axis.y, axis.z + place.structure.y * place.face };
    auto const way { glm::normalize( glm::dvec2 { Side.clamp.x - origin.x, Side.clamp.z - origin.z } ) };
    auto const frame { device_frame_at( origin, std::atan2( way.y, -way.x ) ) };
    auto const input { middle_device_input( Site, Side, place, frame, *device ) };
    catenary::tensioner_result result;
    if( false == catenary::solve_tensioner( Site.devices, *device, input, result ) ) {
        for( auto const &warning : result.warnings ) { ErrorLog( Site.label + "middle anchor can't be assembled: " + warning ); }
        return;
    }
    // rozkradzione / w budowie: tylko uchwyty do słupa / bez łańcucha do liny; lina została albo ucięta - łańcuch bez
    // naciągu zwisa z przegubu (Jan 2026-11-25)
    if( Site.wreck == anchor_wreck::looted || Site.wreck == anchor_wreck::construction ) { anchor_strip( result, Site.wreck ); }
    if( Site.wreck == anchor_wreck::intact || Site.wreck == anchor_wreck::cut ) { anchor_hang( result, 75.0 + 5.0 * dismantle_random( Side.key, 11 ) ); }
    Side.ropeend = device_point( frame, result.messenger_end );
    put_middle_device( Site, result, frame );
}

// lina zwisająca (parabola) od From do To
std::vector<glm::dvec3>
hanging_rope( glm::dvec3 const &From, glm::dvec3 const &To, double const Sag, int const Steps ) {
    std::vector<glm::dvec3> points;
    for( int k = 0; k <= Steps; ++k ) {
        auto const t { static_cast<double>( k ) / Steps };
        auto point { From + ( To - From ) * t };
        point.y -= 4.0 * Sag * t * ( 1.0 - t );
        points.push_back( point );
    }
    return points;
}

// what is left of the rope of a dismantled middle anchor
void
wreck_middle_side( middle_site const &Site, middle_side const &Side ) {
    // grunt przy sąsiednim słupie: z wpisu middle_ground (edytor bierze go z gruntu scenerii), bez niego 0,50 pod główką szyny jak
    // w kotwieniu (ZAŁOŻENIE); główka szyny: zero słupa sąsiada, bez słupa - przewód 5,60 nad nią
    auto const rails { Side.index < Suspensions.size() && Suspensions[ Side.index ].data.has_pole ? Suspensions[ Side.index ].data.pole[ 1 ] : Site.wires[ Side.neighbour ][ 1 ] - 5.60 };
    auto const &samples { Site.chain.data.middle_ground[ static_cast<std::size_t>( Side.side ) ] };
    middle_wreck_input input { Site.wreck, Side.ropeend, Side.clamp, rails + ( samples.empty() ? -0.50 : samples.front() ), Side.key };
    for( auto const height : samples ) { input.profile.push_back( rails + height ); }
    middle_wreck_rope( input, Site.chain.middle_solid[ Side.side ] );
}

// od dźwigara bez modelu 4590: uchwyt i izolator 7150 jako bryły zastępcze (wymiary izolatora jak model 7150-01, uchwyt ZAŁOŻENIE)
void
draw_beam_anchor( middle_site const &Site, middle_side const &Side ) {
    auto &solid { Site.chain.middle_solid[ Side.side ] };
    auto const down { Side.clamp - Site.beam };
    auto const along { glm::length( down ) > 1e-6 ? glm::normalize( down ) : glm::dvec3 { 0.0, -1.0, 0.0 } };
    add_box( solid, Site.beam, Side.towards, 0.25, 0.08 );
    add_box( solid, Site.beam + along * ( 0.15 + 0.4162 ), along, 0.8324, 0.06 );
}

// lina kotwienia: od końca na sąsiednim słupie do zacisku przy słupie środkowym, zwisa jak lina (parabola, 0,5 m
// na 60 m - ZAŁOŻENIE), nad liną nośną
void
draw_middle_rope( middle_site &Site, middle_side const &Side, std::string const &Parallel ) {
    auto &solid { Site.chain.middle_solid[ Side.side ] };
    auto const &ropeend { Side.ropeend };
    // lina przez otwór liny kotwienia uchwytu równoległego przy słupie środkowym (3 cm pod liną nośną), nie w osi liny nośnej
    std::array<glm::dvec3, 2> hole { Side.clamp, Side.clamp };
    if( false == Site.tee ) {
        hole = middle_clamp( Site.chain, Parallel, Side.clamp, Side.towards );
        if( glm::length( hole[ 1 ] - ropeend ) < glm::length( hole[ 0 ] - ropeend ) ) { std::swap( hole[ 0 ], hole[ 1 ] ); }
    }
    auto rope { hanging_rope( ropeend, hole[ 0 ], 0.5 * plan_distance( ropeend, hole[ 0 ] ) / 60.0, 24 ) };
    if( false == Site.tee ) { rope.push_back( hole[ 1 ] ); }
    if( Site.tobeam && false == beam_anchor_models() ) { draw_beam_anchor( Site, Side ); }
    // między zaciskami przy słupie środkowym lina zwisa swobodnie pod uchwytem liny nośnej (Jan 2026-10-25):
    // kMiddleLoop poniżej liny nośnej (Jan 2026-12-05: 0,25 m było za luźno)
    if( Site.tee ) {
        // obejma na wysięgniku teowym (model 4160 obok siodła; bez siodła w złożeniu - bryła zastępcza nad liną, raz)
        if( Side.side == 0 && glm::length( Site.collar - Site.middlerope ) < 1e-6 ) { add_box( solid, Site.middlerope + glm::dvec3 { 0.0, 0.03, 0.0 }, Side.towards, 0.12, 0.06 ); }
    }
    else if( false == Site.tobeam ) {
        // jedna krzywa od uchwytu do uchwytu, dołączona do liny drugiej strony (Jan 2026-12-06: z dwóch połówek załamywała się przy
        // wysięgniku); pośrodku kMiddleLoop pod liną nośną, ale nie mniej niż kMiddleSag pod prostą między uchwytami
        if( Side.side == 0 ) { Site.loopstart = hole[ 1 ]; }
        else {
            auto const sag { std::max( kMiddleSag, 0.5 * ( hole[ 1 ].y + Site.loopstart.y ) - ( Site.middlerope.y - kMiddleLoop ) ) };
            auto const below { hanging_rope( hole[ 1 ], Site.loopstart, sag, 12 ) };
            rope.insert( rope.end(), below.begin() + 1, below.end() );
        }
    }
    add_tube( solid, rope, kMiddleRope );
}

glm::dvec3
unit_or_east( glm::dvec3 const &V ) {
    return glm::length( V ) > 1e-9 ? glm::normalize( V ) : glm::dvec3 { 1.0, 0.0, 0.0 };
}

// sztywna linka: krzywa trzeciego stopnia ze styczną do liny i do przewodu
std::vector<glm::dvec3>
stiff_cord( glm::dvec3 const &From, glm::dvec3 const &Fromdirection, glm::dvec3 const &To, glm::dvec3 const &Todirection ) {
    // każde ramię trochę inne (Jan 2026-12-05: brak losowości), stałe dla miejsca
    auto const handle { ( 0.52 + 0.16 * cord_random( From, 5 ) ) * plan_distance( From, To ) };
    auto const p1 { From + Fromdirection * handle };
    auto const p2 { To - Todirection * handle };
    std::vector<glm::dvec3> points;
    int const steps { 16 };
    for( int k = 0; k <= steps; ++k ) {
        auto const t { static_cast<double>( k ) / steps };
        auto const u { 1.0 - t };
        points.push_back( From * ( u * u * u ) + p1 * ( 3.0 * u * u * t ) + p2 * ( 3.0 * u * t * t ) + To * ( t * t * t ) );
    }
    return points;
}

// środek V z dala od wieszaków (wieszaki z solvera przęsła, x od jego pierwszego podwieszenia), w ułamku przęsła
double
middle_vee_center( middle_side const &Side ) {
    auto const &solution { Side.solution };
    if( false == Side.solved || false == ( Side.spanlength > 4.0 ) || false == ( solution.length > 4.0 ) ) { return 0.5; }
    std::vector<double> hangers;
    for( auto const &hanger : solution.result.hangers ) { hangers.push_back( Side.side == 0 ? solution.length - hanger.x : hanger.x ); }
    return catenary::vee_center( hangers, solution.length, 1.5 * solution.length / Side.spanlength, Side.clampdistance + 0.5 ) / solution.length;
}

// V (złączka 6410-5 na przewodzie w połowie przęsła, ramiona do liny nośnej 1,50 m w obie strony wzdłuż przęsła).
// Linka jest sztywna: z zacisku wychodzi chwilę wzdłuż liny nośnej, potem skośnie w dół i dochodzi do złączki wzdłuż
// przewodu (Jan 2026-10-25, zdjęcie) - krzywa trzeciego stopnia ze styczną do liny i do przewodu, wektory kontrolne
// po 0,6 odległości w poziomie (ZAŁOŻENIE dobrane na oko do zdjęcia)
void
draw_middle_vee( middle_site const &Site, middle_side const &Side, std::string const &Parallel ) {
    auto &solid { Site.chain.middle_solid[ Side.side ] };
    auto const ownwire { vector_of( Site.wires[ 1 ] ) };
    auto const nextwire { vector_of( Site.wires[ Side.neighbour ] ) };
    auto const spanlength { Side.spanlength };
    auto const reach { spanlength > 4.0 ? 1.5 / spanlength : 0.0 };
    auto const center { middle_vee_center( Side ) };
    auto const a { middle_rope_at( Site, Side, center - reach ) };
    auto const b { middle_rope_at( Site, Side, center + reach ) };
    auto wiredirection { unit_or_east( nextwire - ownwire ) };
    // dół V na przewodzie: w jednym przęśle przewód 1, w drugim przewód 2 (Jan 2026-12-04: siadał w osi między przewodami); jeden
    // przewód - ten jeden
    auto wireat { ownwire + ( nextwire - ownwire ) * center };
    auto const wireindex { Site.type != nullptr && Site.type->type.contact_count > 1 ? Side.side : -1 };
    if( glm::dvec3 here; middle_span_at( Side.drawn, Site.middlerope, center, false, wireindex, here ) ) {
        wireat = here;
        if( glm::dvec3 ahead; spanlength > 4.0 && middle_span_at( Side.drawn, Site.middlerope, center + 0.5 / spanlength, false, wireindex, ahead ) ) { wiredirection = unit_or_east( ahead - here ); }
    }
    // dół V w uchwycie 6410 na przewodzie (model 6410-05, Jan 2026-12-04): lina wchodzi i wychodzi nad przewodem
    auto const bottom { wire_parallel_clamp( Site.chain, wireat, wiredirection ) };
    // uchwyty równoległe liny kotwienia na linie nośnej (karta 63-0406 poz. 8: 5560-5 w sieciach 4 i 10, 5570-5 w pozostałych; Jan
    // 2026-12-04: modele 5560-01 / 5570-01) przy słupie środkowym i na końcach V; ramiona V przechodzą przez otwór liny kotwienia
    // pod liną nośną (Jan 2026-12-05: wchodziły w otwór liny nośnej) i od jego końca bliżej środka przęsła schodzą do 6410
    auto const alongspan { glm::normalize( glm::dvec3 { nextwire.x - ownwire.x, 0.0, nextwire.z - ownwire.z } ) };
    auto const holea { middle_clamp( Site.chain, Parallel, a, alongspan ) };
    auto const holeb { middle_clamp( Site.chain, Parallel, b, alongspan ) };
    auto const nearer = []( std::array<glm::dvec3, 2> const &Hole, glm::dvec3 const &To ) {
        return glm::length( Hole[ 0 ] - To ) < glm::length( Hole[ 1 ] - To ) ? std::array<glm::dvec3, 2> { Hole[ 1 ], Hole[ 0 ] } : Hole; };
    auto const passa { nearer( holea, wireat ) };
    auto const passb { nearer( holeb, wireat ) };   // [ 0 ] dalej od środka, [ 1 ] bliżej
    auto lega { stiff_cord( passa[ 1 ], unit_or_east( passa[ 1 ] - passa[ 0 ] ), bottom[ 0 ], wiredirection ) };
    lega.insert( lega.begin(), passa[ 0 ] );
    auto legb { stiff_cord( bottom[ 1 ], wiredirection, passb[ 1 ], unit_or_east( passb[ 0 ] - passb[ 1 ] ) ) };
    legb.push_back( passb[ 0 ] );
    add_tube( solid, lega, kMiddleRope );
    add_tube( solid, std::vector<glm::dvec3> { bottom[ 0 ], bottom[ 1 ] }, kMiddleRope );
    add_tube( solid, legb, kMiddleRope );
}

double
middle_clamp_distance( middle_site const &Site ) {
    if( Site.tobeam ) { return 3.0; }
    return Site.tee ? 0.0 : 1.0;
}

void
assemble_middle_side( middle_site &Site, int const Side ) {
    auto &chain { Site.chain };
    auto const &data { chain.data };
    middle_side side;
    side.side = Side;
    side.neighbour = ( Side == 0 ? 0 : 2 );
    side.key = std::format( "{}/{}/{}", data.name, data.middle, Side );
    auto const &ownwire { Site.wires[ 1 ] };
    auto const &nextwire { Site.wires[ side.neighbour ] };
    // zacisk na linie nośnej 1,00 m od środkowego podwieszenia w stronę sąsiedniego (do dźwigara: ok. 3,00 m; teownik: w obejmie)
    side.towards = vector_of( Site.ropes[ side.neighbour ] ) - Site.middlerope;
    side.clampdistance = middle_clamp_distance( Site );
    side.spanlength = glm::length( glm::dvec2 { nextwire[ 0 ] - ownwire[ 0 ], nextwire[ 2 ] - ownwire[ 2 ] } );
    solve_middle_span( Site, side );
    // lina nośna i przewody wprost z narysowanego przęsła (catenary_span_point); bez niego - rozwiązanie wyżej albo cięciwa
    side.drawn = Site.first + Side < chain.spans.size() ? chain.spans[ Site.first + Side ] : nullptr;
    // zacisk na linie nośnej tam, gdzie ją rysuje przęsło (lina przy podwieszeniu opada, prosta między podwieszeniami
    // mijała ją o kilka cm)
    if( Site.tee ) { side.clamp = Site.collar; }
    else if( side.spanlength > side.clampdistance && ( side.solved || side.drawn != nullptr ) ) { side.clamp = middle_rope_at( Site, side, side.clampdistance / side.spanlength ); }
    else { side.clamp = Site.middlerope + side.towards * ( side.clampdistance / std::max( std::max( side.clampdistance, 1e-3 ), glm::length( glm::dvec2 { side.towards.x, side.towards.z } ) ) ); }
    side.index = suspension_named( chain.file, data.suspensions[ Site.position + ( Side == 0 ? -1 : 1 ) ] );
    side.ropeend = Site.tobeam ? beam_anchor_side( chain, Site.beam, side.clamp, Side == 0 ) : vector_of( Site.ropes[ side.neighbour ] );
    anchor_middle_side( Site, side );
    if( Site.wreck != anchor_wreck::none ) {
        wreck_middle_side( Site, side );
        return;
    }
    auto const parallel { middle_clamp_part( Site.type != nullptr ? Site.type->type.code : 0 ) };
    draw_middle_rope( Site, side, parallel );
    draw_middle_vee( Site, side, parallel );
}

void
assemble_middle( scene_chain &Chain ) {
    for( auto *part : Chain.middle_parts ) { catenary_part_delete( part ); }
    Chain.middle_parts.clear();
    Chain.middle_solid[ 0 ].clear();
    Chain.middle_solid[ 1 ].clear();
    Chain.middle_span = static_cast<std::size_t>( -1 );
    auto const &data { Chain.data };
    if( Chain.removed || data.middle.empty() ) { return; }
    // łańcuch rozebrany (Jan 2026-11-24): co zostało z kotwienia środkowego - wpis "middle_dismantled", bez niego wg łańcucha
    auto const wreck { wreck_state( data.middle_dismantled, data.dismantled, data.name + "/" + data.middle ) };
    if( wreck == anchor_wreck::gone ) { return; }
    auto const label { "Bad scenario: chain \"" + ( data.name.empty() ? std::string( "none" ) : data.name ) + "\" " };
    std::size_t position { 0 };
    if( false == middle_position( data, label, position ) ) { return; }
    auto const offset { data.anchor_start.empty() ? std::size_t { 0 } : std::size_t { 1 } };
    std::array<std::array<double, 3>, 3> wires;
    std::array<std::array<double, 3>, 3> ropes;
    bool anchored;
    for( std::size_t k = 0; k < 3; ++k ) {
        if( false == chain_point( Chain, position + offset + k - 1, wires[ k ].data(), ropes[ k ].data(), anchored ) ) { return; }
    }
    auto const *catalog { cantilevers() };
    auto const *devices { tensioners() };
    auto const *type { data.type.empty() ? nullptr : catenary::types().find( data.type ) };
    if( catalog == nullptr || devices == nullptr ) { return; }
    Chain.middle_span = position + offset - 1;
    middle_site site { Chain, *catalog, *devices, type, wreck, label, position, Chain.middle_span, wires, ropes };
    site.middlerope = vector_of( ropes[ 1 ] );
    site.loopstart = site.middlerope;
    find_middle_beam( site );
    find_middle_tee( site );
    for( int side = 0; side < 2; ++side ) { assemble_middle_side( site, side ); }
}

// łącznik międzysekcyjny 33-0640 (katalog 2 s. 5, Kolprojekt 2010 s. 55) w przęśle naprężenia zwartym (ten sam zasilacz obu łańcuchów),
// przy każdym słupie krzyżowym, 1,5 m od niego po stronie części wspólnej (ZAŁOŻENIE). Kształt wg typu sieci z karty:
// (karta: "stosować przy każdym słupie krzyżowym", także 32 - 37; "S" do łańcucha przelotowego, ten idący do kotwy ma tylko linę - Jan 2026-12-06)
//   sieć 3, 4, 26, 30 (jedna lina, dwa przewody): linka z liny łańcucha A łukiem na linę B, z niej "S" w dół do obu przewodów B
//     (zaciski 6601-1, między nimi mały łuk);
//   sieć 10 (jeden przewód): z przewodu A "S" w górę przez linę A, łuk na linę B, "S" w dół do przewodu B;
//   sieć 20 (YC120-2C150): trzy linki z łącznika 9861-1 nad osią: po każdej stronie trzy zaciski na linie, dwie z linek dalej "S"
//     w dół do obu przewodów tej strony (6601-2);
//   sieć 32, 35 (dwie liny, dwa przewody): z łącznika 9861-1 łuk na obie liny obu łańcuchów, z lin jednego łańcucha "S" w dół
//     do jego obu przewodów.
// Inne kody (bez karty) wg budowy: jeden przewód - jak 10, dwie liny - jak 32, inaczej jak 3 (ZAŁOŻENIE). "S" schodzi do łańcucha,
// którego przewód jest w tym miejscu niżej (pracujący). Linie i przewody z przęseł policzonych wg typu sieci (catenary_span_point) -
// przęsło drugiego łańcucha szukane po miejscu, nie tylko wspólne; bez typu sieci - przybliżenie z punktów przęsła.
// Linki proceduralne; zaciski z modeli 6601 / 6605 (Jan 2026-12-04), bez listy zacisków - bryły zastępcze.
double constexpr kConnectorFromPole { 1.5 };
double constexpr kConnectorRadius { 0.0106 };   // linka 9815-9: L185 Cu miękka, 321 drutów, średnica 21,2 mm (karta 36-9810)

// zaciski zaprasowywane połączeń elektrycznych (karty 24-6601 / 24-6605): modele Jana 6601-01 (przewód jezdny) i 6605-01 (lina nośna,
// przewód rozdzielczy) - zero w osi przewodu / liny, przewód i tuleja Ø22 na linkę wzdłuż X modelu, model pionowo; tuleja (punkt
// "wire_1") 20,45 mm nad przewodem jezdnym, 18,17 mm pod liną. Linki dochodzą do środka tulei
double constexpr kWireBarrel { 0.02045 };
double constexpr kRopeBarrel { -0.01817 };
struct connector_clamp {
    std::string part;
    glm::dvec3 at;      // oś przewodu / liny, sceneria
    glm::dvec3 along;   // kierunek przewodu
    bool flip { false };    // model obrócony o 180° wokół przewodu (tuleja modelu po drugiej stronie niż potrzeba)
};

// kształt zacisku z modelu (Jan 2026-12-05: 5400, 5590, 5630): przewód przez zacisk "wire_1_start" - "wire_1_end", linka przez tuleję
// "wire_2_start" - "wire_2_end"; środek przewodu w zacisku (układ jak w Blenderze: x wzdłuż, z w górę), tuleja nad nim (+) albo pod nim (-),
// połowa długości tulei. 6601 / 6605: zero w osi przewodu, tuleja w punkcie "wire_1" (40 mm); bez modelu - jak 6601 / 6605
struct clamp_shape {
    glm::dvec3 center { 0.0 };
    double lift { 0.0 };
    double half { 0.02 };
    bool known { false };
};
using connector_clamps = std::vector<connector_clamp>;

namespace {

// przekrój łańcucha w miejscu (w planie) Point: liny (górna, dolna) i przewody jezdne, współrzędne scenerii
struct connector_cut {
    std::vector<glm::dvec3> ropes;
    std::vector<glm::dvec3> wires;
    glm::dvec3 along { 1.0, 0.0, 0.0 };     // kierunek przęsła
    bool valid() const { return false == ropes.empty() && false == wires.empty(); }
};

// przekrój przęsła Span w miejscu Point (rzut w planie na przęsło); pusty, gdy miejsce leży poza przęsłem
connector_cut
connector_cut_of( TTraction const &Span, glm::dvec3 const &Point ) {
    connector_cut cut;
    auto const dx { Span.SceneryPoint( 1 ).x - Span.SceneryPoint( 0 ).x };
    auto const dz { Span.SceneryPoint( 1 ).z - Span.SceneryPoint( 0 ).z };
    auto const plan { std::hypot( dx, dz ) };
    if( plan < 1e-6 ) { return cut; }
    auto const along { ( ( Point.x - Span.SceneryPoint( 0 ).x ) * dx + ( Point.z - Span.SceneryPoint( 0 ).z ) * dz ) / plan };
    if( along < -1e-6 || along > plan + 1e-6 ) { return cut; }
    cut.along = glm::normalize( glm::dvec3 { dx, 0.0, dz } );
    glm::dvec3 point;
    for( int index = 0; index < 2 && catenary_span_point( Span, along, true, point, index ); ++index ) { cut.ropes.push_back( point ); }
    for( int index = 0; index < 4 && catenary_span_point( Span, along, false, point, index ); ++index ) { cut.wires.push_back( point ); }
    if( cut.valid() ) { return cut; }
    // przęsło bez typu sieci: lina i przewód po prostej między punktami przęsła
    cut.ropes.assign( 1, Span.SceneryPoint( 2 ) + ( Span.SceneryPoint( 3 ) - Span.SceneryPoint( 2 ) ) * ( along / plan ) );
    cut.wires.assign( 1, Span.SceneryPoint( 0 ) + ( Span.SceneryPoint( 1 ) - Span.SceneryPoint( 0 ) ) * ( along / plan ) );
    return cut;
}

// łuk między dwoma punktami, wygięty o Bulge (w górę dodatnie)
std::vector<glm::dvec3>
connector_arc( glm::dvec3 const &From, glm::dvec3 const &To, double const Bulge ) {
    std::vector<glm::dvec3> arc;
    for( int step = 0; step <= 12; ++step ) {
        auto const s { step / 12.0 };
        arc.push_back( From + ( To - From ) * s + glm::dvec3 { 0.0, Bulge * 4.0 * s * ( 1.0 - s ), 0.0 } );
    }
    return arc;
}

// punkt liny w osi przewodu: lina nad przewodem (ta z lin, która jest najbliżej w planie)
glm::dvec3
connector_rope_over( connector_cut const &Cut, glm::dvec3 const &Wire ) {
    auto best { Cut.ropes.front() };
    for( auto const &rope : Cut.ropes ) {
        if( std::hypot( rope.x - Wire.x, rope.z - Wire.z ) < std::hypot( best.x - Wire.x, best.z - Wire.z ) ) { best = rope; }
    }
    return best;
}

// przekrój z punktami przesuniętymi do tulei zacisków: przewody jezdne w górę do tulei 6601, liny w dół do tulei 6605
void
connector_barrels( connector_cut &Cut ) {
    for( auto &wire : Cut.wires ) { wire.y += kWireBarrel; }
    for( auto &rope : Cut.ropes ) { rope.y += kRopeBarrel; }
}

clamp_shape
clamp_shape_of( std::string const &Part ) {
    clamp_shape shape;
    auto const *catalog { cantilevers() };
    if( Part.empty() || catalog == nullptr || CatenaryFittings.point == nullptr ) { return shape; }
    auto const file { catalog->models() + Part + ".t3d" };
    if( glm::dvec3 probe; false == CatenaryFittings.point( file, "wire_1_end", probe ) ) { return shape; }   // nie ma modelu
    // punkty w układzie modelu silnika (x = -X Blendera, y = Z, z = Y)
    auto const read = [ &file ]( char const *Name ) {
        glm::dvec3 point { 0.0 };
        CatenaryFittings.point( file, Name, point );
        return glm::dvec3 { -point.x, point.z, point.y };
    };
    auto const s1 { read( "wire_1_start" ) };
    auto const e1 { read( "wire_1_end" ) };
    auto const s2 { read( "wire_2_start" ) };
    auto const e2 { read( "wire_2_end" ) };
    if( glm::length( e1 - s1 ) < 1e-6 ) { return shape; }
    shape.center = ( s1 + e1 ) * 0.5;
    if( glm::length( e2 - s2 ) > 1e-6 ) {
        shape.lift = ( ( s2 + e2 ) * 0.5 - shape.center ).z;
        shape.half = 0.5 * glm::length( e2 - s2 );
        shape.known = true;
    }
    return shape;
}

// wysokość tulei nad osią przewodu (Rope - pod liną / przewodem nad siecią, inaczej nad przewodem jezdnym)
double
clamp_lift( std::string const &Part, bool const Rope ) {
    if( auto const shape { clamp_shape_of( Part ) }; shape.known ) { return Rope ? -std::abs( shape.lift ) : std::abs( shape.lift ); }
    return Rope ? kRopeBarrel : kWireBarrel;
}

// zacisk w tulei Barrel (Rope - na linie, inaczej na przewodzie jezdnym): do listy modeli, bez listy - bryła zastępcza
// Part: inny zacisk niż 6601 / 6605 (połączenie przewodu wzmacniającego 23-0621 / 0622: 5400 / 5590 / 5630) - stawiany tylko, gdy jest
// jego model (punkt "wire_1" jak w 6601 / 6605), inaczej bryła zastępcza
bool
clamp_model_exists( std::string const &Part ) {
    auto const *catalog { cantilevers() };
    glm::dvec3 point;
    return catalog != nullptr && CatenaryFittings.point != nullptr && CatenaryFittings.point( catalog->models() + Part + ".t3d", "wire_1", point );
}

void
connector_clamp_at( connector_clamps *Clamps, std::vector<catenary::solid_vertex> &Solid, bool const Rope, glm::dvec3 const &Barrel, glm::dvec3 const &Along,
    std::string const &Part = {} ) {
    auto const at { Barrel - glm::dvec3 { 0.0, clamp_lift( Part, Rope ), 0.0 } };
    if( Clamps == nullptr || ( false == Part.empty() && false == clamp_model_exists( Part ) ) ) {
        add_box( Solid, at, Along, 0.08, Rope ? 0.04 : 0.035 );
        return;
    }
    // tuleja modelu po złej stronie przewodu (5630: nad przewodem AFL, linka przychodzi z dołu) - model obrócony wokół przewodu
    auto const shape { clamp_shape_of( Part ) };
    auto const flip { shape.known && ( shape.lift < 0.0 ) != Rope };
    std::string name { Part };
    if( Part.empty() ) { name = Rope ? "6605-01" : "6601-01"; }
    Clamps->emplace_back( std::move( name ), at, Along, flip );
}

// linka połączenia prądowego przez tuleje zacisków 6601 / 6605 (Jan 2026-12-04): w każdej tulei płasko wzdłuż przewodu przez całe
// 40 mm (karty 24-6601 / 24-6605), między tulejami łuk styczny do nich; między łańcuchami łuk wygięty w górę o Lift. Węzeł bez tulei
// (zacisk odłącznika, wspornik) - linka dochodzi w nim do punktu bez kierunku
double constexpr kBarrelHalf { 0.02 };
// linka między linami nośnymi dwóch łańcuchów (Jan 2026-12-06: w terenie ma sporo luzu i wisi swobodnie, żeby się nie zerwała przy
// zmianie temperatury - szczególnie połączenia rozjazdowe; wcześniej łuk 0,12 m w górę): ujemne - zwis w dół. Wartości na oko (ZAŁOŻENIE)
double constexpr kRopeArcLift { -0.35 };    // łącznik 0640 w przęśle naprężenia
double constexpr kSwitchArcLift { -0.50 };  // połączenia 0642 / 0648 z innym łańcuchem (rozjazdy)
double constexpr kConnectorShift { 0.3 };   // m - odstęp kolejnych linek wzdłuż przęsła
double constexpr kTurnHandle { 0.22 };      // m - najkrótsze wyjście z tulei linki, która zawraca
double constexpr kCordSway { 0.02 };        // m - największe odchylenie łuku linki w bok
struct connector_node {
    glm::dvec3 at;                  // środek tulei (albo punkt), sceneria
    glm::dvec3 along { 0.0 };       // przewód / lina w tulei (zero - węzeł bez tulei)
    bool rope { false };            // 6605 na linie, inaczej 6601 na przewodzie jezdnym
    double lift { 0.0 };            // wygięcie łuku dochodzącego do węzła (dodatnie w górę, ujemne - zwis linki z luzem)
    std::string part;               // inny zacisk (pusto: 6601 / 6605)
};
using connector_nodes = std::vector<connector_node>;

// At - tuleja 6601 / 6605 (przekrój po connector_barrels); inny zacisk (Part) - tuleja na wysokości z jego modelu
connector_node barrel_node( glm::dvec3 const &At, glm::dvec3 const &Along, bool const Rope, double const Lift = 0.0, std::string const &Part = {} ) {
    auto at { At };
    if( false == Part.empty() ) { at.y += clamp_lift( Part, Rope ) - ( Rope ? kRopeBarrel : kWireBarrel ); }
    return { at, plan_direction( Along ), Rope, Lift, Part };
}

// kierunek linki w tulei węzła Index: w stronę przesunięcia od poprzedniego węzła wzdłuż przewodu; tuleja prawie w poprzek
// poprzedniej (w tym samym miejscu przęsła) - linka zawraca łukiem (w przeciwną stronę niż wyszła z poprzedniej)
glm::dvec3
connector_heading( connector_nodes const &Nodes, std::vector<glm::dvec3> const &Headings, std::size_t const Index ) {
    auto const &node { Nodes[ Index ] };
    auto const step { Index == 0 ? Nodes[ 1 ].at - node.at : node.at - Nodes[ Index - 1 ].at };
    if( auto const shift { glm::dot( node.along, step ) }; std::abs( shift ) > 0.1 ) { return node.along * ( shift > 0.0 ? 1.0 : -1.0 ); }
    if( Index == 0 || glm::length( Headings[ Index - 1 ] ) < 0.5 ) { return node.along; }
    return node.along * ( glm::dot( node.along, Headings[ Index - 1 ] ) >= 0.0 ? -1.0 : 1.0 );
}

// linka przez węzły (zaciski do listy modeli albo bryły); zwraca punkty linki
std::vector<glm::dvec3>
connector_cable( connector_nodes const &Nodes, std::vector<catenary::solid_vertex> &Solid, connector_clamps *Clamps ) {
    std::vector<glm::dvec3> points;
    if( Nodes.size() < 2 ) { return points; }
    std::vector headings( Nodes.size(), glm::dvec3 { 0.0 } );
    for( std::size_t index = 0; index < Nodes.size(); ++index ) {
        if( glm::length( Nodes[ index ].along ) > 0.5 ) { headings[ index ] = connector_heading( Nodes, headings, index ); }
    }
    glm::dvec3 const up { 0.0, 1.0, 0.0 };
    for( std::size_t index = 0; index < Nodes.size(); ++index ) {
        auto const &node { Nodes[ index ] };
        auto const &heading { headings[ index ] };
        auto const half { node.part.empty() ? kBarrelHalf : clamp_shape_of( node.part ).half };
        auto const entry { node.at - heading * half };
        if( index == 0 ) { points.push_back( entry ); }
        else {
            auto const from { points.back() };
            auto const &before { headings[ index - 1 ] };
            // linka zawraca (łącznik między łańcuchami, oba zaciski w tym samym miejscu przęsła): z tulei wychodzi dłużej wzdłuż liny
            // i dopiero potem łukiem w górę (Jan 2026-12-05: łamała się w pętlę zaraz za zaciskiem)
            auto const turning { glm::length( before ) > 0.5 && glm::length( heading ) > 0.5 && glm::dot( before, heading ) < -0.5 };
            // każda linka trochę inna: dłuższe / krótsze wyjścia, wyższy / niższy łuk i odchylenie w bok, stałe dla miejsca
            auto const vary = [ &node ]( std::uint32_t const Salt, double const Spread ) { return 1.0 + Spread * ( 2.0 * cord_random( node.at, Salt ) - 1.0 ); };
            // Jan 2026-12-06: między łańcuchami na różnych wysokościach (sieć poderwana) linki robiły duże pętle i odbijały w górę,
            // wbijając się w linę: zawracająca linka wychodzi z tulei na stałą długość (nie 45% odległości), a łuk w górę maleje
            // o tyle, o ile linka schodzi w dół (łuk tylko między linami na podobnej wysokości)
            auto handle { std::clamp( 0.45 * glm::length( entry - from ), 0.06, 0.5 ) * vary( 1, 0.15 ) };
            if( turning ) { handle = kTurnHandle * vary( 2, 0.15 ); }
            // zwis z luzem (ujemny) najwyżej o połowę odległości zacisków (Jan 2026-12-06: między bliskimi linami zwora rozjazdowa robiła
            // długą pętlę w dół do przewodu - ma iść krótkim "S" z zacisku do zacisku)
            auto const slack { -std::min( -node.lift, 0.5 * glm::length( entry - from ) ) };
            auto const lift { ( node.lift > 0.0 ? std::max( 0.0, node.lift - std::max( 0.0, from.y - entry.y ) ) : slack ) * vary( 3, 0.25 ) };
            auto side { glm::cross( up, entry - from ) };
            side = glm::length( side ) > 1e-6 ? glm::normalize( side ) : glm::dvec3 { 0.0 };
            auto const sway { side * ( kCordSway * ( 2.0 * cord_random( node.at, 4 ) - 1.0 ) ) };
            auto const p1 { from + before * handle + up * lift + sway };
            auto const p2 { entry - heading * handle + up * lift + sway };
            int constexpr steps { 16 };
            for( int step = 1; step <= steps; ++step ) {
                auto const t { static_cast<double>( step ) / steps };
                auto const u { 1.0 - t };
                points.push_back( from * ( u * u * u ) + p1 * ( 3.0 * u * u * t ) + p2 * ( 3.0 * u * t * t ) + entry * ( t * t * t ) );
            }
        }
        if( glm::length( heading ) > 0.5 ) {
            points.push_back( node.at + heading * half );
            connector_clamp_at( Clamps, Solid, node.rope, node.at, node.along, node.part );
        }
    }
    add_tube( Solid, points, kConnectorRadius );
    return points;
}

// przewody przekroju dołożone do węzłów po kolei od najbliższego ostatniemu węzłowi (pierwszy z łukiem Lift, kolejne po przewodach)
void
connector_wires( connector_nodes &Nodes, std::vector<glm::dvec3> Wires, glm::dvec3 const &Along, double const Lift ) {
    auto first { true };
    while( false == Wires.empty() ) {
        auto const &last { Nodes.back().at };
        auto const nearest { std::ranges::min_element( Wires, {}, [ &last ]( glm::dvec3 const &Wire ) { return glm::length( Wire - last ); } ) };
        Nodes.push_back( barrel_node( *nearest, Along, false, first ? Lift : 0.05 ) );
        Wires.erase( nearest );
        first = false;
    }
}

} // namespace

// kształt łącznika 0640 wg typu sieci (karta 33-0640 ESN i 2010; sieci 1, 2 - stara 13-0601 wyk. 1); sieci bez karty wg przewodów i lin
int
connector_kind( int const Code, bool const Singlewire, bool const Tworopes ) {
    switch( Code ) {
    case 1:
    case 2:
        return 1;
    case 3:
    case 4:
    case 26:
    case 30:
        return 3;
    case 10:
        return 10;
    case 20:
        return 20;
    case 32:
    case 35:
        return 32;
    case 36:
    case 37:
        return 36;
    default:
        break;
    }
    if( Singlewire ) { return 10; }
    return Tworopes ? 32 : 3;
}

// koniec łańcucha (0 - początek, 1 - koniec), przy którym leży jego przęsło Span: część wspólna przęsła naprężenia jest przy końcu łańcucha.
// Przęsło w samym środku krótkiego łańcucha (użytkownik 2026-12-13: l17 - kotwienie i trzy słupy, przęsło naprężenia na środkowym
// przęśle) - koniec z kotwieniem, gdy jest tylko z jednej strony, inaczej ten izolowany
int
overlap_end( scene_chain const &Chain, std::size_t const Span ) {
    auto const last { Chain.spans.empty() ? std::size_t { 0 } : Chain.spans.size() - 1 };
    if( Span < last - std::min( Span, last ) ) { return 0; }
    if( last - std::min( Span, last ) < Span ) { return 1; }
    auto const &data { Chain.data };
    if( data.anchor_start.empty() != data.anchor_end.empty() ) { return data.anchor_start.empty() ? 1 : 0; }
    return ( data.isolated[ 1 ] && false == data.isolated[ 0 ] ) ? 1 : 0;
}

// przęsło naprężenia łańcuchów A i B (ich przęsła SpanA, SpanB) zwarte łącznikiem 0640: żaden z końców tego przęsła naprężenia nie
// izolowany. O zwarciu decyduje tylko budowa przęsła, nie nazwy zasilaczy łańcuchów (użytkownik 2026-12-13: prąd liczy się od kabla
// podstacji po kolei; wcześniej przęsło łańcuchów z różnymi zasilaczami było rozdzielone i bez izolatorów). Izolacja drugiego końca
// łańcucha (inne przęsło naprężenia) nie liczy się tutaj. Rysowanie łącznika, panel i obwód prądu biorą to samo
bool
chains_shorted( scene_chain const &A, std::size_t const SpanA, scene_chain const &B, std::size_t const SpanB ) {
    auto const apart = []( scene_chain const &Chain, std::size_t const Span ) {
        auto const end { overlap_end( Chain, Span ) };
        return Chain.data.isolated[ end ] || section_break_at( Chain, static_cast<std::size_t>( end ) ).has_value();
    };
    return false == apart( A, SpanA ) && false == apart( B, SpanB );
}

// miejsce łącznika na przęśle A-B (ułamek T) przesunięte wzdłuż przęsła tak, żeby linka z zaciskami nie wpadła na wieszak żadnego
// z łańcuchów (Jan 2026-12-04: "wpierdoliło się centralnie weń"): najmniejsze przesunięcie, co 5 cm, do 1,5 m, nie bliżej końca niż 1 m
double constexpr kConnectorHangerClear { 0.35 };
glm::dvec3
connector_clear_of( glm::dvec3 const &A, glm::dvec3 const &B, double const T, std::vector<glm::dvec3> const &Hangers ) {
    auto const length { std::hypot( B.x - A.x, B.z - A.z ) };
    if( length < 2.0 || Hangers.empty() ) { return A + ( B - A ) * T; }
    glm::dvec3 const along { ( B.x - A.x ) / length, 0.0, ( B.z - A.z ) / length };
    auto const clear = [ & ]( double const At ) {
        auto const place { A + ( B - A ) * ( At / length ) };
        return std::ranges::none_of( Hangers, [ & ]( glm::dvec3 const &Hanger ) {
            glm::dvec3 const offset { Hanger.x - place.x, 0.0, Hanger.z - place.z };
            return std::abs( glm::dot( offset, along ) ) < kConnectorHangerClear && glm::length( offset ) < 3.0; } );
    };
    auto const start { T * length };
    for( int step = 0; step <= 30; ++step ) {
        for( auto const sign : { 1.0, -1.0 } ) {
            auto const at { start + sign * 0.05 * step };
            if( at >= 1.0 && at <= length - 1.0 && clear( at ) ) { return A + ( B - A ) * ( at / length ); }
        }
    }
    return A + ( B - A ) * T;
}

// w planie od miejsca Place do bliższego końca łańcucha (kotwienia albo skrajnego podwieszenia)
double
chain_end_distance( scene_chain const &Chain, glm::dvec3 const &Place ) {
    auto best { std::numeric_limits<double>::max() };
    auto const points { chain_points( Chain ) };
    if( points == 0 ) { return best; }
    for( auto const point : { std::size_t { 0 }, points - 1 } ) {
        std::array<double, 3> wire {};
        std::array<double, 3> rope {};
        bool anchored { false };
        if( chain_point( Chain, point, wire.data(), rope.data(), anchored ) ) { best = std::min( best, std::hypot( wire[ 0 ] - Place.x, wire[ 2 ] - Place.z ) ); }
    }
    return best;
}

// część przęsła A-B (m od A), na której biegnie obok łańcuch Other: od A do B, a gdzie jego skrajne podwieszenie wypada w środku przęsła
// (słupy łańcuchów mijają się - Jan 2026-12-06, lk61) - do niego, dalej Other idzie już do kotwy
struct common_part {
    double low { 0.0 };
    double high { 0.0 };
};
common_part
chain_common_part( scene_chain const &Other, glm::dvec3 const &A, glm::dvec3 const &B ) {
    glm::dvec2 const start { A.x, A.z };
    glm::dvec2 const line { B.x - A.x, B.z - A.z };
    auto const plan { glm::length( line ) };
    common_part part { 0.0, glm::length( B - A ) };
    if( plan < 1e-6 ) { return part; }
    auto const scale { part.high / plan };
    auto const direction { line / plan };
    // przewody podwieszeń łańcucha (bez kotwień), w planie
    std::vector<glm::dvec2> wires;
    for( std::size_t point = 0; point < chain_points( Other ); ++point ) {
        std::array<double, 3> wire {};
        std::array<double, 3> rope {};
        bool anchored { false };
        if( chain_point( Other, point, wire.data(), rope.data(), anchored ) && false == anchored ) { wires.emplace_back( wire[ 0 ], wire[ 2 ] ); }
    }
    if( wires.size() < 2 ) { return part; }
    auto const limit = [ &part, &start, &direction, plan, scale ]( glm::dvec2 const &End, glm::dvec2 const &Next ) {
        auto const offset { End - start };
        auto const along { glm::dot( offset, direction ) };
        if( along <= 0.0 || along >= plan || glm::length( offset - direction * along ) >= kOverlapReach ) { return; }
        if( glm::dot( Next - End, direction ) > 0.0 ) { part.low = std::max( part.low, along * scale ); }
        else { part.high = std::min( part.high, along * scale ); }
    };
    limit( wires.front(), wires[ 1 ] );
    limit( wires.back(), wires[ wires.size() - 2 ] );
    return part;
}

// connectors of two chains that share a span, being drawn (overlap_connector)
struct overlap_drawing {
    scene_chain const &chain;
    scene_chain const &other;
    glm::dvec3 a;                   // przewód na obu końcach przęsła
    glm::dvec3 b;
    TTraction &mine;
    int code { 0 };                 // numer sieci
    std::vector<catenary::solid_vertex> &solid;
    connector_clamps *clamps;
};

// one connector: the sections of both chains in its place
struct overlap_place {
    glm::dvec3 at;
    connector_cut here;
    connector_cut there;
    bool dropmine { true };         // "S" schodzi do łańcucha, którego jest to przęsło
    glm::dvec3 along { 0.0 };       // wzdłuż przęsła
};

// przekrój łańcucha "up" i łańcucha, do którego schodzi "S"
struct overlap_cuts {
    connector_cut up;
    connector_cut drop;
};

// łańcuch i jego przęsło, które jest przęsłem Span; numer łańcucha poza listą, gdy żaden go nie ma
struct chain_span_index {
    std::size_t chain { 0 };
    std::size_t span { 0 };
};

chain_span_index
chain_of_span( TTraction const *Span ) {
    for( std::size_t c = 0; c < Chains.size(); ++c ) {
        if( auto const found { std::ranges::find( Chains[ c ].spans, Span ) }; found != Chains[ c ].spans.end() ) {
            return { c, static_cast<std::size_t>( found - Chains[ c ].spans.begin() ) };
        }
    }
    return { Chains.size(), 0 };
}

// przęsło From łańcucha jest wspólne z łańcuchem Other
bool
runs_beside( scene_chain const &Chain, std::size_t const From, scene_chain const &Other ) {
    std::array<double, 3> w0;
    std::array<double, 3> r0;
    std::array<double, 3> w1;
    std::array<double, 3> r1;
    bool anchored0;
    if( bool anchored1; From + 1 >= chain_points( Chain ) || false == chain_point( Chain, From, w0.data(), r0.data(), anchored0 ) || false == chain_point( Chain, From + 1, w1.data(), r1.data(), anchored1 ) ) { return false; }
    auto const *span { shared_span( Chain, From, glm::dvec3 { w0[ 0 ], w0[ 1 ], w0[ 2 ] }, glm::dvec3 { w1[ 0 ], w1[ 1 ], w1[ 2 ] } ) };
    return span != nullptr && std::ranges::find( Other.spans, span ) != Other.spans.end();
}

// drugi łańcuch: jego przęsło, które obejmuje to miejsce (wspólne albo sąsiednie - nie przycinane do końców wspólnego)
TTraction *
other_span_at( overlap_drawing const &Drawing, glm::dvec3 const &Place ) {
    for( auto *span : Drawing.other.spans ) {
        if( span != nullptr && connector_cut_of( *span, Place ).valid() ) { return span; }
    }
    return nullptr;
}

// przekroje obu łańcuchów w miejscu At (Jan 2026-12-06: kolejne linki brały wysokość z przekroju
// pierwszej, przesuniętą tylko w planie - przy słupie lina nośna opada, więc zaciski dalszych linek mijały linę i przewody)
bool
overlap_cuts_at( overlap_drawing const &Drawing, glm::dvec3 const &At, connector_cut &Here, connector_cut &There ) {
    Here = connector_cut_of( Drawing.mine, At );
    There = connector_cut{};
    if( auto const *span { other_span_at( Drawing, At ) }; span != nullptr ) { There = connector_cut_of( *span, At ); }
    if( false == Here.valid() || false == There.valid() ) { return false; }
    connector_barrels( Here );
    connector_barrels( There );
    return true;
}

// przekrój przesunięty o Shift (każda linka swój): "up" i "drop" tych samych łańcuchów co w miejscu łącznika; false - poza przęsłem
bool
shifted_cuts( overlap_drawing const &Drawing, overlap_place const &Place, double const Shift, overlap_cuts &Cuts ) {
    connector_cut mineat;
    connector_cut theirsat;
    if( false == overlap_cuts_at( Drawing, Place.at + Place.along * Shift, mineat, theirsat ) || mineat.wires.size() != Place.here.wires.size() || theirsat.wires.size() != Place.there.wires.size() ) { return false; }
    Cuts.up = Place.dropmine ? theirsat : mineat;
    Cuts.drop = Place.dropmine ? mineat : theirsat;
    return true;
}

double
lowest_wire( connector_cut const &Cut ) {
    auto low { Cut.wires.front().y };
    for( auto const &wire : Cut.wires ) { low = std::min( low, wire.y ); }
    return low;
}

glm::dvec3
nearest_in_plan( std::vector<glm::dvec3> const &Points, glm::dvec3 const &To ) {
    return *std::ranges::min_element( Points, {}, [ &To ]( glm::dvec3 const &Point ) { return std::hypot( Point.x - To.x, Point.z - To.z ); } );
}

// linka przewód - lina - łuk w górę - lina drugiego łańcucha - jego przewód
void
wire_to_wire_cable( overlap_drawing const &Drawing, overlap_place const &Place, connector_cut const &Up, glm::dvec3 const &Wireup, connector_cut const &Drop, glm::dvec3 const &Wiredrop ) {
    auto const &along { Place.along };
    connector_cable( { barrel_node( Wireup, along, false ), barrel_node( connector_rope_over( Up, Wireup ), along, true ),
        barrel_node( connector_rope_over( Drop, Wiredrop ), along, true, kRopeArcLift ), barrel_node( Wiredrop, along, false ) }, Drawing.solid, Drawing.clamps );
}

// osobne linki od przewodu k jednego łańcucha do przewodu k drugiego, co Step wzdłuż przęsła; zwraca, dla ilu przewodów
std::size_t
draw_wire_cables( overlap_drawing const &Drawing, overlap_place const &Place, double const Step ) {
    auto const count { std::min( Place.here.wires.size(), Place.there.wires.size() ) };
    for( std::size_t wire = 0; wire < count; ++wire ) {
        overlap_cuts cuts;
        if( false == shifted_cuts( Drawing, Place, Step * static_cast<double>( wire ), cuts ) ) { continue; }
        wire_to_wire_cable( Drawing, Place, cuts.up, cuts.up.wires[ wire ], cuts.drop, cuts.drop.wires[ wire ] );
    }
    return count;
}

// sieci 3, 4, 26, 30: jedna linka - lina - lina i "S" do obu przewodów pracującej; zacisk drugiego przewodu dalej wzdłuż
// przęsła, między nimi mały łuk
void
draw_overlap_rope_cable( overlap_drawing const &Drawing, overlap_place const &Place ) {
    auto const &drop { Place.dropmine ? Place.here : Place.there };
    auto const &up { Place.dropmine ? Place.there : Place.here };
    auto const &along { Place.along };
    auto const rope { connector_rope_over( drop, drop.wires.front() ) };
    auto const first { nearest_in_plan( drop.wires, rope ) };
    connector_nodes nodes;
    if( overlap_cuts cuts; drop.wires.size() > 1 && shifted_cuts( Drawing, Place, kConnectorShift, cuts ) ) {
        auto const second { std::ranges::max_element( cuts.drop.wires, {}, [ &first ]( glm::dvec3 const &Wire ) { return glm::length( Wire - first ); } ) };
        nodes.push_back( barrel_node( *second, along, false ) );
    }
    nodes.push_back( barrel_node( first, along, false, nodes.empty() ? 0.0 : 0.05 ) );
    nodes.push_back( barrel_node( rope, along, true ) );
    nodes.push_back( barrel_node( nearest_in_plan( up.ropes, rope ), along, true, kRopeArcLift ) );
    connector_cable( nodes, Drawing.solid, Drawing.clamps );
}

// sieci 32, 35, 36, 37: linka na każdy przewód pracującej - "S" na jej linę i łuk na linę drugiej (przy dwóch linach każda na swoją)
void
draw_overlap_wire_drops( overlap_drawing const &Drawing, overlap_place const &Place ) {
    auto const &along { Place.along };
    auto const count { ( Place.dropmine ? Place.here : Place.there ).wires.size() };
    for( std::size_t wire = 0; wire < count; ++wire ) {
        overlap_cuts cuts;
        if( false == shifted_cuts( Drawing, Place, kConnectorShift * static_cast<double>( wire ), cuts ) ) { continue; }
        auto const wiredrop { cuts.drop.wires[ wire ] };
        auto const rope { cuts.drop.ropes[ std::min( wire, cuts.drop.ropes.size() - 1 ) ] };
        auto const ropeup { cuts.up.ropes[ std::min( wire, cuts.up.ropes.size() - 1 ) ] };
        connector_cable( { barrel_node( wiredrop, along, false ), barrel_node( rope, along, true ), barrel_node( ropeup, along, true, kRopeArcLift ) }, Drawing.solid, Drawing.clamps );
    }
}

// linka od zacisku do zacisku (Jan 2026-12-04: bez łącznika 9861-1 nad łańcuchami, "od każdej złączki do każdej złączki"):
// przewody łańcucha "up" (sieć 10, 20, stara 1) - jego lina - łuk w górę - lina łańcucha pracującego - jego przewody
void
draw_overlap_cables( overlap_drawing const &Drawing, overlap_place const &Place, int const Kind ) {
    if( Kind == 1 ) {
        // stara karta 13-0601 wyk. 1 (sieci 1, 2): dwa łączniki obok siebie, po jednym przewodzie każdego łańcucha
        draw_wire_cables( Drawing, Place, 0.4 );
        return;
    }
    if( Kind == 10 ) {
        auto const &drop { Place.dropmine ? Place.here : Place.there };
        auto const &up { Place.dropmine ? Place.there : Place.here };
        wire_to_wire_cable( Drawing, Place, up, up.wires.front(), drop, nearest_in_plan( drop.wires, connector_rope_over( drop, drop.wires.front() ) ) );
        return;
    }
    if( Kind == 3 ) { draw_overlap_rope_cable( Drawing, Place ); return; }
    if( Kind == 32 || Kind == 36 ) { draw_overlap_wire_drops( Drawing, Place ); return; }
    // sieć 20 (Jan 2026-12-04): osobne linki - przewód k jednego łańcucha przez liny obu do przewodu k drugiego (dla każdego
    // przewodu) i jeszcze jedna lina - lina; kolejne linki przesunięte wzdłuż przęsła, żeby zaciski się nie nakładały - każda
    // z przekroju w swoim miejscu
    auto const count { draw_wire_cables( Drawing, Place, kConnectorShift ) };
    if( overlap_cuts cuts; shifted_cuts( Drawing, Place, kConnectorShift * static_cast<double>( count ), cuts ) ) {
        connector_cable( { barrel_node( cuts.up.ropes.front(), Place.along, true ), barrel_node( nearest_in_plan( cuts.drop.ropes, cuts.up.ropes.front() ), Place.along, true, kRopeArcLift ) }, Drawing.solid, Drawing.clamps );
    }
}

// łącznik w ułamku T przęsła (odsunięty od wieszaków)
void
draw_overlap_connector( overlap_drawing const &Drawing, double const T ) {
    auto const &a { Drawing.a };
    auto const &b { Drawing.b };
    auto hangers { catenary_span_hangers( Drawing.mine ) };
    if( auto const *span { other_span_at( Drawing, a + ( b - a ) * T ) }; span != nullptr ) { std::ranges::copy( catenary_span_hangers( *span ), std::back_inserter( hangers ) ); }
    overlap_place place;
    place.at = connector_clear_of( a, b, T, hangers );
    auto &here { place.here };
    auto &there { place.there };
    if( false == overlap_cuts_at( Drawing, place.at, here, there ) ) { return; }
    auto const singlewire { here.wires.size() < 2 && there.wires.size() < 2 };
    auto const tworopes { here.ropes.size() > 1 || there.ropes.size() > 1 };
    auto const kind { connector_kind( Drawing.code, singlewire, tworopes ) };
    // "S" schodzi do łańcucha, którego przewód jest tu niżej (pracujący); drugi tylko na linie
    place.dropmine = lowest_wire( here ) <= lowest_wire( there );
    // przy słupie krzyżowym łańcuch, który się tu zaczyna / kończy (bliżej swojej kotwy), ma podpinkę do samej liny nośnej (Jan 2026-12-06)
    if( kind == 3 || kind == 32 || kind == 36 ) { place.dropmine = chain_end_distance( Drawing.chain, place.at ) > chain_end_distance( Drawing.other, place.at ); }
    place.along = ( place.dropmine ? here : there ).along;
    draw_overlap_cables( Drawing, place, kind );
}

// sieci 10 i 20 (karta 0640 bez uwagi „przy każdym słupie krzyżowym”; użytkownik 2026-11-22: „wpierdol pomiędzy na przęśle”):
// jeden łącznik w połowie środkowego przęsła części wspólnej (przy parzystej liczbie przęseł - pierwszego z dwóch środkowych);
// sieć bez typu z jednym przewodem jezdnym tak samo
bool
one_overlap_connector( scene_chain const &Chain, int const Code ) {
    auto const *type { Chain.data.type.empty() ? nullptr : catenary::types().find( Chain.data.type ) };
    return Code == 10 || Code == 20 || ( Code <= 0 && type != nullptr && type->type.contact_count < 2 );
}

// przęsło Span jest środkowe w części wspólnej z łańcuchem Other
bool
middle_shared_span( scene_chain const &Chain, std::size_t const Span, scene_chain const &Other ) {
    std::size_t before { 0 };
    std::size_t after { 0 };
    while( before < Span && runs_beside( Chain, Span - before - 1, Other ) ) { ++before; }
    while( runs_beside( Chain, Span + after + 1, Other ) ) { ++after; }
    return before == ( before + after ) / 2; // NOSONAR(cpp:S6179) std::midpoint rounds towards its first argument, this rounds down
}

void
overlap_connector( scene_chain const &Chain, std::size_t const Span, std::vector<catenary::solid_vertex> &Solid, connector_clamps *Clamps = nullptr ) {
    auto const index { static_cast<std::size_t>( &Chain - Chains.data() ) };
    if( index >= Chains.size() || Span + 1 >= chain_points( Chain ) || Span >= Chain.spans.size() || Chain.spans[ Span ] == nullptr ) { return; }
    std::array<double, 3> wa;
    std::array<double, 3> wb;
    std::array<double, 3> ra;
    std::array<double, 3> rb;
    bool anchoreda;
    bool anchoredb;
    if( false == chain_point( Chain, Span, wa.data(), ra.data(), anchoreda ) || false == chain_point( Chain, Span + 1, wb.data(), rb.data(), anchoredb ) ) { return; }
    if( anchoreda || anchoredb ) { return; }
    glm::dvec3 const a { wa[ 0 ], wa[ 1 ], wa[ 2 ] };
    glm::dvec3 const b { wb[ 0 ], wb[ 1 ], wb[ 2 ] };
    // przęsło wspólne z innym łańcuchem
    auto const *shared { shared_span( Chain, Span, a, b ) };
    if( shared == nullptr ) { return; }
    auto const shortened { overlap_span( a, b, index ) == nullptr };
    auto const [ otherchain, otherspan ] { chain_of_span( shared ) };
    if( otherchain >= Chains.size() || otherchain > index ) { return; }   // rysuje łańcuch o wyższym numerze (przy wczytaniu ten drugi już jest)
    auto const &other { Chains[ otherchain ] };
    if( false == chains_shorted( Chain, Span, other, otherspan ) ) { return; }
    auto const length { glm::length( b - a ) };
    auto const common { chain_common_part( other, a, b ) };
    if( common.high - common.low < 2.0 * kConnectorFromPole ) { return; }
    auto &mine { *Chain.spans[ Span ] };
    overlap_drawing const drawing { Chain, other, a, b, mine, catenary_span_code( mine ), Solid, Clamps };
    // a shortened overlap: one connector halfway between the crossing poles, two of them 1.5 m from each would be on top of each other
    // (ZAŁOŻENIE; Jan 2026-12-26: the disconnector which joins the feeders there is halfway too)
    if( shortened ) {
        draw_overlap_connector( drawing, 0.5 * ( common.low + common.high ) / length );
        return;
    }
    if( one_overlap_connector( Chain, drawing.code ) ) {
        if( middle_shared_span( Chain, Span, other ) ) { draw_overlap_connector( drawing, 0.5 * ( common.low + common.high ) / length ); }
        return;
    }
    // słup krzyżowy to koniec części wspólnej: przęsło przed (za) nim nie jest już wspólne z tym łańcuchem albo go nie ma.
    // Łącznik po stronie części wspólnej, 1,5 m od słupa krzyżowego
    auto const crossstart { Span == 0 || false == runs_beside( Chain, Span - 1, other ) };
    auto const crossend { false == runs_beside( Chain, Span + 1, other ) };
    if( crossstart || common.low > 0.0 ) { draw_overlap_connector( drawing, ( common.low + kConnectorFromPole ) / length ); }
    if( crossend || common.high < length ) { draw_overlap_connector( drawing, ( common.high - kConnectorFromPole ) / length ); }
}

// przewód rozdzielczy 3 kV (karta 0639; wpis uszynienia z przewodem "feeder", użytkownik 2026-11-22): punkt jego liny najbliżej
// miejsca Place w planie (odcinki prosto między słupami, bez zwisu); false - nie ma takiego w pliku albo bez słupów
bool line_point_near( std::string_view const File, std::string_view const Name, glm::dvec3 const &Place, glm::dvec3 &Point, std::string *Line = nullptr );

// zaciski połączenia z linią nad siecią: przewody jezdne, lina nośna, linia (pusto - 6601 / 6605 jak w 0650 / 0652)
struct line_clamps {
    std::string wire;
    std::string rope;
    std::string line;
};

// zaciski połączenia przewodu wzmacniającego AFL z siecią wg starego Kolprojektu (kolprojekt1.pdf s. 216-217, karty 23-0621 - lina 95 / 120,
// 23-0622 - lina 70; nowy katalog tego połączenia nie ma): na przewodach jezdnych 5400-6 (BN-65/9317-08), na linie nośnej 5590-2 / 5590-1
// (BN-66/9317-38), na przewodzie AFL zacisk Cu-Al 5630-5 (AFL 70-120) / 5630-8 (AFL 150-185, z końcówką 6306-9 na linie L185).
// Modele Jana 2026-12-05 (kształt z ich punktów, clamp_shape_of); bez modelu - bryły zastępcze
line_clamps
feeder_clamps( std::string_view const Line, double const Messenger ) {
    auto const big { Line.find( "185" ) != std::string_view::npos || Line.find( "150" ) != std::string_view::npos };
    return { "5400-06", Messenger > 0.0 && Messenger < 80.0 ? "5590-01" : "5590-02", big ? "5630-08" : "5630-05" };
}

// połączenie z przewodem rozdzielczym (33-0650 pośrednie, 33-0652 końcowe): "S" z przewodów jezdnych na linę, z liny łukiem w górę
// do przewodu rozdzielczego (zacisk 6605-8, łącznik 9861-1 przy nim); z przewodem wzmacniającym AFL ten sam kształt (karty 0621 / 0622)
// z innymi zaciskami (Parts)
void
line_connection( connector_cut const &Here, glm::dvec3 const &Line, std::vector<catenary::solid_vertex> &Solid, connector_clamps *Clamps, line_clamps const &Parts = {} ) {
    // przewody jezdne (od najdalszego od liny) - lina - łuk do przewodu rozdzielczego (6605-8 tuleją pod nim)
    auto const rope { Here.ropes.front() };
    auto wires { Here.wires };
    std::ranges::sort( wires, [ &rope ]( glm::dvec3 const &L, glm::dvec3 const &R ) { return glm::length( L - rope ) > glm::length( R - rope ); } );
    connector_nodes nodes;
    for( auto const &wire : wires ) { nodes.push_back( barrel_node( wire, Here.along, false, nodes.empty() ? 0.0 : 0.05, Parts.wire ) ); }
    nodes.push_back( barrel_node( rope, Here.along, true, 0.0, Parts.rope ) );
    nodes.push_back( barrel_node( Line + glm::dvec3 { 0.0, kRopeBarrel, 0.0 }, Here.along, true, 0.25, Parts.line ) );
    connector_cable( nodes, Solid, Clamps );
}

// numer typu sieci łańcucha z pliku (0 - bez typu albo nie ma takiego)
int
chain_code( std::string_view const File, std::string_view const Name ) {
    for( auto const &chain : Chains ) {
        if( chain.removed || chain.file != File || chain.data.name != Name ) { continue; }
        auto const *type { chain.data.type.empty() ? nullptr : catenary::types().find( chain.data.type ) };
        return type != nullptr ? type->type.code : 0;
    }
    return 0;
}

// przekrój w miejscu Place innego łańcucha z tego samego pliku, o nazwie Name: jego przęsło nad tym miejscem (bez niego - nieważny)
connector_cut
named_chain_cut( scene_chain const &Chain, std::string_view const Name, glm::dvec3 const &Place ) {
    auto const other { std::ranges::find_if( Chains, [ &Chain, Name ]( scene_chain const &Other ) {
        return false == Other.removed && Other.data.dismantled <= 0 && Other.file == Chain.file && Other.data.name == Name && &Other != &Chain; } ) };
    connector_cut cut;
    if( other == Chains.end() ) { return cut; }
    for( auto const *span : other->spans ) {
        if( span == nullptr ) { continue; }
        cut = connector_cut_of( *span, Place );
        if( cut.valid() ) { break; }
    }
    return cut;
}

// sieć 32/35/36/37
bool
heavy_network( int const Code ) {
    return Code == 32 || Code == 35 || Code == 36 || Code == 37;
}

// connections of a chain over one of its spans, being drawn (chain_connections)
struct connection_drawing {
    scene_chain const &chain;
    TTraction &span;
    std::vector<catenary::solid_vertex> &solid;
    connector_clamps *clamps;
};

// połączenie z linią nad siecią (0650 / 0652)
void
draw_line_connection( connection_drawing const &Drawing, std::string const &Linename, glm::dvec3 const &Place, connector_cut const &Here ) {
    glm::dvec3 line;
    std::string linetype;
    if( false == Here.valid() || false == line_point_near( Drawing.chain.file, Linename, Place, line, &linetype ) ) { return; }
    // przewód wzmacniający AFL: zaciski z kart 0621 / 0622
    auto const &data { Drawing.chain.data };
    auto const *catalog { cantilevers() };
    auto const *type { data.type.empty() ? nullptr : catenary::types().find( data.type ) };
    auto const *kind { catalog != nullptr ? catalog->earthing_line( linetype ) : nullptr };
    auto const feeder { kind != nullptr && kind->feeder && linetype.starts_with( "AFL" ) };
    auto const messenger { type != nullptr ? type->messenger_wire.area * 1e6 : 0.0 };
    line_connection( Here, line, Drawing.solid, Drawing.clamps, feeder ? feeder_clamps( linetype, messenger ) : line_clamps {} );
}

// przekrój z zaciskami w miejscu linki numer Index; false - poza przęsłem albo bez tylu przewodów
bool
cable_cut( connector_cut &Cut, std::size_t const Index ) {
    if( false == Cut.valid() || Cut.wires.size() <= Index ) { return false; }
    connector_barrels( Cut );
    return true;
}

// połączenie bezpośrednie z innym łańcuchem
void
draw_chain_connection( connection_drawing const &Drawing, std::string const &Othername, bool const Middlepiece, glm::dvec3 const &Place, connector_cut const &Here ) {
    auto const &chain { Drawing.chain };
    auto there { named_chain_cut( chain, Othername, Place ) };
    if( false == Here.valid() || false == there.valid() ) { return; }
    connector_barrels( there );
    // sieć 32/35/36/37 z drugiej albo tej strony (karty 13-0654 / 13-0659 z 2010: z siecią C120-2C): linka do każdego przewodu
    auto const cables { heavy_network( chain_code( chain.file, chain.data.name ) ) || heavy_network( chain_code( chain.file, Othername ) ) ? std::min( Here.wires.size(), there.wires.size() ) : std::size_t { 1 } };
    std::vector<glm::dvec3> cable;
    std::array<glm::dvec3, 2> ropes { glm::dvec3 { 0.0 }, glm::dvec3 { 0.0 } };
    for( std::size_t index = 0; index < cables; ++index ) {
        // każda linka z przekroju w swoim miejscu (Jan 2026-12-06: przesunięte brały wysokość z pierwszej i mijały linę)
        auto const at { Place + Here.along * ( 0.3 * static_cast<double>( index ) ) };
        auto herecut { index == 0 ? Here : connector_cut_of( Drawing.span, at ) };
        if( index > 0 && false == cable_cut( herecut, index ) ) { continue; }
        auto therecut { index == 0 ? there : named_chain_cut( chain, Othername, at ) };
        if( index > 0 && false == cable_cut( therecut, index ) ) { continue; }
        auto const wirehere { herecut.wires[ index ] };
        auto const wirethere { therecut.wires[ index ] };
        ropes[ 0 ] = connector_rope_over( herecut, wirehere );
        ropes[ 1 ] = connector_rope_over( therecut, wirethere );
        cable = connector_cable( { barrel_node( wirehere, Here.along, false ), barrel_node( ropes[ 0 ], Here.along, true ),
            barrel_node( ropes[ 1 ], Here.along, true, kSwitchArcLift ), barrel_node( wirethere, Here.along, false ) }, Drawing.solid, Drawing.clamps );
    }
    if( false == Middlepiece || cable.empty() ) { return; }
    // łącznik 9861-1 w łuku między linami - w najniższym miejscu zwisu linki między nimi (wcześniej w szczycie łuku w górę)
    auto const middle { ( ropes[ 0 ] + ropes[ 1 ] ) * 0.5 + glm::dvec3 { 0.0, 0.75 * kSwitchArcLift, 0.0 } };
    auto const low { std::ranges::min_element( cable, {}, [ &middle ]( glm::dvec3 const &Point ) { return glm::length( Point - middle ); } ) };
    add_box( Drawing.solid, *low, Here.along, 0.06, 0.05 );
}

// połączenia bezpośrednie z innym łańcuchem (33-0642 równoległe, 33-0648 rozjazdowe): przewód tego łańcucha - "S" w górę na jego
// linę - łuk - lina drugiego - "S" w dół do jego przewodu (zacisk na pierwszym przewodzie jezdnym, karta: 6601 po jednym z każdej
// strony); 0642 z łącznikiem 9861-1 w szczycie łuku. Drugi łańcuch: jego przęsło nad tym miejscem
void
chain_connections( scene_chain const &Chain, std::size_t const Span, std::vector<catenary::solid_vertex> &Solid, connector_clamps *Clamps = nullptr ) {
    auto const &data { Chain.data };
    if( data.connections.empty() || Span >= Chain.spans.size() || Chain.spans[ Span ] == nullptr ) { return; }
    std::array<double, 3> wa;
    std::array<double, 3> wb;
    std::array<double, 3> ra;
    std::array<double, 3> rb;
    bool anchoreda;
    if( bool anchoredb; false == chain_point( Chain, Span, wa.data(), ra.data(), anchoreda ) || false == chain_point( Chain, Span + 1, wb.data(), rb.data(), anchoredb ) ) { return; }
    glm::dvec3 const a { wa[ 0 ], wa[ 1 ], wa[ 2 ] };
    glm::dvec3 const b { wb[ 0 ], wb[ 1 ], wb[ 2 ] };
    auto const plan { std::hypot( b.x - a.x, b.z - a.z ) };
    if( plan < 1e-3 ) { return; }
    auto const offset { data.anchor_start.empty() ? 0u : 1u };
    connection_drawing const drawing { Chain, *Chain.spans[ Span ], Solid, Clamps };
    for( auto const &connection : data.connections ) {
        if( auto const found { std::ranges::find( data.suspensions, connection.after ) }; found == data.suspensions.end() || static_cast<std::size_t>( found - data.suspensions.begin() ) + offset != Span ) { continue; }
        auto const t { std::clamp( ( connection.at < 0.0 ? kConnectorFromPole : connection.at ) / plan, 0.0, 1.0 ) };
        auto const place { a + ( b - a ) * t };
        auto here { connector_cut_of( drawing.span, place ) };
        connector_barrels( here );
        if( connection.card == "0650" || connection.card == "0652" ) { draw_line_connection( drawing, connection.other, place, here ); }
        else { draw_chain_connection( drawing, connection.other, connection.card == "0642", place, here ); }
    }
}

// ---- odłącznik na słupie: zaślepka zespołu 83-0661...0677 i linki do łańcuchów (0641, 0643/0644, 0655) ----------------------
// Użytkownik 2026-11-22: „zrób wszystko, co się da, nawet bez modeli, w oparciu o placeholdery”. Bryły proste w kolorze przewodów:
// belka 4820-1/-2 na szczycie słupa od strony toru, dwa izolatory 7200-1, nóż 7420-1 (7430-1 ze stykiem uszyniającym: 0663/0664),
// drążek 6116-1 w dół słupa, napęd 7460-1 ręczny (0661-0667) albo 7470-1 silnikowy (0671-0677) na wysokości ok. 1,2 m. Ostatnia cyfra
// karty: nieparzysta - prostopadle do toru, parzysta - równolegle. Na bramce (zwis dźwigara) - na bliższej nodze, linka po dźwigarze
// na wspornikach 4820-3 z izolatorem 7200-1 co ok. 3 m (karta 0630/0639, użytkownik 2026-11-22), zejście nad łańcuchem
double constexpr kSupportStep { 3.0 };
double constexpr kBeamDepth { 0.9 };        // ZAŁOŻENIE: pas górny dźwigara 0,9 m nad spodem (głębokość kratownicy)
double constexpr kDriveHeight { 1.2 };
double constexpr kDisconnectorReach { 0.75 };   // środek zespołu od osi słupa: pół noża (0,45) i ZAŁOŻENIE 0,3 m      // napęd odłącznika nad główką szyny (rysunki kart: przy ziemi, na wysokości ręki)

struct disconnector_frame {
    glm::dvec3 pole { 0.0 };        // oś słupa (nogi bramki) na wysokości główki szyny
    glm::dvec3 toward { 1.0, 0.0, 0.0 };    // do toru, poziomo
    glm::dvec3 axis { 1.0, 0.0, 0.0 };      // oś noża
    std::array<glm::dvec3, 2> terminals;
    double top { 0.0 };             // zaciski nad główką szyny
    double route { -1.0 };          // wysokość linki po dźwigarze (scenerii); ujemna - słup, nie bramka
    scene_gantry const *gantry { nullptr };
    // supports and drive from models (catenary_disconnector_set), the direction away from the mast they stand on, their texture by the wear
    std::optional<catenary::disconnector_set> set;
    glm::dvec3 out { 0.0 };
    std::string wear;
    // spód dźwigara bramki od końca do końca (gantry_beam_ends): linka idzie wzdłuż niego, wsporniki na jego pasie górnym
    std::array<glm::dvec3, 2> beam { glm::dvec3 { 0.0 }, glm::dvec3 { 0.0 } };
};

// punkt na pasie górnym dźwigara pod miejscem Point (w planie, rzut na oś dźwigara, w jego granicach)
glm::dvec3
disconnector_beam_top( disconnector_frame const &Frame, glm::dvec3 const &Point ) {
    auto const run { Frame.beam[ 1 ] - Frame.beam[ 0 ] };
    auto const plan2 { run.x * run.x + run.z * run.z };
    auto const along { plan2 > 1e-6 ? std::clamp( ( ( Point.x - Frame.beam[ 0 ].x ) * run.x + ( Point.z - Frame.beam[ 0 ].z ) * run.z ) / plan2, 0.0, 1.0 ) : 0.0 };
    return Frame.beam[ 0 ] + run * along + glm::dvec3 { 0.0, kBeamDepth, 0.0 };
}

glm::dvec3
gantry_mast_point( catenary::gantry const &Data, int const K ) {
    return { Data.points[ K ][ 0 ], Data.points[ K ][ 1 ], Data.points[ K ][ 2 ] };
}

// noga bramki bliższa punktowi Wire; -1 - bramka bez nóg
int
nearer_gantry_mast( catenary::gantry const &Data, glm::dvec3 const &Wire ) {
    auto best { -1 };
    for( int k = 0; k < 2; ++k ) {
        if( Data.masts[ k ].empty() ) { continue; }
        if( best < 0 || glm::length( gantry_mast_point( Data, k ) - Wire ) < glm::length( gantry_mast_point( Data, best ) - Wire ) ) { best = k; }
    }
    return best;
}

// zwis bramki: odłącznik na bliższej nodze, linka po dźwigarze; Height - wysokość nogi. Bez bramki w katalogu nic nie zmienia
void
disconnector_on_gantry( catenary::cantilever_catalog const &Catalog, scene_gantry const &Gantry, glm::dvec3 const &Wire, disconnector_frame &Frame, double &Height ) {
    auto const &data { Gantry.data };
    auto const best { nearer_gantry_mast( data, Wire ) };
    auto const *first { Catalog.mast( data.masts[ 0 ] ) };
    auto const *second { data.masts[ 1 ].empty() ? nullptr : Catalog.mast( data.masts[ 1 ] ) };
    auto const *beam { Catalog.beam( data.beam ) };
    if( best < 0 || first == nullptr || beam == nullptr || ( second == nullptr && false == data.masts[ 1 ].empty() ) ) { return; }
    std::array<double, 3> from;
    std::array<double, 3> to;
    gantry_beam_ends( data, *first, second, beam->span, from.data(), to.data() );
    Frame.beam[ 0 ] = { from[ 0 ], from[ 1 ], from[ 2 ] };
    Frame.beam[ 1 ] = { to[ 0 ], to[ 1 ], to[ 2 ] };
    Frame.gantry = &Gantry;
    Frame.route = Frame.pole.y + kBeamDepth + 0.35;    // spód dźwigara (punkt zwisu) + pas górny + izolator 7200
    Frame.pole = gantry_mast_point( data, best );
    auto const *mast { Catalog.mast( data.masts[ best ] ) };
    Height = mast != nullptr && mast->height > 0.0 ? mast->height : Frame.route - Frame.pole.y;
}

double disconnector_shown( scene_disconnector const &Item );

// the supports and the drive from models on the mast Pole; on them the set stands as on the cards 23-0541/0542: across the track on a side of the
// mast, along the track behind it. Offset: the middle of the disconnector from the axis of the mast, changed only where there are supports
void
disconnector_on_supports( scene_disconnector const &Item, catenary::cantilever_pole const &Pole, bool const Parallel, std::string const &Skin, disconnector_frame &Frame, glm::dvec3 &Offset ) {
    auto const &data { Item.data };
    Frame.set = catenary::assemble_disconnector( *cantilevers(), {
        .pole = Pole, .parallel = Parallel, .motor = data.card.size() == 4 && data.card[ 2 ] == '7', .height = Frame.top,
        .drive_height = kDriveHeight, .drive = data.drive, .shown = disconnector_shown( Item ) } );
    if( false == Frame.set.has_value() ) { return; }
    auto const usual { Parallel ? -Frame.toward : glm::cross( glm::dvec3 { 0.0, 1.0, 0.0 }, Frame.toward ) };
    Frame.out = data.other_side ? -usual : usual;
    auto const skin { fitting_skin( Skin ) };
    auto const mark { skin.rfind( '_' ) };
    Frame.wear = mark != std::string::npos && mark > skin.rfind( '/' ) ? skin.substr( mark ) : "_new";
    Offset = Frame.out * Frame.set->seat;
}

bool
disconnector_frame_of( scene_disconnector const &Item, disconnector_frame &Frame ) {
    auto const &data { Item.data };
    auto const standing { suspension_named( Item.file, data.on.empty() ? data.from_point : data.on ) };
    if( standing >= Suspensions.size() ) { return false; }
    auto const &suspension { Suspensions[ standing ].data };
    glm::dvec3 const wire { suspension.at[ 0 ], suspension.at[ 1 ], suspension.at[ 2 ] };
    Frame.pole = { suspension.pole[ 0 ], suspension.pole[ 1 ], suspension.pole[ 2 ] };
    auto const *catalog { cantilevers() };
    catenary::cantilever_pole liftedpole;
    // słup podnosi wpis, który go stawia (pierwszy z grupy), nie koniecznie ten, na którym stoi odłącznik
    auto const *pole { catalog != nullptr ? entry_pole( *catalog, suspension.pole_type, pole_owner( Suspensions[ standing ] ).pole_lift, liftedpole ) : nullptr };
    auto height { pole != nullptr && pole->top > 0.0 ? pole->top : wire.y - Frame.pole.y + 2.5 };
    if( pole != nullptr && false == pole->drop.empty() ) {
        if( auto const *gantry { drop_gantry( suspension, *pole ) }; gantry != nullptr ) { disconnector_on_gantry( *catalog, *gantry, wire, Frame, height ); }
    }
    glm::dvec3 const flat { wire.x - Frame.pole.x, 0.0, wire.z - Frame.pole.z };
    Frame.toward = glm::length( flat ) > 1e-3 ? glm::normalize( flat ) : glm::dvec3 { 1.0, 0.0, 0.0 };
    // zaciski 0,55 m pod wierzchołkiem słupa (użytkownik 2026-12-13: o 1 m niżej niż 0,45 m nad nim)
    Frame.top = data.height > 0.0 ? data.height : height - 0.55;
    auto const parallel { false == data.card.empty() && ( data.card.back() - '0' ) % 2 == 0 };
    Frame.axis = parallel ? glm::cross( glm::dvec3 { 0.0, 1.0, 0.0 }, Frame.toward ) : Frame.toward;
    // zespół poprzeczny z tyłu słupa (od toru), równoległy z boku słupa, "other_side" - na drugim boku (użytkownik 2026-12-13: z przodu
    // praktycznie nie ma); środek o pół noża i ZAŁOŻENIE 0,3 m odstępu od osi słupa
    auto offset { -Frame.toward * kDisconnectorReach };
    if( parallel ) { offset = Frame.axis * ( data.other_side ? -kDisconnectorReach : kDisconnectorReach ); }
    if( pole != nullptr && pole->drop.empty() && false == data.card.empty() ) { disconnector_on_supports( Item, *pole, parallel, suspension.skin, Frame, offset ); }
    auto const center { Frame.pole + offset + glm::dvec3 { 0.0, Frame.top, 0.0 } };
    Frame.terminals[ 0 ] = center - Frame.axis * 0.45;
    Frame.terminals[ 1 ] = center + Frame.axis * 0.45;
    return true;
}

// punkty modelu części i miejsce na ich położenia w scenerii, tyle samo jednych i drugich
struct part_points {
    std::span<std::array<double, 3> const> model;
    std::span<glm::dvec3> scene;
};

void span_part( scene_chain &Chain, std::size_t Span, std::string const &Part, glm::dvec3 const &From, glm::dvec3 Direction, part_points const &Points = {}, std::string const &Skin = fitting_default() );

// gdzie stawiać modele odłącznika: łańcuch i przęsło, przy którym odłącznik się rysuje (części stawiane razem z przęsłem)
struct disconnector_host {
    scene_chain *chain { nullptr };
    std::size_t span { 0 };
    std::size_t index { static_cast<std::size_t>( -1 ) };   // numer odłącznika (klik w model)
};

// położenie kołyski / noża wg stanu jako część pełnego obrotu: odłącznik ze stykiem uszyniającym (0663/0664) - zamknięty 0, otwarty pół,
// uszyniony cały; zwykły - otwarty cały
double
disconnector_target( scene_disconnector const &Item ) {
    if( auto const earthing { Item.data.card == "0663" || Item.data.card == "0664" }; earthing ) { return 0.5 * Item.data.state; }
    return Item.data.state != 0 ? 1.0 : 0.0;
}

// pokazane położenie: w czasie animacji - bieżące, inaczej wg stanu
double
disconnector_shown( scene_disconnector const &Item ) {
    return Item.shown >= 0.0 ? Item.shown : disconnector_target( Item );
}

// części przęsła z odłącznika (od numeru Before), klikalne w wolnej kamerze
void
disconnector_clickable( disconnector_host const &Host, std::size_t const Before ) {
    if( Host.chain == nullptr || Host.index == static_cast<std::size_t>( -1 ) ) { return; }
    auto const &parts { Host.chain->span_parts[ Host.span ] };
    for( auto k { Before }; k < parts.size(); ++k ) { disconnector_state().parts[ parts[ k ] ] = Host.index; }
}

// odłącznik z modeli (disconnector_unit, użytkownik 2026-11-29): podstawa w środku między zaciskami na wysokości zacisków, X wzdłuż osi
// odłącznika; kołyska obrócona wg stanu (zamknięty 0, otwarty pół, uszyniony cały kąt push -> push_end); izolator napędowy od przegubu
// kołyski w dół do drążka, którego oś to pion przez dół izolatora w pozycji zamkniętej (układ korbowo-wodzikowy). Zwraca dół izolatora
// (zaczep drążka) w scenerii
// zaciski podstawy w scenerii (wire_in, wire_out, wire_ground); bez łańcucha (liczenie brył) - przybliżenie z osi i pionu, bok podstawy
// Y = pion x oś (jak części span_part)
void
disconnector_unit_wires( disconnector_frame const &Frame, catenary::disconnector_unit const &Unit, std::array<glm::dvec3, 3> &Wires ) {
    glm::dvec3 const up { 0.0, 1.0, 0.0 };
    auto const origin { ( Frame.terminals[ 0 ] + Frame.terminals[ 1 ] ) * 0.5 };
    auto const side { glm::cross( up, Frame.axis ) };
    auto const place = [ &origin, &Frame, &up, &side ]( std::array<double, 3> const &Point ) {
        return origin + Frame.axis * Point[ 0 ] + side * Point[ 1 ] + up * Point[ 2 ]; };
    Wires = { place( Unit.wire_in ), place( Unit.wire_out ), place( Unit.wire_ground ) };
}

glm::dvec3
disconnector_unit_parts( scene_disconnector const &Item, disconnector_frame const &Frame, catenary::disconnector_unit const &Unit, disconnector_host const &Host,
                         std::array<glm::dvec3, 3> &Wires ) {
    glm::dvec3 const up { 0.0, 1.0, 0.0 };
    auto const origin { ( Frame.terminals[ 0 ] + Frame.terminals[ 1 ] ) * 0.5 };
    // punkt (x wzdłuż osi, z w górę) układu podstawy -> sceneria
    auto const scene = [ &origin, &Frame, &up ]( double const X, double const Z ) { return origin + Frame.axis * X + up * Z; };
    auto const angle_of = []( std::array<double, 3> const &Point ) { return std::atan2( Point[ 2 ], Point[ 0 ] ); };
    auto const full { angle_of( Unit.push_end ) - angle_of( Unit.push ) };
    auto const turn { full * disconnector_shown( Item ) };
    // przegub izolatora na kołysce: swing + obrót punktu push o turn (od +X ku +Z)
    auto const hinge = [ &Unit ]( double const Turn ) {
        auto const c { std::cos( Turn ) };
        auto const s { std::sin( Turn ) };
        return std::array { Unit.swing[ 0 ] + Unit.push[ 0 ] * c - Unit.push[ 2 ] * s, Unit.swing[ 2 ] + Unit.push[ 0 ] * s + Unit.push[ 2 ] * c };
    };
    auto const top { hinge( turn ) };
    auto const rest { hinge( 0.0 ) };
    auto const length { std::hypot( Unit.rod[ 0 ], Unit.rod[ 2 ] ) };
    auto const guide { rest[ 0 ] + Unit.rod[ 0 ] };                        // pion drążka (x w układzie podstawy)
    auto const reach { std::abs( top[ 0 ] - guide ) };
    std::array const bottom { guide, top[ 1 ] - std::sqrt( std::max( 0.0, length * length - reach * reach ) ) };
    disconnector_unit_wires( Frame, Unit, Wires );
    if( Host.chain != nullptr ) {
        auto const before { Host.chain->span_parts[ Host.span ].size() };
        // zaciski z położenia podstawy (te same osie co model)
        std::array const points { Unit.wire_in, Unit.wire_out, Unit.wire_ground };
        span_part( *Host.chain, Host.span, Unit.base, origin, -Frame.axis, { points, Wires } );
        auto const c { std::cos( turn ) };
        auto const s { std::sin( turn ) };
        span_part( *Host.chain, Host.span, Unit.cradle, scene( Unit.swing[ 0 ], Unit.swing[ 2 ] ), -( Frame.axis * c + up * s ) );
        // izolator: oś Z modelu od dołu do przegubu; X = ( Z.z, -Z.x ) w płaszczyźnie oś-pion
        auto const zx { ( top[ 0 ] - bottom[ 0 ] ) / std::max( length, 1e-6 ) };
        auto const zz { ( top[ 1 ] - bottom[ 1 ] ) / std::max( length, 1e-6 ) };
        span_part( *Host.chain, Host.span, Unit.insulator, scene( top[ 0 ], top[ 1 ] ), -( Frame.axis * zz - up * zx ) );
        disconnector_clickable( Host, before );
    }
    return scene( bottom[ 0 ], bottom[ 1 ] );
}

// zaślepka napędu (użytkownik 2026-11-29: „placeholderowa skrzynka z jakąś dźwignią”): skrzynka pod końcem drążka, od strony toru wajcha
// wychylana w płaszczyźnie osi odłącznika od -40 st. (zamknięty) do +40 st. (położenie pełne) wg Shown; silnikowy - bez wajchy
double constexpr kLeverLength { 0.45 };
void
disconnector_drive( disconnector_frame const &Frame, glm::dvec3 const &Foot, double const Shown, bool const Motor, std::vector<catenary::solid_vertex> &Solid ) {
    glm::dvec3 const up { 0.0, 1.0, 0.0 };
    auto const box { Foot - up * ( Motor ? 0.30 : 0.20 ) };
    add_box( Solid, box, Frame.toward, Motor ? 0.40 : 0.22, Motor ? 0.30 : 0.18 );        // 7470-1 / 7460-1
    if( Motor ) { return; }
    auto const pivot { box + Frame.toward * 0.14 };
    auto const angle { ( -40.0 + 80.0 * std::clamp( Shown, 0.0, 1.0 ) ) * std::numbers::pi / 180.0 };
    auto const handle { pivot + ( up * std::cos( angle ) + Frame.axis * std::sin( angle ) ) * kLeverLength };
    add_tube( Solid, { pivot, handle }, 0.015 );
    add_box( Solid, handle, Frame.toward, 0.06, 0.04 );                                     // rękojeść
}

// the supports and the drive of the set, clickable as the disconnector itself; the middle of the place where the rod goes in
glm::dvec3
disconnector_set_parts( disconnector_frame const &Frame, disconnector_host const &Host ) {
    glm::dvec3 const up { 0.0, 1.0, 0.0 };
    auto const along { glm::cross( up, Frame.out ) };
    auto const place = [ &Frame, &up, &along ]( std::array<double, 3> const &At ) { return Frame.pole + Frame.out * At[ 0 ] + along * At[ 1 ] + up * At[ 2 ]; };
    if( Host.chain != nullptr ) {
        auto const before { Host.chain->span_parts[ Host.span ].size() };
        for( auto const &piece : Frame.set->pieces ) {
            auto const angle { piece.angle * std::numbers::pi / 180.0 };
            auto const ahead { piece.lever ? along * std::cos( angle ) + up * std::sin( angle ) : Frame.out };
            span_part( *Host.chain, Host.span, piece.part, place( piece.at ), -ahead, {}, ( piece.skin.empty() ? std::string( "siec_trakcyjna/siec" ) : piece.skin ) + Frame.wear );
        }
        disconnector_clickable( Host, before );
    }
    return place( Frame.set->rod );
}

// zespół na słupie: belka, izolatory, nóż (wg stanu), drążek, napęd; nóż z modeli (disconnector_unit) zamiast zaślepki, gdy jest w danych
void
disconnector_assembly( scene_disconnector const &Item, disconnector_frame &Frame, std::vector<catenary::solid_vertex> &Solid,
    std::vector<catenary::solid_vertex> &Cables, disconnector_host const &Host ) {
    auto const &card { Item.data.card };
    glm::dvec3 const up { 0.0, 1.0, 0.0 };
    auto const earthing { card == "0663" || card == "0664" };
    auto const *catalog { cantilevers() };
    auto const *unitcard { earthing ? "7430" : "7420" };
    auto const *unit { catalog != nullptr ? catalog->disconnector_unit( unitcard ) : nullptr };
    auto const motor { card.size() == 4 && card[ 2 ] == '7' };
    if( unit != nullptr ) {
        // drążek 6116-1 od dołu izolatora napędowego pionowo do napędu (skrzynka stoi, koniec drążka i wajcha idą za stanem)
        std::array<glm::dvec3, 3> wires;
        auto const rod { disconnector_unit_parts( Item, Frame, *unit, Host, wires ) };
        auto const foot { Frame.set.has_value() ? disconnector_set_parts( Frame, Host ) : glm::dvec3 { rod.x, Frame.pole.y + kDriveHeight, rod.z } };
        add_tube( Solid, { rod, foot }, 0.02 );
        if( false == Frame.set.has_value() ) { disconnector_drive( Frame, foot, disconnector_shown( Item ), motor, Solid ); }
        if( unit->wires ) {
            // linki od sieci w zaciski podstawy ("od" - wire_in, "do" - wire_out, strona kołyski); z zacisku uszyniającego przewód łukiem
            // do słupa i po nim w dół do uszynienia (ZAŁOŻENIE: do 0,3 m nad główką szyny, jak kabel zasilacza)
            Frame.terminals[ 0 ] = wires[ 0 ];
            Frame.terminals[ 1 ] = wires[ 1 ];
            if( false == unit->ground ) { return; }  // bez styku uszyniającego (7420): bez przewodu uszyniającego
            auto const face { Frame.pole + Frame.toward * 0.12 };
            glm::dvec3 const down { face.x, wires[ 2 ].y - 0.4, face.z };
            add_tube( Cables, connector_arc( wires[ 2 ], down, 0.15 ), kConnectorRadius );
            add_tube( Cables, { down, glm::dvec3 { face.x, Frame.pole.y + 0.3, face.z } }, kConnectorRadius );
        }
        return;
    }
    auto const beam { ( Frame.terminals[ 0 ] + Frame.terminals[ 1 ] ) * 0.5 - up * 0.40 };
    add_box( Solid, beam, Frame.axis, 1.20, 0.10 );                                         // 4820-1/-2
    add_tube( Solid, { Frame.pole + up * ( Frame.top - 0.40 ), beam }, 0.03 );              // wspornik od słupa
    for( auto const &terminal : Frame.terminals ) {
        add_tube( Solid, { terminal - up * 0.36, terminal - up * 0.02 }, 0.045 );           // 7200-1
        add_box( Solid, terminal, Frame.axis, 0.08, 0.06 );                                 // zacisk
    }
    auto const open { Item.data.state != 0 };
    // nóż: zamknięty - między zaciskami; otwarty / uszyniony - uniesiony od zacisku "od" (uszyniony: na styk uszyniający przy słupie)
    auto const hinge { Frame.terminals[ 0 ] + up * 0.05 };
    auto const knife { open ? hinge + glm::normalize( Frame.axis + up * 1.2 ) * 0.85 : Frame.terminals[ 1 ] + up * 0.05 };
    add_tube( Solid, { hinge, knife }, 0.015 );                                             // 7420-1 / 7430-1
    if( earthing ) {
        auto const contact { Frame.pole + Frame.toward * 0.15 + up * ( Frame.top - 0.15 ) };
        add_box( Solid, contact, Frame.toward, 0.10, 0.06 );                                // styk uszyniający
        if( Item.data.state == 2 ) { add_tube( Solid, { hinge, contact }, 0.015 ); }
    }
    // drążek 6116-1 po stronie toru w dół słupa i napęd
    auto const rod { Frame.pole + Frame.toward * 0.28 };
    add_tube( Solid, { rod + up * ( Frame.top - 0.40 ), rod + up * kDriveHeight }, 0.02 );
    add_box( Solid, rod + up * ( kDriveHeight - ( motor ? 0.30 : 0.20 ) ), Frame.toward, motor ? 0.40 : 0.22, motor ? 0.30 : 0.18 );   // 7470-1 / 7460-1
}

// linka od łańcucha (Chain, punkt Point) do zacisku Terminal: przewód - "S" na linę - łuk do zacisku; zwis bramki - po dźwigarze
// przęsło z przyłączem linki odłącznika przy punkcie łańcucha Number (punkt przęsła): za nim, przy ostatnim przed nim; z ujemnym At
// po drugiej stronie słupa, jeśli tam jest przęsło. Forward - przęsło za punktem. False, gdy przy punkcie nie ma żadnego
bool
disconnector_lead_span( scene_chain const &Chain, std::size_t const Number, double const At, std::size_t &Span, bool &Forward ) {
    auto const hasafter { Number < Chain.spans.size() && Chain.spans[ Number ] != nullptr };
    auto const hasbefore { Number >= 1 && Number - 1 < Chain.spans.size() && Chain.spans[ Number - 1 ] != nullptr };
    if( false == hasafter && false == hasbefore ) { return false; }
    Forward = hasafter;
    if( At < 0.0 && hasafter && hasbefore ) { Forward = false; }
    Span = Forward ? Number : Number - 1;
    return true;
}

// koniec odłącznika: łańcuch i punkt, do którego idzie linka, i miejsce jej przyłącza ("from_at" / "to_at")
struct disconnector_end {
    std::string const &chain;
    std::string const &point;
    double at;
    std::string const *other { nullptr };   // punkt drugiej linki w tym samym łańcuchu (odłącznik na izolatorze sekcyjnym)
    bool to { false };                      // linka "do"
};

// numer punktu łańcucha (z kotwieniem na początku liczonym jako 0); -1 - nie ma go
std::size_t
chain_point_number( scene_chain const &Chain, std::string const &Point ) {
    auto const listed { std::ranges::find( Chain.data.suspensions, Point ) };
    if( listed == Chain.data.suspensions.end() ) { return static_cast<std::size_t>( -1 ); }
    return static_cast<std::size_t>( listed - Chain.data.suspensions.begin() ) + ( Chain.data.anchor_start.empty() ? 0u : 1u );
}

// przęsło z izolatorem sekcyjnym przy punkcie Number łańcucha: za nim, a bez takiego - przed nim; -1 - przy punkcie go nie ma
std::size_t
chain_insulator_span( scene_chain const &Chain, std::size_t const Number ) {
    auto const offset { Chain.data.anchor_start.empty() ? 0u : 1u };
    auto const insulated = [ &Chain, offset ]( std::size_t const Span ) {
        if( Span < offset || Span - offset >= Chain.data.suspensions.size() || Span >= Chain.spans.size() || Chain.spans[ Span ] == nullptr ) { return false; }
        auto const &after { Chain.data.suspensions[ Span - offset ] };
        return std::ranges::any_of( Chain.data.insulators, [ &after ]( catenary::chain::section_insulator const &Insulator ) { return Insulator.after == after; } );
    };
    if( insulated( Number ) ) { return Number; }
    if( Number >= 1 && insulated( Number - 1 ) ) { return Number - 1; }
    return static_cast<std::size_t>( -1 );
}

// przęsło linki: odłącznik "od" i "do" w tym samym punkcie łańcucha (użytkownik 2026-12-13: np. s0027 - s0027) - na izolatorze
// sekcyjnym przy nim: "od" przed izolatorem od pierwszego słupa przęsła, "do" za nim od drugiego.
// przęsło linki: odłącznik z obiema linkami w tym samym łańcuchu na sąsiednich punktach (na izolatorze sekcyjnym, użytkownik
// 2026-12-13) - obie w przęśle między nimi, każda od swojego słupa, bez względu na znak "at"; inaczej disconnector_lead_span
bool
disconnector_lead_place( scene_chain const &Chain, disconnector_end const &End, std::size_t &Span, bool &Forward ) {
    auto const number { chain_point_number( Chain, End.point ) };
    if( number == static_cast<std::size_t>( -1 ) ) { return false; }
    auto const other { End.other != nullptr ? chain_point_number( Chain, *End.other ) : static_cast<std::size_t>( -1 ) };
    if( other == number && other != static_cast<std::size_t>( -1 ) ) {
        Span = chain_insulator_span( Chain, number );
        Forward = false == End.to;
        return Span != static_cast<std::size_t>( -1 );
    }
    auto const has = [ &Chain ]( std::size_t const Index ) { return Index < Chain.spans.size() && Chain.spans[ Index ] != nullptr; };
    if( other != static_cast<std::size_t>( -1 ) && other == number + 1 && has( number ) ) {
        Span = number;
        Forward = true;
        return true;
    }
    if( other != static_cast<std::size_t>( -1 ) && other + 1 == number && has( other ) ) {
        Span = other;
        Forward = false;
        return true;
    }
    return disconnector_lead_span( Chain, number, End.at, Span, Forward );
}

// jak daleko od swojego słupa linka może być w przęśle Span (Forward - od jego początku): do 0,3 m przed najbliższym izolatorem
// sekcyjnym w tym przęśle (użytkownik 2026-12-13: przyłącza przed i za izolatorem), bez niego do 0,3 m przed drugim słupem.
// Length - długość przewodu przęsła; false - brak punktów
bool disconnector_lead_reach( scene_chain const &Chain, std::size_t Span, bool Forward, double &Reach, double &Length );

void
disconnector_cable( scene_disconnector const &Item, disconnector_frame const &Frame, disconnector_end const &End, glm::dvec3 const &Terminal,
    std::vector<catenary::solid_vertex> &Solid, connector_clamps *Clamps ) {
    glm::dvec3 const up { 0.0, 1.0, 0.0 };
    if( End.chain == "cable" ) {
        // kabel zasilacza (0655/0656, stara 0617): z zacisku w dół słupa do ziemi
        auto const down { Frame.pole - Frame.toward * 0.25 };
        add_tube( Solid, { Terminal, glm::dvec3 { down.x, Terminal.y - 0.3, down.z }, down + up * 0.3, down - up * 0.5 }, 0.012 );
        return;
    }
    scene_chain const *chain { nullptr };
    for( auto const &item : Chains ) { if( false == item.removed && item.file == Item.file && item.data.name == End.chain ) { chain = &item; break; } }
    if( chain != nullptr && chain->data.dismantled > 0 ) { return; }   // rozebrana sieć: linki nie ma do czego
    if( chain == nullptr ) {
        // przewód rozdzielczy (0651 pośrednie, 0653 końcowe, 0656 z kablem): linka z zacisku łukiem do przewodu najbliżej słupa
        if( glm::dvec3 line; line_point_near( Item.file, End.chain, Terminal, line ) ) {
            connector_cable( { connector_node { Terminal }, barrel_node( line + glm::dvec3 { 0.0, kRopeBarrel, 0.0 }, Frame.axis, true, 0.25 ) }, Solid, Clamps );
        }
        return;
    }
    // przęsło od punktu w głąb łańcucha (za ostatnim - przed nim; z ujemnym "at" po drugiej stronie słupa), miejsce |at| od punktu
    std::size_t span;
    bool forward;
    if( false == disconnector_lead_place( *chain, End, span, forward ) ) { return; }
    double reach;
    if( double spanlength; false == disconnector_lead_reach( *chain, span, forward, reach, spanlength ) ) { return; }
    std::array<double, 3> wa;
    std::array<double, 3> wb;
    std::array<double, 3> ra;
    std::array<double, 3> rb;
    bool anchoreda;
    if( bool anchoredb; false == chain_point( *chain, span, wa.data(), ra.data(), anchoreda ) || false == chain_point( *chain, span + 1, wb.data(), rb.data(), anchoredb ) ) { return; }
    glm::dvec3 const a { wa[ 0 ], wa[ 1 ], wa[ 2 ] };
    glm::dvec3 const b { wb[ 0 ], wb[ 1 ], wb[ 2 ] };
    auto const length { glm::length( b - a ) };
    if( length < 1e-3 ) { return; }
    // do 0,3 m od drugiego słupa przęsła albo od izolatora sekcyjnego (użytkownik 2026-12-13: suwak do długości przęsła)
    auto const t { std::clamp( std::clamp( std::abs( End.at ), 0.3, reach ) / length, 0.0, 1.0 ) };
    auto const place { forward ? a + ( b - a ) * t : b + ( a - b ) * t };
    auto cut { connector_cut_of( *chain->spans[ span ], place ) };
    if( false == cut.valid() ) { return; }
    connector_barrels( cut );
    // z zacisku odłącznika (albo znad liny po dźwigarze) na linę i dalej do przewodów jezdnych (karta 0641: 6601 x2 na sieć
    // dwuprzewodową), linka płasko przez tuleje
    auto const rope { cut.ropes.front() };
    auto const onrope = [ &cut, &rope, &Solid, Clamps ]( connector_node const &Start, double const Lift ) {
        connector_nodes nodes { Start, barrel_node( rope, cut.along, true, Lift ) };
        connector_wires( nodes, cut.wires, cut.along, 0.0 );
        connector_cable( nodes, Solid, Clamps );
    };
    if( Frame.route < 0.0 ) {
        onrope( connector_node { Terminal }, 0.35 );
        return;
    }
    // po dźwigarze (użytkownik 2026-12-13: wsporniki na pasie górnym dźwigara, linka wzdłuż niego, nie na skos): z zacisku na dźwigar
    // nad słupem, wzdłuż dźwigara na wspornikach 4820-3 z izolatorem 7200-1 (0,35 m) co ~3 m, nad liną w dół
    auto const lift { up * 0.35 };
    auto const start { disconnector_beam_top( Frame, Terminal ) + lift };
    auto const over { disconnector_beam_top( Frame, rope ) + lift };
    add_tube( Solid, connector_arc( Terminal, start, 0.05 ), kConnectorRadius );
    add_tube( Solid, { start, over }, kConnectorRadius );
    auto const run { glm::length( glm::dvec3 { over.x - start.x, 0.0, over.z - start.z } ) };
    auto const steps { static_cast<int>( std::floor( run / kSupportStep ) ) };
    for( int k = 0; k <= steps; ++k ) {
        auto const at { start + ( over - start ) * ( k * kSupportStep / std::max( run, 1e-3 ) ) };
        add_tube( Solid, { at - lift, at }, 0.045 );                                        // 7200-1 na 4820-3
        add_box( Solid, at - lift - up * 0.03, Frame.axis, 0.25, 0.06 );                   // 4820-3
    }
    onrope( connector_node { over }, 0.0 );
}

// cały odłącznik z kartą: zespół (Solid) i linki "od" / "do" (Cables - miedziane, użytkownik 2026-11-30)
void
disconnector_solid( scene_disconnector const &Item, std::vector<catenary::solid_vertex> &Solid, std::vector<catenary::solid_vertex> &Cables,
    disconnector_host const &Host = {}, connector_clamps *Clamps = nullptr ) {
    if( Item.removed || Item.data.card.empty() ) { return; }
    disconnector_frame frame;
    if( false == disconnector_frame_of( Item, frame ) ) { return; }
    disconnector_assembly( Item, frame, Solid, Cables, Host );
    // odłącznik zasilacza: kabel na zacisk tylny (od słupa), przewody sieci na przedni, od toru (użytkownik 2026-12-13)
    auto const feeder { Item.data.to_chain == "cable" ? 1 : 0 };
    auto const same { Item.data.from_chain == Item.data.to_chain };
    disconnector_cable( Item, frame, { Item.data.from_chain, Item.data.from_point, Item.data.from_at, same ? &Item.data.to_point : nullptr },
        frame.terminals[ 1 - feeder ], Cables, Clamps );
    disconnector_cable( Item, frame, { Item.data.to_chain, Item.data.to_point, Item.data.to_at, same ? &Item.data.from_point : nullptr, true },
        frame.terminals[ feeder ], Cables, Clamps );
}

// przęsło łańcucha "od", które rysuje odłącznik: to z przyłączem linki "od" (disconnector_lead_span)
std::size_t
disconnector_span( scene_disconnector const &Item, scene_chain const &Chain ) {
    auto const none { static_cast<std::size_t>( -1 ) };
    if( Item.removed || Item.file != Chain.file || Item.data.from_chain != Chain.data.name ) { return none; }
    auto const same { Item.data.from_chain == Item.data.to_chain };
    std::size_t span;
    bool forward;
    std::string const *partner { same ? &Item.data.to_point : nullptr };
    return disconnector_lead_place( Chain, { Item.data.from_chain, Item.data.from_point, Item.data.from_at, partner }, span, forward ) ? span : none;
}

// uszynienie grupowe: uchwyt 6120 (karta 0805) na górze słupa podwieszenia, przodem do toru (X wzdłuż toru, słup w +Y, zero na
// płaszczyźnie przylegania jak w mocowaniach), w połowie marginesu 0,15 m nad najwyższym mocowaniem (ZAŁOŻENIE: 0,075 m nad mount_max,
// bez wychodzenia nad słup); lina przez punkt "wire" uchwytu (Jan 2026-10-25: X 0,0099, Y -0,0497, Z 0,1042)
double constexpr kEarthingMargin { 0.075 };
std::array<double, 3> const kEarthingWire { 0.0099, -0.0497, 0.1042 };
double constexpr kEarthingRadius { 0.0045 };

struct earthing_place {
    std::vector<catenary::cantilever_placement> parts; // w układzie wysięgnika słupa, zero w osi słupa na główce szyny
    double heading { 0.0 };
    glm::dvec3 origin { 0.0 };
    glm::dvec3 wire { 0.0 };                      // punkt liny we współrzędnych scenerii
    std::string problem;                          // czemu się nie da (do logu i edytora)
    std::string arm_skin;                         // wysięgnik 6130: nazwa pliku jego tekstury (w katalogu tekstury osprzętu)
    std::string arm_skin_default;                 // i ta przy teksturze osprzętu bez dopisku zużycia
    bool has_lug { false };                       // przyłącze 13-0885: końcówka na czole konstrukcji (scenerii); zwis bramki - bez
    glm::dvec3 lug { 0.0 };
    std::string lug_part;                         // model końcówki (pusto - kJumperLug)
    // LPN: punkty kabli (scenerii) od strony przęsła wstecz i dalej po trasie sekcji - zawsze punkt N (użytkownik 2026-11-29: oba przęsła
    // kotwione w izolatorze N); odporowy w środku sekcji - jumper: punkt N+n, przez który idzie mostek
    std::vector<glm::dvec3> behind;
    std::vector<glm::dvec3> ahead;
    std::vector<glm::dvec3> jumper;
    bool strain { false };                        // LPN odporowy w środku sekcji: mostek każdego kabla przez punkt jumper
    std::string model;                            // LPN: ścieżka modelu
    std::string note;                             // LPN: ustawiony, ale z uwagą do logu (np. brak mocowania na tę grubość słupa)
};

// słup podwieszenia jako jeden słup w terenie (Jan 2026-10-30: na słupie z kilkoma wysięgnikami jeden uchwyt, obrócony jak słup):
// wpis, który ten słup stawia - pierwszy (najniższy numer) bez "shared_pole" spośród wpisów z tym samym typem słupa w tym samym
// miejscu (do 0,05 m w planie); parasol i para rozstawionych stawia słup pierwszym wpisem pary. Brak słupa - Suspensions.size()
std::size_t
earthing_pole( std::size_t const Suspension ) {
    if( Suspension >= Suspensions.size() || Suspensions[ Suspension ].removed ) { return Suspensions.size(); }
    if( false == Suspensions[ Suspension ].data.has_pole ) { return Suspensions.size(); }
    auto const group { pole_group( Suspension ) };
    return group.empty() ? Suspensions.size() : group.front();
}

// ustawienia uchwytu na słupie Standing z listy uszynienia (wpis, który go wymienia; kilka wpisów jednego słupa - pierwszy z ustawieniami)
catenary::earthing_holder
earthing_holder_of( scene_earthing const &Earthing, std::size_t const Standing ) {
    catenary::earthing_holder found;
    auto first { true };
    if( Earthing.data.section() ) {
        // sekcja: ustawienia wpisane pod nazwą któregoś wpisu tego słupa
        for( auto const &holder : Earthing.data.holders ) {
            if( earthing_pole( suspension_named( Earthing.file, holder.pole ) ) == Standing ) { return holder; }
        }
        if( Standing < Suspensions.size() ) { found.pole = Suspensions[ Standing ].data.name; }
        return found;
    }
    for( auto const &name : Earthing.data.poles ) {
        if( earthing_pole( suspension_named( Earthing.file, name ) ) != Standing ) { continue; }
        auto const holder { Earthing.data.holder( name ) };
        if( first || false == holder.plain() ) { found = holder; }
        first = false;
        if( false == holder.plain() ) { break; }
    }
    return found;
}

// obrót o 180 stopni wokół pionu (osi słupa): układ wysięgnika słupa (położenie i osie części)
void
earthing_turn_around( catenary::cantilever_placement &Placement ) {
    Placement.position[ 0 ] = -Placement.position[ 0 ];
    Placement.position[ 1 ] = -Placement.position[ 1 ];
    for( int column = 0; column < 3; ++column ) {
        Placement.rotation[ 0 + column ] = -Placement.rotation[ 0 + column ];
        Placement.rotation[ 3 + column ] = -Placement.rotation[ 3 + column ];
    }
}

// przewód sekcji (wpis "line"; brak albo nieznany - pierwszy, AFL120 uszynienia)
catenary::earthing_line const *
earthing_line_of( scene_earthing const &Earthing ) {
    auto const *catalog { cantilevers() };
    if( catalog == nullptr ) { return nullptr; }
    auto const *line { catalog->earthing_line( Earthing.data.line ) };
    return ( line != nullptr ? line : catalog->earthing_line() );
}

// uchwyt 6120 (karta 0805) albo wysięgnik przewodu uszyniającego 6130 (karta 0806) na słupie podwieszenia z ustawieniami Holder
// dźwigar bramki, na której stoi słup wpisu (zwis albo noga): końce spodu dźwigara; false - nie na bramce
bool
earthing_beam_ends( catenary::suspension const &Data, catenary::cantilever_pole const &Pole, glm::dvec3 &From, glm::dvec3 &To ) {
    auto const *catalog { cantilevers() };
    if( catalog == nullptr ) { return false; }
    catenary::gantry const *gantry { nullptr };
    if( false == Pole.drop.empty() ) {
        auto const *found { drop_gantry( Data, Pole ) };
        gantry = ( found != nullptr ? &found->data : nullptr );
    }
    else if( Pole.gantry && Data.has_pole ) { gantry = gantry_at_mast( Data.pole_type, Data.pole.data() ); }
    if( gantry == nullptr ) { return false; }
    auto const *first { catalog->mast( gantry->masts[ 0 ] ) };
    auto const *second { gantry->masts[ 1 ].empty() ? nullptr : catalog->mast( gantry->masts[ 1 ] ) };
    auto const *beam { catalog->beam( gantry->beam ) };
    if( first == nullptr || beam == nullptr || ( second == nullptr && false == gantry->masts[ 1 ].empty() ) ) { return false; }
    std::array<double, 3> from;
    std::array<double, 3> to;
    gantry_beam_ends( *gantry, *first, second, beam->span, from.data(), to.data() );
    From = { from[ 0 ], from[ 1 ], from[ 2 ] };
    To = { to[ 0 ], to[ 1 ], to[ 2 ] };
    return true;
}

// miejsce uchwytu / wysięgnika na dźwigarze bramki: Shift - odległość wzdłuż dźwigara od końca przy słupie 0 (0 = samo: 1 m od skraju
// bliższego punktowi Previous, bez niego od słupa 0 - użytkownik 2026-11-16, 1 m na szerokość słupa, mocowania i tył wysięgnika);
// w zakresie od 1 m do długości dźwigara bez 1 m. Length - długość dźwigara w planie, At - wybrane miejsce, Spot - punkt na osi
// spodu dźwigara (scenerii)
double constexpr kBeamEndMargin { 1.0 };
bool
earthing_beam_spot( catenary::suspension const &Data, catenary::cantilever_pole const &Pole, double const Shift, glm::dvec3 const *Previous,
    double &Length, double &At, glm::dvec3 &Spot ) {
    glm::dvec3 from;
    glm::dvec3 to;
    if( false == earthing_beam_ends( Data, Pole, from, to ) ) { return false; }
    Length = std::hypot( to.x - from.x, to.z - from.z );
    if( Length < 1e-3 ) { return false; }
    auto const low { std::min( kBeamEndMargin, 0.5 * Length ) };
    auto const high { std::max( Length - kBeamEndMargin, 0.5 * Length ) };
    if( Shift > 0.0 ) { At = std::clamp( Shift, low, high ); }
    else if( Previous != nullptr ) {
        auto const a { std::hypot( Previous->x - from.x, Previous->z - from.z ) };
        auto const b { std::hypot( Previous->x - to.x, Previous->z - to.z ) };
        At = ( a <= b ? low : high );
    }
    else { At = low; }
    Spot = from + ( to - from ) * ( At / Length );
    return true;
}

// what the holder of an earthing line (or of a feeder) on a pole is put together from
struct earthing_mount {
    catenary::cantilever_catalog const &catalog;
    std::size_t standing;                               // podwieszenie, które stawia słup
    catenary::suspension const &data;
    catenary::earthing_holder const &holder;
    catenary::cantilever_pole const &pole;
    catenary::earthing_line const &line;
    bool usearm;                                        // na wysięgniku; przewód wzmacniający zawsze (49xx na słupie, gantry_arm na dźwigarze bramki)
    bool onmast;                                        // przewód wzmacniający przez nogę bramki
    bool ongantry;
    catenary::earthing_arm const *arm { nullptr };
    double height { 0.0 };
    double depth { 0.0 };
};

// the points the holder is worked out by: the wire and the lug of the jumper, in the axes of the cantilever of the pole
struct earthing_points {
    catenary::cantilever_placement front {};
    catenary::cantilever_placement wire {};
    catenary::cantilever_placement lug {};
    std::size_t hanger { 0 };       // izolator 0301 w częściach (brak - ich liczba)
    double hangerwire { 0.0 };      // Z punktu "wire" izolatora względem jego zera (ujemne - w dół)
};

// wysięgnik przewodu wzmacniającego na słupie; zwraca, czemu się nie da (pusto - jest)
std::string
find_feeder_arm( earthing_mount &Mount ) {
    if( false == Mount.pole.feeder ) { return "pole " + Mount.data.pole_type + " takes no feeder arm"; }
    std::string name { Mount.holder.feeder_arm };
    if( name.empty() && false == Mount.line.arms.empty() ) { name = Mount.line.arms.front(); }
    Mount.arm = Mount.catalog.earthing_arm( name );
    return Mount.arm != nullptr ? std::string() : "no feeder arm \"" + name + "\" in the data";
}

// wysięgnik uszynienia (6130, dłuższy 6131) na słupie, gdy wpis go chce; zwraca, czemu się nie da
std::string
find_earthing_arm( earthing_mount &Mount ) {
    auto const &pole { Mount.pole };
    if( false == Mount.holder.arm ) { return pole.earthing.empty() ? "pole " + Mount.data.pole_type + " carries no earthing holder (6120)" : std::string(); }
    if( false == pole.earthing_arm.empty() ) { Mount.arm = Mount.catalog.earthing_arm( pole.earthing_arm ); }
    if( Mount.arm == nullptr ) { return "pole " + Mount.data.pole_type + " takes no earthing arm (6130)"; }
    // dłuższy (6131 zamiast 6130): wpis wskazany słowem "long" wysięgnika
    if( Mount.holder.longer ) {
        auto const *longer { Mount.arm->longer.empty() ? nullptr : Mount.catalog.earthing_arm( Mount.arm->longer ) };
        if( longer == nullptr ) { return "earthing arm " + Mount.arm->name + " has no longer version"; }
        Mount.arm = longer;
    }
    return {};
}

std::string
find_holder_arm( earthing_mount &Mount ) {
    auto const &line { Mount.line };
    if( Mount.ongantry ) {
        if( false == line.feeder && line.gantry_part.empty() ) { return "no gantry holder (6840) in the data"; }
        return Mount.usearm && line.gantry_arm.empty() ? "no gantry arm (6132 / 4950) in the data for " + line.name : std::string();
    }
    return line.feeder ? find_feeder_arm( Mount ) : find_earthing_arm( Mount );
}

// wysokość domyślna: w połowie marginesu 0,15 m nad najwyższym mocowaniem (ZAŁOŻENIE: 0,075 m nad mount_max), plus regulacja
// z edytora; nie wyżej niż wierzch słupa (wysięgnik: płyta mocowania cała na słupie)
// przewód wzmacniający: płyta wysięgnika tuż pod wierzchem słupa (użytkownik 2026-11-16: "szczyt, od toru")
double
earthing_height( earthing_mount const &Mount ) {
    auto const &pole { Mount.pole };
    auto const *arm { Mount.arm };
    if( Mount.ongantry ) {
        auto const height { Mount.line.gantry_top + std::max( 0.0, Mount.holder.raise ) };   // zero zwisu to zero dźwigara
        if( false == Mount.onmast ) { return height; }
        auto const *gantry { gantry_at_mast( Mount.data.pole_type, Mount.data.pole.data() ) };
        return height + ( gantry != nullptr && gantry->high ? pole.mast_high : pole.mast_low );
    }
    auto height { pole.mount_max > 0.0 ? pole.mount_max + kEarthingMargin : pole.top - 0.10 };
    if( Mount.line.feeder && arm != nullptr && pole.top > 0.0 ) { height = pole.top - arm->plate; }
    height += Mount.holder.raise;
    if( false == ( pole.top > 0.0 ) ) { return height; }
    return std::min( height, pole.top - ( arm != nullptr ? arm->plate : 0.02 ) );
}

// tekstura uszynienia (jak 6130)
void
take_arm_skin( earthing_mount const &Mount, earthing_place &Place ) {
    if( auto const *any { Mount.catalog.earthing_arm( "6130" ) }; any != nullptr ) { Place.arm_skin = any->skin; Place.arm_skin_default = any->skin_default; }
}

template <typename Offset_>
void
move_placement( catenary::cantilever_placement &Placement, Offset_ const &Offset ) {
    for( int axis = 0; axis < 3; ++axis ) { Placement.position[ axis ] += Offset[ axis ]; }
}

// część na tylnej ścianie słupa, jeśli jest
void
put_back_part( earthing_mount const &Mount, earthing_points const &Points, std::string_view const Part, earthing_place &Place ) {
    if( Part.empty() ) { return; }
    auto back { Points.front };
    back.part = Part;
    back.position[ 1 ] = -0.5 * Mount.depth + Mount.depth;
    Place.parts.push_back( back );
}

// na dźwigarze bramki; miejsce wzdłuż niego - put_on_beam
void
put_gantry_holder( earthing_mount const &Mount, earthing_points &Points, earthing_place &Place ) {
    auto const &line { Mount.line };
    auto &front { Points.front };
    front.position[ 1 ] = 0.0;
    if( false == Mount.usearm ) {
        front.part = line.gantry_part;
        Place.parts.push_back( front );
        Points.wire = front;
        move_placement( Points.wire, line.gantry_wire );
        return;
    }
    // wysięgnik 6132 na dźwigarze, przewód wzmacniający - 4950 (oba na teksturze uszynienia jak 6130)
    front.role = "earthing_arm";
    front.part = line.gantry_arm;
    front.position[ 2 ] -= line.gantry_arm_drop;
    Place.arm_skin = "uszynienia";
    Place.arm_skin_default = "uszynienia_used";
    take_arm_skin( Mount, Place );
    // ułożony jak 6840, bez obrotu: wysięgnik (-Y modelu) wzdłuż dźwigara (użytkownik 2026-11-16: obrót o 90 stopni był zły);
    // "away" przekłada go na drugą stronę
    Place.parts.push_back( front );
    Points.wire = front;
    move_placement( Points.wire, line.gantry_arm_wire );
}

// wysięgnik na słupie: mocowanie wg głębokości słupa na wysokości śrub (długość śrub), osobny wysięgnik (jeśli jest) w tym samym
// zerze, tył na tylnej ścianie; false - żadne mocowanie nie pasuje
bool
put_arm_holder( earthing_mount const &Mount, earthing_points &Points, earthing_place &Place ) {
    auto const &arm { *Mount.arm };
    auto const &pole { Mount.pole };
    auto &front { Points.front };
    auto const mount { arm.mount_for( Mount.depth, pole.width ) };
    if( mount.empty() ) {
        Place.problem = false == arm.profiles.empty()
            ? std::format( "{} has no version for the channel of pole {} ({} mm)", arm.name, Mount.data.pole_type, static_cast<int>( pole.width * 1000.0 + 0.5 ) )
            : std::format( "the bolts of {} are too short for pole {} ({} mm deep there)", arm.name, Mount.data.pole_type, static_cast<int>( Mount.depth * 1000.0 + 0.5 ) );
        return false;
    }
    // wszystkie części wysięgnika (mocowanie, osobny wysięgnik, tył) na teksturze z wpisu (Jan 2026-11-16: klocki 6130/6131/6132
    // na teksturze uszynienia w 4 wariantach zużycia)
    // przewód wzmacniający: wysięgniki 49xx na teksturze uszynienia (użytkownik 2026-11-16) - "skin" wpisu
    front.role = "earthing_arm";
    front.part = mount;
    Place.parts.push_back( front );
    Place.arm_skin = arm.skin;
    Place.arm_skin_default = arm.skin_default;
    if( false == arm.body.empty() ) {
        auto body { front };
        body.part = arm.body;
        Place.parts.push_back( body );
    }
    // tył w modelu już ułożony tak, jak siedzi na tylnej ścianie (płyta w +Y, Jan 2026-11-16) - bez obrotu
    put_back_part( Mount, Points, arm.back, Place );
    move_placement( Points.wire, arm.wire );
    return true;
}

// przewód wzmacniający: uchwyt na izolatorze obrotowym 0301 zawieszony w punkcie eye wysięgnika (zero izolatora u góry, w zaczepie),
// przewód w jego punkcie "wire"; nowe izolatory (-051/-071/-091) ustawieniem "new"
void
hang_feeder_insulator( earthing_mount const &Mount, earthing_points &Points, earthing_place &Place ) {
    auto const &line { Mount.line };
    if( false == line.feeder ) { return; }
    auto const fresh { Mount.holder.fresh && false == line.insulator_new.empty() };
    auto const &insulator { fresh ? line.insulator_new : line.insulator };
    if( insulator.empty() ) { return; }
    Points.hangerwire = ( fresh ? line.insulator_new_wire : line.insulator_wire );
    auto hanger { Points.wire };
    hanger.role = "earthing_arm";   // 0301 na teksturze uszynienia (użytkownik 2026-11-16)
    hanger.part = insulator;
    if( Place.arm_skin.empty() ) { take_arm_skin( Mount, Place ); }
    Place.parts.push_back( hanger );
    Points.wire.position[ 2 ] += Points.hangerwire;
}

// parts of the holder with its front (on the side of the track); false - Place.problem says why not
bool
put_holder( earthing_mount const &Mount, earthing_points &Points, earthing_place &Place ) {
    Place.parts.clear();
    Points.front.role = "earthing";
    Points.front.position[ 1 ] = -0.5 * Mount.depth;
    Points.front.position[ 2 ] = Mount.height;
    Points.wire = Points.front;
    if( Mount.ongantry ) { put_gantry_holder( Mount, Points, Place ); }
    else if( Mount.arm != nullptr ) {
        if( false == put_arm_holder( Mount, Points, Place ) ) { return false; }
    }
    else {
        Points.front.part = Mount.pole.earthing;
        Place.parts.push_back( Points.front );
        put_back_part( Mount, Points, Mount.pole.earthing_back, Place );
        move_placement( Points.wire, kEarthingWire );
    }
    Points.hanger = Place.parts.size();
    hang_feeder_insulator( Mount, Points, Place );
    return true;
}

// przyłącze 13-0885: końcówka na wierzchu słupa, przy jego czole (zdjęcie użytkownika 2026-11-09: linka łukiem od zacisku na linie
// przy uchwycie, nad wysięgnikiem, w dół w wierzch słupa); zwis bramki - bez
void
place_jumper_lug( earthing_mount const &Mount, earthing_points &Points, earthing_place &Place ) {
    auto &lug { Points.lug };
    lug = Points.front;
    lug.position[ 0 ] = 0.0;
    // słupy 161x (Jan 2026-12-05): punkt przyłączenia na wierzchu w osi słupa, końcówka ze śrubą 6161-8
    auto const topcentre { Mount.data.pole_type.starts_with( "161" ) };
    lug.position[ 1 ] = topcentre ? 0.0 : 0.5 * ( -0.5 * Mount.depth );
    if( topcentre ) { Place.lug_part = "6161-08"; }
    lug.position[ 2 ] = Mount.pole.top > 0.0 ? Mount.pole.top : Points.wire.position[ 2 ] - Mount.line.jumper_drop;
    Place.has_lug = false == Mount.ongantry && false == Mount.line.feeder;
}

// przechylony słup: uchwyt na jego szczycie idzie z nim
void
lean_holder( earthing_mount const &Mount, earthing_points &Points, earthing_place &Place ) {
    if( Mount.data.lean == 0.0 || pole_group( Mount.standing ).size() > 1 ) { return; }
    auto const angle { Mount.data.lean * std::numbers::pi / 180.0 };
    auto const c { std::cos( angle ) };
    auto const s { std::sin( angle ) };
    std::vector all { &Points.wire, &Points.lug };
    for( auto &placement : Place.parts ) { all.push_back( &placement ); }
    for( auto *placement : all ) {
        auto const y { placement->position[ 1 ] };
        auto const z { placement->position[ 2 ] };
        placement->position[ 1 ] = c * y - s * z;
        placement->position[ 2 ] = s * y + c * z;
        auto &r { placement->rotation };
        for( int column = 0; column < 3; ++column ) {
            auto const ry { r[ 3 + column ] };
            auto const rz { r[ 6 + column ] };
            r[ 3 + column ] = c * ry - s * rz;
            r[ 6 + column ] = s * ry + c * rz;
        }
    }
}

// zwis bramki: wszystko na dźwigarze ułożone i przesuwane wzdłuż dźwigara, także przy jego skosie do toru poniżej 2° (zwis wisi wtedy
// w płaszczyźnie wysięgnika, ale dźwigar biegnie skośnie - użytkownik 2026-11-16: po przesunięciu o 5 m wysięgnik wystawał za dźwigar)
void
turn_to_beam( earthing_mount const &Mount, earthing_points &Points, earthing_place &Place ) {
    if( Mount.onmast ) { return; }
    auto const turn { drop_beam_turn( Mount.data, Mount.pole, Place.heading ) * std::numbers::pi / 180.0 };
    if( false == ( std::abs( turn ) > 1e-9 ) ) { return; }
    auto const c { std::cos( turn ) };
    auto const s { std::sin( turn ) };
    std::vector all { &Points.wire };
    for( auto &placement : Place.parts ) { all.push_back( &placement ); }
    for( auto *placement : all ) {
        auto const x { placement->position[ 0 ] };
        auto const y { placement->position[ 1 ] };
        placement->position[ 0 ] = c * x - s * y;
        placement->position[ 1 ] = s * x + c * y;
        rotate_placement( *placement, s, c );
    }
}

// miejsce na dźwigarze bramki (użytkownik 2026-11-16: przypinane do bramki, nie do zwisu / nogi): odległość wzdłuż dźwigara od jego
// końca przy słupie 0; domyślnie 1 m od skraju bliższego poprzedniemu słupowi sekcji (pierwszy w sekcji - od strony słupu 0)
void
put_on_beam( earthing_mount const &Mount, glm::dvec3 const *Previous, earthing_points &Points, earthing_place &Place ) {
    double length { 0.0 };
    double at { 0.0 };
    glm::dvec3 spot;
    if( false == earthing_beam_spot( Mount.data, Mount.pole, Mount.holder.shift, Previous, length, at, spot ) ) { return; }
    auto const c { std::cos( Place.heading ) };
    auto const s { std::sin( Place.heading ) };
    auto const dx { spot.x - Place.origin.x };
    auto const dz { spot.z - Place.origin.z };
    auto const x { -( dx * c - dz * s ) };
    auto const y { dx * s + dz * c };
    std::vector all { &Points.wire };
    for( auto &placement : Place.parts ) { all.push_back( &placement ); }
    for( auto *placement : all ) { placement->position[ 0 ] += x; placement->position[ 1 ] += y; }
}

// macierz obrotu (Rodrigues, wierszami) najkrótszą drogą z From na To (jednostkowe); false - już ten sam kierunek (albo przeciwny)
bool
shortest_turn( glm::dvec3 const &From, glm::dvec3 const &To, std::array<double, 9> &Q ) {
    auto axis { glm::cross( From, To ) };
    auto const s { glm::length( axis ) };
    auto const c { glm::dot( From, To ) };
    if( false == ( s > 1e-9 ) ) { return false; }
    axis = axis * ( 1.0 / s );
    auto const t { 1.0 - c };
    Q = { c + axis.x * axis.x * t,          axis.x * axis.y * t - axis.z * s, axis.x * axis.z * t + axis.y * s,
          axis.y * axis.x * t + axis.z * s, c + axis.y * axis.y * t,          axis.y * axis.z * t - axis.x * s,
          axis.z * axis.x * t - axis.y * s, axis.z * axis.y * t + axis.x * s, c + axis.z * axis.z * t };
    return true;
}

// izolator obrotowy odciągnięty przez przewód (zdjęcie użytkownika 2026-11-16): oś izolatora (-Z modelu) obrócona najkrótszą drogą
// na kierunek wypadkowej Pull, przewód w jego punkcie "wire" na tej osi
void
pull_hanger( glm::dvec3 const *Pull, earthing_points &Points, earthing_place &Place ) {
    if( Pull == nullptr || Points.hanger >= Place.parts.size() ) { return; }
    auto &hanger { Place.parts[ Points.hanger ] };
    // kierunek scenerii -> układ wysięgnika słupa (jak earthing_to_pole z Direction)
    auto const hc { std::cos( Place.heading ) };
    auto const hs { std::sin( Place.heading ) };
    glm::dvec3 target { -( Pull->x * hc - Pull->z * hs ), Pull->x * hs + Pull->z * hc, Pull->y };
    auto &r { hanger.rotation };
    glm::dvec3 const down { -r[ 2 ], -r[ 5 ], -r[ 8 ] };
    auto const length { glm::length( target ) };
    if( false == ( length > 1e-6 ) ) { return; }
    target = target * ( 1.0 / length );
    if( std::array<double, 9> q; shortest_turn( down, target, q ) ) {
        // złożenie z obrotem izolatora: kolumny = osie modelu w układzie wysięgnika słupa
        std::array<double, 9> rotated;
        for( int row = 0; row < 3; ++row ) {
            for( int column = 0; column < 3; ++column ) {
                rotated[ row * 3 + column ] = q[ row * 3 + 0 ] * r[ 0 * 3 + column ] + q[ row * 3 + 1 ] * r[ 1 * 3 + column ] + q[ row * 3 + 2 ] * r[ 2 * 3 + column ];
            }
        }
        std::ranges::copy( rotated, r.begin() );
    }
    for( int axis = 0; axis < 3; ++axis ) { Points.wire.position[ axis ] = hanger.position[ axis ] + Points.hangerwire * r[ axis * 3 + 2 ]; }
}

// obrót słupa: płaszczyzna wysięgnika, który go stawia; przy rozstawionych przez punkt na konsoli (słup stoi równolegle do niej,
// przesunięty wzdłuż toru), nie od przewodu do osi słupa. false - nie wiadomo jaki
bool
face_earthing( catenary::suspension const &Data, earthing_place &Place ) {
    auto const &toward { Data.has_spread ? Data.spread : Data.pole };
    auto const towardx { toward[ 0 ] - Data.at[ 0 ] };
    auto const towardz { toward[ 2 ] - Data.at[ 2 ] };
    if( towardx * towardx + towardz * towardz < 0.01 ) { Place.problem = "no direction"; return false; }
    Place.heading = std::atan2( towardx, towardz );
    Place.origin = { Data.pole[ 0 ], Data.pole[ 1 ], Data.pole[ 2 ] };
    return true;
}

// Pull - przewód wzmacniający: kierunek (scenerii, jednostkowy), w którym wypadkowa sił z przęseł odciąga izolator obrotowy 0301
// od pionu (izolator wisi w eye wysięgnika wzdłuż tego kierunku); brak - izolator pionowo
// Previous - słup przed tym w sekcji (punkt w scenerii; nullptr - pierwszy): na bramce wybiera domyślny skraj dźwigara
bool
earthing_place_of( std::size_t const Suspension, catenary::earthing_holder const &Holder, earthing_place &Place, catenary::earthing_line const *Line, glm::dvec3 const *Pull = nullptr, glm::dvec3 const *Previous = nullptr ) {
    auto const *catalog { cantilevers() };
    auto const standing { earthing_pole( Suspension ) };
    if( catalog == nullptr || standing >= Suspensions.size() ) { Place.problem = "no pole"; return false; }
    auto const &data { Suspensions[ standing ].data };
    catenary::cantilever_pole liftedpole;
    auto const *pole { data.has_pole && data.has_at ? entry_pole( *catalog, data.pole_type, data.pole_lift, liftedpole ) : nullptr };
    if( pole == nullptr ) { Place.problem = "no pole"; return false; }
    auto const *line { Line != nullptr ? Line : catalog->earthing_line() };
    if( line == nullptr ) { Place.problem = "no earthing line in the data"; return false; }
    // zwis bramki: uchwyt 13-0807 na górze dźwigara nad zwisem (przesuwany wzdłuż dźwigara)
    // przewód wzmacniający przez nogę bramki (wysięgnik na słupie bramki): na nodze nie ma mocowania, więc 4950 na dźwigarze nad nią
    // (użytkownik 2026-11-16); zero jak zero zwisu - spód dźwigara na poziomie tej bramki
    auto const onmast { line->feeder && pole->gantry };
    earthing_mount mount { *catalog, standing, data, Holder, *pole, *line, line->feeder || Holder.arm, onmast, false == pole->drop.empty() || onmast };
    if( auto const problem { find_holder_arm( mount ) }; false == problem.empty() ) { Place.problem = problem; return false; }
    if( false == face_earthing( data, Place ) ) { return false; }
    mount.height = earthing_height( mount );
    mount.depth = pole->depth( mount.height );
    earthing_points points;
    if( false == put_holder( mount, points, Place ) ) { return false; }
    place_jumper_lug( mount, points, Place );
    // od toru: wszystko obrócone wokół osi słupa (uchwyt / wysięgnik na tylnej ścianie, patrzy od toru); przewód wzmacniający domyślnie
    // od toru, "away" przekłada go do toru
    if( Holder.away != ( line->feeder && false == mount.ongantry ) ) {
        for( auto &placement : Place.parts ) { earthing_turn_around( placement ); }
        earthing_turn_around( points.wire );
        earthing_turn_around( points.lug );
    }
    lean_holder( mount, points, Place );
    if( mount.ongantry ) {
        turn_to_beam( mount, points, Place );
        put_on_beam( mount, Previous, points, Place );
    }
    pull_hanger( Pull, points, Place );
    auto const part { catenary::cantilever_to_scene( points.wire, Place.heading ) };
    Place.wire = Place.origin + glm::dvec3 { part.offset[ 0 ], part.offset[ 1 ], part.offset[ 2 ] };
    auto const lugpart { catenary::cantilever_to_scene( points.lug, Place.heading ) };
    Place.lug = Place.origin + glm::dvec3 { lugpart.offset[ 0 ], lugpart.offset[ 1 ], lugpart.offset[ 2 ] };
    return true;
}

// sąsiedzi słupów pliku po przęsłach łańcuchów (wpisy stawiające słup; kilka wpisów jednego słupa to jeden słup)
// łańcuchy wczytywanego pliku, jeszcze nie w Chains (przy wczytaniu sekcje uszynienia składane przed przęsłami łańcuchów, żeby
// przęsła od razu miały linę - przebudowa przęseł w trakcie wczytywania wywraca exe)
struct loaded_chains {
    std::vector<catenary::chain> const *chains { nullptr };
    std::string file;
};
loaded_chains &
loaded_file() {
    static loaded_chains loaded;
    return loaded;
}

// skrót stanu, od którego zależy graf słupów pliku: wpisy (nazwa, słup, położenie) i łańcuchy; liniowo, bez szukania
std::uint64_t
earthing_graph_key( std::string_view const File ) {
    std::uint64_t key { 1469598103934665603ULL };
    auto const mix = [ &key ]( std::uint64_t const Value ) { key = ( key ^ Value ) * 1099511628211ULL; };
    std::hash<std::string> const text;
    mix( Suspensions.size() );
    for( std::size_t index = 0; index < Suspensions.size(); ++index ) {
        auto const &suspension { Suspensions[ index ] };
        if( suspension.removed || suspension.file != File ) { continue; }
        auto const &data { suspension.data };
        mix( index );
        mix( text( data.name ) );
        mix( ( data.has_pole ? 1 : 0 ) | ( data.has_at ? 2 : 0 ) );
        mix( text( data.pole_type ) );
        mix( static_cast<std::uint64_t>( std::llround( data.pole[ 0 ] * 1000.0 ) ) );
        mix( static_cast<std::uint64_t>( std::llround( data.pole[ 2 ] * 1000.0 ) ) );
    }
    for( auto const &chain : Chains ) {
        if( chain.removed || chain.file != File ) { continue; }
        mix( 0x9e3779b97f4a7c15ULL );
        for( auto const &name : chain.data.suspensions ) { mix( text( name ) ); }
        // przęsła już stoją (łączenie tras przez przęsła naprężenia bierze je z przęseł)
        mix( static_cast<std::uint64_t>( std::ranges::count_if( chain.spans, []( TTraction const *Span ) { return Span != nullptr; } ) ) );
    }
    return key;
}

// słupy w kratkach 10 cm, razem z typem
using pole_cells = std::map<std::tuple<std::string, long long, long long>, std::vector<std::size_t>>;

long long
pole_cell( double const Value ) {
    return static_cast<long long>( std::floor( Value / 0.1 ) );
}

// pierwszy z wpisów Entries z tym samym słupem co Data; numer poza listą - nie ma
std::size_t
first_on_pole( std::vector<std::size_t> const &Entries, catenary::suspension const &Data ) {
    auto best { Suspensions.size() };
    for( auto const index : Entries ) {
        auto const &other { Suspensions[ index ].data };
        auto const dx { other.pole[ 0 ] - Data.pole[ 0 ] };
        auto const dz { other.pole[ 2 ] - Data.pole[ 2 ] };
        if( false == ( dx * dx + dz * dz > 0.05 * 0.05 ) ) { best = std::min( best, index ); }
    }
    return best;
}

// to samo wśród wpisów z kratek dookoła słupa
std::size_t
first_on_pole( pole_cells const &Grid, catenary::suspension const &Data ) {
    auto best { Suspensions.size() };
    auto const cx { pole_cell( Data.pole[ 0 ] ) };
    auto const cz { pole_cell( Data.pole[ 2 ] ) };
    for( long long x = cx - 1; x <= cx + 1; ++x ) {
        for( long long z = cz - 1; z <= cz + 1; ++z ) {
            auto const found { Grid.find( { Data.pole_type, x, z } ) };
            if( found != Grid.end() ) { best = std::min( best, first_on_pole( found->second, Data ) ); }
        }
    }
    return best;
}

// numer wpisu (albo jego słupa) po nazwie
using poles_by_name = std::unordered_map<std::string, std::size_t, string_hash, std::equal_to<>>;

// słup (wpis stawiający słup) każdego wpisu pliku naraz, jak earthing_pole, ale bez przeglądania wszystkich wpisów dla każdego:
// wpisy z słupem w kratkach 10 cm, sąsiedzi szukani w kratkach dookoła
poles_by_name
earthing_standing_poles( std::string_view const File ) {
    poles_by_name standing;
    pole_cells grid;
    for( std::size_t index = 0; index < Suspensions.size(); ++index ) {
        auto const &other { Suspensions[ index ] };
        if( other.removed || other.file != File || false == other.data.has_pole || false == other.data.has_at ) { continue; }
        grid[ { other.data.pole_type, pole_cell( other.data.pole[ 0 ] ), pole_cell( other.data.pole[ 2 ] ) } ].push_back( index );
    }
    for( auto const &own : Suspensions ) {
        if( own.removed || own.file != File ) { continue; }
        // pierwszy wpis o tej nazwie, jak suspension_named
        standing.try_emplace( own.data.name, own.data.has_pole ? first_on_pole( grid, own.data ) : Suspensions.size() );
    }
    return standing;
}

std::map<std::size_t, std::vector<std::size_t>>
earthing_graph_build( std::string const &File );

// graf słupów pliku; pamiętany, dopóki wpisy i łańcuchy pliku się nie zmienią (lista sekcji w edytorze pyta o trasy co klatkę)
std::map<std::size_t, std::vector<std::size_t>>
earthing_graph( std::string const &File ) {
    if( loaded_file().chains != nullptr && loaded_file().file == File ) { return earthing_graph_build( File ); }
    static std::map<std::string, std::pair<std::uint64_t, std::map<std::size_t, std::vector<std::size_t>>>, std::less<>> cache;
    auto const key { earthing_graph_key( File ) };
    auto &[ stamp, built ] { cache[ File ] };
    if( built.empty() || stamp != key ) {
        stamp = key;
        built = earthing_graph_build( File );
    }
    return built;
}

double earthing_plan_distance( std::size_t A, std::size_t B );

// przęsła naprężenia: łańcuch kończy się na słupie krzyżowym, a następny zaczyna na drugim (czterosłupowe - żaden słup nie jest
// w obu łańcuchach), więc po samych łańcuchach trasa się urywała (Jan 2026-12-06: uszynienie wzdłuż szlaku znika przy przęśle
// naprężenia). Pary kolejnych słupów przy końcach łańcucha (po kOverlapPairs od każdego końca) biegnące drutem przy parze innego
// łańcucha pliku łączą słupy obu par, nie dalsze niż dłuższa z nich. Z punktów drutu wysięgników, nie z przęseł (Jan 2026-12-20:
// przy wczytywaniu sekcje uszynienia składają się przed przęsłami, a krańcowe przęsło łańcucha z kotwieniem biegnie do kotwy,
// więc z samych przęseł przęsło naprężenia się nie łapało)
std::size_t constexpr kOverlapPairs { 3 };

struct overlap_pair {
    glm::dvec3 a;
    glm::dvec3 b;
    std::size_t pole_a;
    std::size_t pole_b;
    std::size_t chain;
    std::vector<glm::dvec2> ways;   // from the anchors the pair is the first one from (ways_from_anchors)
};

// numer z mapy nazw; rozmiar Suspensions - nie ma
std::size_t
named_index( poles_by_name const &Map, std::string const &Name ) {
    auto const found { Map.find( Name ) };
    return found != Map.end() ? found->second : Suspensions.size();
}

// pary kolejnych podwieszeń przy końcach łańcucha, ze słupami i punktami drutu
void
overlap_pairs( catenary::chain const &Data, std::size_t const Chain, poles_by_name const &Standing,
               poles_by_name const &Entries, std::vector<overlap_pair> &Pairs ) {
    auto const &names { Data.suspensions };
    if( names.size() < 2 ) { return; }
    auto const count { names.size() - 1 };
    for( std::size_t k = 0; k < count; ++k ) {
        if( k >= kOverlapPairs && k + kOverlapPairs < count ) { continue; }
        auto const ea { named_index( Entries, names[ k ] ) };
        auto const eb { named_index( Entries, names[ k + 1 ] ) };
        if( ea >= Suspensions.size() || eb >= Suspensions.size() || false == Suspensions[ ea ].data.has_at || false == Suspensions[ eb ].data.has_at ) { continue; }
        auto const &at { Suspensions[ ea ].data.at };
        auto const &bt { Suspensions[ eb ].data.at };
        glm::dvec3 const from { at[ 0 ], at[ 1 ], at[ 2 ] };
        glm::dvec3 const to { bt[ 0 ], bt[ 1 ], bt[ 2 ] };
        glm::dvec2 const way { to.x - from.x, to.z - from.z };
        std::vector<glm::dvec2> ways;
        if( k == 0 && false == Data.anchor_start.empty() && glm::length( way ) >= 1.0 ) { ways.push_back( glm::normalize( way ) ); }
        if( k + 1 == count && false == Data.anchor_end.empty() && glm::length( way ) >= 1.0 ) { ways.push_back( -glm::normalize( way ) ); }
        Pairs.emplace_back( from, to, named_index( Standing, names[ k ] ), named_index( Standing, names[ k + 1 ] ), Chain, ways );
    }
}

// słupy dwóch par biegnących przy sobie połączone w grafie, nie dalsze niż dłuższa z par
void
link_overlap( overlap_pair const &Mine, overlap_pair const &Theirs, std::map<std::size_t, std::vector<std::size_t>> &Graph ) {
    auto const reach { std::max( glm::length( Mine.b - Mine.a ), glm::length( Theirs.b - Theirs.a ) ) + 1.0 };
    for( auto const a : { Mine.pole_a, Mine.pole_b } ) {
        for( auto const b : { Theirs.pole_a, Theirs.pole_b } ) {
            if( a >= Suspensions.size() || b >= Suspensions.size() || a == b || earthing_plan_distance( a, b ) > reach ) { continue; }
            auto &from { Graph[ a ] };
            auto &to { Graph[ b ] };
            if( std::ranges::find( from, b ) == from.end() ) { from.push_back( b ); }
            if( std::ranges::find( to, a ) == to.end() ) { to.push_back( a ); }
        }
    }
}

// the pairs run side by side, or pass each other in a shortened tension overlap
bool
pairs_overlap( overlap_pair const &First, overlap_pair const &Second ) {
    return overlap_ends( First.a, First.b, Second.a, Second.b )
        || ( opposite_ways( First.ways, Second.ways ) && crossing_ends( First.a, First.b, Second.a, Second.b ) );
}

void
earthing_graph_overlaps( std::vector<catenary::chain const *> const &Listed, poles_by_name const &Standing,
                         poles_by_name const &Entries, std::map<std::size_t, std::vector<std::size_t>> &Graph ) {
    std::vector<overlap_pair> pairs;
    for( std::size_t chain = 0; chain < Listed.size(); ++chain ) {
        if( Listed[ chain ]->dismantled == 0 ) { overlap_pairs( *Listed[ chain ], chain, Standing, Entries, pairs ); }
    }
    for( std::size_t i = 0; i < pairs.size(); ++i ) {
        for( std::size_t j = i + 1; j < pairs.size(); ++j ) {
            if( pairs[ i ].chain != pairs[ j ].chain && pairs_overlap( pairs[ i ], pairs[ j ] ) ) { link_overlap( pairs[ i ], pairs[ j ], Graph ); }
        }
    }
}

// słupy Previous i Standing połączone w grafie w obie strony, raz
void
earthing_graph_link( std::map<std::size_t, std::vector<std::size_t>> &Graph, std::size_t const Previous, std::size_t const Standing ) {
    auto &a { Graph[ Previous ] };
    auto &b { Graph[ Standing ] };
    if( std::ranges::find( a, Standing ) == a.end() ) { a.push_back( Standing ); }
    if( std::ranges::find( b, Previous ) == b.end() ) { b.push_back( Previous ); }
}

// słupy kolejnych podwieszeń łańcucha połączone w grafie; podwieszenie bez słupa przerywa ciąg
void
earthing_graph_chain( catenary::chain const &Data, poles_by_name const &StandingOf, std::map<std::size_t, std::vector<std::size_t>> &Graph ) {
    auto previous { Suspensions.size() };
    for( auto const &name : Data.suspensions ) {
        auto const found { StandingOf.find( name ) };
        auto const standing { found != StandingOf.end() ? found->second : Suspensions.size() };
        if( standing >= Suspensions.size() ) { previous = Suspensions.size(); continue; }
        if( previous < Suspensions.size() && previous != standing ) { earthing_graph_link( Graph, previous, standing ); }
        previous = standing;
    }
}

std::map<std::size_t, std::vector<std::size_t>>
earthing_graph_build( std::string const &File ) {
    std::map<std::size_t, std::vector<std::size_t>> graph;
    std::vector<catenary::chain const *> chains;
    for( auto const &chain : Chains ) { if( false == chain.removed && chain.file == File ) { chains.push_back( &chain.data ); } }
    if( loaded_file().chains != nullptr && loaded_file().file == File ) { for( auto const &chain : *loaded_file().chains ) { chains.push_back( &chain ); } }
    auto const standing_of { earthing_standing_poles( File ) };
    for( auto const *data : chains ) { earthing_graph_chain( *data, standing_of, graph ); }
    // wpis o nazwie (pierwszy, jak suspension_named): punkty drutu dla przęseł naprężenia
    poles_by_name entries;
    for( std::size_t index = 0; index < Suspensions.size(); ++index ) {
        if( false == Suspensions[ index ].removed && Suspensions[ index ].file == File ) { entries.try_emplace( Suspensions[ index ].data.name, index ); }
    }
    earthing_graph_overlaps( chains, standing_of, entries, graph );
    return graph;
}

double
earthing_plan_distance( std::size_t const A, std::size_t const B ) {
    auto const &p { Suspensions[ A ].data.pole };
    auto const &q { Suspensions[ B ].data.pole };
    return std::hypot( p[ 0 ] - q[ 0 ], p[ 2 ] - q[ 2 ] );
}

// najkrótsza droga po przęsłach łańcuchów od słupu From do To (oba włącznie); pusta, gdy się nie da
std::vector<std::size_t>
earthing_route( std::map<std::size_t, std::vector<std::size_t>> const &Graph, std::size_t const From, std::size_t const To ) {
    if( From >= Suspensions.size() || To >= Suspensions.size() ) { return {}; }
    if( From == To ) { return { From }; }
    std::map<std::size_t, double> distance { { From, 0.0 } };
    std::map<std::size_t, std::size_t> previous;
    std::set<std::pair<double, std::size_t>> open { { 0.0, From } };
    while( false == open.empty() ) {
        auto const [ d, node ] { *open.begin() };
        open.erase( open.begin() );
        if( node == To ) { break; }
        auto const found { Graph.find( node ) };
        if( found == Graph.end() ) { continue; }
        for( auto const next : found->second ) {
            auto const nd { d + earthing_plan_distance( node, next ) };
            auto const known { distance.find( next ) };
            if( known != distance.end() && known->second <= nd ) { continue; }
            if( known != distance.end() ) { open.erase( { known->second, next } ); }
            distance[ next ] = nd;
            previous[ next ] = node;
            open.insert( { nd, next } );
        }
    }
    if( false == previous.contains( To ) ) { return {}; }
    std::vector path { To };
    while( path.back() != From ) { path.push_back( previous[ path.back() ] ); }
    std::ranges::reverse( path );
    return path;
}

// słupy uszynienia po kolei (wpisy stawiające słup): sekcja - trasa po łańcuchach od "from" do "to"; lista - wpisy po kolei,
// kolejne wpisy na tym samym słupie jako jeden
std::vector<std::size_t>
earthing_route_of( scene_earthing const &Earthing ) {
    if( Earthing.data.section() ) {
        return earthing_route( earthing_graph( Earthing.file ),
            earthing_pole( suspension_named( Earthing.file, Earthing.data.from ) ), earthing_pole( suspension_named( Earthing.file, Earthing.data.to ) ) );
    }
    std::vector<std::size_t> list;
    for( auto const &name : Earthing.data.poles ) {
        auto const standing { earthing_pole( suspension_named( Earthing.file, name ) ) };
        if( standing >= Suspensions.size() || ( false == list.empty() && list.back() == standing ) ) { continue; }
        list.push_back( standing );
    }
    return list;
}

// słupy uszynienia wyznaczone przy ostatnim składaniu
std::vector<std::size_t>
earthing_poles( scene_earthing const &Earthing ) {
    return Earthing.path;
}

// punkt w układzie scenerii -> układ wysięgnika słupa (X wzdłuż toru, Y do konstrukcji, Z w górę) o zerze Origin i obrocie Heading;
// odwrotność cantilever_to_scene. Direction - bez przesunięcia
glm::dvec3
earthing_to_pole( glm::dvec3 const &Point, glm::dvec3 const &Origin, double const Heading, bool const Direction = false ) {
    auto const d { Direction ? Point : Point - Origin };
    auto const c { std::cos( Heading ) };
    auto const s { std::sin( Heading ) };
    auto const x { d.x * c - d.z * s };
    auto const z { d.x * s + d.z * c };
    return { -x, z, d.y };
}

// punkt w układzie wysięgnika słupa -> układ scenerii (jak cantilever_to_scene)
glm::dvec3
earthing_to_scene( glm::dvec3 const &Point, glm::dvec3 const &Origin, double const Heading ) {
    auto const x { -Point.x };
    auto const z { Point.y };
    auto const c { std::cos( Heading ) };
    auto const s { std::sin( Heading ) };
    return Origin + glm::dvec3 { x * c + z * s, Point.z, -x * s + z * c };
}

// końcówka 5630 na końcu łuku przewodu wzmacniającego z zacisku 5180 (feeder_anchor_tail), część w układzie słupa
void feeder_lug_place( std::vector<glm::dvec3> const &Tail, catenary::earthing_line const &Line, glm::dvec3 const &Origin, double Heading,
    std::vector<catenary::cantilever_placement> &Parts );

// osie części Placement w układzie słupa: X przeciwnie do kierunku łańcucha Along (sceneria), Z możliwie w górę
void
turn_along_chain( catenary::cantilever_placement &Placement, glm::dvec3 const &Along, glm::dvec3 const &Origin, double const Heading ) {
    auto const xaxis { -glm::normalize( earthing_to_pole( Along, Origin, Heading, true ) ) };
    auto zaxis { glm::dvec3 { 0.0, 0.0, 1.0 } - xaxis * xaxis.z };
    zaxis = glm::length( zaxis ) < 1e-6 ? glm::dvec3 { 0.0, 1.0, 0.0 } : glm::normalize( zaxis );
    auto const yaxis { glm::cross( zaxis, xaxis ) };
    std::array<std::array<double, 3>, 3> const axes { { { xaxis.x, xaxis.y, xaxis.z }, { yaxis.x, yaxis.y, yaxis.z }, { zaxis.x, zaxis.y, zaxis.z } } };
    for( int row = 0; row < 3; ++row ) {
        for( int column = 0; column < 3; ++column ) { Placement.rotation[ row * 3 + column ] = axes[ column ][ row ]; }
    }
}

// prowadzenie liny przez część (zawinięcie końca liny w zacisku): punkty modelu w scenerii. Model: X przeciwnie do "along",
// Z w górę (prostopadle do "along"); punkty prawie w płaszczyźnie XZ modelu, Y pomijany. Puste - część bez prowadzenia
std::vector<glm::dvec3>
link_tail( catenary::earthing_line const &Line, std::string const &Part, glm::dvec3 const &Zero, glm::dvec3 const &Along ) {
    std::vector<glm::dvec3> tail;
    auto const guide { Line.guides.find( Part ) };
    if( guide == Line.guides.end() ) { return tail; }
    auto up { glm::dvec3 { 0.0, 1.0, 0.0 } - Along * Along.y };
    up = glm::length( up ) < 1e-6 ? glm::dvec3 { 1.0, 0.0, 0.0 } : glm::normalize( up );
    for( auto const &point : guide->second ) { tail.push_back( Zero - Along * point[ 0 ] + up * point[ 2 ] ); }
    return tail;
}

// łańcuch części końca sekcji na słupie Place od punktu Start w kierunku Way (scenerii); części biegną w -X modelu, w Tails punkty
// prowadzenia liny Line przez nie. Zwraca koniec łańcucha
glm::dvec3
earthing_chain( std::vector<catenary::earthing_link> const &Links, catenary::earthing_line const &Line, earthing_place const &Place, glm::dvec3 const &Start,
                glm::dvec3 const &Way, std::vector<catenary::cantilever_placement> &Parts, std::vector<std::vector<glm::dvec3>> &Tails ) {
    auto at { Start };
    auto const way { glm::normalize( Way ) };
    for( auto const &link : Links ) {
        auto const along { link.reversed ? -way : way };
        auto const zero { link.reversed ? at + way * link.length : at };
        if( auto const tail { link_tail( Line, link.part, zero, along ) }; false == tail.empty() ) {
            Tails.push_back( tail );
            // kotwienie przewodu wzmacniającego: końcówka 5630 na końcu łuku z zacisku 5180
            if( Line.feeder && link.part.starts_with( "5180" ) ) { feeder_lug_place( tail, Line, Place.origin, Place.heading, Parts ); }
        }
        catenary::cantilever_placement placement;
        placement.role = "earthing_end";
        placement.part = link.part;
        auto const position { earthing_to_pole( zero, Place.origin, Place.heading ) };
        placement.position[ 0 ] = position.x; placement.position[ 1 ] = position.y; placement.position[ 2 ] = position.z;
        turn_along_chain( placement, along, Place.origin, Place.heading );
        Parts.push_back( placement );
        at = at + way * link.length;
    }
    return at;
}

// taśma aluminiowa 9915-1 (10 x 1 mm, odcinek 0,70 m) nawinięta śrubowo na przewód pod zaciskiem (Jan 2026-12-05: proceduralnie).
// ZAŁOŻENIE (Jan nie wie, karta nie mówi): jedna warstwa w kierunku skrętu drutów, wystaje 15 mm z każdego końca zacisku; zwój przy
// zwoju, a gdy 0,70 m na to nie starcza (grube AFL) - z odstępami, rozciągnięta na tę samą długość. Rysowane tylko to, co wystaje
double constexpr kTapeWidth { 0.010 };
double constexpr kTapeThickness { 0.001 };
double constexpr kTapeLength { 0.70 };
double constexpr kTapeBeyond { 0.015 };     // ile wystaje z zacisku

// skok śruby taśmy na przewodzie o promieniu Radius, gdy ma przykryć Covered metrów
double
tape_pitch( double const Radius, double const Covered ) {
    auto const around { 2.0 * std::numbers::pi * ( Radius + 0.5 * kTapeThickness ) };
    if( kTapeLength * kTapeWidth / std::hypot( around, kTapeWidth ) >= Covered || Covered >= kTapeLength ) { return kTapeWidth; }
    return Covered * around / std::sqrt( kTapeLength * kTapeLength - Covered * Covered );
}

void
add_tape_quad( std::vector<catenary::solid_vertex> &Triangles, std::array<glm::dvec3, 4> const &Corner, glm::dvec3 const &Normal ) {
    auto const facing { glm::dot( glm::cross( Corner[ 1 ] - Corner[ 0 ], Corner[ 2 ] - Corner[ 0 ] ), Normal ) >= 0.0 };
    std::array<int, 6> const order { facing ? std::array<int, 6> { 0, 1, 2, 0, 2, 3 } : std::array<int, 6> { 0, 2, 1, 0, 3, 2 } };
    for( auto const k : order ) {
        catenary::solid_vertex vertex;
        vertex.position = catenary::vec3 { Corner[ k ].x, Corner[ k ].y, Corner[ k ].z };
        vertex.normal = catenary::vec3 { Normal.x, Normal.y, Normal.z };
        Triangles.push_back( vertex );
    }
}

// taśma na odcinku przewodu od At w kierunku Way, Length metrów (oś przewodu prosta); Phase - kąt startu zwoju. 12 podziałów na zwój:
// wierzch i dwie krawędzie, bez spodu przy przewodzie
void
add_tape( std::vector<catenary::solid_vertex> &Triangles, glm::dvec3 const &At, glm::dvec3 Way, double const Length, double const Radius, double const Pitch, double const Phase ) {
    if( glm::length( Way ) < 1e-9 || Length <= 0.0 ) { return; }
    Way = glm::normalize( Way );
    auto normal { glm::cross( Way, glm::dvec3 { 0.0, 1.0, 0.0 } ) };
    if( glm::length( normal ) < 1e-6 ) { normal = glm::cross( Way, glm::dvec3 { 1.0, 0.0, 0.0 } ); }
    normal = glm::normalize( normal );
    auto const binormal { glm::cross( Way, normal ) };
    auto const inner { Radius };
    auto const outer { Radius + kTapeThickness };
    auto const step { Pitch / 12.0 };
    auto const steps { std::max( 1, static_cast<int>( std::ceil( Length / step ) ) ) };
    auto const radial = [ step, Length, Phase, Pitch, normal, binormal ]( int const K ) {
        auto const angle { Phase + 2.0 * std::numbers::pi * std::min( K * step, Length ) / Pitch };
        return normal * std::cos( angle ) + binormal * std::sin( angle ); };
    auto const sample = [ step, Length, &At, Way, &radial ]( int const K, double const Edge, double const Distance ) {
        return At + Way * ( std::min( K * step, Length ) + Edge ) + radial( K ) * Distance; };
    auto const half { 0.5 * kTapeWidth };
    for( int k = 0; k < steps; ++k ) {
        auto const facing { glm::normalize( radial( k ) + radial( k + 1 ) ) };
        add_tape_quad( Triangles, { sample( k, -half, outer ), sample( k, half, outer ), sample( k + 1, half, outer ), sample( k + 1, -half, outer ) }, facing );
        add_tape_quad( Triangles, { sample( k, half, inner ), sample( k, half, outer ), sample( k + 1, half, outer ), sample( k + 1, half, inner ) }, Way );
        add_tape_quad( Triangles, { sample( k, -half, inner ), sample( k, -half, outer ), sample( k + 1, -half, outer ), sample( k + 1, -half, inner ) }, -Way );
    }
}

// kotwienie przewodu wzmacniającego (stara karta 23-0419): koniec AFL z zacisku 5180 owinięty taśmą Al 9915-1 (0,70 m, 10 x 1 mm) i
// wygięty łukiem w górę, w stronę słupa, z końcówką 5630-5 / -8 do połączenia elektrycznego. Jan 2026-12-05: końcówka 5630 jako
// prostopadłościan do czasu modelu; łuk - promień ZAŁOŻENIE z rysunku na oko. Tail - prowadzenie przewodu w zacisku (guide):
// [ 0 ] wejście przewodu od przęsła, dalej zawinięcie, przedostatni punkt - wyjście końca z zacisku
// przyłącze 13-0885: zacisk na linie i końcówka na słupie
std::string const kJumperClamp { "5630-08" };
std::string const kJumperLug { "6160-08" };
double constexpr kFeederTailRadius { 0.12 };     // promień łuku końca przewodu (na oko z karty)
double constexpr kFeederLugLength { 0.07 };      // końcówka 5630 (bryła zastępcza, bez modelu)

// końcówka 5630 na przewodzie wzmacniającym o nazwie Line (karta 23-0419: 5630-5 do AFL 120, 5630-8 do AFL 150 / 185)
std::string
feeder_lug( std::string_view const Line ) {
    return Line.find( "185" ) != std::string_view::npos || Line.find( "150" ) != std::string_view::npos ? "5630-08" : "5630-05";
}

// łuk końca przewodu wzmacniającego z zacisku 5180 (od końca zawinięcia Tail do słupa i w górę); End / Tangent - koniec łuku i kierunek
// przewodu w nim (tam wchodzi w końcówkę 5630). false - zawinięcie bez kierunku
bool
feeder_tail_arc( std::vector<glm::dvec3> const &Tail, std::vector<glm::dvec3> &Arc, glm::dvec3 &Tangent ) {
    Arc.clear();
    if( Tail.size() < 2 ) { return false; }
    // kierunek od słupa w przęsło: zawinięcie w zacisku biegnie od zera części w przęsło
    auto away { Tail.back() - Tail.front() };
    away.y = 0.0;
    if( glm::length( away ) < 1e-3 ) { return false; }
    away = glm::normalize( away );
    glm::dvec3 const up { 0.0, 1.0, 0.0 };
    // łuk od końca zawinięcia: do słupa i w górę, na górze końcówka poziomo od słupa
    auto const center { Tail.back() + up * kFeederTailRadius };
    int const steps { 12 };
    double const from { -0.5 * std::numbers::pi };
    double const to { -1.5 * std::numbers::pi };
    for( int k = 0; k <= steps; ++k ) {
        auto const angle { from + ( to - from ) * k / steps };
        Arc.push_back( center + ( away * std::cos( angle ) + up * std::sin( angle ) ) * kFeederTailRadius );
    }
    Tangent = glm::normalize( Arc.back() - Arc[ Arc.size() - 2 ] );
    return true;
}

// model Jana 2026-12-05: przewód wchodzi w tuleję wzdłuż X modelu od zera ("wire_1_start" - "wire_1_end"), Z modelu możliwie w górę;
// bez modelu nic (bryłę zastępczą rysuje feeder_anchor_tail)
void
feeder_lug_place( std::vector<glm::dvec3> const &Tail, catenary::earthing_line const &Line, glm::dvec3 const &Origin, double const Heading,
    std::vector<catenary::cantilever_placement> &Parts ) {
    auto const part { feeder_lug( Line.name ) };
    std::vector<glm::dvec3> arc;
    glm::dvec3 tangent;
    if( false == clamp_model_exists( part ) || false == feeder_tail_arc( Tail, arc, tangent ) ) { return; }
    catenary::cantilever_placement placement;
    placement.role = "earthing_end";
    placement.part = part;
    auto const position { earthing_to_pole( arc.back(), Origin, Heading ) };
    placement.position[ 0 ] = position.x; placement.position[ 1 ] = position.y; placement.position[ 2 ] = position.z;
    auto const xaxis { glm::normalize( earthing_to_pole( tangent, Origin, Heading, true ) ) };
    auto zaxis { glm::dvec3 { 0.0, 0.0, 1.0 } - xaxis * xaxis.z };
    zaxis = glm::length( zaxis ) < 1e-6 ? glm::dvec3 { 0.0, 1.0, 0.0 } : glm::normalize( zaxis );
    auto const yaxis { glm::cross( zaxis, xaxis ) };
    std::array<std::array<double, 3>, 3> const axes { { { xaxis.x, xaxis.y, xaxis.z }, { yaxis.x, yaxis.y, yaxis.z }, { zaxis.x, zaxis.y, zaxis.z } } };
    for( int row = 0; row < 3; ++row ) {
        for( int column = 0; column < 3; ++column ) { placement.rotation[ row * 3 + column ] = axes[ column ][ row ]; }
    }
    Parts.push_back( placement );
}

void
feeder_anchor_tail( std::vector<glm::dvec3> const &Tail, double const Radius, std::vector<catenary::solid_vertex> &Solid, std::string const &Lug ) {
    if( Tail.size() >= 3 ) {
        // taśma: długość zacisku wzdłuż prowadzenia przewodu, wystaje przy wejściu przewodu od przęsła i przy wyjściu końca
        auto clamped { 0.0 };
        for( std::size_t k = 0; k + 2 < Tail.size(); ++k ) { clamped += glm::length( Tail[ k + 1 ] - Tail[ k ] ); }
        auto const pitch { tape_pitch( Radius, clamped + 2.0 * kTapeBeyond ) };
        auto entry { Tail[ 0 ] - Tail[ 1 ] };
        entry.y = 0.0;
        add_tape( Solid, Tail[ 0 ], entry, kTapeBeyond, Radius, pitch, 0.0 );
        auto const out { Tail.size() - 2 };
        add_tape( Solid, Tail[ out ], Tail[ out + 1 ] - Tail[ out ], kTapeBeyond, Radius, pitch, 1.3 );
    }
    std::vector<glm::dvec3> arc;
    glm::dvec3 tangent;
    if( false == feeder_tail_arc( Tail, arc, tangent ) ) { return; }
    add_tube( Solid, arc, Radius );
    // końcówka 5630: model stawia earthing_chain; bez modelu - bryła zastępcza
    if( false == clamp_model_exists( Lug ) ) { add_box( Solid, arc.back() + tangent * ( 0.5 * kFeederLugLength ), tangent, kFeederLugLength, 2.0 * Radius + 0.01 ); }
}

// sekcja, która zaczyna się punktem izolującym na słupie Pole (pliku File), poza Except; Earthings.size() - żadna
std::size_t
earthing_split_partner( std::string_view const File, std::size_t const Pole, scene_earthing const *Except ) {
    for( std::size_t k = 0; k < Earthings.size(); ++k ) {
        auto const &other { Earthings[ k ] };
        if( &other == Except || other.removed || other.file != File || other.data.start != "split" ) { continue; }
        if( Except != nullptr && earthing_line_of( other ) != earthing_line_of( *Except ) ) { continue; }
        // następna sekcja mogła jeszcze nie być składana - trasa liczona na miejscu
        auto const route { other.path.empty() ? earthing_route_of( other ) : other.path };
        if( false == route.empty() && route.front() == Pole ) { return k; }
    }
    return Earthings.size();
}

// ciężar izolatora 0301 z uchwytem i zawieszką (użytkownik 2026-11-16): 10,5 kg przy najlżejszym przewodzie, 11 kg przy najcięższym,
// pomiędzy liniowo wg masy przewodu; sam izolator 6,2 kg. Przewody wg karty 0301 (2026-11-29): AFL70 0,270 kg/m - AFL185 0,757 kg/m
double const kFeederHangerLight { 10.5 };
double const kFeederHangerHeavy { 11.0 };
double const kFeederLineLight { 0.270 };
double const kFeederLineHeavy { 0.757 };
double const kFeederInsulatorMass { 6.2 };

// miejsce liny na słupie przed Standing w sekcji Earthing (scenerii); false - Standing pierwszy albo nie w sekcji. Na zwisach bramek
// (i na nogach przy przewodzie wzmacniającym) - punkt uchwytu na dźwigarze, liczony po kolei od początku sekcji: każda bramka bierze
// skraj dźwigara po stronie liny z poprzedniego słupa (użytkownik 2026-11-17: przy bramkach obróconych naprzemiennie - zero raz po
// prawej, raz po lewej - oś poprzedniego zwisu leżała w połowie obu skrajów i lina szła zygzakiem). Na zwykłym słupie - oś słupa
bool
earthing_previous( scene_earthing const &Earthing, std::size_t const Standing, glm::dvec3 &Point ) {
    auto const &path { Earthing.path.empty() ? earthing_route_of( Earthing ) : Earthing.path };
    auto const found { std::ranges::find( path, Standing ) };
    if( found == path.end() || found == path.begin() ) { return false; }
    auto const *catalog { cantilevers() };
    auto const *line { earthing_line_of( Earthing ) };
    auto const feeder { line != nullptr && line->feeder };
    auto have { false };
    glm::dvec3 rope { 0.0 };
    for( auto item { path.begin() }; item != found; ++item ) {
        if( *item >= Suspensions.size() ) { have = false; continue; }
        auto const &data { Suspensions[ *item ].data };
        if( false == data.has_pole ) { have = false; continue; }
        if( auto const *pole { catalog != nullptr ? catalog->pole( data.pole_type ) : nullptr }; pole != nullptr && ( false == pole->drop.empty() || ( feeder && pole->gantry ) ) ) {
            double length { 0.0 };
            double at { 0.0 };
            glm::dvec3 spot;
            if( earthing_beam_spot( data, *pole, earthing_holder_of( Earthing, *item ).shift, have ? &rope : nullptr, length, at, spot ) ) {
                rope = spot;
                have = true;
                continue;
            }
        }
        rope = { data.pole[ 0 ], data.pole[ 1 ], data.pole[ 2 ] };
        have = true;
    }
    if( false == have ) { return false; }
    Point = rope;
    return true;
}

// największe odchylenie izolatora obrotowego przewodu wzmacniającego od pionu (75 stopni - przy 80 izolator wchodził w wysięgnik,
// użytkownik 2026-11-17; przy wypadkowej skierowanej w górę izolator kładzie się na tym kącie)
double const kFeederSwingMax { 75.0 * std::numbers::pi / 180.0 };

// słupy sąsiednie w sekcjach przewodu i sekcja, z której bierze się ustawienia uchwytu
using feeder_neighbours = std::vector<std::pair<std::size_t, scene_earthing const *>>;

// sąsiedzi słupa Standing na drodze Path sekcji Section
void
collect_feeder_neighbours( scene_earthing const &Section, std::vector<std::size_t> const &Path, std::size_t const Standing, feeder_neighbours &Neighbours ) {
    auto const found { std::ranges::find( Path, Standing ) };
    if( found == Path.end() ) { return; }
    auto const index { static_cast<std::size_t>( found - Path.begin() ) };
    for( auto const other : { index > 0 ? Path[ index - 1 ] : Suspensions.size(), index + 1 < Path.size() ? Path[ index + 1 ] : Suspensions.size() } ) {
        if( other >= Suspensions.size() || other == Standing ) { continue; }
        if( std::ranges::none_of( Neighbours, [ other ]( auto const &N ) { return N.first == other; } ) ) { Neighbours.emplace_back( other, &Section ); }
    }
}

// sąsiedzi z innych sekcji tego samego przewodu, które zaczynają się albo kończą na słupie Standing
void
collect_joined_neighbours( scene_earthing const &Earthing, catenary::earthing_line const *Line, std::size_t const Standing, feeder_neighbours &Neighbours ) {
    for( auto const &other : Earthings ) {
        if( &other == &Earthing || other.removed || other.file != Earthing.file || earthing_line_of( other ) != Line ) { continue; }
        auto const route { other.path.empty() ? earthing_route_of( other ) : other.path };
        if( route.empty() || ( route.front() != Standing && route.back() != Standing ) ) { continue; }
        collect_feeder_neighbours( other, route, Standing, Neighbours );
        if( Neighbours.size() >= 2 ) { return; }
    }
}

// uchwyt przewodu wzmacniającego na słupie, izolator nieodchylony
bool
plumb_feeder_place( scene_earthing const &Earthing, std::size_t const Standing, catenary::earthing_line const *Line, earthing_place &Place ) {
    glm::dvec3 previous;
    auto const before { earthing_previous( Earthing, Standing, previous ) };
    return earthing_place_of( Standing, earthing_holder_of( Earthing, Standing ), Place, Line, nullptr, before ? &previous : nullptr );
}

// siła, którą przęsła do sąsiadów ciągną zacisk; false - mniej niż dwa przęsła
bool
feeder_force( catenary::earthing_line const *Line, earthing_place const &Here, feeder_neighbours const &Neighbours, glm::dvec3 &Force ) {
    auto const horizontal { Line->tension * 10.0 };   // daN -> N
    auto const weight { Line->mass * 9.81 };          // N/m
    Force = glm::dvec3 { 0.0 };
    std::size_t used { 0 };
    for( auto const &[ pole, section ] : Neighbours ) {
        earthing_place there;
        if( false == plumb_feeder_place( *section, pole, Line, there ) ) { continue; }
        auto way { there.wire - Here.wire };
        auto const rise { way.y };
        way.y = 0.0;
        auto const span { glm::length( way ) };
        if( span < 0.5 ) { continue; }
        Force = Force + way * ( horizontal / span );
        Force.y += horizontal * rise / span - 0.5 * weight * span;
        ++used;
    }
    return used >= 2;
}

// kierunek osi izolatora od zaczepu do zacisku = kierunek siły, którą przewód ciągnie zacisk; nie dalej niż kFeederSwingMax od pionu
bool
feeder_swing( catenary::earthing_line const *Line, glm::dvec3 const &Force, glm::dvec3 &Pull ) {
    glm::dvec3 across { Force.x, 0.0, Force.z };
    auto const side { glm::length( across ) };
    if( side < 1e-6 ) { return false; }
    across = across * ( 1.0 / side );
    auto const blend { std::clamp( ( Line->mass - kFeederLineLight ) / ( kFeederLineHeavy - kFeederLineLight ), 0.0, 1.0 ) };
    auto const hanger { kFeederHangerLight + ( kFeederHangerHeavy - kFeederHangerLight ) * blend };
    auto const down { -Force.y + ( hanger - 0.5 * kFeederInsulatorMass ) * 9.81 };
    auto angle { down > 0.0 ? std::atan2( side, down ) : kFeederSwingMax };
    angle = std::min( angle, kFeederSwingMax );
    if( angle < 1e-4 ) { return false; }
    Pull = across * std::sin( angle ) - glm::dvec3 { 0.0, std::cos( angle ), 0.0 };
    return true;
}

// słup jest końcem drogi sekcji z kotwieniem
bool
feeder_anchored_at( scene_earthing const &Earthing, catenary::earthing_line const *Line, std::vector<std::size_t> const &Path, std::size_t const Standing ) {
    auto const anchoredend = [ Line ]( std::string const &Kind ) { return false == Kind.empty() && Line->chain( Kind ) != nullptr; };
    return ( Path.front() == Standing && anchoredend( Earthing.data.start ) ) || ( Path.back() == Standing && anchoredend( Earthing.data.end ) );
}

// przewód wzmacniający (zdjęcie użytkownika 2026-11-16, "tam jest największy efekt"): kierunek, w którym przewód odciąga izolator
// obrotowy 0301 na słupie Standing sekcji Earthing - wypadkowa sił, którymi przęsła do obu sąsiednich słupów ciągną zacisk: naciąg
// poziomy (tension przewodu) w stronę sąsiada plus składowa pionowa z paraboli przęsła (H*h/a - w*a/2, h - różnica wysokości, a - długość
// w planie). Na prostej przy równych przęsłach izolator wisi pionowo, na łuku odchyla się do środka łuku, przy różnych wysokościach
// sąsiadów - wzdłuż toru. Punkty sąsiadów i zacisku - nieodchylone (różnica o długość izolatora na przęśle kilkudziesięciu metrów
// jest pomijalna, a liczenie zostaje jednoznaczne: ten sam wynik przy stawianiu uchwytów i rysowaniu przewodu). Ciężar izolatora
// z uchwytem i zawieszką (użytkownik 2026-11-16: izolator 6,2 kg, uchwyt 1,3 kg, zawieszka 2,5-3,1 kg wg przewodu; razem 10,5 kg dla
// najlżejszego, 11 kg dla najcięższego przewodu, reszta pomiędzy) - izolator jak pręt na przegubie: jego ciężar w połowie długości
// (pół ciężaru na końcu), uchwyt i zawieszka na końcu; dokłada się do pionowej siły przewodu i prostuje izolator. Koniec sekcji z kotwieniem - bez (łańcuch zamiast uchwytu); koniec "na wysięgniku" - drugi
// sąsiad z sekcji tego samego przewodu, która zaczyna się albo kończy na tym słupie; bez niego izolator wisi pionowo (sam naciąg
// położyłby go poziomo - koniec przewodu na izolatorze obrotowym w terenie nie występuje)
bool
earthing_feeder_pull( scene_earthing const &Earthing, std::size_t const Standing, glm::dvec3 &Pull ) {
    auto const *line { earthing_line_of( Earthing ) };
    if( line == nullptr || false == line->feeder || line->tension <= 0.0 || line->insulator.empty() ) { return false; }
    auto const &own { Earthing.path.empty() ? earthing_route_of( Earthing ) : Earthing.path };
    if( own.size() < 2 || feeder_anchored_at( Earthing, line, own, Standing ) ) { return false; }
    feeder_neighbours neighbours;
    collect_feeder_neighbours( Earthing, own, Standing, neighbours );
    if( neighbours.size() < 2 ) { collect_joined_neighbours( Earthing, line, Standing, neighbours ); }
    if( neighbours.size() < 2 ) { return false; }
    earthing_place here;
    if( false == plumb_feeder_place( Earthing, Standing, line, here ) ) { return false; }
    glm::dvec3 force;
    return feeder_force( line, here, neighbours, force ) && feeder_swing( line, force, Pull );
}

// uchwyt na słupie Standing sekcji Earthing: ustawienia z sekcji, jej przewód, izolator przewodu wzmacniającego odciągnięty przez przęsła,
// na bramce skraj dźwigara wg poprzedniego słupu sekcji
double constexpr kLpnJumperReach { 0.40 };   // m - mostek na odporowym LPN odchodzi od kabla tyle przed i za poprzecznikiem (na oko, ze zrzutu)

// osie pivota (wierszami jak w t3d) -> obrót części (wierszami, kolumny to osie części)
void
lpn_pivot_rotation( catenary::lpn_model::pivot const &Pivot, double *Rotation ) {
    for( int row = 0; row < 3; ++row ) {
        for( int column = 0; column < 3; ++column ) { Rotation[ row * 3 + column ] = Pivot.axes[ column * 3 + row ]; }
    }
}

// pivot mocowania z boku słupa (lpn-vw-p-n-01/02, użytkownik 2026-11-29 "boczne mocowanie"): oś X pivota (kierunek do słupa) nie wzdłuż X
// poprzecznika (kabli), tylko w poprzek toru
bool
lpn_side_pivot( catenary::lpn_model::pivot const &Pivot ) {
    return std::abs( Pivot.axes[ 0 ] ) < 0.5;
}

// boczny pivot w zerze poprzecznika (lpn-hw-o-n-01, użytkownik 2026-11-29 18:48): mocowanie domyślne w zerze też jest od boku - zamiast
// CXXX / CXXX-59 na czole słupa stoi boczne w tym pivocie, a zero poprzecznika siada na bocznej ścianie, w osi słupa wzdłuż kabli
bool
lpn_zero_on_side( catenary::lpn_model const &Model ) {
    return Model.swing && std::ranges::any_of( Model.mounts, []( catenary::lpn_model::pivot const &Pivot ) {
        return lpn_side_pivot( Pivot ) && std::hypot( Pivot.position[ 0 ], Pivot.position[ 1 ], Pivot.position[ 2 ] ) < 1e-3; } );
}

// mocowania poprzecznika LPN na słupie (użytkownik 2026-11-29): prosty - jedno CXXX-59 (rozstawione uchwyty) w zerze modelu; wychylny -
// pojedyncze CXXX w zerze i w każdym pivocie mount_N (obrót z pivota). CXXX wg grubości słupa wzdłuż kabli (Thick); brak pasującego -
// poprzecznik bez mocowań, uwaga w Note. Pivot z boku słupa: CXXX najbliższe głębokości słupa na wysokości pivota
void
lpn_pole_mounts( catenary::lpn_model const &Model, catenary::cantilever_pole const &Pole, catenary::cantilever_placement const &Lpn, double const Thick, earthing_place &Place ) {
    auto const *catalog { cantilevers() };
    catenary::cantilever_placement placement { Lpn };
    placement.role = "lpn_mount";
    if( false == lpn_zero_on_side( Model ) ) {
        auto const *mount { catalog->lpn_mount_for( Thick, false == Model.swing ) };
        if( mount == nullptr ) {
            Place.note = std::format( "no LPN mount{} for a pole {} mm thick", Model.swing ? "" : " with spread holders", static_cast<int>( Thick * 1000.0 + 0.5 ) );
            return;
        }
        placement.part = mount->name;
        placement.model = mount->model;
        Place.parts.push_back( placement );
    }
    if( false == Model.swing ) { return; }
    for( auto const &pivot : Model.mounts ) {
        auto at { placement };
        for( int axis = 0; axis < 3; ++axis ) { at.position[ axis ] = Lpn.position[ axis ] + pivot.position[ axis ]; }
        lpn_pivot_rotation( pivot, at.rotation.data() );
        // boczne: CXXX wg głębokości słupa na wysokości pivota (poprzecznik już przesunięty w bok - lpn_side_shift), czołowe - wg grubości
        auto const *mount { lpn_side_pivot( pivot )
            ? catalog->lpn_mount_nearest( Pole.depth( at.position[ 2 ] ), false )
            : catalog->lpn_mount_for( Thick, false ) };
        if( mount == nullptr ) { continue; }
        at.part = mount->name;
        at.model = mount->model;
        Place.parts.push_back( at );
    }
}

// poprzecznik z bocznym mocowaniem (użytkownik 2026-11-29 18:44): cały poprzecznik przesunięty w bok, wzdłuż osi X pierwszego bocznego
// pivota, tak żeby pivot siadł na bocznej ścianie słupa (pół głębokości słupa na jego wysokości od osi); błędy do 5 cm pomijalne,
// większe przesunięcie - uwaga w logu. Lpn - poprzecznik w układzie słupa (zero na ścianie, oś słupa pół grubości w +X)
double constexpr kLpnSideShiftNote { 0.05 };
void
lpn_side_shift( catenary::lpn_model const &Model, catenary::cantilever_pole const &Pole, catenary::cantilever_placement &Lpn, earthing_place &Place ) {
    if( false == Model.swing ) { return; }
    auto const found { std::ranges::find_if( Model.mounts, lpn_side_pivot ) };
    if( found == Model.mounts.end() ) { return; }
    auto const &pivot { *found };
    auto const depth { Pole.depth( Lpn.position[ 2 ] + pivot.position[ 2 ] ) };
    std::array const into { pivot.axes[ 0 ], pivot.axes[ 1 ] };
    // odległość pivota od osi słupa wzdłuż jego osi X (ujemna - przed słupem) i ile brakuje do ściany
    // pivot w układzie słupa (oś słupa w zerze): Lpn - zero poprzecznika na czole (-pół grubości) albo w osi (zero od boku)
    auto const along { ( Lpn.position[ 0 ] + pivot.position[ 0 ] ) * into[ 0 ] + ( Lpn.position[ 1 ] + pivot.position[ 1 ] ) * into[ 1 ] };
    auto const move { -0.5 * depth - along };
    Lpn.position[ 0 ] += move * into[ 0 ];
    Lpn.position[ 1 ] += move * into[ 1 ];
    if( std::abs( move ) > kLpnSideShiftNote ) {
        Place.note = std::format( "LPN {} moved {} mm sideways to its side mount", Model.name, static_cast<int>( std::abs( move ) * 1000.0 + 0.5 ) );
    }
}

// LPN na bramce (użytkownik 2026-11-29): tylko proste, na mocowaniu 4870-lpn, które stoi w zerze poprzecznika; punkt "mount" mocowania
// na górze dźwigara (zero zwisu + gantry_top przewodu, jak uchwyt 6840; na nodze - plus wysokość bramki), w miejscu wzdłuż dźwigara jak
// uchwyty uszynienia (shift, domyślnie 1 m od skraju bliższego poprzedniemu słupowi). Y poprzecznika wzdłuż dźwigara, X w poprzek
// niego w stronę trasy sekcji. Way - kierunek trasy (scenerii, poziomy, jednostkowy)
bool
lpn_gantry_place( scene_earthing const &Earthing, std::size_t const Standing, catenary::cantilever_pole const &Pole, catenary::lpn_model const &Model,
                  glm::dvec3 const &Way, earthing_place &Place, catenary::earthing_line const &Line ) {
    auto const *catalog { cantilevers() };
    auto const &data { Suspensions[ Standing ].data };
    if( Model.swing ) { Place.problem = "a swinging LPN (" + Model.name + ") doesn't go on a gantry, only straight ones"; return false; }
    if( Model.terminal ) { Place.problem = "a terminal LPN (" + Model.name + ") goes only on a pole, in its axis"; return false; }
    auto const *mount { catalog->lpn_gantry_mount() };
    if( mount == nullptr ) { Place.problem = "no LPN gantry mount (4870-lpn) in the data"; return false; }
    glm::dvec3 previous;
    auto const before { earthing_previous( Earthing, Standing, previous ) };
    double length { 0.0 };
    double at { 0.0 };
    glm::dvec3 spot;
    glm::dvec3 from;
    glm::dvec3 to;
    if( false == earthing_beam_spot( data, Pole, earthing_holder_of( Earthing, Standing ).shift, before ? &previous : nullptr, length, at, spot )
     || false == earthing_beam_ends( data, Pole, from, to ) ) {
        Place.problem = "no gantry beam over the pole";
        return false;
    }
    glm::dvec3 across { -( to.z - from.z ), 0.0, to.x - from.x };
    across = glm::normalize( across );
    if( glm::dot( across, Way ) < 0.0 ) { across = -across; }
    auto height { Line.gantry_top };
    if( Pole.gantry ) {
        auto const *gantry { gantry_at_mast( data.pole_type, data.pole.data() ) };
        height += ( gantry != nullptr && gantry->high ? Pole.mast_high : Pole.mast_low );
    }
    // "away" uchwytu: na drugą stronę dźwigara (obrót o 180 stopni razem z 4870-lpn)
    Place.heading = std::atan2( across.z, -across.x ) + ( earthing_holder_of( Earthing, Standing ).away ? std::numbers::pi : 0.0 );
    Place.origin = { spot.x, data.pole[ 1 ], spot.z };
    catenary::cantilever_placement placement;
    placement.role = "lpn";
    placement.part = Model.name;
    placement.position[ 0 ] = -mount->beam[ 0 ];
    placement.position[ 1 ] = -mount->beam[ 1 ];
    placement.position[ 2 ] = height - mount->beam[ 2 ];
    Place.parts.push_back( placement );
    auto holder { placement };
    holder.role = "lpn_mount";
    holder.part = mount->name;
    holder.model = mount->model;
    Place.parts.push_back( holder );
    return true;
}

// strona poprzecznika LPN na słupie (użytkownik 2026-11-29 19:02): wysięgowe (wychylne, ramię w -Y modelu) domyślnie od toru - ramię
// po stronie słupa dalszej od toru (od punktu "at" wpisu do słupa); proste jak dotąd (X wzdłuż trasy sekcji). "away" uchwytu przekłada
// poprzecznik na drugą stronę: obrót o 180 stopni wokół osi słupa (zero na przeciwnej ścianie, mocowania razem z nim)
double
lpn_heading( catenary::suspension const &Data, catenary::lpn_model const &Model, glm::dvec3 const &Way, bool const Away ) {
    auto heading { std::atan2( Way.z, -Way.x ) };
    if( Model.swing && Data.has_at ) {
        glm::dvec3 const fromtrack { Data.pole[ 0 ] - Data.at[ 0 ], 0.0, Data.pole[ 2 ] - Data.at[ 2 ] };
        auto const arm { earthing_to_scene( glm::dvec3 { 0.0, -1.0, 0.0 }, glm::dvec3 { 0.0 }, heading ) };
        if( glm::dot( arm, fromtrack ) < 0.0 ) { heading += std::numbers::pi; }
    }
    if( Away ) { heading += std::numbers::pi; }
    return heading;
}
// miejsce słupa na trasie sekcji kabli LPN
struct lpn_route {
    bool first { false };           // pierwszy słup sekcji
    bool last { false };
    glm::dvec3 way { 0.0 };         // wzdłuż trasy, od poprzedniego słupa do następnego, w planie
};

glm::dvec3
pole_point( std::size_t const Index ) {
    auto const &data { Suspensions[ Index ].data };
    return { data.pole[ 0 ], data.pole[ 1 ], data.pole[ 2 ] };
}

// false - słupa nie ma na trasie (powód w Place)
bool
lpn_route_at( scene_earthing const &Earthing, std::size_t const Standing, lpn_route &Route, earthing_place &Place ) {
    auto const &path { Earthing.path.empty() ? earthing_route_of( Earthing ) : Earthing.path };
    auto const found { std::ranges::find( path, Standing ) };
    if( found == path.end() || path.size() < 2 ) { Place.problem = "not on the section"; return false; }
    Route.first = found == path.begin();
    Route.last = found + 1 == path.end();
    auto way { pole_point( Route.first ? *found : *( found - 1 ) ) - pole_point( Route.last ? *found : *( found + 1 ) ) };
    way = -way;
    way.y = 0.0;
    if( glm::length( way ) < 0.1 ) { Place.problem = "no direction"; return false; }
    Route.way = glm::normalize( way );
    return true;
}

// LPN na ścianie słupa Standing, z mocowaniami
void
put_lpn_on_pole( std::size_t const Standing, catenary::cantilever_pole const &Pole, catenary::lpn_model const &Model, catenary::earthing_holder const &Holder, glm::dvec3 const &Way, earthing_place &Place ) {
    // układ słupa jak w earthing_to_scene: X lokalny -> scena ( -cos, 0, sin ) obrotu; obrót tak, by X modelu szedł wzdłuż trasy
    Place.heading = lpn_heading( Suspensions[ Standing ].data, Model, Way, Holder.away );
    Place.origin = pole_point( Standing );
    catenary::cantilever_placement placement;
    placement.role = "lpn";
    placement.part = Model.name;
    placement.position[ 2 ] = Pole.top + Holder.raise;
    // zero modelu na ścianie słupa, jak kotwienia (użytkownik 2026-11-28: nie w osi) - pół grubości słupa wzdłuż toru przed oś, model
    // ciągnie się w +X przez słup; słup bez szerokości w danych - głębokość na tej wysokości
    auto const thick { Pole.width > 0.0 ? Pole.width : Pole.depth( placement.position[ 2 ] ) };
    // mocowanie domyślne od boku (zero na bocznej ścianie) i krańcowy kk (jeden model w osi słupa): zero w osi słupa wzdłuż kabli
    placement.position[ 0 ] = ( lpn_zero_on_side( Model ) || Model.terminal ) ? 0.0 : -0.5 * thick;
    lpn_side_shift( Model, Pole, placement, Place );
    Place.parts.push_back( placement );
    if( false == Model.terminal ) { lpn_pole_mounts( Model, Pole, placement, thick, Place ); }
}

// punkty kabli na postawionym LPN
void
set_lpn_cables( catenary::lpn_model const &Model, lpn_route const &Route, earthing_place &Place ) {
    auto const &lpn { Place.parts.front() };
    auto const point = [ &Model, &Place, &lpn ]( std::size_t const Wire ) {
        auto const &w { Model.wires[ Wire ] };
        return earthing_to_scene( glm::dvec3 { lpn.position[ 0 ] + w[ 0 ], lpn.position[ 1 ] + w[ 1 ], lpn.position[ 2 ] + w[ 2 ] }, Place.origin, Place.heading );
    };
    auto const cables { Model.cables() };
    Place.behind.clear();
    Place.ahead.clear();
    Place.jumper.clear();
    // krańcowy kk: punkty 1..n od strony poprzedniego słupa (-X), n+1..2n od następnego; na początku sekcji kable LPN wychodzą od
    // strony +X, na końcu wchodzą od -X (druga strona - pod SN); w środku sekcji przechodzą z jednej strony na drugą, bez mostka
    // odporowy (zrzut użytkownika 2026-11-29 19:05): oba przęsła w izolatorze N, mostek z kabla przed poprzecznikiem przez izolator
    // N + n i z powrotem na kabel za nim
    Place.strain = Model.strain && false == ( Route.first || Route.last ) && false == Model.terminal;
    for( std::size_t c = 0; c < cables; ++c ) {
        Place.behind.push_back( point( Model.terminal && Route.first ? c + cables : c ) );
        Place.ahead.push_back( point( Model.terminal && false == Route.last ? c + cables : c ) );
        if( Place.strain ) { Place.jumper.push_back( point( c + cables ) ); }
    }
    Place.wire = glm::dvec3 { 0.0 };
    for( auto const &w : Place.behind ) { Place.wire = Place.wire + w / static_cast<double>( cables ); }
}


// LPN na słupie Standing sekcji Earthing (użytkownik 2026-11-28): model zerem na czubku słupa, na jego ścianie (plus regulacja "raise"),
// X wzdłuż trasy sekcji (od poprzedniego słupa do następnego), Z w górę. Na końcach sekcji domyślnie model odporowy - kabel kończy się
// w punktach 1..n; w środku przelotowy (kabel przez punkt N) albo odporowy (N od strony poprzedniego słupa, N + n - następnego).
// Mocowania (2026-11-29): na słupie CXXX / CXXX-59 wg grubości słupa, na bramce 4870-lpn (lpn_pole_mounts, lpn_gantry_place)
bool
lpn_place_at( scene_earthing const &Earthing, std::size_t const Standing, earthing_place &Place, catenary::earthing_line const &Line ) {
    auto const *catalog { cantilevers() };
    if( catalog == nullptr || Standing >= Suspensions.size() ) { Place.problem = "no pole"; return false; }
    auto const &data { Suspensions[ Standing ].data };
    catenary::cantilever_pole liftedpole;
    auto const *pole { data.has_pole ? entry_pole( *catalog, data.pole_type, data.pole_lift, liftedpole ) : nullptr };
    if( pole == nullptr ) { Place.problem = "no pole"; return false; }
    auto const ongantry { false == pole->drop.empty() || pole->gantry };
    if( false == ongantry && pole->top <= 0.0 ) { Place.problem = "pole " + data.pole_type + " has no top in the data"; return false; }
    lpn_route route;
    if( false == lpn_route_at( Earthing, Standing, route, Place ) ) { return false; }
    auto const holder { earthing_holder_of( Earthing, Standing ) };
    auto const &usual { route.first || route.last ? Line.lpn_strain : Line.lpn_through };
    auto const &name { holder.lpn_model.empty() ? usual : holder.lpn_model };
    auto const *model { catalog->lpn_model( name ) };
    if( model == nullptr ) { Place.problem = "no LPN \"" + name + "\" in the data"; return false; }
    Place.model = model->model;
    Place.parts.clear();
    if( ongantry ) {
        if( false == lpn_gantry_place( Earthing, Standing, *pole, *model, route.way, Place, Line ) ) { return false; }
    }
    else { put_lpn_on_pole( Standing, *pole, *model, holder, route.way, Place ); }
    set_lpn_cables( *model, route, Place );
    Place.arm_skin = "lpn";
    Place.arm_skin_default = "lpn_used";
    return true;
}

bool
earthing_place_held( scene_earthing const &Earthing, std::size_t const Standing, earthing_place &Place ) {
    glm::dvec3 pull;
    glm::dvec3 previous;
    auto const pulled { earthing_feeder_pull( Earthing, Standing, pull ) };
    auto const before { earthing_previous( Earthing, Standing, previous ) };
    return earthing_place_of( Standing, earthing_holder_of( Earthing, Standing ), Place, earthing_line_of( Earthing ), pulled ? &pull : nullptr, before ? &previous : nullptr );
}

// słup bez uchwytu ("bare", użytkownik 2026-11-30): bez części, lina w tym miejscu na przęśle od uchwytu poprzedniego słupu z uchwytem
// do następnego (ten sam zwis co earthing_rope_piece), przyłącze 13-0885 z liny do ściany słupu na wysokości liny
bool
earthing_place_bare( scene_earthing const &Earthing, std::size_t const At, earthing_place &Place ) {
    auto const &path { Earthing.path };
    auto const held = [ & ]( std::size_t const K ) { return false == earthing_holder_of( Earthing, path[ K ] ).bare; };
    auto before { At };
    while( before > 0 && ( before == At || false == held( before ) ) ) { --before; }
    auto after { At };
    while( after + 1 < path.size() && ( after == At || false == held( after ) ) ) { ++after; }
    earthing_place first;
    earthing_place last;
    if( false == earthing_place_held( Earthing, path[ At ], Place ) || false == earthing_place_held( Earthing, path[ before ], first )
     || false == earthing_place_held( Earthing, path[ after ], last ) ) { return false; }
    double reach { 0.0 };
    double whole { 0.0 };
    for( auto k { before }; k < after; ++k ) {
        auto const piece { earthing_plan_distance( path[ k ], path[ k + 1 ] ) };
        whole += piece;
        if( k < At ) { reach += piece; }
    }
    auto const t { whole > 1e-6 ? reach / whole : 0.5 };
    auto const *line { earthing_line_of( Earthing ) };
    auto const length { glm::length( last.wire - first.wire ) };
    auto const sag { line != nullptr ? line->sag( length ) : 0.01 * length };
    Place.parts.clear();
    Place.wire = first.wire + ( last.wire - first.wire ) * t - glm::dvec3 { 0.0, sag * 4.0 * t * ( 1.0 - t ), 0.0 };
    glm::dvec3 const axis { Place.origin.x, Place.wire.y, Place.origin.z };
    auto toward { Place.wire - axis };
    toward.y = 0.0;
    auto const *pole { cantilevers() != nullptr ? cantilevers()->pole( Suspensions[ path[ At ] ].data.pole_type ) : nullptr };
    double thick { 0.20 };
    if( pole != nullptr ) { thick = pole->width > 0.0 ? pole->width : pole->depth( Place.wire.y - Place.origin.y ); }
    Place.lug = glm::length( toward ) > 1e-3 ? axis + glm::normalize( toward ) * ( 0.5 * thick ) : axis;
    Place.has_lug = true;
    return true;
}

bool
earthing_place_at( scene_earthing const &Earthing, std::size_t const Standing, earthing_place &Place ) {
    if( auto const *line { earthing_line_of( Earthing ) }; line != nullptr && line->lpn ) { return lpn_place_at( Earthing, Standing, Place, *line ); }
    // słup bez uchwytu w środku sekcji; na końcach sekcji zawsze uchwyt
    if( auto const found { std::ranges::find( Earthing.path, Standing ) };
        found != Earthing.path.end() && found != Earthing.path.begin() && found + 1 != Earthing.path.end() && earthing_holder_of( Earthing, Standing ).bare ) {
        return earthing_place_bare( Earthing, static_cast<std::size_t>( found - Earthing.path.begin() ), Place );
    }
    return earthing_place_held( Earthing, Standing, Place );
}

// przęsła łańcuchów pliku: (łańcuch, przęsło, słup na początku, słup na końcu) - słupy jako wpisy stawiające słup
template <typename Visit>
void
earthing_chain_spans( std::string const &File, Visit const &Each ) {
    for( std::size_t c = 0; c < Chains.size(); ++c ) {
        auto const &chain { Chains[ c ] };
        if( chain.removed || chain.file != File ) { continue; }
        auto const offset { chain.data.anchor_start.empty() ? 0u : 1u };
        auto const &names { chain.data.suspensions };
        for( std::size_t k = 0; k + 1 < names.size(); ++k ) {
            auto const a { earthing_pole( suspension_named( File, names[ k ] ) ) };
            auto const b { earthing_pole( suspension_named( File, names[ k + 1 ] ) ) };
            if( a >= Suspensions.size() || b >= Suspensions.size() || a == b ) { continue; }
            if( Each( c, k + offset, a, b ) ) { return; }
        }
    }
}

// odcinki ręcznej listy słupów, których nie łączy przęsło łańcucha (przez bramki, między łańcuchami): linę rysuje pierwsze przęsło
// łańcucha przy słupie k (albo, gdy go nie ma, przy słupie k+1)
void
earthing_loose_pieces( scene_earthing &Earthing ) {
    Earthing.loose.clear();
    if( Earthing.data.section() ) { return; }
    auto const &path { Earthing.path };
    for( std::size_t k = 0; k + 1 < path.size(); ++k ) {
        auto const p { path[ k ] };
        auto const q { path[ k + 1 ] };
        auto direct { false };
        earthing_chain_spans( Earthing.file, [ &direct, p, q ]( std::size_t, std::size_t, std::size_t const A, std::size_t const B ) {
            direct = ( A == p && B == q ) || ( A == q && B == p );
            return direct; } );
        if( direct ) { continue; }
        for( auto const pole : { p, q } ) {
            auto found { false };
            earthing_chain_spans( Earthing.file, [ &Earthing, &found, k, pole ]( std::size_t const C, std::size_t const S, std::size_t const A, std::size_t const B ) {
                if( A != pole && B != pole ) { return false; }
                Earthing.loose[ k ] = { C, S };
                found = true;
                return true; } );
            if( found ) { break; }
        }
    }
}

// sekcja tego samego przewodu, która kończy się albo zaczyna kotwieniem na słupie Standing - na styku sekcji jedno mocowanie na słupie,
// lina jednej wchodzi w nie z jednej strony, następnej wychodzi z drugiej (użytkownik 2026-11-22: przód taki sam jak tył, ta sama
// wysokość). Earthings.size(), gdy takiej nie ma
std::size_t
earthing_shared_anchor( scene_earthing const &Earthing, std::size_t const Standing ) {
    auto const *line { earthing_line_of( Earthing ) };
    for( std::size_t index = 0; index < Earthings.size(); ++index ) {
        auto const &other { Earthings[ index ] };
        if( &other == &Earthing || other.removed || other.file != Earthing.file || earthing_line_of( other ) != line ) { continue; }
        auto const route { other.path.empty() ? earthing_route_of( other ) : other.path };
        if( route.size() < 2 ) { continue; }
        auto const anchored = []( std::string_view const Kind ) { return Kind == "anchor" || Kind == "plain"; };
        if( ( route.front() == Standing && anchored( other.data.start ) ) || ( route.back() == Standing && anchored( other.data.end ) ) ) { return index; }
    }
    return Earthings.size();
}

// wstawia uchwyty uszynienia na słupach i części końców sekcji (albo usuwa, gdy uszynienie usunięte). zwraca liczbę wstawionych modeli

// oś toru pod podwieszeniem Standing: przewód jezdny idzie zygzakiem, więc średnia jego punktu z sąsiednimi w łańcuchu (waga 2:1:1) leży
// na osi prostego toru; bez sąsiadów - sam punkt przewodu (ZAŁOŻENIE, błąd do wielkości zygzaka)
glm::dvec3
track_axis_at( std::size_t const Standing ) {
    auto const &own { Suspensions[ Standing ] };
    glm::dvec3 const at { own.data.at[ 0 ], own.data.at[ 1 ], own.data.at[ 2 ] };
    for( auto const &chain : Chains ) {
        if( chain.removed || chain.file != own.file ) { continue; }
        auto const &names { chain.data.suspensions };
        auto const found { std::ranges::find( names, own.data.name ) };
        if( found == names.end() || names.size() < 3 ) { continue; }
        auto const k { static_cast<std::size_t>( found - names.begin() ) };
        auto const before { suspension_named( own.file, names[ k == 0 ? 1 : k - 1 ] ) };
        auto const after { suspension_named( own.file, names[ k + 1 < names.size() ? k + 1 : k - 1 ] ) };
        if( before >= Suspensions.size() || after >= Suspensions.size() || false == Suspensions[ before ].data.has_at || false == Suspensions[ after ].data.has_at ) { break; }
        auto const &a { Suspensions[ before ].data.at };
        auto const &b { Suspensions[ after ].data.at };
        // w planie: punkt na prostej sąsiadów najbliżej własnego, przesunięty o połowę odchyłki własnego punktu
        glm::dvec3 const pa { a[ 0 ], a[ 1 ], a[ 2 ] };
        glm::dvec3 const pb { b[ 0 ], b[ 1 ], b[ 2 ] };
        auto const chord { pb - pa };
        auto const t { glm::dot( chord, chord ) > 1e-6 ? glm::dot( at - pa, chord ) / glm::dot( chord, chord ) : 0.5 };
        auto const line { pa + chord * t };
        return ( line + at ) * 0.5;
    }
    return at;
}

// zwiernik na słupie końca sekcji uszynienia (karty 23-0891 / 0892, Jan 2026-12-05; modeli zwiernika 7360, wspornika 6810 i połączenia
// z szyną 6621 brak - bryły zastępcze): zwiernik na tylnej ścianie słupa, od strony przeciwnej do toru (Jan 2026-12-06; wcześniej od
// toru) 1,00 m pod liną (ZAŁOŻENIE), przewód 9845-7 z ostatniego punktu prowadzenia liny w zacisku końcowym 5180 do jego góry, z dołu końcówka 6160-7 i przewód po czole słupa w uchwytach 6830 co 1 m (najwyżej 7, karta) w ziemię
// (0,50 m pod główką szyny), pod ziemią do toku szyny (bliższego albo dalszego) i do szyjki szyny w końcówce 6161-7
struct earthing_limiter_input {
    scene_earthing &earthing;
    std::size_t standing;
    earthing_place const &place;
    glm::dvec3 rope_end;
    bool distant;
};
// linka z tulei zacisku na linie / przewodzie i z końcówek 6160 / 6161 wychodzi prosto tyle m, zanim zacznie się łuk (Jan 2026-12-06:
// łukowała się zaraz za zaciskiem, a jest sztywna; 0,15 było za dużo - 2-3 cm)
double constexpr kCordStraight { 0.03 };
double constexpr kLimiterBelow { 1.00 };
double constexpr kLimiterOut { 0.12 };
double constexpr kLimiterCable { 0.006 };
double constexpr kLimiterGround { -0.50 };
double constexpr kHalfGauge { 0.7175 };
int constexpr kLimiterClips { 7 };

catenary::cantilever_placement
earthing_part_in_scene( std::string_view const Part, glm::dvec3 const &At, std::array<glm::dvec3, 3> const &Axes, earthing_place const &Place ) {
    catenary::cantilever_placement placement;
    placement.role = "earthing_limiter";
    placement.part = Part;
    auto const at { earthing_to_pole( At, Place.origin, Place.heading ) };
    placement.position[ 0 ] = at.x; placement.position[ 1 ] = at.y; placement.position[ 2 ] = at.z;
    for( int column = 0; column < 3; ++column ) {
        auto const axis { earthing_to_pole( Axes[ column ], Place.origin, Place.heading, true ) };
        placement.rotation[ column ] = axis.x;
        placement.rotation[ 3 + column ] = axis.y;
        placement.rotation[ 6 + column ] = axis.z;
    }
    return placement;
}

// punkt Name modelu Part w układzie Blendera (x, y, z modelu); false bez modelu albo punktu
bool
fitting_point( std::string const &Part, std::string const &Name, glm::dvec3 &Point ) {
    auto const *catalog { cantilevers() };
    glm::dvec3 engine;
    if( catalog == nullptr || CatenaryFittings.point == nullptr || false == CatenaryFittings.point( catalog->models() + Part + ".t3d", Name, engine ) ) { return false; }
    Point = glm::dvec3 { -engine.x, engine.z, engine.y };
    return glm::length( Point ) > 1e-6;
}

// końcówka kablowa (6160 / 6161: oczko w zerze, tuleja wzdłuż +Y do "wire_start") przykręcona w At do ściany o normalnej Normal, kabel
// przychodzi z kierunku Cable; zwraca wejście kabla w tuleję
glm::dvec3
limiter_lug( std::string const &Part, glm::dvec3 const &At, glm::dvec3 const &Normal, glm::dvec3 const &Cable, earthing_place const &Place, std::vector<catenary::cantilever_placement> &Parts ) {
    auto const y { glm::normalize( Cable - Normal * glm::dot( Cable, Normal ) ) };
    std::array<glm::dvec3, 3> const axes { glm::cross( y, Normal ), y, Normal };
    Parts.push_back( earthing_part_in_scene( Part, At, axes, Place ) );
    glm::dvec3 start { 0.0, 0.0975, 0.01 };
    fitting_point( Part, "wire_start", start );
    return At + axes[ 0 ] * start.x + axes[ 1 ] * start.y + axes[ 2 ] * start.z;
}

void
earthing_limiter( earthing_limiter_input const &Input, std::vector<catenary::cantilever_placement> &Parts ) {
    auto const &place { Input.place };
    auto const &suspension { Suspensions[ Input.standing ] };
    auto const *pole { cantilevers()->pole( suspension.data.pole_type ) };
    if( pole == nullptr || false == suspension.data.has_at ) { return; }
    glm::dvec3 const up { 0.0, 1.0, 0.0 };
    auto const axis { track_axis_at( Input.standing ) };
    auto toward { axis - place.origin };
    toward.y = 0.0;
    auto const reach { glm::length( toward ) };
    if( reach < kHalfGauge + 0.5 ) { return; }
    toward = toward * ( 1.0 / reach );
    // osie słupa z jego kierunku (wzdłuż toru = X układu słupa), w poprzek - w stronę toru
    glm::dvec3 alongtrack { -std::cos( place.heading ), 0.0, std::sin( place.heading ) };
    glm::dvec3 totrack { std::sin( place.heading ), 0.0, std::cos( place.heading ) };
    if( glm::dot( totrack, toward ) < 0.0 ) { totrack = -totrack; }
    // Jan 2026-12-06: zwiernik na bocznej ścianie słupa, po przeciwnej stronie niż wchodzi lina uszynienia (lina z lewej - zwiernik
    // z prawej), przodem do toru
    auto const out { glm::dot( Input.rope_end - place.origin, alongtrack ) > 0.0 ? -alongtrack : alongtrack };
    auto const across = [ pole ]( double const Height ) { return pole->depth( Height ) > 0.0 ? pole->depth( Height ) : pole->width; };
    auto const along = [ pole ]( double const Height ) { return pole->width > 0.0 ? pole->width : pole->depth( Height ); };
    auto &solid { Input.earthing.limiters[ Input.standing ] };
    auto const height { Input.rope_end.y - place.origin.y - kLimiterBelow };
    auto const center { place.origin + out * ( 0.5 * along( height ) + kLimiterOut ) + up * height };
    // wspornik 6810 od bocznej ściany słupa i zwiernik 7360 (bryły)
    add_box( solid, place.origin + out * ( 0.5 * along( height ) + 0.5 * kLimiterOut ) + up * ( height + 0.10 ), out, kLimiterOut, 0.04 );
    add_box( solid, center, up, 0.20, 0.10 );
    // przyłącze od zacisku końcowego liny do góry zwiernika
    auto const top { center + up * 0.10 };
    add_tube( solid, std::vector<glm::dvec3> { Input.rope_end, Input.rope_end + ( top - Input.rope_end ) * 0.5 - up * 0.15, top }, kLimiterCable );
    // z dołu: końcówka 6160-7 na zacisku zwiernika, przewód w dół po ścianie słupa
    auto const bottom { center - up * 0.10 };
    auto const cable { limiter_lug( "6160-07", bottom, out * -1.0, up * -1.0, place, Parts ) };
    // uchwyty 6830 co 1 m od 0,5 m pod zwiernikiem w dół, nie niżej niż 0,3 m nad główką: zero modelu na tylnym rogu tej ściany (model
    // obejmuje róg, -Y od ściany, X wzdłuż niej - ułożenie, które Jan uznał na ścianie od toru), przewód w punkcie "wire"
    glm::dvec3 wire { -0.0128, -0.0734, 0.0 };
    fitting_point( "6830-01", "wire", wire );
    auto const &z { up };
    auto const x { glm::cross( z, out ) };
    auto const y { out * -1.0 };
    auto const corner = [ & ]( double const Height ) {
        return place.origin + out * ( 0.5 * along( Height ) ) - totrack * ( 0.5 * across( Height ) ) + up * Height; };
    auto const lane = [ & ]( double const Height ) { return corner( Height ) + x * wire.x + y * wire.y; };
    std::vector<glm::dvec3> path { cable, cable - up * kCordStraight, lane( height - 0.35 ) };
    for( int k = 0; k < kLimiterClips; ++k ) {
        auto const at { height - 0.5 - k * 1.0 };
        if( at < 0.3 ) { break; }
        Parts.push_back( earthing_part_in_scene( "6830-01", corner( at ), { x, y, z }, place ) );
    }
    path.push_back( lane( 0.0 ) );
    path.push_back( lane( kLimiterGround ) );
    // pod ziemią (pod słupem) do toku szyny i w górę do jej szyjki (od strony słupa)
    auto const rail { reach + ( Input.distant ? kHalfGauge : -kHalfGauge ) - 0.04 };
    auto const web { place.origin + toward * rail + up * -0.09 };
    path.push_back( place.origin + toward * ( rail - 0.30 ) + up * kLimiterGround );
    auto const lugtop { limiter_lug( "6161-07", web, toward * -1.0, up * -1.0, place, Parts ) };
    path.push_back( lugtop - up * 0.15 );
    path.push_back( lugtop );
    add_tube( solid, path, kLimiterCable );
    // połączenie z szyną 6621 (bryła): przy szyjce
    add_box( solid, web - toward * 0.01, toward, 0.02, 0.05 );
}
// an earthing section being assembled (assemble_earthing)
struct earthing_job {
    scene_earthing &earthing;
    catenary::cantilever_catalog const &catalog;
    catenary::earthing_line const *line;
    std::size_t last;       // miejsce ostatniego słupa na trasie
    std::string skin;       // osprzętu na słupie, który się właśnie składa
};

// tekstura części na słupie (Jan 2026-11-28): własna uchwytu na tym słupie, inaczej sekcji, inaczej osprzętu wysięgnika na tym
// słupie (uchwyt 6120 jak to, co na słupie wisi)
std::string
earthing_skin_at( scene_earthing const &Earthing, std::size_t const Standing ) {
    if( auto const own { earthing_holder_of( Earthing, Standing ).skin }; false == own.empty() ) { return fitting_skin( own ); }
    if( Earthing.data.skin.compare( 0, 19, "siec_trakcyjna/siec" ) == 0 ) { return fitting_skin( Earthing.data.skin ); }
    return Standing < Suspensions.size() ? fitting_skin( Suspensions[ Standing ].data.skin ) : fitting_default();
}

// części wysięgnika 6130 na swojej teksturze: nazwa pliku tekstury osprzętu z "siec" na początku zamienionym na nazwę z wpisu,
// dopisek zużycia zostaje (siec_trakcyjna/siec_used -> siec_trakcyjna/uszynienia_used); przy samej "siec" - wariant domyślny
std::string
earthing_part_skin( std::string const &Skin, std::string_view const Role, earthing_place const &Place ) {
    if( ( Role != "earthing_arm" && Role != "lpn" && Role != "lpn_mount" ) || Place.arm_skin.empty() ) { return Skin; }
    auto const slash { Skin.find_last_of( "/\\" ) };
    auto const folder { slash == std::string::npos ? std::string() : Skin.substr( 0, slash + 1 ) };
    auto const file { slash == std::string::npos ? Skin : Skin.substr( slash + 1 ) };
    if( file == "siec" && false == Place.arm_skin_default.empty() ) { return folder + Place.arm_skin_default; }
    return folder + Place.arm_skin + ( file.compare( 0, 4, "siec" ) == 0 ? file.substr( 4 ) : std::string() );
}

std::string
earthing_model( earthing_job const &Job, catenary::cantilever_placement const &Placement, earthing_place const &Place ) {
    if( false == Placement.model.empty() ) { return Placement.model; }
    return Placement.role == "lpn" ? Place.model : Job.catalog.models() + Placement.part;
}

void
put_earthing_parts( earthing_job const &Job, std::vector<catenary::cantilever_placement> const &Parts, earthing_place const &Place ) {
    auto &Earthing { Job.earthing };
    for( auto const &placement : Parts ) {
        if( placement.part.empty() ) { continue; }
        auto const part { catenary::cantilever_to_scene( placement, Place.heading ) };
        auto const entry {
            "node " + text_number( Earthing.data.range_max, 1 ) + " " + text_number( Earthing.data.range_min, 1 ) + " none model 0 0 0 0 "
            + earthing_model( Job, placement, Place ) + ".t3d " + earthing_part_skin( Job.skin, placement.role, Place )
            + " angles " + text_number( part.angles[ 0 ] ) + " " + text_number( part.angles[ 1 ] ) + " " + text_number( part.angles[ 2 ] ) + " endmodel" };
        glm::dvec3 const position { Place.origin.x + part.offset[ 0 ], Place.origin.y + part.offset[ 1 ], Place.origin.z + part.offset[ 2 ] };
        if( auto *model { part_model( entry, position ) }; model != nullptr ) {
            catenary_part_detach( model );
            part_rail_near( model, Earthing.file, position );
            Earthing.parts.push_back( model );
        }
    }
}

// na słupie Pole zaczyna się albo kończy inna sekcja tego samego przewodu
bool
feeder_goes_on( scene_earthing const &Earthing, catenary::earthing_line const *Line, std::size_t const Pole ) {
    return std::ranges::any_of( Earthings, [ &Earthing, Line, Pole ]( scene_earthing const &Other ) {
        if( &Other == &Earthing || Other.removed || Other.file != Earthing.file || earthing_line_of( Other ) != Line ) { return false; }
        auto const route { Other.path.empty() ? earthing_route_of( Other ) : Other.path };
        return false == route.empty() && ( route.front() == Pole || route.back() == Pole ); } );
}

// przewód wzmacniający nie może kończyć się na izolatorze 0301 bez kotwienia (użytkownik 2026-11-16: "niemożliwe") - koniec bez
// kotwienia 23-0419, na którym nie zaczyna się ani nie kończy inna sekcja tego przewodu, do logu (izolator tam wisi pionowo)
void
check_feeder_ends( earthing_job const &Job ) {
    auto const &Earthing { Job.earthing };
    auto const *line { Job.line };
    if( line == nullptr || false == line->feeder || Earthing.path.size() < 2 ) { return; }
    for( auto const end : { std::size_t { 0 }, Job.last } ) {
        if( auto const &kind { end == 0 ? Earthing.data.start : Earthing.data.end }; false == kind.empty() && line->chain( kind ) != nullptr ) { continue; }
        auto const pole { Earthing.path[ end ] };
        if( false == feeder_goes_on( Earthing, line, pole ) ) {
            WriteLog( ( "Catenary: feeder \"" + Earthing.data.name + "\" ends at \"" + Suspensions[ pole ].data.name + "\" without an anchoring (23-0419) - a feeder can't end on an insulator 0301" ).c_str() );
        }
    }
}

// ściana słupa końcowego od strony przęsła w układzie słupa (x od ściany na zewnątrz, z w górę) i mocowanie na niej
struct earthing_wall {
    glm::dvec3 ex { 0.0 };
    glm::dvec3 ey { 0.0 };
    glm::dvec3 ez { 0.0, 0.0, 1.0 };
    glm::dvec3 face { 0.0 };
    double thick { 0.0 };
};

double
pole_thickness( catenary::cantilever_pole const *Pole, double const Height ) {
    if( Pole == nullptr ) { return 0.20; }
    return Pole->width > 0.0 ? Pole->width : Pole->depth( Height );
}

// jeden uchwyt pary mocowania: w At od ściany, osie modelu w układzie ściany
catenary::cantilever_placement
earthing_bracket( earthing_wall const &Wall, std::string_view const Part, glm::dvec3 const &At, std::array<glm::dvec3, 3> const &Axes ) {
    auto const in_pole = [ &Wall ]( glm::dvec3 const &V ) { return Wall.ex * V.x + Wall.ey * V.y + Wall.ez * V.z; };
    catenary::cantilever_placement placement;
    placement.role = "earthing_end";
    placement.part = Part;
    store_point( Wall.face + Wall.ex * At.x + Wall.ey * At.y + Wall.ez * At.z, placement.position );
    for( std::size_t column = 0; column < 3; ++column ) {
        auto const axis { in_pole( Axes[ column ] ) };
        for( std::size_t row = 0; row < 3; ++row ) { placement.rotation[ row * 3 + column ] = axis_of( axis, static_cast<int>( row ) ); }
    }
    return placement;
}

void
earthing_brackets( earthing_wall const &Wall, catenary::tensioner_device const &Device, catenary::tensioner_brackets const &Set, std::vector<catenary::cantilever_placement> &Parts ) {
    auto const add = [ &Wall, &Parts ]( std::string const &Part, glm::dvec3 const &At, std::array<glm::dvec3, 3> const &Axes ) {
        if( false == Part.empty() && Part != "-" ) { Parts.push_back( earthing_bracket( Wall, Part, At, Axes ) ); }
    };
    auto const top { Device.pivot.top + Set.hole_drop };
    auto const bottom { -Device.pivot.bottom - Set.hole_drop };
    add( Set.top_front, { 0.0, 0.0, top }, { { { -1.0, 0.0, 0.0 }, { 0.0, -1.0, 0.0 }, { 0.0, 0.0, 1.0 } } } );
    add( Set.bottom_front, { 0.0, 0.0, bottom }, { { { -1.0, 0.0, 0.0 }, { 0.0, 1.0, 0.0 }, { 0.0, 0.0, -1.0 } } } );
    add( Set.top_back, { -Wall.thick, 0.0, top }, { { { 1.0, 0.0, 0.0 }, { 0.0, 1.0, 0.0 }, { 0.0, 0.0, 1.0 } } } );
    add( Set.bottom_back, { -Wall.thick, 0.0, bottom }, { { { 1.0, 0.0, 0.0 }, { 0.0, -1.0, 0.0 }, { 0.0, 0.0, -1.0 } } } );
}

// przegub 4430 w parze uchwytów kotwienia stałego sieci na ścianie słupa od strony przęsła, w osi słupa,
// na wysokości liny (układ uchwytów jak w catenary_tensioner: x od ściany na zewnątrz, z w górę); zwraca przegub w scenerii
glm::dvec3
earthing_wall_pivot( earthing_job const &Job, std::size_t const Standing, earthing_place const &Place, glm::dvec3 const &Way, std::vector<catenary::cantilever_placement> &Parts ) {
    auto const &Earthing { Job.earthing };
    auto const &poletype { Suspensions[ Standing ].data.pole_type };
    auto const *pole { Job.catalog.pole( poletype ) };
    auto const towardpole { earthing_to_pole( Way, Place.origin, Place.heading, true ) };
    earthing_wall wall;
    wall.ex = { towardpole.x >= 0.0 ? 1.0 : -1.0, 0.0, 0.0 };
    wall.ey = glm::cross( wall.ez, wall.ex );
    auto height { earthing_to_pole( Place.wire, Place.origin, Place.heading ).z };
    // styk z sekcją, która kotwi na tym samym słupie: jedno mocowanie - stawia je sekcja o niższym numerze, druga
    // wpina się z drugiej strony (tył mocowania jak przód) na tej samej wysokości
    auto const partner { earthing_shared_anchor( Earthing, Standing ) };
    auto const shared { partner < Earthings.size() && partner < static_cast<std::size_t>( &Earthing - Earthings.data() ) };
    if( earthing_place theirs; shared && earthing_place_at( Earthings[ partner ], Standing, theirs ) ) { height = earthing_to_pole( theirs.wire, Place.origin, Place.heading ).z; }
    wall.thick = pole_thickness( pole, height );
    wall.face = wall.ex * ( 0.5 * wall.thick ) + wall.ez * height;
    auto const *devices { tensioners() };
    auto const *device { devices != nullptr && false == Job.line->brackets.empty() ? devices->device( Job.line->brackets ) : nullptr };
    auto const *set { device != nullptr ? device->brackets_for( poletype ) : nullptr };
    auto pivot { wall.face };
    if( set != nullptr ) {
        if( false == shared ) { earthing_brackets( wall, *device, *set, Parts ); }
        pivot = wall.face + wall.ex * set->hole_out;
    }
    else {
        WriteLog( ( "Catenary: earthing \"" + Earthing.data.name + "\": no brackets for the anchoring on pole " + poletype ).c_str() );
    }
    return earthing_to_scene( pivot, Place.origin, Place.heading );
}

// zwiernik na słupie końcowym Standing z kotwieniem, którego łańcuch kończy się w End
void
put_earthing_limiter( earthing_job const &Job, std::size_t const Standing, earthing_place const &Place, glm::dvec3 const &End ) {
    auto &Earthing { Job.earthing };
    auto const limiter { earthing_holder_of( Earthing, Standing ).limiter };
    if( limiter == 0 ) { return; }
    std::vector<catenary::cantilever_placement> fittings;
    // przewód do zwiernika z ostatniego punktu prowadzenia liny w zacisku 5180 (Jan 2026-12-06: wychodził z pierwszego -
    // z końca łańcucha części); bez prowadzenia - koniec łańcucha
    auto from { End };
    if( auto const tails { Earthing.tails.find( Standing ) }; tails != Earthing.tails.end() && false == tails->second.empty() && false == tails->second.back().empty() ) {
        from = tails->second.back().back();
    }
    earthing_limiter( earthing_limiter_input { Earthing, Standing, Place, from, limiter == 2 }, fittings );
    put_earthing_parts( Job, fittings, Place );
}

// koniec sekcji z kotwieniem na K-tym słupie trasy: zamiast uchwytu łańcuch od słupa w stronę sąsiedniego słupu sekcji;
// false - nie ma go tam (albo się nie da), zostaje uchwyt
bool
anchor_earthing_end( earthing_job const &Job, std::size_t const K, earthing_place const &Place ) {
    auto &Earthing { Job.earthing };
    if( Earthing.path.size() < 2 || ( K != 0 && K != Job.last ) || Job.line == nullptr ) { return false; }
    auto const &kind { K == 0 ? Earthing.data.start : Earthing.data.end };
    auto const *links { kind == "anchor" || kind == "plain" ? Job.line->chain( kind ) : nullptr };
    if( links == nullptr ) { return false; }
    auto const standing { Earthing.path[ K ] };
    earthing_place other;
    if( false == earthing_place_at( Earthing, Earthing.path[ K == 0 ? 1 : Job.last - 1 ], other ) ) { return false; }
    auto way { other.wire - Place.wire };
    way.y = 0.0;
    if( false == ( glm::length( way ) > 0.1 ) ) { return false; }
    std::vector<catenary::cantilever_placement> parts;
    glm::dvec3 start { Place.wire };
    if( auto const holder { earthing_holder_of( Earthing, standing ) }; holder.arm && std::ranges::any_of( Place.parts, []( catenary::cantilever_placement const &P ) { return P.role == "earthing_arm"; } ) ) {
        // wysięgnik 6130 na słupie końcowym: stoi, kotwienie na jego końcu (wysokość wysięgnika)
        parts = Place.parts;
    }
    else { start = earthing_wall_pivot( Job, standing, Place, way, parts ); }
    auto const end { earthing_chain( *links, *Job.line, Place, start, other.wire - start, parts, Earthing.tails[ standing ] ) };
    put_earthing_parts( Job, parts, Place );
    Earthing.anchored[ standing ] = end;
    put_earthing_limiter( Job, standing, Place, end );
    return true;
}

// słup następnej sekcji (Next), która zaczyna się "split" obok ostatniego słupa tej, i miejsce jej liny na nim
bool
next_section( scene_earthing const &Earthing, std::size_t &Next, earthing_place &Place ) {
    auto const graph { earthing_graph( Earthing.file ) };
    auto const found { graph.find( Earthing.path.back() ) };
    if( found == graph.end() ) { return false; }
    auto const before { Earthing.path[ Earthing.path.size() - 2 ] };
    for( auto const next : found->second ) {
        if( next == before ) { continue; }
        auto const partner { earthing_split_partner( Earthing.file, next, &Earthing ) };
        if( partner >= Earthings.size() ) { continue; }
        Next = next;
        return earthing_place_at( Earthings[ partner ], next, Place );
    }
    return false;
}

// koniec "split": punkt izolujący w przęśle do pierwszego słupu następnej sekcji (ta, która zaczyna się "split" na sąsiednim słupie)
void
split_earthing_end( earthing_job const &Job, earthing_place const &Place ) {
    auto &Earthing { Job.earthing };
    if( Job.last == 0 || Earthing.data.end != "split" || Job.line == nullptr ) { return; }
    auto const *splitlinks { Job.line->chain( "split" ) };
    if( splitlinks == nullptr ) { return; }
    std::size_t next { 0 };
    earthing_place other;
    if( false == next_section( Earthing, next, other ) ) { return; }
    auto total { 0.0 };
    for( auto const &link : *splitlinks ) { total += link.length; }
    auto const chord { other.wire - Place.wire };
    auto const span { glm::length( chord ) };
    if( span < total + 1.0 ) { return; }
    auto const way { chord / span };
    // łańcuch na środku przęsła, opuszczony o strzałkę zwisu
    auto const middle { Place.wire + chord * 0.5 - glm::dvec3 { 0.0, Job.line->sag( span ), 0.0 } };
    std::vector<catenary::cantilever_placement> parts;
    Earthing.split_from = middle - way * ( 0.5 * total );
    Earthing.split_to = earthing_chain( *splitlinks, *Job.line, Place, Earthing.split_from, way, parts, Earthing.tails[ next ] );
    put_earthing_parts( Job, parts, Place );
    Earthing.split_next = next;
}

std::size_t
assemble_earthing( scene_earthing &Earthing ) {
    for( auto *part : Earthing.parts ) { catenary_part_delete( part ); }
    Earthing.parts.clear();
    Earthing.anchored.clear();
    Earthing.tails.clear();
    Earthing.limiters.clear();
    Earthing.split_next = static_cast<std::size_t>( -1 );
    Earthing.length = 0.0;
    Earthing.path = Earthing.removed ? std::vector<std::size_t> {} : earthing_route_of( Earthing );
    if( Earthing.removed ) { return 0; }
    auto const *catalog { cantilevers() };
    if( catalog == nullptr ) { return 0; }
    auto const label { "Catenary: earthing \"" + Earthing.data.name + "\"" };
    if( Earthing.data.section() && Earthing.path.empty() ) {
        WriteLog( ( label + ": no way along the chains from \"" + Earthing.data.from + "\" to \"" + Earthing.data.to + "\"" ).c_str() );
        return 0;
    }
    for( std::size_t k = 0; k + 1 < Earthing.path.size(); ++k ) { Earthing.length += earthing_plan_distance( Earthing.path[ k ], Earthing.path[ k + 1 ] ); }
    earthing_loose_pieces( Earthing );
    earthing_job job { Earthing, *catalog, earthing_line_of( Earthing ), Earthing.path.empty() ? 0 : Earthing.path.size() - 1, fitting_default() };
    check_feeder_ends( job );
    for( std::size_t k = 0; k < Earthing.path.size(); ++k ) {
        auto const standing { Earthing.path[ k ] };
        job.skin = earthing_skin_at( Earthing, standing );
        earthing_place place;
        if( false == earthing_place_at( Earthing, standing, place ) ) {
            WriteLog( ( label + " goes over \"" + Suspensions[ standing ].data.name + "\": " + place.problem ).c_str() );
            continue;
        }
        if( false == place.note.empty() ) {
            WriteLog( ( label + " at \"" + Suspensions[ standing ].data.name + "\": " + place.note ).c_str() );
        }
        if( anchor_earthing_end( job, k, place ) ) { continue; }
        put_earthing_parts( job, place.parts, place );
        if( k == job.last ) { split_earthing_end( job, place ); }
    }
    return Earthing.parts.size();
}

// promień liny uszynienia (z danych przewodu)
double
line_radius( catenary::earthing_line const *line ) {
    return ( line != nullptr ? 0.5 * line->diameter : kEarthingRadius );
}

// punkty liny uszynienia: przy słupach, w których jest zakotwiona, albo w jej miejscu na nich
std::vector<glm::dvec3>
earthing_wire_points( scene_earthing const &Earthing ) {
    std::vector<glm::dvec3> points;
    for( auto const pole : Earthing.path ) {
        if( auto const anchored { Earthing.anchored.find( pole ) }; anchored != Earthing.anchored.end() ) { points.push_back( anchored->second ); continue; }
        earthing_place place;
        if( earthing_place_at( Earthing, pole, place ) ) { points.push_back( place.wire ); }
    }
    return points;
}

// lina z naciągu (parabola) od A do B
bool
line_point_near( std::string_view const File, std::string_view const Name, glm::dvec3 const &Place, glm::dvec3 &Point, std::string *Line ) {
    for( auto const &earthing : Earthings ) {
        if( earthing.removed || earthing.file != File || earthing.data.name != Name ) { continue; }
        if( Line != nullptr ) { *Line = earthing.data.line; }
        auto const points { earthing_wire_points( earthing ) };
        if( points.empty() ) { return false; }
        auto best { std::numeric_limits<double>::max() };
        for( std::size_t k = 0; k < points.size(); ++k ) {
            auto const &a { points[ k ] };
            auto const &b { k + 1 < points.size() ? points[ k + 1 ] : points[ k ] };
            glm::dvec2 const step { b.x - a.x, b.z - a.z };
            auto const length2 { glm::dot( step, step ) };
            auto const t { length2 > 1e-9 ? std::clamp( glm::dot( glm::dvec2 { Place.x - a.x, Place.z - a.z }, step ) / length2, 0.0, 1.0 ) : 0.0 };
            auto const on { a + ( b - a ) * t };
            auto const distance { std::hypot( on.x - Place.x, on.z - Place.z ) };
            if( distance < best ) { best = distance; Point = on; }
        }
        return true;
    }
    return false;
}

// lina uszynienia od A do B parabolą ze zwisem; z osią AxisA / AxisB (niezerową) wychodzi najpierw kRopeStraight prosto wzdłuż niej.
// Na razie wołana bez osi (Jan 2026-12-06: prosto miały wychodzić linki z końcówek 6160 / 6161, nie lina z uchwytów 6120 / 6130)
double constexpr kRopeStraight { 0.25 };

std::vector<glm::dvec3>
earthing_rope_points( glm::dvec3 const &A, glm::dvec3 const &AxisA, glm::dvec3 const &B, glm::dvec3 const &AxisB, catenary::earthing_line const *line ) {
    std::vector<glm::dvec3> points;
    auto const full { glm::length( B - A ) };
    if( full < 0.01 ) { return points; }
    auto const straight { std::min( kRopeStraight, 0.2 * full ) };
    auto const out = [ straight ]( glm::dvec3 const &From, glm::dvec3 const &Axis, glm::dvec3 const &To ) {
        if( glm::length( Axis ) < 0.5 ) { return From; }
        auto const axis { glm::dot( Axis, To - From ) >= 0.0 ? Axis : -Axis };
        return From + axis * straight;
    };
    auto const a { out( A, AxisA, B ) };
    auto const b { out( B, AxisB, A ) };
    auto const length { glm::length( b - a ) };
    auto const sag { line != nullptr ? line->sag( length ) : 0.01 * length };
    auto const steps { std::clamp( static_cast<int>( length / 2.5 ), 2, 24 ) };
    if( glm::length( a - A ) > 1e-6 ) { points.push_back( A ); }
    for( int step = 0; step <= steps; ++step ) {
        auto const t { static_cast<double>( step ) / steps };
        points.push_back( a + ( b - a ) * t - glm::dvec3 { 0.0, sag * 4.0 * t * ( 1.0 - t ), 0.0 } );
    }
    if( glm::length( b - B ) > 1e-6 ) { points.push_back( B ); }
    return points;
}

// punkt łamanej Points w odległości Reach od jej początku (po łamanej) i jej kierunek w tym miejscu (od początku)
glm::dvec3
rope_point_at( std::vector<glm::dvec3> const &Points, double const Reach, glm::dvec3 &Along ) {
    Along = glm::dvec3 { 0.0 };
    if( Points.empty() ) { return glm::dvec3 { 0.0 }; }
    auto left { Reach };
    for( std::size_t k = 0; k + 1 < Points.size(); ++k ) {
        auto const piece { glm::length( Points[ k + 1 ] - Points[ k ] ) };
        if( piece < 1e-9 ) { continue; }
        Along = ( Points[ k + 1 ] - Points[ k ] ) / piece;
        if( left <= piece || k + 2 == Points.size() ) { return Points[ k ] + Along * std::min( left, piece ); }
        left -= piece;
    }
    return Points.front();
}

void
earthing_rope_piece( glm::dvec3 const &A, glm::dvec3 const &B, std::vector<catenary::solid_vertex> &Solid, catenary::earthing_line const *line ) {
    auto const length { glm::length( B - A ) };
    if( length < 0.01 ) { return; }
    auto const sag { line != nullptr ? line->sag( length ) : 0.01 * length };
    std::vector<glm::dvec3> points;
    auto const steps { std::clamp( static_cast<int>( length / 2.5 ), 2, 24 ) };
    for( int step = 0; step <= steps; ++step ) {
        auto const t { static_cast<double>( step ) / steps };
        points.push_back( A + ( B - A ) * t - glm::dvec3 { 0.0, sag * 4.0 * t * ( 1.0 - t ), 0.0 } );
    }
    add_tube( Solid, points, line != nullptr ? 0.5 * line->diameter : kEarthingRadius );
}

// punkt na narysowanym przęśle earthing_rope_piece od A do B (ta sama łamana) w odległości Reach od końca At (A albo B, wg AtStart),
// i kierunek tego odcinka łamanej od punktu w stronę końca At - żeby mostek LPN trafiał w kabel (użytkownik 2026-11-29 19:15)
glm::dvec3
earthing_rope_near( glm::dvec3 const &A, glm::dvec3 const &B, catenary::earthing_line const *line, bool const AtStart, double const Reach, glm::dvec3 &Toward ) {
    auto const length { glm::length( B - A ) };
    auto const sag { line != nullptr ? line->sag( length ) : 0.01 * length };
    auto const steps { std::clamp( static_cast<int>( length / 2.5 ), 2, 24 ) };
    auto const at = [ &A, &B, sag ]( double const T ) { return A + ( B - A ) * T - glm::dvec3 { 0.0, sag * 4.0 * T * ( 1.0 - T ), 0.0 }; };
    auto const end { AtStart ? at( 0.0 ) : at( 1.0 ) };
    auto const next { AtStart ? at( 1.0 / steps ) : at( 1.0 - 1.0 / steps ) };
    auto way { next - end };
    auto const piece { glm::length( way ) };
    if( piece < 1e-6 ) { Toward = glm::dvec3 { 0.0 }; return end; }
    way = way / piece;
    Toward = -way;
    return end + way * std::min( Reach, piece );
}

// które punkty kabli słupa B łączyć z punktami słupa A (użytkownik 2026-11-29: poprzecznik przełożony na drugą stronę ma odwrócone
// punkty, a kable nie mogą się krzyżować): przyporządkowanie z najmniejszą sumą kwadratów odsunięć w poprzek przęsła (do 6 kabli -
// wszystkie permutacje); bez przełożenia wychodzi kolejność numerów
std::vector<std::size_t>
lpn_cable_pairing( std::vector<glm::dvec3> const &From, std::vector<glm::dvec3> const &To, std::size_t const Cables ) {
    std::vector<std::size_t> order( Cables );
    for( std::size_t c = 0; c < Cables; ++c ) { order[ c ] = c; }
    if( Cables < 2 || Cables > 6 ) { return order; }
    glm::dvec3 centre { 0.0 };
    for( std::size_t c = 0; c < Cables; ++c ) { centre = centre + ( To[ c ] - From[ c ] ) / static_cast<double>( Cables ); }
    centre.y = 0.0;
    if( glm::length( centre ) < 1e-6 ) { return order; }
    auto const along { glm::normalize( centre ) };
    auto const cost = [ &From, &To, &along ]( std::vector<std::size_t> const &Order ) {
        auto total { 0.0 };
        for( std::size_t c = 0; c < Order.size(); ++c ) {
            auto const d { To[ Order[ c ] ] - From[ c ] };
            auto const side { d - along * glm::dot( d, along ) };
            total += glm::dot( side, side );
        }
        return total;
    };
    auto best { order };
    auto lowest { cost( order ) };
    while( std::ranges::next_permutation( order ).found ) {
        if( auto const value { cost( order ) }; value < lowest - 1e-9 ) { lowest = value; best = order; }
    }
    return best;
}

// LPN w przęśle od słupa A do następnego B sekcji: każdy kabel z punktu "ahead" A do "behind" B (dobranego bez krzyżowania), ze zwisem z naciągu kabla; mostki
// odporowych słupów w środku sekcji rysuje przęsło za nimi (na końcach sekcji mostka nie ma)
void
lpn_span( scene_earthing const &Earthing, std::size_t const A, std::size_t const B, std::vector<catenary::solid_vertex> &Solid, catenary::earthing_line const &Line ) {
    earthing_place from;
    earthing_place to;
    if( false == earthing_place_at( Earthing, A, from ) || false == earthing_place_at( Earthing, B, to ) ) { return; }
    auto const cables { std::min( from.ahead.size(), to.behind.size() ) };
    auto const pairing { lpn_cable_pairing( from.ahead, to.behind, cables ) };
    for( std::size_t c = 0; c < cables; ++c ) { earthing_rope_piece( from.ahead[ c ], to.behind[ pairing[ c ] ], Solid, &Line ); }
    if( false == from.strain ) { return; }
    // mostek (zrzut użytkownika 2026-11-29 19:05): odchodzi stycznie od kabla kLpnJumperReach przed poprzecznikiem, łukiem do izolatora
    // N + n (przechodzi przez niego wzdłuż kabli) i tak samo wraca na kabel za poprzecznikiem. Punkty i kierunki brane z narysowanych
    // przęseł do sąsiadów (19:15: na załamaniu łańcucha nie trafiał w kable) - przęsło wstecz od słupa przed A w sekcji
    auto const &path { Earthing.path.empty() ? earthing_route_of( Earthing ) : Earthing.path };
    auto const found { std::ranges::find( path, A ) };
    if( found == path.end() || found == path.begin() ) { return; }
    earthing_place back;
    if( false == earthing_place_at( Earthing, *( found - 1 ), back ) ) { return; }
    auto const incoming { lpn_cable_pairing( back.ahead, from.behind, std::min( back.ahead.size(), from.behind.size() ) ) };
    for( std::size_t c = 0; c < std::min( { from.behind.size(), from.jumper.size(), cables } ); ++c ) {
        auto const source { std::ranges::find( incoming, c ) };
        if( source == incoming.end() ) { continue; }
        auto const &over { from.jumper[ c ] };
        glm::dvec3 intoward;
        glm::dvec3 outward;
        auto const start { earthing_rope_near( back.ahead[ static_cast<std::size_t>( source - incoming.begin() ) ], from.behind[ c ], &Line, false, kLpnJumperReach, intoward ) };
        auto const finish { earthing_rope_near( from.ahead[ c ], to.behind[ pairing[ c ] ], &Line, true, kLpnJumperReach, outward ) };
        // kierunek przez izolator N + n: średni z obu kabli w planie; intoward / outward - od punktów na kablach w stronę słupa
        glm::dvec3 through { intoward - outward };
        through.y = 0.0;
        if( glm::length( through ) < 1e-6 ) { continue; }
        through = glm::normalize( through );
        auto const bend { 0.5 * kLpnJumperReach };
        std::array const first { start, start + intoward * bend, over - through * bend, over };
        std::array const second { over, over + through * bend, finish + outward * bend, finish };
        std::vector<glm::dvec3> points;
        for( auto const *curve : { &first, &second } ) {
            for( int step = ( curve == &first ? 0 : 1 ); step <= 8; ++step ) {
                auto const t { step / 8.0 };
                auto const u { 1.0 - t };
                auto const &q { *curve };
                points.push_back( q[ 0 ] * ( u * u * u ) + q[ 1 ] * ( 3.0 * u * u * t ) + q[ 2 ] * ( 3.0 * u * t * t ) + q[ 3 ] * ( t * t * t ) );
            }
        }
        add_tube( Solid, points, 0.5 * Line.diameter );
    }
}

// the line of an earthing section between two poles of a span, being drawn (earthing_rope)
struct earthing_drawing {
    scene_earthing const &earthing;
    catenary::earthing_line const *line;
    std::vector<catenary::solid_vertex> &solid;
    connector_clamps *clamps;
};

// punkt liny na słupie: tam, gdzie jest zakotwiona, albo w jej uchwycie; false - nie ma jej na nim
bool
earthing_point( scene_earthing const &Earthing, std::size_t const Pole, glm::dvec3 &Point ) {
    if( auto const anchored { Earthing.anchored.find( Pole ) }; anchored != Earthing.anchored.end() ) { Point = anchored->second; return true; }
    earthing_place place;
    if( false == earthing_place_at( Earthing, Pole, place ) ) { return false; }
    Point = place.wire;
    return true;
}

// zawinięcia liny w zaciskach kotwienia na słupie Pole i jego zwiernik
void
draw_earthing_tails( earthing_drawing const &Drawing, std::size_t const Pole ) {
    auto const &earthing { Drawing.earthing };
    auto &Solid { Drawing.solid };
    if( auto const limiter { earthing.limiters.find( Pole ) }; limiter != earthing.limiters.end() ) {
        Solid.insert( Solid.end(), limiter->second.begin(), limiter->second.end() );
    }
    auto const found { earthing.tails.find( Pole ) };
    if( found == earthing.tails.end() ) { return; }
    auto const *line { Drawing.line };
    for( auto const &tail : found->second ) {
        if( tail.size() < 2 ) { continue; }
        add_tube( Solid, tail, line_radius( line ) );
        if( line != nullptr && line->feeder ) { feeder_anchor_tail( tail, line_radius( line ), Solid, feeder_lug( line->name ) ); }
    }
}

// koniec linki przyłącza: skąd rusza i w którą stronę wychodzi z tulei (zero - bez tulei)
struct jumper_end {
    glm::dvec3 at { 0.0 };
    glm::dvec3 way { 0.0 };
    std::array<glm::dvec3, 2> barrel {};    // tuleja końcówki
};

// karta 13-0885 (Jan 2026-12-05: modele): na linie zacisk 5630-8, linka 9822-7 przez jego tuleję (nad liną, wzdłuż niej)
// wychodzi w stronę słupa. Bez modelu - jak dotąd: linka z osi liny
jumper_end
jumper_at_clamp( earthing_drawing const &Drawing, glm::dvec3 const &Clamp, glm::dvec3 const &Along, std::vector<glm::dvec3> &Points ) {
    jumper_end end;
    end.at = Clamp;
    if( false == clamp_model_exists( kJumperClamp ) ) { return end; }
    auto const shape { clamp_shape_of( kJumperClamp ) };
    auto const barrel { Clamp + glm::dvec3 { 0.0, 1.0, 0.0 } * clamp_lift( kJumperClamp, false ) };
    Points.push_back( barrel + Along * shape.half );
    Points.push_back( barrel - Along * shape.half );
    end.at = barrel - Along * ( shape.half + kCordStraight );
    end.way = Along * -1.0;
    connector_clamp_at( Drawing.clamps, Drawing.solid, false, barrel, Along, kJumperClamp );
    return end;
}

// na wierzchu słupa końcówka 6160-8 (płasko, tuleja poziomo od strony zacisku); Across - w planie od zacisku do słupa
// osie końcówki: Y od słupa w stronę zacisku, Z w górę; tuleja "wire_start" -> "wire_end" (układ silnika: x = -X, y = Z, z = Y)
jumper_end
jumper_at_lug( earthing_drawing const &Drawing, earthing_place const &Place, std::string const &Part, glm::dvec3 const &Across ) {
    glm::dvec3 const up { 0.0, 1.0, 0.0 };
    auto const ylug { Across * -1.0 };
    auto const xlug { glm::cross( ylug, up ) };
    auto const *catalog { cantilevers() };
    auto const file { catalog->models() + Part + ".t3d" };
    auto const read = [ &file, &xlug, &ylug, &up ]( char const *Name, glm::dvec3 const &At ) {
        glm::dvec3 point { 0.0 };
        CatenaryFittings.point( file, Name, point );
        return At + xlug * -point.x + ylug * point.z + up * point.y;
    };
    jumper_end end;
    end.barrel = { read( "wire_start", Place.lug ), read( "wire_end", Place.lug ) };
    end.way = end.barrel[ 1 ] - end.barrel[ 0 ];
    // linka jest sztywna: przed tuleją końcówki 6160 / 6161 kawałek prosto w jej osi, dopiero dalej łuk (Jan 2026-12-06)
    end.at = glm::length( end.way ) > 1e-6 ? end.barrel[ 0 ] - glm::normalize( end.way ) * kCordStraight : end.barrel[ 0 ];
    Drawing.clamps->push_back( { Part, Place.lug, xlug, false } );
    return end;
}

// krzywa Béziera trzeciego stopnia; Skip - bez pierwszego punktu
void
add_bezier( std::vector<glm::dvec3> &Points, std::array<glm::dvec3, 4> const &P, bool const Skip ) {
    for( int step = Skip ? 1 : 0; step <= 12; ++step ) {
        auto const t { step / 12.0 };
        auto const u { 1.0 - t };
        Points.push_back( P[ 0 ] * ( u * u * u ) + P[ 1 ] * ( 3.0 * u * u * t ) + P[ 2 ] * ( 3.0 * u * t * t ) + P[ 3 ] * ( t * t * t ) );
    }
}

// łuk jak na zdjęciu: z zacisku w górę i lekko do słupa, nad wysięgnikiem, potem prawie pionowo w dół w wierzch słupa; "rise" - o ile
// wierzchołek łuku wychodzi nad zacisk. Z tulei zacisku linka rusza wzdłuż liny, w tuleję końcówki wchodzi poziomo
// Jan 2026-12-06 (screen): z tulei zacisku i do tulei końcówki płasko wzdłuż ich osi, łagodny garb pośrodku na wysokości
// "above" - dwie krzywe Béziera: tuleja zacisku - szczyt (styczna pozioma) - tuleja końcówki; bez osi tulei - jak dawniej,
// ramię w stronę szczytu
void
add_jumper_arc( std::vector<glm::dvec3> &Points, jumper_end const &Start, jumper_end const &End, double const Rise, glm::dvec3 const &Across ) {
    auto const &start { Start.at };
    auto const &end { End.at };
    auto const above { std::max( start.y, end.y ) + Rise };
    auto const span { glm::length( end - start ) };
    glm::dvec3 const flatway { end.x - start.x, 0.0, end.z - start.z };
    auto const toend { glm::length( flatway ) > 1e-6 ? glm::normalize( flatway ) : Across };
    auto const peak { ( start + end ) * 0.5 + glm::dvec3 { 0.0, above - 0.5 * ( start.y + end.y ), 0.0 } };
    auto const flat { 0.3 * span };
    auto const top { 0.22 * span };
    auto const first { glm::length( Start.way ) > 0.5 ? start + Start.way * flat : start + ( peak - start ) * 0.4 };
    auto const second { glm::length( End.way ) > 1e-6 ? end - glm::normalize( End.way ) * flat : end + ( peak - end ) * 0.4 };
    add_bezier( Points, { start, first, peak - toend * top, peak }, false );
    add_bezier( Points, { peak, peak + toend * top, second, end }, true );
}

// przyłącze 13-0885 słupa Pole: od zacisku na linie (Path - łamana liny od tego słupa) do końcówki na konstrukcji
void
draw_earthing_jumper( earthing_drawing const &Drawing, std::size_t const Pole, std::vector<glm::dvec3> const &Path ) {
    auto const &earthing { Drawing.earthing };
    auto const *line { Drawing.line };
    if( line == nullptr || line->jumper_diameter <= 0.0 ) { return; }
    // słup z kotwieniem końca sekcji (13-0491 / 13-0492): bez przyłącza - przewód idzie dalej z zacisku końcowego do
    // ogranicznika niskonapięciowego (użytkownik 2026-11-16; modelu ogranicznika jeszcze nie ma, więc na razie nic)
    if( earthing.anchored.contains( Pole ) ) { return; }
    auto const holder { earthing_holder_of( earthing, Pole ) };
    earthing_place place;
    // słup bez uchwytu: przyłącze z liny do ściany słupu (earthing_place_bare)
    if( auto const placed { holder.bare ? earthing_place_at( earthing, Pole, place ) : earthing_place_of( Pole, holder, place, line ) }; holder.nojumper || false == placed || false == place.has_lug || Path.size() < 2 ) { return; }
    glm::dvec3 way;
    // ujemne przesunięcie: zacisk w przęśle po drugiej stronie słupa (Path to wtedy łamana tamtego przęsła), tyle samo od słupa
    auto const clamp { rope_point_at( Path, std::max( 0.05, std::abs( line->jumper_along + holder.jumper_shift ) ), way ) };
    way.y = 0.0;
    if( glm::length( way ) < 0.1 ) { return; }
    std::vector<glm::dvec3> points;
    auto const start { jumper_at_clamp( Drawing, clamp, glm::normalize( way ), points ) };
    auto toward { place.lug - start.at };
    toward.y = 0.0;
    auto const reach { glm::length( toward ) };
    auto const across { reach > 1e-3 ? toward * ( 1.0 / reach ) : glm::dvec3 { 0.0, 0.0, 0.0 } };
    // bez modelu końcówki linka dochodzi do punktu na słupie
    jumper_end end;
    end.at = place.lug;
    if( auto const &lugpart { place.lug_part.empty() ? kJumperLug : place.lug_part }; false == holder.bare && reach > 1e-3 && Drawing.clamps != nullptr && clamp_model_exists( lugpart ) ) { end = jumper_at_lug( Drawing, place, lugpart, across ); }
    add_jumper_arc( points, start, end, line->jumper_rise, across );
    if( glm::length( end.way ) > 1e-6 ) {
        points.push_back( end.barrel[ 0 ] );
        points.push_back( end.barrel[ 1 ] );
    }
    add_tube( Drawing.solid, points, 0.5 * line->jumper_diameter );
}

// odgromnik na słupie (użytkownik 2026-11-21): linka z przyłącza wire_1 (najpierw w kierunku wire_1_end) łukiem do liny
// uszynienia, 0,3 m od uchwytu w stronę następnego słupa; tylko uszynienie, nie przewód wzmacniający
// Jan 2026-12-06: na linie zacisk (jak przyłącze 13-0885: 5630-8, ZAŁOŻENIE - karty 0681 / 0683 / 0684 tej linki nie pokazują,
// odgromnik uziemia się belką przez słup) w miejscu z wpisu
// "arrester_earth_at" (m od słupa, suwak w edytorze), w osi liny tak, jak ją rysuje przęsło (earthing_rope_points); linka przez
// jego tuleję w stronę słupa
void
draw_arrester_earth( earthing_drawing const &Drawing, std::size_t const Pole, std::vector<glm::dvec3> const &Path ) {
    if( Pole >= Suspensions.size() || false == Suspensions[ Pole ].has_arrester_earth || Path.size() < 2 ) { return; }
    if( auto const *line { Drawing.line }; line != nullptr && line->feeder ) { return; }
    auto const length { glm::length( Path.back() - Path.front() ) };
    if( length < 0.5 ) { return; }
    auto const reach { std::clamp( Suspensions[ Pole ].data.arrester_earth_at, 0.1, 0.5 * length ) };
    glm::dvec3 way;
    auto const at { rope_point_at( Path, reach, way ) };
    auto const along { plan_direction( way ) };   // od słupa w przęsło
    if( glm::length( along ) < 0.5 ) { return; }
    auto const &lug { Suspensions[ Pole ].arrester_earth };
    std::vector<glm::dvec3> points;
    auto exit { at };
    if( clamp_model_exists( kJumperClamp ) ) {
        auto const shape { clamp_shape_of( kJumperClamp ) };
        auto const barrel { at + glm::dvec3 { 0.0, clamp_lift( kJumperClamp, false ), 0.0 } };
        points.push_back( barrel + along * shape.half );
        points.push_back( barrel - along * shape.half );
        exit = barrel - along * ( shape.half + kCordStraight );
        connector_clamp_at( Drawing.clamps, Drawing.solid, false, barrel, along, kJumperClamp );
    }
    else { add_box( Drawing.solid, at, along, 0.08, 0.035 ); }
    // linka sztywna: z tulei wzdłuż liny w stronę słupa, łukiem w przyłącze w kierunku wire_1 -> wire_1_end
    auto const arc { stiff_cable( exit, along * -1.0, lug[ 0 ], lug[ 1 ] - lug[ 0 ] ) };
    points.insert( points.end(), arc.begin(), arc.end() );
    points.push_back( lug[ 1 ] );
    add_tube( Drawing.solid, points, 0.0045 );
}

// suwak przyłącza na minus: zacisk w przęśle przed słupem
bool
jumper_before( earthing_drawing const &Drawing, std::size_t const Pole ) {
    return Drawing.line != nullptr && Drawing.line->jumper_along + earthing_holder_of( Drawing.earthing, Pole ).jumper_shift < 0.0;
}

// lina sekcji między jej K-tym słupem i następnym, z przyłączami i odgromnikami
void
draw_earthing_piece( earthing_drawing const &Drawing, std::size_t const K ) {
    auto const &poles { Drawing.earthing.path };
    auto const from { poles[ K ] };
    auto const to { poles[ K + 1 ] };
    auto const last { K + 2 == poles.size() };
    glm::dvec3 first;
    glm::dvec3 second;
    if( false == earthing_point( Drawing.earthing, from, first ) || false == earthing_point( Drawing.earthing, to, second ) ) { return; }
    auto const *line { Drawing.line };
    auto const forward { earthing_rope_points( first, glm::dvec3 { 0.0 }, second, glm::dvec3 { 0.0 }, line ) };
    if( forward.size() >= 2 ) { add_tube( Drawing.solid, forward, line_radius( line ) ); }
    std::vector<glm::dvec3> const backward( forward.rbegin(), forward.rend() );
    // przyłącza: każdego słupa w przęśle za nim, ostatniego - w przęśle przed nim (po linie tak, jak ją rysuje przęsło)
    // Jan 2026-12-06: suwak przyłącza na minus przekłada zacisk do przęsła po drugiej stronie słupa (np. żeby linka minęła
    // odgromnik) - słup k bierze wtedy przęsło przed sobą (to tutaj dla słupa k+1); pierwszy słup sekcji nie ma przęsła przed
    if( K == 0 || false == jumper_before( Drawing, from ) ) { draw_earthing_jumper( Drawing, from, forward ); }
    if( last || jumper_before( Drawing, to ) ) { draw_earthing_jumper( Drawing, to, backward ); }
    draw_arrester_earth( Drawing, from, forward );
    if( last ) { draw_arrester_earth( Drawing, to, backward ); }
}

// odcinki sekcji rysowane przez to przęsło (A, B - jego słupy)
void
draw_earthing_pieces( earthing_drawing const &Drawing, std::pair<std::size_t, std::size_t> const &Owner, std::size_t const A, std::size_t const B ) {
    auto const &earthing { Drawing.earthing };
    auto const &poles { earthing.path };
    for( std::size_t k = 0; k + 1 < poles.size(); ++k ) {
        auto const loose { earthing.loose.find( k ) };
        auto const owned { loose != earthing.loose.end() && loose->second == Owner };
        if( auto const here { ( poles[ k ] == A && poles[ k + 1 ] == B ) || ( poles[ k ] == B && poles[ k + 1 ] == A ) }; false == owned && false == here ) { continue; }
        if( Drawing.line != nullptr && Drawing.line->lpn ) {
            lpn_span( earthing, poles[ k ], poles[ k + 1 ], Drawing.solid, *Drawing.line );
            continue;
        }
        draw_earthing_piece( Drawing, k );
        // zawinięcia w zaciskach kotwień końców sekcji
        if( k == 0 && earthing.anchored.contains( poles[ k ] ) ) { draw_earthing_tails( Drawing, poles[ k ] ); }
        if( k + 2 == poles.size() && earthing.anchored.contains( poles[ k + 1 ] ) ) { draw_earthing_tails( Drawing, poles[ k + 1 ] ); }
    }
}

// punkt izolujący: lina od ostatniego słupu do łańcucha i od łańcucha do pierwszego słupu następnej sekcji
void
draw_earthing_split( earthing_drawing const &Drawing, std::size_t const A, std::size_t const B ) {
    auto const &earthing { Drawing.earthing };
    auto const &poles { earthing.path };
    auto const next { earthing.split_next };
    if( poles.empty() || next >= Suspensions.size() ) { return; }
    auto const last { poles.back() };
    if( ( last != A || next != B ) && ( last != B || next != A ) ) { return; }
    glm::dvec3 first;
    auto const partner { earthing_split_partner( earthing.file, next, &earthing ) };
    if( earthing_place other; earthing_point( earthing, last, first ) && partner < Earthings.size() && earthing_place_at( Earthings[ partner ], next, other ) ) {
        earthing_rope_piece( first, earthing.split_from, Drawing.solid, Drawing.line );
        earthing_rope_piece( earthing.split_to, other.wire, Drawing.solid, Drawing.line );
        draw_earthing_tails( Drawing, next );
    }
}

// lina uszynienia w przęśle łańcucha: gdy słupy obu końców przęsła są kolejnymi słupami uszynienia (albo przęsło z punktem
// izolującym do następnej sekcji). Zwis z naciągu liny (earthing_line), na końcu z kotwieniem lina dochodzi do łańcucha kotwienia
void
earthing_rope( scene_chain const &Chain, std::size_t const Span, std::array<std::vector<catenary::solid_vertex>, kAluStates> &Buckets, connector_clamps *Clamps = nullptr ) {
    if( Earthings.empty() ) { return; }
    auto const offset { Chain.data.anchor_start.empty() ? 0u : 1u };
    if( Span < offset || Span + 1 - offset >= Chain.data.suspensions.size() ) { return; }
    auto const a { earthing_pole( suspension_named( Chain.file, Chain.data.suspensions[ Span - offset ] ) ) };
    auto const b { earthing_pole( suspension_named( Chain.file, Chain.data.suspensions[ Span + 1 - offset ] ) ) };
    if( a >= Suspensions.size() || b >= Suspensions.size() || a == b ) { return; }
    std::pair<std::size_t, std::size_t> const owner { static_cast<std::size_t>( &Chain - Chains.data() ), Span };
    for( auto const &earthing : Earthings ) {
        if( earthing.removed || earthing.file != Chain.file ) { continue; }
        // kubełek wg stanu lin sekcji (użytkownik 2026-11-29): 0 bez stanu, 1..4 nowe / przejściowe / czarne / zaśniedziałe
        auto &solid { Buckets[ earthing.data.wires >= 0 && earthing.data.wires < 4 ? static_cast<std::size_t>( earthing.data.wires ) + 1 : 0 ] };
        earthing_drawing const drawing { earthing, earthing_line_of( earthing ), solid, Clamps };
        draw_earthing_pieces( drawing, owner, a, b );
        draw_earthing_split( drawing, a, b );
    }
}

// izolator sekcyjny w przęśle (Jan 2026-10-25, w połowie; 2026-10-30: "at" m od podwieszenia "after"; modele 2026-11-16):
// "resin" - 7500-01 (sieć z jednym przewodem jezdnym) albo 7500-02 (dwa przewody) wg typu sieci; "ceramic" - stary izolator sekcyjny
// wg karty 23-0436 starego Kolprojektu (kolprojekt1.pdf s. 163; następca ESN-106A): izolator 7230-01 w przewodzie jezdnym i 7210-01
// w linie nośnej (modele użytkownika 2026-11-16, płozy i łączniki są w modelach - użytkownik: "tyle wystarczy + linki, nic więcej nie
// trzeba dokładać"; esn_2025 zostaje osobnym wariantem pod kotwienia). Linki podwieszające w "V": 7500 - para uszu eye_1/2 i eye_3/4
// do liny nad środkiem pary; 7230 - para uszu do ucha eye_1 / eye_2 izolatora 7210 nad nią.
// 7500 leży wzdłuż przewodu z drugim końcem ("wire") w -X, 7210 i 7230 - w +X. Przewód liczony prosto między końcami (ZAŁOŻENIE: bez
// strzałki), lina nośna z parabolą (w połowie ok. 1/10 wysokości konstrukcyjnej niżej). Element nie wychodzi poza przęsło. Izolator
// liny nośnej przy 7500 - bryła zastępcza (modelu brak)
struct section_model {
    char const *model;
    double length;              // od zera do punktu "wire" (wzdłuż -X)
    std::array<std::array<double, 3>, 4> eyes;  // eye_1..eye_4 (1, 2 - jedna para, 3, 4 - druga)
};
// z modeli w G:\Maszyna2510\models\siec_trakcyjna\components (2026-11-16); 7230-01 - eye_1, eye_2 (jedna para), eye_3, eye_4
section_model const kSection7500_1 { "7500-01", 2.906, { { { -0.8157, -0.1674, 0.0825 }, { -0.8157, 0.1672, 0.0825 }, { -2.0724, -0.1674, 0.0825 }, { -2.0724, 0.1672, 0.0825 } } } };
section_model const kSection7500_2 { "7500-02", 2.906, { { { -0.8257, -0.2033, 0.0825 }, { -0.8257, 0.2031, 0.0825 }, { -2.0799, -0.2033, 0.0825 }, { -2.0799, 0.2031, 0.0825 } } } };
section_model const kSection7230 { "7230-01", 1.00, { { { 0.14053, 0.14006, 0.02891 }, { 0.14053, -0.13997, 0.02891 }, { 0.86659, 0.14006, 0.02891 }, { 0.86659, -0.13997, 0.02891 } } } };
// 7210-01 w linie nośnej: zero na jednym końcu, "wire" 1,10 m w +X, ucha linek eye_1 / eye_2 pod izolatorem
double constexpr kSection7210 { 1.10 };
std::array<std::array<double, 3>, 2> constexpr kSection7210Eyes { { { 0.15304, 0.0, -0.07808 }, { 0.94825, 0.0, -0.07808 } } };
double constexpr kSectionHangerRadius { 0.0025 };   // linka Cu 10 mm2

// lina nośna nad 7500 (karta 43-0439, użytkownik 2026-11-16): izolator 7150-1 z zaciskami 5120-6/-7 po obu stronach (model 5120-01;
// zero w otworze, lina wchodzi 0,058 dalej). Dwie liny nośne (sieci 32, 35) - w obu (2026-11-19). 7510 (karta 0440) - modelu brak
double constexpr kSection7150 { 0.8324 };
double constexpr kSection5120 { 0.058 };

// położenie izolatora sekcyjnego w przęśle: część na przewodzie, środek (ułamek długości przewodu a-b), połowa długości w przewodzie
// i w linie nośnej (to, czego przęsło nie rysuje). false - izolator nie w tym przęśle albo brak punktów
struct section_layout {
    section_model const *element { nullptr };
    bool ceramic { false };
    double t { 0.5 };
    double length { 0.0 };          // przewód a-b, m
    double contact_half { 0.0 };    // m
    double rope_half { 0.0 };       // m
};

bool
section_layout_of( scene_chain const &Chain, std::size_t const Span, catenary::chain::section_insulator const &Insulator, double const *WireA, double const *WireB, section_layout &Layout ) {
    auto const &data { Chain.data };
    auto const offset { data.anchor_start.empty() ? 0u : 1u };
    if( auto const found { std::ranges::find( data.suspensions, Insulator.after ) }; found == data.suspensions.end() || static_cast<std::size_t>( found - data.suspensions.begin() ) + offset != Span ) { return false; }
    glm::dvec3 const a { WireA[ 0 ], WireA[ 1 ], WireA[ 2 ] };
    glm::dvec3 const b { WireB[ 0 ], WireB[ 1 ], WireB[ 2 ] };
    Layout.ceramic = ( Insulator.kind == "ceramic" );
    auto const *type { data.type.empty() ? nullptr : catenary::types().find( data.type ) };
    if( Layout.ceramic ) { Layout.element = &kSection7230; }
    else if( type != nullptr && type->type.contact_count >= 2 ) { Layout.element = &kSection7500_2; }
    else { Layout.element = &kSection7500_1; }
    Layout.length = std::max( glm::length( b - a ), 1e-3 );
    Layout.contact_half = 0.5 * Layout.element->length;
    Layout.rope_half = Layout.ceramic ? 0.5 * kSection7210 : 0.5 * kSection7150 + kSection5120;
    auto const half { std::max( Layout.contact_half, Layout.rope_half ) };
    Layout.t = Insulator.at < 0.0 ? 0.5 : std::clamp( Insulator.at / Layout.length, std::min( 0.5, half / Layout.length ), std::max( 0.5, 1.0 - half / Layout.length ) );
    return true;
}

bool
disconnector_lead_reach( scene_chain const &Chain, std::size_t const Span, bool const Forward, double &Reach, double &Length ) {
    std::array<double, 3> wa;
    std::array<double, 3> wb;
    std::array<double, 3> ra;
    std::array<double, 3> rb;
    if( bool anchored; Span >= Chain.spans.size() || Chain.spans[ Span ] == nullptr
     || false == chain_point( Chain, Span, wa.data(), ra.data(), anchored ) || false == chain_point( Chain, Span + 1, wb.data(), rb.data(), anchored ) ) {
        return false;
    }
    Length = glm::length( glm::dvec3 { wb[ 0 ], wb[ 1 ], wb[ 2 ] } - glm::dvec3 { wa[ 0 ], wa[ 1 ], wa[ 2 ] } );
    if( Length < 1e-3 ) { return false; }
    auto free { Length };
    for( auto const &insulator : Chain.data.insulators ) {
        section_layout layout;
        if( false == section_layout_of( Chain, Span, insulator, wa.data(), wb.data(), layout ) ) { continue; }
        auto const half { std::max( layout.contact_half, layout.rope_half ) };
        auto const centre { Forward ? layout.t * Length : ( 1.0 - layout.t ) * Length };
        free = std::min( free, centre - half );
    }
    Reach = std::max( 0.3, free - 0.3 );
    return true;
}

// dopisek przęsła "gap": przewody jezdne i lina nośna nie rysowane w miejscu izolatora sekcyjnego (w planie od pierwszego końca)
bool overlap_insulator_at( scene_chain const &Chain, std::size_t Span, double const *WireA, double const *WireB, double &Along );

// the insulators 7210-1 of a section break (ESN-2025, the model esn_2025, as in the anchorings; the model 7210-01 is the one of the section insulators): behind the mast on which the wires are lifted, towards the other one. In the contact wires (two of them end
// on the equaliser 4410, a single one goes on to the mast) and, behind P1, in the messenger wire
double constexpr kBreakFromPole { 1.0 };                                // m, from the mast to the middle of the insulator
double constexpr kBreakEqualiser { 0.1541 };                            // m, the equaliser 4410 from its hole to the wires
double constexpr kBreakEqualiserSpread { 0.04 };                        // m, its holes of the wires from its axis
double constexpr kBreakInsulator { 0.60043 };                           // m, the insulator from hole to hole
double constexpr kBreakLink { 0.075 };                                  // m, the link 6511 between the insulator and a clamp 5120 (the lists of the cards 0431 - 0435)
double constexpr kBreakEqualiserLink { 0.17 };                          // m, the link 4730 between the insulator and the equaliser (the same lists)
double constexpr kBreakEqualiserReach { 0.20 };                         // m, from the clamps of the pair to where the wires are in their spacing (over the wires of the span, which go to the clamps)
double constexpr kBreakTrace { 0.02 };                                  // m
double constexpr kBreakRopeHalf { 0.5 * kBreakInsulator + kBreakLink + kSection5120 };  // half of the part of the wire it takes the place of

// the clamp at the end of a contact wire: 5120, on tarnished wires the older wedge one 5110, as in the anchorings
struct break_wire_clamp {
    std::string_view part;
    double length;      // m, from its hole to the wire
};
break_wire_clamp
break_wire_clamp_of( scene_chain const &Chain ) {
    return Chain.data.state == 1 ? break_wire_clamp { "5110-01", 0.0632 } : break_wire_clamp { "5120-01", kSection5120 };
}

double
break_insulator_half( scene_chain const &Chain ) {
    auto const clamp { break_wire_clamp_of( Chain ).length };
    return 0.5 * kBreakInsulator + clamp + ( single_contact( Chain ) ? kBreakLink : kBreakEqualiserLink + kBreakEqualiser );
}

bool
break_insulator_at( scene_chain const &Chain, std::size_t const Span, double const *WireA, double const *WireB, double &Along ) {
    for( std::size_t end = 0; end < 2; ++end ) {
        if( auto const met { section_break_at( Chain, end ) }; met.has_value() && met->insulated == Span ) {
            auto const plan { std::hypot( WireB[ 0 ] - WireA[ 0 ], WireB[ 2 ] - WireA[ 2 ] ) };
            auto const from { std::min( kBreakFromPole, 0.5 * plan ) };
            Along = end == 0 ? from : plan - from;
            return true;
        }
    }
    return false;
}

std::string
section_gap_text( scene_chain const &Chain, std::size_t const Span, double const *WireA, double const *WireB ) {
    std::string text;
    for( auto const &insulator : Chain.data.insulators ) {
        section_layout layout;
        if( false == section_layout_of( Chain, Span, insulator, WireA, WireB, layout ) ) { continue; }
        auto const plan { std::hypot( WireB[ 0 ] - WireA[ 0 ], WireB[ 2 ] - WireA[ 2 ] ) };
        auto const scale { plan / layout.length };
        auto const center { layout.t * plan };
        text += " gap contact " + text_number( center - layout.contact_half * scale, 3 ) + " " + text_number( center + layout.contact_half * scale, 3 );
        text += " gap messenger " + text_number( center - layout.rope_half * scale, 3 ) + " " + text_number( center + layout.rope_half * scale, 3 );
        break;  // jedna przerwa na przęsło (dopisek ma jedną parę na przewód)
    }
    if( double along { 0.0 }; text.empty() && break_insulator_at( Chain, Span, WireA, WireB, along ) ) {
        // as far as the mast, but for a trace the circuit goes on by: the single wire there is drawn with the insulator
        auto const plan { std::hypot( WireB[ 0 ] - WireA[ 0 ], WireB[ 2 ] - WireA[ 2 ] ) };
        auto const half { break_insulator_half( Chain ) };
        auto const start { along < 0.5 * plan };
        text += " gap contact " + text_number( start ? kBreakTrace : along - half, 3 ) + " " + text_number( start ? along + half : plan - kBreakTrace, 3 );
        if( false == break_contact_only( Chain, Span ) ) { text += " gap messenger " + text_number( along - kBreakRopeHalf, 3 ) + " " + text_number( along + kBreakRopeHalf, 3 ); }
    }
    // izolowane przęsło naprężenia: przerwa na izolatory 7150 z zaciskami w przewodach i linach (gdy nie ma tu izolatora sekcyjnego)
    if( double along { 0.0 }; text.empty() && overlap_insulator_at( Chain, Span, WireA, WireB, along ) ) {
        auto const plan { std::hypot( WireB[ 0 ] - WireA[ 0 ], WireB[ 2 ] - WireA[ 2 ] ) };
        auto const length { std::max( std::hypot( plan, WireB[ 1 ] - WireA[ 1 ] ), 1e-3 ) };
        auto const half { ( 0.5 * kSection7150 + kSection5120 ) * plan / length };
        text += " gap contact " + text_number( along - half, 3 ) + " " + text_number( along + half, 3 );
        text += " gap messenger " + text_number( along - half, 3 ) + " " + text_number( along + half, 3 );
    }
    return text;
}

// część przęsła (izolator sekcyjny, izolatory przęsła naprężenia): zero w From, osią -X wzdłuż Direction - także ze spadkiem (użytkownik
// 2026-11-16: izolator w linie nośnej ma iść w kącie opadu liny, nie poziomo); Y modelu zostaje poziomo, prostopadle; w
// Points położenia punktów modelu w scenerii. Stawiana razem z przęsłem (span_parts)
void
span_part( scene_chain &Chain, std::size_t const Span, std::string const &Part, glm::dvec3 const &From, glm::dvec3 Direction, part_points const &Points, std::string const &Skin ) {
    auto const &data { Chain.data };
    auto const *catalog { cantilevers() };
    if( glm::length( Direction ) < 1e-6 ) { return; }
    Direction = glm::normalize( Direction );
    // spadek: +X modelu idzie w -Direction, w układzie części (X - poziomo w -Direction, Z w górę) to ( poziomo, 0, -Direction.y )
    auto const rise { -Direction.y };
    auto const level { std::sqrt( std::max( 0.0, 1.0 - rise * rise ) ) };
    Direction.y = 0.0;
    if( glm::length( Direction ) < 1e-6 ) { return; }
    Direction = glm::normalize( Direction );
    // obrót części (kolumny - osie modelu): X ( level, 0, rise ), Y ( 0, 1, 0 ), Z = X x Y = ( -rise, 0, level )
    std::array<double, 9> const pitch { level, 0.0, -rise, 0.0, 1.0, 0.0, rise, 0.0, level };
    // kierunek "do konstrukcji" (Y modelu) prostopadły; z dwóch możliwych ten, przy którym +X modelu wypada w -Direction
    auto heading { std::atan2( -Direction.z, Direction.x ) };
    catenary::cantilever_placement probe;
    probe.position[ 0 ] = 1.0;
    for( int pass = 0; pass < 2; ++pass ) {
        if( auto const moved { catenary::cantilever_to_scene( probe, heading ) }; moved.offset[ 0 ] * Direction.x + moved.offset[ 2 ] * Direction.z < 0.0 ) { break; }
        heading += std::numbers::pi;
    }
    catenary::cantilever_placement placement;
    std::ranges::copy( pitch, placement.rotation.begin() );
    for( std::size_t k = 0; k < Points.model.size(); ++k ) {
        auto const &model { Points.model[ k ] };
        catenary::cantilever_placement point;
        for( int row = 0; row < 3; ++row ) {
            point.position[ row ] = pitch[ row * 3 + 0 ] * model[ 0 ] + pitch[ row * 3 + 1 ] * model[ 1 ] + pitch[ row * 3 + 2 ] * model[ 2 ];
        }
        auto const moved { catenary::cantilever_to_scene( point, heading ) };
        Points.scene[ k ] = From + glm::dvec3 { moved.offset[ 0 ], moved.offset[ 1 ], moved.offset[ 2 ] };
    }
    if( catalog == nullptr ) { return; }
    auto const scened { catenary::cantilever_to_scene( placement, heading ) };
    auto const entry {
        "node " + text_number( data.range_max > 0.0 ? data.range_max : 1000.0, 1 ) + " " + text_number( data.range_min, 1 ) + " none model 0 0 0 0 "
        + catalog->models() + Part + ".t3d " + Skin
        + " angles " + text_number( scened.angles[ 0 ] ) + " " + text_number( scened.angles[ 1 ] ) + " " + text_number( scened.angles[ 2 ] ) + " endmodel" };
    glm::dvec3 const at { From.x + scened.offset[ 0 ], From.y + scened.offset[ 1 ], From.z + scened.offset[ 2 ] };
    if( auto *model { part_model( entry, at ) }; model != nullptr ) {
        catenary_part_detach( model );
        part_rail_near( model, Chain.file, at );
        Chain.span_parts[ Span ].push_back( model );
    }
}

// podwieszenie izolatora żywicznego wg karty 53-0439 (poz. 3, 4, 5, 9; karta 13-0438 - nowszy izolator, to samo mocowanie): z każdej
// pary uszu 7500 dwie linki 9812-1 do jednego uchwytu 5440 na linie nośnej, na każdym końcu kausza 6301 i złączka 6311. Uchwyt
// kSectionClampOut dalej od środka izolatora niż para uszu (ZAŁOŻENIE: zmierzone z rysunku karty, ok. 160-175 mm przy 3000 mm)
double constexpr kSectionClampOut { 0.17 };

// układ "wysięgnika" w punkcie Origin scenerii (kierunek 0): lokalne X = -x, Y = z, Z = y (jak cantilever_to_scene)
glm::dvec3 section_local( glm::dvec3 const &Point, glm::dvec3 const &Origin ) {
    auto const offset { Point - Origin };
    return { -offset.x, offset.z, offset.y };
}
glm::dvec3 section_scene( glm::dvec3 const &Local, glm::dvec3 const &Origin ) {
    return Origin + glm::dvec3 { -Local.x, Local.z, Local.y };
}

// części linek (układ jak section_local względem Origin) jako modele przęsła, w teksturze osprzętu drutów wg stanu Damage
void
section_cord_fittings( scene_chain &Chain, std::size_t const Span, std::vector<catenary::cantilever_placement> const &Fittings, glm::dvec3 const &Origin, int const Damage ) {
    auto const *catalog { cantilevers() };
    if( catalog == nullptr || Span >= Chain.span_parts.size() ) { return; }
    auto const &data { Chain.data };
    for( auto const &fitting : Fittings ) {
        auto const part { catenary::cantilever_to_scene( fitting, 0.0 ) };
        auto entry { "node " + text_number( data.range_max < 0.0 ? 120.0 : std::min( data.range_max, 120.0 ), 1 ) + " " + text_number( data.range_min, 1 )
            + " none model 0 0 0 0 " + catalog->models() + fitting.part + ".t3d " + cord_fitting_skin( Damage )
            + " angles " + text_number( part.angles[ 0 ] ) + " " + text_number( part.angles[ 1 ] ) + " " + text_number( part.angles[ 2 ] ) };
        if( part.scale[ 0 ] != 1.0 || part.scale[ 1 ] != 1.0 || part.scale[ 2 ] != 1.0 ) {
            entry += " scale " + text_number( part.scale[ 0 ], 5 ) + " " + text_number( part.scale[ 1 ], 5 ) + " " + text_number( part.scale[ 2 ], 5 );
        }
        entry += " endmodel";
        glm::dvec3 const at { Origin.x + part.offset[ 0 ], Origin.y + part.offset[ 1 ], Origin.z + part.offset[ 2 ] };
        if( auto *model { part_model( entry, at ) }; model != nullptr ) {
            catenary_part_detach( model );
            part_rail_near( model, Chain.file, at );
            Chain.span_parts[ Span ].push_back( model );
        }
    }
}

// linki podwieszające jednej pary uszu Ears (sceneria) do uchwytu na linie nośnej w Top, lina wzdłuż Rope (sceneria); Origin - zero
// układu części. Kausza na górze w płaszczyźnie liny i linki (jak przy wieszakach), druga w tym samym uchu obok wzdłuż sworznia;
// na dole w pionowej płaszczyźnie linki (ZAŁOŻENIE: ucha 7500 bez punktów kierunku)
void
section_hanger_pair( std::array<glm::dvec3, 2> const &Ears, glm::dvec3 const &Top, glm::dvec3 const &Rope, glm::dvec3 const &Origin, vee_cord const &Clamp,
    std::vector<catenary::solid_vertex> &Solid, std::vector<catenary::cantilever_placement> &Fittings ) {
    auto const style { cord_end_style_of( kSectionHangerRadius, false ) };
    auto const rope { section_local( Origin + Rope, Origin ) };
    auto const eye { vee_clamp( Clamp, section_local( Top, Origin ), rope, section_local( ( Ears[ 0 ] + Ears[ 1 ] ) * 0.5, Origin ), Fittings ) };
    for( std::size_t side = 0; side < 2; ++side ) {
        auto const ear { section_local( Ears[ side ], Origin ) };
        auto top { cord_end_at( eye, ear - eye ) };
        if( auto const along { rope - top.into * glm::dot( rope, top.into ) }; glm::length( along ) > 1e-6 ) { top.side = glm::normalize( along ); }
        top.eye = top.eye + glm::cross( top.into, top.side ) * ( style.width * ( static_cast<double>( side ) - 0.5 ) );
        auto path { cord_thimble( cord_end_at( ear, eye - ear ), kSectionHangerRadius, style, Fittings ) };
        auto const upper { cord_thimble( top, kSectionHangerRadius, style, Fittings ) };
        path.insert( path.end(), upper.rbegin(), upper.rend() );
        std::vector<glm::dvec3> scenepath;
        for( auto const &point : path ) { scenepath.push_back( section_scene( point, Origin ) ); }
        add_tube( Solid, scenepath, kSectionHangerRadius );
    }
}

// a section insulator in its span (section_insulator)
struct section_site {
    scene_chain &chain;
    std::size_t number;             // przęsło łańcucha
    TTraction *span;                // jego przęsło; brak - jeszcze nie ma
    section_layout const &layout;
    std::string skin;
    glm::dvec3 a;                   // przewód i lina na obu końcach
    glm::dvec3 b;
    glm::dvec3 ropea;
    glm::dvec3 ropeb;
    double plan;                    // długość w planie
    double height;                  // średnia wysokość konstrukcyjna
    glm::dvec3 along {};            // wzdłuż przewodu
    glm::dvec3 wire {};             // miejsce izolatora na przewodzie
    glm::dvec3 rope {};             // i na linie
    glm::dvec3 ropealong {};        // wzdłuż liny
    double step { 0.0 };            // ułamek przęsła, z którego liczony jest spadek liny
};

glm::dvec3
direction_or( glm::dvec3 const &Way, glm::dvec3 const &Other ) {
    return glm::length( Way ) > 1e-6 ? glm::normalize( Way ) : Other;
}

// lina nośna w ułamku T długości przewodu: z przęsła policzonego wg typu sieci (dokładnie tam, gdzie rysowana), bez niego -
// przybliżenie parabolą (w połowie ok. 1/10 wysokości konstrukcyjnej niżej)
glm::dvec3
section_rope_at( section_site const &Site, double const T ) {
    if( glm::dvec3 point; Site.span != nullptr && catenary_span_point( *Site.span, T * Site.plan, true, point ) ) { return point; }
    return Site.ropea + ( Site.ropeb - Site.ropea ) * T - glm::dvec3 { 0.0, 0.4 * Site.height * T * ( 1.0 - T ), 0.0 };
}

// część bez punktów, z zerem w From, osią -X wzdłuż Direction
void
section_piece( section_site const &Site, std::string const &Part, glm::dvec3 const &From, glm::dvec3 const &Direction ) {
    span_part( Site.chain, Site.number, Part, From, Direction, {}, Site.skin );
}

// 7150 w linie nośnej (karta 0439; zero w otworze od strony "a", drugi otwór w stronę "b" - jak w łańcuchach, w -X) z zaciskami
// 5120 na obu końcach; Rope - miejsce na linie, Direction - wzdłuż niej
void
section_rope_insulator( section_site const &Site, glm::dvec3 const &Rope, glm::dvec3 const &Direction ) {
    auto const start { Rope - Direction * ( 0.5 * kSection7150 ) };
    section_piece( Site, "7150-01", start, Direction );
    section_piece( Site, "5120-01", start, -Direction );
    section_piece( Site, "5120-01", start + Direction * kSection7150, Direction );
}

// 7210 w linie nośnej nad 7230, tak samo ułożony (zero od strony "a"); linki w "V" z par uszu 7230 do uszu 7210
void
section_ceramic_rope( section_site const &Site, std::array<glm::dvec3, 4> const &Eyes, std::vector<catenary::solid_vertex> &Solid ) {
    std::array<glm::dvec3, 2> tops;
    span_part( Site.chain, Site.number, "7210-01", Site.rope - Site.ropealong * ( 0.5 * kSection7210 ), -Site.ropealong, { kSection7210Eyes, tops }, Site.skin );
    for( std::size_t pair = 0; pair < 2; ++pair ) {
        for( std::size_t side = 0; side < 2; ++side ) { add_tube( Solid, { Eyes[ 2 * pair + side ], tops[ pair ] }, kSectionHangerRadius ); }
    }
}

// linki podwieszające w "V": para uszu do uchwytu 5440 na linie, dalej od środka niż uszy (karta 53-0439)
void
section_hangers( section_site const &Site, std::array<glm::dvec3, 4> const &Eyes, catenary::network_definition const *Network, std::vector<catenary::solid_vertex> &Solid ) {
    vee_cord clamp;
    clamp.clamp = vee_clamp_part( Network != nullptr && Network->messenger_wire.area > 0.0 ? Network->messenger_wire.area * 1e6 : 120.0 );
    if( cantilevers() != nullptr ) { read_clamp_eye( cantilevers()->models() + clamp.clamp + ".t3d", clamp.eye ); }
    std::vector<catenary::cantilever_placement> fittings;
    for( std::size_t pair = 0; pair < 2; ++pair ) {
        auto const middle { ( Eyes[ 2 * pair ] + Eyes[ 2 * pair + 1 ] ) * 0.5 };
        auto const out { glm::dot( middle - Site.wire, Site.along ) };
        auto const at { std::clamp( Site.layout.t + ( out + ( out >= 0.0 ? kSectionClampOut : -kSectionClampOut ) ) / Site.layout.length, 0.0, 1.0 ) };
        auto const direction { direction_or( section_rope_at( Site, std::min( 1.0, at + 0.01 ) ) - section_rope_at( Site, std::max( 0.0, at - 0.01 ) ), Site.ropealong ) };
        section_hanger_pair( { Eyes[ 2 * pair ], Eyes[ 2 * pair + 1 ] }, section_rope_at( Site, at ), direction, Site.wire, clamp, Solid, fittings );
    }
    section_cord_fittings( Site.chain, Site.number, fittings, Site.wire, Site.span != nullptr ? static_cast<int>( Site.span->DamageFlag ) : Site.chain.data.state );
}

// druga (dolna) lina nośna w sieciach 32, 35 - przerwa jest w obu linach, więc i ona dostaje 7150 z zaciskami 5120,
// w swoim spadku; linki podwieszające zostają przy górnej (ZAŁOŻENIE: karta 0439 rysuje jedną linę)
void
section_lower_rope( section_site const &Site, catenary::network_definition const *Network ) {
    if( Site.span == nullptr || Network == nullptr || Network->type.messenger_count <= 1 ) { return; }
    auto const lowerat = [ &Site ]( double const T, glm::dvec3 &Point ) { return catenary_span_point( *Site.span, T * Site.plan, true, Point, 1 ); };
    glm::dvec3 lower;
    glm::dvec3 before;
    glm::dvec3 after;
    if( lowerat( Site.layout.t, lower ) && lowerat( std::max( 0.0, Site.layout.t - Site.step ), before ) && lowerat( std::min( 1.0, Site.layout.t + Site.step ), after ) ) {
        section_rope_insulator( Site, lower, direction_or( after - before, Site.ropealong ) );
    }
}

// izolator na swoim miejscu w przęśle, z linami i linkami
void
put_section_insulator( section_site &Site, std::vector<catenary::solid_vertex> &Solid ) {
    auto const &layout { Site.layout };
    auto const &element { *layout.element };
    auto const t { layout.t };
    Site.along = ( Site.b - Site.a ) / layout.length;
    Site.wire = Site.a + ( Site.b - Site.a ) * t;
    Site.rope = section_rope_at( Site, t );
    // kierunek liny przy izolatorze (w planie jak przęsło, spadek z liny po obu stronach)
    Site.step = std::min( 0.5, 0.25 * layout.length ) / layout.length;
    Site.ropealong = direction_or( section_rope_at( Site, std::min( 1.0, t + Site.step ) ) - section_rope_at( Site, std::max( 0.0, t - Site.step ) ), Site.along );
    // element na przewodzie: zero na końcu od strony "a", drugi koniec w stronę "b" (7230: +X modelu w stronę "b", więc -X w stronę "a")
    std::array<glm::dvec3, 4> eyes;
    span_part( Site.chain, Site.number, element.model, Site.wire - Site.along * layout.contact_half, layout.ceramic ? -Site.along : Site.along, { element.eyes, eyes }, Site.skin );
    if( layout.ceramic ) {
        section_ceramic_rope( Site, eyes, Solid );
        return;
    }
    section_rope_insulator( Site, Site.rope, Site.ropealong );
    auto const &type { Site.chain.data.type };
    auto const *network { type.empty() ? nullptr : catenary::types().find( type ) };
    section_hangers( Site, eyes, network, Solid );
    section_lower_rope( Site, network );
}

void
section_insulator( scene_chain &Chain, std::size_t const Span, std::vector<catenary::solid_vertex> &Solid ) {
    auto const &data { Chain.data };
    for( auto const &insulator : data.insulators ) {
        std::array<double, 3> wa;
        std::array<double, 3> wb;
        std::array<double, 3> ra;
        std::array<double, 3> rb;
        bool anchoreda;
        if( bool anchoredb; false == chain_point( Chain, Span, wa.data(), ra.data(), anchoreda ) || false == chain_point( Chain, Span + 1, wb.data(), rb.data(), anchoredb ) ) { return; }
        section_layout layout;
        if( false == section_layout_of( Chain, Span, insulator, wa.data(), wb.data(), layout ) ) { continue; }
        // tekstura: z wpisu izolatora (wymieniony), bez niej - wg stanu drutów łańcucha (Jan 2026-12-02)
        section_site site { Chain, Span, Span < Chain.spans.size() ? Chain.spans[ Span ] : nullptr, layout,
            insulator.skin.empty() ? wire_state_skin( data.state ) : fitting_skin( insulator.skin ),
            { wa[ 0 ], wa[ 1 ], wa[ 2 ] }, { wb[ 0 ], wb[ 1 ], wb[ 2 ] }, { ra[ 0 ], ra[ 1 ], ra[ 2 ] }, { rb[ 0 ], rb[ 1 ], rb[ 2 ] },
            std::hypot( wb[ 0 ] - wa[ 0 ], wb[ 2 ] - wa[ 2 ] ), 0.5 * ( ( ra[ 1 ] - wa[ 1 ] ) + ( rb[ 1 ] - wb[ 1 ] ) ) };
        put_section_insulator( site, Solid );
        return;
    }
}

// izolowane przęsło naprężenia (wpis "isolated start|end"): w przęśle do kotwienia na tym końcu łańcucha izolatory w linie nośnej (każdej)
// i w każdym przewodzie jezdnym, kOverlapInsulatorFromPole od słupa krzyżowego (ZAŁOŻENIE odległości; karta 0060 rysuje tylko „izolację”
// przy K1). Izolator jak w izolatorze sekcyjnym żywicznym: 7150-01 z zaciskami 5120-01 na obu końcach (użytkownik 2026-11-19: „chyba
// będzie spoko”); przęsło nie rysuje przewodów i lin w jego miejscu (dopisek "gap", section_gap_text)
double constexpr kOverlapInsulatorFromPole { 2.0 };

// czy przęsło Span jest przęsłem do kotwienia izolowanego końca łańcucha; Along - środek izolatorów w planie od pierwszego końca przęsła
bool
overlap_insulator_at( scene_chain const &Chain, std::size_t const Span, double const *WireA, double const *WireB, double &Along ) {
    auto const &data { Chain.data };
    auto const points { chain_points( Chain ) };
    for( auto const end : { 0, 1 } ) {
        if( false == data.isolated[ end ] || data.isolated_hidden[ end ] ) { continue; }
        if( auto const &anchor { end == 0 ? data.anchor_start : data.anchor_end }; anchor.empty() || points < 2 || Span != ( end == 0 ? 0 : points - 2 ) ) { continue; }
        auto const plan { std::hypot( WireB[ 0 ] - WireA[ 0 ], WireB[ 2 ] - WireA[ 2 ] ) };
        auto const length { std::max( std::hypot( plan, WireB[ 1 ] - WireA[ 1 ] ), 1e-3 ) };
        // od słupa krzyżowego (koniec przęsła przy podwieszeniu: przy początku łańcucha drugi koniec przęsła, przy końcu - pierwszy);
        // odległość z wpisu ("isolated ... at <m>"), w przęśle co najmniej 0,5 m od obu końców
        auto const from { data.isolated_at[ end ] >= 0.0 ? data.isolated_at[ end ] : kOverlapInsulatorFromPole };
        auto const t { std::clamp( from / length, std::min( 0.5, 0.5 / length ), std::max( 0.5, 1.0 - 0.5 / length ) ) };
        Along = ( end == 0 ? 1.0 - t : t ) * plan;
        return true;
    }
    return false;
}

// jeden izolator: 7150 wycentrowany w punkcie przewodu / liny, w jego kierunku (ze spadkiem), zaciski 5120 na obu końcach
void
overlap_insulator( scene_chain &Chain, std::size_t const Span, glm::dvec3 const &At, glm::dvec3 Along ) {
    if( glm::length( Along ) < 1e-6 ) { return; }
    Along = glm::normalize( Along );
    auto const from { At - Along * ( 0.5 * kSection7150 ) };
    span_part( Chain, Span, "7150-01", from, Along );
    span_part( Chain, Span, "5120-01", from, -Along );
    span_part( Chain, Span, "5120-01", from + Along * kSection7150, Along );
}

// izolatory w miejscu T (część długości Plan w planie) przęsła policzonego wg typu sieci: każda lina nośna i każdy
// przewód jezdny osobno; false - przęsło bez typu sieci albo bez kształtu
bool
typed_overlap_insulators( scene_chain &Chain, std::size_t const Span, double const T, double const Plan ) {
    auto const *span { Span < Chain.spans.size() ? Chain.spans[ Span ] : nullptr };
    auto const *type { Chain.data.type.empty() ? nullptr : catenary::types().find( Chain.data.type ) };
    if( span == nullptr || type == nullptr ) { return false; }
    auto const step { std::min( 0.5, 0.25 * Plan ) / Plan };
    auto placed { false };
    for( auto const messenger : { true, false } ) {
        if( messenger && contact_only_span( Chain, Span ) ) { continue; }
        auto const count { messenger ? type->type.messenger_count : type->type.contact_count };
        for( int k = 0; k < count; ++k ) {
            glm::dvec3 at;
            glm::dvec3 before;
            glm::dvec3 after;
            if( false == catenary_span_point( *span, T * Plan, messenger, at, k )
                || false == catenary_span_point( *span, std::max( 0.0, T - step ) * Plan, messenger, before, k )
                || false == catenary_span_point( *span, std::min( 1.0, T + step ) * Plan, messenger, after, k ) ) { continue; }
            overlap_insulator( Chain, Span, at, after - before );
            placed = true;
        }
    }
    return placed;
}

void
overlap_insulators( scene_chain &Chain, std::size_t const Span, std::vector<catenary::solid_vertex> & ) {
    std::array<double, 3> wa;
    std::array<double, 3> wb;
    std::array<double, 3> ra;
    std::array<double, 3> rb;
    bool anchoreda;
    if( bool anchoredb; false == chain_point( Chain, Span, wa.data(), ra.data(), anchoreda ) || false == chain_point( Chain, Span + 1, wb.data(), rb.data(), anchoredb ) ) { return; }
    double along { 0.0 };
    if( false == overlap_insulator_at( Chain, Span, wa.data(), wb.data(), along ) ) { return; }
    auto const plan { std::max( std::hypot( wb[ 0 ] - wa[ 0 ], wb[ 2 ] - wa[ 2 ] ), 1e-3 ) };
    auto const t { along / plan };
    if( typed_overlap_insulators( Chain, Span, t, plan ) ) { return; }
    // przęsło bez typu sieci: w linii prostej między końcami, po jednym na linę i na przewody (jak dawne bryły)
    glm::dvec3 const a { wa[ 0 ], wa[ 1 ], wa[ 2 ] };
    glm::dvec3 const b { wb[ 0 ], wb[ 1 ], wb[ 2 ] };
    glm::dvec3 const ropea { ra[ 0 ], ra[ 1 ], ra[ 2 ] };
    glm::dvec3 const ropeb { rb[ 0 ], rb[ 1 ], rb[ 2 ] };
    overlap_insulator( Chain, Span, a + ( b - a ) * t, b - a );
    overlap_insulator( Chain, Span, ropea + ( ropeb - ropea ) * t, ropeb - ropea );
}

// robi od nowa przęsło k łańcucha (przy podwieszeniu przesuniętym w edytorze tylko dwa przęsła przy nim)
void rebuild_span_only( scene_chain &Chain, std::size_t const Span );
void reassemble( std::size_t const Index );

// robi od nowa przęsło k łańcucha; gdy łańcuch ma odciągi sieci, najpierw lina nośna w ich miejscu (zależy od podwieszeń całej
// rozpiętości), a zmienione odciągi - złożone od nowa razem z przęsłami przy nich
void
rebuild_span( scene_chain &Chain, std::size_t const Span ) {
    auto const changed { pulloff_ropes( Chain ) };
    rebuild_span_only( Chain, Span );
    if( changed.empty() ) { return; }
    auto const offset { Chain.data.anchor_start.empty() ? 0u : 1u };
    for( auto const index : changed ) {
        if( loading().initialized ) { reassemble( index ); }
        auto const found { std::ranges::find( Chain.data.suspensions, Suspensions[ index ].data.name ) };
        if( found == Chain.data.suspensions.end() ) { continue; }
        auto const point { static_cast<std::size_t>( found - Chain.data.suspensions.begin() ) + offset };
        if( point > 0 && point - 1 != Span ) { rebuild_span_only( Chain, point - 1 ); }
        if( point != Span ) { rebuild_span_only( Chain, point ); }
    }
}

// ---- tablice numerowe konstrukcji wsporczych (BN-69/9317-75, użytkownik 2026-12-17) ----------------------------------------------
double constexpr kNumberPlateAbove { 1.50 };        // środek tablicy nad główką szyny: słupy indywidualne (norma: ok. 1500 mm)
double constexpr kNumberPlateGantryAbove { 1.52 };  // słupy bramek (karta 23-0092: 1520 mm)
double constexpr kNumberPlateOff { 0.003 };         // tablica przed licem (malowana wprost na nim)

// kubełek połysku farby wg tekstury słupa (catenary_solid::paint): nowe błyszczy, stare i najstarsze pośrodku (odmalowywane), reszta -
// przejściowe i betony (użytkownik 2026-12-17: betony wszystkie tak samo matowe) - matowa
std::size_t
paint_gloss( std::string_view const Skin ) {
    if( Skin.find( "_new" ) != std::string_view::npos ) { return 0; }
    if( Skin.find( "_old" ) != std::string_view::npos || Skin.find( "extreme" ) != std::string_view::npos ) { return 1; }
    return 2;
}

// tablica Number na licu konstrukcji: Foot - oś na wysokości główki szyny, Toward - poziomo do lica, Face - lico od osi, Above - środek
// nad główką szyny
void
number_plate_on( catenary::pole_number const &Number, glm::dvec3 const &Foot, glm::dvec3 Toward, double const Face, double const Above,
                 std::size_t const Gloss, std::array<std::vector<catenary::solid_vertex>, kPaintLooks> &Paint ) {
    Toward.y = 0.0;
    if( false == Number.set() || glm::length( Toward ) < 1e-6 ) { return; }
    Toward = glm::normalize( Toward );
    glm::dvec3 const up { 0.0, 1.0, 0.0 };
    auto const right { glm::cross( -Toward, up ) };
    auto const center { Foot + up * Above + Toward * ( Face + kNumberPlateOff ) };
    auto const vec = []( glm::dvec3 const &V ) { return catenary::vec3 { V.x, V.y, V.z }; };
    catenary::build_number_plate( Number, { vec( center ), vec( right ), vec( up ), vec( Toward ) }, Paint[ Gloss ], Paint[ 3 + Gloss ] );
}

// głębokość słupa (od toru w głąb) na wysokości Above nad główką szyny, ze zbieżności; bez danych ZAŁOŻENIE 0,20 m
double
pole_depth_at( catenary::cantilever_pole const &Pole, double const Above ) {
    auto depth { Pole.depth_top };
    if( Pole.length > 0.0 ) {
        auto const share { std::clamp( ( Above - ( Pole.top - Pole.length ) ) / Pole.length, 0.0, 1.0 ) };
        depth = std::lerp( Pole.depth_base, Pole.depth_top, share );
    }
    return depth > 0.0 ? depth : 0.20;
}

// tablica słupa, który stawia podwieszenie Index (wpis z numerem), na licu od toru
void
pole_number_plate( std::size_t const Index, std::array<std::vector<catenary::solid_vertex>, kPaintLooks> &Paint ) {
    auto const &data { Suspensions[ Index ].data };
    auto const *catalog { cantilevers() };
    if( catalog == nullptr || false == data.number.set() || false == data.has_pole || false == data.has_at || pole_group( Index ).front() != Index ) { return; }
    auto const *pole { catalog->pole( data.pole_type ) };
    if( pole == nullptr || false == pole->drop.empty() || pole->gantry ) { return; }
    glm::dvec3 const foot { data.pole[ 0 ], data.pole[ 1 ] - data.pole_lift, data.pole[ 2 ] };
    // jak stoi model słupa: rozstawiony wysięgnik idzie od swojego mocowania na konsoli, nie od osi słupa (tablica skręcała do drutu)
    glm::dvec3 const toward { data.at[ 0 ] - ( data.has_spread ? data.spread[ 0 ] : data.pole[ 0 ] ), 0.0, data.at[ 2 ] - ( data.has_spread ? data.spread[ 2 ] : data.pole[ 2 ] ) };
    auto const skin { data.pole_skin.empty() ? pole->skin : data.pole_skin };
    // nad główką szyny, także na podniesionym słupie (zbieżność słupa liczona od jego własnego zera)
    number_plate_on( data.number, foot, toward, 0.5 * pole_depth_at( *pole, kNumberPlateAbove - data.pole_lift ), kNumberPlateAbove, paint_gloss( skin ), Paint );
}

// tablice bramki na obu nogach, od wewnątrz (licem do drugiej nogi; użytkownik 2026-12-17)
void
gantry_number_plates( scene_gantry const &Gantry, std::array<std::vector<catenary::solid_vertex>, kPaintLooks> &Paint ) {
    auto const &data { Gantry.data };
    auto const *catalog { cantilevers() };
    if( catalog == nullptr || false == data.number.set() || data.masts[ 1 ].empty() ) { return; }
    for( int k = 0; k < 2; ++k ) {
        auto const *mast { catalog->mast( data.masts[ k ] ) };
        glm::dvec3 const foot { data.points[ k ][ 0 ], data.points[ k ][ 1 ], data.points[ k ][ 2 ] };
        glm::dvec3 const other { data.points[ 1 - k ][ 0 ], data.points[ 1 - k ][ 1 ], data.points[ 1 - k ][ 2 ] };
        auto const face { mast != nullptr && mast->length > 0.0 ? 0.5 * mast->length : 0.25 };
        number_plate_on( data.number, foot, other - foot, face, kNumberPlateGantryAbove, paint_gloss( data.skin ), Paint );
    }
}

// bryły zbierane do przęsła (attach_span_solids)
struct span_solids {
    std::vector<catenary::solid_vertex> copper;
    std::array<std::vector<catenary::solid_vertex>, kRopeLooks> steel;   // wg kubełka stali (kRopeLooks)
    std::vector<catenary::vec3> lines;
    std::array<std::vector<catenary::solid_vertex>, kPaintLooks> paint;
};

// linki proceduralne podwieszenia i tablice numerowe jego słupa
void
add_suspension_solids( std::size_t const Index, span_solids &Solids ) {
    auto const &own { Suspensions[ Index ] };
    Solids.copper.insert( Solids.copper.end(), own.copper.begin(), own.copper.end() );
    auto &into { Solids.steel[ std::min( own.steel_look, kRopeLooks - 1 ) ] };
    into.insert( into.end(), own.steel.begin(), own.steel.end() );
    Solids.lines.insert( Solids.lines.end(), own.cord_lines.begin(), own.cord_lines.end() );
    // tablica numerowa słupa, a na pierwszym zwisie bramki w łańcuchu - tablice bramki
    if( false == CatenarySettings.pole_numbers ) { return; }
    pole_number_plate( Index, Solids.paint );
    if( auto const *gantry { suspension_gantry( own.data ) }; gantry != nullptr && gantry->data.number.set() && gantry_guy_carrier( *gantry ) == Index ) { gantry_number_plates( *gantry, Solids.paint ); }
}

// pierwszy i ostatni punkt łańcucha, których linki rysuje przęsło Span: jego początek, a w ostatnim przęśle i koniec. Między podwieszeniami
// w jednym miejscu (0167 i uchwyt liny nad nim) przęsła nie ma: linki stojącego przed nim rysuje następne
std::pair<std::size_t, std::size_t>
points_of_span( scene_chain const &Chain, std::size_t const Span ) {
    auto first { Span };
    while( first > 0 && Chain.spans[ first - 1 ] == nullptr ) { --first; }
    if( auto const drawn = []( TTraction const *Other ) { return Other != nullptr; }; std::ranges::any_of( Chain.spans | std::views::drop( Span + 1 ), drawn ) ) { return { first, Span }; }
    return { first, Chain.spans.size() };
}

// bryły dołączone do przęsła: zapamiętane (liny kotwień, łączniki, uszynienie...) i linki proceduralne wysięgników (Cu 9811) w kolorze
// przewodów - podwieszenia na początku przęsła, a ostatniego w łańcuchu w przęśle przed nim. Linki zmieniają się ze złożeniem podwieszeń
// (przy wczytaniu podwieszenia składają się po przęsłach), więc dołączane osobno, bez przebudowy przęsła
void
attach_span_solids( scene_chain &Chain, std::size_t const Span ) {
    if( Span >= Chain.spans.size() || Chain.spans[ Span ] == nullptr ) { return; }
    span_solids solids;
    auto &[ copper, steel, lines, paint ] { solids };
    auto const offset { Chain.data.anchor_start.empty() ? 0u : 1u };
    auto const [ first, last ] { points_of_span( Chain, Span ) };
    for( auto point { first }; point <= last; ++point ) {
        if( point < offset || point - offset >= Chain.data.suspensions.size() ) { continue; }
        auto const index { suspension_named( Chain.file, Chain.data.suspensions[ point - offset ] ) };
        if( index < Suspensions.size() && false == Suspensions[ index ].removed ) { add_suspension_solids( index, solids ); }
    }
    // sama lina nośna (Jan 2026-12-06): przęsło-nosiciel leży kCarrierDrop niżej, lina (i wieszaki) jako bryła dołączona na swoim miejscu
    if( Chain.data.dismantled == 5 ) { catenary_span_messenger_solid( *Chain.spans[ Span ], kCarrierDrop, Chain.data.dismantled_hangers, copper ); }
    // linki stalowe razem z liną kotwienia (kolor stali)
    if( Span < Chain.span_rope.size() ) { steel[ 0 ].insert( steel[ 0 ].begin(), Chain.span_rope[ Span ].begin(), Chain.span_rope[ Span ].end() ); }
    for( std::size_t look = 1; Span < Chain.span_rope_aged.size() && look < kRopeLooks; ++look ) {
        auto const &aged { Chain.span_rope_aged[ Span ][ look - 1 ] };
        steel[ look ].insert( steel[ look ].begin(), aged.begin(), aged.end() );
    }
    if( Span < Chain.span_copper.size() ) { copper.insert( copper.end(), Chain.span_copper[ Span ].begin(), Chain.span_copper[ Span ].end() ); }
    static std::array<std::vector<catenary::solid_vertex>, kAluStates> const none;
    auto const &alu { Span < Chain.span_alu.size() ? Chain.span_alu[ Span ] : none };
    // także pusto: linki mogły zniknąć (podwieszenie złożone od nowa bez nich)
    catenary_span_attach( *Chain.spans[ Span ], steel, copper, alu, lines, paint );
}

// przęsła łańcuchów przy podwieszeniu Index z bryłami dołączonymi od nowa (sam numer słupa zmieniony: tablica numerowa)
void
reattach_around( std::size_t const Index ) {
    if( Index >= Suspensions.size() ) { return; }
    auto const &suspension { Suspensions[ Index ] };
    if( suspension.data.name.empty() ) { return; }
    for( auto &chain : Chains ) {
        if( chain.removed || chain.file != suspension.file ) { continue; }
        auto const found { std::ranges::find( chain.data.suspensions, suspension.data.name ) };
        if( found == chain.data.suspensions.end() ) { continue; }
        auto const point { static_cast<std::size_t>( found - chain.data.suspensions.begin() ) + ( chain.data.anchor_start.empty() ? 0u : 1u ) };
        if( point > 0 ) { attach_span_solids( chain, point - 1 ); }
        auto drawing { point };
        while( drawing < chain.spans.size() && chain.spans[ drawing ] == nullptr ) { ++drawing; }
        attach_span_solids( chain, drawing );
    }
}

void span_extras( scene_chain &Chain, std::size_t const Span );

// samo przęsło (wpis node traction) od nowa, bez części przy nim; false - przęsła nie ma
// rozebrana sieć (użytkownik 2026-11-23: uszynienia i przewody wzmacniające zostają na słupach): przęsło tylko jako nosiciel ich lin
// (bryły dołączone do przęsła). Leży 10 m pod przewodem, czyli pod szynami - pantograf szuka drutu nad sobą, więc go nie złapie; przewody
// i lina w całości w przerwie (nie rysują się), bez zasilacza. Puste - łańcuch bez typu sieci (bez brył) albo bez punktów

std::string span_body( scene_chain const &Chain, std::size_t const Span );

// punkt drutu przęsła (trzy liczby z wpisu) przesunięty w dół; false - nie ma go
bool
read_lowered_point( std::istream &Input, std::string &Point ) {
    std::array<double, 3> xyz;
    if( false == static_cast<bool>( Input >> xyz[ 0 ] >> xyz[ 1 ] >> xyz[ 2 ] ) ) { return false; }
    xyz[ 1 ] -= kCarrierDrop;
    Point = point_text( xyz.data() );
    return true;
}

// reszta wpisu przęsła bez bieżni wspólnej z prawdziwymi przęsłami; dolna lina kotwienia ("rope2") też w dół
bool
carrier_rest( std::string const &Rest, std::string &Kept ) {
    std::istringstream words { Rest };
    for( std::string word; words >> word; ) {
        if( word == "parallel" ) { words >> word; continue; }
        Kept += ( Kept.empty() ? "" : " " ) + word;
        if( word != "rope2" ) { continue; }
        std::string end;
        std::string point;
        words >> end;
        if( false == read_lowered_point( words, point ) ) { return false; }
        Kept += " " + end + " " + point;
    }
    return true;
}

// druty przęsła w całości w przerwie, Plan - jego długość w planie z zapasem
std::string
carrier_gap( double const Plan ) {
    return std::format( " gap contact -1 {0} gap messenger -1 {0}", text_number( Plan, 3 ) );
}

// przęsło jak całe (Full - jego wpis), przesunięte w dół i w przerwie; punkty i reszta wpisu. false - Full nie do rozebrania
bool
lowered_span( std::string const &Full, std::string &Text ) {
    std::istringstream lines { Full };
    std::string line;
    if( false == static_cast<bool>( std::getline( lines, line ) ) ) { return false; }
    for( int point = 0; point < 4; ++point ) {
        if( false == static_cast<bool>( std::getline( lines, line ) ) ) { return false; }
        std::istringstream values { line };
        std::string lowered;
        if( false == read_lowered_point( values, lowered ) ) { return false; }
        Text += lowered + "\n";
    }
    std::string rest;
    std::string kept;
    std::getline( lines, rest );
    if( false == carrier_rest( rest, kept ) ) { return false; }
    Text += kept;
    return true;
}

std::string
carrier_body( scene_chain const &Chain, std::size_t const Span ) {
    auto const &data { Chain.data };
    if( data.type.empty() || Span + 1 >= chain_points( Chain ) ) { return {}; }
    std::array<double, 3> wirea;
    std::array<double, 3> wireb;
    std::array<double, 3> ropea;
    std::array<double, 3> ropeb;
    bool anchoreda;
    std::string const head { std::format( "none 0 0 {} {} {} {}\n", text_number( data.resistivity, 4 ), data.material, text_number( data.thickness, 2 ), data.state ) };
    // sama lina nośna (Jan 2026-12-06: lina nie trafiała w uchwyty, wieszaków nie było): przęsło dokładnie jak całe (wieszaki, naciąg,
    // rozstaw, odciągi), tylko bez zasilania, przesunięte w dół i w całości w przerwie - lina z wieszakami bierze z niego kształt
    std::string lowered;
    if( data.dismantled == 5 && false == lowered_span( span_body( Chain, Span ), lowered ) ) { return {}; }
    if( bool anchoredb; false == chain_point( Chain, Span, wirea.data(), ropea.data(), anchoreda ) || false == chain_point( Chain, Span + 1, wireb.data(), ropeb.data(), anchoredb ) ) { return {}; }
    auto const gap { carrier_gap( std::hypot( wireb[ 0 ] - wirea[ 0 ], wireb[ 2 ] - wirea[ 2 ] ) + 1.0 ) };
    if( data.dismantled == 5 ) { return head + lowered + gap; }
    std::string body { head };
    for( auto *point : { &wirea, &wireb, &ropea, &ropeb } ) {
        ( *point )[ 1 ] -= kCarrierDrop;
        body += point_text( point->data() ) + "\n";
    }
    body += std::format( "{} 0 {} {} vis type {}", text_number( data.hangers[ 0 ], 3 ), static_cast<int>( data.hangers[ 2 ] ), text_number( data.hangers[ 3 ], 3 ), data.type );
    return body + gap;
}

// części przęsła usunięte (także z listy klikalnych modeli odłączników)
void
drop_span_parts( std::vector<TAnimModel *> &Parts ) {
    for( auto *part : Parts ) {
        disconnector_state().parts.erase( part );
        catenary_part_delete( part );
    }
    Parts.clear();
}

// przęsło bez długości: odciąg i wysięgnik samej liny nad nim na jednym słupie, przewody w obu w tym samym punkcie. Nie powstaje -
// sąsiednie przęsła schodzą się w tym punkcie i łączą ze sobą (TTraction::TestPoint nie odróżniłby jego końców)
bool
span_without_length( scene_chain const &Chain, std::size_t const Span ) {
    std::array<double, 3> wirea;
    std::array<double, 3> wireb;
    std::array<double, 3> rope;
    bool anchored;
    return Span + 1 < chain_points( Chain )
        && chain_point( Chain, Span, wirea.data(), rope.data(), anchored ) && chain_point( Chain, Span + 1, wireb.data(), rope.data(), anchored )
        && std::hypot( wireb[ 0 ] - wirea[ 0 ], wireb[ 1 ] - wirea[ 1 ], wireb[ 2 ] - wirea[ 2 ] ) < 0.01;
}

// the contact wires between the masts of a section break hang on the droppers, so they have no sag of their own and bend smoothly halfway, where they
// begin to rise to the mast they are lifted at
void
bend_break_wires( scene_chain const &Chain, std::size_t const Span ) {
    if( Chain.spans[ Span ] == nullptr ) { return; }
    for( std::size_t end = 0; end < 2; ++end ) {
        auto const met { section_break_at( Chain, end ) };
        if( false == met.has_value() || Span < met->pole || Span > met->pole + 1 ) { continue; }
        std::array<std::array<double, 3>, 3> wires;
        for( std::size_t point = 0; point < 3; ++point ) {
            if( false == chain_wire( Chain, met->pole + point, wires[ point ].data() ) ) { return; }
        }
        auto const slope = [ &wires ]( std::size_t const From ) {
            auto const &a { wires[ From ] };
            auto const &b { wires[ From + 1 ] };
            return ( b[ 1 ] - a[ 1 ] ) / std::max( 1.0, std::hypot( b[ 0 ] - a[ 0 ], b[ 2 ] - a[ 2 ] ) );
        };
        auto const bend { slope( 1 ) - slope( 0 ) };
        catenary_span_bends( *Chain.spans[ Span ], Span == met->pole ? 0.0 : bend, Span == met->pole ? bend : 0.0 );
        return;
    }
}

// what the insulators in the wires at a section break of the chain take up, with some room: from the mast on, both ends of it in the plan
std::optional<std::pair<glm::dvec2, glm::dvec2>>
break_insulator_room( scene_chain const &Chain, std::size_t const End ) {
    auto const met { section_break_at( Chain, End ) };
    std::array<double, 3> wa;
    std::array<double, 3> wb;
    if( false == met.has_value() || false == chain_wire( Chain, met->insulated, wa.data() ) || false == chain_wire( Chain, met->insulated + 1, wb.data() ) ) { return std::nullopt; }
    if( double along { 0.0 }; false == break_insulator_at( Chain, met->insulated, wa.data(), wb.data(), along ) ) { return std::nullopt; }
    if( End != 0 ) { std::swap( wa, wb ); }
    // on the side of the mast a clamp, on the other one the equaliser with the pair of wires
    glm::dvec2 const mast { wa[ 0 ], wa[ 2 ] };
    auto const away { glm::normalize( glm::dvec2 { wb[ 0 ], wb[ 2 ] } - mast ) };
    double constexpr margin { 0.10 };       // m
    return std::pair { mast + away * std::max( 0.0, kBreakFromPole - kBreakRopeHalf - margin ), mast + away * ( kBreakFromPole + break_insulator_half( Chain ) + kBreakEqualiserReach + margin ) };
}

// the droppers of the span beside the insulators in the wires of a chain which meets this one at a section break: moved off them (Jan 2027-01-01: they
// went through the insulator, and one joined the sections over it)
void
clear_break_insulators( scene_chain const &Chain, std::size_t const Span ) {
    if( Chain.spans[ Span ] == nullptr || Chain.data.name.empty() ) { return; }
    auto const &path { *Chain.spans[ Span ] };
    glm::dvec2 const from { path.SceneryPoint( 0 ).x, path.SceneryPoint( 0 ).z };
    auto const run { glm::dvec2 { path.SceneryPoint( 1 ).x, path.SceneryPoint( 1 ).z } - from };
    auto const plan { glm::length( run ) };
    if( plan < 1.0 ) { return; }
    auto const way { run / plan };
    for( auto const &other : Chains ) {
        if( other.removed || &other == &Chain || other.file != Chain.file ) { continue; }
        for( std::size_t end = 0; end < 2; ++end ) {
            if( other.data.section_break[ end ].other != Chain.data.name ) { continue; }
            auto const room { break_insulator_room( other, end ) };
            if( false == room.has_value() ) { continue; }
            auto const first { glm::dot( room->first - from, way ) };
            auto const last { glm::dot( room->second - from, way ) };
            if( std::max( first, last ) < 0.0 || std::min( first, last ) > plan ) { continue; }
            catenary_span_keep_clear( *Chain.spans[ Span ], std::min( first, last ), std::max( first, last ) );
        }
    }
}

bool
make_span( scene_chain &Chain, std::size_t const Span ) {
    if( Span >= Chain.spans.size() ) { return false; }
    if( Chain.span_parts.size() < Chain.spans.size() ) { Chain.span_parts.resize( Chain.spans.size() ); }
    drop_span_parts( Chain.span_parts[ Span ] );
    // rozebrana sieć: zamiast przęsła sam nosiciel lin uszynienia i przewodu wzmacniającego (bez drutów, styku i prądu)
    std::string body;
    if( false == span_without_length( Chain, Span ) ) { body = Chain.data.dismantled > 0 ? carrier_body( Chain, Span ) : span_body( Chain, Span ); }
    // przęsło już stoi (edytor): wczytane od nowa w miejscu, bez nowego fragmentu w banku geometrii sekcji
    // (to w GL 4.6 przesyłało całą sekcję na kartę co klatkę przy przeciąganiu suwaka - Jan 2026-11-06)
    if( auto const reloaded { loading().initialized && false == body.empty() && Chain.spans[ Span ] != nullptr
                           && catenary_span_reload( Chain.spans[ Span ], span_name( Chain, Span ), body ) }; false == reloaded ) {
        if( Chain.spans[ Span ] != nullptr ) {
            catenary_span_delete( Chain.spans[ Span ] );
            Chain.spans[ Span ] = nullptr;
        }
        if( body.empty() ) { return false; }
        auto const spanstart { std::chrono::steady_clock::now() };
        Chain.spans[ Span ] = catenary_span_create( span_name( Chain, Span ), Chain.data.range_max, Chain.data.range_min, body, loading().initialized );
        if( false == loading().initialized ) { loadTiming().spans += seconds_since( spanstart ); }
    }
    // behind P1 of a section break the droppers of the messenger wire hold the contact wires of the other chain (section_break_parts())
    if( auto const start { section_break_at( Chain, 0 ) }; start.has_value() && start->insulated == Span && Chain.spans[ Span ] != nullptr ) { catenary_span_undropped( *Chain.spans[ Span ] ); }
    bend_break_wires( Chain, Span );
    clear_break_insulators( Chain, Span );
    measure_spans( Chain );
    return Chain.spans[ Span ] != nullptr;
}

void
rebuild_span_only( scene_chain &Chain, std::size_t const Span ) {
    if( make_span( Chain, Span ) ) { span_extras( Chain, Span ); }
}

// części i bryły przy przęśle (liny kotwień, kotwienie środkowe, łączniki, izolatory, uszynienie): stawiane od nowa na przęśle, które
// już stoi - części liczone z kształtu liny zależą od przęseł sąsiednich, więc stawiane, gdy te już są
// zaciski połączeń prądowych z modeli (6601 / 6605) jako części przęsła; tekstura drobnicy wg stanu drutów łańcucha, z bliska
void
connector_clamp_models( scene_chain &Chain, std::size_t const Span, connector_clamps const &Clamps ) {
    auto const *catalog { cantilevers() };
    if( catalog == nullptr || Span >= Chain.span_parts.size() ) { return; }
    glm::dvec3 const up { 0.0, 1.0, 0.0 };
    for( auto const &clamp : Clamps ) {
        glm::dvec3 along { clamp.along.x, 0.0, clamp.along.z };
        if( glm::length( along ) < 1e-6 ) { continue; }
        along = glm::normalize( along );
        // osie modelu (Blender X, Y, Z) w scenerii; obrócony wokół przewodu - Y i Z odwrócone. Zero modelu tak, żeby środek przewodu
        // w zacisku (clamp_shape) był w osi przewodu
        auto const flip { clamp.flip ? -1.0 : 1.0 };
        std::array<glm::dvec3, 3> const axes { along, glm::cross( up, along ) * flip, up * flip };
        auto const center { clamp_shape_of( clamp.part ).center };
        auto const origin { clamp.at - ( axes[ 0 ] * center.x + axes[ 1 ] * center.y + axes[ 2 ] * center.z ) };
        auto const entry { scene_axes_entry( catalog->models() + clamp.part, cord_fitting_skin( Chain.data.state ), 120.0, 0.0, axes ) };
        if( auto *model3d { part_model( entry, origin ) }; model3d != nullptr ) {
            catenary_part_detach( model3d );
            part_rail_near( model3d, Chain.file, origin );
            Chain.span_parts[ Span ].push_back( model3d );
        }
    }
}

// linka odgromnika do liny nośnej (karty 0683 / 0684, Jan 2026-12-06): uchwyt równoległy na linie przęsła za słupem z odgromnikiem
// (przy ostatnim słupie łańcucha - w przęśle przed nim), "arrester_lead_at" m od słupa w planie (domyślnie 1 m; ujemne - w przęśle po drugiej stronie słupa), w osi liny tak, jak ją rysuje przęsło,
// wzdłuż niej; linka 9812-6 przez drugi otwór uchwytu (wire_2 modelu) w stronę słupa i łukiem do przyłącza odgromnika
void
arrester_lead_at( TTraction const *Drawn, scene_suspension const &Suspension, std::vector<catenary::solid_vertex> &Copper, connector_clamps &Clamps ) {
    if( Drawn == nullptr || false == Suspension.has_arrester_lead || false == Suspension.data.has_at ) { return; }
    glm::dvec3 const pole { Suspension.data.at[ 0 ], Suspension.data.at[ 1 ], Suspension.data.at[ 2 ] };
    auto const plan { std::hypot( Drawn->SceneryPoint( 1 ).x - Drawn->SceneryPoint( 0 ).x, Drawn->SceneryPoint( 1 ).z - Drawn->SceneryPoint( 0 ).z ) };
    // odległość od słupa z wpisu (suwak), w krótkim przęśle najwyżej do jego połowy
    auto const distance { std::min( std::abs( Suspension.data.arrester_lead_at ), 0.5 * plan - 0.2 ) };
    if( distance < 0.3 ) { return; }
    auto const &part { Suspension.arrester_clamp };
    auto const shape { clamp_shape_of( part ) };
    auto const half { shape.known ? shape.half : 0.045 };
    glm::dvec3 at;
    glm::dvec3 ahead;
    if( false == middle_span_at( Drawn, pole, distance / plan, true, -1, at )
     || false == middle_span_at( Drawn, pole, ( distance + 0.2 ) / plan, true, -1, ahead ) ) { return; }
    auto const along { plan_direction( ahead - at ) };     // od słupa w przęsło
    if( glm::length( along ) < 0.5 ) { return; }
    // otwór linki: pod liną (5560 / 5500 / 5570) albo nad nią (5550) - z modelu, bez modelu 3 cm pod liną
    auto const lift { shape.known ? shape.lift : -0.03 };
    auto const barrel { at + glm::dvec3 { 0.0, lift, 0.0 } };
    if( parallel_model( part ) ) { Clamps.emplace_back( part, at, along, false ); }
    else { add_box( Copper, at, along, 2.0 * half, 0.035 ); }
    auto const &lead { Suspension.arrester_lead };
    auto const exit { barrel - along * ( half + kCordStraight ) };
    std::vector points { barrel + along * half, barrel - along * half };
    auto const arc { stiff_cable( exit, along * -1.0, lead[ 0 ], lead[ 1 ] - lead[ 0 ] ) };
    points.insert( points.end(), arc.begin(), arc.end() );
    points.push_back( lead[ 1 ] );
    add_tube( Copper, points, 0.0045 );
}

// odgromniki słupów przęsła Span łańcucha: słup na początku przęsła, a ostatni słup łańcucha - w przęśle przed nim
void
arrester_leads( scene_chain const &Chain, std::size_t const Span, std::vector<catenary::solid_vertex> &Copper, connector_clamps &Clamps ) {
    if( Span >= Chain.spans.size() || Chain.spans[ Span ] == nullptr ) { return; }
    auto const offset { Chain.data.anchor_start.empty() ? 0u : 1u };
    auto const &names { Chain.data.suspensions };
    // przęsło słupa nr Point łańcucha: za nim (ostatni - przed nim), z ujemnym "arrester_lead_at" to po drugiej stronie, jeśli jest
    auto const span_of = [ &Chain, offset ]( std::size_t const Point, double const At ) {
        auto const after { Point + offset };
        auto const hasafter { after < Chain.spans.size() };
        auto const hasbefore { after >= 1 && after - 1 < Chain.spans.size() };
        auto const usual { hasafter ? after : after - 1 };
        if( At >= 0.0 ) { return usual; }
        if( hasafter && hasbefore ) { return usual == after ? after - 1 : after; }
        return usual;
    };
    for( std::size_t point = ( Span > offset ? Span - offset - 1 : 0 ); point < names.size() && point + offset <= Span + 1; ++point ) {
        auto const index { suspension_named( Chain.file, names[ point ] ) };
        if( index >= Suspensions.size() || span_of( point, Suspensions[ index ].data.arrester_lead_at ) != Span ) { continue; }
        arrester_lead_at( Chain.spans[ Span ], Suspensions[ index ], Copper, Clamps );
    }
}

// lina urządzeń naprężających przęsła do kotwienia, rysowana z bliska (bryła proceduralna); starzona - do Aged
void
add_anchor_ropes( scene_chain const &Chain, std::size_t const Span, std::vector<catenary::solid_vertex> &Rope, std::array<std::vector<catenary::solid_vertex>, kRopeLooks - 1> &Aged ) {
    auto const &data { Chain.data };
    auto const ends { chain_points( Chain ) };
    for( auto const *name : { Span == 0 ? &data.anchor_start : nullptr, Span + 2 == ends ? &data.anchor_end : nullptr,
                              Span == 0 ? &data.anchor_start_contact : nullptr, Span + 2 == ends ? &data.anchor_end_contact : nullptr } ) {
        if( name == nullptr || name->empty() ) { continue; }
        if( auto const *anchor { anchor_named( Chain.file, *name ) }; anchor != nullptr && anchor->solved ) {
            // stal liny wg tekstury osprzętu kotwienia (użytkownik 2026-12-19: starzała się tylko nowa)
            auto &into { anchor->rope_look == 0 ? Rope : Aged[ std::min( anchor->rope_look, kRopeLooks - 1 ) - 1 ] };
            into.insert( into.end(), anchor->rope.begin(), anchor->rope.end() );
        }
    }
}

// a section break being drawn over one span of a chain (cards 0431 - 0435): the insulators, the droppers of its contact wires from the messenger
// wire of the other chain, the cords between the wires of one section and the clamps at the end of the wires
class break_drawing {
public:
    break_drawing( scene_chain &Drawn, std::size_t const Number, break_layout const &Met, std::vector<catenary::solid_vertex> &Steel, std::vector<catenary::solid_vertex> &Copper, connector_clamps &Clamps )
        : chain { Drawn }, span { Number }, met { Met }, other { break_other( Drawn, Met.end ) }, steel { Steel }, copper { Copper }, clamps { Clamps } {
        std::array<double, 3> wire;
        known = chain_wire( chain, met.pole, wire.data() );
        first = { wire[ 0 ], wire[ 1 ], wire[ 2 ] };
        known = known && chain_wire( chain, met.pole + 2, wire.data() );
        second = { wire[ 0 ], wire[ 1 ], wire[ 2 ] };
        length = std::hypot( second.x - first.x, second.z - first.z );
        known = known && length > 10.0 && chain.spans[ span ] != nullptr;
        if( known ) { way = plan_direction( second - first ); }
    }

    void draw() {
        if( false == known ) { return; }
        if( span == met.insulated ) { insulators(); }
        if( span == met.clamped ) { clamped_end(); }
        if( met.end == 0 ) {
            // P1, the outgoing chain: a cord from its messenger wire behind the insulator, a dropper of the lifted wires
            cord( first + way * kCordFromPole, true );
            dropper( first + way * ( single_contact( chain ) ? kDropperFromPole : kDoubleFirst ), false );
            return;
        }
        // the incoming chain: its cord before P1, and the wires past P1 on the messenger wire of the other chain
        cord( first - way * kCordFromPole, true );
        auto const step { single_contact( chain ) ? kSingleStep : kDoubleStep };
        auto const start { single_contact( chain ) ? kSingleFirst : kDoubleFirst };
        auto const last { 0.5 * length - 0.5 };
        auto const count { std::max( 1, static_cast<int>( std::ceil( ( last - start ) / step - 1e-6 ) ) ) };
        for( int k = 0; k <= count; ++k ) { dropper( first + way * std::lerp( start, last, static_cast<double>( k ) / count ), true, static_cast<std::size_t>( k ) ); }
        dropper( second - way * ( single_contact( chain ) ? kDropperFromPole : kDoubleFirst ), true );
    }

private:
    // m, from the masts (cards 0071 - 0075; the droppers near the masts a little farther than there, past the insulators)
    static double constexpr kCordFromPole { 2.7 };
    static double constexpr kDropperFromPole { 1.9 };
    static double constexpr kSingleFirst { 3.5 };
    static double constexpr kSingleStep { 8.0 };
    static double constexpr kDoubleFirst { 2.3 };
    static double constexpr kDoubleStep { 4.0 };
    static double constexpr kBreakWireRadius { 0.0056 }; // m, Djp 100
    static double constexpr kDropperInsulator { 0.17 };  // m, the insulator 7120
    static double constexpr kInsulatorRim { 0.016 };     // m, the rim of the hole of its upper lug over its zero
    static double constexpr kInsulatorPin { 0.0025 };    // m, a thimble on its lower pin: the insert rests on the top of the pin
    static double constexpr kEyeBar { 0.0055 };          // m, the bar of the eye of a clamp from the middle of its hole
    static double constexpr kContactClampEye { 0.0475 }; // m, the eye of 5420 over the contact wire
    static double constexpr kCordTail { 0.07 };          // m, a cord from the sleeve of a thimble to where it runs alone

    static glm::dvec3 middle_of( std::vector<glm::dvec3> const &Wires ) {
        glm::dvec3 sum { 0.0 };
        for( auto const &wire : Wires ) { sum += wire; }
        return sum / static_cast<double>( Wires.size() );
    }
    // the messenger wire over the place: of this chain or of the one met
    std::optional<glm::dvec3> rope_at( glm::dvec3 const &Place, bool const Own ) const {
        auto const &chosen { Own ? chain : *other };
        for( std::size_t index = 0; index < chosen.spans.size(); ++index ) {
            if( chosen.spans[ index ] == nullptr || break_contact_only( chosen, index ) ) { continue; }
            if( auto const cut { connector_cut_of( *chosen.spans[ index ], Place ) }; cut.valid() && glm::length( glm::dvec2 { cut.ropes.front().x - Place.x, cut.ropes.front().z - Place.z } ) < 2.0 ) { return cut.ropes.front(); }
        }
        return std::nullopt;
    }
    connector_cut own_cut( glm::dvec3 const &Place ) const { return connector_cut_of( *chain.spans[ span ], Place ); }

    // a dropper of one of the contact wires of this span, the next one of the pair with each Number; Insulated - from the messenger wire of the other
    // chain, live from the other section
    void dropper( glm::dvec3 const &Place, bool const Insulated, std::size_t const Number = 0 ) {
        auto const cut { own_cut( Place ) };
        if( false == cut.valid() || ( Insulated && other == nullptr ) ) { return; }
        auto const top { rope_at( Place, false == Insulated ) };
        if( false == top.has_value() ) { return; }
        auto const bottom { cut.wires[ Number % cut.wires.size() ] };
        if( top->y - bottom.y < 0.1 ) { return; }
        hang( *top, bottom, cut.along, Insulated );
    }

    // a dropper from the messenger wire at Top to the contact wire at Bottom: the clamps 5440 and 5420, between their eyes a cord on thimbles, with
    // Insulated the insulator 7120 a third of the way down
    void hang( glm::dvec3 const &Top, glm::dvec3 const &Bottom, glm::dvec3 const &Along, bool const Insulated ) {
        std::vector<catenary::cantilever_placement> fittings;
        auto const from { messenger_eye( Top, Bottom, Along, fittings ) };
        auto const to { contact_eye( Top, Bottom, Along, fittings ) };
        auto const reach { glm::length( to - from ) };
        auto const down { ( to - from ) / reach };
        // the thimbles on the bars of the eyes, in the plane of the wire
        cord_end const upperend { from + down * kEyeBar, Along };
        cord_end const lowerend { to - down * kEyeBar, Along };
        if( false == Insulated || reach < 2.0 * kDropperInsulator ) {
            thimbled_cord( upperend, lowerend, Top, fittings );
        }
        else {
            auto const upper { from + down * ( reach / 3.0 ) };
            auto const lower { upper + down * kDropperInsulator };
            // (the model hangs from its zero along its -Y, the pins of its eyes along its X)
            auto const back { -down };
            auto const along { glm::normalize( Along - back * glm::dot( Along, back ) ) };
            auto const across { glm::cross( along, back ) };
            // at the top the thimble goes through the hole of the lug, around its rim; at the bottom it hangs on the pin
            thimbled_cord( upperend, { upper + back * kInsulatorRim, along }, Top, fittings );
            thimbled_cord( { lower + back * kInsulatorPin, across }, lowerend, Top, fittings );
            place_part( "7120-01", upper, { along, back, across }, wire_state_skin( chain.data.state ) );
        }
        section_cord_fittings( chain, span, fittings, Top, chain.data.state );
    }
    // the eye of the clamp 5440 put on the messenger wire at Top, turned towards the dropper
    glm::dvec3 messenger_eye( glm::dvec3 const &Top, glm::dvec3 const &Bottom, glm::dvec3 const &Along, std::vector<catenary::cantilever_placement> &Fittings ) const {
        auto const *network { chain.data.type.empty() ? nullptr : catenary::types().find( chain.data.type ) };
        vee_cord clamp;
        clamp.clamp = vee_clamp_part( network != nullptr && network->messenger_wire.area > 0.0 ? network->messenger_wire.area * 1e6 : 120.0 );
        if( cantilevers() != nullptr ) { read_clamp_eye( cantilevers()->models() + clamp.clamp + ".t3d", clamp.eye ); }
        return section_scene( vee_clamp( clamp, section_local( Top, Top ), section_local( Top + Along, Top ), section_local( Bottom, Top ), Fittings ), Top );
    }
    // the eye of the clamp 5420 put on the contact wire at Bottom
    static glm::dvec3 contact_eye( glm::dvec3 const &Top, glm::dvec3 const &Bottom, glm::dvec3 const &Along, std::vector<catenary::cantilever_placement> &Fittings ) {
        catenary::cantilever_placement placement;
        placement.role = "cord_fitting";
        placement.part = "5420-05";
        auto const at { section_local( Bottom, Top ) };
        auto const along { section_local( Top + Along, Top ) };
        glm::dvec3 const up { 0.0, 0.0, 1.0 };
        auto const across { glm::cross( up, along ) };
        for( int row = 0; row < 3; ++row ) {
            placement.position[ row ] = axis_of( at, row );
            placement.rotation[ row * 3 + 0 ] = axis_of( along, row );
            placement.rotation[ row * 3 + 1 ] = axis_of( across, row );
            placement.rotation[ row * 3 + 2 ] = axis_of( up, row );
        }
        Fittings.push_back( placement );
        return Bottom + glm::dvec3 { 0.0, kContactClampEye, 0.0 };
    }
    // the end of a cord: the middle of its thimble and a direction in the plane of the thimble
    struct cord_end {
        glm::dvec3 eye;
        glm::dvec3 side;
    };
    // a cord between two ends, on a thimble at each of them; too short for them - bare
    void thimbled_cord( cord_end const &From, cord_end const &To, glm::dvec3 const &Origin, std::vector<catenary::cantilever_placement> &Fittings ) {
        auto const style { cord_end_style_of( kSectionHangerRadius, false ) };
        auto const reach { glm::length( To.eye - From.eye ) };
        if( reach < 2.0 * ( catenary_crimp_at( style.tip ) + kCordTail ) ) {
            add_tube( copper, { From.eye, To.eye }, kSectionHangerRadius );
            return;
        }
        auto const into { ( To.eye - From.eye ) / reach };
        auto const thimble = [ &style, &Origin, &Fittings ]( cord_end const &End, glm::dvec3 const &Into ) {
            auto const side { glm::normalize( End.side - Into * glm::dot( End.side, Into ) ) };
            return cord_thimble( { section_local( End.eye, Origin ), section_local( Origin + Into, Origin ), section_local( Origin + side, Origin ) }, kSectionHangerRadius, style, Fittings );
        };
        auto path { thimble( From, into ) };
        auto const far_end { thimble( To, -into ) };
        path.insert( path.end(), far_end.rbegin(), far_end.rend() );
        for( auto &point : path ) { point = section_scene( point, Origin ); }
        add_tube( copper, path, kSectionHangerRadius );
    }

    // a cord 9812-6 from the messenger wire of one section in an "S" to its contact wires
    void cord( glm::dvec3 const &Place, bool const Own ) {
        auto cut { own_cut( Place ) };
        auto rope { rope_at( Place, Own ) };
        if( false == cut.valid() || false == rope.has_value() ) { return; }
        cut.ropes.assign( 1, *rope );
        connector_barrels( cut );
        connector_nodes nodes { barrel_node( cut.ropes.front(), cut.along, true ) };
        connector_wires( nodes, cut.wires, cut.along, 0.0 );
        connector_cable( nodes, copper, &clamps );
    }

    // the wires past their insulator: a cord and a dropper from the messenger wire of the section they belong to there, and the clamps 5320 on its wires
    void clamped_end() {
        auto const outgoing { met.end == 0 };
        auto const from { outgoing ? first : second };
        std::array<double, 3> wire;
        if( other == nullptr || false == chain_wire( chain, outgoing ? 0 : met.clamped + 1, wire.data() ) ) { return; }
        glm::dvec3 const clamped { wire[ 0 ], wire[ 1 ], wire[ 2 ] };
        auto const past { plan_direction( clamped - from ) };
        auto const run { std::hypot( clamped.x - from.x, clamped.z - from.z ) };
        cord( from + past * ( kCordFromPole + 0.6 ), false );
        if( auto const cut { own_cut( from + past * ( 0.5 * run ) ) }; cut.valid() ) {
            if( auto const top { rope_at( from + past * ( 0.5 * run ), false ) }; top.has_value() ) { hang( *top, cut.wires.front(), cut.along, false ); }
        }
        // between the wires of both chains: towards those of the other one by half of the clamp
        glm::dvec3 const across { -past.z, 0.0, past.x };
        for( auto const &path : other->spans ) {
            if( path == nullptr ) { continue; }
            auto const cut { connector_cut_of( *path, clamped - past * 0.1 ) };
            if( false == cut.valid() ) { continue; }
            auto const between { middle_of( cut.wires ) - clamped };
            if( glm::length( glm::dvec2 { between.x, between.z } ) > 0.3 ) { continue; }
            auto const side { across * ( glm::dot( between, across ) < 0.0 ? -0.5 : 0.5 ) * kBreakClampBeside };
            place_part( "5320-01", clamped + side - past * 0.1, { past, glm::cross( glm::dvec3 { 0.0, 1.0, 0.0 }, past ), { 0.0, 1.0, 0.0 } }, cord_fitting_skin( chain.data.state ) );
            return;
        }
    }

    void insulators() {
        std::array<double, 3> wa;
        std::array<double, 3> wb;
        double along { 0.0 };
        if( false == chain_wire( chain, span, wa.data() ) || false == chain_wire( chain, span + 1, wb.data() ) || false == break_insulator_at( chain, span, wa.data(), wb.data(), along ) ) { return; }
        glm::dvec3 const a { wa[ 0 ], wa[ 1 ], wa[ 2 ] };
        auto const direction { plan_direction( glm::dvec3 { wb[ 0 ], wb[ 1 ], wb[ 2 ] } - a ) };
        auto const cut { own_cut( a + direction * along ) };
        auto const before { own_cut( a + direction * std::max( 0.0, along - 0.5 ) ) };
        auto const after { own_cut( a + direction * ( along + 0.5 ) ) };
        if( false == cut.valid() || false == before.valid() || false == after.valid() ) { return; }
        // the pair of wires is on the side of the other mast; on this side the single wire comes to the clamp of the mast
        auto const outgoing { met.end == 0 };
        auto const along3 { middle_of( after.wires ) - middle_of( before.wires ) };
        insulator( middle_of( cut.wires ), outgoing ? along3 : -along3, cut.wires.size() > 1, break_wire_clamp_of( chain ) );
        auto const from { middle_of( cut.wires ) - glm::normalize( outgoing ? along3 : -along3 ) * kBreakRopeHalf };
        add_tube( copper, { from, outgoing ? a : glm::dvec3 { wb[ 0 ], wb[ 1 ], wb[ 2 ] } }, kBreakWireRadius );
        if( outgoing ) { insulator( cut.ropes.front(), after.ropes.front() - before.ropes.front(), false, { "5120-01", kSection5120 } ); }
    }
    // Along: away from the mast; Pair: two wires at that end
    void insulator( glm::dvec3 const &At, glm::dvec3 Along, bool const Pair, break_wire_clamp const &Clamp ) {
        if( glm::length( Along ) < 1e-6 ) { return; }
        Along = glm::normalize( Along );
        auto const from { At - Along * ( 0.5 * kBreakInsulator ) };
        auto const to { At + Along * ( 0.5 * kBreakInsulator ) };
        auto const skin { wire_state_skin( chain.data.state ) };
        span_part( chain, span, "esn_2025", from, Along, {}, skin );
        end_clamp( from, -Along, skin, Clamp );
        if( Pair ) { equaliser( to, Along, skin, Clamp ); }
        else { end_clamp( to, Along, skin, Clamp ); }
    }
    // a link between the lugs of the insulator, from its hole From: in the models its plate lies Aside of the axis (along their Y), as it goes beside an eye;
    // here it is on the axis, with a bolt through both lugs
    void lug_link( std::string const &Part, double const Aside, glm::dvec3 const &From, glm::dvec3 const &Along, std::string const &Skin ) {
        auto const across { glm::normalize( glm::cross( Along, glm::dvec3 { 0.0, 1.0, 0.0 } ) ) };
        span_part( chain, span, Part, From - across * Aside, Along, {}, Skin );
        double constexpr lugs { 0.0165 };       // m, the outer faces of the lugs from the axis
        double constexpr head { 0.010 };        // m
        add_tube( steel, { From - across * ( lugs + 1.5 * head ), From + across * ( lugs + head ) }, 0.008 );
        add_box( steel, From - across * ( lugs + 0.5 * head ), across, head, 0.024 );
        add_box( steel, From + across * ( lugs + 0.5 * head ), across, head, 0.024 );
    }
    // the link 6511 from the hole From of the insulator and the clamp of the wire
    void end_clamp( glm::dvec3 const &From, glm::dvec3 const &Along, std::string const &Skin, break_wire_clamp const &Clamp ) {
        lug_link( "6511-01", 0.0155, From, Along, Skin );
        span_part( chain, span, std::string { Clamp.part }, From + Along * kBreakLink, Along, {}, Skin );
    }
    // the link 4730 from the hole From of the insulator, the equaliser 4410 and the pair of wires in clamps 5120 on its holes
    void equaliser( glm::dvec3 const &From, glm::dvec3 const &Along, std::string const &Skin, break_wire_clamp const &Clamp ) {
        auto const hole { From + Along * kBreakEqualiserLink };
        lug_link( "4730-01", 0.008, From, Along, Skin );
        span_part( chain, span, "4410-01", hole, Along, {}, Skin );
        auto const end { hole + Along * ( kBreakEqualiser + Clamp.length + kBreakEqualiserReach ) };
        auto const cut { own_cut( end ) };
        if( cut.wires.size() < 2 ) { return; }
        auto const across { glm::normalize( glm::dvec3 { -Along.z, 0.0, Along.x } ) };
        for( auto const side : { -1.0, 1.0 } ) {
            auto const pin { hole + Along * kBreakEqualiser + across * ( side * kBreakEqualiserSpread ) };
            auto const first_nearer { side * glm::dot( cut.wires[ 0 ] - cut.wires[ 1 ], across ) > 0.0 };
            auto const &wire { cut.wires[ first_nearer ? 0 : 1 ] };
            auto const toward { glm::normalize( wire - pin ) };
            span_part( chain, span, std::string { Clamp.part }, pin, toward, {}, Skin );
            // the wire of the span goes to the clamp itself, unless the pair is in another spacing than the holes
            if( std::abs( glm::dot( wire - pin, across ) ) > 0.005 ) { add_tube( copper, { pin + toward * Clamp.length, wire }, kBreakWireRadius ); }
        }
    }

    // a model with its axes X, Y, Z laid along Axes in the scenery
    void place_part( std::string const &Part, glm::dvec3 const &At, std::array<glm::dvec3, 3> const &Axes, std::string const &Skin ) {
        auto const *catalog { cantilevers() };
        if( catalog == nullptr || span >= chain.span_parts.size() ) { return; }
        auto const entry { scene_axes_entry( catalog->models() + Part, Skin, 120.0, 0.0, Axes ) };
        if( auto *model { part_model( entry, At ) }; model != nullptr ) {
            catenary_part_detach( model );
            part_rail_near( model, chain.file, At );
            chain.span_parts[ span ].push_back( model );
        }
    }

    scene_chain &chain;
    std::size_t span;
    break_layout met;
    scene_chain const *other;
    std::vector<catenary::solid_vertex> &steel;
    std::vector<catenary::solid_vertex> &copper;
    connector_clamps &clamps;
    bool known { false };
    glm::dvec3 first { 0.0 };       // the contact wires of this chain on P1 and P2
    glm::dvec3 second { 0.0 };
    glm::dvec3 way { 0.0 };         // from P1 to P2 in plan
    double length { 0.0 };
};

void
section_break_parts( scene_chain &Chain, std::size_t const Span, std::vector<catenary::solid_vertex> &Steel, std::vector<catenary::solid_vertex> &Copper, connector_clamps &Clamps ) {
    for( std::size_t end = 0; end < 2; ++end ) {
        auto const met { section_break_at( Chain, end ) };
        if( false == met.has_value() ) { continue; }
        // P1 with the span before it, as far as the clamped end
        auto const from { met->pole > 0 ? met->pole - 1 : 0 };
        auto const to { end == 0 ? met->pole + 1 : met->clamped };
        if( Span >= from && Span <= to ) { break_drawing { Chain, Span, *met, Steel, Copper, Clamps }.draw(); }
    }
}

// the chains which meet this one at a section break: their clamped ends lie by its wires, their contact wires hang on its messenger wire
void
follow_section_breaks( scene_chain const &Chain ) {
    if( false == loading().initialized || Chain.data.name.empty() ) { return; }
    for( auto &other : Chains ) {
        if( other.removed || &other == &Chain || other.file != Chain.file ) { continue; }
        for( std::size_t end = 0; end < 2; ++end ) {
            auto const met { section_break_at( other, end ) };
            if( false == met.has_value() || other.data.section_break[ end ].other != Chain.data.name || other.spans.size() + 1 != chain_points( other ) ) { continue; }
            make_span( other, met->clamped );
            for( auto span { met->pole > 0 ? met->pole - 1 : 0 }; span <= std::max( met->clamped, met->pole + 1 ); ++span ) { span_extras( other, span ); }
        }
    }
}

// części liczone z kształtu liny: łączniki i połączenia (linki miedziane - użytkownik 2026-11-30: rysowane były kolorem stali),
// odłączniki, linki odgromników, izolatory
void
add_shaped_parts( scene_chain &Chain, std::size_t const Span, std::vector<catenary::solid_vertex> &Rope, std::vector<catenary::solid_vertex> &Copper ) {
    // przęsło naprężenia zwarte: łącznik 33-0640 za słupem krzyżowym
    connector_clamps clamps;
    overlap_connector( Chain, Span, Copper, &clamps );
    // połączenia 0642 / 0648 z innym łańcuchem
    chain_connections( Chain, Span, Copper, &clamps );
    // odłączniki z kartą, których linka "od" wychodzi z tego przęsła: zespół na słupie i obie linki
    for( auto const &item : Disconnectors ) {
        if( disconnector_span( item, Chain ) == Span ) {
            disconnector_solid( item, Rope, Copper, disconnector_host { &Chain, Span, static_cast<std::size_t>( &item - Disconnectors.data() ) }, &clamps );
        }
    }
    // linki odgromników do liny nośnej (z kształtu liny przęsła)
    arrester_leads( Chain, Span, Copper, clamps );
    section_break_parts( Chain, Span, Rope, Copper, clamps );
    connector_clamp_models( Chain, Span, clamps );
    // izolator sekcyjny (modele; części przęsła stawiane od nowa razem z nim)
    section_insulator( Chain, Span, Rope );
    // izolowane przęsło naprężenia: izolatory w przewodzie i linie schodzących do kotwienia, przy słupie krzyżowym
    overlap_insulators( Chain, Span, Rope );
}

void
span_extras( scene_chain &Chain, std::size_t const Span ) {
    if( Span >= Chain.spans.size() ) { return; }
    if( Chain.span_parts.size() < Chain.spans.size() ) { Chain.span_parts.resize( Chain.spans.size() ); }
    drop_span_parts( Chain.span_parts[ Span ] );
    if( Chain.spans[ Span ] == nullptr ) { return; }
    std::vector<catenary::solid_vertex> rope;
    std::array<std::vector<catenary::solid_vertex>, kRopeLooks - 1> ropeaged;
    std::vector<catenary::solid_vertex> copper;
    add_anchor_ropes( Chain, Span, rope, ropeaged );
    // kotwienie środkowe: lina, V i zaciski na przęsłach przed i za podwieszeniem środkowym
    if( Span == Chain.middle_span || Span == Chain.middle_span + 1 ) {
        auto const &solid { Chain.middle_solid[ Span == Chain.middle_span ? 0 : 1 ] };
        rope.insert( rope.end(), solid.begin(), solid.end() );
    }
    // części liczone z kształtu liny: dopiero gdy przęsła są połączone z sąsiadami (linka Y); przy wczytaniu scenerii stawia je
    // catenary_scene_resolve po InitTraction. Rozebrana sieć: nic z tego (zostaje sama lina uszynienia)
    if( loading().initialized && Chain.data.dismantled <= 0 ) { add_shaped_parts( Chain, Span, rope, copper ); }
    // lina uszynienia grupowego (przewód wzmacniający, kable LPN) między słupami przęsła - aluminium (AFL)
    std::array<std::vector<catenary::solid_vertex>, kAluStates> alu;
    connector_clamps earthclamps;
    earthing_rope( Chain, Span, alu, &earthclamps );
    connector_clamp_models( Chain, Span, earthclamps );
    if( Chain.span_rope.size() < Chain.spans.size() ) { Chain.span_rope.resize( Chain.spans.size() ); }
    if( Chain.span_rope_aged.size() < Chain.spans.size() ) { Chain.span_rope_aged.resize( Chain.spans.size() ); }
    if( Chain.span_alu.size() < Chain.spans.size() ) { Chain.span_alu.resize( Chain.spans.size() ); }
    if( Chain.span_copper.size() < Chain.spans.size() ) { Chain.span_copper.resize( Chain.spans.size() ); }
    Chain.span_rope[ Span ] = rope;
    Chain.span_rope_aged[ Span ] = ropeaged;
    Chain.span_copper[ Span ] = copper;
    Chain.span_alu[ Span ] = alu;
    attach_span_solids( Chain, Span );
}

// części przęsła liczone z kształtu liny i przewodów (izolator sekcyjny, izolatory przęsła izolowanego, łącznik 0640): kształt
// zależy od przęseł sąsiednich (linka Y wspólna z sąsiadem), więc gdy przęsło powstało przed sąsiadem albo przed połączeniem sieci
// (InitTraction), części stoją pod liną policzoną bez Y - tu stawiane jeszcze raz (użytkownik 2026-11-22: góra izolatora sekcyjnego
// mijała linę nośną w YC120-2C150)
bool
span_fitted_parts( scene_chain const &Chain, std::size_t const Span ) {
    if( Span >= Chain.spans.size() || Chain.spans[ Span ] == nullptr ) { return false; }
    auto const offset { Chain.data.anchor_start.empty() ? 0u : 1u };
    for( auto const &insulator : Chain.data.insulators ) {
        auto const found { std::ranges::find( Chain.data.suspensions, insulator.after ) };
        if( found != Chain.data.suspensions.end() && static_cast<std::size_t>( found - Chain.data.suspensions.begin() ) + offset == Span ) { return true; }
    }
    std::array<double, 3> wa;
    std::array<double, 3> wb;
    std::array<double, 3> ra;
    std::array<double, 3> rb;
    bool anchoreda;
    bool anchoredb;
    if( false == chain_point( Chain, Span, wa.data(), ra.data(), anchoreda ) || false == chain_point( Chain, Span + 1, wb.data(), rb.data(), anchoredb ) ) { return false; }
    if( double along { 0.0 }; overlap_insulator_at( Chain, Span, wa.data(), wb.data(), along ) ) { return true; }
    for( std::size_t end = 0; end < 2; ++end ) {
        if( auto const met { section_break_at( Chain, end ) }; met.has_value() && Span + 1 >= met->pole && Span <= met->pole + 2 ) { return true; }
    }
    return ( false == anchoreda && false == anchoredb && false == Chain.data.power.empty()
          && shared_span( Chain, Span, glm::dvec3 { wa[ 0 ], wa[ 1 ], wa[ 2 ] }, glm::dvec3 { wb[ 0 ], wb[ 1 ], wb[ 2 ] } ) != nullptr );
}

// odłącznik, połączenie z innym łańcuchem albo linka odgromnika na przęśle Span: przed powiązaniem scenerii przęsło ich nie stawia
bool
span_linked_parts( scene_chain const &Chain, std::size_t const Span ) {
    if( Span >= Chain.spans.size() || Chain.spans[ Span ] == nullptr ) { return false; }
    if( std::ranges::any_of( Disconnectors, [ &Chain, Span ]( scene_disconnector const &Item ) { return false == Item.data.card.empty() && disconnector_span( Item, Chain ) == Span; } ) ) { return true; }
    auto const offset { Chain.data.anchor_start.empty() ? 0u : 1u };
    auto const &names { Chain.data.suspensions };
    for( std::size_t point = 0; point < names.size(); ++point ) {
        if( point + offset == Span && std::ranges::any_of( Chain.data.connections, [ &names, point ]( auto const &Connection ) { return Connection.after == names[ point ]; } ) ) { return true; }
        if( point + offset != Span && point + offset != Span + 1 ) { continue; }
        if( auto const index { suspension_named( Chain.file, names[ point ] ) }; index < Suspensions.size() && Suspensions[ index ].has_arrester_lead ) { return true; }
    }
    return false;
}

void
refit_span_parts( scene_chain &Chain ) {
    if( Chain.removed ) { return; }
    // kotwienie środkowe: uchwyty i V na linie i przewodach tak, jak je rysują przęsła już połączone z sąsiadami (linki Y)
    if( false == Chain.data.middle.empty() ) { assemble_middle( Chain ); }
    for( std::size_t span = 0; span < Chain.spans.size(); ++span ) {
        if( span_fitted_parts( Chain, span ) || span_linked_parts( Chain, span ) || span == Chain.middle_span || span == Chain.middle_span + 1 ) { span_extras( Chain, span ); }
    }
}

// wszystkie przęsła łańcucha od nowa (zmiana typu, materiału, listy podwieszeń)
void refresh_disconnector( scene_disconnector const &Item );
void
rebuild_chain( scene_chain &Chain ) {
    // kotwienia łańcucha od nowa (stan drutów, kierunek do pierwszego/ostatniego podwieszenia), przed przęsłami do nich
    for( auto const *name : { &Chain.data.anchor_start, &Chain.data.anchor_end, &Chain.data.anchor_start_contact, &Chain.data.anchor_end_contact } ) {
        if( auto *anchor { anchor_named( Chain.file, *name ) }; anchor != nullptr ) { assemble_anchor( *anchor ); }
    }
    for( auto *span : Chain.spans ) { if( span != nullptr ) { catenary_span_delete( span ); } }
    for( auto &parts : Chain.span_parts ) { drop_span_parts( parts ); }
    Chain.span_parts.clear();
    Chain.span_rope.clear();
    Chain.span_rope_aged.clear();
    Chain.span_copper.clear();
    Chain.span_alu.clear();
    Chain.spans.assign( Chain.removed || Chain.data.too_short() ? 0 : chain_points( Chain ) - 1, nullptr );
    // odciągi sieci: lina nośna w ich miejscu z całej rozpiętości, odciągi złożone od nowa
    // (przed powiązaniem scenerii tylko lina - odciągi złoży catenary_scene_resolve, inaczej części stałyby dwa razy)
    if( false == Chain.removed ) { for( auto const index : pulloff_ropes( Chain ) ) { if( loading().initialized ) { reassemble( index ); } } }
    // najpierw wszystkie przęsła, potem części przy nich: po scenerii (edytor) przęsła łączą się z sąsiadami przy tworzeniu, więc
    // części liczone z kształtu liny (linka Y wspólna z następnym przęsłem) stają pod liną taką, jak się rysuje (przed InitTraction
    // części liczone z kształtu stawia od nowa catenary_scene_resolve)
    for( std::size_t span = 0; span < Chain.spans.size(); ++span ) { make_span( Chain, span ); }
    // kotwienie środkowe po przęsłach: uchwyty 5560 / 5570 i 6410 siadają na linie i przewodach narysowanych przęseł (Jan 2026-12-04:
    // liczone przed przęsłami nie trafiały w linę, 6410 siadał między przewodami)
    assemble_middle( Chain );
    for( std::size_t span = 0; span < Chain.spans.size(); ++span ) { span_extras( Chain, span ); }
    // odłączniki z linką "do" na tym łańcuchu: linka idzie za nim
    for( auto const &item : Disconnectors ) {
        if( false == item.removed && item.file == Chain.file && item.data.to_chain == Chain.data.name && item.data.from_chain != Chain.data.name ) { refresh_disconnector( item ); }
    }
}

// odłącznik z kartą: przęsło łańcucha "od", które go rysuje, od nowa (po zmianie odłącznika albo łańcucha "do")
void
refresh_disconnector( scene_disconnector const &Item ) {
    if( false == loading().initialized || Item.data.card.empty() ) { return; }
    for( auto &chain : Chains ) {
        if( chain.removed || chain.file != Item.file || chain.data.name != Item.data.from_chain ) { continue; }
        if( auto const span { disconnector_span( Item, chain ) }; span < chain.spans.size() ) { span_extras( chain, span ); }
    }
}

// uszynienia, które idą przez słup podwieszenia: uchwyty od nowa (słup przesunięty w edytorze)
void
follow_earthings( std::size_t const Index ) {
    if( Index >= Suspensions.size() || Suspensions[ Index ].data.name.empty() ) { return; }
    for( auto &earthing : Earthings ) {
        if( earthing.removed || earthing.file != Suspensions[ Index ].file ) { continue; }
        auto const poles { earthing_poles( earthing ) };
        auto const standing { earthing_pole( Index ) };
        if( std::ranges::find( earthing.data.poles, Suspensions[ Index ].data.name ) != earthing.data.poles.end()
         || ( standing < Suspensions.size() && std::ranges::find( poles, standing ) != poles.end() ) ) { assemble_earthing( earthing ); }
    }
}

// przęsła łańcuchów, które leżą między słupami uszynienia: od nowa (lina)
void
earthing_spans( scene_earthing const &Earthing ) {
    for( auto &chain : Chains ) {
        if( chain.removed || chain.file != Earthing.file ) { continue; }
        auto const offset { chain.data.anchor_start.empty() ? 0u : 1u };
        auto const poles { earthing_poles( Earthing ) };
        auto const has = [ & ]( std::string const &Name ) {
            auto const standing { earthing_pole( suspension_named( chain.file, Name ) ) };
            return standing < Suspensions.size() && std::ranges::find( poles, standing ) != poles.end(); };
        auto const standing = [ & ]( std::string const &Name ) { return earthing_pole( suspension_named( chain.file, Name ) ); };
        for( std::size_t k = 0; k + 1 < chain.data.suspensions.size(); ++k ) {
            auto const a { standing( chain.data.suspensions[ k ] ) };
            auto const b { standing( chain.data.suspensions[ k + 1 ] ) };
            // przęsło z punktem izolującym do następnej sekcji
            auto const split { false == poles.empty() && Earthing.split_next < Suspensions.size()
                && ( ( a == poles.back() && b == Earthing.split_next ) || ( b == poles.back() && a == Earthing.split_next ) ) };
            if( split || ( has( chain.data.suspensions[ k ] ) && has( chain.data.suspensions[ k + 1 ] ) ) ) { rebuild_span( chain, k + offset ); }
        }
    }
    // odcinki ręcznej listy bez przęsła łańcucha między słupami: przęsła, które je rysują
    for( auto const &[ piece, owner ] : Earthing.loose ) {
        if( owner.first < Chains.size() && false == Chains[ owner.first ].removed && owner.second < Chains[ owner.first ].spans.size() ) { rebuild_span( Chains[ owner.first ], owner.second ); }
    }
}

// sekcje uszynienia pliku od nowa, gdy zmieniła się ich trasa po łańcuchach (wstawiony / usunięty słup, zmieniony łańcuch) albo
// zawsze (Force - po wczytaniu łańcuchów pliku): części i lina w przęsłach starej i nowej trasy. Gdy coś się zmieniło, także sekcje
// kończące się punktem izolującym (zależą od początku następnej)
void
refresh_earthings( std::string_view const File, bool const Force ) {
    auto changed { false };
    for( auto &earthing : Earthings ) {
        if( earthing.removed || earthing.file != File || false == earthing.data.section() ) { continue; }
        if( false == Force && earthing_route_of( earthing ) == earthing.path ) { continue; }
        scene_earthing const old { earthing };
        assemble_earthing( earthing );
        earthing_spans( old );
        earthing_spans( earthing );
        changed = true;
    }
    if( false == changed ) { return; }
    for( auto &earthing : Earthings ) {
        if( earthing.removed || earthing.file != File || earthing.data.end != "split" ) { continue; }
        scene_earthing const old { earthing };
        assemble_earthing( earthing );
        earthing_spans( old );
        earthing_spans( earthing );
    }
}

// the bytes of a catenary file: from the disk, or, when the file isn't there, from its stored file of the world source
// (cParser::ReadStoredFiles())
std::string
catenaryFileText( std::string const &Path ) {

    std::string bytes;
    if( std::ifstream input { Path, std::ios::binary }; input.is_open() ) {
        bytes.assign( std::istreambuf_iterator<char> { input }, std::istreambuf_iterator<char> {} );
    }
    else {
        cParser::ReadStored( Path, bytes );
    }
    return bytes;
}

} // namespace

namespace {
// ten sam wpis drugi raz (plik dołączony dwa razy, dyrektywą i jako warstwa): pomijany. Inaczej w scenie są dwie kopie
// o tej samej nazwie, edytor zmienia jedną, a druga zostaje na starym miejscu
bool
defined_twice( char const *Kind, std::string const &Name, std::string const &Filename, bool const Taken ) {
    if( Name.empty() || false == Taken ) { return false; }
    ErrorLog( "Bad scenario: " + std::string( Kind ) + " \"" + Name + "\" from \"" + Filename + "\" is defined more than once (the file is included twice?); the copy is skipped" );
    return true;
}

// wpis o tej nazwie jest w pliku
template <typename Items_>
bool
name_in_file( Items_ const &Items, std::string const &File, std::string const &Name ) {
    return std::ranges::any_of( Items, [ &File, &Name ]( auto const &Item ) { return false == Item.removed && Item.file == File && Item.data.name == Name; } );
}

// nowy wpis z pliku na końcu listy
template <typename Item_, typename Data_>
Item_ &
append_entry( std::vector<Item_> &Items, Data_ const &Data, std::string const &Filename ) {
    Item_ item;
    item.data = Data;
    item.file = Filename;
    Items.emplace_back( item );
    return Items.back();
}

// łańcuch kończy się na kotwieniu, które czeka na plik swojego słupa
bool
chain_waits( scene_chain const &Chain ) {
    return std::ranges::any_of( std::array { &Chain.data.anchor_start, &Chain.data.anchor_end, &Chain.data.anchor_start_contact, &Chain.data.anchor_end_contact },
        [ & ]( std::string const *Name ) {
            auto const *anchor { Name->empty() ? nullptr : anchor_named( Chain.file, *Name ) };
            return anchor != nullptr && anchor->waiting; } );
}

void
add_suspensions( catenary::suspension_file const &File, std::string const &Filename ) {
    for( auto const &entry : File.entries ) {
        if( defined_twice( "suspension", entry.name, Filename, suspension_named( Filename, entry.name ) < Suspensions.size() ) ) { continue; }
        scene_suspension suspension;
        suspension.data = entry;
        suspension.skin = ( entry.skin.empty() ? File.skin : entry.skin );
        suspension.file = Filename;
        Suspensions.emplace_back( suspension );
    }
}

void
add_gantries_and_anchors( catenary::suspension_file const &File, std::string const &Filename ) {
    for( auto const &line : File.gantries ) {
        if( defined_twice( "gantry", line.name, Filename, name_in_file( Gantries, Filename, line.name ) ) ) { continue; }
        auto &gantry { append_entry( Gantries, line, Filename ) };
        current_poles()->add_gantry( Gantries.size() - 1 );
        assemble_gantry( gantry );
    }
    // kotwienia przed łańcuchami: ostatnie przęsło łańcucha kończy się na ich urządzeniu (łańcuch wpisany wcześniej idzie za nim)
    for( auto const &line : File.anchors ) {
        if( defined_twice( "anchor", line.name, Filename, anchor_named( Filename, line.name ) != nullptr ) ) { continue; }
        auto &anchor { append_entry( Anchors, line, Filename ) };
        current_poles()->add_anchor( Anchors.size() - 1 );
        anchor.waiting = awaits_pole_file( anchor );
        assemble_anchor( anchor );
        follow_anchor( anchor );
    }
}

void
add_power_devices( catenary::suspension_file const &File, std::string const &Filename ) {
    for( auto const &line : File.substations ) {
        if( defined_twice( "substation", line.name, Filename, name_in_file( Substations, Filename, line.name ) ) ) { continue; }
        append_entry( Substations, line, Filename );
        ++disconnector_state().generation;
    }
    for( auto const &line : File.disconnectors ) {
        if( defined_twice( "disconnector", line.name, Filename, name_in_file( Disconnectors, Filename, line.name ) ) ) { continue; }
        append_entry( Disconnectors, line, Filename );
        ++disconnector_state().generation;
    }
}

// uszynienie przed łańcuchami: linę między słupami rysują przęsła
void
add_earthings( catenary::suspension_file const &File, std::string const &Filename ) {
    for( auto const &line : File.earthings ) {
        if( defined_twice( "earthing", line.name, Filename, name_in_file( Earthings, Filename, line.name ) ) ) { continue; }
        auto &earthing { append_entry( Earthings, line, Filename ) };
        // sekcja: trasa po łańcuchach znana dopiero po ich wczytaniu (niżej)
        if( false == line.section() ) { assemble_earthing( earthing ); }
    }
    // sekcje uszynienia: trasa po łańcuchach tego pliku (jeszcze niewczytanych) - składane przed przęsłami, które rysują ich linę
    if( File.earthings.empty() ) { return; }
    loaded_file().chains = &File.chains;
    loaded_file().file = Filename;
    for( auto &earthing : Earthings ) {
        if( false == earthing.removed && earthing.file == Filename && earthing.data.section() ) { assemble_earthing( earthing ); }
    }
    // kończące się punktem izolującym jeszcze raz: następna sekcja ma już trasę
    for( auto &earthing : Earthings ) {
        if( false == earthing.removed && earthing.file == Filename && earthing.data.end == "split" ) { assemble_earthing( earthing ); }
    }
    loaded_file().chains = nullptr;
    loaded_file().file.clear();
}

// czas dokładania treści pliku sieci do sceny, liczony tylko przy wczytywaniu
class content_timer {
public:
    explicit content_timer( load_timing &Timing ) : timing { Timing } {}
    content_timer( content_timer const & ) = delete;
    content_timer &operator=( content_timer const & ) = delete;
    ~content_timer() { if( false == loading().initialized ) { timing.files += seconds_since( start ); } }

private:
    load_timing &timing;
    std::chrono::steady_clock::time_point start { std::chrono::steady_clock::now() };
};

// wpisy rozebranego pliku (albo jednego wpisu node ze scenerii) do sceny: podwieszenia czekają na catenary_scene_resolve(),
// bramki, kotwienia i łańcuchy są od razu
void
add_content( catenary::suspension_file const &File, std::string const &Filename ) {
    auto &timing { loadTiming() };
    if( false == loading().initialized && false == timing.running ) {
        timing = load_timing {};
        timing.running = true;
    }
    content_timer const count { timing };
    add_suspensions( File, Filename );
    pole_grid_scope const poles;
    add_gantries_and_anchors( File, Filename );
    add_power_devices( File, Filename );
    add_earthings( File, Filename );
    // przęsła łańcuchów powstają od razu: przed inicjalizacją scenerii łączy je InitTraction razem z resztą sieci
    for( auto const &line : File.chains ) {
        if( defined_twice( "chain", line.name, Filename, name_in_file( Chains, Filename, line.name ) ) ) { continue; }
        auto &chain { append_entry( Chains, line, Filename ) };
        // łańcuch na kotwieniu, które czeka na plik swojego słupa: przęsła dopiero z attach_foreign_anchors, bez usuwania i robienia od nowa
        if( chain_waits( chain ) ) { continue; }
        rebuild_chain( chain );
    }
}

// the catenary files hold the points of the scenery (poles, spreads, anchors) and lay their wires in its axes: on a scenery put onto a
// body (world.planet) the placement it is read with is kept for what the catenary makes of them
void
keepPlacement() {
    if( auto const *placement { world_geometry::current_scenery_placement() }; placement != nullptr ) { loading().placement = *placement; }
}

// a point of the world (the camera, a part of the catenary) in the axes of the scenery the catenary works in; as it is on the plane
glm::dvec3
sceneryOf( glm::dvec3 const &World ) {
    return ( loading().placement.has_value() ? loading().placement->locate( World ) : World );
}

} // namespace

void
catenary_scene_node( cParser &Input, std::string const &Type, double const RangeMax, double const RangeMin, std::string const &Name, std::string const &File, double const *Offset ) {

    // treść wpisu do jego końca, z wielkością liter (symbole typów sieci, ścieżki tekstur)
    auto const closing { "end" + Type };
    std::vector<std::string> tokens { "node", std::to_string( RangeMax ), std::to_string( RangeMin ), ( Name.empty() ? std::string( "none" ) : Name ), Type };
    auto const line { Input.Line() };
    while( true ) {
        auto token { Input.getToken<std::string>( false ) };
        if( token.empty() ) {
            ErrorLog( std::format( R"fmt(Bad scenario: {} "{}" without "{}" in {})fmt", Type, Name, closing, Input.Place(line)) );
            return;
        }
        auto lower { token };
        std::ranges::transform( lower, lower.begin(), []( unsigned char const C ) { return static_cast<char>( std::tolower( C ) ); } );
        tokens.emplace_back( token );
        if( lower == closing ) { tokens.back() = closing; break; }
    }
    catenary_scene_entry( tokens, File, Offset );
}

void
catenary_scene_entry( std::vector<std::string> const &Tokens, std::string const &File, double const *Offset ) {

    if( false == Global.bLoadTraction ) { return; }
    keepPlacement();
    catenary::suspension_file file;
    std::vector<std::string> errors;
    // wpis po wpisie: łańcuch nie widzi tu swoich podwieszeń (są w osobnych wpisach), sprawdzany dla całego pliku przy dodaniu
    catenary::parse_suspensions( Tokens, File, file, errors, false );
    for( auto const &error : errors ) {
        ErrorLog( error );
    }
    // wpis w bloku "origin": punkty względem niego (zapis scenerii z edytora pisze współrzędne bezwzględne, jak przy innych wpisach)
    catenary::shift_suspensions( file, Offset );
    known_files().inline_entries.emplace( File );
    if( file_named( File ) == nullptr ) {
        scene_file known;
        known.name = File;
        known_files().list.emplace_back( known );
    }
    known_files().layers.try_emplace( File, static_cast<std::size_t>( scene::Layers.handle() ) );
    if( loading().initialized ) {
        // wpis po FirstInit: tory, przęsła i modele już są
        add_content( file, File );
        catenary_scene_resolve();
        return;
    }
    auto pending { std::ranges::find_if( loading().pending, [ & ]( auto const &Entry ) { return Entry.first == File; } ) };
    if( pending == loading().pending.end() ) {
        loading().pending.emplace_back( File, catenary::suspension_file() );
        pending = std::prev( loading().pending.end() );
    }
    auto &target { pending->second };
    target.entries.insert( target.entries.end(), file.entries.begin(), file.entries.end() );
    target.chains.insert( target.chains.end(), file.chains.begin(), file.chains.end() );
    target.gantries.insert( target.gantries.end(), file.gantries.begin(), file.gantries.end() );
    target.anchors.insert( target.anchors.end(), file.anchors.begin(), file.anchors.end() );
    // uszynienia też (wpisy earthing z pliku scenerii ginęły przy wczytaniu przed FirstInit)
    target.earthings.insert( target.earthings.end(), file.earthings.begin(), file.earthings.end() );
    target.disconnectors.insert( target.disconnectors.end(), file.disconnectors.begin(), file.disconnectors.end() );
    target.substations.insert( target.substations.end(), file.substations.begin(), file.substations.end() );
}

void
catenary_scene_skin( cParser &Input, std::string const &File ) {

    auto const skin { Input.getToken<std::string>( false ) };
    if( skin.empty() ) {
        ErrorLog( std::format( R"(Bad scenario: "skin" without a texture name in {})", Input.Place(Input.Line())) );
        return;
    }
    catenary_scene_skin( skin, File );
}

void
catenary_scene_skin( std::string_view const Skin, std::string const &File ) {

    if( false == Global.bLoadTraction ) { return; }
    keepPlacement();
    known_files().inline_entries.emplace( File );
    if( file_named( File ) == nullptr ) {
        scene_file known;
        known.name = File;
        known_files().list.emplace_back( known );
    }
    file_named( File )->skin = Skin;
    if( loading().initialized ) { return; }
    auto pending { std::ranges::find_if( loading().pending, [ & ]( auto const &Entry ) { return Entry.first == File; } ) };
    if( pending == loading().pending.end() ) {
        loading().pending.emplace_back( File, catenary::suspension_file() );
        pending = std::prev( loading().pending.end() );
    }
    pending->second.skin = Skin;
}

namespace {

// po wczytaniu wszystkich plików sieci: kotwienia na słupach i bramkach z innych plików ("file"), które przy wczytaniu swojego pliku nie
// miały jeszcze słupa, a po nich łańcuchy, które na nie czekały (chain_waits). Pliku nie ma w scenerii - błąd. Drugie wywołanie nie ma
// już czego wiązać: przęseł połączonych przez InitTraction nie rusza
void
attach_foreign_anchors() {
    std::vector<std::size_t> chains;
    for( std::size_t index = 0; index < Chains.size(); ++index ) {
        if( false == Chains[ index ].removed && chain_waits( Chains[ index ] ) ) { chains.push_back( index ); }
    }
    for( auto &anchor : Anchors ) {
        if( false == anchor.waiting ) { continue; }
        anchor.waiting = false;
        if( anchor.removed ) { continue; }
        if( false == file_loaded( anchor_pole_file( anchor ) ) ) {
            ErrorLog( std::format( R"(Bad scenario: anchor "{}" from "{}" is on a pole of catenary file "{}", which the scenery doesn't include)",
                anchor.data.name.empty() ? std::string( "none" ) : anchor.data.name, anchor.file, anchor.data.file ) );
            continue;
        }
        assemble_anchor( anchor );
    }
    for( auto const index : chains ) { rebuild_chain( Chains[ index ] ); }
}

} // namespace

void link_overlaps();

void
catenary_scene_loaded() {
    loadTiming().scenery = true;
    world_geometry::PlacementResume const placed { loading().placement };
    auto pending { std::move( loading().pending ) };
    loading().pending.clear();
    for( auto &[ source, content ] : pending ) {
        // wpisy scenerii rozbierane po jednym: łańcuchy sprawdzone dopiero względem wszystkich wpisów pliku
        std::vector<std::string> errors;
        catenary::check_chain_references( content, source, errors );
        for( auto const &error : errors ) { ErrorLog( error ); }
        add_content( content, source );
    }
    attach_foreign_anchors();
    link_overlaps();
    // przęsła naprężenia łańcuchów o różnych zasilaczach bez izolacji: dawniej rozdzielone przez same nazwy, teraz zwarte
    for( std::size_t chain = 0; chain < Chains.size(); ++chain ) {
        if( Chains[ chain ].removed ) { continue; }
        for( auto const &overlap : catenary_chain_overlaps( chain ) ) {
            auto const &other { Chains[ overlap.other ] };
            if( overlap.other < chain || false == overlap.connected || other.data.power == Chains[ chain ].data.power ) { continue; }
            WriteLog( std::format( R"fmt(Catenary: the tension overlap of chains "{}" ({}) and "{}" ({}) isn't insulated, so it shorts them; )fmt"
                "mark it insulated if they are to be apart", Chains[ chain ].data.name, Chains[ chain ].data.power, other.data.name, other.data.power ) );
        }
    }
}

namespace {

// komórki siatki 20 m, przez które przechodzi obwiednia przęsła (z zapasem Margin)
struct grid_range {
    long long x0;
    long long x1;
    long long z0;
    long long z1;
};

grid_range
span_cells( TTraction const &Span, double const Margin ) {
    auto const cell = []( double const X ) { return static_cast<long long>( std::floor( X / 20.0 ) ); };
    auto const &a { Span.SceneryPoint( 0 ) };
    auto const &b { Span.SceneryPoint( 1 ) };
    return { cell( std::min( a.x, b.x ) - Margin ), cell( std::max( a.x, b.x ) + Margin ), cell( std::min( a.z, b.z ) - Margin ), cell( std::max( a.z, b.z ) + Margin ) };
}

using span_grid = std::map<std::pair<long long, long long>, std::vector<std::pair<std::size_t, TTraction *>>>;

// siatka 20 m: przęsło w każdym oczku, przez które przechodzi jego obwiednia z zapasem na ślizg (krzyżujące się przęsła nad
// rozjazdem mają końce daleko od siebie)
void
add_to_grid( span_grid &Grid, std::size_t const Chain, TTraction *Span ) {
    auto const range { span_cells( *Span, 1.0 ) };
    for( auto x { range.x0 }; x <= range.x1; ++x ) {
        for( auto z { range.z0 }; z <= range.z1; ++z ) { Grid[ { x, z } ].emplace_back( Chain, Span ); }
    }
}

span_grid
overlap_grid() {
    span_grid grid;
    for( std::size_t chain = 0; chain < Chains.size(); ++chain ) {
        if( Chains[ chain ].removed ) { continue; }
        for( std::size_t index = 0; index < Chains[ chain ].spans.size(); ++index ) {
            auto *span { Chains[ chain ].spans[ index ] };
            if( span != nullptr && span_shared( Chains[ chain ], index ) != 0 ) { add_to_grid( grid, chain, span ); }
        }
    }
    return grid;
}

// przęsło innego łańcucha w tym samym miejscu, wśród przęseł jednej komórki; brak - pierwsze skrzyżowane zapisane w Crossing
TTraction *
overlap_in_cell( std::vector<std::pair<std::size_t, TTraction *>> const &Cell, std::size_t const Chain, TTraction const &Span, TTraction *&Crossing ) {
    for( auto const &[ otherchain, other ] : Cell ) {
        if( otherchain == Chain ) { continue; }
        if( overlap_ends( Span.SceneryPoint( 0 ), Span.SceneryPoint( 1 ), other->SceneryPoint( 0 ), other->SceneryPoint( 1 ) ) ) { return other; }
        if( Crossing == nullptr && crossing_ends( Span.SceneryPoint( 0 ), Span.SceneryPoint( 1 ), other->SceneryPoint( 0 ), other->SceneryPoint( 1 ) ) ) { Crossing = other; }
    }
    // a shortened tension overlap comes before the other spans in reach there, such as the ones to the anchors
    auto const &chain { Chains[ Chain ] };
    if( auto const index { std::ranges::find( chain.spans, &Span ) }; index != chain.spans.end() ) {
        if( auto *found { short_overlap_span( chain, static_cast<std::size_t>( index - chain.spans.begin() ), Span.SceneryPoint( 0 ), Span.SceneryPoint( 1 ) ) }; found != nullptr ) { Crossing = found; }
    }
    return nullptr;
}

// przęsło innego łańcucha, z którym to ma bieżnię wspólną
TTraction *
overlap_partner( span_grid const &Grid, std::size_t const Chain, TTraction const &Span ) {
    TTraction *crossing { nullptr };
    auto const range { span_cells( Span, 0.0 ) };
    for( auto x { range.x0 }; x <= range.x1; ++x ) {
        for( auto z { range.z0 }; z <= range.z1; ++z ) {
            auto const bucket { Grid.find( { x, z } ) };
            if( bucket == Grid.end() ) { continue; }
            if( auto *found { overlap_in_cell( bucket->second, Chain, Span, crossing ) }; found != nullptr ) { return found; }
        }
    }
    return crossing;
}

// przęsło dostaje bieżnię wspólną z Other
void
share_running_line( TTraction &Span, TTraction &Other ) {
    Span.asParallel = Other.name();
    // w kółko z tamtym od razu (InitTraction, gdy jeszcze będzie, pomija przęsła już połączone)
    if( Span.hvParallel == nullptr ) {
        Span.hvParallel = ( Other.hvParallel != nullptr ? Other.hvParallel : &Other );
        Other.hvParallel = &Span;
    }
}

} // namespace

// przęsła naprężenia po wczytaniu scenerii: przęsła części wspólnej dwóch łańcuchów dostają bieżnię wspólną. Końce przęseł
// w komórkach 2 m, żeby nie porównywać każdego z każdym
void
link_overlaps() {
    auto const grid { overlap_grid() };
    std::size_t linked { 0 };
    for( std::size_t chain = 0; chain < Chains.size(); ++chain ) {
        if( Chains[ chain ].removed || false == Chains[ chain ].data.parallel.empty() ) { continue; }
        for( std::size_t index = 0; index < Chains[ chain ].spans.size(); ++index ) {
            auto *span { Chains[ chain ].spans[ index ] };
            if( span == nullptr || false == span->asParallel.empty() || span_shared( Chains[ chain ], index ) == 0 ) { continue; }
            auto *found { overlap_partner( grid, chain, *span ) };
            if( found == nullptr ) { continue; }
            share_running_line( *span, *found );
            ++linked;
        }
    }
    if( linked > 0 ) { WriteLog( std::format( "Catenary: {} spans of tension overlaps and over switches share the running line with the other chain (parallel)", linked ).c_str() ); }
}

namespace {

// komentarze z początku pliku, żeby zapis z edytora ich nie zgubił
std::string
catenary_file_header( std::string const &Filename ) {
    std::string header;
    std::istringstream source { catenaryFileText( Global.asCurrentSceneryPath + Filename ) };
    std::string line;
    while( std::getline( source, line ) ) {
        if( false == line.empty() && line.back() == '\r' ) { line.pop_back(); }
        auto const first { line.find_first_not_of( " \t" ) };
        if( first == std::string::npos ) { continue; }
        if( line.compare( first, 2, "//" ) != 0 ) { break; }
        header += line + "\n";
    }
    return header;
}

} // namespace

// obsługa dyrektywy "catenary" ze scenerii: wczytuje wskazany plik podwieszeń
void
catenary_scene_load( cParser &Input, double const *Offset ) {

    // nazwa pliku z zachowaniem wielkości liter, potem reszta dyrektywy do endcatenary
    auto const filename { Input.getToken<std::string>( false ) };
    if( filename.empty() || filename == "endcatenary" ) {
        ErrorLog( std::format( R"(Bad scenario: "catenary" without a file name in {})", Input.Place(Input.Line())) );
        return;
    }
    {
        std::string token;
        do {
            token = Input.getToken<std::string>();
        } while( false == token.empty() && token != "endcatenary" );
    }
    catenary_scene_load( filename, Offset );
}

void
catenary_scene_load( std::string const &filename, double const *Offset ) {

    if( false == Global.bLoadTraction ) { return; }
    keepPlacement();

    auto const parsestart { std::chrono::steady_clock::now() };
    std::vector<std::string> tokens;
    {
        cParser parser( filename, cParser::buffer_FILE, Global.asCurrentSceneryPath, Global.bLoadTraction );
        auto token { parser.getToken<std::string>( false ) };
        while( false == token.empty() ) {
            tokens.emplace_back( token );
            token = parser.getToken<std::string>( false );
        }
    }
    if( tokens.empty() ) {
        ErrorLog( "Bad scenario: catenary file \"" + filename + "\" is missing or empty" );
        // the scenery includes it all the same: the editor may put entries into it. Not into one which is there and can't be read, the save
        // would write over what nobody saw
        auto const path { Global.asCurrentSceneryPath + filename };
        if( std::error_code error; std::filesystem::exists( path, error ) && false == std::ifstream { path }.is_open() ) { return; }
        known_files().layers.try_emplace( filename, static_cast<std::size_t>( scene::Layers.handle() ) );
        if( file_named( filename ) == nullptr ) {
            scene_file known;
            known.name = filename;
            if( Offset != nullptr ) { std::copy( Offset, Offset + 3, known.origin.begin() ); }
            known.header = catenary_file_header( filename );
            known_files().list.emplace_back( known );
        }
        return;
    }
    catenary::suspension_file file;
    std::vector<std::string> errors;
    catenary::parse_suspensions( tokens, filename, file, errors );
    for( auto const &error : errors ) {
        ErrorLog( error );
    }
    catenary::shift_suspensions( file, Offset );
    if( false == loading().initialized ) {
        // rozbiór liczy się do plików, choć add_content zaczyna mierzyć dopiero od siebie
        loadTiming().parse += seconds_since( parsestart );
        if( loadTiming().running ) { loadTiming().files += seconds_since( parsestart ); }
    }
    add_content( file, filename );
    // wczytywany z pliku tej warstwy (tylko przy otwarciu scenerii do edycji, inaczej warstw nie ma)
    known_files().layers.try_emplace( filename, static_cast<std::size_t>( scene::Layers.handle() ) );
    if( file_named( filename ) == nullptr ) {
        scene_file known;
        known.name = filename;
        known.skin = file.skin;
        if( Offset != nullptr ) { std::copy( Offset, Offset + 3, known.origin.begin() ); }
        known.header = catenary_file_header( filename );
        known_files().list.emplace_back( known );
    }
    WriteLog( std::format( "Catenary: {} suspension(s) loaded from file \"{}\"", file.entries.size(), filename ).c_str() );
    if( loading().initialized ) {
        // dyrektywa po FirstInit: tory, przęsła i modele już są, więc nie ma na co czekać
        catenary_scene_resolve();
    }
}

namespace {

// what the first binding of the suspensions has done so far
struct resolve_count {
    std::size_t complete { 0 };
    std::size_t assembled { 0 };
    std::size_t parts { 0 };
};

// przęsła z listy nazw; false - któregoś nie ma albo nie ma typu sieci (zgłoszone)
bool
find_named_spans( std::string const &Label, std::vector<std::string> const &Names, std::vector<TTraction *> &Spans ) {
    auto good { true };
    Spans.clear();
    for( auto const &name : Names ) {
        auto *span { simulation::Traction.find( name ) };
        if( span == nullptr ) {
            ErrorLog( Label + "refers to nonexistent traction piece \"" + name + "\"" );
            good = false;
            continue;
        }
        if( catenary_span_symbol( *span ).empty() ) {
            ErrorLog( Label + "refers to traction piece \"" + name + "\" which has no network type" );
            good = false;
        }
        Spans.emplace_back( span );
    }
    return good;
}

// podwieszenie z nazwami modelu i przęseł
void
bind_suspension( scene_suspension &Suspension, resolve_count &Count ) {
    auto const &data { Suspension.data };
    auto const label { "Bad scenario: suspension \"" + ( data.name.empty() ? std::string( "none" ) : data.name ) + "\" " };
    auto good { true };
    Suspension.support = simulation::Instances.find( data.support );
    if( Suspension.support == nullptr ) {
        ErrorLog( label + "refers to nonexistent support model \"" + data.support + "\"" );
        good = false;
    }
    if( false == find_named_spans( label, data.messenger, Suspension.messenger ) ) { good = false; }
    if( false == find_named_spans( label, data.contact, Suspension.contact ) ) { good = false; }
    if( good ) { ++Count.complete; }
}

// wpis z punktami podanymi wprost: nie ma czego wiązać, od razu składanie wysięgnika; na słupie z kilkoma wysięgnikami - do Grouped
void
resolve_placed( std::size_t const Index, resolve_count &Count, std::vector<std::size_t> &Grouped ) {
    ++Count.complete;
    auto const *catalog { cantilevers() };
    if( catalog == nullptr ) { return; }
    if( Suspensions[ Index ].data.has_pole && pole_group( Index ).size() > 1 ) { Grouped.push_back( Index ); return; }
    if( auto const count { assemble_alone( Index, *catalog ) }; count > 0 ) { ++Count.assembled; Count.parts += count; }
}

// wysięgniki na słupach z kilkoma wysięgnikami, całymi słupami
void
assemble_pole_groups( std::vector<std::size_t> const &Grouped, resolve_count &Count ) {
    auto const *catalog { Grouped.empty() ? nullptr : cantilevers() };
    if( catalog == nullptr ) { return; }
    std::set<std::size_t> done;
    for( auto const index : Grouped ) {
        if( done.contains( index ) ) { continue; }
        auto const group { pole_group( index ) };
        done.insert( group.begin(), group.end() );
        for( auto const member : group ) { drop_parts( Suspensions[ member ] ); }
        assemble_group( group, *catalog, Count.assembled, Count.parts );
    }
}

// kotwienie środkowe łańcucha wypada przy teowniku
bool
middle_at_tee( scene_chain const &Chain, catenary::cantilever_catalog const &Catalog ) {
    auto const index { suspension_named( Chain.file, Chain.data.middle ) };
    if( index >= Suspensions.size() || false == Suspensions[ index ].has_saddle ) { return false; }
    auto const *scheme { Catalog.scheme( Suspensions[ index ].data.card, Suspensions[ index ].data.execution ) };
    return scheme != nullptr && scheme->assembly.starts_with( "tee_" );
}

// kotwienia środkowe przy teownikach od nowa: obejma liny kotwienia staje obok siodła liny nośnej, a wysięgniki złożyły
// się dopiero teraz (łańcuchy powstały przy wczytaniu)
void
renew_tee_middles() {
    auto const anymiddle { std::ranges::any_of( Chains, []( scene_chain const &Chain ) { return false == Chain.removed && false == Chain.data.middle.empty(); } ) };
    auto const *catalog { anymiddle ? cantilevers() : nullptr };
    if( catalog == nullptr ) { return; }
    for( auto &chain : Chains ) {
        if( chain.removed || chain.data.middle.empty() || false == middle_at_tee( chain, *catalog ) ) { continue; }
        assemble_middle( chain );
        if( chain.middle_span == static_cast<std::size_t>( -1 ) ) { continue; }
        for( auto const span : { chain.middle_span, chain.middle_span + 1 } ) { rebuild_span( chain, span ); }
    }
}

// wysięgniki obrócone od temperatury (kotwienie środkowe): końce przęseł poszły za nimi, a łańcuchy powstały przy wczytaniu
// First: pierwsze podwieszenie związane teraz
void
renew_swung_chains( std::size_t const First ) {
    for( auto &chain : Chains ) {
        if( chain.removed || chain.data.middle.empty() ) { continue; }
        chain.swing_temperature = Global.AirTemperature;
        if( auto const swung = [ &chain, First ]( std::string const &Name ) {
                auto const index { suspension_named( chain.file, Name ) };
                return index >= First && index < Suspensions.size() && Suspensions[ index ].swing != 0.0; };
            std::ranges::none_of( chain.data.suspensions, swung ) ) { continue; }
        for( std::size_t span = 0; span < chain.spans.size(); ++span ) { rebuild_span( chain, span ); }
    }
}

// second nets and clamps of the lower messenger wire; drugie sieci wysięgników: punkty są dopiero z ich złożenia, a łańcuchy powstały przy wczytaniu - przęsła przy nich od nowa
void
renew_second_nets() {
    std::vector<std::string> nets;
    for( auto const &chain : Chains ) { if( false == chain.removed ) { nets.insert( nets.end(), chain.data.second_net.begin(), chain.data.second_net.end() ); } }
    for( auto &chain : Chains ) {
        if( chain.removed ) { continue; }
        auto const offset { chain.data.anchor_start.empty() ? 0u : 1u };
        auto const &names { chain.data.suspensions };
        for( std::size_t position = 0; position < names.size(); ++position ) {
            auto const point { position + offset };
            if( std::ranges::find( nets, names[ position ] ) == nets.end() && low_rope_at( chain, point ) == nullptr ) { continue; }
            if( point > 0 ) { rebuild_span( chain, point - 1 ); }
            rebuild_span( chain, point );
        }
    }
}

// linki proceduralne wysięgników: podwieszenia złożone dopiero przy wiązaniu, przęsła powstały przy wczytaniu
void
attach_all_span_solids() {
    for( auto &chain : Chains ) {
        if( chain.removed ) { continue; }
        for( std::size_t span = 0; span < chain.spans.size(); ++span ) { attach_span_solids( chain, span ); }
    }
}

} // namespace

// po wczytaniu scenerii: wiąże podwieszenia z konstrukcjami wsporczymi i przęsłami po nazwach, zgłasza braki
void
catenary_scene_resolve() {
    auto const scenery { loadTiming().scenery };

    world_geometry::PlacementResume const placed { loading().placement };
    auto const resolvestart { std::chrono::steady_clock::now() };
    // wpisy ze scenerii bez wywołania catenary_scene_loaded() przed InitTraction
    if( false == loading().initialized && false == loading().pending.empty() ) { catenary_scene_loaded(); }
    else if( false == loading().initialized ) {
        attach_foreign_anchors();
        link_overlaps();
    }
    auto const firstresolve { false == loading().initialized };
    loading().initialized = true;
    if( loading().resolved >= Suspensions.size() ) { return; }

    pole_grid_scope const poles;
    auto const first { loading().resolved };
    resolve_count count;
    std::vector<std::size_t> grouped;     // wysięgniki na słupach z kilkoma wysięgnikami: po pętli, całymi słupami
    for( ; loading().resolved < Suspensions.size(); ++loading().resolved ) {
        auto &suspension { Suspensions[ loading().resolved ] };
        if( suspension.removed ) { continue; }
        if( suspension.data.has_at ) { resolve_placed( loading().resolved, count, grouped ); }
        else { bind_suspension( suspension, count ); }
    }
    assemble_pole_groups( grouped, count );
    renew_tee_middles();
    renew_swung_chains( first );
    renew_second_nets();
    // części przęseł liczone z kształtu liny (izolatory sekcyjne, przęsła izolowane, łączniki 0640): przęsła powstały przy wczytaniu,
    // przed połączeniem z sąsiadami (InitTraction), więc z liną bez linek Y - od nowa, raz po pierwszym powiązaniu scenerii
    if( firstresolve ) {
        for( auto &chain : Chains ) { refit_span_parts( chain ); }
    }
    attach_all_span_solids();
    WriteLog( std::format( "Catenary: {} of {} suspension(s) linked to supports and traction pieces", count.complete, Suspensions.size() - first ).c_str() );
    if( count.assembled > 0 ) {
        WriteLog( std::format( "Catenary: {} cantilever(s) assembled from {} part(s)", count.assembled, count.parts ).c_str() );
    }
    if( firstresolve && loadTiming().running && scenery ) {
        auto &timing { loadTiming() };
        timing.running = false;
        timing.scenery = false;
        // czas samej sieci: pliki (rozrzucone po wczytywaniu scenerii) i to powiązanie; reszta scenerii wczytywana pomiędzy - nie
        auto const binding { seconds_since( resolvestart ) };
        auto const total { timing.files + binding };
        WriteLog( std::format( "Catenary: loaded in {:.2f} s - files {:.2f} s (of which text {:.2f} s), binding {:.2f} s; "
            "in all {} part model(s) placed in {:.2f} s, spans made in {:.2f} s; solving and the rest {:.2f} s",
            total, timing.files, timing.parse, binding, timing.model_count, timing.models, timing.spans,
            total - timing.models - timing.spans - timing.parse ) );
    }
}

// zmienia katalog, z którego czytany jest katalog wysięgników; domyślnie "data/". do testów poza symulatorem
void
catenary_scene_data( std::string_view Directory ) {

    data_directory() = Directory;
    if( false == data_directory().empty() && data_directory().back() != '/' && data_directory().back() != '\\' ) { data_directory() += '/'; }
}

// przed wczytaniem nowej scenerii: usuwa podwieszenia poprzedniej
namespace {
void forget_raised();
} // namespace

void
catenary_scene_clear() {

    // punkty części z modeli dostępne od wczytania scenerii: rejestrowane dopiero przy pierwszej bryle przęsła z bliska nie działały
    // przy wiązaniu scenerii i zostawały bryły zastępcze (uchwyt linki odgromnika na linie nośnej)
    catenary_fittings_register();
    loose_sway().slots.fill( static_cast<std::size_t>( -1 ) );
    loose_sway().searchdue = 0.0;
    Suspensions.clear();
    forget_suspension_names();
    forget_raised();
    Chains.clear();
    Gantries.clear();
    Anchors.clear();
    for( auto const &earthing : Earthings ) { for( auto *part : earthing.parts ) { catenary_part_delete( part ); } }
    Earthings.clear();
    Disconnectors.clear();
    disconnector_state().parts.clear(); // by the addresses of the models, which the next scenery may get for its own
    Substations.clear();
    ++disconnector_state().generation;
    known_files().list.clear();
    known_files().layers.clear();
    known_files().inline_entries.clear();
    loading().pending.clear();
    loading().notes.clear();
    loading().resolved = 0;
    loading().initialized = false;
    loading().placement.reset();
    loadTiming() = load_timing {}; // a net loaded by the tests or the editor leaves it running
}

// ---- edytor scenerii -------------------------------------------------------------------------------------------------

catenary::cantilever_catalog const *
catenary_scene_catalog() {
    return cantilevers();
}

catenary::layout_tables const &
catenary_scene_layout() {
    return layout();
}

catenary::line_tables const &
catenary_scene_lines() {
    static catenary::line_tables const lines { [] {
        catenary::line_tables loaded;
        std::vector<std::string> errors;
        // plik jest tylko podpowiedzią, bez niego edytor po prostu jej nie ma
        loaded.load( data_directory() + "traction_lines.txt", errors );
        for( auto const &error : errors ) { ErrorLog( error ); }
        return loaded;
    }() };
    return lines;
}

// szablony przęseł naprężenia (traction_overlaps.txt); czytane przy pierwszym użyciu, brak pliku = pusta lista
std::vector<catenary::overlap_card> const &
catenary_scene_overlaps() {
    static std::vector<catenary::overlap_card> cards;
    if( static bool loaded { false }; false == loaded ) {
        loaded = true;
        std::vector<std::string> errors;
        if( auto const filename { data_directory() + "traction_overlaps.txt" }; false == catenary::load_overlaps( filename, cards, errors ) ) {
            WriteLog( ( "Catenary: file \"" + filename + "\" is missing, no tension overlap templates in the editor" ).c_str() );
        }
        for( auto const &error : errors ) { ErrorLog( error ); }
    }
    return cards;
}

catenary::structure_catalog const &
catenary_scene_structures() {
    static catenary::structure_catalog catalog;
    if( static bool loaded { false }; false == loaded ) {
        loaded = true;
        std::vector<std::string> errors;
        if( auto const filename { data_directory() + "traction_catalog.txt" }; false == catalog.load( filename, errors ) ) {
            WriteLog( ( "Catenary: file \"" + filename + "\" is missing, the editor picks the cards without the described catalogue" ).c_str() );
        }
        for( auto const &error : errors ) { ErrorLog( error ); }
    }
    return catalog;
}

std::size_t
catenary_scene_size() {
    return Suspensions.size();
}

catenary::suspension const *
catenary_scene_get( std::size_t const Index ) {
    if( Index >= Suspensions.size() || Suspensions[ Index ].removed ) { return nullptr; }
    return &Suspensions[ Index ].data;
}

std::string
catenary_scene_file_of( std::size_t const Index ) {
    return ( Index < Suspensions.size() ? Suspensions[ Index ].file : std::string() );
}

std::size_t
catenary_scene_parts( std::size_t const Index ) {
    return ( Index < Suspensions.size() ? Suspensions[ Index ].parts.size() : 0 );
}

std::vector<std::string>
catenary_scene_files() {
    std::vector<std::string> names;
    for( auto const &file : known_files().list ) { names.push_back( file.name ); }
    return names;
}

namespace {

// składa wysięgnik podwieszenia od nowa, w parasolu razem z drugim wysięgnikiem
void
reassemble( std::size_t const Index ) {
    auto const *catalog { cantilevers() };
    auto &suspension { Suspensions[ Index ] };
    if( catalog == nullptr || suspension.removed || false == suspension.data.has_at ) { return; }
    std::size_t assembled { 0 };
    std::size_t parts { 0 };
    // słup z kilkoma wysięgnikami: wszystkie od nowa
    if( auto const members { suspension.data.has_pole ? pole_group( Index ) : std::vector<std::size_t>{} }; members.size() > 1 ) {
        for( auto const index : members ) { drop_parts( Suspensions[ index ] ); }
        assemble_group( members, *catalog, assembled, parts );
        return;
    }
    drop_parts( suspension );
    assemble_alone( Index, *catalog );
    // odciągi wielotorowe idące dalej od tego: ich liny zaczynają się na nim
    for( std::size_t index = 0; index < Suspensions.size(); ++index ) {
        if( index != Index && pulled_from( Suspensions[ index ], Suspensions[ Index ] ) ) { reassemble( index ); }
    }
}

// podwieszenie w miejscu K listy łańcucha, gdy ma słup
catenary::suspension const *
chain_pole( scene_chain const &Chain, std::size_t const K ) {
    auto const index { suspension_named( Chain.file, Chain.data.suspensions[ K ] ) };
    return index < Suspensions.size() && Suspensions[ index ].data.has_pole ? &Suspensions[ index ].data : nullptr;
}

// brak któregoś słupa albo dwa różne słupy
bool
poles_differ( catenary::suspension const *First, catenary::suspension const *Second ) {
    return First == nullptr || Second == nullptr || std::hypot( Second->pole[ 0 ] - First->pole[ 0 ], Second->pole[ 2 ] - First->pole[ 2 ] ) >= 0.05;
}

// ostatnie miejsce listy na tym samym słupie, idąc od K krokiem Step
std::size_t
last_on_pole( scene_chain const &Chain, std::size_t K, int const Step ) {
    while( Step < 0 ? K > 0 : K + 1 < Chain.data.suspensions.size() ) {
        auto const next { Step < 0 ? K - 1 : K + 1 };
        if( poles_differ( chain_pole( Chain, K ), chain_pole( Chain, next ) ) ) { break; }
        K = next;
    }
    return K;
}

// w którymś z miejsc From..To listy linę trzyma inny wysięgnik
bool
rope_held_elsewhere( scene_chain const &Chain, std::size_t const From, std::size_t const To ) {
    for( auto k { From }; k <= To; ++k ) {
        if( rope_holder( Chain, k ) != Chain.data.suspensions[ k ] ) { return true; }
    }
    return false;
}

// miejsca First..Last listy łańcucha, w których lina albo drut zależą od podwieszenia Position: inne wysięgniki jego słupa (drut idzie prosto
// między odciągami nad wysięgnikiem samej liny), a na sąsiednim słupie te, przy których linę trzyma inny wysięgnik (lina idzie prosto od niego
// tutaj). Przęsła przy samym Position robi follow_chains
void
rebuild_dependent_spans( scene_chain &Chain, std::size_t const Position, std::size_t const Point ) {
    auto first { last_on_pole( Chain, Position, -1 ) };
    auto last { last_on_pole( Chain, Position, 1 ) };
    if( first > 0 ) {
        if( auto const outer { last_on_pole( Chain, first - 1, -1 ) }; rope_held_elsewhere( Chain, outer, first - 1 ) ) { first = outer; }
    }
    if( last + 1 < Chain.data.suspensions.size() ) {
        if( auto const outer { last_on_pole( Chain, last + 1, 1 ) }; rope_held_elsewhere( Chain, last + 1, outer ) ) { last = outer; }
    }
    // przęsło k zaczyna się w punkcie k łańcucha
    auto const offset { Point - Position };
    for( auto span { first + offset > 0 ? first + offset - 1 : 0 }; span <= last + offset; ++span ) {
        if( span != Point && span + 1 != Point ) { rebuild_span( Chain, span ); }
    }
}

// kotwienia na słupie podwieszenia, z ich łańcuchami
void
follow_own_anchors( scene_suspension const &Suspension ) {
    for( auto &anchor : Anchors ) {
        if( anchor.removed || anchor.data.on != Suspension.data.name || anchor_pole_file( anchor ) != Suspension.file ) { continue; }
        assemble_anchor( anchor );
        follow_anchor( anchor );
    }
}

// podwieszenie trzyma linę w miejscu innych: ich linki celują w nią
void
follow_held_messengers( std::size_t const Index ) {
    auto const &suspension { Suspensions[ Index ] };
    for( auto const &chain : Chains ) {
        if( chain.removed || chain.file != suspension.file ) { continue; }
        for( auto const &[ held, holder ] : chain.data.messenger_from ) {
            if( holder != suspension.data.name || held == holder ) { continue; }
            if( auto const index { suspension_named( chain.file, held ) }; index < Suspensions.size() && index != Index ) { reassemble( index ); }
        }
    }
}

void
assemble_named_anchor( scene_chain const &Chain, std::string const &Name ) {
    if( Name.empty() ) { return; }
    if( auto *anchor { anchor_named( Chain.file, Name ) }; anchor != nullptr ) { assemble_anchor( *anchor ); }
}

// skrajne podwieszenie: kotwienie celuje w nie łańcuchami do drutów; przewody zakotwione osobno
void
follow_end_anchors( scene_chain const &Chain, std::size_t const Position ) {
    auto const &data { Chain.data };
    auto const count { data.suspensions.size() };
    auto const first { Position == 0 };
    auto const last { false == first && Position + 1 == count };
    if( first ) { assemble_named_anchor( Chain, data.anchor_start ); }
    if( last ) { assemble_named_anchor( Chain, data.anchor_end ); }
    // lina kotwiona na słupie wysięgnika samych przewodów: jej urządzenie celuje w podwieszenie przed nim
    if( Position == 1 && messenger_ends_early( Chain, 0 ) ) { assemble_named_anchor( Chain, data.anchor_start ); }
    if( Position + 2 == count && messenger_ends_early( Chain, 1 ) ) { assemble_named_anchor( Chain, data.anchor_end ); }
    if( first ) { assemble_named_anchor( Chain, data.anchor_start_contact ); }
    if( last ) { assemble_named_anchor( Chain, data.anchor_end_contact ); }
}

// kotwienie środkowe przy podwieszeniu Position (jego punkt - Point) albo przy sąsiednim: od nowa, z oboma przęsłami przy nim
void
follow_middle( scene_chain &Chain, std::size_t const Position, std::size_t const Point ) {
    if( Chain.data.middle.empty() ) { return; }
    auto const &names { Chain.data.suspensions };
    auto const middle { std::ranges::find( names, Chain.data.middle ) };
    if( auto const at { static_cast<std::size_t>( middle - names.begin() ) }; middle == names.end() || Position + 1 < at || Position > at + 1 ) { return; }
    assemble_middle( Chain );
    for( auto const span : { Chain.middle_span, Chain.middle_span + 1 } ) {
        if( span != Point && span + 1 != Point ) { rebuild_span( Chain, span ); }
    }
}

// przęsła, kotwienie końca i kotwienie środkowe łańcucha przy jego podwieszeniu Position
void
follow_chain_at( scene_chain &Chain, std::size_t const Position ) {
    follow_end_anchors( Chain, Position );
    auto const point { Position + ( Chain.data.anchor_start.empty() ? 0 : 1 ) };
    follow_middle( Chain, Position, point );
    if( point > 0 ) { rebuild_span( Chain, point - 1 ); }
    rebuild_span( Chain, point );
    rebuild_dependent_spans( Chain, Position, point );
    // kotwienie środkowe jeszcze raz na przęsłach już przestawionych (uchwyty na narysowanej linie i przewodach)
    if( Chain.middle_span != static_cast<std::size_t>( -1 ) && point + 1 >= Chain.middle_span && point <= Chain.middle_span + 2 ) {
        assemble_middle( Chain );
        for( auto const span : { Chain.middle_span, Chain.middle_span + 1 } ) { span_extras( Chain, span ); }
    }
}

// miejsca First..Last listy łańcucha: wysięgniki z linkami na linie przęseł złożone jeszcze raz, gdy przęsła już stoją (Jan 2026-12-26:
// po zmianie hk linki szły do liny sprzed zmiany - wysięgnik składa się przed przęsłami)
void
refit_cords( scene_chain const &Chain, std::size_t const First, std::size_t const Last ) {
    if( false == loading().initialized ) { return; }
    for( auto position { First }; position <= Last && position < Chain.data.suspensions.size(); ++position ) {
        auto const index { suspension_named( Chain.file, Chain.data.suspensions[ position ] ) };
        if( index >= Suspensions.size() || false == Suspensions[ index ].cords_on_span ) { continue; }
        reassemble( index );
        reattach_around( index );
    }
}

// połączenia innych łańcuchów z tym i odłączniki do niego: ich linki idą za jego przęsłami
void
follow_connections( scene_chain const &Chain ) {
    if( Chain.data.name.empty() ) { return; }
    for( auto &other : Chains ) {
        if( other.removed || &other == &Chain || other.file != Chain.file ) { continue; }
        auto const offset { other.data.anchor_start.empty() ? 0u : 1u };
        for( auto const &connection : other.data.connections ) {
            if( connection.other != Chain.data.name ) { continue; }
            auto const found { std::ranges::find( other.data.suspensions, connection.after ) };
            if( found != other.data.suspensions.end() ) { span_extras( other, static_cast<std::size_t>( found - other.data.suspensions.begin() ) + offset ); }
        }
    }
    for( auto const &item : Disconnectors ) {
        if( false == item.removed && item.file == Chain.file && item.data.to_chain == Chain.data.name && item.data.from_chain != Chain.data.name ) { refresh_disconnector( item ); }
    }
    follow_section_breaks( Chain );
}

// przęsła łańcuchów przy podwieszeniu idą za nim, kotwienia na jego słupie też
void
follow_chains( std::size_t const Index ) {
    auto const &suspension { Suspensions[ Index ] };
    if( suspension.data.name.empty() ) { return; }
    follow_own_anchors( suspension );
    follow_held_messengers( Index );
    for( auto &chain : Chains ) {
        if( chain.removed || chain.file != suspension.file ) { continue; }
        auto const &names { chain.data.suspensions };
        for( std::size_t position = 0; position < names.size(); ++position ) {
            if( names[ position ] != suspension.data.name && catenary::messenger_holder( chain.data, names[ position ] ) != suspension.data.name ) { continue; }
            follow_chain_at( chain, position );
            // lina przęseł przy sąsiednich słupach też jest teraz inna
            auto const first { last_on_pole( chain, position, -1 ) };
            refit_cords( chain, first > 0 ? last_on_pole( chain, first - 1, -1 ) : 0, last_on_pole( chain, std::min( last_on_pole( chain, position, 1 ) + 1, names.size() - 1 ), 1 ) );
            follow_connections( chain );
        }
    }
}

void
mark_changed( std::string const &File ) {
    if( auto *file { file_named( File ) }; file != nullptr ) { file->changed = true; }
}

// a file the scenery doesn't have yet, for the first entry put into it
void
make_file( std::string const &File ) {
    if( file_named( File ) == nullptr ) {
        scene_file created;
        created.name = File;
        created.created = true;
        created.header = "// Plik sieci trakcyjnej (podwieszenia), zalozony w edytorze scenerii.\n";
        known_files().list.emplace_back( created );
    }
}

} // namespace

std::size_t
catenary_scene_add( std::string const &File, catenary::suspension const &Data ) {

    make_file( File );
    scene_suspension suspension;
    suspension.data = Data;
    // nowy wpis bez numeru słupa (zrobiony z ustawień innego miał jego numer): numer daje numerowanie albo ręczny wpis
    suspension.data.number = {};
    suspension.file = File;
    auto const *file { file_named( File ) };
    suspension.skin = ( Data.skin.empty() ? file->skin : Data.skin );
    Suspensions.emplace_back( suspension );
    auto const index { Suspensions.size() - 1 };
    // wpis dodany po wczytaniu scenerii nie przejdzie już przez catenary_scene_resolve()
    if( loading().resolved == index ) { ++loading().resolved; }
    mark_changed( File );
    // odciąg dalszy: tamten odciąg staje się pośrednim (zacisk 5640 zamiast owinięcia liny) - składany od nowa, a z nim ten
    if( auto const from { Data.pull_from.empty() ? Suspensions.size() : suspension_named( File, Data.pull_from ) }; from < Suspensions.size() ) { reassemble( from ); }
    else { reassemble( index ); }
    return index;
}

namespace {

// zmienił się tylko wskaźnik We wysięgnika (rodzaj, zużycie, lico, położenie; użytkownik 2026-12-17: każda zmiana przycinała na pół
// sekundy): druty, słup i wszystko, co od nich zależy, zostaje, więc bez przęseł łańcucha, kotwień i uszynienia
bool
only_sign_changed( catenary::suspension const &Old, catenary::suspension const &New ) {
    if( Old.sign == New.sign && Old.sign_skin == New.sign_skin && Old.sign_back == New.sign_back && Old.sign_above == New.sign_above
     && Old.sign2 == New.sign2 && Old.sign2_skin == New.sign2_skin && Old.sign2_above == New.sign2_above ) { return false; }
    auto same { New };
    same.sign = Old.sign;
    same.sign_skin = Old.sign_skin;
    same.sign_back = Old.sign_back;
    same.sign_above = Old.sign_above;
    same.sign2 = Old.sign2;
    same.sign2_skin = Old.sign2_skin;
    same.sign2_above = Old.sign2_above;
    return catenary::write_suspension( same ) == catenary::write_suspension( Old );
}

// sam numer słupu inny (numerowanie w edytorze, użytkownik 2026-12-17): wpis zapisany jak był poza numerem - nic do składania od nowa
template <typename Entry, typename Writer>
bool
only_number_changed( Entry const &Old, Entry const &New, Writer const &Write ) {
    if( catenary::write_pole_number( Old.number ) == catenary::write_pole_number( New.number ) ) { return false; }
    auto same { New };
    same.number = Old.number;
    return Write( same ) == Write( Old );
}

} // namespace

bool
catenary_scene_update( std::size_t const Index, catenary::suspension const &Data ) {

    if( Index >= Suspensions.size() || Suspensions[ Index ].removed ) { return false; }
    auto &suspension { Suspensions[ Index ] };
    if( only_number_changed( suspension.data, Data, catenary::write_suspension ) ) {
        suspension.data = Data;
        mark_changed( suspension.file );
        reattach_around( Index );
        return true;
    }
    // sam wskaźnik We: od nowa tylko ten wysięgnik (only_sign_changed)
    if( only_sign_changed( suspension.data, Data ) ) {
        suspension.data = Data;
        mark_changed( suspension.file );
        reassemble( Index );
        reattach_around( Index );
        return true;
    }
    // słup przesunięty albo zmieniony: wysięgniki, które zostają na starym miejscu, składają się od nowa bez niego
    auto const before { suspension.data.has_pole ? pole_group( Index ) : std::vector<std::size_t>{} };
    auto const renamed { suspension.data.name != Data.name };
    suspension.data = Data;
    if( renamed ) { forget_suspension_names(); }
    auto const *file { file_named( suspension.file ) };
    if( false == Data.skin.empty() ) { suspension.skin = Data.skin; }
    else { suspension.skin = ( file != nullptr ? file->skin : std::string() ); }
    mark_changed( suspension.file );
    for( auto const index : before ) {
        if( index == Index ) { continue; }
        auto const now { pole_group( index ) };
        if( std::ranges::find( now, Index ) == now.end() ) { reassemble( index ); break; }
    }
    reassemble( Index );
    follow_chains( Index );
    follow_earthings( Index );
    return true;
}

// Jan 2026-12-19: suwak dolnego mocowania klatkował - każdy centymetr składał od nowa przęsła łańcucha, kotwienia i uszynienia, choć
// punkty drutu i liny zostają w miejscu
bool
catenary_scene_update_cantilever( std::size_t const Index, catenary::suspension const &Data ) {

    if( Index >= Suspensions.size() || Suspensions[ Index ].removed ) { return false; }
    Suspensions[ Index ].data = Data;
    mark_changed( Suspensions[ Index ].file );
    reassemble( Index );
    reattach_around( Index );
    return true;
}

namespace {

// usunięte podwieszenie wypada z łańcuchów; łańcuch z jednym podwieszeniem przestaje istnieć
void
remove_from_chains( scene_suspension const &Suspension ) {
    auto const &name { Suspension.data.name };
    if( name.empty() ) { return; }
    for( auto &chain : Chains ) {
        if( chain.removed || chain.file != Suspension.file ) { continue; }
        auto &names { chain.data.suspensions };
        auto const before { names.size() };
        std::erase( names, name );
        // lina nośna trzymana przez nie albo w jego punkcie: wraca do wysięgnika z listy
        auto &pairs { chain.data.messenger_from };
        auto const pairsbefore { pairs.size() };
        std::erase_if( pairs, [ &name ]( auto const &Pair ) { return Pair.first == name || Pair.second == name; } );
        auto &nets { chain.data.second_net };
        std::erase( nets, name );
        std::erase_if( chain.data.free_wires, [ &name ]( auto const &Free ) { return Free.first == name; } );
        std::erase_if( chain.data.pairs, [ &name ]( auto const &Pair ) { return Pair.from == name; } );
        for( auto &met : chain.data.section_break ) { if( met.pole == name ) { met = {}; } }
        if( names.size() == before && pairs.size() == pairsbefore ) { continue; }
        if( chain.data.too_short() ) { chain.removed = true; }
        rebuild_chain( chain );
    }
}

} // namespace

void
catenary_scene_remove( std::size_t const Index ) {

    if( Index >= Suspensions.size() || Suspensions[ Index ].removed ) { return; }
    auto &suspension { Suspensions[ Index ] };
    auto const group { suspension.data.has_pole ? pole_group( Index ) : std::vector<std::size_t>{} };
    drop_parts( suspension );
    suspension.removed = true;
    forget_suspension_names();
    mark_changed( suspension.file );
    // pozostałe wysięgniki słupa: od nowa (słup stawia teraz pierwszy z nich)
    for( auto const index : group ) { if( index != Index ) { reassemble( index ); break; } }
    // odciąg, od którego szedł ten (pull_from): już nie pośredni - lina owinięta zamiast zacisku 5640
    if( false == suspension.data.pull_from.empty() ) {
        if( auto const from { suspension_named( suspension.file, suspension.data.pull_from ) }; from < Suspensions.size() ) { reassemble( from ); }
    }
    remove_from_chains( suspension );
    // słup stawia teraz inny wysięgnik: jego tablica numerowa i linki tych, które zostały, na przęsłach
    for( auto const index : group ) { if( index != Index ) { reattach_around( index ); } }
}

bool
catenary_scene_restore( std::size_t const Index, catenary::suspension const &Data ) {

    if( Index >= Suspensions.size() ) { return false; }
    auto &suspension { Suspensions[ Index ] };
    suspension.removed = false;
    suspension.data = Data;
    forget_suspension_names();
    mark_changed( suspension.file );
    reassemble( Index );
    follow_chains( Index );
    follow_earthings( Index );
    return true;
}

bool
catenary_scene_probe( catenary::suspension const &Data, catenary::cantilever_result &Result ) {

    Result = catenary::cantilever_result();
    auto const *catalog { cantilevers() };
    if( catalog == nullptr ) { Result.warnings.emplace_back( "the cantilever catalogue isn't loaded" ); return false; }
    if( false == Data.has_at || false == ( Data.has_pole || Data.has_attach ) ) { Result.warnings.emplace_back( "the suspension has no explicit points" ); return false; }
    scene_suspension probe;
    probe.data = Data;
    glm::dvec3 wire;
    glm::dvec3 rope;
    glm::dvec3 attach;
    entry_points( Data, wire, rope, attach );
    return assemble( probe, *catalog, wire, ( Data.has_rope || Data.rope_shift != 0.0 ? &rope : nullptr ), attach, nullptr, &Result ) > 0;
}

bool
catenary_scene_changed() {
    return std::ranges::any_of( known_files().list, []( scene_file const &File ) { return File.changed; } );
}

std::vector<std::string>
catenary_scene_new_files() {
    std::vector<std::string> names;
    for( auto const &file : known_files().list ) { if( file.created && !known_files().inline_entries.contains( file.name ) ) { names.push_back( file.name ); } }
    return names;
}

bool
catenary_scene_file_inline( std::string const &File ) {
    return known_files().inline_entries.contains( File );
}

void
catenary_scene_file_inline( std::string const &File, bool const Inline ) {
    if( Inline ) { known_files().inline_entries.emplace( File ); }
    else { known_files().inline_entries.erase( File ); }
}

std::size_t
catenary_scene_file_entries( std::string_view const File ) {
    auto const count { [ File ]( auto const &Items ) {
        return static_cast<std::size_t>( std::ranges::count_if( Items, [ File ]( auto const &Item ) { return false == Item.removed && Item.file == File; } ) ); } };
    return count( Suspensions ) + count( Chains ) + count( Gantries ) + count( Anchors ) + count( Earthings ) + count( Disconnectors ) + count( Substations );
}

bool
catenary_scene_file_changed( std::string const &File ) {
    auto const *file { file_named( File ) };
    return file != nullptr && file->changed;
}

void
catenary_scene_file_saved( std::string const &File ) {
    if( auto *file { file_named( File ) }; file != nullptr ) {
        file->changed = false;
        file->created = false;
    }
}

// wpisy węzłów pliku z jednej listy, po kolei: te, które nie zostały usunięte i są z tego pliku
template <typename Items_, typename Write_>
void
append_entries( std::vector<std::string> &Lines, Items_ const &Items, std::string_view const File, Write_ const &Write ) {
    for( auto const &item : Items ) {
        if( false == item.removed && item.file == File ) { Lines.emplace_back( Write( item.data ) ); }
    }
}

std::vector<std::string>
catenary_scene_entries( std::string const &File ) {
    // w kolejności wczytywania wpisów node: podwieszenia, bramki, kotwienia, łańcuchy
    std::vector<std::string> lines;
    auto const *file { file_named( File ) };
    auto const skin { file != nullptr ? file->skin : std::string() };
    for( auto const &suspension : Suspensions ) {
        if( suspension.removed || suspension.file != File ) { continue; }
        auto data { suspension.data };
        if( data.skin.empty() ) { data.skin = skin; }
        lines.emplace_back( catenary::write_suspension( data ) );
    }
    append_entries( lines, Gantries, File, []( auto const &Data ) { return catenary::write_gantry( Data ); } );
    append_entries( lines, Anchors, File, []( auto const &Data ) { return catenary::write_anchor( Data ); } );
    append_entries( lines, Earthings, File, []( auto const &Data ) { return catenary::write_earthing( Data ); } );
    append_entries( lines, Disconnectors, File, []( auto const &Data ) { return catenary::write_disconnector( Data ); } );
    append_entries( lines, Substations, File, []( auto const &Data ) { return catenary::write_substation( Data ); } );
    append_entries( lines, Chains, File, []( auto const &Data ) { return catenary::write_chain( Data ); } );
    return lines;
}

void
catenary_scene_file_included( std::string const &File ) {
    if( auto *file { file_named( File ) }; file != nullptr ) { file->created = false; }
}

// znacznik w środku izolatora na przewodzie jezdnym (użytkownik 2026-11-21: średnia z położeń części - zera modeli są na ich
// końcach, a część wisi na linie nośnej - nie trafiała w izolator): to samo miejsce, co przerwa w przewodach przęsła; false - nie da się
bool
insulator_mark_on_wire( scene_chain const &Chain, catenary::chain::section_insulator const &Insulator, catenary_insulator_mark &Mark ) {
    std::array<double, 3> wirea;
    std::array<double, 3> wireb;
    std::array<double, 3> ropea;
    std::array<double, 3> ropeb;
    bool anchoreda;
    bool anchoredb;
    section_layout layout;
    if( false == ( chain_point( Chain, Mark.span, wirea.data(), ropea.data(), anchoreda ) && chain_point( Chain, Mark.span + 1, wireb.data(), ropeb.data(), anchoredb )
                && section_layout_of( Chain, Mark.span, Insulator, wirea.data(), wireb.data(), layout ) ) ) { return false; }
    auto const plan { std::hypot( wireb[ 0 ] - wirea[ 0 ], wireb[ 2 ] - wirea[ 2 ] ) };
    if( glm::dvec3 point; Mark.span < Chain.spans.size() && Chain.spans[ Mark.span ] != nullptr && catenary_span_point( *Chain.spans[ Mark.span ], layout.t * plan, false, point ) ) {
        Mark.point[ 0 ] = point.x; Mark.point[ 1 ] = point.y; Mark.point[ 2 ] = point.z;
    }
    else {
        for( int axis = 0; axis < 3; ++axis ) { Mark.point[ axis ] = wirea[ axis ] + ( wireb[ axis ] - wirea[ axis ] ) * layout.t; }
    }
    return true;
}

std::vector<catenary_insulator_mark>
catenary_chain_insulators( std::size_t const Index ) {
    std::vector<catenary_insulator_mark> marks;
    if( Index >= Chains.size() || Chains[ Index ].removed ) { return marks; }
    auto const &chain { Chains[ Index ] };
    auto const offset { chain.data.anchor_start.empty() ? 0u : 1u };
    for( std::size_t k = 0; k < chain.data.insulators.size(); ++k ) {
        auto const &insulator { chain.data.insulators[ k ] };
        auto const listed { std::ranges::find( chain.data.suspensions, insulator.after ) };
        if( listed == chain.data.suspensions.end() ) { continue; }
        catenary_insulator_mark mark;
        mark.insulator = k;
        mark.span = static_cast<std::size_t>( listed - chain.data.suspensions.begin() ) + offset;
        mark.after = insulator.after;
        mark.kind = insulator.kind;
        if( mark.span >= chain.span_parts.size() || chain.span_parts[ mark.span ].empty() ) { continue; }
        if( false == insulator_mark_on_wire( chain, insulator, mark ) ) {
            auto const count { static_cast<double>( chain.span_parts[ mark.span ].size() ) };
            for( auto const *part : chain.span_parts[ mark.span ] ) {
                auto const where { sceneryOf( part->location() ) };
                mark.point[ 0 ] += where.x / count; mark.point[ 1 ] += where.y / count; mark.point[ 2 ] += where.z / count;
            }
        }
        marks.push_back( mark );
    }
    // zasilacze: przęsła za izolatorem zasila jego "power" (puste - zasilacz łańcucha), przed nim - poprzedni izolator albo łańcuch
    std::ranges::sort( marks, []( catenary_insulator_mark const &L, catenary_insulator_mark const &R ) { return L.span < R.span; } );
    auto before { chain.data.power };
    for( auto &mark : marks ) {
        auto const &own { chain.data.insulators[ mark.insulator ].power };
        mark.power_before = before;
        mark.power_after = own.empty() ? chain.data.power : own;
        before = mark.power_after;
    }
    return marks;
}

namespace {

bool
owns_part( std::vector<TAnimModel *> const &Parts, void const *Part ) { // NOSONAR(cpp:S5008) the type of catenary_scene_part_owner()
    return std::ranges::any_of( Parts, [ Part ]( TAnimModel const *Model ) { return static_cast<void const *>( Model ) == Part; } );
}

// numer wpisu z listy, którego częścią (List - jego lista części) jest Part; brak - rozmiar listy
template <typename Item_>
std::size_t
part_owner_in( std::vector<Item_> const &Items, std::vector<TAnimModel *> Item_::*List, void const *Part ) { // NOSONAR(cpp:S5008) the type of catenary_scene_part_owner()
    return static_cast<std::size_t>( std::ranges::find_if( Items, [ List, Part ]( Item_ const &Item ) { return false == Item.removed && owns_part( Item.*List, Part ); } ) - Items.begin() );
}

// słup sekcji uszynienia najbliższy części w planie (na bramce uchwyt bywa kilka metrów od zwisu, sąsiedni słup jest kilkadziesiąt
// metrów dalej); numer poza listą - nie ma słupa
std::size_t
earthing_pole_of_part( scene_earthing const &Earthing, void const *Part ) { // NOSONAR(cpp:S5008) the type of catenary_scene_part_owner()
    auto const found { std::ranges::find_if( Earthing.parts, [ Part ]( TAnimModel const *Model ) { return static_cast<void const *>( Model ) == Part; } ) };
    if( found == Earthing.parts.end() ) { return Suspensions.size(); }
    auto const where { sceneryOf( ( *found )->location() ) };
    auto best { std::numeric_limits<double>::max() };
    auto pole { Suspensions.size() };
    for( auto const standing : Earthing.path ) {
        if( standing >= Suspensions.size() || false == Suspensions[ standing ].data.has_pole ) { continue; }
        auto const &at { Suspensions[ standing ].data.pole };
        auto const distance { std::hypot( at[ 0 ] - where.x, at[ 2 ] - where.z ) };
        if( distance < best ) { best = distance; pole = standing; }
    }
    return pole;
}

// przęsło łańcucha, którego częścią jest Part; brak - liczba przęseł z częściami
std::size_t
span_of_part( scene_chain const &Chain, void const *Part ) { // NOSONAR(cpp:S5008) the type of catenary_scene_part_owner()
    return static_cast<std::size_t>( std::ranges::find_if( Chain.span_parts, [ Part ]( auto const &Parts ) { return owns_part( Parts, Part ); } ) - Chain.span_parts.begin() );
}

} // namespace

int
catenary_scene_part_owner( void const *Part, std::size_t &Index, std::size_t *Span ) {
    if( Part == nullptr ) { return 0; }
    if( auto const index { part_owner_in( Suspensions, &scene_suspension::parts, Part ) }; index < Suspensions.size() ) { Index = index; return 1; }
    if( auto const index { part_owner_in( Gantries, &scene_gantry::parts, Part ) }; index < Gantries.size() ) { Index = index; return 2; }
    if( auto const index { part_owner_in( Anchors, &scene_anchor::parts, Part ) }; index < Anchors.size() ) { Index = index; return 3; }
    if( auto const index { part_owner_in( Chains, &scene_chain::middle_parts, Part ) }; index < Chains.size() ) { Index = index; return 4; }
    // uszynienie / przewód wzmacniający (użytkownik 2026-11-17: zaznaczanie wprost klikiem w uchwyt albo wysięgnik)
    for( auto const &earthing : Earthings ) {
        if( earthing.removed ) { continue; }
        if( auto const pole { earthing_pole_of_part( earthing, Part ) }; pole < Suspensions.size() ) { Index = pole; return 5; }
    }
    // izolator sekcyjny w przęśle łańcucha: Index - łańcuch, Span - przęsło (od punktu k do k+1, z kotwieniami)
    for( std::size_t index = 0; index < Chains.size(); ++index ) {
        if( Chains[ index ].removed ) { continue; }
        auto const span { span_of_part( Chains[ index ], Part ) };
        if( span >= Chains[ index ].span_parts.size() ) { continue; }
        Index = index;
        if( Span != nullptr ) { *Span = span; }
        return 6;
    }
    return 0;
}

std::size_t
catenary_scene_file_layer( std::string const &File ) {
    auto const found { known_files().layers.find( File ) };
    return ( found != known_files().layers.end() ? found->second : 0 );
}

void
catenary_scene_file_layer( std::string const &File, std::size_t const Layer ) {
    // plik już dołączony przez scenerię zostaje przy swojej warstwie
    if( auto const *file { file_named( File ) }; file != nullptr && false == file->created ) { return; }
    known_files().layers[ File ] = Layer;
}

namespace {
struct target_files {
    std::string current;
    std::string requested;
};
target_files &
targets() {
    static target_files files;
    return files;
}
}

std::string const &
catenary_scene_target() { return targets().current; }

void
catenary_scene_target( std::string_view const File ) { targets().current = File; }

void
catenary_scene_target_request( std::string_view const File ) { targets().requested = File; }

std::string
catenary_scene_target_take() {
    auto taken { targets().requested };
    targets().requested.clear();
    return taken;
}
namespace {

using catenary_renames = std::map<std::string, std::string, std::less<>>;

std::string
lower_case( std::string Text ) {
    std::ranges::transform( Text, Text.begin(), []( unsigned char const C ) { return static_cast<char>( std::tolower( C ) ); } );
    return Text;
}

// the entries of one file that refer to one another by name, starting from one suspension (catenary_scene_move)
struct linked_entries {
    std::string source;
    std::set<std::size_t> suspensions;
    std::set<std::size_t> chains;
    std::set<std::size_t> anchors;
    std::set<std::size_t> gantries;
    std::set<std::size_t> earthings;
    std::set<std::size_t> disconnectors;
};

// new names of the moved entries, for the names already taken in the file they go to
struct linked_renames {
    catenary_renames suspensions;
    catenary_renames anchors;
    catenary_renames gantries;
    catenary_renames earthings;
    catenary_renames chains;
    catenary_renames disconnectors;
    std::size_t count { 0 };        // ile wpisów dostaje nową nazwę
};

// dokłada podwieszenie o tej nazwie; false - nie ma go albo już jest
bool
take_suspension( linked_entries &Entries, std::string const &Name ) {
    auto const found { suspension_named( Entries.source, Name ) };
    return found < Suspensions.size() && Entries.suspensions.insert( found ).second;
}

bool
chain_refers_to( catenary::chain const &Data, std::string const &Name ) {
    if( Name.empty() ) { return false; }
    return std::ranges::find( Data.suspensions, Name ) != Data.suspensions.end()
        || std::ranges::any_of( Data.messenger_from, [ &Name ]( auto const &Pair ) { return Pair.first == Name || Pair.second == Name; } );
}

// the connection goes to the feeder of an earthing entry, not to another chain
bool
connects_feeder( catenary::chain::connection const &Connection ) {
    return Connection.card == "0650" || Connection.card == "0652";
}

bool
chain_connected( catenary::chain const &Data, std::string_view const Other, bool const Feeder ) {
    return std::ranges::any_of( Data.connections, [ Other, Feeder ]( auto const &Connection ) { return Connection.other == Other && connects_feeder( Connection ) == Feeder; } );
}

// an end of the disconnector is on the chain or on the feeder of the earthing entry of that name
bool
disconnector_on( catenary::disconnector const &Data, std::string_view const Name ) {
    return Data.from_chain == Name || Data.to_chain == Name;
}

bool
disconnected_by( linked_entries const &Entries, std::string_view const Name ) {
    return std::ranges::any_of( Entries.disconnectors, [ Name ]( std::size_t const Index ) { return disconnector_on( Disconnectors[ Index ].data, Name ); } );
}

// the electrical connections and the disconnectors look for the other chain and for the feeder in their own file only
bool
chain_wired( linked_entries const &Entries, catenary::chain const &Data ) {
    auto const &name { Data.name };
    return std::ranges::any_of( Entries.chains, [ &Data, &name ]( std::size_t const Index ) {
            auto const &other { Chains[ Index ].data };
            return chain_connected( Data, other.name, false ) || chain_connected( other, name, false ); } )
        || std::ranges::any_of( Entries.earthings, [ &Data ]( std::size_t const Index ) { return chain_connected( Data, Earthings[ Index ].data.name, true ); } )
        || disconnected_by( Entries, name );
}

bool
chain_linked( linked_entries const &Entries, catenary::chain const &Data ) {
    return chain_wired( Entries, Data )
        || std::ranges::any_of( Entries.suspensions, [ &Data ]( std::size_t const Index ) { return chain_refers_to( Data, Suspensions[ Index ].data.name ); } )
        || std::ranges::any_of( Entries.anchors, [ &Data ]( std::size_t const Index ) { return anchors_chain( Data, Anchors[ Index ].data.name ); } );
}

// łańcuchy powiązane z zebranymi wpisami i ich podwieszenia; true - coś doszło
bool
take_chains( linked_entries &Entries ) {
    auto grown { false };
    for( std::size_t k = 0; k < Chains.size(); ++k ) {
        auto const &chain { Chains[ k ] };
        if( chain.removed || chain.file != Entries.source ) { continue; }
        auto const &data { chain.data };
        if( false == Entries.chains.contains( k ) ) {
            if( false == chain_linked( Entries, data ) ) { continue; }
            Entries.chains.insert( k );
            grown = true;
        }
        for( auto const &name : data.suspensions ) { grown |= take_suspension( Entries, name ); }
        for( auto const &[ held, holder ] : data.messenger_from ) { grown |= take_suspension( Entries, held ); grown |= take_suspension( Entries, holder ); }
        if( false == data.middle.empty() ) { grown |= take_suspension( Entries, data.middle ); }
    }
    return grown;
}

// kotwienia, na których kończą się zebrane łańcuchy; true - coś doszło. Słup albo bramka, na której kotwienie stoi, zostaje w swoim
// pliku (użytkownik 2026-12-16: kotwienie wskazuje ją wpisem "file"); dawniej szła z kotwieniem, a z nią wszystko, co na niej wisi
bool
take_anchors( linked_entries &Entries ) {
    auto grown { false };
    for( std::size_t k = 0; k < Anchors.size(); ++k ) {
        auto const &anchor { Anchors[ k ] };
        if( anchor.removed || anchor.file != Entries.source ) { continue; }
        auto const linked { [ &anchor ]( std::size_t const Index ) { return anchors_chain( Chains[ Index ].data, anchor.data.name ); } };
        if( std::ranges::any_of( Entries.chains, linked ) ) { grown |= Entries.anchors.insert( k ).second; }
    }
    return grown;
}

bool
earthing_linked( linked_entries const &Entries, catenary::earthing const &Data ) {
    return std::ranges::any_of( Entries.chains, [ &Data ]( std::size_t const Index ) { return chain_connected( Chains[ Index ].data, Data.name, true ); } )
        || disconnected_by( Entries, Data.name )
        || std::ranges::any_of( Entries.suspensions, [ &Data ]( std::size_t const Index ) {
        auto const &name { Suspensions[ Index ].data.name };
        return std::ranges::find( Data.poles, name ) != Data.poles.end() || Data.from == name || Data.to == name; } );
}

// uszynienia powiązane z zebranymi wpisami i ich słupy; true - coś doszło
bool
take_earthings( linked_entries &Entries ) {
    auto grown { false };
    for( std::size_t k = 0; k < Earthings.size(); ++k ) {
        auto const &earthing { Earthings[ k ] };
        if( earthing.removed || earthing.file != Entries.source ) { continue; }
        if( false == Entries.earthings.contains( k ) ) {
            if( false == earthing_linked( Entries, earthing.data ) ) { continue; }
            Entries.earthings.insert( k );
            grown = true;
        }
        for( auto const &name : earthing.data.poles ) { grown |= take_suspension( Entries, name ); }
    }
    return grown;
}

// the disconnector the cable of the one at Index is written to go to; Disconnectors.size() - none written, or no such one
std::size_t cable_named( std::size_t Index );

bool
disconnector_linked( linked_entries const &Entries, std::size_t const Item ) {
    auto const &Data { Disconnectors[ Item ].data };
    // the other end of its cable: the one in the same file is looked for first, so the two stay in one file
    if( std::ranges::any_of( Entries.disconnectors, [ Item ]( std::size_t const Index ) { return cable_named( Index ) == Item || cable_named( Item ) == Index; } ) ) { return true; }
    return std::ranges::any_of( Entries.chains, [ &Data ]( std::size_t const Index ) { return disconnector_on( Data, Chains[ Index ].data.name ); } )
        || std::ranges::any_of( Entries.earthings, [ &Data ]( std::size_t const Index ) { return disconnector_on( Data, Earthings[ Index ].data.name ); } )
        || ( false == Data.on.empty() && Entries.suspensions.contains( suspension_named( Entries.source, Data.on ) ) );
}

// the disconnectors of the gathered chains and the poles they stand on; true - something came
bool
take_disconnectors( linked_entries &Entries ) {
    auto grown { false };
    for( std::size_t k = 0; k < Disconnectors.size(); ++k ) {
        auto const &item { Disconnectors[ k ] };
        if( item.removed || item.file != Entries.source || Entries.disconnectors.contains( k ) || false == disconnector_linked( Entries, k ) ) { continue; }
        Entries.disconnectors.insert( k );
        take_suspension( Entries, item.data.on );
        grown = true;
    }
    return grown;
}

// ciąg: wszystko z tego samego pliku, co odwołuje się do siebie nazwami (nazwy są w obrębie pliku), aż nic nie dochodzi
linked_entries
entries_linked_to( std::size_t const Index ) {
    linked_entries entries;
    entries.source = Suspensions[ Index ].file;
    entries.suspensions.insert( Index );
    for( auto grown { true }; grown; ) {
        grown = take_chains( entries );
        grown |= take_anchors( entries );
        grown |= take_earthings( entries );
        grown |= take_disconnectors( entries );
    }
    return entries;
}

// nazwa zajęta w pliku docelowym: dopisek _2, _3, ...; zwraca, ile wpisów dostało nową nazwę (0 albo 1). Named( plik, nazwa ): wpis
// o tej nazwie jest w pliku. The new name isn't taken from the file they come from either: the entry which has it may be moved as well
template <typename Named_>
std::size_t
rename_taken( std::string const &Name, std::string const &File, std::string const &Source, Named_ const &Named, catenary_renames &Renames ) {
    if( Name.empty() || false == Named( File, Name ) ) { return 0; }
    for( int number = 2; ; ++number ) {
        auto const name { std::format( "{}_{}", Name, number ) };
        if( Named( File, name ) || Named( Source, name ) || std::ranges::any_of( Renames, [ &name ]( auto const &Rename ) { return Rename.second == name; } ) ) { continue; }
        Renames[ Name ] = name;
        return 1;
    }
}

// without regard to case: the spans of a chain are named in lower case (catenary_chain_rename)
bool
chain_in_file( std::string const &File, std::string const &Name ) {
    return std::ranges::any_of( Chains, [ &File, name = lower_case( Name ) ]( scene_chain const &Chain ) {
        return false == Chain.removed && Chain.file == File && lower_case( Chain.data.name ) == name; } );
}

linked_renames
renames_in( linked_entries const &Entries, std::string const &File ) {
    linked_renames renames;
    auto const &source { Entries.source };
    for( auto const s : Entries.suspensions ) {
        renames.count += rename_taken( Suspensions[ s ].data.name, File, source, []( std::string const &F, std::string const &N ) { return suspension_named( F, N ) < Suspensions.size(); }, renames.suspensions );
    }
    for( auto const c : Entries.chains ) {
        renames.count += rename_taken( Chains[ c ].data.name, File, source, chain_in_file, renames.chains );
    }
    for( auto const a : Entries.anchors ) {
        renames.count += rename_taken( Anchors[ a ].data.name, File, source, []( std::string const &F, std::string const &N ) { return anchor_named( F, N ) != nullptr; }, renames.anchors );
    }
    for( auto const g : Entries.gantries ) {
        renames.count += rename_taken( Gantries[ g ].data.name, File, source, []( std::string const &F, std::string const &N ) { return name_in_file( Gantries, F, N ); }, renames.gantries );
    }
    for( auto const e : Entries.earthings ) {
        renames.count += rename_taken( Earthings[ e ].data.name, File, source, []( std::string const &F, std::string const &N ) { return name_in_file( Earthings, F, N ); }, renames.earthings );
    }
    for( auto const d : Entries.disconnectors ) {
        renames.count += rename_taken( Disconnectors[ d ].data.name, File, source, []( std::string const &F, std::string const &N ) { return name_in_file( Disconnectors, F, N ); }, renames.disconnectors );
    }
    return renames;
}

void
apply_rename( std::string &Name, catenary_renames const &Renames ) {
    if( auto const found { Renames.find( Name ) }; found != Renames.end() ) { Name = found->second; }
}

void
move_suspensions( linked_entries const &Entries, linked_renames const &Renames, std::string const &File ) {
    auto const *target { file_named( File ) };
    auto const skin { target != nullptr ? target->skin : std::string {} }; // tekstura domyślna pliku
    for( auto const s : Entries.suspensions ) {
        auto &suspension { Suspensions[ s ] };
        apply_rename( suspension.data.name, Renames.suspensions );
        apply_rename( suspension.data.pull_from, Renames.suspensions );
        suspension.file = File;
        suspension.skin = ( suspension.data.skin.empty() ? skin : suspension.data.skin );
    }
    forget_suspension_names();
}

void
move_chain( scene_chain &Chain, linked_renames const &Renames, std::string_view const File ) {
    auto &data { Chain.data };
    apply_rename( data.name, Renames.chains );
    for( auto &connection : data.connections ) {
        apply_rename( connection.after, Renames.suspensions );
        apply_rename( connection.other, connects_feeder( connection ) ? Renames.earthings : Renames.chains );
    }
    for( auto &name : data.suspensions ) { apply_rename( name, Renames.suspensions ); }
    for( auto &[ held, holder ] : data.messenger_from ) { apply_rename( held, Renames.suspensions ); apply_rename( holder, Renames.suspensions ); }
    for( auto &name : data.second_net ) { apply_rename( name, Renames.suspensions ); }
    for( auto &[ listed, messenger ] : data.free_wires ) { apply_rename( listed, Renames.suspensions ); }
    for( auto &pair : data.pairs ) { apply_rename( pair.from, Renames.suspensions ); }
    for( auto &met : data.section_break ) { apply_rename( met.pole, Renames.suspensions ); apply_rename( met.other, Renames.chains ); }
    for( auto &insulator : data.insulators ) { apply_rename( insulator.after, Renames.suspensions ); }
    for( auto &[ suspension, sharing ] : data.shared ) { apply_rename( suspension, Renames.suspensions ); }
    apply_rename( data.middle, Renames.suspensions );
    for( auto *name : { &data.anchor_start, &data.anchor_end, &data.anchor_start_contact, &data.anchor_end_contact } ) { apply_rename( *name, Renames.anchors ); }
    Chain.file = File;
}

// słup albo bramka kotwienia przed przeniesieniem: plik i czy idzie z zebranymi wpisami
struct moved_anchor_pole {
    std::size_t anchor;
    std::string file;
    bool moved;
};

// słupy kotwień (wszystkich, też tych, które zostają)
std::vector<moved_anchor_pole>
anchor_poles( linked_entries const &Entries ) {
    std::vector<moved_anchor_pole> poles;
    for( std::size_t k = 0; k < Anchors.size(); ++k ) {
        auto const &anchor { Anchors[ k ] };
        auto const &data { anchor.data };
        if( anchor.removed || ( data.on.empty() && data.gantry.empty() ) ) { continue; }
        auto polefile { anchor_pole_file( anchor ) };
        auto moved { false };
        if( polefile == Entries.source ) {
            moved = data.on.empty() ? std::ranges::any_of( Entries.gantries, [ &data ]( std::size_t const G ) { return Gantries[ G ].data.name == data.gantry; } )
                                    : Entries.suspensions.contains( suspension_named( Entries.source, data.on ) );
        }
        poles.emplace_back( k, std::move( polefile ), moved );
    }
    return poles;
}

// kotwienia ze słupem w innym pliku niż one same wskazują go wpisem "file"; w tym samym - bez niego. Zwraca numery zmienionych
std::vector<std::size_t>
repoint_anchors( std::vector<moved_anchor_pole> const &Poles, linked_renames const &Renames, std::string const &File ) {
    std::vector<std::size_t> repointed;
    for( auto const &pole : Poles ) {
        auto &anchor { Anchors[ pole.anchor ] };
        auto const &polefile { pole.moved ? File : pole.file };
        if( pole.moved ) {
            apply_rename( anchor.data.on, Renames.suspensions );
            apply_rename( anchor.data.gantry, Renames.gantries );
        }
        auto const file { polefile == anchor.file ? std::string() : polefile };
        if( file == anchor.data.file && false == pole.moved ) { continue; }
        anchor.data.file = file;
        mark_changed( anchor.file );
        repointed.push_back( pole.anchor );
    }
    return repointed;
}

void
move_earthing( scene_earthing &Earthing, linked_renames const &Renames, std::string_view const File ) {
    auto &data { Earthing.data };
    apply_rename( data.name, Renames.earthings );
    for( auto &name : data.poles ) { apply_rename( name, Renames.suspensions ); }
    for( auto &holder : data.holders ) { apply_rename( holder.pole, Renames.suspensions ); }
    apply_rename( data.from, Renames.suspensions );
    apply_rename( data.to, Renames.suspensions );
    Earthing.file = File;
}

void
move_disconnector( scene_disconnector &Item, linked_renames const &Renames, std::string_view const File ) {
    auto &data { Item.data };
    apply_rename( data.name, Renames.disconnectors );
    for( auto *chain : { &data.from_chain, &data.to_chain } ) { apply_rename( *chain, Renames.chains.contains( *chain ) ? Renames.chains : Renames.earthings ); }
    for( auto *point : { &data.from_point, &data.on } ) { apply_rename( *point, Renames.suspensions ); }
    if( data.to_chain != "cable" ) { apply_rename( data.to_point, Renames.suspensions ); }     // of a cable: a disconnector (repoint_cables)
    Item.file = File;
}

// the span the feeder cable of the disconnector goes to is supplied from the substation, or without that span its chain, the whole or a
// section of it. The names of the substations without regard to case, as the electrical network takes them
bool
fed_from( std::size_t const Index, std::string const &Station ) {
    auto const supplies { [ station = lower_case( Station ) ]( std::string const &Power ) { return lower_case( Power ) == station; } };
    TTraction *span { nullptr };
    if( int end { 0 }; catenary_disconnector_feed( Index, span, end ) ) { return supplies( span->asPowerSupplyName ); }
    auto const &item { Disconnectors[ Index ] };
    return std::ranges::any_of( Chains, [ & ]( scene_chain const &Chain ) {
        return false == Chain.removed && Chain.file == item.file && Chain.data.name == item.data.from_chain
            && ( supplies( Chain.data.power ) || std::ranges::any_of( Chain.data.insulators, [ &supplies ]( auto const &Insulator ) { return supplies( Insulator.power ); } ) ); } );
}

// how well the disconnector fits an outlet of the substation naming it: on a chain supplied from it, then in its file
int
outlet_fit( scene_substation const &Station, std::size_t const Index ) {
    return ( fed_from( Index, Station.data.name ) ? 2 : 0 ) + ( Disconnectors[ Index ].file == Station.file ? 1 : 0 );
}

// an outlet of the substation naming a disconnector means this one. The electrical network looks for it by the name alone, in all the
// files, among those with a feeder cable; of more such ones the best fitting, and this one where they fit alike
bool
outlet_means( scene_substation const &Station, std::string_view const Name, std::size_t const Index ) {
    auto const feeder { [ Name ]( scene_disconnector const &Item ) { return false == Item.removed && Item.data.name == Name && Item.data.to_chain == "cable"; } };
    if( false == feeder( Disconnectors[ Index ] ) ) { return false; }
    auto const fit { outlet_fit( Station, Index ) };
    for( std::size_t other = 0; other < Disconnectors.size(); ++other ) {
        if( other != Index && feeder( Disconnectors[ other ] ) && outlet_fit( Station, other ) > fit ) { return false; }
    }
    return true;
}

// the outlets of the substations, in whichever file they are, follow the new name of the disconnector they mean
void
repoint_outlets( std::size_t const Index, std::string_view const Name ) {
    auto const old { Disconnectors[ Index ].data.name };
    for( std::size_t index = 0; index < Substations.size(); ++index ) {
        auto const &station { Substations[ index ] };
        if( station.removed || false == outlet_means( station, old, Index ) ) { continue; }
        auto data { station.data };
        auto touched { false };
        for( auto &outlet : data.outlets ) {
            if( outlet.disconnector != old ) { continue; }
            outlet.disconnector = Name;
            touched = true;
        }
        if( touched ) { catenary_substation_update( index, data ); }
    }
}

// the disconnectors whose cable is written to go to this one, in whichever file they are, follow its new name
void
repoint_cables( std::size_t const Index, std::string_view const Name ) {
    for( std::size_t other = 0; other < Disconnectors.size(); ++other ) {
        if( cable_named( other ) != Index ) { continue; }
        auto data { Disconnectors[ other ].data };
        data.to_point = Name;
        catenary_disconnector_update( other, data );
    }
}

// the shared contact wire set by hand: the name of a span of a chain, "<chain>_<number>" in lower case (rename_chain_in_other_chains)
bool
repoint_parallel( std::string &Parallel, linked_renames const &Renames ) {
    auto const split { Parallel.rfind( '_' ) };
    if( split == std::string::npos ) { return false; }
    auto const chain { lower_case( Parallel.substr( 0, split ) ) };
    auto const renamed { std::ranges::find_if( Renames.chains, [ &chain ]( auto const &Rename ) { return lower_case( Rename.first ) == chain; } ) };
    if( renamed == Renames.chains.end() ) { return false; }
    Parallel = lower_case( renamed->second ) + Parallel.substr( split );
    return true;
}

// the chains whose shared contact wire is a span of a chain with a new name: those moved and those left in the file; the left ones
std::vector<std::size_t>
repoint_parallels( linked_entries const &Entries, linked_renames const &Renames ) {
    std::vector<std::size_t> left;
    for( std::size_t k = 0; k < Chains.size(); ++k ) {
        auto const moved { Entries.chains.contains( k ) };
        if( Chains[ k ].removed || ( false == moved && Chains[ k ].file != Entries.source ) ) { continue; }
        if( repoint_parallel( Chains[ k ].data.parallel, Renames ) && false == moved ) { left.push_back( k ); }
    }
    return left;
}

void
move_entries( linked_entries const &Entries, linked_renames const &Renames, std::string const &File ) {
    // before anything goes: the outlets are matched by the files and the chains as they are
    for( auto const d : Entries.disconnectors ) {
        if( auto const renamed { Renames.disconnectors.find( Disconnectors[ d ].data.name ) }; renamed != Renames.disconnectors.end() ) {
            repoint_outlets( d, renamed->second );
            repoint_cables( d, renamed->second );
        }
    }
    move_suspensions( Entries, Renames, File );
    for( auto const c : Entries.chains ) { move_chain( Chains[ c ], Renames, File ); }
    for( auto const d : Entries.disconnectors ) { move_disconnector( Disconnectors[ d ], Renames, File ); }
    if( false == Entries.disconnectors.empty() ) { ++disconnector_state().generation; }
    for( auto const a : Entries.anchors ) {
        apply_rename( Anchors[ a ].data.name, Renames.anchors );
        Anchors[ a ].file = File;
    }
    for( auto const g : Entries.gantries ) {
        apply_rename( Gantries[ g ].data.name, Renames.gantries );
        Gantries[ g ].file = File;
    }
    for( auto const e : Entries.earthings ) { move_earthing( Earthings[ e ], Renames, File ); }
}

// składane od nowa w kolejności wczytywania: tekstura domyślna nowego pliku, nowe nazwy w odwołaniach
void
reassemble_entries( linked_entries const &Entries ) {
    for( auto const g : Entries.gantries ) { assemble_gantry( Gantries[ g ] ); }
    for( auto const s : Entries.suspensions ) { reassemble( s ); }
    for( auto const a : Entries.anchors ) { assemble_anchor( Anchors[ a ] ); }
    for( auto const c : Entries.chains ) { rebuild_chain( Chains[ c ] ); }
    for( auto const e : Entries.earthings ) { assemble_earthing( Earthings[ e ] ); }
}

// the same file for the disk, whatever the way its name is written
std::string
same_file_key( std::string const &Name ) {
    return std::filesystem::path { file_key( Name ) }.lexically_normal().generic_string();
}

std::string stored_only_file( std::string const &Path );

} // namespace

bool
catenary_scene_file_foreign( std::string const &File ) {
    if( file_named( File ) != nullptr ) { return false; }
    for( std::size_t layer = 1; layer <= scene::Layers.size(); ++layer ) {
        auto const handle { static_cast<scene::layer_handle>( layer ) };
        if( scene::Layers.listed( handle ) && scene::Layers.layer( handle ).name == File ) { return false; }
    }
    auto const path { Global.asCurrentSceneryPath + File };
    std::error_code error;
    return std::filesystem::exists( path, error ) || false == stored_only_file( path ).empty();
}

std::string
catenary_scene_file_name( std::string const &Wanted ) {
    if( Wanted.empty() || file_named( Wanted ) != nullptr ) { return Wanted; }
    auto const key { same_file_key( Wanted ) };
    for( auto const &file : known_files().list ) {
        if( same_file_key( file.name ) == key ) { return file.name; }
    }
    for( std::size_t layer = 1; layer <= scene::Layers.size(); ++layer ) {
        auto const handle { static_cast<scene::layer_handle>( layer ) };
        if( scene::Layers.listed( handle ) && same_file_key( scene::Layers.layer( handle ).name ) == key ) { return scene::Layers.layer( handle ).name; }
    }
    return Wanted;
}

catenary_move_result
catenary_scene_move( std::size_t const Index, std::string const &Wanted, bool const Apply ) {
    catenary_move_result result;
    // two spellings of one file would be two files here, written one over the other
    auto const File { catenary_scene_file_name( Wanted ) };
    if( Index >= Suspensions.size() || Suspensions[ Index ].removed || File.empty() || Suspensions[ Index ].file == File ) { return result; }
    if( catenary_scene_file_foreign( File ) ) {
        result.on_disk = true;
        return result;
    }
    auto const entries { entries_linked_to( Index ) };
    auto const renames { renames_in( entries, File ) };
    result.suspensions = entries.suspensions.size();
    result.chains = entries.chains.size();
    result.anchors = entries.anchors.size();
    result.gantries = entries.gantries.size();
    result.earthings = entries.earthings.size();
    result.disconnectors = entries.disconnectors.size();
    result.renamed = renames.count;
    if( false == Apply ) { return result; }
    make_file( File );
    auto const poles { anchor_poles( entries ) };
    move_entries( entries, renames, File );
    auto const repointed { repoint_anchors( poles, renames, File ) };
    auto const parallels { repoint_parallels( entries, renames ) };
    mark_changed( entries.source );
    mark_changed( File );
    reassemble_entries( entries );
    for( auto const c : parallels ) { rebuild_chain( Chains[ c ] ); }
    // kotwienia, które zostały, a ich słup poszedł (albo odwrotnie): z łańcuchami, które się na nich kończą
    for( auto const a : repointed ) {
        if( entries.anchors.contains( a ) ) { continue; }
        assemble_anchor( Anchors[ a ] );
        follow_anchor( Anchors[ a ] );
    }
    return result;
}

namespace {

// a catenary file written aside, before it goes to its place (catenary_scene_save)
struct pending_file {
    scene_file *file;
    std::string path;
    std::size_t count;
    // the file isn't on the disk, only its stored file of the world source is: the text goes into it (world_source::StoreFile())
    std::string stored;
    std::string text;
};

// usuwa pliki tymczasowe od From dalej; te przed From są już na swoim miejscu
void
drop_aside( std::vector<pending_file> const &Aside, std::size_t const From ) {
    std::error_code error;
    for( auto position { From }; position < Aside.size(); ++position ) { std::filesystem::remove( Aside[ position ].path + ".tmp", error ); }
}

// punkty względem bloku "origin" dyrektywy, jak w wczytanym pliku
template <typename Data_>
Data_
relative_entry( scene_file const &File, Data_ const &Data, std::vector<Data_> catenary::suspension_file::*Member ) {
    catenary::suspension_file one;
    ( one.*Member ).push_back( Data );
    catenary::shift_suspensions( one, File.origin.data(), -1.0 );
    return ( one.*Member ).front();
}

// dopisuje wpisy z tego pliku, w kolejności listy; usunięte pomijane. Zwraca, ile ich było
template <typename Items_, typename Write_>
std::size_t
write_entries( std::string &Text, Items_ const &Items, scene_file const &File, Write_ const &Write ) {
    std::size_t count { 0 };
    for( auto const &item : Items ) {
        if( item.removed || item.file != File.name ) { continue; }
        Text += Write( item.data ) + "\r\n";
        ++count;
    }
    return count;
}

// treść pliku; Count - ile w nim podwieszeń. CRLF jak w pozostałych plikach scenerii
std::string
catenary_file_text( scene_file const &File, std::size_t &Count ) {
    std::string text;
    std::istringstream header { File.header };
    for( std::string line; std::getline( header, line ); ) { text += line + "\r\n"; }
    if( false == File.skin.empty() ) { text += "skin " + File.skin + "\r\n"; }
    using content = catenary::suspension_file;
    Count = write_entries( text, Suspensions, File, [ &File ]( auto const &Data ) { return catenary::write_suspension( relative_entry( File, Data, &content::entries ) ); } );
    write_entries( text, Chains, File, []( auto const &Data ) { return catenary::write_chain( Data ); } );
    write_entries( text, Gantries, File, [ &File ]( auto const &Data ) { return catenary::write_gantry( relative_entry( File, Data, &content::gantries ) ); } );
    write_entries( text, Anchors, File, [ &File ]( auto const &Data ) { return catenary::write_anchor( relative_entry( File, Data, &content::anchors ) ); } );
    write_entries( text, Earthings, File, []( auto const &Data ) { return catenary::write_earthing( Data ); } );
    write_entries( text, Disconnectors, File, []( auto const &Data ) { return catenary::write_disconnector( Data ); } );
    write_entries( text, Substations, File, [ &File ]( auto const &Data ) { return catenary::write_substation( relative_entry( File, Data, &content::substations ) ); } );
    return text;
}

// plik zapisany we wczytywanych (world source), gdy na dysku jest tylko on; pusty - zapis zwykły
// only where the editor reads the stored files (world.source and world.binary.standalone, or world.source.read)
std::string
stored_only_file( std::string const &Path ) {
    // a scenery in the binary format: the file goes there, a new one too
    if( auto const *store { scene::Layers.Store() }; store != nullptr && Path.starts_with( Global.asCurrentSceneryPath ) ) {
        auto const beside { store->Beside( Path.substr( Global.asCurrentSceneryPath.size() ) ) };
        return beside.empty() ? std::string {} : FileOnDiskToWriteQuiet( Global.asCurrentSceneryPath + beside );
    }
    if( false == ( Global.world_source && Global.world_binary_standalone ) && false == Global.world_source_read ) { return {}; }
    auto stored { world_source::StoredFileName( Global.asCurrentSceneryPath, Path ) };
    if( stored.empty() ) { return {}; }
    std::error_code error;
    stored = FileOnDiskToWriteQuiet( stored );
    return false == std::filesystem::exists( FileOnDiskToWriteQuiet( Path ), error ) && std::filesystem::exists( stored, error ) ? stored : std::string {};
}

// zapisuje plik pod nazwą tymczasową; false - nie dało się
bool
write_aside( scene_file &File, std::vector<pending_file> &Aside ) {
    std::size_t count { 0 };
    auto text { catenary_file_text( File, count ) };
    auto const path { Global.asCurrentSceneryPath + File.name };
    if( auto stored { stored_only_file( path ) }; false == stored.empty() ) {
        Aside.emplace_back( &File, path, count, std::move( stored ), std::move( text ) );
        return true;
    }
    Aside.emplace_back( &File, path, count );
    std::ofstream output { path + ".tmp", std::ios::binary | std::ios::trunc };
    output << text;
    output.close();
    return false == output.fail();
}

// plik tymczasowy w miejsce dotychczasowego; false - nie dało się. Wait: wspólne dla całego zapisu
bool
put_in_place( pending_file const &Item, RenameWait &Wait ) {
    if( Item.stored.empty() ) {
        std::error_code error;
        RenameHeld( Item.path + ".tmp", Item.path, error, Wait );
        return false == static_cast<bool>( error );
    }
    // in the newest version of a stored file, whatever it was
    auto const was { world_source_binary::FileHeaderVersion( std::filesystem::path { Item.stored }, world_source_binary::file_type ) };
    if( auto *store { scene::Layers.Store() }; store != nullptr && false == store->Beside( Item.file->name ).empty() ) {
        // the store notes the file, for the index of the scenario
        if( false == store->WriteBeside( Item.file->name, Item.text ).empty() ) { return false; }
    }
    else if( world_source::write_counts counts; false == world_source::StoreFile( Item.stored, Item.file->name, Item.text, counts, world_source::StoredRecords::newest ).empty() ) {
        return false;
    }
    world_source::LogNewerVersion( "stored file", Item.file->name, was, world_source_binary::file_type );
    return true;
}

} // namespace

bool
catenary_scene_save( std::string &Message ) {

    // najpierw wszystkie pliki pod nazwami tymczasowymi, dopiero gdy wszystkie się zapisały, w miejsce dotychczasowych:
    // nieudany zapis nie zostawia na dysku części plików sieci nowych, a części starych
    std::vector<pending_file> aside;
    for( auto &file : known_files().list ) {
        // wpisy w pliku scenerii zapisuje zapis scenerii
        if( false == file.changed || known_files().inline_entries.contains( file.name ) ) { continue; }
        if( false == write_aside( file, aside ) ) {
            drop_aside( aside, 0 );
            Message = "catenary file \"" + file.name + "\" can't be written";
            return false;
        }
    }
    std::string written;
    RenameWait wait;
    for( std::size_t index = 0; index < aside.size(); ++index ) {
        auto const &item { aside[ index ] };
        if( false == put_in_place( item, wait ) ) {
            // te przed nim są już na miejscu (i zapisane), ten i dalsze zostają zmienione do następnego zapisu
            Message = "catenary file \"" + item.file->name + "\" can't be written";
            drop_aside( aside, index );
            return false;
        }
        item.file->changed = false;
        written += std::format( "{}{} ({})", written.empty() ? "" : ", ", item.file->name, item.count );
    }
    Message = written;
    return true;
}

// ---- łańcuchy ----------------------------------------------------------------------------------------------------------

std::string
catenary_scene_new_name( std::string const &File ) {
    // s0001, s0002, ... pierwsza wolna w pliku
    for( int number = 1; ; ++number ) {
        auto name { std::to_string( number ) };
        name = "s" + std::string( name.size() < 4 ? 4 - name.size() : 0, '0' ) + name;
        auto const taken { std::ranges::any_of( Suspensions, [ & ]( scene_suspension const &Suspension ) { return false == Suspension.removed && Suspension.file == File && Suspension.data.name == name; } ) };
        if( false == taken ) { return name; }
    }
}

std::string
catenary_scene_new_chain_name( std::string const &File ) {
    auto stem { File };
    if( auto const slash { stem.find_last_of( "/\\" ) }; slash != std::string::npos ) { stem.erase( 0, slash + 1 ); }
    if( auto const dot { stem.rfind( '.' ) }; dot != std::string::npos ) { stem.erase( dot ); }
    // małymi literami: nazwy wpisów node w scenerii parser czyta małymi literami
    std::ranges::transform( stem, stem.begin(), []( unsigned char const C ) { return static_cast<char>( std::tolower( C ) ); } );
    for( int number = 1; ; ++number ) {
        auto const name { std::format( "{}_l{}", stem, number ) };
        auto const taken { std::ranges::any_of( Chains, [ & ]( scene_chain const &Chain ) { return Chain.data.name == name; } ) };
        if( false == taken ) { return name; }
    }
}

std::size_t
catenary_chain_size() {
    return Chains.size();
}

catenary::chain const *
catenary_chain_get( std::size_t const Index ) {
    if( Index >= Chains.size() || Chains[ Index ].removed ) { return nullptr; }
    return &Chains[ Index ].data;
}

std::string
catenary_chain_file( std::size_t const Index ) {
    return ( Index < Chains.size() ? Chains[ Index ].file : std::string() );
}

bool
catenary_chain_messenger_early( std::size_t const Index, bool const Start ) {
    return Index < Chains.size() && false == Chains[ Index ].removed && messenger_ends_early( Chains[ Index ], Start ? 0 : 1 );
}

std::vector<std::size_t>
catenary_chain_members( std::size_t const Index ) {
    std::vector<std::size_t> members;
    if( Index >= Chains.size() || Chains[ Index ].removed ) { return members; }
    for( auto const &name : Chains[ Index ].data.suspensions ) { members.push_back( suspension_named( Chains[ Index ].file, name ) ); }
    return members;
}

TTraction const *
catenary_chain_member_span( std::size_t const Index, std::size_t const Member ) {
    if( Index >= Chains.size() || Chains[ Index ].removed ) { return nullptr; }
    auto const &chain { Chains[ Index ] };
    auto const span { Member + ( chain.data.anchor_start.empty() ? 0u : 1u ) };
    return span < chain.spans.size() ? chain.spans[ span ] : nullptr;
}

std::optional<std::pair<glm::dvec3, glm::dvec3>>
catenary_chain_anchor_span( std::size_t const Index, bool const Start ) {
    if( Index >= Chains.size() || Chains[ Index ].removed ) { return std::nullopt; }
    auto const &chain { Chains[ Index ] };
    if( chain.data.suspensions.empty() || ( Start ? chain.data.anchor_start : chain.data.anchor_end ).empty() ) { return std::nullopt; }
    auto const first { Start ? 0 : chain_points( chain ) - 2 };
    glm::dvec3 from;
    glm::dvec3 to;
    glm::dvec3 rope;
    if( bool anchored; false == chain_point( chain, first, glm::value_ptr( from ), glm::value_ptr( rope ), anchored )
     || false == chain_point( chain, first + 1, glm::value_ptr( to ), glm::value_ptr( rope ), anchored ) ) { return std::nullopt; }
    return std::pair { from, to };
}

// łańcuch od nowa: wysięgniki jego podwieszeń, potem kotwienia i przęsła, uszynienia pliku (Jan 2026-12-06: przycisk na wypadek, gdy
// coś nie trafia w swoje punkty)
void
catenary_chain_refresh( std::size_t const Index ) {
    if( Index >= Chains.size() || Chains[ Index ].removed ) { return; }
    auto &chain { Chains[ Index ] };
    pole_grid_scope const poles;
    std::set<std::size_t> done;
    for( auto const &name : chain.data.suspensions ) {
        auto const index { suspension_named( chain.file, name ) };
        if( index >= Suspensions.size() || done.contains( index ) ) { continue; }
        auto const group { Suspensions[ index ].data.has_pole ? pole_group( index ) : std::vector<std::size_t> {} };
        done.insert( group.begin(), group.end() );
        done.insert( index );
        reassemble( index );
    }
    rebuild_chain( chain );
    refresh_earthings( chain.file, true );
    if( loading().initialized ) { link_overlaps(); }
}

// cała sieć od nowa: wszystkie wysięgniki (słupy z kilkoma wysięgnikami raz), bramki, łańcuchy z kotwieniami, kotwienia poza
// łańcuchami, uszynienia. Długo przy dużej scenerii
void
catenary_scene_refresh() {
    pole_grid_scope const poles;
    std::set<std::size_t> done;
    for( std::size_t index = 0; index < Suspensions.size(); ++index ) {
        if( Suspensions[ index ].removed || done.contains( index ) ) { continue; }
        auto const group { Suspensions[ index ].data.has_pole ? pole_group( index ) : std::vector<std::size_t> {} };
        done.insert( group.begin(), group.end() );
        reassemble( index );
    }
    for( auto &gantry : Gantries ) { if( false == gantry.removed ) { assemble_gantry( gantry ); } }
    std::set<std::string, std::less<>> files;
    for( auto &chain : Chains ) {
        if( chain.removed ) { continue; }
        rebuild_chain( chain );
        files.insert( chain.file );
    }
    for( auto &anchor : Anchors ) {
        if( anchor.removed ) { continue; }
        assemble_anchor( anchor );
        files.insert( anchor.file );
    }
    for( auto const &file : files ) { refresh_earthings( file, true ); }
    // przęsła naprężenia i skrzyżowania nad rozjazdami (pantograf szuka najniższego przewodu): poza tym tylko przy wczytaniu
    if( loading().initialized ) { link_overlaps(); }
}

std::size_t
catenary_chain_add( std::string const &File, catenary::chain const &Data ) {
    scene_chain chain;
    chain.data = Data;
    chain.file = File;
    Chains.emplace_back( chain );
    rebuild_chain( Chains.back() );
    mark_changed( File );
    refresh_earthings( File, false );
    return Chains.size() - 1;
}

namespace {

// przęsła, w których zmieniło się tylko miejsce połączeń z innymi łańcuchami ("at"), a poza tym łańcuch jest ten sam; nic - zmiana
// innego rodzaju (łańcuch składany od nowa)
std::optional<std::vector<std::size_t>>
connection_spans_moved( scene_chain const &Chain, catenary::chain const &Data ) {
    if( Chain.removed || Chain.data.connections.size() != Data.connections.size() ) { return std::nullopt; }
    auto before { Chain.data };
    auto after { Data };
    std::vector<std::size_t> spans;
    auto const offset { Data.anchor_start.empty() ? 0u : 1u };
    for( std::size_t k = 0; k < after.connections.size(); ++k ) {
        if( before.connections[ k ].at != after.connections[ k ].at ) {
            auto const found { std::ranges::find( Data.suspensions, Data.connections[ k ].after ) };
            if( found == Data.suspensions.end() ) { return std::nullopt; }
            spans.push_back( static_cast<std::size_t>( found - Data.suspensions.begin() ) + offset );
        }
        before.connections[ k ].at = 0.0;
        after.connections[ k ].at = 0.0;
    }
    if( spans.empty() || catenary::write_chain( before ) != catenary::write_chain( after ) ) { return std::nullopt; }
    for( auto const span : spans ) {
        if( span >= Chain.spans.size() || Chain.spans[ span ] == nullptr ) { return std::nullopt; }
    }
    return spans;
}

// zmieniło się tylko urządzenie kotwienia środkowego (wysokości uchwytów, karta, tekstura, rozbiórka, grunt), słup ten sam
bool
middle_device_changed( scene_chain const &Chain, catenary::chain const &Data ) {
    if( Chain.removed || Data.middle.empty() || Chain.data.middle != Data.middle ) { return false; }
    auto before { Chain.data };
    before.middle_device = Data.middle_device;
    std::ranges::copy( Data.middle_heights, std::begin( before.middle_heights ) );
    before.middle_dismantled = Data.middle_dismantled;
    before.middle_ground = Data.middle_ground;
    before.middle_skin = Data.middle_skin;
    return catenary::write_chain( before ) == catenary::write_chain( Data );
}

// podwieszenia do złożenia od nowa po zmianie łańcucha: te, których linę trzyma (trzymał) inny wysięgnik (ich linki celują w linę),
// a gdy zmienił się obrót od temperatury albo rozbiórka - wszystkie
std::set<std::string, std::less<>>
suspensions_changed( catenary::chain const &Before, catenary::chain const &After ) {
    std::set<std::string, std::less<>> held;
    for( auto const *pairs : { &Before.messenger_from, &After.messenger_from } ) {
        for( auto const &[ listed, holder ] : *pairs ) { if( listed != holder ) { held.insert( listed ); } }
    }
    // kotwienie środkowe przed albo po zmianie: wysięgniki łańcucha obracają się od temperatury inaczej (albo przestają)
    // rozbiórka zmieniona: wysięgniki od nowa (uchwyty drutów, zwisający odciąg), kotwienia też
    // (kotwienie, lista podwieszeń i typ te same - obrót też)
    // typ sieci zmieniony (np. 2 przewody jezdne na 1): wysięgniki łańcucha od nowa, ich części idą za typem (koledzy 2026-12-17)
    if( auto const swinging { Before.middle != After.middle || ( false == After.middle.empty() && Before.suspensions != After.suspensions ) };
        swinging || Before.dismantled != After.dismantled || Before.type != After.type ) {
        held.insert( Before.suspensions.begin(), Before.suspensions.end() );
        held.insert( After.suspensions.begin(), After.suspensions.end() );
    }
    return held;
}

// samo kotwienie środkowe łańcucha zmienione: ono i dwa przęsła przy nim
void
update_chain_middle( scene_chain &Chain, catenary::chain const &Data ) {
    // całkiem zdjęte nie ma swoich przęseł (middle_span): liny znikają z tych sprzed zmiany
    auto const before { Chain.middle_span };
    Chain.data = Data;
    assemble_middle( Chain );
    if( auto const first { Chain.middle_span < Chain.spans.size() ? Chain.middle_span : before }; first < Chain.spans.size() ) {
        for( auto const span : { first, first + 1 } ) { span_extras( Chain, span ); }
    }
}

// kotwienia łańcucha od nowa
void
assemble_chain_anchors( scene_chain const &Chain ) {
    auto const &data { Chain.data };
    for( auto &anchor : Anchors ) {
        if( anchor.removed || anchor.file != Chain.file ) { continue; }
        for( auto const *name : { &data.anchor_start, &data.anchor_end, &data.anchor_start_contact, &data.anchor_end_contact } ) {
            if( false == name->empty() && *name == anchor.data.name ) { assemble_anchor( anchor ); }
        }
    }
}

} // namespace

bool
catenary_chain_update( std::size_t const Index, catenary::chain const &Data ) {
    if( Index >= Chains.size() ) { return false; }
    auto &chain { Chains[ Index ] };
    // przesunięte samo połączenie z innym łańcuchem (pole "m" w edytorze, przeciągane): od nowa tylko części jego przęsła, nie cały
    // łańcuch (użytkownik 2026-11-29: przebudowa łańcucha trwała ok. 2 s przy każdej zmianie)
    if( auto const spans { connection_spans_moved( chain, Data ) }; spans.has_value() ) {
        chain.data = Data;
        for( auto const span : *spans ) { span_extras( chain, span ); }
        mark_changed( chain.file );
        return true;
    }
    // samo kotwienie środkowe (suwak wysokości uchwytów): ono i dwa przęsła przy nim, nie cały łańcuch z wysięgnikami (Jan 2026-12-06)
    if( middle_device_changed( chain, Data ) ) {
        update_chain_middle( chain, Data );
        mark_changed( chain.file );
        return true;
    }
    auto const held { suspensions_changed( chain.data, Data ) };
    auto const dismantling { chain.data.dismantled != Data.dismantled };
    chain.data = Data;
    chain.removed = Data.too_short();
    chain.swing_temperature = Global.AirTemperature;
    for( auto const &name : held ) {
        if( auto const index { suspension_named( chain.file, name ) }; index < Suspensions.size() ) { reassemble( index ); }
    }
    rebuild_chain( chain );
    refit_cords( chain, 0, chain.data.suspensions.size() );
    if( dismantling ) { assemble_chain_anchors( chain ); }
    mark_changed( chain.file );
    refresh_earthings( chain.file, false );
    return true;
}

void
catenary_chain_remove( std::size_t const Index ) {
    if( Index >= Chains.size() || Chains[ Index ].removed ) { return; }
    Chains[ Index ].removed = true;
    // wysięgniki obrócone od temperatury (kotwienie środkowe tego łańcucha) wracają do swojej płaszczyzny
    if( false == Chains[ Index ].data.middle.empty() ) {
        for( auto const &name : Chains[ Index ].data.suspensions ) {
            if( auto const index { suspension_named( Chains[ Index ].file, name ) }; index < Suspensions.size() && Suspensions[ index ].swing != 0.0 ) { reassemble( index ); }
        }
    }
    rebuild_chain( Chains[ Index ] );
    mark_changed( Chains[ Index ].file );
    refresh_earthings( Chains[ Index ].file, false );
}

bool
catenary_chain_middle( std::size_t const Index, std::size_t &Parts, std::size_t &Triangles ) {
    Parts = 0;
    Triangles = 0;
    if( Index >= Chains.size() || Chains[ Index ].removed || Chains[ Index ].data.middle.empty() ) { return false; }
    auto const &chain { Chains[ Index ] };
    Parts = chain.middle_parts.size();
    Triangles = ( chain.middle_solid[ 0 ].size() + chain.middle_solid[ 1 ].size() ) / 3;
    return chain.middle_span != static_cast<std::size_t>( -1 );
}

int
catenary_chain_of( std::size_t const Suspension, std::size_t &Position ) {
    if( Suspension >= Suspensions.size() || Suspensions[ Suspension ].data.name.empty() ) { return -1; }
    auto const &suspension { Suspensions[ Suspension ] };
    auto const &name { suspension.data.name };
    // w kilku łańcuchach (wysięgnik z drugą siecią): najpierw łańcuch, który tu się kończy na drugiej sieci, potem który tu się
    // kończy, na końcu którykolwiek - łańcuch idzie dalej z końca (Jan 2026-10-31: zawieszanie od 102x ciągnęło łańcuch A)
    for( int pass = 0; pass < 3; ++pass ) {
        for( std::size_t index = 0; index < Chains.size(); ++index ) {
            auto const &chain { Chains[ index ] };
            if( chain.removed || chain.file != suspension.file ) { continue; }
            auto const &names { chain.data.suspensions };
            auto const found { std::ranges::find( names, name ) };
            if( found == names.end() ) { continue; }
            auto const position { static_cast<std::size_t>( found - names.begin() ) };
            auto const end { position == 0 || position + 1 == names.size() };
            if( auto const second { std::ranges::find( chain.data.second_net, name ) != chain.data.second_net.end() }; ( pass == 0 && ( false == end || false == second ) ) || ( pass == 1 && false == end ) ) { continue; }
            Position = position;
            return static_cast<int>( index );
        }
    }
    return -1;
}

// łańcuch, który ma przęsło, i numer przęsła w nim; Chains.size() jako łańcuch, gdy żaden go nie ma
std::pair<std::size_t, std::size_t>
chain_holding_span( TTraction const *Span ) {
    for( std::size_t c = 0; c < Chains.size(); ++c ) {
        auto const found { std::ranges::find( Chains[ c ].spans, Span ) };
        if( found != Chains[ c ].spans.end() ) { return { c, static_cast<std::size_t>( found - Chains[ c ].spans.begin() ) }; }
    }
    return { Chains.size(), 0 };
}

// słupy części wspólnej każdego z zachodzeń: od początku pierwszego wspólnego przęsła do końca ostatniego; krzyżowe - wewnętrzne
template <typename Member_>
void
overlap_posts( std::vector<catenary_overlap> &Result, Member_ const &Member ) {
    for( auto &overlap : Result ) {
        auto const first { overlap.spans.front() };
        auto const last { overlap.spans.back() };
        overlap.outer[ 0 ] = Member( first );
        overlap.outer[ 1 ] = Member( last + 1 );
        for( auto point { first + 1 }; point <= last; ++point ) {
            if( auto const index { Member( point ) }; index < Suspensions.size() ) { overlap.crossing.push_back( index ); }
        }
    }
}

std::vector<catenary_overlap>
catenary_chain_overlaps( std::size_t const Index ) {
    std::vector<catenary_overlap> result;
    if( Index >= Chains.size() || Chains[ Index ].removed ) { return result; }
    auto const &chain { Chains[ Index ] };
    // miejsce k łańcucha -> numer podwieszenia (kotwienie początkowe przesuwa numerację)
    auto const offset { chain.data.anchor_start.empty() ? 0u : 1u };
    auto const member = [ &chain, offset ]( std::size_t const Point ) {
        if( Point < offset || Point - offset >= chain.data.suspensions.size() ) { return static_cast<std::size_t>( -1 ); }
        return suspension_named( chain.file, chain.data.suspensions[ Point - offset ] );
    };
    for( std::size_t span = 0; span < chain.spans.size(); ++span ) {
        auto const *own { chain.spans[ span ] };
        if( own == nullptr ) { continue; }
        auto const *other { shared_span( chain, span, own->SceneryPoint( 0 ), own->SceneryPoint( 1 ) ) };
        if( other == nullptr ) { continue; }
        auto const [ otherchain, otherspan ] { chain_holding_span( other ) };
        if( otherchain == Chains.size() ) { continue; }
        auto entry { std::ranges::find( result, otherchain, &catenary_overlap::other ) };
        if( entry == result.end() ) {
            result.emplace_back();
            entry = std::prev( result.end() );
            entry->other = otherchain;
            entry->connected = chains_shorted( chain, span, Chains[ otherchain ], otherspan );
            entry->end = overlap_end( chain, span );
            entry->other_end = overlap_end( Chains[ otherchain ], otherspan );
        }
        entry->spans.push_back( span );
        entry->other_spans.push_back( otherspan );
    }
    overlap_posts( result, member );
    return result;
}

// gdy łańcuch nie ma przęseł naprężenia: przęsło innego łańcucha, które biegnie przy nim najbliżej (zachodzi wzdłuż co najmniej na
// połowie, w poprzek do 5 m) - dla edytora, żeby było widać, czego brakuje do wykrycia. false - żadnego takiego
// przęsło Own (numer Span) łańcucha Index wobec przęseł innych łańcuchów: najbliższe dotąd (Found - czy już jakieś jest) trafia do Miss
void
nearest_overlap_miss( TTraction const &Own, std::size_t const Index, std::size_t const Span, catenary_overlap_miss &Miss, bool &Found ) {
    for( std::size_t chain = 0; chain < Chains.size(); ++chain ) {
        if( chain == Index || Chains[ chain ].removed ) { continue; }
        for( auto const *other : Chains[ chain ].spans ) {
            if( other == nullptr ) { continue; }
            auto const fit { overlap_measure( Own.SceneryPoint( 0 ), Own.SceneryPoint( 1 ), other->SceneryPoint( 0 ), other->SceneryPoint( 1 ) ) };
            if( fit.along < 0.5 || fit.across > 5.0 ) { continue; }
            if( auto const score { fit.across + fit.height }; Found && score >= Miss.across + Miss.height ) { continue; }
            Found = true;
            Miss.other = chain;
            Miss.span = Span;
            Miss.across = fit.across;
            Miss.height = fit.height;
            Miss.along = fit.along;
        }
    }
}

bool
catenary_chain_overlap_miss( std::size_t const Index, catenary_overlap_miss &Miss ) {
    if( Index >= Chains.size() || Chains[ Index ].removed ) { return false; }
    auto found { false };
    for( std::size_t span = 0; span < Chains[ Index ].spans.size(); ++span ) {
        auto const *own { Chains[ Index ].spans[ span ] };
        if( own == nullptr ) { continue; }
        nearest_overlap_miss( *own, Index, span, Miss, found );
    }
    return found;
}

bool
catenary_scene_second_net( std::size_t const Index, double *Wire, double *Rope, bool &HasRope ) {
    if( Index >= Suspensions.size() || Suspensions[ Index ].removed || ( false == Suspensions[ Index ].has_net_b_wire && false == Suspensions[ Index ].has_net_b_rope && false == Suspensions[ Index ].has_wire_pair ) ) { return false; }
    auto const &suspension { Suspensions[ Index ] };
    if( suspension.has_net_b_wire ) { std::ranges::copy( suspension.net_b_wire, Wire ); }
    else if( suspension.has_wire_pair ) { std::ranges::copy( suspension.wire_pair[ 1 ], Wire ); }
    else { std::ranges::copy( suspension.data.at, Wire ); }
    HasRope = suspension.has_net_b_rope;
    if( HasRope ) { std::ranges::copy( suspension.net_b_rope, Rope ); }
    return true;
}

int
catenary_scene_second_net_chain( std::size_t const Index ) {
    if( Index >= Suspensions.size() || Suspensions[ Index ].removed || Suspensions[ Index ].data.name.empty() ) { return -1; }
    for( std::size_t chain = 0; chain < Chains.size(); ++chain ) {
        auto const &data { Chains[ chain ].data };
        if( false == Chains[ chain ].removed && Chains[ chain ].file == Suspensions[ Index ].file
         && std::ranges::find( data.second_net, Suspensions[ Index ].data.name ) != data.second_net.end() ) { return static_cast<int>( chain ); }
    }
    return -1;
}

// ---- uszynienie grupowe ---------------------------------------------------------------------------------------------------

std::size_t catenary_earthing_size() { return Earthings.size(); }

catenary::earthing const *
catenary_earthing_get( std::size_t const Index ) {
    return ( Index < Earthings.size() && false == Earthings[ Index ].removed ? &Earthings[ Index ].data : nullptr );
}

std::string catenary_earthing_file( std::size_t const Index ) { return ( Index < Earthings.size() ? Earthings[ Index ].file : std::string() ); }

std::size_t catenary_earthing_parts( std::size_t const Index ) { return ( Index < Earthings.size() ? Earthings[ Index ].parts.size() : 0 ); }

std::size_t
catenary_earthing_add( std::string const &File, catenary::earthing const &Data ) {
    scene_earthing earthing;
    earthing.data = Data;
    earthing.file = File;
    Earthings.emplace_back( earthing );
    mark_changed( File );
    assemble_earthing( Earthings.back() );
    earthing_spans( Earthings.back() );
    return Earthings.size() - 1;
}

bool
catenary_earthing_update( std::size_t const Index, catenary::earthing const &Data ) {
    if( Index >= Earthings.size() ) { return false; }
    auto &earthing { Earthings[ Index ] };
    scene_earthing const old { earthing };
    earthing.removed = false;
    earthing.data = Data;
    mark_changed( earthing.file );
    assemble_earthing( earthing );
    // lina znika z przęseł, przez które już nie idzie, i pojawia się w nowych
    earthing_spans( old );
    earthing_spans( earthing );
    // sąsiednie sekcje (punkt izolujący na styku)
    refresh_earthings( earthing.file, false );
    for( auto &other : Earthings ) {
        if( &other == &earthing || other.removed || other.file != earthing.file || other.data.end != "split" ) { continue; }
        scene_earthing const before { other };
        assemble_earthing( other );
        earthing_spans( before );
        earthing_spans( other );
    }
    return true;
}

void
catenary_earthing_remove( std::size_t const Index ) {
    if( Index >= Earthings.size() || Earthings[ Index ].removed ) { return; }
    auto &earthing { Earthings[ Index ] };
    scene_earthing const old { earthing };
    earthing.removed = true;
    mark_changed( earthing.file );
    assemble_earthing( earthing );
    earthing_spans( old );
    // sekcja przed nią traci punkt izolujący
    for( auto &other : Earthings ) {
        if( other.removed || other.file != earthing.file || other.data.end != "split" ) { continue; }
        scene_earthing const before { other };
        assemble_earthing( other );
        earthing_spans( before );
        earthing_spans( other );
    }
}

bool
catenary_earthing_route( std::string const &File, std::string const &From, std::string const &To, std::vector<std::string> &Names, std::vector<double> &Distances ) {
    Names.clear();
    Distances.clear();
    auto const path { earthing_route( earthing_graph( File ),
        earthing_pole( suspension_named( File, From ) ), earthing_pole( suspension_named( File, To ) ) ) };
    auto distance { 0.0 };
    for( std::size_t k = 0; k < path.size(); ++k ) {
        if( k > 0 ) { distance += earthing_plan_distance( path[ k - 1 ], path[ k ] ); }
        Names.push_back( Suspensions[ path[ k ] ].data.name );
        Distances.push_back( distance );
    }
    return Names.size() >= 2;
}

std::vector<std::string>
catenary_earthing_poles( std::size_t const Index ) {
    std::vector<std::string> names;
    if( Index >= Earthings.size() || Earthings[ Index ].removed ) { return names; }
    for( auto const standing : Earthings[ Index ].path ) { names.push_back( Suspensions[ standing ].data.name ); }
    return names;
}

std::vector<std::size_t>
catenary_earthing_path( std::size_t const Index ) {
    if( Index >= Earthings.size() || Earthings[ Index ].removed ) { return {}; }
    return Earthings[ Index ].path;
}

int
catenary_earthing_next( std::size_t const Index ) {
    if( Index >= Earthings.size() || Earthings[ Index ].removed || false == Earthings[ Index ].data.section() || Earthings[ Index ].path.empty() ) { return -1; }
    auto const &own { Earthings[ Index ] };
    auto const graph { earthing_graph( own.file ) };
    auto const neighbours { graph.find( own.path.back() ) };
    if( neighbours == graph.end() ) { return -1; }
    for( std::size_t k = 0; k < Earthings.size(); ++k ) {
        auto const &other { Earthings[ k ] };
        if( k == Index || other.removed || other.file != own.file || false == other.data.section() || other.path.empty() ) { continue; }
        if( earthing_line_of( other ) != earthing_line_of( own ) ) { continue; }   // uszynienie i przewód wzmacniający to osobne ciągi
        // the next one starts at a pole right after the last one of this section, and not on it (the one before would)
        if( std::ranges::find( neighbours->second, other.path.front() ) == neighbours->second.end() ) { continue; }
        if( std::ranges::find( own.path, other.path.front() ) != own.path.end() ) { continue; }
        return static_cast<int>( k );
    }
    return -1;
}

double
catenary_earthing_length( std::size_t const Index ) {
    return ( Index < Earthings.size() && false == Earthings[ Index ].removed ? Earthings[ Index ].length : 0.0 );
}

std::vector<int>
catenary_earthings_of( std::size_t const Suspension ) {
    std::vector<int> found;
    if( Suspension >= Suspensions.size() ) { return found; }
    auto const standing { earthing_pole( Suspension ) };
    for( std::size_t k = 0; k < Earthings.size(); ++k ) {
        auto const &earthing { Earthings[ k ] };
        if( earthing.removed || earthing.file != Suspensions[ Suspension ].file ) { continue; }
        if( std::ranges::find( earthing.path, standing ) != earthing.path.end() ) { found.push_back( static_cast<int>( k ) ); }
    }
    return found;
}

bool
catenary_earthing_feeder( std::size_t const Index ) {
    if( Index >= Earthings.size() ) { return false; }
    auto const *line { earthing_line_of( Earthings[ Index ] ) };
    return ( line != nullptr && line->feeder );
}

int
catenary_earthing_of( std::size_t const Suspension ) {
    if( Suspension >= Suspensions.size() ) { return -1; }
    auto const standing { earthing_pole( Suspension ) };
    for( std::size_t k = 0; k < Earthings.size(); ++k ) {
        auto const &earthing { Earthings[ k ] };
        if( earthing.removed || earthing.file != Suspensions[ Suspension ].file ) { continue; }
        if( std::ranges::find( earthing.path, standing ) != earthing.path.end() ) { return static_cast<int>( k ); }
    }
    return -1;
}

bool
catenary_earthing_beam( std::size_t const Index, std::string const &Pole, double &Length, double &At ) {
    if( Index >= Earthings.size() || Earthings[ Index ].removed ) { return false; }
    auto const &earthing { Earthings[ Index ] };
    auto const standing { earthing_pole( suspension_named( earthing.file, Pole ) ) };
    auto const *catalog { cantilevers() };
    if( standing >= Suspensions.size() || catalog == nullptr ) { return false; }
    auto const &data { Suspensions[ standing ].data };
    catenary::cantilever_pole liftedpole;
    auto const *pole { data.has_pole ? entry_pole( *catalog, data.pole_type, data.pole_lift, liftedpole ) : nullptr };
    if( pole == nullptr ) { return false; }
    glm::dvec3 previous;
    glm::dvec3 spot;
    auto const before { earthing_previous( earthing, standing, previous ) };
    return earthing_beam_spot( data, *pole, earthing_holder_of( earthing, standing ).shift, before ? &previous : nullptr, Length, At, spot );
}

std::string
catenary_earthing_holder_text( std::size_t const Index, std::string const &Pole ) {
    if( Index >= Earthings.size() || Earthings[ Index ].removed ) { return {}; }
    auto const &earthing { Earthings[ Index ] };
    earthing_place place;
    auto const standing { earthing_pole( suspension_named( earthing.file, Pole ) ) };
    if( earthing.anchored.contains( standing ) ) {
        auto const &kind { earthing.path.front() == standing ? earthing.data.start : earthing.data.end };
        if( auto const *line { earthing_line_of( earthing ) }; line != nullptr && line->feeder ) { return "23-0419"; }
        return ( kind == "anchor" ? "13-0491" : "13-0492" );
    }
    if( false == earthing_place_at( earthing, standing, place ) ) { return "! " + place.problem; }
    std::string text;
    for( auto const &part : place.parts ) { text += ( text.empty() ? "" : " + " ) + part.part; }
    if( false == place.note.empty() ) { text += " ! " + place.note; }
    return text;
}

std::string
catenary_scene_new_earthing_name( std::string const &File ) {
    auto stem { std::filesystem::path( File ).stem().string() };
    for( int number = 1; ; ++number ) {
        auto const name { std::format( "{}_u{}", stem, number ) };
        if( std::ranges::none_of( Earthings, [ & ]( scene_earthing const &E ) { return E.file == File && E.data.name == name; } ) ) { return name; }
    }
}

// ---- odłączniki ---------------------------------------------------------------------------------------------------------

std::size_t catenary_disconnector_size() { return Disconnectors.size(); }

catenary::disconnector const *
catenary_disconnector_get( std::size_t const Index ) {
    return ( Index < Disconnectors.size() && false == Disconnectors[ Index ].removed ) ? &Disconnectors[ Index ].data : nullptr;
}

std::string catenary_disconnector_file( std::size_t const Index ) { return ( Index < Disconnectors.size() ? Disconnectors[ Index ].file : std::string() ); }

std::size_t
catenary_disconnector_add( std::string const &File, catenary::disconnector const &Data ) {
    scene_disconnector item;
    item.data = Data;
    item.file = File;
    Disconnectors.emplace_back( item );
    mark_changed( File );
    ++disconnector_state().generation;
    refresh_disconnector( Disconnectors.back() );
    return Disconnectors.size() - 1;
}

bool
catenary_disconnector_update( std::size_t const Index, catenary::disconnector const &Data ) {
    if( Index >= Disconnectors.size() ) { return false; }
    auto const before { Disconnectors[ Index ] };
    Disconnectors[ Index ].data = Data;
    Disconnectors[ Index ].removed = false;
    Disconnectors[ Index ].shown = -1.0;    // zmiana w edytorze - od razu, bez animacji
    mark_changed( Disconnectors[ Index ].file );
    ++disconnector_state().generation;
    // linka "od" mogła przejść na inne przęsło albo karta zniknąć: stare przęsło też od nowa
    if( before.data.from_chain != Data.from_chain || before.data.from_point != Data.from_point || false == before.data.card.empty() ) {
        auto gone { before };
        gone.data.card = before.data.card.empty() ? Data.card : before.data.card;
        Disconnectors[ Index ].removed = true;
        refresh_disconnector( gone );
        Disconnectors[ Index ].removed = false;
    }
    refresh_disconnector( Disconnectors[ Index ] );
    return true;
}

bool
catenary_chain_insulator_at( std::string const &File, std::string const &Chain, std::string const &Point ) {
    auto const chain { std::ranges::find_if( Chains, [ &File, &Chain ]( scene_chain const &Item ) {
        return false == Item.removed && Item.file == File && Item.data.name == Chain; } ) };
    if( chain == Chains.end() ) { return false; }
    auto const number { chain_point_number( *chain, Point ) };
    return number != static_cast<std::size_t>( -1 ) && chain_insulator_span( *chain, number ) != static_cast<std::size_t>( -1 );
}

bool
catenary_disconnector_lead_range( std::size_t const Index, bool const To, double &Back, double &Ahead ) {
    Back = 0.0;
    Ahead = 0.0;
    if( Index >= Disconnectors.size() || Disconnectors[ Index ].removed ) { return false; }
    auto const &item { Disconnectors[ Index ] };
    auto const &name { To ? item.data.to_chain : item.data.from_chain };
    auto const chain { std::ranges::find_if( Chains, [ &item, &name ]( scene_chain const &Chain ) {
        return false == Chain.removed && Chain.file == item.file && Chain.data.name == name; } ) };
    if( chain == Chains.end() ) { return false; }
    auto const same { item.data.from_chain == item.data.to_chain };
    std::string const *partner { nullptr };
    if( same ) { partner = To ? &item.data.from_point : &item.data.to_point; }
    disconnector_end const end { name, To ? item.data.to_point : item.data.from_point, 1.0, partner, To };
    // ze znakiem dodatnim i ujemnym: przęsło, do którego idzie linka, i ewentualnie to po drugiej stronie słupa
    std::size_t span;
    bool forward;
    double length;
    if( false == disconnector_lead_place( *chain, end, span, forward ) || false == disconnector_lead_reach( *chain, span, forward, Ahead, length ) ) {
        return false;
    }
    disconnector_end const back { end.chain, end.point, -1.0, end.other, To };
    std::size_t backspan;
    if( bool backforward; disconnector_lead_place( *chain, back, backspan, backforward ) && backspan != span ) {
        disconnector_lead_reach( *chain, backspan, backforward, Back, length );
    }
    return true;
}

void
catenary_disconnector_remove( std::size_t const Index ) {
    if( Index >= Disconnectors.size() || Disconnectors[ Index ].removed ) { return; }
    Disconnectors[ Index ].removed = true;
    mark_changed( Disconnectors[ Index ].file );
    ++disconnector_state().generation;
    // przęsło, które go rysowało, bez niego
    auto gone { Disconnectors[ Index ] };
    gone.removed = false;
    Disconnectors[ Index ].removed = false;
    auto const card { gone.data.card };
    Disconnectors[ Index ].data.card.clear();
    refresh_disconnector( gone );
    Disconnectors[ Index ].data.card = card;
    Disconnectors[ Index ].removed = true;
}

// ---- podstacje i kabiny sekcyjne -----------------------------------------------------------------------------------------

std::size_t catenary_substation_size() { return Substations.size(); }

catenary::substation const *
catenary_substation_get( std::size_t const Index ) {
    return ( Index < Substations.size() && false == Substations[ Index ].removed ) ? &Substations[ Index ].data : nullptr;
}

std::string catenary_substation_file( std::size_t const Index ) { return ( Index < Substations.size() ? Substations[ Index ].file : std::string() ); }

std::size_t
catenary_substation_add( std::string const &File, catenary::substation const &Data ) {
    make_file( File );
    Substations.emplace_back( Data, File, false );
    mark_changed( File );
    ++disconnector_state().generation;
    return Substations.size() - 1;
}

bool
catenary_substation_update( std::size_t const Index, catenary::substation const &Data ) {
    if( Index >= Substations.size() ) { return false; }
    Substations[ Index ].data = Data;
    Substations[ Index ].removed = false;
    mark_changed( Substations[ Index ].file );
    ++disconnector_state().generation;
    return true;
}

bool
catenary_substation_rename( std::size_t const Index, std::string const &Name ) {
    if( Index >= Substations.size() || Substations[ Index ].removed || Name.empty() || Name == "none" || Name.find_first_of( " \t;" ) != std::string::npos ) { return false; }
    auto const old { Substations[ Index ].data.name };
    if( Name == old ) { return true; }
    if( std::ranges::any_of( Substations, [ &Name ]( scene_substation const &Other ) { return false == Other.removed && Other.data.name == Name; } ) ) { return false; }
    Substations[ Index ].data.name = Name;
    mark_changed( Substations[ Index ].file );
    // wyłączniki współpracujące wskazują "<podstacja>.<odpływ>"
    auto const prefix { old + "." };
    for( auto &station : Substations ) {
        auto touched { false };
        for( auto &outlet : station.data.outlets ) {
            if( outlet.partner.starts_with( prefix ) ) { outlet.partner = Name + "." + outlet.partner.substr( prefix.size() ); touched = true; }
        }
        if( touched ) { mark_changed( station.file ); }
    }
    // łańcuchy z nią jako zasilaczem (całe albo za izolatorem sekcyjnym)
    for( std::size_t chain = 0; chain < Chains.size(); ++chain ) {
        if( Chains[ chain ].removed ) { continue; }
        auto data { Chains[ chain ].data };
        auto touched { data.power == old };
        if( touched ) { data.power = Name; }
        for( auto &insulator : data.insulators ) {
            if( insulator.power == old ) { insulator.power = Name; touched = true; }
        }
        if( touched ) { catenary_chain_update( chain, data ); }
    }
    ++disconnector_state().generation;
    return true;
}

namespace {

// odłączniki pliku: końce "od" i "do" łańcucha Old pod nową nazwą
void
rename_chain_in_disconnectors( std::string_view const File, std::string_view const Old, std::string_view const Name ) {
    for( std::size_t item = 0; item < Disconnectors.size(); ++item ) {
        if( Disconnectors[ item ].removed || Disconnectors[ item ].file != File ) { continue; }
        auto data { Disconnectors[ item ].data };
        auto const touched { data.from_chain == Old || data.to_chain == Old };
        if( data.from_chain == Old ) { data.from_chain = Name; }
        if( data.to_chain == Old ) { data.to_chain = Name; }
        if( touched ) { catenary_disconnector_update( item, data ); }
    }
}

// inne łańcuchy pliku: połączenia z nim i bieżnia wspólna na jego przęsła ("<nazwa>_<numer>", przęsła małymi literami)
void
rename_chain_in_other_chains( std::size_t const Index, std::string_view const File, std::string const &Old, std::string const &Name ) {
    auto const prefix { lower_case( Old ) + "_" };
    for( std::size_t chain = 0; chain < Chains.size(); ++chain ) {
        if( chain == Index || Chains[ chain ].removed || Chains[ chain ].file != File ) { continue; }
        auto data { Chains[ chain ].data };
        auto touched { false };
        for( auto &connection : data.connections ) {
            if( connection.other == Old ) { connection.other = Name; touched = true; }
        }
        for( auto &met : data.section_break ) {
            if( false == met.pole.empty() && met.other == Old ) { met.other = Name; touched = true; }
        }
        if( lower_case( data.parallel ).starts_with( prefix ) ) { data.parallel = lower_case( Name ) + "_" + data.parallel.substr( prefix.size() ); touched = true; }
        if( touched ) { catenary_chain_update( chain, data ); }
    }
}

} // namespace

bool
catenary_chain_rename( std::size_t const Index, std::string const &Name ) {
    if( Index >= Chains.size() || Chains[ Index ].removed || Name.empty() || Name == "none" || Name.find_first_of( " \t;" ) != std::string::npos ) { return false; }
    auto const old { Chains[ Index ].data.name };
    if( Name == old ) { return true; }
    auto const &file { Chains[ Index ].file };
    // without regard to case (the review of #789): the spans of a chain are named in lower case (span_name), so "T1" next to "t1"
    // would give two spans of one name
    auto const same = []( std::string_view const A, std::string_view const B ) {
        return A.size() == B.size() && std::equal( A.begin(), A.end(), B.begin(), []( unsigned char const L, unsigned char const R ) { return std::tolower( L ) == std::tolower( R ); } );
    };
    if( auto const taken = [ Index, &file, &Name, &same ]( scene_chain const &Other ) {
            return &Other != &Chains[ Index ] && false == Other.removed && Other.file == file && same( Other.data.name, Name );
        };
        std::ranges::any_of( Chains, taken ) ) { return false; }
    rename_chain_in_disconnectors( file, old, Name );
    rename_chain_in_other_chains( Index, file, old, Name );
    auto data { Chains[ Index ].data };
    data.name = Name;
    catenary_chain_update( Index, data );
    return true;
}

namespace {

// nazwa łańcucha nadana w edytorze domyślnie: "<plik>_l<numer>" (catenary_scene_new_chain_name)
bool
chain_named_by_default( scene_chain const &Chain ) {
    auto stem { std::filesystem::path( Chain.file ).stem().string() };
    std::ranges::transform( stem, stem.begin(), []( unsigned char const C ) { return static_cast<char>( std::tolower( C ) ); } );
    auto const prefix { stem + "_l" };
    auto const &name { Chain.data.name };
    return name.size() > prefix.size() && name.starts_with( prefix )
        && std::ranges::all_of( name.substr( prefix.size() ), []( unsigned char const C ) { return std::isdigit( C ) != 0; } );
}

// numer słupa nazwanego od łańcucha Chain ("<łańcuch>_S<numer>"); 0 - nie jest tak nazwany
int
chain_pole_number( std::string_view const Chain, std::string_view const Pole ) {
    auto const prefix { std::format( "{}_S", Chain ) };
    if( Pole.size() <= prefix.size() || false == Pole.starts_with( prefix ) ) { return 0; }
    std::string const digits { Pole.substr( prefix.size() ) };
    if( digits.size() > 6 || false == std::ranges::all_of( digits, []( unsigned char const C ) { return std::isdigit( C ) != 0; } ) ) { return 0; }
    return std::stoi( digits );
}

// nazwy podwieszeń w łańcuchach pliku
template <typename Rename_>
void
rename_in_chains( std::string_view const File, Rename_ const &Rename ) {
    for( auto &chain : Chains ) {
        if( chain.removed || chain.file != File ) { continue; }
        auto &data { chain.data };
        for( auto &name : data.suspensions ) { Rename( name ); }
        for( auto &[ from, source ] : data.messenger_from ) {
            Rename( from );
            Rename( source );
        }
        for( auto &name : data.second_net ) { Rename( name ); }
        for( auto &[ listed, messenger ] : data.free_wires ) { Rename( listed ); }
        for( auto &pair : data.pairs ) { Rename( pair.from ); }
        for( auto &met : data.section_break ) { Rename( met.pole ); }
        for( auto &insulator : data.insulators ) { Rename( insulator.after ); }
        for( auto &connection : data.connections ) { Rename( connection.after ); }
        for( auto &[ shared, partner ] : data.shared ) { Rename( shared ); }
        Rename( data.middle );
    }
}

// nazwy podwieszeń w uszynieniach i odłącznikach pliku
template <typename Rename_>
void
rename_in_earthings_and_disconnectors( std::string_view const File, Rename_ const &Rename ) {
    for( auto &earthing : Earthings ) {
        if( earthing.removed || earthing.file != File ) { continue; }
        for( auto &name : earthing.data.poles ) { Rename( name ); }
        for( auto &holder : earthing.data.holders ) { Rename( holder.pole ); }
        Rename( earthing.data.from );
        Rename( earthing.data.to );
    }
    for( auto &item : Disconnectors ) {
        if( item.removed || item.file != File ) { continue; }
        Rename( item.data.from_point );
        if( item.data.to_chain != "cable" ) { Rename( item.data.to_point ); }     // of a cable: a disconnector, not a suspension
        Rename( item.data.on );
    }
}

// every suspension of the file: its own name, and the pull-off of the neighbouring track it goes on from (pull_from); the numbers
// of those which had a name to change
template <typename Rename_>
std::vector<std::size_t>
rename_own_suspensions( std::string_view const File, std::map<std::string, std::string, std::less<>> const &Renames, Rename_ const &Rename ) {
    std::vector<std::size_t> suspensions;
    for( std::size_t k = 0; k < Suspensions.size(); ++k ) {
        if( Suspensions[ k ].removed || Suspensions[ k ].file != File ) { continue; }
        auto &data { Suspensions[ k ].data };
        if( false == Renames.contains( data.name ) && false == Renames.contains( data.pull_from ) ) { continue; }
        Rename( data.name );
        Rename( data.pull_from );
        suspensions.push_back( k );
    }
    if( false == suspensions.empty() ) { forget_suspension_names(); }
    return suspensions;
}

// the renamed suspensions, and the anchors, chains and earthings of the file, assembled again
void
reassemble_renamed( std::string_view const File, std::vector<std::size_t> const &Renamed ) {
    for( auto const k : Renamed ) { reassemble( k ); }
    for( auto &anchor : Anchors ) {
        if( anchor.removed ) { continue; }
        if( anchor.file == File ) { assemble_anchor( anchor ); }
        else if( false == anchor.data.on.empty() && anchor_pole_file( anchor ) == File ) {
            assemble_anchor( anchor );
            follow_anchor( anchor );
        }
    }
    for( auto &chain : Chains ) {
        if( false == chain.removed && chain.file == File ) { rebuild_chain( chain ); }
    }
    for( auto &earthing : Earthings ) {
        if( false == earthing.removed && earthing.file == File ) { assemble_earthing( earthing ); }
    }
}

// nazwy podwieszeń pliku File zmienione wg Renames w nich samych i we wszystkim, co je wskazuje; potem składane od nowa
void
rename_suspensions( std::string const &File, std::map<std::string, std::string, std::less<>> const &Renames ) {
    if( Renames.empty() ) { return; }
    auto const rename = [ &Renames ]( std::string &Name ) {
        if( auto const found { Renames.find( Name ) }; found != Renames.end() ) { Name = found->second; }
    };
    auto const suspensions { rename_own_suspensions( File, Renames, rename ) };
    rename_in_chains( File, rename );
    for( auto &anchor : Anchors ) {
        // na słupach tego pliku, też z innych plików ("file"): ich plik zmieniony razem z tym
        if( anchor.removed || false == Renames.contains( anchor.data.on ) || anchor_pole_file( anchor ) != File ) { continue; }
        rename( anchor.data.on );
        if( anchor.file != File ) { mark_changed( anchor.file ); }
    }
    rename_in_earthings_and_disconnectors( File, rename );
    mark_changed( File );
    ++disconnector_state().generation;
    reassemble_renamed( File, suspensions );
}

} // namespace

std::string
catenary_chain_pole_name( std::size_t const Chain, std::size_t const Position ) {
    if( Chain >= Chains.size() || Chains[ Chain ].removed ) { return {}; }
    auto const &chain { Chains[ Chain ] };
    if( chain_named_by_default( chain ) ) { return catenary_scene_new_name( chain.file ); }
    auto const &stem { chain.data.name };
    auto highest { 0 };
    for( auto const &suspension : Suspensions ) {
        if( false == suspension.removed && suspension.file == chain.file ) { highest = std::max( highest, chain_pole_number( stem, suspension.data.name ) ); }
    }
    auto const wanted { std::format( "{}_S{}", stem, Position + 1 ) };
    return suspension_named( chain.file, wanted ) < Suspensions.size() ? std::format( "{}_S{}", stem, highest + 1 ) : wanted;
}

namespace {

// the poles of the chain Index to be named after it: old name -> new name (catenary_chain_name_poles)
std::map<std::string, std::string, std::less<>>
chain_pole_renames( std::size_t const Index ) {
    if( Index >= Chains.size() || Chains[ Index ].removed || chain_named_by_default( Chains[ Index ] ) ) { return {}; }
    auto const &chain { Chains[ Index ] };
    auto const &file { chain.file };
    // słup nazwany już od innego łańcucha pliku, w którym też stoi (użytkownik 2026-12-13: wspólny słup - od pierwszego łańcucha)
    auto const owned_elsewhere = [ &chain, &file ]( std::string const &Pole ) {
        return std::ranges::any_of( Chains, [ &chain, &file, &Pole ]( scene_chain const &Other ) {
            return &Other != &chain && false == Other.removed && Other.file == file && chain_pole_number( Other.data.name, Pole ) > 0
                && std::ranges::find( Other.data.suspensions, Pole ) != Other.data.suspensions.end(); } );
    };
    std::map<std::string, std::string, std::less<>> renames;
    for( std::size_t position = 0; position < chain.data.suspensions.size(); ++position ) {
        auto const &pole { chain.data.suspensions[ position ] };
        auto const wanted { std::format( "{}_S{}", chain.data.name, position + 1 ) };
        if( pole == wanted || owned_elsewhere( pole ) || renames.contains( pole ) ) { continue; }
        renames.try_emplace( pole, wanted );
    }
    // nazwa docelowa zajęta przez słup spoza zmiany: ten słup zostaje
    std::erase_if( renames, [ &file, &renames ]( std::pair<std::string const, std::string> const &Item ) {
        auto const holder { suspension_named( file, Item.second ) };
        return holder < Suspensions.size() && false == renames.contains( Suspensions[ holder ].data.name );
    } );
    return renames;
}

} // namespace

std::size_t
catenary_chain_poles_to_name( std::size_t const Index ) {
    return chain_pole_renames( Index ).size();
}

std::size_t
catenary_chain_name_poles( std::size_t const Index ) {
    auto const renames { chain_pole_renames( Index ) };
    if( false == renames.empty() ) { rename_suspensions( Chains[ Index ].file, renames ); }
    return renames.size();
}

namespace {

bool
cable_disconnector( scene_disconnector const &Item ) {
    return false == Item.removed && Item.data.to_chain == "cable";
}

std::size_t
cable_named( std::size_t const Index ) {
    auto const &item { Disconnectors[ Index ] };
    auto found { Disconnectors.size() };
    if( false == cable_disconnector( item ) || item.data.to_point == "-" ) { return found; }
    for( std::size_t other = 0; other < Disconnectors.size(); ++other ) {
        if( other == Index || false == cable_disconnector( Disconnectors[ other ] ) || Disconnectors[ other ].data.name != item.data.to_point ) { continue; }
        if( Disconnectors[ other ].file == item.file ) { return other; }
        if( found == Disconnectors.size() ) { found = other; }
    }
    return found;
}

// the first disconnector whose cable is written to go to the one at Index
std::size_t
cable_claimant( std::size_t const Index ) {
    for( std::size_t other = 0; other < Disconnectors.size(); ++other ) {
        if( cable_named( other ) == Index ) { return other; }
    }
    return Disconnectors.size();
}

} // namespace

bool
catenary_disconnector_rename( std::size_t const Index, std::string const &Name ) {
    if( Index >= Disconnectors.size() || Disconnectors[ Index ].removed || Name.empty() || Name == "none" || Name.find_first_of( " \t;\"" ) != std::string::npos ) { return false; }
    if( Name == Disconnectors[ Index ].data.name ) { return true; }
    if( auto const &file { Disconnectors[ Index ].file }; std::ranges::any_of( Disconnectors, [ &file, &Name ]( scene_disconnector const &Other ) { return false == Other.removed && Other.file == file && Other.data.name == Name; } ) ) {
        return false;
    }
    repoint_outlets( Index, Name );
    repoint_cables( Index, Name );
    auto data { Disconnectors[ Index ].data };
    data.name = Name;
    return catenary_disconnector_update( Index, data );
}

void
catenary_substation_remove( std::size_t const Index ) {
    if( Index >= Substations.size() || Substations[ Index ].removed ) { return; }
    Substations[ Index ].removed = true;
    mark_changed( Substations[ Index ].file );
    ++disconnector_state().generation;
}

std::string
catenary_scene_new_substation_name( std::string const &File, bool const Cabin ) {
    auto stem { std::filesystem::path( File ).stem().string() };
    for( int number = 1; ; ++number ) {
        auto const name { std::format( "{}{}{}", stem, Cabin ? "_ks" : "_pt", number ) };
        if( std::ranges::none_of( Substations, [ & ]( scene_substation const &S ) { return false == S.removed && S.file == File && S.data.name == name; } ) ) { return name; }
    }
}

bool
catenary_disconnector_switch( std::string const &Name, int const State ) {
    auto found { false };
    // nazwy z eventów przychodzą zwykle małymi literami (parser scenerii) - porównanie bez wielkości liter
    auto const same = []( std::string_view const A, std::string_view const B ) {
        return A.size() == B.size() && std::equal( A.begin(), A.end(), B.begin(), []( unsigned char const L, unsigned char const R ) { return std::tolower( L ) == std::tolower( R ); } );
    };
    for( auto &item : Disconnectors ) {
        if( item.removed || false == same( item.data.name, Name ) ) { continue; }
        // przełączenie w czasie jazdy to stan, nie zmiana scenerii - plik nie jest oznaczany do zapisu; kołyska / nóż i wajcha dochodzą
        // do nowego położenia w czasie (catenary_disconnector_animate)
        if( item.shown < 0.0 ) { item.shown = disconnector_target( item ); }
        item.data.state = std::clamp( State, 0, 2 );
        found = true;
    }
    if( found ) { ++disconnector_state().generation; }
    return found;
}

std::size_t catenary_disconnector_generation() { return disconnector_state().generation; }

// animacja przełączania: pełny obrót kDisconnectorTravel sekund; w czasie ruchu przęsło z odłącznikiem przestawiane co kDisconnectorRedraw s
double constexpr kDisconnectorTravel { 1.5 };
double constexpr kDisconnectorRedraw { 0.05 };
std::size_t
catenary_disconnector_animate( double const Dt ) {
    world_geometry::PlacementResume const placed { loading().placement };
    std::size_t moving { 0 };
    for( auto &item : Disconnectors ) {
        if( item.removed || item.shown < 0.0 ) { continue; }
        auto const target { disconnector_target( item ) };
        auto const step { Dt / kDisconnectorTravel };
        item.shown += std::clamp( target - item.shown, -step, step );
        item.redraw += Dt;
        auto const arrived { std::abs( target - item.shown ) < 1e-6 };
        if( arrived || item.redraw >= kDisconnectorRedraw ) {
            item.redraw = 0.0;
            refresh_disconnector( item );
        }
        if( arrived ) { item.shown = -1.0; }
        else { ++moving; }
    }
    return moving;
}

namespace {

// następny stan po kliknięciu: zwykły - zamknięty <-> otwarty; ze stykiem uszyniającym (kołyska) - zamknięty -> otwarty -> uszyniony ->
// otwarty -> zamknięty (otwarty pośrodku drogi kołyski)
int
disconnector_next( scene_disconnector &Item ) {
    auto const earthing { Item.data.card == "0663" || Item.data.card == "0664" };
    auto const state { Item.data.state };
    if( false == earthing ) { return state == 0 ? 1 : 0; }
    if( state == 0 ) { Item.closing = false; return 1; }
    if( state == 2 ) { Item.closing = true; return 1; }
    return Item.closing ? 0 : 2;
}

scene_disconnector *
disconnector_of_model( TAnimModel const *Model ) {
    auto const found { disconnector_state().parts.find( Model ) };
    if( found == disconnector_state().parts.end() || found->second >= Disconnectors.size() || Disconnectors[ found->second ].removed ) { return nullptr; }
    return &Disconnectors[ found->second ];
}

} // namespace

bool
catenary_disconnector_click( TAnimModel const *Model ) {
    auto *item { disconnector_of_model( Model ) };
    if( item == nullptr ) { return false; }
    auto const next { disconnector_next( *item ) };
    return catenary_disconnector_switch( item->data.name, next );
}

bool
catenary_disconnector_info( TAnimModel const *Model, std::string &Name, std::string &Card, int &State, int &Next ) {
    auto const *item { disconnector_of_model( Model ) };
    if( item == nullptr ) { return false; }
    auto copy { *item };
    Name = item->data.name;
    Card = item->data.card;
    State = item->data.state;
    Next = disconnector_next( copy );
    return true;
}

namespace {

// punkt łańcucha (podwieszenie z jego listy): numer punktu i łańcuch; false, gdy nie ma
bool
disconnector_place( std::string_view const File, std::string_view const Chain, std::string_view const Point, std::size_t &Index, std::size_t &Number ) {
    for( std::size_t chain = 0; chain < Chains.size(); ++chain ) {
        auto const &item { Chains[ chain ] };
        if( item.removed || item.file != File || item.data.name != Chain ) { continue; }
        auto const listed { std::ranges::find( item.data.suspensions, Point ) };
        if( listed == item.data.suspensions.end() ) { return false; }
        Index = chain;
        Number = static_cast<std::size_t>( listed - item.data.suspensions.begin() ) + ( item.data.anchor_start.empty() ? 0u : 1u );
        return true;
    }
    return false;
}

// przęsło i jego koniec w punkcie łańcucha: przęsło zaczynające się w nim, a za ostatnim punktem - kończące się w nim
bool
disconnector_end( std::string const &File, std::string const &Chain, std::string const &Point, TTraction *&Span, int &End ) {
    std::size_t chain;
    std::size_t number;
    if( false == disconnector_place( File, Chain, Point, chain, number ) ) { return false; }
    auto const &spans { Chains[ chain ].spans };
    if( number < spans.size() && spans[ number ] != nullptr ) { Span = spans[ number ]; End = 0; return true; }
    if( number > 0 && number - 1 < spans.size() && spans[ number - 1 ] != nullptr ) { Span = spans[ number - 1 ]; End = 1; return true; }
    return false;
}

} // namespace

bool
catenary_disconnector_ends( std::size_t const Index, TTraction *&From, int &FromEnd, TTraction *&To, int &ToEnd ) {
    if( Index >= Disconnectors.size() || Disconnectors[ Index ].removed ) { return false; }
    auto const &item { Disconnectors[ Index ] };
    // "od" i "do" w tym samym punkcie: oba końce przęsła z izolatorem sekcyjnym przy nim (bez izolatora - nic nie łączy)
    if( item.data.from_chain == item.data.to_chain && item.data.from_point == item.data.to_point ) {
        std::size_t chain;
        std::size_t number;
        if( false == disconnector_place( item.file, item.data.from_chain, item.data.from_point, chain, number ) ) { return false; }
        auto const span { chain_insulator_span( Chains[ chain ], number ) };
        if( span == static_cast<std::size_t>( -1 ) ) { return false; }
        From = Chains[ chain ].spans[ span ];
        To = From;
        FromEnd = 0;
        ToEnd = 1;
        return true;
    }
    return disconnector_end( item.file, item.data.from_chain, item.data.from_point, From, FromEnd )
        && disconnector_end( item.file, item.data.to_chain, item.data.to_point, To, ToEnd );
}

bool
catenary_disconnector_feed( std::size_t const Index, TTraction *&From, int &FromEnd ) {
    if( Index >= Disconnectors.size() || Disconnectors[ Index ].removed || Disconnectors[ Index ].data.to_chain != "cable" ) { return false; }
    auto const &item { Disconnectors[ Index ] };
    return disconnector_end( item.file, item.data.from_chain, item.data.from_point, From, FromEnd );
}

std::size_t
catenary_disconnector_cable_end( std::size_t const Index ) {
    auto const none { Disconnectors.size() };
    if( Index >= none || false == cable_disconnector( Disconnectors[ Index ] ) ) { return none; }
    if( Disconnectors[ Index ].data.to_point == "-" ) { return cable_claimant( Index ); }
    auto const other { cable_named( Index ) };
    if( other == none ) { return none; }
    // the other one has its cable with this one, or none of its own and no earlier claim on it: a cable has two ends
    auto const back { Disconnectors[ other ].data.to_point == "-" ? cable_claimant( other ) : cable_named( other ) };
    return back == Index ? other : none;
}

void
catenary_span_chains( std::unordered_map<TTraction const *, int> &Owners ) {
    Owners.clear();
    for( std::size_t chain = 0; chain < Chains.size(); ++chain ) {
        if( Chains[ chain ].removed ) { continue; }
        for( auto const *span : Chains[ chain ].spans ) {
            if( span != nullptr ) { Owners.emplace( span, static_cast<int>( chain ) ); }
        }
    }
}

bool
catenary_spans_shorted( int const A, TTraction const *SpanA, int const B, TTraction const *SpanB ) {
    if( A < 0 || B < 0 || A >= static_cast<int>( Chains.size() ) || B >= static_cast<int>( Chains.size() ) ) { return false; }
    if( A == B ) { return true; }
    auto const index_of = []( scene_chain const &Chain, TTraction const *Span ) {
        return static_cast<std::size_t>( std::ranges::find( Chain.spans, Span ) - Chain.spans.begin() );
    };
    auto const &a { Chains[ A ] };
    auto const &b { Chains[ B ] };
    return chains_shorted( a, index_of( a, SpanA ), b, index_of( b, SpanB ) );
}

namespace {

// koniec przęsła, do którego w obwodzie należy miejsce Point: przęsło z izolatorem - strona przerwy, bez niego - bliższy koniec
int
span_end_at( TTraction const &Span, glm::dvec3 const &Point ) {
    auto const dx { Span.SceneryPoint( 1 ).x - Span.SceneryPoint( 0 ).x };
    auto const dz { Span.SceneryPoint( 1 ).z - Span.SceneryPoint( 0 ).z };
    auto const plan { std::hypot( dx, dz ) };
    if( plan < 1e-3 ) { return 0; }
    auto const along { ( ( Point.x - Span.SceneryPoint( 0 ).x ) * dx + ( Point.z - Span.SceneryPoint( 0 ).z ) * dz ) / plan };
    double from;
    if( double to; catenary_span_contact_gap( Span, from, to ) ) { return along < 0.5 * ( from + to ) ? 0 : 1; }
    return along < 0.5 * plan ? 0 : 1;
}

// miejsce połączenia chain_connections na przęśle łańcucha
struct connection_place {
    TTraction *span { nullptr };
    glm::dvec3 at { 0.0 };
};

// miejsce łącznika jak przy rysowaniu (chain_connections); false - nie ma takiego przęsła
bool
connection_place_of( scene_chain const &Chain, std::string const &After, double const At, connection_place &Place ) {
    auto const &data { Chain.data };
    auto const offset { data.anchor_start.empty() ? 0u : 1u };
    auto const found { std::ranges::find( data.suspensions, After ) };
    if( found == data.suspensions.end() ) { return false; }
    auto const span { static_cast<std::size_t>( found - data.suspensions.begin() ) + offset };
    if( span >= Chain.spans.size() || Chain.spans[ span ] == nullptr ) { return false; }
    std::array<double, 3> wa;
    std::array<double, 3> wb;
    std::array<double, 3> ra;
    std::array<double, 3> rb;
    bool anchoreda;
    if( bool anchoredb; false == chain_point( Chain, span, wa.data(), ra.data(), anchoreda ) || false == chain_point( Chain, span + 1, wb.data(), rb.data(), anchoredb ) ) { return false; }
    glm::dvec3 const a { wa[ 0 ], wa[ 1 ], wa[ 2 ] };
    glm::dvec3 const b { wb[ 0 ], wb[ 1 ], wb[ 2 ] };
    auto const plan { std::hypot( b.x - a.x, b.z - a.z ) };
    if( plan < 1e-3 ) { return false; }
    Place.span = Chain.spans[ span ];
    Place.at = a + ( b - a ) * std::clamp( ( At < 0.0 ? kConnectorFromPole : At ) / plan, 0.0, 1.0 );
    return true;
}

// przęsło nad miejscem Place innego łańcucha z tego samego pliku, o nazwie Name; brak - nullptr
TTraction *
named_chain_span( scene_chain const &Chain, std::string_view const Name, glm::dvec3 const &Place ) {
    auto const other { std::ranges::find_if( Chains, [ &Chain, Name ]( scene_chain const &Other ) {
        return false == Other.removed && Other.data.dismantled <= 0 && Other.file == Chain.file && Other.data.name == Name && &Other != &Chain; } ) };
    if( other == Chains.end() ) { return nullptr; }
    auto const there { std::ranges::find_if( other->spans, [ &Place ]( TTraction const *Span ) { return Span != nullptr && connector_cut_of( *Span, Place ).valid(); } ) };
    return there != other->spans.end() ? *there : nullptr;
}

} // namespace

std::vector<catenary_span_link>
catenary_connection_links() {
    std::vector<catenary_span_link> links;
    // łączniki z linią 3 kV: przęsła przyłączone do tej samej linii łączone przez nią (linia - jeden przewód, bez oporu)
    std::map<std::pair<std::string, std::string>, std::vector<std::pair<TTraction *, int>>> lines;
    for( auto const &chain : Chains ) {
        if( chain.removed || chain.data.dismantled > 0 ) { continue; }
        for( auto const &connection : chain.data.connections ) {
            connection_place place;
            if( false == connection_place_of( chain, connection.after, connection.at, place ) ) { continue; }
            auto const hereend { span_end_at( *place.span, place.at ) };
            if( connection.card == "0650" || connection.card == "0652" ) {
                lines[ { chain.file, connection.other } ].emplace_back( place.span, hereend );
                continue;
            }
            if( auto *there { named_chain_span( chain, connection.other, place.at ) }; there != nullptr ) { links.emplace_back( place.span, hereend, there, span_end_at( *there, place.at ) ); }
        }
    }
    for( auto const &[ line, ends ] : lines ) {
        for( std::size_t k = 1; k < ends.size(); ++k ) { links.emplace_back( ends[ k - 1 ].first, ends[ k - 1 ].second, ends[ k ].first, ends[ k ].second ); }
    }
    return links;
}

bool
catenary_disconnector_point( std::size_t const Index, double *Point ) {
    if( Index >= Disconnectors.size() || Disconnectors[ Index ].removed ) { return false; }
    auto const &item { Disconnectors[ Index ] };
    std::size_t chain;
    std::size_t number;
    if( false == disconnector_place( item.file, item.data.from_chain, item.data.from_point, chain, number ) ) { return false; }
    std::array<double, 3> rope;
    bool anchored;
    return chain_point( Chains[ chain ], number, Point, rope.data(), anchored );
}

std::string
catenary_scene_new_disconnector_name( std::string const &File ) {
    auto stem { std::filesystem::path( File ).stem().string() };
    for( int number = 1; ; ++number ) {
        auto const name { std::format( "{}_od{}", stem, number ) };
        if( std::ranges::none_of( Disconnectors, [ & ]( scene_disconnector const &D ) { return D.file == File && D.data.name == name; } ) ) { return name; }
    }
}

// ---- bramki -------------------------------------------------------------------------------------------------------------

std::size_t
catenary_gantry_size() {
    return Gantries.size();
}

catenary::gantry const *
catenary_gantry_get( std::size_t const Index ) {
    if( Index >= Gantries.size() || Gantries[ Index ].removed ) { return nullptr; }
    return &Gantries[ Index ].data;
}

std::string
catenary_gantry_file( std::size_t const Index ) {
    return ( Index < Gantries.size() ? Gantries[ Index ].file : std::string() );
}

std::size_t
catenary_gantry_parts( std::size_t const Index ) {
    return ( Index < Gantries.size() ? Gantries[ Index ].parts.size() : 0 );
}

namespace {
// podwieszenia, które niosły i niosą odciągi nóg bramki, składane od nowa (bryły odciągów idą z nimi do przęsła)
void
reassemble_guy_carriers( scene_gantry const &Gantry, std::size_t const Before ) {
    auto const now { ( false == Gantry.removed && gantry_has_guys( Gantry ) ) ? gantry_guy_carrier( Gantry ) : Suspensions.size() };
    if( Before < Suspensions.size() ) { reassemble( Before ); follow_chains( Before ); }
    if( now < Suspensions.size() && now != Before ) { reassemble( now ); follow_chains( now ); }
}

// przęsła bramki wieloprzęsłowej stykające się z przęsłem Index w jego starych (Before) albo obecnych słupach - składane od
// nowa, bo wspólny słup stawia przęsło o najniższym numerze
void
reassemble_gantry_neighbours( std::size_t const Index, catenary::gantry const &Before ) {
    std::set<std::size_t> touched;
    for( int k = 0; k < 2; ++k ) {
        for( auto const other : gantries_at( Before.points[ k ].data(), Index ) ) { touched.insert( other ); }
        if( false == Gantries[ Index ].removed ) {
            for( auto const other : gantries_at( Gantries[ Index ].data.points[ k ].data(), Index ) ) { touched.insert( other ); }
        }
    }
    for( auto const other : touched ) { assemble_gantry( Gantries[ other ] ); }
}
} // namespace

std::size_t
catenary_gantry_add( std::string const &File, catenary::gantry const &Data ) {
    make_file( File );
    scene_gantry gantry;
    gantry.data = Data;
    gantry.data.number = {};
    gantry.file = File;
    Gantries.emplace_back( gantry );
    assemble_gantry( Gantries.back() );
    mark_changed( File );
    return Gantries.size() - 1;
}

bool
catenary_gantry_update( std::size_t const Index, catenary::gantry const &Data ) {
    if( Index >= Gantries.size() ) { return false; }
    auto &gantry { Gantries[ Index ] };
    if( false == gantry.removed && only_number_changed( gantry.data, Data, catenary::write_gantry ) ) {
        gantry.data = Data;
        mark_changed( gantry.file );
        reattach_around( gantry_guy_carrier( gantry ) );
        return true;
    }
    auto const before { gantry.data };
    // odciągi nóg rysuje podwieszenie, które je niesie (przed zmianą i po niej może być inne)
    auto const carrierbefore { gantry_has_guys( gantry ) ? gantry_guy_carrier( gantry ) : Suspensions.size() };
    gantry.data = Data;
    gantry.removed = false;
    assemble_gantry( gantry );
    reassemble_guy_carriers( gantry, carrierbefore );
    mark_changed( gantry.file );
    reassemble_gantry_neighbours( Index, before );
    // kotwienia na jej nogach idą za nimi
    for( auto &anchor : Anchors ) {
        if( anchor.removed || anchor.data.gantry.empty() || ( anchor.data.gantry != Data.name && anchor.data.gantry != before.name ) || anchor_pole_file( anchor ) != gantry.file ) { continue; }
        assemble_anchor( anchor );
        follow_anchor( anchor );
    }
    // wysięgniki na słupach tej bramki: mocowania pod dźwigarem na jej (może zmienionym) poziomie
    if( auto const *catalog { cantilevers() }; catalog != nullptr ) {
        for( std::size_t index = 0; index < Suspensions.size(); ++index ) {
            auto const &data { Suspensions[ index ].data };
            if( Suspensions[ index ].removed || false == data.has_pole ) { continue; }
            if( auto const *pole { catalog->pole( data.pole_type ) }; pole != nullptr && pole->gantry && gantry_at_mast( data.pole_type, data.pole.data() ) == &gantry.data ) { reassemble( index ); }
        }
    }
    return true;
}

void
catenary_gantry_remove( std::size_t const Index ) {
    if( Index >= Gantries.size() || Gantries[ Index ].removed ) { return; }
    auto const carrierbefore { gantry_has_guys( Gantries[ Index ] ) ? gantry_guy_carrier( Gantries[ Index ] ) : Suspensions.size() };
    Gantries[ Index ].removed = true;
    assemble_gantry( Gantries[ Index ] );
    reassemble_guy_carriers( Gantries[ Index ], carrierbefore );
    mark_changed( Gantries[ Index ].file );
    // wspólny słup, który stawiało to przęsło, stawia teraz sąsiednie
    reassemble_gantry_neighbours( Index, Gantries[ Index ].data );
}

std::string
catenary_scene_new_gantry_name( std::string const &File ) {
    auto stem { File };
    if( auto const slash { stem.find_last_of( "/\\" ) }; slash != std::string::npos ) { stem.erase( 0, slash + 1 ); }
    if( auto const dot { stem.rfind( '.' ) }; dot != std::string::npos ) { stem.erase( dot ); }
    // małymi literami: nazwy wpisów node w scenerii parser czyta małymi literami
    std::ranges::transform( stem, stem.begin(), []( unsigned char const C ) { return static_cast<char>( std::tolower( C ) ); } );
    for( int number = 1; ; ++number ) {
        auto const name { std::format( "{}_b{}", stem, number ) };
        if( std::ranges::none_of( Gantries, [ & ]( scene_gantry const &Gantry ) { return Gantry.data.name == name; } ) ) { return name; }
    }
}

// ---- kotwienia ---------------------------------------------------------------------------------------------------------

namespace {

// przęsła łańcucha z kotwieniem idą za nim: przęsło do kotwienia (położenie końców), a pozostałe przez naciąg
// (brakujące ciężary zmieniają zwis wszystkich przęseł do kotwienia środkowego)
// Whole: wszystkie przęsła łańcucha; inaczej tylko przęsło do tego kotwienia (zmienione położenie / wysokości, naciąg ten sam).
// Przeciąganie wysokości suwakiem przebudowywało co klatkę cały łańcuch (solver wieszaków, linki Y w każdym przęśle) - spadek
// klatek tylko w trakcie przesuwania (Jan 2026-11-04)
// wszystkie przęsła łańcucha za kotwieniem
void
follow_anchor_whole( scene_chain &Chain ) {
    // łańcuch z kotwieniem środkowym: inny naciąg (brakujące ciężary) przesuwa wysięgniki - składane od nowa
    if( false == Chain.data.middle.empty() && loading().initialized ) {
        for( auto const &name : Chain.data.suspensions ) {
            if( auto const index { suspension_named( Chain.file, name ) }; index < Suspensions.size() ) { reassemble( index ); }
        }
    }
    for( std::size_t span = 0; span < Chain.spans.size(); ++span ) { rebuild_span( Chain, span ); }
}

void
follow_anchor( scene_anchor const &Anchor, bool const Whole ) {
    for( auto &chain : Chains ) {
        if( chain.removed || chain.file != Anchor.file || Anchor.data.name.empty() ) { continue; }
        bool start { false };
        if( false == anchors_chain( chain.data, Anchor.data.name, &start ) ) { continue; }
        if( Whole ) {
            follow_anchor_whole( chain );
            continue;
        }
        if( chain.spans.empty() ) { continue; }
        auto const span { start ? std::size_t { 0 } : chain.spans.size() - 1 };
        rebuild_span( chain, span );   // bryły kotwienia środkowego w tym przęśle (gdyby było) dokłada z zapamiętanych
        // przewody zakotwione osobno: lina może kończyć się już w przęśle przed nim (messenger_ends_early), także przed tą zmianą
        if( chain.spans.size() > 1 && false == ( start ? chain.data.anchor_start_contact : chain.data.anchor_end_contact ).empty() ) {
            rebuild_span( chain, start ? 1 : chain.spans.size() - 2 );
        }
    }
}

// czy po złożeniu kotwienie daje przęsłom inny naciąg niż przedtem (span_tension bierze result.tension / nominal_tension,
// solved i grounded) albo inny zasięg (distance)
bool
anchor_tension_changed( scene_anchor const &Before, scene_anchor const &After ) {
    if( Before.solved != After.solved || Before.data.name != After.data.name || Before.data.distance != After.data.distance ) { return true; }
    if( false == After.solved ) { return false; }
    auto const &a { Before.result };
    auto const &b { After.result };
    return a.grounded != b.grounded || std::abs( a.tension - b.tension ) > 1e-6 || std::abs( a.nominal_tension - b.nominal_tension ) > 1e-6;
}

// wysięgnik od temperatury: obrót na miejscu, a gdy się nie da (odciąg wielotorowy idzie od niego dalej, złożony inaczej) - od nowa
void
temperature_turn( std::size_t const Index ) {
    auto &suspension { Suspensions[ Index ] };
    if( pulled_further( suspension ) || false == turn_suspension( suspension ) ) { reassemble( Index ); }
}

// nowa temperatura łańcucha: kotwienia, a wysięgniki po jednym od następnego kawałka; false - ta sama co przedtem
bool
temperature_chain_begin( scene_chain &Chain ) {
    if( std::abs( Chain.swing_temperature - Global.AirTemperature ) < 0.5 ) { return false; }
    Chain.swing_temperature = Global.AirTemperature;
    // kotwienia najpierw: ich skrócenie (brakujące ciężary) przesuwa wysięgniki
    for( auto const *name : { &Chain.data.anchor_start, &Chain.data.anchor_end, &Chain.data.anchor_start_contact, &Chain.data.anchor_end_contact } ) {
        if( auto *anchor { anchor_named( Chain.file, *name ) }; anchor != nullptr ) { assemble_anchor( *anchor ); }
    }
    // wysięgniki po jednym na kawałek (Jan 2026-12-06: dalej przycinało - obrót wszystkich wysięgników łańcucha w jednej klatce)
    Chain.temperature_step = 4;
    Chain.temperature_span = 0;
    return true;
}

// następny wysięgnik łańcucha, a po ostatnim liny w miejscu odciągów
void
temperature_chain_cantilever( scene_chain &Chain ) {
    if( Chain.temperature_span < Chain.data.suspensions.size() ) {
        if( auto const index { suspension_named( Chain.file, Chain.data.suspensions[ Chain.temperature_span++ ] ) }; index < Suspensions.size() ) { temperature_turn( index ); }
        return;
    }
    if( loading().initialized ) { for( auto const index : pulloff_ropes( Chain ) ) { reassemble( index ); } }
    // przęsła nie ma kiedy wczytać w miejscu (przed powiązaniem scenerii) albo ich liczba inna - całość jak dotąd
    if( false == loading().initialized || Chain.spans.size() + 1 != chain_points( Chain ) ) {
        rebuild_chain( Chain );
        Chain.temperature_step = 0;
        return;
    }
    Chain.temperature_step = 1;
    Chain.temperature_span = 0;
}

// łańcuch z kotwieniem środkowym za temperaturą: wysięgniki obracają się, przęsła i kotwienia idą za nimi; false - nie było czego robić
// łańcuch za temperaturą, jeden kawałek: wysięgniki obrócone i kotwienia (pierwszy), potem po jednym przęśle wczytanym od nowa w miejscu,
// kotwienie środkowe, po jednym przęśle części przy nim. false - nie było czego robić
bool
temperature_chain_step( scene_chain &Chain ) {
    if( Chain.removed || Chain.data.middle.empty() ) { Chain.temperature_step = 0; return false; }
    if( Chain.temperature_step == 0 ) { return temperature_chain_begin( Chain ); }
    if( Chain.temperature_step == 4 ) {
        temperature_chain_cantilever( Chain );
        return true;
    }
    if( Chain.temperature_step == 1 ) {
        if( Chain.temperature_span < Chain.spans.size() ) { make_span( Chain, Chain.temperature_span++ ); return true; }
        Chain.temperature_step = 2;
    }
    if( Chain.temperature_step == 2 ) {
        assemble_middle( Chain );
        Chain.temperature_step = 3;
        Chain.temperature_span = 0;
        return true;
    }
    if( Chain.temperature_span < Chain.spans.size() ) { span_extras( Chain, Chain.temperature_span++ ); return true; }
    Chain.temperature_step = 0;
    for( auto const &item : Disconnectors ) {
        if( false == item.removed && item.file == Chain.file && item.data.to_chain == Chain.data.name && item.data.from_chain != Chain.data.name ) { refresh_disconnector( item ); }
    }
    return true;
}

// cały łańcuch za temperaturą naraz
bool
temperature_chain( scene_chain &Chain ) {
    if( false == temperature_chain_step( Chain ) ) { return false; }
    while( Chain.temperature_step != 0 ) { temperature_chain_step( Chain ); }
    return true;
}

// kotwienie za temperaturą (ciężary w górę / w dół); false - nie było czego robić
bool
temperature_anchor( scene_anchor &Anchor ) {
    if( Anchor.removed || std::abs( Anchor.temperature - Global.AirTemperature ) < 0.5 ) { return false; }
    assemble_anchor( Anchor );
    // also when it couldn't be put together (its pole isn't there): otherwise it would be tried again and again in every frame
    Anchor.temperature = Global.AirTemperature;
    follow_anchor( Anchor );
    return true;
}

// przeliczanie temperatury po kawałku (catenary_scene_frame)
double constexpr kTemperatureBudget { 0.002 };  // s na klatkę (zawsze co najmniej jedno)
double constexpr kTemperatureRange { 2000.0 };  // m od kamery; dalej czeka
int constexpr kTemperatureRescan { 500 };       // ms - co ile szukać, gdy nic w zasięgu
// następne szukanie, gdy nic w zasięgu
std::chrono::steady_clock::time_point &
temperature_scan() {
    static std::chrono::steady_clock::time_point next {};
    return next;
}

// najbliższy kamery łańcuch albo kotwienie czekające na nową temperaturę (distance - nieskończoność, gdy nic)
struct temperature_item {
    scene_chain *chain { nullptr };
    scene_anchor *anchor { nullptr };
    double distance { std::numeric_limits<double>::infinity() };
};

temperature_item
temperature_nearest( glm::dvec3 const &Camera ) {
    temperature_item nearest;
    for( auto &chain : Chains ) {
        if( chain.removed || chain.data.middle.empty() ) { continue; }
        // zaczęty łańcuch kończony przed innymi
        if( chain.temperature_step != 0 ) { return { &chain, nullptr, 0.0 }; }
        if( std::abs( chain.swing_temperature - Global.AirTemperature ) < 0.5 ) { continue; }
        // odległość do najbliższego końca przęsła; łańcuch bez przęseł - od razu
        auto distance { chain.spans.empty() ? 0.0 : std::numeric_limits<double>::infinity() };
        for( auto const *span : chain.spans ) {
            if( span == nullptr ) { continue; }
            distance = std::min( { distance, glm::length( glm::dvec3 { span->SceneryPoint( 0 ) } - Camera ), glm::length( glm::dvec3 { span->SceneryPoint( 1 ) } - Camera ) } );
        }
        if( distance == std::numeric_limits<double>::infinity() ) { distance = 0.0; }
        if( distance < nearest.distance ) { nearest = { &chain, nullptr, distance }; }
    }
    for( auto &anchor : Anchors ) {
        if( anchor.removed || std::abs( anchor.temperature - Global.AirTemperature ) < 0.5 ) { continue; }
        auto const distance { glm::length( glm::dvec3 { anchor.messenger[ 0 ], anchor.messenger[ 1 ], anchor.messenger[ 2 ] } - Camera ) };
        if( distance < nearest.distance ) { nearest = { nullptr, &anchor, distance }; }
    }
    return nearest;
}

} // namespace

std::size_t
catenary_anchor_size() {
    return Anchors.size();
}

catenary::anchor const *
catenary_anchor_get( std::size_t const Index ) {
    if( Index >= Anchors.size() || Anchors[ Index ].removed ) { return nullptr; }
    return &Anchors[ Index ].data;
}

catenary_anchor_pole
catenary_anchor_pole_state( std::size_t const Index ) {
    using enum catenary_anchor_pole;
    if( Index >= Anchors.size() || Anchors[ Index ].removed ) { return ok; }
    auto const &anchor { Anchors[ Index ] };
    auto const &data { anchor.data };
    if( data.on.empty() && data.gantry.empty() ) { return ok; }
    auto const polefile { anchor_pole_file( anchor ) };
    if( false == data.file.empty() && false == file_loaded( polefile ) ) { return no_file; }
    if( false == data.on.empty() ) {
        auto const index { suspension_named( polefile, data.on ) };
        return index < Suspensions.size() && Suspensions[ index ].data.has_pole ? ok : missing;
    }
    auto const found { std::ranges::any_of( Gantries, [ & ]( scene_gantry const &Gantry ) {
        return false == Gantry.removed && Gantry.file == polefile && Gantry.data.name == data.gantry && false == Gantry.data.masts[ data.mast ].empty(); } ) };
    return found ? ok : missing;
}

std::string
catenary_anchor_file( std::size_t const Index ) {
    return ( Index < Anchors.size() ? Anchors[ Index ].file : std::string() );
}

std::string
catenary_anchor_pole_file( catenary::anchor const &Data, std::string const &File ) {
    return anchor_pole_file( Data.file, File );
}

std::size_t
catenary_anchor_parts( std::size_t const Index ) {
    return ( Index < Anchors.size() ? Anchors[ Index ].parts.size() : 0 );
}

catenary::tensioner_result const *
catenary_anchor_result( std::size_t const Index ) {
    if( Index >= Anchors.size() || Anchors[ Index ].removed ) { return nullptr; }
    return &Anchors[ Index ].result;
}

std::vector<catenary_anchor_card>
catenary_anchor_devices( std::string_view Only ) {
    std::vector<catenary_anchor_card> result;
    // urządzenia kotwienia środkowego (lina kotwienia środkowego) nie są kotwieniem końca łańcucha
    static std::set<std::string, std::less<>> const middle { "0406", "0406-2", "0408", "0408-2", "0418", "0418-2" };
    if( auto const *devices { tensioners() }; devices != nullptr ) {
        for( auto const &device : devices->devices() ) {
            if( device.split.only != Only || middle.contains( device.name ) ) { continue; }
            // odmiany dla typów sieci (-10, -32, ...) dobiera się samo; połówki rozdzielonego (-m, -c) i nazwane - na liście
            auto const dash { device.name.find( '-' ) };
            auto const half { dash != std::string::npos && ( device.name.substr( dash ) == "-m" || device.name.substr( dash ) == "-c" ) };
            if( dash == std::string::npos || false == device.title.empty() || ( false == Only.empty() && half ) ) {
                result.emplace_back( device.name, device.fixed, false == device.series.pulley.empty() || device.split.joined, device.split.joined, device.title );
            }
        }
    }
    return result;
}

std::vector<std::string>
catenary_scene_insulator_sets() {
    std::vector<std::string> sets;
    auto const *catalog { cantilevers() };
    if( catalog == nullptr ) { return sets; }
    std::map<std::string, std::set<std::string, std::less<>>, std::less<>> families;  // końcówka -> rodziny (NNNN), które ją mają
    for( auto const &[ name, part ] : catalog->parts() ) {
        if( part.kind != "insulator" ) { continue; }
        auto const dash { name.find( '-' ) };
        if( dash == std::string::npos || dash + 1 >= name.size() ) { continue; }
        families[ name.substr( dash + 1 ) ].insert( name.substr( 0, dash ) );
    }
    for( auto const &[ suffix, members ] : families ) {
        if( suffix != "01" && members.size() >= 2 ) { sets.push_back( suffix ); }
    }
    return sets;
}

catenary::tensioner_catalog const *
catenary_scene_tensioners() {
    return tensioners();
}

bool
catenary_anchor_shape( std::size_t const Index, catenary_anchor_outline &Shape ) {
    if( Index >= Anchors.size() || Anchors[ Index ].removed || false == Anchors[ Index ].solved ) { return false; }
    for( int k = 0; k < 4; ++k ) { std::ranges::copy( Anchors[ Index ].shape[ k ], Shape[ k ].begin() ); }
    return true;
}

int
catenary_anchor_chain( std::size_t const Index, bool &Start ) {
    if( Index >= Anchors.size() || Anchors[ Index ].removed ) { return -1; }
    auto const &anchor { Anchors[ Index ] };
    for( std::size_t k = 0; k < Chains.size(); ++k ) {
        auto const &chain { Chains[ k ] };
        if( chain.removed || chain.file != anchor.file || anchor.data.name.empty() ) { continue; }
        if( anchors_chain( chain.data, anchor.data.name, &Start ) ) { return static_cast<int>( k ); }
    }
    return -1;
}

std::size_t
catenary_anchor_add( std::string const &File, catenary::anchor const &Data ) {
    if( file_named( File ) == nullptr ) {
        scene_file created;
        created.name = File;
        created.created = true;
        known_files().list.emplace_back( created );
    }
    scene_anchor anchor;
    anchor.data = Data;
    anchor.data.number = {};
    anchor.file = File;
    Anchors.emplace_back( anchor );
    assemble_anchor( Anchors.back() );
    follow_anchor( Anchors.back() );
    mark_changed( File );
    return Anchors.size() - 1;
}

bool
catenary_anchor_update( std::size_t const Index, catenary::anchor const &Data ) {
    if( Index >= Anchors.size() ) { return false; }
    auto &anchor { Anchors[ Index ] };
    if( false == anchor.removed && only_number_changed( anchor.data, Data, catenary::write_anchor ) ) {
        anchor.data = Data;
        mark_changed( anchor.file );
        return true;
    }
    scene_anchor before;
    before.data = anchor.data;
    before.solved = anchor.solved && false == anchor.removed;
    before.result.grounded = anchor.result.grounded;
    before.result.tension = anchor.result.tension;
    before.result.nominal_tension = anchor.result.nominal_tension;
    auto const wasremoved { anchor.removed };
    anchor.data = Data;
    anchor.removed = false;
    assemble_anchor( anchor );
    // słup dzielony z innym kotwieniem: model stawia wcześniejsze z nich, w starym i w nowym punkcie
    if( anchor_own_pole( before.data ) ) { reassemble_anchor_poles_at( before.data.pole.data(), Index ); }
    if( anchor_own_pole( anchor.data ) ) { reassemble_anchor_poles_at( anchor.data.pole.data(), Index ); }
    follow_anchor( anchor, wasremoved || anchor_tension_changed( before, anchor ) );
    mark_changed( anchor.file );
    return true;
}

void
catenary_anchor_remove( std::size_t const Index ) {
    if( Index >= Anchors.size() || Anchors[ Index ].removed ) { return; }
    auto &anchor { Anchors[ Index ] };
    anchor.removed = true;
    assemble_anchor( anchor );
    anchor.solved = false;
    if( anchor_own_pole( anchor.data ) ) { reassemble_anchor_poles_at( anchor.data.pole.data(), Index ); }
    follow_anchor( anchor );    // przęsło do usuniętego kotwienia znika (łańcuch kończy się na ostatnim podwieszeniu)
    mark_changed( anchor.file );
}

std::string
catenary_scene_new_anchor_name( std::string_view File ) {
    for( int number = 1; ; ++number ) {
        auto const name { std::format( "k{}", number ) };
        auto used { false };
        for( auto const &anchor : Anchors ) { if( false == anchor.removed && anchor.file == File && anchor.data.name == name ) { used = true; break; } }
        if( false == used ) { return name; }
    }
}

std::size_t
catenary_chain_connectors( std::size_t const Index ) {
    if( Index >= Chains.size() ) { return 0; }
    std::vector<catenary::solid_vertex> solid;
    for( std::size_t span = 0; span < Chains[ Index ].spans.size(); ++span ) { overlap_connector( Chains[ Index ], span, solid ); }
    return solid.size() / 3;
}

// ---- kołysanie luźnych wysięgników rozebranej sieci na wietrze (użytkownik 2026-11-23) ----------------------------------------
// tylko najbliższe kamery (najwyżej 2, do 100 m), dopiero od silniejszego wiatru (wysięgnik waży ok. 100 kg - letni wietrzyk go nie
// ruszy): od 8 m/s narasta, pełne wychylenie ±10° przy 16 m/s; przy zmianie kierunku ruchu skrzypi zawias
namespace {
double constexpr kSwayRange { 100.0 };
double constexpr kSwayCalm { 8.0 };
double constexpr kSwayFull { 16.0 };
double constexpr kSwayAmplitude { 10.0 };

// części wysięgnika w położeniu obróconym o Angle [stopnie] wokół zawiasu
void
place_loose( scene_suspension const &Suspension, double const Angle ) {
    auto const radians { Angle * std::numbers::pi / 180.0 };
    auto const c { std::cos( radians ) };
    auto const s { std::sin( radians ) };
    auto const hx { Suspension.loose_hinge[ 0 ] };
    auto const hy { Suspension.loose_hinge[ 1 ] };
    for( auto const &loose : Suspension.loose_parts ) {
        auto placement { loose.placement };
        auto const dx { placement.position[ 0 ] - hx };
        auto const dy { placement.position[ 1 ] - hy };
        placement.position[ 0 ] = hx + c * dx - s * dy;
        placement.position[ 1 ] = hy + s * dx + c * dy;
        auto const &r { loose.placement.rotation };
        for( int column = 0; column < 3; ++column ) {
            placement.rotation[ 0 + column ] = c * r[ 0 + column ] - s * r[ 3 + column ];
            placement.rotation[ 3 + column ] = s * r[ 0 + column ] + c * r[ 3 + column ];
        }
        auto const part { catenary::cantilever_to_scene( placement, Suspension.loose_heading ) };
        auto const &wire { Suspension.loose_wire };
        catenary_part_place( loose.model, glm::dvec3 { wire.x + part.offset[ 0 ], wire.y + part.offset[ 1 ], wire.z + part.offset[ 2 ] },
                             glm::dvec3 { part.angles[ 0 ], part.angles[ 1 ], part.angles[ 2 ] } );
    }
}

// wysięgniki do kołysania: najbliższe kamery w zasięgu
std::array<std::size_t, kSwayCount>
sway_nearest( glm::dvec3 const &Camera ) {
    std::array<std::size_t, kSwayCount> chosen;
    chosen.fill( static_cast<std::size_t>( -1 ) );
    std::array<double, kSwayCount> distances;
    distances.fill( kSwayRange );
    for( std::size_t index = 0; index < Suspensions.size(); ++index ) {
        auto const &suspension { Suspensions[ index ] };
        if( suspension.removed || suspension.loose_parts.empty() ) { continue; }
        auto distance { glm::length( suspension.loose_wire - Camera ) };
        if( distance >= distances.back() ) { continue; }
        auto candidate { index };
        for( std::size_t slot = 0; slot < kSwayCount; ++slot ) {
            if( distance < distances[ slot ] ) {
                std::swap( distance, distances[ slot ] );
                std::swap( candidate, chosen[ slot ] );
            }
        }
    }
    return chosen;
}
} // namespace

std::size_t
catenary_scene_sway( double const Dt, glm::dvec3 const &Camera, glm::dvec3 const &Wind ) {
    world_geometry::PlacementResume const placed { loading().placement };
    loose_sway().time += Dt;
    auto const speed { std::hypot( Wind.x, Wind.z ) };
    auto const strength { std::clamp( ( speed - kSwayCalm ) / ( kSwayFull - kSwayCalm ), 0.0, 1.0 ) };
    // przejście wszystkich podwieszeń dużej scenerii w każdym kroku trwa, a luźne są rzadko: czy jakieś są, liczone co sekundę
    loose_sway().searchdue -= Dt;
    if( loose_sway().searchdue <= 0.0 ) {
        loose_sway().searchdue = 1.0;
        loose_sway().loose = static_cast<std::size_t>( std::ranges::count_if( Suspensions, []( scene_suspension const &Suspension ) {
            return false == Suspension.removed && false == Suspension.loose_parts.empty(); } ) );
    }
    if( loose_sway().loose == 0 && std::ranges::all_of( loose_sway().slots, []( std::size_t const Slot ) { return Slot == static_cast<std::size_t>( -1 ); } ) ) { return 0; }
    auto const chosen { sway_nearest( sceneryOf( Camera ) ) };
    // te, które przestały się kołysać (poza zasięgiem): z powrotem w spoczynku
    for( auto const index : loose_sway().slots ) {
        if( index >= Suspensions.size() || std::ranges::find( chosen, index ) != chosen.end() ) { continue; }
        auto &suspension { Suspensions[ index ] };
        if( suspension.swaying ) { place_loose( suspension, suspension.loose_angle ); }
        suspension.swaying = false;
        suspension.sway = 0.0;
        suspension.sway_strength = 0.0;
    }
    loose_sway().slots = chosen;
    std::size_t moving { 0 };
    for( std::size_t slot = 0; slot < kSwayCount; ++slot ) {
        auto const index { chosen[ slot ] };
        if( index >= Suspensions.size() ) { continue; }
        auto &suspension { Suspensions[ index ] };
        // siła za wiatrem łagodnie (kilka sekund), żeby podmuch nie szarpał
        suspension.sway_strength += ( strength - suspension.sway_strength ) * std::min( 1.0, Dt * 0.5 );
        if( suspension.sway_strength < 1e-3 && false == suspension.swaying ) { continue; }
        auto const &name { suspension.data.name };
        auto const omega { 0.6 + 0.4 * dismantle_random( name, 4 ) };
        auto const phase { dismantle_random( name, 5 ) * 2.0 * std::numbers::pi };
        auto const sway { suspension.sway_strength * kSwayAmplitude * ( 0.75 * std::sin( omega * loose_sway().time + phase ) + 0.25 * std::sin( 2.7 * omega * loose_sway().time + 2.0 * phase ) ) };
        // zmiana kierunku ruchu przy wyraźnym wychyleniu: skrzypnięcie zawiasu
        auto const before { suspension.sway };
        if( suspension.swaying && std::abs( sway ) > 2.0 && ( sway - before ) * ( before - suspension.sway_previous ) < 0.0 ) {
            auto const &wire { suspension.loose_wire };
            catenary_part_creak( static_cast<int>( slot ), glm::dvec3 { wire.x, wire.y, wire.z }, static_cast<float>( suspension.sway_strength ) );
        }
        suspension.sway_previous = before;
        suspension.sway = sway;
        suspension.swaying = suspension.sway_strength >= 1e-3;
        place_loose( suspension, suspension.loose_angle + ( suspension.swaying ? sway : 0.0 ) );
        if( suspension.swaying ) { ++moving; }
    }
    return moving;
}

std::size_t
catenary_disconnector_solid_size( std::size_t const Index ) {
    if( Index >= Disconnectors.size() ) { return 0; }
    std::vector<catenary::solid_vertex> solid;
    disconnector_solid( Disconnectors[ Index ], solid, solid );
    return solid.size() / 3;
}

int
catenary_scene_dismantled( std::size_t const Index ) {
    return ( Index < Suspensions.size() && false == Suspensions[ Index ].removed ? suspension_dismantled( Suspensions[ Index ] ) : 0 );
}

std::string
catenary_scene_fitting_skin() {
    return fitting_default();
}

std::size_t
catenary_scene_pole_owner( std::size_t const Index ) {
    auto const group { pole_group( Index ) };
    return group.empty() ? Index : group.front();
}

std::vector<glm::dvec3>
catenary_guy_ends( bool const Anchor, std::size_t const Index ) {
    if( Anchor ) { return Index < Anchors.size() ? Anchors[ Index ].guy_ends : std::vector<glm::dvec3>(); }
    return Index < Suspensions.size() ? Suspensions[ Index ].guy_ends : std::vector<glm::dvec3>();
}

std::size_t
catenary_chain_span_solids( std::size_t const Index ) {
    if( Index >= Chains.size() ) { return 0; }
    std::size_t triangles { 0 };
    for( auto const &rope : Chains[ Index ].span_rope ) { triangles += rope.size() / 3; }
    for( auto const &aged : Chains[ Index ].span_rope_aged ) { for( auto const &rope : aged ) { triangles += rope.size() / 3; } }
    for( auto const &copper : Chains[ Index ].span_copper ) { triangles += copper.size() / 3; }
    for( auto const &buckets : Chains[ Index ].span_alu ) {
        for( auto const &alu : buckets ) { triangles += alu.size() / 3; }
    }
    return triangles;
}

std::size_t
catenary_chain_connections( std::size_t const Index ) {
    if( Index >= Chains.size() ) { return 0; }
    std::vector<catenary::solid_vertex> solid;
    for( std::size_t span = 0; span < Chains[ Index ].spans.size(); ++span ) { chain_connections( Chains[ Index ], span, solid ); }
    return solid.size() / 3;
}

double
catenary_scene_swing( std::size_t const Index ) {
    return ( Index < Suspensions.size() ? Suspensions[ Index ].swing : 0.0 );
}

void
catenary_scene_temperature() {
    world_geometry::PlacementResume const placed { loading().placement };
    // wszystko od razu (testy, wczytanie); w grze i w edytorze catenary_scene_temperature_later + catenary_scene_frame
    for( auto &chain : Chains ) { temperature_chain( chain ); }
    for( auto &anchor : Anchors ) { temperature_anchor( anchor ); }
}

void
catenary_scene_temperature_later() {
    temperature_scan() = {};
}

namespace {

double constexpr kRaiseBudget { 0.008 };    // s a frame for what was raised (one piece at least)

// what waits to be put up again after a raise, in the order it goes: a piece may add to the later stages
struct raise_work {
    enum stage : std::size_t { gantries, suspensions, anchors, chains, spans, middles, earthings, extras, cords, links, stages };
    using piece = std::pair<std::size_t, std::size_t>;    // an element, or a chain and its span
    std::array<std::set<piece>, stages> waiting;

    void add( stage const Stage, std::size_t const Index, std::size_t const Span = 0 ) { waiting[ Stage ].emplace( Index, Span ); }
    bool empty() const { return std::ranges::all_of( waiting, []( auto const &Pieces ) { return Pieces.empty(); } ); }
    void clear() { for( auto &pieces : waiting ) { pieces.clear(); } }
};

raise_work &
raising() {
    static raise_work work;
    return work;
}

void
forget_raised() {
    raising().clear();
}

void
raise_points( std::initializer_list<std::array<double, 3> *> const Points, double const By ) {
    for( auto *point : Points ) { ( *point )[ 1 ] += By; }
}

void
raise_data( catenary_raise const &Raise ) {
    using enum catenary_raise::element;
    switch( Raise.kind ) {
        case suspension: {
            if( Raise.index >= Suspensions.size() || Suspensions[ Raise.index ].removed ) { return; }
            auto &item { Suspensions[ Raise.index ] };
            raise_points( { &item.data.at, &item.data.attach, &item.data.rope, &item.data.pole, &item.data.spread }, Raise.by );
            mark_changed( item.file );
            break;
        }
        case gantry: {
            if( Raise.index >= Gantries.size() || Gantries[ Raise.index ].removed ) { return; }
            auto &item { Gantries[ Raise.index ] };
            raise_points( { &item.data.points[ 0 ], &item.data.points[ 1 ] }, Raise.by );
            mark_changed( item.file );
            break;
        }
        case anchor: {
            if( Raise.index >= Anchors.size() || Anchors[ Raise.index ].removed ) { return; }
            auto &item { Anchors[ Raise.index ] };
            raise_points( { &item.data.pole, &item.data.toward }, Raise.by );
            mark_changed( item.file );
            break;
        }
    }
}

// the elements raised, by their files and names
struct raised_names {
    std::set<std::pair<std::string, std::string>, std::less<>> suspensions;
    std::set<std::pair<std::string, std::string>, std::less<>> gantries;
    std::set<std::pair<std::string, std::string>, std::less<>> anchors;
};

// a cantilever is put up with the others of its pole: the first of them stands for them all
void
raise_suspension_waits( raise_work &Work, std::size_t const Index ) {
    if( Index >= Suspensions.size() || Suspensions[ Index ].removed ) { return; }
    auto const group { pole_group( Index ) };
    Work.add( raise_work::suspensions, group.empty() ? Index : group.front() );
}

// the anchorings on the poles and the gantries raised go with them
void
raise_anchors_wait( raise_work &Work, raised_names &Raised ) {
    for( std::size_t index = 0; index < Anchors.size(); ++index ) {
        auto const &anchor { Anchors[ index ] };
        if( anchor.removed ) { continue; }
        auto const file { anchor_pole_file( anchor ) };
        if( ( false == anchor.data.on.empty() && Raised.suspensions.contains( { file, anchor.data.on } ) )
            || ( false == anchor.data.gantry.empty() && Raised.gantries.contains( { file, anchor.data.gantry } ) ) ) {
            Work.add( raise_work::anchors, index );
            Raised.anchors.emplace( anchor.file, anchor.data.name );
        }
    }
}

// the spans of the chain on both sides of the point Position of its list, as far as the pole next to it, and the cords fitted to them
void
raise_spans_wait( raise_work &Work, std::size_t const Index, std::size_t const Position ) {
    auto const &chain { Chains[ Index ] };
    auto first { last_on_pole( chain, Position, -1 ) };
    auto last { last_on_pole( chain, Position, 1 ) };
    if( first > 0 ) { first = last_on_pole( chain, first - 1, -1 ); }
    if( last + 1 < chain.data.suspensions.size() ) { last = last_on_pole( chain, last + 1, 1 ); }
    auto const offset { chain.data.anchor_start.empty() ? 0u : 1u };
    for( auto span { first + offset > 0 ? first + offset - 1 : 0 }; span <= last + offset; ++span ) { Work.add( raise_work::spans, Index, span ); }
    for( auto position { first }; position <= last; ++position ) { Work.add( raise_work::cords, suspension_named( chain.file, chain.data.suspensions[ position ] ) ); }
}

void
raise_chain_waits( raise_work &Work, std::size_t const Index, raised_names const &Raised ) {
    auto const &chain { Chains[ Index ] };
    if( chain.removed || chain.data.suspensions.empty() ) { return; }
    auto const &data { chain.data };
    auto const raised = [ &Raised, &chain ]( std::string const &Name ) { return Raised.suspensions.contains( { chain.file, Name } ); };
    auto touched { false };
    for( std::size_t position = 0; position < data.suspensions.size(); ++position ) {
        auto const &name { data.suspensions[ position ] };
        auto const &holder { catenary::messenger_holder( data, name ) };
        if( false == raised( name ) && false == raised( holder ) ) { continue; }
        // held by another cantilever: its cords go to the messenger there
        if( holder != name ) { raise_suspension_waits( Work, suspension_named( chain.file, name ) ); }
        raise_spans_wait( Work, Index, position );
        touched = true;
    }
    for( auto const *name : { &data.anchor_start, &data.anchor_start_contact, &data.anchor_end, &data.anchor_end_contact } ) {
        if( name->empty() || false == Raised.anchors.contains( { chain.file, *name } ) ) { continue; }
        raise_spans_wait( Work, Index, name == &data.anchor_start || name == &data.anchor_start_contact ? 0 : data.suspensions.size() - 1 );
        touched = true;
    }
    if( touched ) { Work.add( raise_work::chains, Index ); }
}

void
raise_earthings_wait( raise_work &Work, raised_names const &Raised ) {
    for( std::size_t index = 0; index < Earthings.size(); ++index ) {
        auto const &earthing { Earthings[ index ] };
        if( earthing.removed ) { continue; }
        auto const raised = [ &earthing, &Raised ]( std::string const &Name ) { return Raised.suspensions.contains( { earthing.file, Name } ); };
        auto const standing = [ &raised ]( std::size_t const Pole ) { return Pole < Suspensions.size() && raised( Suspensions[ Pole ].data.name ); };
        if( std::ranges::none_of( earthing.data.poles, raised ) && std::ranges::none_of( earthing_poles( earthing ), standing ) ) { continue; }
        Work.add( raise_work::earthings, index );
        for( auto const &[ piece, owner ] : earthing.loose ) { Work.add( raise_work::extras, owner.first, owner.second ); }
    }
}

// the chain ready for its spans: the anchorings at its ends aim at the wires where they are now, the messenger over the pull-offs hangs anew
void
raise_chain( raise_work &Work, std::size_t const Index ) {
    auto &chain { Chains[ Index ] };
    if( chain.removed ) { return; }
    if( chain.spans.size() + 1 != chain_points( chain ) ) {
        rebuild_chain( chain );
        return;
    }
    for( auto const *name : { &chain.data.anchor_start, &chain.data.anchor_end, &chain.data.anchor_start_contact, &chain.data.anchor_end_contact } ) { assemble_named_anchor( chain, *name ); }
    for( auto const index : pulloff_ropes( chain ) ) {
        reassemble( index );
        if( auto const found { std::ranges::find( chain.data.suspensions, Suspensions[ index ].data.name ) }; found != chain.data.suspensions.end() ) {
            raise_spans_wait( Work, Index, static_cast<std::size_t>( found - chain.data.suspensions.begin() ) );
        }
    }
    if( false == chain.data.middle.empty() ) { Work.add( raise_work::middles, Index ); }
    Work.add( raise_work::links, Index );
}

void
raise_middle( raise_work &Work, scene_chain &Chain, std::size_t const Index ) {
    if( Chain.removed ) { return; }
    assemble_middle( Chain );
    if( Chain.middle_span == static_cast<std::size_t>( -1 ) ) { return; }
    for( auto const span : { Chain.middle_span, Chain.middle_span + 1 } ) { Work.add( raise_work::extras, Index, span ); }
}

void
raise_piece( raise_work &Work, raise_work::stage const Stage, raise_work::piece const &Piece ) {
    auto const [ index, span ] { Piece };
    using enum raise_work::stage;
    switch( Stage ) {
        case gantries: { if( false == Gantries[ index ].removed ) { assemble_gantry( Gantries[ index ] ); } break; }
        case suspensions: { reassemble( index ); break; }
        case anchors: { if( false == Anchors[ index ].removed ) { assemble_anchor( Anchors[ index ] ); } break; }
        case chains: { raise_chain( Work, index ); break; }
        case spans: {
            if( Chains[ index ].removed ) { break; }
            make_span( Chains[ index ], span );
            Work.add( extras, index, span );
            break;
        }
        case middles: { raise_middle( Work, Chains[ index ], index ); break; }
        case earthings: { if( false == Earthings[ index ].removed ) { assemble_earthing( Earthings[ index ] ); } break; }
        case extras: { if( false == Chains[ index ].removed ) { span_extras( Chains[ index ], span ); } break; }
        case cords: {
            if( index >= Suspensions.size() || Suspensions[ index ].removed || false == Suspensions[ index ].cords_on_span ) { break; }
            reassemble( index );
            reattach_around( index );
            break;
        }
        case links: { if( false == Chains[ index ].removed ) { follow_connections( Chains[ index ] ); } break; }
        default: { break; }
    }
}

// what was raised put up again for as long as the budget lasts
std::size_t
raise_frame() {
    auto &work { raising() };
    if( work.empty() ) { return 0; }
    auto const start { std::chrono::steady_clock::now() };
    pole_grid_scope const poles;
    std::size_t done { 0 };
    for( std::size_t stage = 0; stage < raise_work::stages; ++stage ) {
        auto &pieces { work.waiting[ stage ] };
        while( false == pieces.empty() ) {
            if( done > 0 && seconds_since( start ) > kRaiseBudget ) { return done; }
            auto const piece { *pieces.begin() };
            pieces.erase( pieces.begin() );
            raise_piece( work, static_cast<raise_work::stage>( stage ), piece );
            ++done;
        }
    }
    return done;
}

} // namespace

void
catenary_scene_raise( std::vector<catenary_raise> const &Raises ) {
    raised_names raised;
    for( auto const &raise : Raises ) { raise_data( raise ); }
    auto &work { raising() };
    pole_grid_scope const poles;
    for( auto const &raise : Raises ) {
        using enum catenary_raise::element;
        if( raise.kind == suspension && raise.index < Suspensions.size() ) {
            raise_suspension_waits( work, raise.index );
            raised.suspensions.emplace( Suspensions[ raise.index ].file, Suspensions[ raise.index ].data.name );
        }
        else if( raise.kind == gantry && raise.index < Gantries.size() ) {
            work.add( raise_work::gantries, raise.index );
            raised.gantries.emplace( Gantries[ raise.index ].file, Gantries[ raise.index ].data.name );
        }
        else if( raise.kind == anchor && raise.index < Anchors.size() ) {
            work.add( raise_work::anchors, raise.index );
            raised.anchors.emplace( Anchors[ raise.index ].file, Anchors[ raise.index ].data.name );
        }
    }
    raise_anchors_wait( work, raised );
    for( std::size_t index = 0; index < Chains.size(); ++index ) { raise_chain_waits( work, index, raised ); }
    raise_earthings_wait( work, raised );
}

namespace {

// the elements by their numbers one after another: suspensions, gantries, anchors; joined into the structures they stand in
class standing_together {
public:
    standing_together() { for( std::size_t index = 0; index < parents.size(); ++index ) { parents[ index ] = index; } }

    static std::size_t gantry( std::size_t const Index ) { return Suspensions.size() + Index; }
    static std::size_t anchor( std::size_t const Index ) { return Suspensions.size() + Gantries.size() + Index; }

    std::size_t root( std::size_t Item ) {
        while( parents[ Item ] != Item ) {
            parents[ Item ] = parents[ parents[ Item ] ];
            Item = parents[ Item ];
        }
        return Item;
    }
    void join( std::size_t const First, std::size_t const Second ) {
        auto const first { root( First ) };
        auto const second { root( Second ) };
        parents[ std::max( first, second ) ] = std::min( first, second );
    }
    // a pole at the point: one with whatever stands there already (gantry_at_mast takes 0.10 m too)
    void stand( std::size_t const Item, std::array<double, 3> const &Point ) {
        for( auto const &[ other, x, z ] : poles.around( Point[ 0 ], Point[ 2 ] ) ) {
            if( std::hypot( x - Point[ 0 ], z - Point[ 2 ] ) < 0.1 ) { join( Item, other ); }
        }
        poles.add( { Item, Point[ 0 ], Point[ 2 ] }, Point[ 0 ], Point[ 2 ] );
    }

private:
    struct pole {
        std::size_t item;
        double x;
        double z;
        auto operator<=>( pole const & ) const = default;
    };
    std::vector<std::size_t> parents = std::vector<std::size_t>( Suspensions.size() + Gantries.size() + Anchors.size() );
    catenary::plan_grid<pole> poles { 1.0 };
};

// a drop hangs on the beam whether the catalogue has it for that beam or not
void
join_drop( standing_together &Joined, std::size_t const Index, catenary::suspension const &Data ) {
    auto const *catalog { cantilevers() };
    if( auto const *pole { catalog != nullptr ? catalog->pole( Data.pole_type ) : nullptr }; pole == nullptr || pole->drop.empty() ) { return; }
    for( std::size_t gantry = 0; gantry < Gantries.size(); ++gantry ) {
        if( Gantries[ gantry ].removed ) { continue; }
        if( auto const line { gantry_beam_line( gantry, *catalog ) }; line.beam != nullptr && drop_on_beam( Data, line ) ) { Joined.join( Index, standing_together::gantry( gantry ) ); }
    }
}

void
join_suspension( standing_together &Joined, std::size_t const Index ) {
    auto const &suspension { Suspensions[ Index ] };
    auto const &data { suspension.data };
    if( data.has_pole ) {
        Joined.stand( Index, data.pole );
        join_drop( Joined, Index, data );
    }
    if( data.pull_from.empty() ) { return; }
    if( auto const from { suspension_named( suspension.file, data.pull_from ) }; from < Suspensions.size() ) { Joined.join( Index, from ); }
}

void
join_anchor( standing_together &Joined, std::size_t const Index, std::map<std::pair<std::string, std::string>, std::size_t, std::less<>> const &Named ) {
    auto const &anchor { Anchors[ Index ] };
    auto const item { standing_together::anchor( Index ) };
    if( anchor_own_pole( anchor.data ) ) {
        Joined.stand( item, anchor.data.pole );
        return;
    }
    auto const file { anchor_pole_file( anchor ) };
    if( auto const on { anchor.data.on.empty() ? Suspensions.size() : suspension_named( file, anchor.data.on ) }; on < Suspensions.size() ) { Joined.join( item, on ); }
    if( auto const gantry { Named.find( { file, anchor.data.gantry } ) }; gantry != Named.end() ) { Joined.join( item, standing_together::gantry( gantry->second ) ); }
}

} // namespace

std::vector<catenary_structure>
catenary_scene_structures_standing() {
    pole_grid_scope const poles;
    standing_together joined;
    std::map<std::pair<std::string, std::string>, std::size_t, std::less<>> gantries;
    for( std::size_t index = 0; index < Gantries.size(); ++index ) {
        auto const &gantry { Gantries[ index ] };
        if( gantry.removed ) { continue; }
        // the second point of a single element is only the way it points
        for( int mast = 0; mast < 2; ++mast ) { if( false == gantry.data.masts[ mast ].empty() ) { joined.stand( standing_together::gantry( index ), gantry.data.points[ mast ] ); } }
        gantries.try_emplace( { gantry.file, gantry.data.name }, index );
    }
    for( std::size_t index = 0; index < Suspensions.size(); ++index ) { if( false == Suspensions[ index ].removed ) { join_suspension( joined, index ); } }
    for( std::size_t index = 0; index < Anchors.size(); ++index ) { if( false == Anchors[ index ].removed ) { join_anchor( joined, index, gantries ); } }
    std::map<std::size_t, catenary_structure> standing;
    for( std::size_t index = 0; index < Suspensions.size(); ++index ) { if( false == Suspensions[ index ].removed ) { standing[ joined.root( index ) ].suspensions.push_back( index ); } }
    for( std::size_t index = 0; index < Gantries.size(); ++index ) { if( false == Gantries[ index ].removed ) { standing[ joined.root( standing_together::gantry( index ) ) ].gantries.push_back( index ); } }
    for( std::size_t index = 0; index < Anchors.size(); ++index ) { if( false == Anchors[ index ].removed ) { standing[ joined.root( standing_together::anchor( index ) ) ].anchors.push_back( index ); } }
    std::vector<catenary_structure> result;
    for( auto &[ root, structure ] : standing ) { result.push_back( std::move( structure ) ); }
    return result;
}

bool
catenary_scene_raising() {
    return false == raising().empty();
}

std::size_t
catenary_scene_frame( glm::dvec3 const &Camera ) {
    if( catenary_scene_raising() ) {
        world_geometry::PlacementResume const placed { loading().placement };
        return raise_frame();
    }
    auto const start { std::chrono::steady_clock::now() };
    if( start < temperature_scan() ) { return 0; }
    world_geometry::PlacementResume const placed { loading().placement };
    auto const camera { sceneryOf( Camera ) };
    std::size_t done { 0 };
    for( auto scanning { true }; scanning; ) {
        auto const next { temperature_nearest( camera ) };
        if( next.distance > kTemperatureRange ) {
            // nic w zasięgu: następne szukanie za chwilę (kamera może podjechać)
            temperature_scan() = start + std::chrono::milliseconds { kTemperatureRescan };
            scanning = false;
            continue;
        }
        if( next.chain != nullptr ) { temperature_chain_step( *next.chain ); }
        else if( next.anchor != nullptr ) { temperature_anchor( *next.anchor ); }
        ++done;
        scanning = false == ( std::chrono::duration<double>( std::chrono::steady_clock::now() - start ).count() > kTemperatureBudget );
    }
    return done;
}
