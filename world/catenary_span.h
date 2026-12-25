/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// Przęsło sieci trakcyjnej rysowane wg typu sieci: powiązanie TTraction z katalogiem typów i solverem.
// Cały stan potrzebny do tego trzymany jest w strukturze catenary_span, do której TTraction ma tylko wskaźnik,
// żeby zmiany w tej części nie wymagały ruszania nagłówka Traction.h

#pragma once

#include <array>
#include <string>
#include <vector>

#include "rendering/geometrybank.h"

class TTraction;
namespace catenary { struct solid_vertex; struct vec3; }

// ustawienia rysowania sieci, zmieniane z eu07.ini i z panelu ustawień
struct catenary_settings {
    float solid_range { 150.f }; // zasięg rysowania przewodów, lin i uchwytów jako brył [m]; 0 wyłącza bryły
    // przewód jezdny z bliska jako profil Djp z rowkami i startym spodem (Jan 2026-12-03, "gfx.catenary.profiled_wire yes" w eu07.ini;
    // domyślnie wyłączony - sześciokąt jak dotąd), do profile_range [m], dalej sześciokąt
    bool profiled_wire { false };
    float profile_range { 30.f };
    // tablice numerowe konstrukcji wsporczych z wpisów "number" (użytkownik 2026-12-17, "gfx.catenary.pole_numbers no" w eu07.ini wyłącza)
    bool pole_numbers { true };
};
extern catenary_settings CatenarySettings;

// dodatkowe dopiski przęsła dla catenary_span_assign (rope2, spread, pull - opisane niżej); nullptr = nie podane
struct catenary_span_extras {
    glm::dvec3 const *rope2 { nullptr };
    bool const *rope2set { nullptr };
    double const *spread { nullptr };
    double const *pull { nullptr };
};

// przypisuje przęsłu typ sieci z dopisku "type" i dobiera rozstaw wieszaków; wołane po wczytaniu punktów przęsła.
// pusty symbol albo wyłączone rysowanie wg typu zostawia przęsło rysowane po staremu
// Messenger, Contact: naciąg liny nośnej i przewodów jezdnych w daN zamiast naciągu typu (dopisek "tension"); 0 = jak w typie
// Extra.rope2: końce drugiej liny nośnej podane w wpisie ("rope2 start|end x y z", kotwienie z dwiema liniami): [0] start, [1] koniec,
// Extra.rope2set - które podane
// Extra.spread: rozstaw przewodów jezdnych w uchwytach na początku i końcu (dopisek "spread start|end <m>", ramiona 6207/6208); 0 = jak w typie
void catenary_span_assign( TTraction &Traction, std::string const &Symbol, double Messenger = 0.0, double Contact = 0.0,
    catenary_span_extras const &Extra = {} );
// Extra.pull (dopisek "pull <od> <całość>"): przęsło jest częścią rozpiętości między podwieszeniami przedzielonej odciągami sieci - zaczyna się
// <od> m od pierwszego podwieszenia rozpiętości o długości <całość>. Wieszaki z tablicy dla całej rozpiętości, przy odciągu bez linki Y
// izolator sekcyjny w przęśle (dopisek "gap contact <od> <do>" / "gap messenger <od> <do>"): odcinki przewodów jezdnych i liny nośnej,
// w których miejscu stoi izolator - nie rysowane, razem z wieszakami w nich. Odległości w planie od pierwszego końca przęsła (pPoint1),
// wzdłuż kierunku przęsła; Contact / Messenger nullptr = bez przerwy
void catenary_span_gaps( TTraction const &Traction, double const *Contact, double const *Messenger );
// słupy bez Y na początku i końcu przęsła (dopisek "noy start|end")
void catenary_span_no_y( TTraction const &Traction, bool Start, bool End );
// przerwa w przewodach jezdnych (izolator sekcyjny), w planie od pPoint1; false - bez przerwy
bool catenary_span_contact_gap( TTraction const &Traction, double &From, double &To );
// punkt liny nośnej (Messenger) albo osi przewodów jezdnych w odległości Along w planie od pierwszego końca przęsła, z przęsła
// policzonego wg typu sieci (bez przerw na izolator); false, gdy przęsło nie jest liczone wg typu. Index: który przewód / która lina
// w kolejności z przęsła (lina: 0 - górna, 1 - dolna w sieciach z dwiema liniami; false, gdy go nie ma); -1 = górna lina albo oś przewodów
bool catenary_span_point( TTraction const &Traction, double Along, bool Messenger, glm::dvec3 &Point, int Index = -1 );
// środki wieszaków przęsła (sceneria); puste, gdy przęsło nie liczone wg typu sieci
std::vector<glm::dvec3> catenary_span_hangers( TTraction const &Traction );
// sama lina nośna przęsła (sieć "dismantled messenger"): bryła liny (z linkami Y) i, gdy Hangers, wieszaków z uchwytami - tak, jak
// przęsło by je narysowało, podniesione o Lift (przęsło-nosiciel leży niżej); false - przęsło nie jest liczone wg typu sieci
bool catenary_span_messenger_solid( TTraction const &Traction, double Lift, bool Hangers, std::vector<catenary::solid_vertex> &Solid );
// symbol typu sieci przypisany przęsłu; pusty gdy brak
std::string catenary_span_symbol( TTraction const &Traction );
// kod typu sieci (traction_code, karta 0002) przęsła policzonego wg typu sieci; -1 gdy przęsło nie ma typu
int catenary_span_code( TTraction const &Traction );
// odcinki przęsła policzone wg typu sieci, dopisywane do Vertices; false gdy przęsło ma być narysowane po staremu
bool catenary_span_lines( TTraction const &Traction, gfx::vertex_array &Vertices );
// bryły przęsła do oglądania z bliska: przewody i liny w prawdziwej grubości oraz osprzęt (bryły zastępcze w miejscach połączeń).
// osobno, bo rysowane są z różnych materiałów; pusty uchwyt oznacza, że nie ma czego rysować
// kubełki lin aluminiowych przęsła wg stanu (catenary_solid::alu)
inline constexpr std::size_t kAluStates { 5 };
// kubełki farby tablic numerowych słupów (catenary_solid::paint, użytkownik 2026-12-17): [ tło żółte 0..2, cyfry czarne 3..5 ],
// w każdym połysk wg stanu słupa: 0 nowy (błyszczy), 1 stary i najstarszy (odmalowywany, pośrodku), 2 przejściowy i beton (matowy)
inline constexpr std::size_t kPaintLooks { 6 };
// liny i linki stalowe (cięgła urządzeń naprężających, linki 4490, odciągi) wg tekstury osprzętu (użytkownik 2026-12-19: nie starzały
// się przy sieci old / extreme): 0 nowa (ocynk), 1 przejściowa, 2 stara, 3 skrajna
inline constexpr std::size_t kRopeLooks { 4 };

struct catenary_solid {
    gfx::geometry_handle wires;
    gfx::geometry_handle fittings;
    gfx::geometry_handle rope;      // bryła dołączona z zewnątrz (lina urządzenia naprężającego na końcu przęsła), stal nowa
    std::array<gfx::geometry_handle, kRopeLooks - 1> rope_aged;  // to samo ze stali przejściowej, starej i skrajnej (kubełki 1..3)
    gfx::geometry_handle copper;    // bryła dołączona z zewnątrz w kolorze przewodów (linki 9811 wysięgników), jak przewody
    gfx::geometry_handle bronze;    // lina nośna z krzemobrązu (sieci KB)
    // bryły dołączone z zewnątrz, aluminium (liny AFL uszynienia, przewodów wzmacniających, kable LPN), wg stanu lin sekcji:
    // [0] bez stanu (dotychczasowy kolor), [1..4] nowe, przejściowe, czarne, zaśniedziałe
    std::array<gfx::geometry_handle, kAluStates> alu;
    std::array<gfx::geometry_handle, kPaintLooks> paint;   // bryły dołączone z zewnątrz: tablice numerowe słupów (kubełki kPaintLooks)
    // osprzęt z modeli z teksturą (Jan 2026-12-04: uchwyty wieszaków 5420), zlepiony w jedną bryłę przęsła; materiał (material_handle)
    // z tekstury druty_osprzet_* wg stanu przęsła, 0 - brak
    gfx::geometry_handle textured;
    int textured_material { 0 };
};
// bryły tworzone są, gdy kamera jest blisko przęsła, i zwalniane, gdy się oddali
catenary_solid catenary_span_solid( TTraction &Traction, glm::dvec3 const &Camera );
// przęsło po zmianie sąsiadów (np. w edytorze): linie liczone od nowa, bryły zrobią się od nowa
void catenary_span_refresh( TTraction &Traction );
// zwalnia linie i bryły przęsła przed jego usunięciem
void catenary_span_release( TTraction &Traction );
// dołącza do brył przęsła bryłę spoza przęsła (lina kotwienia przy jego końcu; trójkąty w układzie scenerii), rysowaną
// razem z nim z bliska, ze stali. Pusta lista odłącza. false, gdy przęsło nie jest rysowane wg typu sieci
// Copper - bryły w kolorze przewodów (linki 9811). Bez argumentu domyślnego: pusty wektor niepełnego typu jako argument domyślny
// MSVC sprawdza już przy deklaracji i nie kompiluje (C2036) w plikach bez world/catenary_network.h
// Lines - linki jako odcinki (pary punktów), rysowane z daleka w liniach przęsła
bool catenary_span_attach( TTraction &Traction, std::array<std::vector<catenary::solid_vertex>, kRopeLooks> const &Triangles, std::vector<catenary::solid_vertex> const &Copper,
    std::array<std::vector<catenary::solid_vertex>, kAluStates> const &Alu, std::vector<catenary::vec3> const &Lines,
    std::array<std::vector<catenary::solid_vertex>, kPaintLooks> const &Paint );

// skrzyżowania przewodów nad rozjazdami (karta 33-0561): przęsła, które w planie mogą krzyżować się z danym. Podaje je scena
// (łańcuchy sieci), bo przęsło nie zna innych przęseł; nullptr = bez ogranicznika. Ogranicznik rysuje przęsło dolne, w bryłach
using catenary_crossing_candidates = std::vector<TTraction *> ( * )( TTraction const &Span );
// the hook itself, kept in a function-local static: the scene sets it from its own static initialisation, which may run
// before or after that of this file
catenary_crossing_candidates &catenary_crossing_hook();

// osprzęt przęseł z modeli (Jan 2026-12-04): części wczytuje i zlepia world/catenary_fittings.cpp (menedżer modeli, renderer),
// rejestrując się przez catenary_fittings_register(); bez niej (testy) - bryły zastępcze jak dotąd. Układ części: oś przewodu wzdłuż Y
// modelu w Blenderze, zero w osi przewodu
struct catenary_fitting_place {
    glm::dvec3 position;    // oś przewodu w miejscu części, sceneria
    glm::dvec3 along;       // kierunek przewodu (z rzutem prostopadłym do "up")
    glm::dvec3 up { 0.0, 1.0, 0.0 };    // Y modelu silnika (Z w Blenderze); kausze wieszaków - wzdłuż wieszaka
};
// lina obiegająca kauszę 6301 (Jan 2026-12-04): punkty od końca kutasika przez złączkę 6311, czubek, obieg wkładki po promieniu Bend
// wokół Eye, z powrotem przez złączkę do wyjścia liny na osi; Into - od ucha w głąb liny, Side - w płaszczyźnie wkładki, prostopadle
// do Into. Złączka w CrimpAt( Tip ) od ucha
std::vector<glm::dvec3> catenary_thimble_path( glm::dvec3 const &Eye, glm::dvec3 const &Into, glm::dvec3 const &Side, double Rope, double Tip, double Bend );
double catenary_crimp_at( double Tip );
double constexpr kCatenaryThimbleSmallTip { 0.0237 };    // czubek 6301-01 (punkt "tip")
double constexpr kCatenaryThimbleSmallBend { 0.010 };    // r + r1 wkładki 10
double constexpr kCatenaryThimbleBigTip { 0.0325 };      // czubek 6301-02
double constexpr kCatenaryThimbleBigBend { 0.0145 };     // r + r1 wkładki 35
double constexpr kCatenaryThimbleReach { 0.13 };         // od ucha do końca kutasika z zapasem (6301-01; 6301-02 - +0,01)
struct catenary_fitting_hooks {
    // punkt części (pusty obiekt, np. "eye", "y_end") w układzie modelu silnika: x w poprzek, y w górę, z wzdłuż; false - modelu nie ma;
    // punktu w modelu nie ma - zero
    bool ( *point )( std::string const &Model, std::string const &Name, glm::dvec3 &Point ) { nullptr };
    // trójkąty części (LOD 0-3) w miejscach Places, względem Origin, dopisane do Out; false - modelu nie ma
    bool ( *build )( std::string const &Model, int Lod, std::vector<catenary_fitting_place> const &Places, glm::dvec3 const &Origin, gfx::vertex_array &Out ) { nullptr };
    // materiał tekstury osprzętu wg stanu przęsła (TTraction::DamageFlag); 0 - brak
    int ( *material )( unsigned int Damage ) { nullptr };
};
extern catenary_fitting_hooks CatenaryFittings;
void catenary_fittings_register();

// wygląd metalu brył: kolor własny (sRGB), metaliczność, połysk i siła odbicia otoczenia, każde w zakresie 0–1
struct catenary_metal {
    std::array<float, 3> color;
    float metalness;
    float gloss;
    float reflection;
};
// wygląd przewodów (Fitting = false) albo osprzętu przęsła o podanym materiale i stanie z wpisu scenerii.
// wartości domyślne można zmienić bez kompilacji plikiem data/traction_materials.txt, czytanym przy pierwszym użyciu
catenary_metal const &catenary_span_metal( TTraction const &Traction, bool Fitting );
// wygląd liny nośnej z krzemobrązu w stanie przęsła
catenary_metal const &catenary_bronze_metal( TTraction const &Traction );
// wygląd liny stalowej (cięgło 4490 urządzenia naprężającego) w kubełku Look (kRopeLooks: nowa, przejściowa, stara, skrajna)
catenary_metal const &catenary_rope_metal( std::size_t Look = 0 );
// wygląd lin aluminiowo-stalowych AFL (uszynienie, przewody wzmacniające, kable LPN) w kubełku Bucket (catenary_solid::alu): 0 - dotychczasowy
// zmatowiały, 1..4 - jak druty aluminiowe sieci w stanie nowe / przejściowe / czarne / zaśniedziałe
catenary_metal const &catenary_alu_metal( std::size_t Bucket = 0 );
// wygląd farby tablic numerowych w kubełku Bucket (catenary_solid::paint)
catenary_metal const &catenary_paint_look( std::size_t Bucket );
// materiał brył przęseł (przewody, liny, osprzęt zastępczy), oświetlany: textures/siec_trakcyjna/przewody.mat, bez niego wbudowany
// "colored"; kolor bryły idzie z oświetlenia (diffuse). Pobierany przy tworzeniu pierwszej bryły (wątek główny); null_handle do
// tego czasu - wtedy bryły rysowane jak dawniej, płaskim kolorem
int catenary_solid_material();
