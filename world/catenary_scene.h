/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// Podwieszenia sieci trakcyjnej w scenerii: plik dołączany dyrektywą "catenary <plik> endcatenary".
// Starsze wersje symulatora nie znają tej dyrektywy, zgłaszają trzy nieznane słowa i pliku nie otwierają

#pragma once

#include <array>
#include <limits>
#include <optional>
#include <string>
#include <string_view>
#include <unordered_map>
#include <vector>
#include <utility>
#include "world/catenary_suspension.h"
#include "world/catenary_cantilever.h"
#include "world/catenary_layout.h"
#include "world/catenary_catalog.h"
#include "world/catenary_tensioner.h"

class cParser;
class TAnimModel;
class TTraction;

// obsługa dyrektywy "catenary" ze scenerii: wczytuje wskazany plik podwieszeń
// Offset: przesunięcie bloku "origin", w którym stoi dyrektywa (punkty pliku są względem niego); nullptr = bez
void catenary_scene_load( cParser &Input, double const *Offset = nullptr );
// the file of the directive read (its name, the case kept), from the text or from its record alike
void catenary_scene_load( std::string const &Filename, double const *Offset = nullptr );
// wpis "node <max> <min> <nazwa> suspension|chain|gantry|anchor ... end<typ>" wprost w pliku scenerii; Input stoi za typem.
// File: plik scenerii (warstwa), do którego wpis należy - jego wpisy sieci zapisuje zapis scenerii
void catenary_scene_node( cParser &Input, std::string const &Type, double RangeMax, double RangeMin, std::string const &Name, std::string const &File, double const *Offset = nullptr );
// the entry of its words read, from "node" to its end word (the case kept, the end word in lower case), as catenary_scene_node() reads
// them from the text and the load from the record makes them of its fields
void catenary_scene_entry( std::vector<std::string> const &Tokens, std::string const &File, double const *Offset = nullptr );
// "skin <tekstura>" w pliku scenerii: domyślna tekstura podwieszeń tego pliku (jak w osobnym pliku sieci)
void catenary_scene_skin( cParser &Input, std::string const &File );
// the skin read (the case kept), from the text or from its record alike
void catenary_scene_skin( std::string_view Skin, std::string const &File );
// po wczytaniu wpisów scenerii, przed InitTraction: dodaje zebrane wpisy sieci z plików scenerii
void catenary_scene_loaded();
// po wczytaniu scenerii: wiąże podwieszenia z konstrukcjami wsporczymi i przęsłami po nazwach, zgłasza braki
void catenary_scene_resolve();
// przed wczytaniem nowej scenerii: usuwa podwieszenia poprzedniej
void catenary_scene_clear();
// zmienia katalog, z którego czytany jest katalog wysięgników (traction_cantilevers.txt i traction_supports.txt); domyślnie "data/"
void catenary_scene_data( std::string_view Directory );

// ---- edytor scenerii: podwieszenia zmieniane na żywo -----------------------------------------------------------------
// Każde podwieszenie ma numer (miejsce na liście, stały do końca sesji; usunięte zostaje na liście jako puste).
// Zmiany trafiają do plików sieci dopiero przy catenary_scene_save().

// katalog wysięgników (części, karty, słupy, mocowania); nullptr gdy nie dało się go wczytać
catenary::cantilever_catalog const *catenary_scene_catalog();
// zasady rozstawiania konstrukcji (data/traction_layout.txt); pusta tablica, gdy pliku nie ma
catenary::layout_tables const &catenary_scene_layout();
// typy sieci na liniach wg PKP PLK (data/traction_lines.txt) do podpowiedzi w edytorze; puste, gdy pliku nie ma
catenary::line_tables const &catenary_scene_lines();
// szablony przęseł naprężenia dla edytora (data/traction_overlaps.txt)
namespace catenary { struct overlap_card; }
std::vector<catenary::overlap_card> const &catenary_scene_overlaps();
// opisany katalog konstrukcji dla edytora (traction_catalog.txt): kategorie, grupy, rodziny kart, grupy słupów; pusty gdy brak pliku
catenary::structure_catalog const &catenary_scene_structures();
// do czego należy model wstawiony przez sieć (część wysięgnika, słupa, bramki, kotwienia): 1 podwieszenie, 2 bramka, 3 kotwienie,
// 4 łańcuch (kotwienie środkowe), 5 uszynienie / przewód wzmacniający (Index - podwieszenie stawiające najbliższy słup sekcji),
// 6 izolator sekcyjny (Index - łańcuch, Span - przęsło); Index - jego numer. 0 gdy to nie część sieci
// izolatory sekcyjne łańcucha, które stoją (mają części): miejsce, przęsło, zasilacze przed nim i za nim (do podglądu w edytorze)
struct catenary_insulator_mark {
    std::size_t insulator { 0 };            // numer na liście "insulator" łańcucha
    std::size_t span { 0 };                 // przęsło (od punktu k do k+1, z kotwieniami)
    std::string after;                      // podwieszenie przed nim
    std::string kind;
    std::array<double, 3> point { 0.0, 0.0, 0.0 };     // środek części izolatora w scenerii
    std::string power_before;
    std::string power_after;
};
std::vector<catenary_insulator_mark> catenary_chain_insulators( std::size_t Index );
int catenary_scene_part_owner( void const *Part, std::size_t &Index, std::size_t *Span = nullptr );
// liczba miejsc na liście podwieszeń (z usuniętymi)
std::size_t catenary_scene_size();
// podwieszenie o podanym numerze; nullptr gdy usunięte albo numer spoza listy
catenary::suspension const *catenary_scene_get( std::size_t Index );
// plik sieci, z którego pochodzi podwieszenie (albo do którego trafi)
std::string catenary_scene_file_of( std::size_t Index );
// liczba części wstawionych do scenerii dla podwieszenia; 0 gdy wysięgnik się nie złożył
std::size_t catenary_scene_parts( std::size_t Index );
// pliki sieci znane scenerii: dołączone dyrektywą i założone w edytorze
std::vector<std::string> catenary_scene_files();
// dodaje podwieszenie do podanego pliku (nowy plik jest zakładany) i od razu składa wysięgnik. zwraca numer
std::size_t catenary_scene_add( std::string const &File, catenary::suspension const &Data );
// zmienia podwieszenie i składa wysięgnik od nowa (w parasolu oba wysięgniki). false gdy numer jest zły
bool catenary_scene_update( std::size_t Index, catenary::suspension const &Data );
// podczas przeciągania suwaka, który zmienia sam wysięgnik (dolne / górne mocowanie): składa tylko wysięgniki słupa, bez przęseł,
// kotwień i uszynień - po puszczeniu suwaka catenary_scene_update z tymi samymi danymi. false gdy numer jest zły
bool catenary_scene_update_cantilever( std::size_t Index, catenary::suspension const &Data );
// usuwa podwieszenie razem z jego częściami
void catenary_scene_remove( std::size_t Index );
// przywraca usunięte podwieszenie (cofnięcie w edytorze) z podanymi danymi
bool catenary_scene_restore( std::size_t Index, catenary::suspension const &Data );
// próbne złożenie bez wstawiania części: wynik solvera z uwagami; false gdy wysięgnika nie da się złożyć
// (przyczyna w Result.warnings)
bool catenary_scene_probe( catenary::suspension const &Data, catenary::cantilever_result &Result );
// czy są zmiany do zapisania
bool catenary_scene_changed();
// pliki założone w edytorze, których scenerii jeszcze nie dołączono dyrektywą "catenary"; po zapisie trzeba ją dopisać
std::vector<std::string> catenary_scene_new_files();
// sceneria dołącza już plik (edytor dopisał dyrektywę "catenary")
void catenary_scene_file_included( std::string const &File );
// wpisy pliku są zwykłymi wpisami node w pliku scenerii o tej nazwie (warstwie): zapisuje je zapis scenerii, bez dyrektywy "catenary"
bool catenary_scene_file_inline( std::string const &File );
void catenary_scene_file_inline( std::string const &File, bool Inline );
// wpisy sieci pliku (podwieszenia, łańcuchy, bramki, kotwienia, uszynienia, odłączniki, podstacje): do liczby przy warstwie
std::size_t catenary_scene_file_entries( std::string_view File );
bool catenary_scene_file_changed( std::string const &File );
// zapis scenerii zapisał wpisy pliku
void catenary_scene_file_saved( std::string const &File );
// wpisy pliku jako linie tekstu (wpisy node), w kolejności, w jakiej sceneria ma je wczytać
std::vector<std::string> catenary_scene_entries( std::string const &File );
// warstwa scenerii (uchwyt scene::Layers), której plik dołącza plik sieci, a dla pliku założonego w edytorze ta, do której ma
// trafić jego dyrektywa; 0 gdy nieznana (wtedy plik scenariusza)
std::size_t catenary_scene_file_layer( std::string const &File );
void catenary_scene_file_layer( std::string const &File, std::size_t Layer );
// przenosi podwieszenie do innego pliku sieci razem ze wszystkim, co jest z nim powiązane nazwami (łańcuchy, które je mają,
// ich podwieszenia, kotwienia, uszynienia) - ten sam ciąg; nazwy zajęte w pliku docelowym dostają nowe. Słup albo bramka, na której
// stoi kotwienie, zostaje w swoim pliku: kotwienie wskazuje go wtedy wpisem "file" (2026-12-16; dawniej szła z nim). Nowy plik
// jest zakładany. Apply == false: tylko liczy, co poszłoby. Ten sam plik albo zły numer - nic
// plik, do którego edytor wstawia teraz nowe słupy (pokazuje go panel warstw); panel może poprosić o inny - edytor odbiera prośbę raz
std::string const &catenary_scene_target();
void catenary_scene_target( std::string_view File );
void catenary_scene_target_request( std::string_view File );
std::string catenary_scene_target_take();
// the name under which the scenery has the file already, a catenary file or a layer; letter case, slashes and "./" apart. A new one: as it is
std::string catenary_scene_file_name( std::string const &Wanted );
// a file the scenery doesn't include, but the disk (or the world source) has it: entries put into it would be written over what it holds
bool catenary_scene_file_foreign( std::string const &File );
struct catenary_move_result {
    std::size_t suspensions { 0 };
    std::size_t chains { 0 };
    std::size_t anchors { 0 };
    std::size_t gantries { 0 };
    std::size_t earthings { 0 };
    std::size_t disconnectors { 0 };
    std::size_t renamed { 0 };          // wpisy, które w pliku docelowym dostały nową nazwę
    bool on_disk { false };             // the file is on the disk, but this scenery doesn't include it: it would be written over, nothing goes
    std::size_t total() const { return suspensions + chains + anchors + gantries + earthings + disconnectors; }
};
catenary_move_result catenary_scene_move( std::size_t Index, std::string const &File, bool Apply );
// zapisuje zmienione pliki sieci do katalogu scenerii. Message: co zapisano albo co poszło źle
bool catenary_scene_save( std::string &Message );

// ---- łańcuchy sieci (wpisy "chain" w pliku sieci): przęsła od podwieszenia do podwieszenia ------------------------------
// nowa, wolna w pliku nazwa podwieszenia (s0001, s0002, ...) i łańcucha (<plik>_l1, ...)
std::string catenary_scene_new_name( std::string const &File );
std::string catenary_scene_new_chain_name( std::string const &File );
std::size_t catenary_chain_size();
// łańcuch o podanym numerze; nullptr gdy usunięty
catenary::chain const *catenary_chain_get( std::size_t Index );
std::string catenary_chain_file( std::size_t Index );
// numery podwieszeń łańcucha po kolei (catenary_scene_size() w miejscu brakującego)
std::vector<std::size_t> catenary_chain_members( std::size_t Index );
// lina nośna zakotwiona na słupie skrajnego podwieszenia (samych przewodów), przewody dalej na osobnym kotwieniu (Jan 2026-12-21)
bool catenary_chain_messenger_early( std::size_t Index, bool Start );
// przęsło łańcucha między jego podwieszeniami Member i Member+1 (numeracja catenary_chain_members, bez kotwień); nullptr - nie ma
TTraction const *catenary_chain_member_span( std::size_t Index, std::size_t Member );
// Member przęsła od kotwienia początkowego do pierwszego podwieszenia; przęsło do końcowego ma numer ostatniego podwieszenia
inline constexpr std::size_t catenary_start_anchor_span { std::numeric_limits<std::size_t>::max() };
// końce przewodu przęsła do kotwienia początkowego (Start) albo końcowego, w kolejności łańcucha; nic - nie ma go albo się nie złożyło
std::optional<std::pair<glm::dvec3, glm::dvec3>> catenary_chain_anchor_span( std::size_t Index, bool Start );
// dodaje łańcuch (podwieszenia muszą mieć nazwy i być w tym samym pliku) i od razu robi jego przęsła. zwraca numer
// łańcuch od nowa (wysięgniki, kotwienia, przęsła); cała sieć od nowa - długo przy dużej scenerii
void catenary_chain_refresh( std::size_t Index );
void catenary_scene_refresh();
std::size_t catenary_chain_add( std::string const &File, catenary::chain const &Data );
// zmienia łańcuch i robi jego przęsła od nowa (mniej niż dwa podwieszenia = łańcuch usunięty)
bool catenary_chain_update( std::size_t Index, catenary::chain const &Data );
void catenary_chain_remove( std::size_t Index );
// kotwienie środkowe łańcucha: liczba wstawionych części (na słupach sąsiednich podwieszeń) i trójkątów brył (lina, V, zaciski);
// false, gdy łańcuch go nie ma albo się nie złożyło
bool catenary_chain_middle( std::size_t Index, std::size_t &Parts, std::size_t &Triangles );
// łańcuch, do którego należy podwieszenie, i jego miejsce w łańcuchu; -1 gdy żaden
int catenary_chain_of( std::size_t Suspension, std::size_t &Position );
// przęsło naprężenia (część wspólna dwóch łańcuchów): przęsła łańcucha Index, przy których biegnie przęsło innego łańcucha (oba
// końce przewodów do 0,8 m od siebie). Przęsła części wspólnej dostają same "parallel" (bieżnia wspólna), chyba że łańcuch ma
// swoje "parallel". Słupy krzyżowe to wewnętrzne słupy części wspólnej; ten sam zasilacz = przęsło zwarte (łączniki 33-0640)
struct catenary_overlap {
    std::size_t other { 0 };                // drugi łańcuch
    std::vector<std::size_t> spans;         // wspólne przęsła tego łańcucha (numery od 0), po kolei
    std::vector<std::size_t> other_spans;   // odpowiadające im przęsła drugiego
    std::vector<std::size_t> crossing;      // podwieszenia tego łańcucha na słupach krzyżowych (numery podwieszeń w scenie)
    std::array<std::size_t, 2> outer { static_cast<std::size_t>( -1 ), static_cast<std::size_t>( -1 ) }; // skrajne podwieszenia części wspólnej
    bool connected { false };               // ten sam zasilacz: przęsło zwarte; inaczej izolowane
    int end { 0 };                          // koniec tego łańcucha (0 - początek, 1 - koniec), przy którym jest część wspólna
    int other_end { 0 };                    // to samo drugiego łańcucha
};
std::vector<catenary_overlap> catenary_chain_overlaps( std::size_t Index );
// druga sieć wysięgnika podwieszenia z ostatniego złożenia (102x, 117x/118x, 0120, 120x, przerwy izolacyjne teowników): drugi
// przewód; Rope - druga lina, gdy wysięgnik ją trzyma (HasRope). false - wysięgnik nie ma drugiej sieci
bool catenary_scene_second_net( std::size_t Index, double *Wire, double *Rope, bool &HasRope );
// łańcuch, który ma drugą sieć tego podwieszenia; -1 - żaden
int catenary_scene_second_net_chain( std::size_t Index );
// najbliższe przęsło innego łańcucha, gdy wykrycie nie wyszło (do edytora): w poprzek / w pionie (m), zachodzenie wzdłuż (0-1)
struct catenary_overlap_miss {
    std::size_t other { 0 };
    std::size_t span { 0 };     // przęsło tego łańcucha
    double across { 0.0 };
    double height { 0.0 };
    double along { 0.0 };
};
bool catenary_chain_overlap_miss( std::size_t Index, catenary_overlap_miss &Miss );

// ---- uszynienie grupowe (wpisy "earthing" w pliku sieci): uchwyty 6120 na słupach, lina rysowana przez przęsła łańcuchów -------
std::size_t catenary_earthing_size();
catenary::earthing const *catenary_earthing_get( std::size_t Index );
std::string catenary_earthing_file( std::size_t Index );
std::size_t catenary_earthing_parts( std::size_t Index );
std::size_t catenary_earthing_add( std::string const &File, catenary::earthing const &Data );
// zmienia uszynienie (także przywraca usunięte), uchwyty i lina od nowa
bool catenary_earthing_update( std::size_t Index, catenary::earthing const &Data );
void catenary_earthing_remove( std::size_t Index );
// trasa po przęsłach łańcuchów pliku od słupu From do To (nazwy wpisów): słupy po kolei (wpisy stawiające słup) i odległość w planie
// od początku; false, gdy nie ma drogi
bool catenary_earthing_route( std::string const &File, std::string const &From, std::string const &To, std::vector<std::string> &Names, std::vector<double> &Distances );
// słupy uszynienia po kolei (nazwy wpisów stawiających słup) i długość w planie, wg ostatniego składania
std::vector<std::string> catenary_earthing_poles( std::size_t Index );
double catenary_earthing_length( std::size_t Index );
// słupy uszynienia po kolei jako indeksy wpisów (catenary_scene_get), wg ostatniego składania
std::vector<std::size_t> catenary_earthing_path( std::size_t Index );
// sekcja, która idzie zaraz za ostatnim słupem sekcji Index (pierwszy jej słup to sąsiad ostatniego po przęśle); -1 - żadna
int catenary_earthing_next( std::size_t Index );
// uszynienie, przez którego słup idzie podwieszenie; -1 - żadne
int catenary_earthing_of( std::size_t Suspension );
// wszystkie sekcje (uszynienie i przewody wzmacniające), przez których słup idzie podwieszenie
std::vector<int> catenary_earthings_of( std::size_t Suspension );
// sekcja przewodu wzmacniającego (linia "feeder"), nie uszynienia
bool catenary_earthing_feeder( std::size_t Index );
// części stawiane na słupie Pole uszynienia (np. "6130-02 + 6130 + 6130-00"), albo "! <czemu się nie da>"
std::string catenary_earthing_holder_text( std::size_t Index, std::string const &Pole );
// uchwyt sekcji Index na słupie Pole, który stoi na bramce (zwis albo noga): długość dźwigara w planie i miejsce uchwytu wzdłuż niego
// (od końca przy słupie 0; przy shift 0 - domyślne); false, gdy słup nie na bramce
bool catenary_earthing_beam( std::size_t Index, std::string const &Pole, double &Length, double &At );
std::string catenary_scene_new_earthing_name( std::string const &File );

// ---- odłączniki (wpisy "disconnector" w pliku sieci; na razie bez modelu - stan dla obwodu prądu) ---------------------------------
std::size_t catenary_disconnector_size();
catenary::disconnector const *catenary_disconnector_get( std::size_t Index );
std::string catenary_disconnector_file( std::size_t Index );
std::size_t catenary_disconnector_add( std::string const &File, catenary::disconnector const &Data );
bool catenary_disconnector_update( std::size_t Index, catenary::disconnector const &Data );
void catenary_disconnector_remove( std::size_t Index );
// czy przy punkcie łańcucha (za nim albo przed nim) jest izolator sekcyjny: odłącznik z "od" i "do" w tym punkcie go mostkuje
bool catenary_chain_insulator_at( std::string const &File, std::string const &Chain, std::string const &Point );
// długości przęseł, w których może być przyłącze linki "od" (To false) / "do": Back - po drugiej stronie słupa (ujemne "at"), Ahead - dodatnie
bool catenary_disconnector_lead_range( std::size_t Index, bool To, double &Back, double &Ahead );
// nowa nazwa odłącznika (użytkownik 2026-12-13), z odpływami podstacji pliku, które go wskazują; false - nazwa zła albo zajęta w pliku.
// Eventy scenerii przełączające go po nazwie trzeba poprawić samemu
bool catenary_disconnector_rename( std::size_t Index, std::string const &Name );
// przełączenie po nazwie (event "disconnector"), we wszystkich plikach; false, gdy takiego nie ma. State: 0 zamknięty, 1 otwarty, 2 uszyniony
bool catenary_disconnector_switch( std::string const &Name, int State );
// animacja przełączania (event, klik): kołyska / nóż i wajcha dochodzą do stanu; wywoływać co klatkę. Zwraca liczbę poruszanych
std::size_t catenary_disconnector_animate( double Dt );
// klik w model odłącznika w wolnej kamerze (użytkownik 2026-11-29): przełącza do następnego stanu jak event; false - to nie odłącznik
bool catenary_disconnector_click( TAnimModel const *Model );
// odłącznik, do którego należy model: nazwa, karta, stan i stan po kliknięciu (podpowiedź); false - to nie odłącznik
bool catenary_disconnector_info( TAnimModel const *Model, std::string &Name, std::string &Card, int &State, int &Next );
// rośnie przy każdej zmianie odłączników (obwód prądu się wtedy przebudowuje)
std::size_t catenary_disconnector_generation();
// przęsła i ich końce w punktach "from" i "to"; false, gdy punktu nie ma (łańcuch, podwieszenie spoza niego, brak przęsła)
bool catenary_disconnector_ends( std::size_t Index, TTraction *&From, int &FromEnd, TTraction *&To, int &ToEnd );
// ---- podstacje i kabiny sekcyjne nowej sieci (wpisy "substation" w pliku sieci, użytkownik 2026-11-30) -----------------------------
std::size_t catenary_substation_size();
catenary::substation const *catenary_substation_get( std::size_t Index );
std::string catenary_substation_file( std::size_t Index );
std::size_t catenary_substation_add( std::string const &File, catenary::substation const &Data );
bool catenary_substation_update( std::size_t Index, catenary::substation const &Data );
void catenary_substation_remove( std::size_t Index );
// nowa nazwa podstacji / kabiny razem z łańcuchami, które ją biorą jako zasilacz (także za izolatorami sekcyjnymi), i wskazaniami
// współpracujących wyłączników ("partner <podstacja>.<odpływ>"); false - nazwa pusta, ze spacją albo zajęta przez inną
bool catenary_substation_rename( std::size_t Index, std::string const &Name );
// nowa nazwa łańcucha (użytkownik 2026-12-13): z nią odłączniki, połączenia innych łańcuchów i bieżnie wspólne, które go wskazują
// (w tym samym pliku); false - nazwa pusta, ze spacją albo inny łańcuch pliku już ją ma
bool catenary_chain_rename( std::size_t Index, std::string const &Name );
// nazwa słupa (podwieszenia) wstawianego do łańcucha na miejsce Position jego listy (użytkownik 2026-12-13): łańcuch z nazwą nadaną
// przez użytkownika - "<łańcuch>_S<numer>" (numer miejsca w łańcuchu, zajęty - następny po najwyższym), z domyślną - s0001 jak dotąd
std::string catenary_chain_pole_name( std::size_t Chain, std::size_t Position );
// słupy łańcucha z nazwą nadaną przez użytkownika nazwane od niego po kolei, "<łańcuch>_S1", "_S2", ... z odwołaniami w pliku
// (łańcuchy, kotwienia, uszynienia, odłączniki); słup nazwany już od innego łańcucha, w którym też stoi, zostaje. Liczba przemianowanych
std::size_t catenary_chain_name_poles( std::size_t Index );
// how many poles catenary_chain_name_poles would rename, without renaming them
std::size_t catenary_chain_poles_to_name( std::size_t Index );
// wolna nazwa nowej podstacji ("<plik>_pt<n>") albo kabiny ("<plik>_ks<n>")
std::string catenary_scene_new_substation_name( std::string const &File, bool Cabin );
// odłącznik z kablem zasilacza (strona "do" - "cable"): przęsło i koniec po stronie "od" (przyłącze zasilacza w obwodzie); false - inny
bool catenary_disconnector_feed( std::size_t Index, TTraction *&From, int &FromEnd );
// the disconnector at the other end of the cable of this one ("to cable <disconnector>", written in either of the two); the one of the same
// file goes before one of that name in another. catenary_disconnector_size() - none: the cable of a feeder, or no such disconnector
std::size_t catenary_disconnector_cable_end( std::size_t Index );
// obwód prądu (catenary_power_scene, użytkownik 2026-11-30: izolator tylko izoluje, prąd idzie łącznikami i odłącznikami):
// łańcuch każdego przęsła nowej sieci; przęsło naprężenia łańcuchów A i B zwarte (łącznik 0640); łączniki 0642 / 0648 / 0650 / 0652
// jako połączenia końców przęseł (przęsło z izolatorem - koniec po stronie przerwy, w której stoi łącznik)
void catenary_span_chains( std::unordered_map<TTraction const *, int> &Owners );
bool catenary_spans_shorted( int A, TTraction const *SpanA, int B, TTraction const *SpanB );
struct catenary_span_link {
    TTraction *a { nullptr };
    int a_end { 0 };
    TTraction *b { nullptr };
    int b_end { 0 };
};
std::vector<catenary_span_link> catenary_connection_links();
// punkt przewodu jezdnego w punkcie "from" (znacznik w edytorze)
bool catenary_disconnector_point( std::size_t Index, double *Point );
std::string catenary_scene_new_disconnector_name( std::string const &File );

// ---- kotwienia (wpisy "anchor" w pliku sieci): słup kotwowy z urządzeniem naprężającym ---------------------------------
std::size_t catenary_anchor_size();
catenary::anchor const *catenary_anchor_get( std::size_t Index );
std::string catenary_anchor_file( std::size_t Index );
// plik, w którym stoi słup albo bramka kotwienia Data z pliku File, w pisowni, pod którą sceneria go wczytała ("file" wpisu bywa inna)
std::string catenary_anchor_pole_file( catenary::anchor const &Data, std::string const &File );
// słup kotwienia na istniejącym słupie albo nodze bramki (2026-12-17): ok - jest (albo kotwienie ma własny słup), no_file - plik z "file"
// nie jest w scenerii, missing - pliku nie brak, ale słupa albo bramki w nim nie ma
enum class catenary_anchor_pole { ok, no_file, missing };
catenary_anchor_pole catenary_anchor_pole_state( std::size_t Index );
std::size_t catenary_anchor_parts( std::size_t Index );
// wynik solvera ostatniego złożenia (b, s, ciężary, naciągi, uwagi); nullptr gdy usunięte
catenary::tensioner_result const *catenary_anchor_result( std::size_t Index );
using catenary_anchor_outline = std::array<std::array<double, 3>, 4>;
// obrys złożonego urządzenia dla edytora (współrzędne scenerii): czoło słupa i oś rolki ruchomej na wysokości rolek, góra i spód
// kolumny ciężarów; false gdy usunięte albo niezłożone
bool catenary_anchor_shape( std::size_t Index, catenary_anchor_outline &Shape );
// karty urządzeń kotwienia do wyboru (bez odmian dla typów sieci, np. 0461-2x2): nazwa, kotwienie stałe, rolki szeregowe
struct catenary_anchor_card {
    std::string card;
    bool fixed { false };
    bool series { false };
    bool split { false };   // dwa stosy (lina i przewody osobno)
    std::string title;      // opis z danych (odmiany pokazane osobno, np. 0461-2x2)
};
// Only: puste - kotwienia całości; "messenger" / "contact" - samej liny / samych przewodów (przewody zakotwione osobno)
std::vector<catenary_anchor_card> catenary_anchor_devices( std::string_view Only = {} );
// katalog urządzeń naprężających (traction_tensioners.txt); nullptr, gdy go nie ma
catenary::tensioner_catalog const *catenary_scene_tensioners();
// zestawy izolatorów wysięgników do wyboru (wpis "insulators <zestaw>"): końcówki nazw części-izolatorów NNNN-<zestaw> wspólne dla
// co najmniej dwóch rodzin izolatorów, bez zwykłego -01 (dziś "25" - 25 kV; dojdą plastikowe). Po kolei alfabetycznie
std::vector<std::string> catenary_scene_insulator_sets();
// łańcuch, który kończy się tym kotwieniem (Start: na początku), -1 gdy żaden
int catenary_anchor_chain( std::size_t Index, bool &Start );
// dodaje kotwienie, składa je i przebudowuje łańcuchy, które go używają. zwraca numer
std::size_t catenary_anchor_add( std::string const &File, catenary::anchor const &Data );
// zmienia kotwienie (także przywraca usunięte) i przebudowuje łańcuchy, które go używają
bool catenary_anchor_update( std::size_t Index, catenary::anchor const &Data );
void catenary_anchor_remove( std::size_t Index );
std::string catenary_scene_new_anchor_name( std::string_view File );
// po zmianie temperatury powietrza: kotwienia złożone przy innej (różnica od 0,5 °C) składa od nowa, z przęsłami do nich
void catenary_scene_temperature();
// zmiana temperatury w grze i w edytorze (Jan 2026-12-05: wszystko naraz zamrażało grę): tylko zaznacza, przelicza catenary_scene_frame
void catenary_scene_temperature_later();
// elements of the catenary raised (lowered below 0) together, as the rails under them went: each with all its points
struct catenary_raise {
    enum class element { suspension, gantry, anchor };
    element kind { element::suspension };
    std::size_t index { 0 };
    double by { 0.0 };  // m
};
// Their data changes at once. What stands follows in catenary_scene_frame, a piece at a time: each of them and each span at them once,
// however many there are
void catenary_scene_raise( std::vector<catenary_raise> const &Raises );
// whether some of it is still to be put up again
bool catenary_scene_raising();
// what stands as one and can only go up or down as a whole: a pole with all its cantilevers and anchorings, a gantry of any number of spans
// with what hangs on it, pull-offs over many tracks with the pole their rope comes from
struct catenary_structure {
    std::vector<std::size_t> suspensions;
    std::vector<std::size_t> gantries;
    std::vector<std::size_t> anchors;
};
std::vector<catenary_structure> catenary_scene_structures_standing();
// co klatkę: łańcuchy i kotwienia czekające na nową temperaturę, najbliższe kamery najpierw, ok. 2 ms na klatkę; dalej niż 2 km od kamery
// czekają, aż podjedzie. Zwraca, ile przeliczono
std::size_t catenary_scene_frame( glm::dvec3 const &Camera );
// obrót wysięgnika podwieszenia na zawiasach od temperatury [stopnie, ze znakiem]; 0 poza łańcuchem z kotwieniem środkowym
double catenary_scene_swing( std::size_t Index );
// trójkąty łączników 33-0640, które rysuje łańcuch (przęsła naprężenia zwarte; do testów)
std::size_t catenary_chain_connectors( std::size_t Index );
// trójkąty połączeń 0642/0648 łańcucha (testy)
std::size_t catenary_chain_connections( std::size_t Index );
// trójkąty brył dołączonych do przęseł łańcucha (liny kotwień, uszynienia, łączniki; testy)
std::size_t catenary_chain_span_solids( std::size_t Index );
// odciągi słupa (Jan 2026-12-01) po ostatnim złożeniu: pary punktów zaczep na słupie - ucho na głowicy fundamentu, współrzędne scenerii.
// Anchor: kotwienie (własny słup), inaczej podwieszenie
std::vector<glm::dvec3> catenary_guy_ends( bool Anchor, std::size_t Index );
// podwieszenie, które stawia słup tego (pierwsze z wysięgników jednego słupa): jego "pole_lift" i odciągi liczą się dla słupa.
// Bez słupa albo spoza listy - Index
std::size_t catenary_scene_pole_owner( std::size_t Index );
// tekstura osprzętu dla wpisów bez własnej: siec_new, gdy jest w danych gry, inaczej dawna siec
std::string catenary_scene_fitting_skin();
// rozbiórka na słupie wpisu Index, jaka wychodzi z jego wyjątku i łańcuchów (0 - sieć jest ... 3 - sam słup)
int catenary_scene_dismantled( std::size_t Index );
// kołysanie luźnych wysięgników rozebranej sieci na wietrze (Wind - wiatr scenerii, m/s), co klatkę; zwraca, ile się kołysze
std::size_t catenary_scene_sway( double Dt, glm::dvec3 const &Camera, glm::dvec3 const &Wind );
// trójkąty zaślepki odłącznika z kartą i jego linek (testy)
std::size_t catenary_disconnector_solid_size( std::size_t Index );

// ---- bramki (wpisy "gantry" w pliku sieci): słupy i dźwigar; zwisy z wysięgnikami to zwykłe podwieszenia -----------------
std::size_t catenary_gantry_size();
catenary::gantry const *catenary_gantry_get( std::size_t Index );
std::string catenary_gantry_file( std::size_t Index );
std::size_t catenary_gantry_parts( std::size_t Index );
std::size_t catenary_gantry_add( std::string const &File, catenary::gantry const &Data );
// zmienia bramkę (także przywraca usuniętą) i wstawia jej modele od nowa
bool catenary_gantry_update( std::size_t Index, catenary::gantry const &Data );
void catenary_gantry_remove( std::size_t Index );
std::string catenary_scene_new_gantry_name( std::string const &File );
// końce spodu dźwigara bramki (każdy na mocowaniu swojego słupa), tam gdzie wiszą zwisy
// Second == nullptr: pojedynczy element dźwigara o długości Span od ściany pierwszego słupa
void gantry_beam_ends( catenary::gantry const &Data, catenary::gantry_mast const &First, catenary::gantry_mast const *Second, double Span, double *From, double *To );
