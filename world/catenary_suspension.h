// Sieć trakcyjna: wpisy podwieszeń (wysięgniki, zwisy, podwieszenia na bramkach) z pliku dołączanego dyrektywą "catenary"
// oraz rejestr konstrukcji wsporczych. Kod niezależny od reszty symulatora (C++17, tylko biblioteka standardowa).
#pragma once

#include <algorithm>
#include <array>
#include <map>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace catenary {

// odciąg prętowy słupa do ziemi (Jan 2026-12-01; tom 4 Katalogu ESN, karty 23-1540 / 33-1550 / 33-1560, z izolacją 13-1570 / 13-1580):
// dwa pręty z uchami M24 i nakrętką rzymską pośrodku, od słupa do głowicy fundamentu w ziemi. Na słupie stalowym ucho idzie wprost
// na sworzeń w otworze słupa (punkty "guy" słupa w traction_supports.txt), na pozostałych - obejma 1550 na opasce. Wpis (podwieszenie
// ze słupem albo kotwienie z własnym słupem, do kGuysMax razy):
// "guy <kierunek> <odległość> <wysokość> <nośność> <izolacja> <punkt>": kierunek w planie od osi słupa do głowicy, stopnie, 0 = +X
// scenerii, 90 = +Z; odległość w poziomie od ucha na słupie do ucha na głowicy (jak wymiar 8100 na karcie), m; wysokość głowicy względem domyślnej (główka szyny + pole_lift), m;
// nośność 22 albo 35 kN; izolacja 0/1 (tuleje izolacyjne); punkt na słupie 1..4 (punkty "guy" słupa), 0 = dobór
struct pole_guy {
    double heading { 0.0 };
    double distance { 8.10 };
    double height { 0.0 };
    int    load { 35 };
    bool   insulated { false };
    int    point { 0 };
};
inline constexpr std::size_t kGuysMax { 4 };
inline constexpr double kGuyDistance { 8.10 };          // 33-1550: w poziomie 8,10 m ±0,20
inline constexpr double kGuyRise { 7.10 };              // 33-1550 / 1540 / 1560: góra 7,10 m nad fundamentem
inline constexpr double kPoleLiftMax { 3.0 };           // pole_lift: najwyżej o tyle w górę albo w dół
inline constexpr double kMiddleGroundStep { 4.0 };      // middle_ground: próbki gruntu co tyle metrów (Jan 2026-12-03)
inline constexpr std::size_t kMiddleGroundMax { 60 };   // i najwyżej tyle na stronę (240 m)
// rozbiera wartości wpisu "guy" (6 liczb); false - błędne (Guy bez zmian)
bool parse_guy( std::vector<std::string> const &Values, pole_guy &Guy );
// wpis " guy ..." dla każdego odciągu (ze spacją na początku); pusty, gdy odciągów nie ma
std::string write_guys( std::vector<pole_guy> const &Guys );
// fundament wylewany słupa (Jan 2026-12-02): wykonanie 1-4 (model fundamentu z końcówką -0N: 01 szlak, 02 międzytorze, 03 peron
// niski, 04 peron wysoki) i tekstura 1-4 (_N), 0 - jak w danych słupa; wpis "foundation <wykonanie> <tekstura>"
inline constexpr int kFoundationVariants { 4 };
bool parse_foundation( std::vector<std::string> const &Values, int &Variant, int &Skin );
std::string write_foundation( int Variant, int Skin );
// fundament wylewany wyżej (+) albo niżej (−) względem słupa, m (Jan 2026-12-21): sam model fundamentu, słup i odciągi zostają.
// Wpis "foundation_lift <m>" (do ±kPoleLiftMax)

// numer konstrukcji wsporczej na tablicy numerowej (BN-69/9317-75, karta 23-0092; użytkownik 2026-12-17): kilometr linii i kolejny
// numer konstrukcji na nim - ID słupa, nie hektometr. Wpis "number <km> <kolejny> [manual]"; manual - wpisany ręcznie, edytor przy
// numerowaniu go nie zmienia. Bez wpisu (km < 0) - bez tablicy
struct pole_number {
    int  km { -1 };
    int  sequence { 0 };
    bool manual { false };
    bool set() const { return km >= 0 && sequence > 0; }
};
inline constexpr int kPoleNumberKmMax { 9999 };
inline constexpr int kPoleNumberMax { 999 };
// wartości wpisu "number"; false - zły zapis (Number bez zmian)
bool parse_pole_number( std::vector<std::string> const &List, pole_number &Number );
// " number <km> <kolejny> [manual]" albo nic
std::string write_pole_number( pole_number const &Number );

// jeden wpis "node <max> <min> <nazwa> suspension ... endsuspension"
struct suspension {
    std::string name;                       // nazwa wpisu
    double      range_max { 0.0 };          // zasięg widoczności jak w innych wpisach node
    double      range_min { 0.0 };
    std::string support;                    // nazwa wpisu node model z konstrukcją wsporczą
    int         card { 0 };                 // numer karty katalogowej schematu, np. 1110; 0 = dobór automatyczny
    int         execution { 0 };            // wykonanie z karty
    std::vector<std::string> messenger;     // przęsła, których linę nośną trzyma (0–2)
    std::vector<std::string> contact;       // przęsła, których przewód jezdny trzyma (dowolna liczba)
    std::string insulators;                 // zestaw podmian izolatorów; pusty = domyślny
    std::vector<std::pair<std::string, std::string>> overrides; // nadpisania pojedynczych ról: rola, część
    std::string skin;                       // wymienna tekstura całego wysięgnika (wszystkie jego części); pusta = domyślna z pliku
    std::string pole_skin;                  // wymienna tekstura słupa; pusta = domyślna typu słupa (traction_supports.txt)
    // punkty podane wprost, we współrzędnych scenerii: wpis bez konstrukcji wsporczej i bez przęseł.
    // "at" to oś przewodów jezdnych przy podwieszeniu, "attach" to pion przez zaczepy izolatorów (wysokość bez znaczenia),
    // "rope" to oś liny nośnej; bez niej lina jest nad przewodami na wysokości konstrukcyjnej schematu
    bool   has_at { false };
    bool   has_attach { false };
    bool   has_rope { false };
    double at[ 3 ] { 0.0, 0.0, 0.0 };
    double attach[ 3 ] { 0.0, 0.0, 0.0 };
    double rope[ 3 ] { 0.0, 0.0, 0.0 };
    // słup z katalogu wysięgników zamiast "attach": typ i punkt w osi słupa na wysokości główki szyny.
    // zaczepy izolatorów, mocowania i sam słup liczy wtedy exe
    bool   has_pole { false };
    std::string pole_type;
    double pole[ 3 ] { 0.0, 0.0, 0.0 };
    // parasol: dwa wpisy ze słupem i tą samą nazwą parasola to dwa wysięgniki na jednym słupie, po przeciwnych stronach.
    // słup stawia pierwszy z nich; mocowania regulowane (z połówką z nakrętkami) idą na wspólną wysokość
    std::string umbrella;
    // wysięgnik rozstawiony (konsola 4890; para wpisów z tą samą nazwą "umbrella" po tej samej stronie słupa albo jeden): punkt na osi
    // płaszczyzny wysięgnika przy słupie (oś słupa przesunięta wzdłuż toru do punktu mocowania na konsoli), "spread x y z"
    // słup stawia inny wpis w tym samym miejscu (trzeci wysięgnik przy rozstawionych, w osi słupa): ten tylko z niego korzysta
    bool   shared_pole { false };
    bool   above_pole { false };         // mocowania mogą wyjść ponad najwyższe położenie na słupie (uchwyt liny wyżej; słupy za niskie - tymczasowo)
    bool   no_y { false };               // bez podwieszenia Y przy tym słupie, choć typ sieci je przewiduje ("no_y"; użytkownik 2026-12-13)
    // górne mocowanie (odciągu) przesunięte w pionie względem karty, ±2,5 m (Jan 2026-10-26, ±0,5 → ±2,5 m 2026-11-18, wysięgniki rurowe): solver dobiera do niego
    // krótszą albo dłuższą rurę / pręt odciągu z tej samej rodziny części; wpis "stay_shift <m>"
    double stay_shift { 0.0 };
    // dolne mocowanie (ukośnika) przesunięte w pionie względem karty, ±2,5 m (Jan 2026-11-04, jak stay_shift): solver dobiera krótszą
    // albo dłuższą rurę ukośnika z tej samej rodziny części; wpis "strut_shift <m>"
    double strut_shift { 0.0 };
    // ręczny obrót wysięgnika na zawiasie wokół pionu, stopnie (Jan 2026-11-04), dodawany do obrotu od temperatury; dodatni - uchwyt
    // liny w stronę +X wysięgnika. Wpis "turn_by_hand <stopnie>" (do ±30°); bez zawiasu (wpis bez słupa) nic nie robi
    double turn_by_hand { 0.0 };
    // przechył słupa w poprzek toru (Jan 2026-10-19): słup razem z mocowaniami pochylony o tyle stopni w stronę toru (ujemny - od toru),
    // obrót wokół jego podstawy; wysięgnik składa się do przechylonych mocowań. Wpis "lean <stopnie>" (do ±10°, w edytorze ±1,5°, w trybie eksperta ±10°); parasole i rozstawione bez przechyłu
    double lean { 0.0 };
    // korekty wysięgnika z terenu (użytkownik 2026-11-18, tryb eksperta; karta zostaje, solver bierze je pod uwagę):
    // stay_gap - odstęp uchwytu odciągu 4070 od uchwytu głównego wzdłuż ukośnika wymuszony (zamiast doboru 0,10-0,30 m z kart),
    // metry, 0 = dobór solvera; wpis "stay_gap <m>"
    double stay_gap { 0.0 };
    // arms_spread - zestaw ramion złożony z członów (127x: dwa 6203-11 + 4110 na +-0,13 m wzdłuż toru): połowa rozstawu członów
    // wzdłuż toru, metry, 0 = z danych zestawu; wpis "arms_spread <m>"
    double arms_spread { 0.0 };
    // rope_shift - lina nośna (a za nią jej uchwyt na rurze) przesunięta poziomo wzdłuż wysięgnika, dodatnio w stronę konstrukcji,
    // metry; wpis "rope_shift <m>"
    double rope_shift { 0.0 };
    // cord_shift - obejma linki na wysięgu pomocniczym (6011, 6111) przesunięta wzdłuż niego, dodatnio w stronę konstrukcji, metry;
    // wpis "cord_shift <m>"
    double cord_shift { 0.0 };
    // cord_band - linka od obejmy na wysięgu pomocniczym idzie nie do uchwytu liny nośnej, tylko do opaski na ukośniku (zwis na
    // Brochowie, użytkownik 2026-11-18): część opaski i jej odległość od uchwytu głównego wzdłuż ukośnika (+ w stronę konstrukcji,
    // - za uchwyt), metry; pusta = jak w karcie. Wpis "cord_band <część> <m>"
    // stay_hole - otwór końcówki odciągu (4400), w który wchodzi sworzeń, liczony od ucha od 1; 0 = dobór solvera. Wpis "stay_hole <n>"
    int stay_hole { 0 };
    std::string cord_band;
    double cord_band_at { 0.0 };
    bool   has_spread { false };
    std::array<double, 3> spread { 0.0, 0.0, 0.0 };
    // odciąg sieci wielotorowy (karty 0315/0316, 0325/0326 - pośrednie): ten odciąg nie ma słupa, jego lina idzie dalej od odciągu
    // <nazwa> z sąsiedniego toru (pojedynczy: od jego liny nośnej, podwójny: dolna od uchwytu ramion, górna od liny nośnej).
    // Wpis "pull_from <nazwa>"; "attach" liczy wtedy exe
    std::string pull_from;
    // odgromnik rożkowy na słupie (karty 0681/0683/0684, model 7310 wg słupu - wpis "arrester" słupa w traction_supports.txt):
    // przy szczycie słupa, od strony toru, linka 9812-6 łukiem do liny nośnej. Wpis "arrester <m>": o tyle niżej od położenia
    // domyślnego (0 = domyślne). Bez wpływu na prąd (sam model)
    bool   arrester { false };
    double arrester_drop { 0.0 };
    // odgromnik na drugiej stronie słupa (od toru), razem z linką i przyłączem obrócony wokół osi słupa jak wysięgnik uszynienia "away"
    // (użytkownik 2026-11-22). Wpis "arrester_away" za "arrester"
    bool   arrester_away { false };
    // linka odgromnika do liny uszynienia grupowego (Jan 2026-12-06: opcja tylko na słupach z "arrester_earth" w traction_supports.txt -
    // betonowych; na stalowych jej nie ma), zacisk tyle m od słupa wzdłuż liny. Wpis "arrester_earth_at <m>" za "arrester"; bez wpisu -
    // bez linki
    bool   arrester_earth { false };
    double arrester_earth_at { 0.30 };
    // uchwyt linki odgromnika na linie nośnej (Jan 2026-12-06): tyle m od słupa w planie; ujemne - w przęśle po drugiej stronie słupa
    // (np. żeby linka minęła coś po tej stronie). Wpis "arrester_lead_at <m>" za "arrester"; bez wpisu 1 m w przęśle za słupem
    double arrester_lead_at { 1.0 };
    // rozbiórka sieci na tym słupie (użytkownik 2026-11-23): -1 - jak łańcuch, 0 - kompletny, 1 - bez drutów, 2 - rozkradziony,
    // 3 - sam słup, 4 - w budowie (wysięgnik kompletny, odciąg pomocniczy podwiązany pod ukośnikiem, drutów jeszcze nie ma). Wpis
    // "dismantled intact|wires|looted|poles|construction|messenger_only|bare"; bez wpisu - jak łańcuch. 6 - goły słup albo zwis, bez
    // mocowań ("bare", użytkownik 2026-12-17: nietypowe konstrukcje z terenu); same mocowania - "poles", z izolatorami - z "dismantled_insulators"
    int    dismantled { -1 };
    // ustawienia rozbiórki na tym słupie (użytkownik 2026-11-24): odciąg pomocniczy -1 - jak wypadnie (rozkradziona - losowo), 0 - zwisa,
    // 1 - zdjęty ("dismantled_steady hang|off"); izolatory zwisające z mocowań, gdy wysięgnik zdjęty: 0 - żadne, 1 - ukośnika, 2 - odciągu,
    // 3 - oba ("dismantled_insulators strut|stay|both"); obrót luźnego wysięgnika na zawiasach w stopniach, ±75 ("dismantled_turn <st>");
    // bez wpisu - losowy
    int    dismantled_steady { -1 };
    int    dismantled_insulators { 0 };
    bool   has_dismantled_turn { false };
    double dismantled_turn { 0.0 };
    // izolator ukośnika zwisający z zawiasu: odchylenie od pionu w płaszczyźnie zawiasu, + od słupa (użytkownik 2026-11-24: pionowo
    // wchodził w mocowanie); ±75, bez wpisu 30 od słupa ("dismantled_tilt <st>")
    bool   has_dismantled_tilt { false };
    double dismantled_tilt { 30.0 };
    // wskaźnik sieci trakcyjnej We (Ie-1) na wysięgniku (użytkownik 2026-11-30, karta 13-2100 BPKiUI Łódź): tablica w płaszczyźnie
    // wysięgnika, dolny róg w obejmie 4210-2 na wysięgu pomocniczym, górny w uchwycie 4760-1 na ukośniku, tam gdzie odstęp między nimi
    // pasuje. Wpis "sign <wskaźnik> [<wariant tekstury od 1>] [back] [above]": wskaźnik z kSigns, back - lico w drugą stronę (-X wysięgnika
    // zamiast +X); bez wpisu - bez wskaźnika
    std::string sign;
    int    sign_skin { 1 };
    bool   sign_back { false };
    // nad ukośnikiem, do odciągu ukośnika (dopisek "above"; Jan 2026-12-06: katalogowego, pod ukośnikiem, w terenie prawie nie ma):
    // dół w uchwycie 4760-01 na ukośniku, góra na rurze odciągu w drugim, na pręcie odciągu płaskownik zagięty w hak
    bool   sign_above { false };
    // drugi wskaźnik, licem w drugą stronę niż pierwszy (użytkownik 2026-12-17: wskaźniki po obu stronach wysięgnika, niezależne od
    // siebie, każdy pod ukośnikiem albo nad nim): wpis "sign2 <wskaźnik> [<wariant>] [above]"; w tym samym miejscu co pierwszy -
    // na jednym płaskowniku, tyłem do niego. Bez pierwszego - sam, licem w -X wysięgnika (jak pierwszy z "back")
    std::string sign2;
    int    sign2_skin { 1 };
    bool   sign2_above { false };
    // słup wyżej (+) albo niżej (−) względem główki szyny, m (Jan 2026-12-01; słup na nasypie / w wykopie): model słupa i fundamentu,
    // wierzch i najwyższe mocowanie idą o tyle, wysięgnik dalej na wysokości przewodów. Wpis "pole_lift <m>" (do ±kPoleLiftMax);
    // tylko wpis, który stawia słup
    double pole_lift { 0.0 };
    pole_number number;                 // tablica numerowa słupa (tylko wpis, który słup stawia)
    // odciągi słupa do ziemi (pole_guy); tylko wpis, który stawia słup
    std::vector<pole_guy> guys;
    // wykonanie i tekstura fundamentu wylewanego (parse_foundation); tylko wpis, który stawia słup
    int foundation_variant { 0 };
    int foundation_skin { 0 };
    double foundation_lift { 0.0 };     // fundament wylewany wyżej / niżej względem słupa ("foundation_lift")
};

// wskaźniki We do zawieszenia na wysięgniku: nazwa we wpisie, model (względem katalogu modeli), warianty tekstury (zużycie)
struct sign_kind {
    char const *name;
    char const *model;
    std::array<char const *, 3> skins;
    double romb;        // m, wysokość rombu z modelu (zero modelu w dolnym rogu): we1 - we4 0,693, we8 - we9 0,762
    double height;      // m, wysokość całej tablicy - z tabliczką nad rombem (b, c)
    double back;        // m, tył tablicy za zerem modelu (lico w drugą stronę)
};
inline constexpr std::array<sign_kind, 11> kSigns { {
    { "we1", "pkp/wskazniki/we1", { "pkp/wskazniki/we1", nullptr, nullptr  }, 0.693, 0.693, 0.0065 },
    { "we2a", "pkp/wskazniki/we2a", { "pkp/wskazniki/we2", nullptr, nullptr  }, 0.693, 0.693, 0.0065 },
    { "we3a", "pkp/wskazniki/we3a", { "pkp/wskazniki/we3", nullptr, nullptr  }, 0.693, 0.693, 0.0065 },
    { "we4a", "pkp/wskazniki/we4a", { "pkp/wskazniki/we4", nullptr, nullptr  }, 0.693, 0.693, 0.0065 },
    { "we4b", "pkp/wskazniki/we4b", { "pkp/wskazniki/we4", nullptr, nullptr  }, 0.693, 0.942, 0.0065 },
    { "we4c", "pkp/wskazniki/we4c", { "pkp/wskazniki/we4", nullptr, nullptr  }, 0.693, 0.942, 0.0065 },
    { "we8a", "pkp/wskazniki/we8a", { "pkp/wskazniki/we8_1", "pkp/wskazniki/we8_2", nullptr  }, 0.762, 0.762, 0.0 },
    { "we8b", "pkp/wskazniki/we8b", { "pkp/wskazniki/we8_1", "pkp/wskazniki/we8_2", nullptr  }, 0.762, 0.916, 0.0 },
    { "we8c", "pkp/wskazniki/we8c", { "pkp/wskazniki/we8_1", "pkp/wskazniki/we8_2", nullptr  }, 0.762, 0.916, 0.0 },
    { "we9a", "pkp/wskazniki/we9a", { "pkp/wskazniki/we9_1", "pkp/wskazniki/we9_2", "pkp/wskazniki/we9_3"  }, 0.762, 0.762, 0.0 },
    { "we9b", "pkp/wskazniki/we9b", { "pkp/wskazniki/we9_1", "pkp/wskazniki/we9_2", "pkp/wskazniki/we9_3"  }, 0.762, 0.916, 0.0 },
} };
inline sign_kind const *sign_named( std::string_view const Name ) {
    for( auto const &kind : kSigns ) { if( Name == kind.name ) { return &kind; } }
    return nullptr;
}
inline int sign_skins( sign_kind const &Kind ) {
    return static_cast<int>( std::ranges::count_if( Kind.skins, []( char const *Skin ) { return Skin != nullptr; } ) );
}

// rozbiórka: nazwy stanów w pliku (0..3) i odczyt; -1 - nie ma takiej nazwy
char const *dismantled_name( int State );
int dismantled_of( std::string_view Name );
// rozbiórka kotwienia (wpis "dismantled" kotwienia, 0..4): intact, cut, looted, gone, construction; -1 - nie ma takiej nazwy
std::string anchor_wreck_name( int State );
int anchor_wreck_of( std::string const &Name );

// łańcuch sieci: kolejne przęsła między podwieszeniami z listy (od kotwy do kotwy), wpis
// "node <max> <min> <nazwa> chain ... suspensions <nazwy podwieszeń> endchain". Exe robi z niego zwykłe przęsła (TTraction):
// przęsło k idzie od podwieszenia k do k+1, przewód jezdny przez punkty "at", lina nośna przez punkty "rope"
struct chain {
    std::string name;                       // nazwa łańcucha; przęsła dostają nazwy <nazwa>_<numer od 1>
    double      range_max { -1.0 };
    double      range_min { 0.0 };
    std::string power;                      // zasilacz (jak w node traction)
    double      voltage { 3000.0 };         // napięcie nominalne, V
    double      current { 4500.0 };         // prąd maksymalny, A
    double      resistivity { 0.01 };       // jak w node traction (0,01 = wartość domyślna scenerii)
    std::string material { "cu" };          // cu, al
    double      thickness { 3.0 };          // grubość rysowanego drutu (rysowanie bez typu sieci)
    int         state { 0 };                // stan drutów: 0 nowe, 2 przejściowe, 1 zaśniedziałe
    std::string type;                       // symbol typu sieci, np. YwsC120-2C
    std::array<double, 4> hangers { 0.4, 4.0, 3.0, 0.04 }; // jak w node traction: najniższy wieszak, odstęp, liczba drutów, odstęp drutów
    std::string parallel;                   // przęsło bieżni wspólnej (jak "parallel" w node traction); puste = brak
    // kotwienia (wpisy "anchor") przed pierwszym i za ostatnim podwieszeniem; puste = brak
    std::string anchor_start;
    std::string anchor_end;
    // przewody jezdne zakotwione osobno (inne kotwienie, zwykle na innym słupie; 0404 albo przewody rozdzielonego): wtedy
    // anchor_start/anchor_end trzyma samą linę nośną (0405, lina rozdzielonego). Puste = całość na anchor_start/anchor_end
    std::string anchor_start_contact;
    std::string anchor_end_contact;
    // kotwienie środkowe (karty 63-0406 / 0408): podwieszenie, przy którym lina kotwienia środkowego jest zaciśnięta na linie nośnej,
    // i karta (0406 z izolacją, 0408 bez); lina idzie do słupów sąsiednich podwieszeń. Puste = brak
    std::string middle;
    std::string middle_device { "0406" };
    std::array<double, 2> middle_heights { 0.0, 0.0 };  // uchwyty liny kotwienia na słupach przed i za (nad główką); 0 = lina nośna sąsiada
    // kotwienie środkowe łańcucha rozebranego (Jan 2026-11-24, "middle_dismantled intact|cut|looted|gone|construction", nazwy jak
    // w kotwieniu): 0 lina została - zwisa z urządzenia na sąsiednim słupie i leży na ziemi, 1 ucięta przy urządzeniu (krótka
    // końcówka), 2 same uchwyty do słupa, 3 nic, 4 w budowie (urządzenia bez łańcuchów do liny i bez liny); -1 wg łańcucha
    int         middle_dismantled { -1 };
    // grunt pod liną kotwienia środkowego, która została i leży (Jan 2026-12-03, "middle_ground <n> <h1> ... <hn> <m> <h1> ... <hm>":
    // przed i za środkowym): wysokości nad główką szyny przy słupie sąsiada co kMiddleGroundStep w poziomie od słupa sąsiada w stronę
    // środkowego (pierwsza pod urządzeniem), wpisywane w edytorze z gruntu scenerii; między próbkami liniowo, za ostatnią jak ostatnia.
    // Pusta strona - 0,50 m pod główką jak dotąd
    std::array<std::vector<double>, 2> middle_ground;
    // tekstura urządzeń kotwienia środkowego (Jan 2026-11-25, "middle_skin <tekstura>", siec_trakcyjna/siec*); pusta - domyślna osprzętu
    std::string middle_skin;
    // lina nośna z innego podwieszenia niż przewody jezdne (wysięgniki rozstawione na konsoli 4890, wysięgnik samej liny przy
    // odciągu przewodów): w punkcie łańcucha <podwieszenie z listy> przewody idą przez jego "at", lina przez "rope" podwieszenia
    // <trzymające linę>. Wpis "messenger_from <z listy> <trzymające linę>", przed "suspensions"
    std::vector<std::pair<std::string, std::string>> messenger_from;
    // izolatory sekcyjne: w przęśle za podwieszeniem "after", rodzaj "resin" (żywiczny; na jeden albo dwa przewody wg typu sieci) albo
    // "ceramic"; przęsła za nim zasila "power" (puste - zasilacz łańcucha). Domyślnie w połowie przęsła, "at" - odległość od podwieszenia
    // "after" wzdłuż przęsła w metrach (Jan 2026-10-30: do przestawiania). Wpis "insulator <podwieszenie> <rodzaj> <zasilacz|-> [at <m>]"
    // [skin <tekstura>] [name <nazwa>] przed "suspensions"
    struct section_insulator {
        std::string after;
        std::string kind { "resin" };
        std::string power;
        double at { -1.0 };     // m od podwieszenia "after"; ujemne - w połowie przęsła
        // tekstura (Jan 2026-12-02, "skin <tekstura>" po "at", siec_trakcyjna/siec_*): pusta - wg stanu drutów łańcucha ("state":
        // nowe - siec_new, przejściowe - siec_used, zaśniedziałe - siec_old); z wpisem - np. izolator wymieniony na nowy
        std::string skin;
        // nazwa do odróżniania na liście (użytkownik 2026-12-13, "name <nazwa>" na końcu wpisu); pusta - bez nazwy, jak dotąd
        std::string name;
    };
    std::vector<section_insulator> insulators;
    // druga sieć wysięgnika (Jan 2026-10-30, przęsła naprężenia: 102x - druga lina i drugi przewód, 117x/118x, 0115/0116, 0135/0136,
    // 0155/0156 - drugi przewód, 0120, 120x - dwa przewody): w punkcie łańcucha <podwieszenie z listy> przewód idzie przez drugi
    // uchwyt przewodu wysięgnika (wire_b albo second_wire), lina przez drugi uchwyt liny (messenger_clamp_b); bez niego - z wysięgnika
    // samej liny (messenger_from) albo swobodnie (prosto między sąsiednimi punktami liny). Wysięgnik składa łańcuch, który ma to
    // podwieszenie jako zwykłe. Wpis "second_net <z listy>", przed "suspensions"
    std::vector<std::string> second_net;
    // izolowane przęsło naprężenia (karty 0060/0062/0078: „w przęśle izolowanym - izolatory”): izolatory w przewodach i linie
    // schodzących do kotwienia na początku / końcu łańcucha, przy słupie krzyżowym. Wpis "isolated start|end [at <m>]", przed
    // "suspensions"; "at" - odległość izolatorów od słupa krzyżowego wzdłuż przęsła (użytkownik 2026-11-22: przesuwane jak izolator
    // sekcyjny), bez niego domyślna
    std::array<bool, 2> isolated { false, false };
    std::array<double, 2> isolated_at { -1.0, -1.0 };   // m od słupa krzyżowego; ujemne - domyślnie
    // izolatory izolowanego przęsła naprężenia bez rysowania (użytkownik 2026-12-13: na szlaku na odejściu do kotwy nie ma się już gdzie
    // zewrzeć): przęsło dalej izolowane, bez izolatorów i przerwy w drutach. Wpis "isolated start|end [at <m>] hidden"
    std::array<bool, 2> isolated_hidden { false, false };
    // bieżnia wspólna ustawiona ręcznie dla jednego przęsła (Jan 2026-11-04, rozjazdy: pantograf szuka wtedy co chwilę najniższego
    // przewodu nad sobą zamiast trzymać się przewodu uciekającego do kotwienia): przęsło za podwieszeniem <nazwa> albo "start"
    // (przęsło od kotwienia początkowego), on = zawsze, off = nigdy; bez wpisu - wykrywane samo. Wpis "shared <nazwa|start> on|off",
    // przed "suspensions"
    std::vector<std::pair<std::string, bool>> shared;
    // połączenia elektryczne bezpośrednie z innym łańcuchem tego pliku (karty 33-0642 równoległe i 33-0648 rozjazdowe; użytkownik
    // 2026-11-22: „przy rozjazdach też są takie łączki”): w przęśle za podwieszeniem "after", "at" m od niego wzdłuż przęsła (ujemne -
    // 1,5 m), linka z przewodu tego łańcucha przez jego linę łukiem na linę drugiego i "S" do jego przewodu. Wpis
    // "connection <podwieszenie> 0642|0648 <łańcuch> [at <m>]", przed "suspensions"; 0650 / 0652 - z przewodem rozdzielczym 3 kV
    // (wpis uszynienia z przewodem "feeder" tego pliku, karta 0639): <łańcuch> to nazwa tego wpisu
    struct connection {
        std::string after;
        std::string card { "0648" };
        std::string other;
        double at { -1.0 };
    };
    std::vector<connection> connections;
    // rozbiórka (użytkownik 2026-11-23, linie z rozebraną siecią): 0 - sieć jest, 1 - bez drutów (wysięgniki zostały), 2 - rozkradziona
    // (bez drutów, losowo bez odciągów pomocniczych albo całych wysięgników), 3 - same słupy. Bez drutów łańcuch nie ma przęseł: ani
    // drutów, ani styku z pantografem, ani prądu; kotwienia i odciągi sieci też nie. Wpis "dismantled wires|looted|poles", przed
    // "suspensions"; słup może mieć swój wyjątek
    int dismantled { 0 };
    // 5 - sama lina nośna (Jan 2026-12-06, "dismantled messenger_only"): lina zakotwiona, bez przewodów jezdnych, wysięgniki jak w budowie
    // (odciąg pomocniczy podwiązany albo zdjęty: "dismantled_steady off" słupa); wieszaki na linie wiszą bez przewodu, chyba że
    // "dismantled_hangers off". Kotwienia - jak w budowie (bez ciężarów), z ciężarami - wpis kotwienia "dismantled intact"
    bool dismantled_hangers { true };
    std::vector<std::string> suspensions;   // nazwy podwieszeń z tego samego pliku, po kolei
    // za krótki na przęsło: bez podwieszeń albo jedno bez kotwienia (Jan 2026-12-06: przęsło naprężenia czterosłupowe - sieć
    // wychodząca ma na początku tylko kotwienie i jeden słup krzyżowy)
    bool too_short() const { return suspensions.empty() || ( suspensions.size() < 2 && anchor_start.empty() && anchor_end.empty() ); }
};

// podwieszenie, które trzyma linę nośną łańcucha w punkcie Listed (samo Listed, gdy nie ma wpisu messenger_from)
std::string const &messenger_holder( chain const &Chain, std::string const &Listed );

// kotwienie ciężarowe (urządzenie naprężające z pliku traction_tensioners.txt) na słupie kotwowym, wpis
// "node <max> <min> <nazwa> anchor device <karta> network <symbol typu> pole <słup> x y z [on <podwieszenie>] [file <plik>] toward x y z distance <m>
//  [color <kolor>] [top_color <kolor>] [elongation <m>] [missing <n>] [ground <m>] [height <m>] [rope_height <m>] [insulators <rodzaj>] [guide new|old]
//  [dismantled intact|cut|looted|gone|construction] [dismantled_weights guide|scattered|scrapped] [dismantled_lift <m>] [skin <tekstura>] endanchor".
// pole: oś słupa na wysokości główki szyny; toward: punkt, z którego przychodzą druty (urządzenie leży w tym kierunku od
// słupa); distance: odległość od kotwienia środkowego albo stałego. Łańcuch przypina się do niego "anchor_start/anchor_end",
// a ostatnie przęsło (bez wieszaków) kończy się na uchwytach krańcowych urządzenia
struct anchor {
    std::string name;
    double      range_max { 1000.0 };
    double      range_min { 0.0 };
    std::string device { "0461" };
    std::string network;                    // symbol typu sieci (traction_<symbol>.txt): numer typu i liczba przewodów jezdnych
    std::string pole_type;
    double      pole[ 3 ] { 0.0, 0.0, 0.0 };
    std::string on;                         // kotwienie na istniejącym słupie: nazwa podwieszenia (z tego pliku albo z "file"), którego słup to
                                            // jest; słupa nie stawia, typ i punkt bierze z tamtego wpisu (pole tylko zapasowo)
    std::string gantry;                     // kotwienie na nodze bramki (wpis "gantry <bramka> <1|2>"): bramka z tego pliku i jej słup
    int         mast { 0 };                 // (0, 1); słupa nie stawia, typ i punkt z bramki (pole tylko zapasowo)
    // słup "on" albo bramka "gantry" w innym pliku sieci (użytkownik 2026-12-16: sieć podzielona na pliki kotwi się do słupów, które
    // już stoją w sąsiednim pliku), ścieżka jak w dyrektywie "catenary"; puste - plik kotwienia. Wpis "file <ścieżka>"
    std::string file;
    std::array<double, 3> toward { 0.0, 0.0, 0.0 };
    double      distance { 700.0 };
    std::string color;
    std::string top_color;
    double      elongation { 0.0 };
    int         missing { 0 };
    double      ground { -0.50 };
    double      height { 0.0 };              // oś rolek nad główką szyny; 0 = z tablicy montażowej (6,70). Kotwienie stałe: przewody
    double      rope_height { 0.0 };         // kotwienie stałe: uchwyt liny nośnej nad główką szyny; 0 = jak przy ostatnim słupie
    // całe mocowanie wyżej (+) albo niżej (−) o tyle metrów względem wysokości wyżej (Jan 2026-12-21: dwa kotwienia na jednym słupie
    // od tej samej strony, jedno nad drugim), wpis "shift <m>"; 0 = jak dotąd
    double      shift { 0.0 };
    // izolatory w łańcuchach do drutów: puste = auto (rolkowe ESN-2025 na obu przy drutach zaśniedziałych, inaczej żywiczne 7150),
    // "new" żywiczne, "old" rolkowe na obu, "messenger" rolkowy tylko na linie nośnej, "contact" rolkowe tylko na przewodach
    std::string insulators;
    // prowadnica ciężarów: false = rurowa 5070 z pierścieniem na stosie, true ("guide old") = stara 0454 (pierścienie 5060, pręty 5050)
    bool        old_guide { false };
    // zabezpieczenie przeciwzerwaniowe 4600 obrócone ramionami do góry (Jan 2026-12-21: dwa kotwienia na słupie z odciągami po obu
    // stronach, ramiona w dół wchodziły w odciąg); wpis "safety up"
    bool        safety_up { false };
    // rozbiórka (Jan 2026-11-24), tylko gdy łańcuch z tym kotwieniem jest rozebrany ("dismantled" > 0): "dismantled intact|cut|looted|gone|
    // construction" - 0 całe (ciężary wiszą, druty ucięte tuż za uchwytami), 1 ucięte (stos ciężarów na ziemi, końcówki drutów),
    // 2 rozkradzione (tylko to, co przykręcone wprost do słupa), 3 nic, 4 w budowie (uchwyty, rolki i dźwignia, bez ciężarów i łańcuchów
    // do drutów); -1 (bez wpisu) - wg łańcucha: wires - całe albo ucięte losowo, looted - rozkradzione, poles - nic, construction - w budowie.
    // Ciężary przy uciętym ("dismantled_weights guide|scattered|scrapped"): 0 zsunięte po prowadnicy do jej dołu (bez niej na ziemię),
    // 1 rozsypane u stopy słupa, 2 rozsypane, a stal na złomie (zostają ciężary i uchwyty do słupa)
    int         dismantled { -1 };
    int         dismantled_weights { 0 };
    // rozsypane ciężary wyżej (+) albo niżej (−) o tyle metrów, ±1 (Jan 2026-11-25: na nasypie część wystaje, na peronie - model, którego
    // edytor nie bierze za grunt), "dismantled_lift <m>"
    double      dismantled_lift { 0.0 };
    std::string skin;
    // własny słup kotwowy (bez "on" i "gantry"): wysokość względem główki szyny i odciągi do ziemi, jak w podwieszeniu ("pole_lift",
    // "guy"). Edytor przy stawianiu kotwienia dodaje odciąg w przedłużeniu kotwienia (na istniejącym słupie - do jego podwieszenia)
    double      pole_lift { 0.0 };
    pole_number number;                     // tablica numerowa własnego słupa kotwowego
    std::vector<pole_guy> guys;
    int         foundation_variant { 0 };   // fundament wylewany własnego słupa, jak w podwieszeniu ("foundation")
    int         foundation_skin { 0 };
    double      foundation_lift { 0.0 };    // i jego przesunięcie w pionie względem słupa ("foundation_lift")
};

// bramka: dwa słupy i dźwigar między nimi, wpis
// "node <max> <min> <nazwa> gantry beam <dźwigar> level low|high side 1|-1 mast <słup> x y z mast <słup> x y z endgantry".
// Punkty to osie słupów na wysokości główki szyny; dźwigar biegnie od pierwszego do drugiego, na prześwicie dolnego albo górnego
// mocowania pierwszego słupa, przesunięty wzdłuż toru o offset słupa na stronę "side". Zwisy z wysięgnikami to zwykłe podwieszenia
// ze "pole <zwis> x y z" (punkt w spodzie dźwigara).
// Pojedynczy element dźwigara (wspornik na jednym słupie przelotowym, np. 3017-3025): "mast <słup> x y z tip x y z" -
// masts[1] puste, points[1] to punkt w kierunku końca wspornika
struct gantry {
    std::string name;
    double      range_max { 1000.0 };
    double      range_min { 0.0 };
    std::string beam;
    bool        high { false };             // górne mocowanie dźwigara
    // dźwigar obrócony o 180 stopni wokół pionu przez swój środek, słupy na miejscu (Jan 2026-12-20; wpis "reversed", tylko
    // dźwigar między dwoma słupami); bez wpisu dźwigar jak dotąd
    bool        reversed { false };
    int         side { 1 };
    std::array<std::string, 2> masts;
    double      points[ 2 ][ 3 ] { { 0.0, 0.0, 0.0 }, { 0.0, 0.0, 0.0 } };
    std::string skin;
    // odciągi prętowe nóg bramki do ziemi (Jan 2026-12-03; "guy <słup 1|2> <sześć liczb jak w podwieszeniu>", do kGuysMax na słup):
    // tylko ręcznie, na obejmie 1550 (słupy bramek nie mają w danych otworów); bez wpisu bramka jak dotąd
    std::array<std::vector<pole_guy>, 2> guys;
    pole_number number;                     // tablica numerowa bramki: na obu nogach, od wewnątrz
};

// uszynienie grupowe (karta 0805, Jan 2026-10-25): lina uszynienia po konstrukcjach wsporczych, niezależna od sieci. Wpis
// "node <max> <min> <nazwa> earthing poles <podwieszenia> endearthing": na słupach tych podwieszeń (po kolei) uchwyty 6120 na górze
// słupa (wykonanie z danych słupa - "earthing" w traction_supports.txt), lina przez ich punkty "wire"
// ustawienia uchwytu na jednym słupie (wpis "holder <podwieszenie> [arm] [away] [raise <m>]" za listą słupów, tylko dla słupów,
// które coś zmieniają; Jan 2026-11-08): arm - wysięgnik przewodu uszyniającego 6130 (karta 0806) zamiast uchwytu 6120, away - uchwyt
// albo wysięgnik obrócony od toru (na tylnej ścianie słupa), raise - przesunięcie w pionie od położenia domyślnego (ujemne w dół)
// shift - zwis bramki: przesunięcie uchwytu 6840 wzdłuż dźwigara od osi zwisu (Jan 2026-11-09); nojumper - bez przyłącza 13-0885
// (linki od liny do konstrukcji; domyślnie na każdym słupie)
// longer - wysięgnik dłuższy (6131 zamiast 6130; wpis "long" wysięgnika w traction_supports.txt; Jan 2026-11-16); na zwisie bramki
// arm - wysięgnik 6132 na dźwigarze zamiast uchwytu 6840
// przewód wzmacniający (Jan 2026-11-16): feeder_arm - wysięgnik inny niż domyślny linii (np. 4920 zamiast 4910; wpis "feeder_arm
// <nazwa>"), fresh - uchwyt na nowym izolatorze (0301-051 zamiast -05 itd.; "new"); away - tu: do toru (domyślnie przewód od toru)
struct earthing_holder {
    std::string pole;
    std::string feeder_arm;
    std::string lpn_model;                  // LPN: model na tym słupie zamiast domyślnego (przelotowy / odporowy na końcach sekcji)
    std::string skin;                       // tekstura części na tym słupie (siec_trakcyjna/siec_*); pusta - sekcji albo wysięgnika słupa
    bool        fresh { false };
    bool        arm { false };
    bool        longer { false };
    bool        away { false };
    double      raise { 0.0 };
    double      shift { 0.0 };
    bool        nojumper { false };
    // słup bez uchwytu (użytkownik 2026-11-30: w przęsłach naprężenia PKP nie wszędzie dało wysięgnik / mocowanie): lina idzie od
    // uchwytu poprzedniego słupu do następnego, do tego słupa tylko przyłącze 13-0885 z liny. Wpis "holder <słup> bare"; końce sekcji
    // zawsze z uchwytem
    bool        bare { false };
    // zwiernik (ogranicznik niskonapięciowy 7360) na słupie końca sekcji z kotwieniem, przewód 9845-7 od zacisku końcowego do niego, z niego
    // po słupie (uchwyty 6830) w ziemię i do szyny (karty 23-0891 - bliższy tok, 0892 - dalszy; Jan 2026-12-05). Wpis "limiter near|far";
    // 0 - bez, 1 - bliższy tok, 2 - dalszy
    int         limiter { 0 };
    // przyłącze 13-0885 przesunięte wzdłuż liny od miejsca domyślnego, ±1 m (Jan 2026-12-05: przy wysięgniku 6130 linka wchodziła w niego);
    // wpis "jumper_shift <m>"
    double      jumper_shift { 0.0 };
    bool plain() const { return limiter == 0 && jumper_shift == 0.0 && feeder_arm.empty() && lpn_model.empty() && skin.empty() && false == fresh && false == arm && false == longer && false == away && raise == 0.0 && shift == 0.0 && false == nojumper && false == bare; }
};

// sekcja uszynienia grupowego (Jan 2026-11-09): "from <podwieszenie> to <podwieszenie>" - słupy pomiędzy wyznacza exe po przęsłach
// łańcuchów (wstawiony / usunięty słup łańcucha sam wchodzi do sekcji); "start" / "end" - rodzaj końca: anchor (kotwienie z izolacją
// 13-0491), plain (bez izolacji 13-0492), split (punkt izolujący 13-0493 w przęśle do następnej sekcji); brak - lina kończy się
// na uchwycie. Stary zapis "poles <lista>" (słupy wprost) dalej czytany
// nazwy stanów lin sekcji uszynienia / przewodu wzmacniającego / LPN we wpisie ("wires <nazwa>"), w kolejności stanów drutów sieci
inline constexpr std::array<char const *, 4> kEarthingWires { "new", "worn", "black", "tarnished" };
// numer stanu z nazwy; -1 - nieznana
inline int earthing_wires_state( std::string_view const Name ) {
    for( std::size_t k = 0; k < kEarthingWires.size(); ++k ) { if( Name == kEarthingWires[ k ] ) { return static_cast<int>( k ); } }
    return -1;
}

struct earthing {
    std::string name;
    double      range_max { 1000.0 };
    double      range_min { 0.0 };
    std::string from;                       // sekcja: pierwszy i ostatni słup (puste - lista "poles")
    std::string to;
    std::string start;                      // rodzaje końców: anchor, plain, split albo puste
    std::string end;
    std::string line;                       // przewód (wpis earthing_line, "line <nazwa>"); pusty - pierwszy (AFL120 uszynienia)
    bool section() const { return false == from.empty() && false == to.empty(); }
    std::vector<std::string> poles;
    std::vector<earthing_holder> holders;   // tylko słupy z ustawieniami innymi niż domyślne
    std::string skin;
    // stan lin / kabli sekcji (użytkownik 2026-11-29, "wires new|worn|black|tarnished"): kolor jak drutów sieci aluminiowej w tym stanie
    // (traction_materials.txt); -1 - bez wpisu, dotychczasowy kolor zmatowiałego AFL
    int wires { -1 };
    // ustawienia uchwytu na słupie (podwieszeniu) o tej nazwie; domyślne, gdy nie ma wpisu
    earthing_holder holder( std::string_view const Pole ) const {
        for( auto const &item : holders ) { if( item.pole == Pole ) { return item; } }
        earthing_holder plain; plain.pole = Pole; return plain;
    }
    // zapisuje ustawienia słupa (domyślne usuwają wpis)
    void set_holder( earthing_holder const &Holder ) {
        std::erase_if( holders, [ &Holder ]( earthing_holder const &H ) { return H.pole == Holder.pole; } );
        if( false == Holder.plain() ) { holders.push_back( Holder ); }
    }
};

// zawartość pliku podwieszeń
// odłącznik sieci (plan zasilania, etap E; na razie bez modelu - sam stan w obwodzie prądu): łączy dwa punkty łańcuchów
// (punkt łańcucha = podwieszenie z jego listy), np. obie strony izolatora sekcyjnego (podwieszenie przed nim i następne) albo
// dwie sieci granicy zasilania (przęsło naprężenia). Stan: closed - połączone, open - przerwa, earthed - przerwa, a strona "to"
// zwarta z szynami (odłącznik ze stykiem uszyniającym). Wpis
// "node <max> <min> <nazwa> disconnector number <nr> state closed|open|earthed from <łańcuch> <podwieszenie> to <łańcuch> <podwieszenie> enddisconnector"
struct disconnector {
    std::string name;
    double range_max { -1.0 };
    double range_min { 0.0 };
    std::string number;                     // numer z planu sekcjonowania (np. 19, 101, 10 - zasilaczowy); pusty - bez numeru
    int state { 0 };                        // 0 - zamknięty, 1 - otwarty, 2 - uszyniony
    std::string from_chain;
    std::string from_point;
    std::string to_chain;
    std::string to_point;                   // "to cable -": kabel zasilacza (karty 0655/0656, stara 0617) - linka w dół słupa
                                            // "to cable <disconnector>": the cable goes to that other disconnector with a cable, not to a
                                            // feeder (a bypass cable, e.g. of a side line fed from the track beside it); enough in one of the two
    // zespół odłącznika na słupie (karty 83-0661...0677, użytkownik 2026-11-22: na razie zaślepki zamiast modeli): karta, słup (podwieszenie,
    // na którego słupie stoi; puste - from_point), wysokość zacisków nad główką szyny (ujemna - nad szczytem słupa). Bez karty - jak dotąd
    // sam znak w edytorze. Połączenia linek wg kart 0641 (między sekcjami), 0643/0644 (po bramce), 0655 (kabel)
    std::string card;
    std::string on;
    double height { -1.0 };
    // przyłącze linki do przewodów łańcucha "od" / "do": m od słupa punktu w planie, w przęśle za nim (przy ostatnim - przed nim);
    // ujemne - w przęśle po drugiej stronie słupa (użytkownik 2026-12-13: przesuwane jak połączenia między sekcjami, do ±2 m).
    // Wpisy "from_at <m>" / "to_at <m>", bez nich 1,5 m jak dotąd
    double from_at { 1.5 };
    double to_at { 1.5 };
    // zespół równoległy do toru (karty parzyste) na drugim boku słupa ("other_side"; użytkownik 2026-12-13: poprzeczne stoją z tyłu
    // słupa, równoległe z boku, z przodu praktycznie nie ma)
    bool other_side { false };
};
char const *disconnector_state_name( int State );

// podstacja trakcyjna albo kabina sekcyjna nowej sieci (użytkownik 2026-11-30, etap C/D planu zasilania; stary wpis
// "tractionpowersource" dalej dla starych scenerii): prostownik (źródło z oporem wewnętrznym i diodą; kabina - bez źródła, sama szyna
// zbiorcza) i odpływy (zasilacze) z wyłącznikami szybkimi, każdy przyłączony do sieci odłącznikiem z kablem zasilacza. Przęsła
// łańcuchów, których zasilacz ma nazwę podstacji, należą do niej (przyłącze bez odpływu i kabel bez przyłączy - jak dotąd). Wpis
// "node <max> <min> <nazwa> substation [cabin] at <x> <y> <z> [voltage <V>] [internal <Ω>] [recuperation]
//  [outlet <nazwa> [disconnector <odłącznik>] [trip <A>] [reclose <s>] [repeat <n>] [lockout <s>] [partner <podstacja>.<odpływ>]]...
//  endsubstation"
struct substation_outlet {
    std::string name;
    std::string disconnector;               // odłącznik z kablem zasilacza, przez który odpływ wchodzi w sieć; pusty - kabel jak bez przyłączy
    double trip { 0.0 };                    // A, nastawa wyłącznika szybkiego; 0 - domyślna (podstacja / kabina)
    double reclose { 1.0 };                 // s, ponowne załączenie (po próbie linii)
    int repeat { 3 };                       // tyle ponownych załączeń, potem blokada
    double lockout { 60.0 };                // s, blokada po wyczerpaniu ponownych załączeń
    std::string partner;                    // uzależnienie (Głowacki s. 211): wyłącznik współpracujący "podstacja.odpływ" wyłącza się razem
};
struct substation {
    std::string name;
    double range_max { -1.0 };
    double range_min { 0.0 };
    bool cabin { false };                   // kabina sekcyjna: bez prostownika
    double at[ 3 ] { 0.0, 0.0, 0.0 };       // miejsce (kabel bez przyłączy idzie do najbliższego przęsła)
    double voltage { 3300.0 };              // V, na szynach podstacji (Szeląg, Maciołek 2013)
    double internal { 0.2 };                // Ω, opór wewnętrzny (jak stary kod)
    bool recuperation { false };            // falownik / odbiór rekuperacji
    std::vector<substation_outlet> outlets;
};
// domyślna nastawa wyłącznika odpływu: podstacja 3000 A (Rojek, IK: symulacje IdPT = 3 kA, badania BWS 2500 i 3000 A), kabina o 20 %
// niżej (Głowacki s. 211)
double constexpr kSubstationTrip { 3000.0 };
double constexpr kCabinTrip { 2400.0 };
inline double outlet_trip( substation const &Station, substation_outlet const &Outlet ) {
    if( Outlet.trip > 0.0 ) { return Outlet.trip; }
    return Station.cabin ? kCabinTrip : kSubstationTrip;
}

struct suspension_file {
    std::string skin;                       // domyślna wymienna tekstura dla wpisów bez własnej
    std::vector<suspension> entries;
    std::vector<chain> chains;
    std::vector<gantry> gantries;
    std::vector<anchor> anchors;
    std::vector<earthing> earthings;
    std::vector<disconnector> disconnectors;
    std::vector<substation> substations;
};

// rozbiera plik podwieszeń podany jako kolejne słowa (już bez komentarzy). Source: nazwa pliku do komunikatów.
// Błędne wpisy są pomijane, a opis każdego błędu trafia do Errors
// References: łańcuchy, których podwieszeń nie ma wśród rozebranych wpisów, są odrzucane (cały plik naraz). Wpisy scenerii rozbierane
// po jednym (node ... chain w pliku warstwy) - false; sprawdza je wtedy check_chain_references dla wszystkich wpisów pliku
void parse_suspensions( std::vector<std::string> const &Tokens, std::string const &Source, suspension_file &Output, std::vector<std::string> &Errors, bool References = true );
// odrzuca łańcuchy, które wskazują podwieszenia spoza pliku (każdy z błędem w Errors)
void check_chain_references( suspension_file &File, std::string const &Source, std::vector<std::string> &Errors );

// przesuwa wszystkie punkty pliku (podwieszenia, kotwienia, bramki) o Offset - blok "origin" scenerii, w którym stoi dyrektywa
// "catenary" albo wpis sieci; przy zapisie pliku z edytora przesunięcie odejmowane (Sign -1)
void shift_suspensions( suspension_file &File, double const *Offset, double Sign = 1.0 );

// wpis podwieszenia w postaci tekstu do pliku (jedna linia, bez znaku końca linii), w tej samej składni, którą czyta parse_suspensions.
// punkty z dokładnością do milimetra
std::string write_suspension( suspension const &Entry );
// wpis łańcucha w postaci tekstu do pliku (jedna linia)
std::string write_chain( chain const &Entry );
// wpis bramki w postaci tekstu do pliku (jedna linia)
std::string write_gantry( gantry const &Entry );
// wpis kotwienia w postaci tekstu do pliku (jedna linia)
std::string write_anchor( anchor const &Entry );
// wpis uszynienia w postaci tekstu do pliku (jedna linia)
std::string write_earthing( earthing const &Entry );
// wpis odłącznika w postaci tekstu do pliku (jedna linia)
std::string write_disconnector( disconnector const &Entry );
std::string write_substation( substation const &Entry );

// dane konstrukcji wsporczej z rejestru
struct support_data {
    std::string type;                   // mast, gantry_mast, beam, drop
    double      height { 0.0 };         // m, wysokość nad punktem zerowym modelu (główka szyny)
    double      width_base { 0.0 };     // m, szerokość w kierunku toru u podstawy
    double      width_top { 0.0 };      // m, to samo na wysokości height
    // połowa szerokości na podanej wysokości: odległość czoła od osi konstrukcji
    double half_width( double Height ) const;
};

// rejestr konstrukcji wsporczych: dane czytane z pliku, szukane po ścieżce modelu
class support_registry {
public:
    // wczytuje plik; błędy trafiają do Errors. zwraca false, gdy pliku nie da się otworzyć
    bool load( std::string const &Filename, std::vector<std::string> &Errors );
    // dane konstrukcji o podanej ścieżce modelu (wielkość liter i rodzaj ukośników bez znaczenia); nullptr gdy brak
    support_data const *find( std::string const &Model ) const;
    std::size_t size() const { return m_supports.size(); }

private:
    std::map<std::string, support_data, std::less<>> m_supports;
};

} // namespace catenary
