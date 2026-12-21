/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// Sieć trakcyjna: obwód prądu stałego nowej sieci (plan „od A do Z”, tests/catenary/ZASILANIE.md).
// Węzły to końce przęseł, gałęzie to przęsła (opór przewodów jezdnych i lin nośnych równolegle, z szynami jako przewodem
// powrotnym dopisanymi szeregowo). Zasilacze (odpływy podstacji) to źródła napięcia z oporem wewnętrznym i diodą prostownika:
// bez prądu wstecznego, chyba że przyjmują rekuperację. Pojazdy to odbiorniki prądu z poprzedniego kroku (pobór dodatni,
// rekuperacja ujemna). Obwód dzielony jest na wyspy (części połączone gałęziami); każda wyspa liczona osobno, rozkładem LDLᵀ
// w wąskiej obwiedni (sieć to głównie łańcuchy), liczonym od nowa tylko przy zmianie układu albo stanu zasilaczy - co krok
// samo podstawienie, więc koszt rośnie liniowo z liczbą przęseł.
// Moduł nie zależy od symulatora - dane podaje mu world/catenary_power_scene.cpp, testy tests/catenary/test_power.cpp.
// Stara sieć (node traction bez łańcucha) liczy się po staremu, w TTraction / TTractionPowerSource.
#pragma once

#include <array>
#include <cstddef>
#include <string>
#include <vector>

namespace catenary_power {

// ustawienia z data/traction_power.txt (bez pliku - te wartości)
struct settings {
    double rail { 0.015 };              // Ω/km, opór toru (dwie szyny równolegle ze złączami) - przewód powrotny, szeregowo z siecią
    double feeder { 0.005 };            // Ω, opór połączenia zasilacza z siecią (kabel zasilacza, odłącznik)
    double cabin { 0.002 };             // Ω, opór połączenia sieci z szyną zbiorczą kabiny sekcyjnej
    double leakage { 1.0e-9 };          // S, upływność węzła do szyn (żeby wyspa bez zasilacza miała napięcie 0, a nie nieokreślone)
    double regen_limit { 3900.0 };      // V, powyżej pojazdy nie oddają już energii (sieć nie przyjmuje rekuperacji)
    // opór właściwy przewodów (Ω·mm²/m): przewód jezdny Cu twardy (Djp100 0,182 Ω/km - Głowacki), liny Cu, aluminium, brąz
    double copper_contact { 0.0182 };
    double copper_rope { 0.0179 };
    double aluminium { 0.0287 };
    double bronze { 0.0280 };           // lina brązowa (CuSi) - ZAŁOŻENIE, do sprawdzenia
};
settings const &current_settings();
// wczytuje ustawienia z pliku (wołane raz, przy pierwszym użyciu; Path pusty = data/traction_power.txt)
void load_settings( std::string const &Path = std::string() );

// zasilacz: źródło napięcia z oporem wewnętrznym, wyłącznikiem szybkim i diodą prostownika
struct source {
    std::string name;
    int node { -1 };                    // węzeł obwodu, do którego przyłączony jest zasilacz (jego szyna)
    double voltage { 3300.0 };          // V, napięcie źródłowe (bieg jałowy)
    double internal { 0.2 };            // Ω, opór wewnętrzny (podstacja + kabel)
    double trip_current { 0.0 };        // A, nastawa wyłącznika szybkiego; 0 = bez wyłącznika
    double fast_timeout { 1.0 };        // s, ponowne załączenie po wyłączeniu
    int repetition { 3 };               // tyle ponownych załączeń, potem długa przerwa
    double slow_timeout { 60.0 };       // s, długa przerwa
    bool recuperation { false };        // przyjmuje rekuperację (prąd wsteczny)
    bool earth { false };               // zwarcie z szynami (odłącznik uszyniony), nie zasilacz
    // stan
    bool tripped { false };             // wyłącznik szybki otwarty
    bool locked { false };              // długa przerwa po wyczerpaniu ponownych załączeń
    bool conducting { true };           // prostownik przewodzi (napięcie sieci niższe od źródłowego albo rekuperacja)
    double timer { 0.0 };
    int trips { 0 };
    double current { 0.0 };             // A, prąd oddawany do sieci (ujemny - przyjmowany z rekuperacji)
    double output { 0.0 };              // V, napięcie na szynie zasilacza
};

// wyłącznik szybki odpływu (zasilacza) podstacji albo kabiny sekcyjnej (użytkownik 2026-11-30, etap C/D): na gałęzi od szyny
// zbiorczej do przyłącza. Wyzwolenie od prądu (nastawa), ponowne załączenie po próbie linii (sieć za wyłącznikiem zwarta z szynami -
// nie załącza, liczy próbę), blokada po wyczerpaniu prób; uzależnienie - wyłącznik współpracujący wyłącza się razem (Głowacki s. 211)
struct breaker {
    std::string name;                   // "podstacja.odpływ"
    double trip_current { 0.0 };        // A; 0 - bez wyzwolenia od prądu
    double fast_timeout { 1.0 };        // s, ponowne załączenie
    int repetition { 3 };
    double slow_timeout { 60.0 };       // s, blokada
    int partner { -1 };                 // wyłącznik współpracujący
    // stan
    bool tripped { false };
    bool locked { false };
    double timer { 0.0 };
    int trips { 0 };
    bool shorted { false };             // ostatnia próba linii: zwarcie (nie załączył)
    double current { 0.0 };             // A, od szyny do sieci
};

// gałąź: przęsło albo połączenie (łącznik, kabel), z oporem
struct branch {
    int a { -1 };
    int b { -1 };
    double resistance { 0.0 };          // Ω
    int breaker { -1 };                 // wyłącznik na gałęzi (odpływ); otwarty - gałęzi nie ma w obwodzie
    double load { 0.0 };                // A, pobór pojazdów w tym kroku; ujemny - rekuperacja
    double load_b { 0.0 };              // A, część poboru przypadająca na koniec b (pobór w miejscu f gałęzi: f do b, 1 - f do a)
};

class circuit {
public:
    // budowa: węzły numerowane od 0
    int add_node();
    int add_branch( int A, int B, double Resistance, int Breaker = -1 );
    int add_source( source const &Source );
    int add_breaker( breaker const &Breaker );
    std::vector<breaker> &breakers() { return m_breakers; }
    std::vector<breaker> const &breakers() const { return m_breakers; }
    // układ do przeliczenia (stan wyłączników zmieniony z zewnątrz)
    void invalidate();
    void clear();
    std::size_t nodes() const { return m_voltage.size(); }
    std::vector<branch> &branches() { return m_branches; }
    std::vector<source> &sources() { return m_sources; }
    std::vector<branch> const &branches() const { return m_branches; }
    std::vector<source> const &sources() const { return m_sources; }

    // pobór pojazdu z gałęzi w tym kroku (dodawany do już zgłoszonych); A, ujemny - rekuperacja. Position - miejsce na gałęzi
    // od końca a (0) do b (1)
    void add_load( int Branch, double Current, double Position = 0.5 );
    void clear_loads();
    // rozwiązanie obwodu z bieżącymi odbiornikami i stan wyłączników po kroku Dt [s]
    void solve( double Dt );
    // napięcie węzła względem szyn
    double voltage( int Node ) const;
    // napięcie w miejscu Position gałęzi (0 - koniec a, 1 - b) przy własnym poborze Current w tym miejscu
    double branch_voltage_at( int Branch, double Position, double Current ) const;
    // prąd w gałęzi od a do b (bez jej własnego poboru)
    double branch_current( int Branch ) const;
    // wyspa węzła (numer części obwodu połączonej gałęziami)
    int island( int Node ) const;
    // podział na wyspy po zmianie układu (solve robi to sam); czy wyspa węzła ma jakikolwiek zasilacz
    void prepare();
    bool island_powered( int Node ) const;
    // czy wyspa węzła ma zasilacz (nie zwarcie odłącznikiem uszynionym) i czy jest w niej zwarcie z szynami; po prepare()
    bool island_fed( int Node ) const;
    bool island_earthed( int Node ) const;
    // zasilacz wyspy węzła, który się nie zmienia, gdy obwód dzieli się gdzie indziej (użytkownik 2026-12-13: kolor części sieci w
    // edytorze): nazwa zasilacza wyspy (bez zwarć z szynami), przy kilku - najmniejsza; pusta - bez zasilacza
    std::string island_feed( int Node ) const;

private:
    // rozkład wyspy: numeracja, obwiednia, wartości L i D
    struct island_cache {
        struct link { std::size_t row; std::size_t column; double conductance; };
        std::vector<int> node;                  // pozycja w rozkładzie -> węzeł obwodu
        std::vector<std::size_t> position;      // numer lokalny w wyspie -> pozycja w rozkładzie
        std::vector<std::size_t> first;         // pierwsza kolumna obwiedni wiersza
        std::vector<std::size_t> start;         // początek wiersza w value
        std::vector<link> links;                // gałęzie (wiersz > kolumna)
        std::vector<double> value;
        std::vector<char> pattern;              // stan zasilaczy, z którym liczony był rozkład
        bool factored { false };
    };

    void build_islands();
    void factor_island( std::size_t Island );
    void substitute( std::size_t Island, std::vector<double> &Values ) const;
    void solve_island( std::size_t Island );
    // stan zasilaczy wyspy, z którym liczony jest rozkład
    std::vector<char> island_pattern( std::size_t Island ) const;
    // pobór i rekuperacja w węzłach wyspy (numeracja rozkładu)
    void island_loads( std::size_t Island, std::vector<double> &Load, std::vector<double> &Regen ) const;
    // napięcia węzłów wyspy (numeracja rozkładu) przy części Scale rekuperacji
    void island_linear( std::size_t Island, std::vector<double> const &Load, std::vector<double> const &Regen, double Scale, std::vector<double> &X );
    // diody prostowników przy napięciach X; true - któryś zmienił stan
    bool island_diodes( std::size_t Island, std::vector<double> const &X );

    std::vector<branch> m_branches;
    std::vector<source> m_sources;
    std::vector<breaker> m_breakers;
    // gałąź poza obwodem: jej wyłącznik otwarty
    bool open( std::size_t Branch ) const;
    // wyłączniki odpływów po kroku: prądy, wyzwolenia, próby linii i ponowne załączenia; true - zmienił się układ
    bool update_breakers( double Dt );
    // próba linii: sieć za otwartym wyłącznikiem zwarta z szynami
    bool line_shorted( std::size_t Breaker ) const;
    // wyłącznik zamknięty po kroku (wyzwolenie od prądu i uzależnienie), otwarty (ponowne załączenie); true - zmienił się układ
    bool update_closed_breaker( std::size_t Breaker );
    bool update_open_breaker( std::size_t Breaker );
    std::vector<double> m_voltage;
    // wyspy: węzły i zasilacze każdej, gałęzie przyłączone do węzła
    bool m_islandsvalid { false };
    std::vector<int> m_island;                      // węzeł -> wyspa
    std::vector<std::vector<int>> m_islandnodes;
    std::vector<std::vector<int>> m_islandsources;
    std::vector<std::vector<int>> m_nodebranches;
    std::vector<std::size_t> m_local;               // węzeł -> numer lokalny w wyspie
    std::vector<island_cache> m_cache;
    std::vector<double> m_regenscale;
};

// sieć do obwodu: przęsła i zasilacze w postaci niezależnej od symulatora (world/catenary_power_scene.cpp tłumaczy na nią scenerię)
struct span_input {
    std::string power;                  // nazwa zasilacza przęsła
    std::array<std::array<double, 3>, 2> ends {};           // końce przęsła (przewód jezdny), m
    std::array<int, 2> next { -1, -1 };           // przęsło połączone z końcem (numer na liście), -1 brak
    std::array<int, 2> nextend { 0, 0 };          // którym swoim końcem
    std::vector<int> parallel;          // przęsła bieżni wspólnej (przęsło naprężenia)
    double resistivity { 0.075e-3 };    // Ω/m, przewody jezdne i liny nośne razem (bez szyn)
    // izolator sekcyjny w przęśle: przerwa w przewodach jezdnych od - do, jako część długości przęsła od końca 0 (0-1); bez przerwy
    // gap[ 0 ] < 0. Część przed przerwą należy do końca 0, za nią - do końca 1; przęsło łączy się z sąsiadami obu końców bez względu
    // na nazwy zasilaczy (granica elektryczna jest w przerwie, nie na końcu przęsła)
    std::array<double, 2> gap { -1.0, -1.0 };
    // łańcuch, do którego należy przęsło (numer w scenerii); -1 - nieznany. Przęsła łańcuchów łączą się końcami tylko w obrębie
    // łańcucha (izolator sekcyjny rozcina przerwą), a z innymi łańcuchami tylko przez łączniki i odłączniki (link_input) i bieżnię
    // wspólną, którą wywołujący podaje tylko dla przęseł naprężenia zwartych (użytkownik 2026-11-30: „niech izolator tylko izoluje,
    // reszta się wyklaruje"). Bez łańcucha (-1, stara budowa z testów) - jak dawniej: końce i bieżnia łączą się przy tej samej nazwie
    // zasilacza
    int chain { -1 };
};
// przyłącze zasilacza: odłącznik z kablem zasilacza (0655/0656) przy końcu przęsła; stan jak odłącznika (0 zamknięty, 1 otwarty,
// 2 uszyniony - koniec przęsła zwarty z szynami)
struct feed_input {
    int span { -1 };
    int end { 0 };
    int state { 0 };
    int outlet { -1 };                  // odpływ zasilacza (source_input::outlets), przez którego wyłącznik idzie kabel; -1 - wprost z szyny
};
struct source_input {
    source parameters;                  // nazwa, napięcie, opór, wyłącznik (node nieistotny)
    std::array<double, 3> location {};
    bool section { false };             // kabina sekcyjna (wpis "section"): szyna zbiorcza bez źródła
    // przyłącza (odłączniki z kablem): zasilacz wchodzi w sieć tylko tam. Bez przyłączy - kablem w jednym miejscu, do końca przęsła
    // z jego nazwą najbliższego zasilaczowi; kabina sekcyjna bez przyłączy - w każdej części sieci z jej nazwą (łączy sieci torów)
    std::vector<feed_input> feeds;
    // odpływy z wyłącznikami szybkimi (podstacja / kabina nowej sieci); nazwa wyłącznika "zasilacz.odpływ", partner - nazwa
    // wyłącznika współpracującego (breaker::partner po budowie). Kabel bez przyłączy idzie przez pierwszy odpływ
    std::vector<breaker> outlets;
    std::vector<std::string> partners;  // wg outlets; puste - bez uzależnienia
};
// odłącznik albo łącznik (0642 / 0648, z linią 3 kV 0650 / 0652 - zawsze stan 0): łączy koniec przęsła A z końcem przęsła B
// (numery na liście przęseł). Stan: 0 zamknięty (gałąź prawie bez oporu), 1 otwarty (nic), 2 uszyniony (otwarty, a strona B
// zwarta z szynami - źródło 0 V bez oporu; zasilacz na tej sekcji wybije). Zasilacz przyłącza się tylko w swoich przyłączach
// (albo w jednym, najbliższym miejscu), dalej prąd idzie przez przęsła, łączniki i odłączniki - otwarty odłącznik odcina sekcję
// także wtedy, gdy ma ona ten sam zasilacz
struct link_input {
    std::string name;
    int a { -1 };
    int a_end { 0 };
    int b { -1 };
    int b_end { 0 };
    int state { 0 };
};

struct mapping {
    circuit network;
    std::vector<int> branch;            // przęsło -> gałąź obwodu; -1 = przęsło w części bez zasilacza (liczone po staremu)
                                        // przęsło z izolatorem: gałąź części przed przerwą
    std::vector<int> branch_after;      // przęsło z izolatorem: gałąź części za przerwą; -1 bez przerwy
    std::vector<std::string> sources;   // źródło obwodu -> nazwa zasilacza
    std::vector<span_input> spans;      // przęsła, z których zbudowany (przerwy)
    // gałąź i miejsce na niej dla pantografu w miejscu Along przęsła (0 - koniec 0, 1 - koniec 1); false - przęsło poza obwodem
    // (albo ta jego część). Ślizg w przerwie izolatora - po stronie bliższej (mostkowanie przerwy - później, etap G)
    bool locate( std::size_t Span, double Along, int &Branch, double &Position ) const;
};
// buduje obwód. Zasady (tests/catenary/ZASILANIE.md, etap B):
// - końce połączonych przęseł to jeden węzeł, gdy przęsła mają ten sam zasilacz albo jedno z nich ma nazwę kabiny sekcyjnej
//   (jak w starej sieci); różne zasilacze - przerwa (izolator sekcyjny, izolowane przęsło naprężenia);
// - przęsła bieżni wspólnej z tym samym zasilaczem - połączone końcami leżącymi bliżej niż 3 m (łączniki 0640 przy słupach krzyżowych),
//   a gdy żadne nie leżą tak blisko (słupy łańcuchów przesunięte względem siebie) - najbliższą parą końców;
// - zasilacz przyłączony kablem do najbliższego końca przęsła ze swoją nazwą, w każdej części sieci, w której takie są;
//   kabina sekcyjna tak samo, ale jej szyna nie ma źródła - łączy części (sieci obu torów);
// - opór przęsła: przewody + tor (szyny) na długości przęsła.
// Previous: stan wyłączników ze starego obwodu (po nazwie), żeby przebudowa w czasie jazdy go nie kasowała
// PreviousBreakers: stan wyłączników odpływów ze starego obwodu (po nazwie)
void build( std::vector<span_input> const &Spans, std::vector<source_input> const &Sources, mapping &Result,
    std::vector<source> const &Previous = {}, std::vector<link_input> const &Links = {}, std::vector<breaker> const &PreviousBreakers = {} );

} // namespace catenary_power
