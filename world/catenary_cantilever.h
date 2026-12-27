// Sieć trakcyjna: wysięgnik składany z części katalogowych.
// Katalog (części, zestawy ramion odciągowych, schematy kart, sposoby składania) jest czytany z pliku danych.
// Solver nie zna żadnego konkretnego wysięgnika: składa go z klocków połączeń (człon z punktu w kierunku, styczna do
// ucha, uchwyt na danej wysokości, dobór skokowy długości, część wisząca w linii z linką...) w kolejności zapisanej
// w bloku "assembly" pliku danych. Opis klocków jest w komentarzu nad blokami w pliku danych.
// Kod niezależny od reszty symulatora (C++17, tylko biblioteka standardowa).
//
// Układ wysięgnika: zero w osi przewodów jezdnych przy podwieszeniu, Y poziomo w stronę konstrukcji wsporczej,
// Z w górę, X wzdłuż toru. Wszystkie wymiary w metrach.
//
// Układ części liczonych przez solver: model części jest ułożony tak, jak część siedzi w wysięgniku o poziomych rurach
// (Y w stronę konstrukcji, Z w górę, sworznie wzdłuż X), z punktem zerowym w głównym zaczepie. Solver obraca część
// wokół osi X tylko o tyle, o ile jej rzeczywisty kierunek różni się od spoczynkowego:
//   izolatory 7xxx        zero w zaczepie przy konstrukcji, biegną w -Y (do toru)
//                         izolator odciągu wiszący na szekli 4700 solver dodatkowo obraca o 90 stopni wokół osi Y
//   ukośnik 6001          zero w osi otworu sworznia przy izolatorze, biegnie w -Y
//   odciąg 6007           zero w osi ucha przy izolatorze, biegnie w -Y
//   końcówka 4400         zero w osi ucha przy uchwycie 4070, biegnie w +Y (rura z otworami w stronę konstrukcji)
//   szekla 4700           zero od strony mocowania, biegnie w -Y do punktu "eye" (sworzeń w uchu izolatora)
//   wysięg pomocniczy     6011: zero w osi haka (na uchu leży punkt "hook" z danych), 6111: w osi pierwszego otworu; biegnie w -Y
//   uchwyt 4050           zero w osi rury, ucho w -Z (w dół); "eye" to krawędź ucha, na której leży hak
//   uchwyt 4070           zero w osi rury, sworzeń w +Z (w górę)
//   obejma linki 4210     zero w osi rury, śruba linki w +Z
//   uchwyt liny 4140      zero w osi liny nośnej, punkt "hook" (ucho uchwytu 4050) nad nim, "end" (linka) pod nim
//   linka 4490            zero w dolnym zaczepie (przy obejmie 4210), biegnie w +Z; skalowana wzdłuż Z
// Części zestawu ramion odciągowych mają położenie i obrót przeniesione wprost z pliku danych.
#pragma once
#include <array>
#include <map>
#include <set>
#include <string_view>
#include <string>
#include <vector>

namespace catenary {

// składnik zestawu ramion złożonego z osobnych modeli (np. para 6207-1 + 6207-2 z dwoma 4110): położenie zera modelu
// względem zera zestawu (osi przewodu odniesienia) i obrót wokół pionu, jak w złożeniu z Blendera
struct cantilever_member {
    std::string part;
    std::array<double, 3> position { 0.0, 0.0, 0.0 };  // X wzdłuż toru, Y w stronę konstrukcji, Z w górę
    double yaw { 0.0 };                       // stopnie, wokół Z, dodatni przeciwnie do wskazówek zegara patrząc z góry
};

// wymiary części potrzebne mechanice
struct cantilever_part {
    std::string name;               // numer katalogowy, zarazem nazwa modelu
    std::string kind;               // strut, stay, stay_end, steady, clamp, messenger_clamp, insulator, shackle, cord
    double length { 0.0 };          // od głównego zaczepu do końca albo do osi drugiego połączenia
    double clearance { 0.0 };       // izolator: dodatkowy odstęp za "length", którego nie może zająć uchwyt na rurze (gruby koniec izolatora 25 kV)
    double pin { 0.0 };             // rura: odległość osi otworu sworznia od końca rury
    double radius { 0.019 };        // rura: promień (6011, 6111: 38 mm; 6001, 6002, 6003: 60 mm - Jan)
    double eye { 0.0 };             // uchwyt: odległość ucha od osi rury
    std::array<double, 2> hook { 0.0, 0.0 };  // punkt, którym część wisi na uchu uchwytu 4050 (Y, Z w układzie części): uchwyt liny, hak wysięgu 6011
    std::array<double, 2> end { 0.0, 0.0 };   // uchwyt liny: punkt mocowania linki (Y, Z w układzie części)
    std::vector<double> holes;      // końcówka odciągu: odległości otworów od osi ucha
    std::map<std::string, std::pair<double, double>, std::less<>> points; // nazwane punkty modelu (Y, Z w układzie części), np. holder, eye, slide_min
    std::vector<cantilever_member> members; // zestaw ramion z osobnych modeli: składniki stawiane zamiast samego zestawu
    std::map<std::string, double, std::less<>> points_x; // składowa X (wzdłuż toru) nazwanych punktów, gdy model ją ma (ramiona 6207/6208: obejma 4210, ucho)
    std::string model;              // inny plik modelu niż numer katalogowy (lina 9832-2 = model linki 4490-00), pusty - jak name
    double girth { 1.0 };           // część rozciągana (linka): skala w poprzek osi (grubsza lina z modelu cieńszej linki)
    double solid { 0.0 };           // część rozciągana: promień bryły proceduralnej w kolorze przewodów zamiast modelu (linki Cu 9811); 0 = model
    bool steel { false };           // bryła proceduralna w kolorze stali (linki stalowe 4490, lina 9832-2), nie przewodów
    std::string skin;               // część na własnym atlasie (izolatory z tworzywa: izolatory_1): zastępuje "siec" w nazwie tekstury
                                    // wysięgnika, dopisek zużycia zostaje (siec_used -> izolatory_1_used); pusta - tekstura wysięgnika
    std::string skin_default;       // przy teksturze wysięgnika bez dopisku zużycia (sama "siec"), np. izolatory_1_used
};

// część o stałym położeniu względem przewodów jezdnych
struct cantilever_item {
    std::string part;
    std::array<double, 3> position { 0.0, 0.0, 0.0 };
    std::array<double, 9> rotation { 1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0 };  // wierszami, kolumny to osie części
};

// zestaw ramion odciągowych jednego wykonania
struct cantilever_registration {
    std::string name;
    double tube { 0.22 };           // wysokość osi wysięgu pomocniczego nad przewodem jezdnym
    double clamp { 0.17 };          // nominalne położenie Y obejmy linki na wysięgu pomocniczym
    std::vector<cantilever_item> items;
};

// schemat: jedna karta katalogowa w jednym wykonaniu
struct cantilever_scheme {
    int    card { 0 };
    int    execution { 0 };
    double reach_min { 0.0 };       // pasmo A z karty: od osi przewodów do czoła konstrukcji, razem z mocowaniem
    double reach_max { 0.0 };
    double height { 1.70 };         // wysokość konstrukcyjna
    double mount_stay { 0.0 };      // nominalne wysokości zaczepów izolatorów nad przewodem jezdnym
    double mount_strut { 0.0 };
    double mount_steady { 0.0 };
    bool   steady_mounted { false };// wysięg pomocniczy ma własny izolator przy konstrukcji (karty z trzema zaczepami)
    // odciąg sieci (karty 0311-0326, dział 0300): zaczep dolnej liny na słupie obniżony pod przewód jezdny o b z tablicy
    // rules.pulloff_drop (Głowacki rys. 13.7) zamiast "mount steady"; podwójny ma drugi zaczep ("mount upper", jak odciągu - za liną
    // nośną) z tym samym mocowaniem co dolny (4630, karta 0371)
    bool   pulloff { false };
    double mount_upper { 0.0 };
    bool   upper_mounted { false };
    std::string registration;       // nazwa zestawu ramion odciągowych
    std::string assembly;           // sposób składania (blok "assembly")
    std::vector<double> tube_steps; // regulowany uchwyt ramion (np. 4290): możliwe podniesienia rury wysięgu względem zestawu
                                    // ramion; dolny zaczep ukośnika idzie w górę razem z rurą. Solver bierze najniższe, przy którym
                                    // wysięgnik składa się bez ostrzeżeń (albo z najmniejszą ich liczbą), próbując od najbliższego
    double tube_prefer { 0.0 };     // podniesieniu preferowanemu (np. położeniu ze złożeń)
    std::map<std::string, std::string, std::less<>> roles; // rola -> część
    // zaczep ukośnika idzie za liną nośną, gdy ta wisi inaczej niż w schemacie: karty z trzema zaczepami i pozioma rura samej liny
    // (100x, 101x; Jan 2026-12-27: na słupie środkowym 13-0062-35 obie rury miały mocowania w tym samym miejscu)
    bool strut_follows() const;
};

// ustawienia montażowe, wspólne dla wszystkich schematów
struct cantilever_rules {
    double stay_gap_min { 0.10 };       // odstęp uchwytu odciągu od uchwytu głównego wzdłuż ukośnika: najmniejszy,
    double stay_gap { 0.15 };           // zalecany
    double stay_gap_max { 0.30 };       // i największy (z kart: "max 0,30 m")
    double clamp_margin { 0.03 };       // ile rury musi zostać za osią uchwytu
    double cord_clamp_inset { 0.0 };    // najmniejsza odległość osi obejmy linki od końca wysięgu pomocniczego
    double umbrella_spread { 0.10 };    // parasol: największa różnica wysokości mocowań obu wysięgników, przy której idą na wspólne mocowanie
    // odciąg sieci: obniżenie zaczepu na słupie pod przewód jezdny (b) w funkcji odległości zaczepu od osi toru (a), pary (a, b) rosnąco;
    // między punktami liniowo, poza tablicą - skrajna wartość
    std::vector<std::pair<double, double>> pulloff_drop;
    double pulloff_drop_at( double A ) const;
};

// słup: wymiary potrzebne do położenia czoła na dowolnej wysokości i mocowania, które się na nim stosuje.
// wysokości liczone od główki szyny; zero modelu słupa w jego osi na wysokości główki szyny
struct cantilever_pole {
    std::string name;
    std::string model;                  // ścieżka modelu względem katalogu modeli symulatora, bez rozszerzenia
    std::string foundation;             // model fundamentu (ścieżka jak wyżej) stawiany w tym samym zerze co słup; puste = bez fundamentu
    std::string foundation_skin;        // tekstura fundamentu z mapą -1 (np. siec_trakcyjna/fundamenty_lane_1); pusta = żadna
    std::string skin;                   // domyślna tekstura słupa z mapą -1 (np. siec_trakcyjna/161x_old_gray); pusta = żadna
    double top { 0.0 };                 // góra słupa nad główką szyny
    double length { 0.0 };              // długość, na której biegnie zbieżność, liczona od góry
    double depth_top { 0.0 };           // wymiar od toru w głąb (prostopadle do toru) u góry
    double depth_base { 0.0 };          // to samo na końcu długości zbieżności
    double width { 0.0 };               // wzdłuż toru (słup kratowy 161x: wysokość ceownika, karta 33-1611-E wymiar a); 0 = nieznana
    double mount_max { 0.0 };           // najwyżej położona oś śrub mocowania; 0 = bez ograniczenia (zwis na bramce: ujemna, pod dźwigarem)
    double mount_min { 0.0 };           // najniżej położona oś śrub mocowania (zwis: nad jego końcem); tylko gdy has_mount_min
    bool   has_mount_min { false };
    double turn { 0.0 };                // obrót modelu wokół pionu względem płaszczyzny wysięgnika [stopnie] (zwis: 90)
    std::string drop;                   // zwis na bramce: rodzina zwisów (np. 4850), do której pasuje dźwigar; pusta = zwykły słup
    std::string strut;                  // mocowanie ukośnika (część z punktem axis i zawiasem)
    std::string stay;                   // mocowanie izolatora odciągu
    std::string steady;                 // mocowanie izolatora wysięgu pomocniczego (schematy z trzema zaczepami)
    std::string console;                // konsola wysięgników rozstawionych (wpis "mount ... console"); pusta = słup ich nie nosi
    std::string steady_console;         // belka 4690 rozstawionych wysięgów pomocniczych (karta 33-0519, wysięgi 0167); mocowanie wysięgu na niej
    // uszynienie grupowe (karta 0805): uchwyt liny 6120 na górze słupa (w marginesie 0,15 m nad mount_max) i jego tył (dwuteowniki: 6120-08);
    // puste - słup go nie nosi (betony 1701/1711)
    std::string earthing;
    std::string earthing_back;
    std::string earthing_arm;           // wysięgnik przewodu uszyniającego (wpis "earthing_arm", karta 0806), który pasuje do słupa; pusty - żaden
    std::string arrester;               // odgromnik rożkowy 7310 (wpis "arrester", karty 0681/0683/0684), który pasuje do słupa; pusty - żaden
    // linka odgromnika do liny uszynienia grupowego dopuszczalna na tym słupie (słowo "arrester_earth"; Jan 2026-12-06: na stalowych
    // jej nie ma - karty 0681/0683/0684 - na betonowych jako opcja, bo konstrukcja może ją przewidywać)
    bool arrester_earth { false };
    // słup nosi wysięgniki przewodu wzmacniającego (49xx, stara norma ESN-2141/2510/2635A; słowo "feeder"); mocowanie dobierane jak
    // przy 6130 - wg głębokości słupa (długości śrub) albo wg profilu ceownika (width) dla wysięgników starej normy
    bool feeder { false };
    // słup bramki z wysięgnikiem (zrobiony z wpisu "mast" z mocowaniami): model stawia bramka, nie wysięgnik; mount_max pod
    // dźwigarem bramki liczy sceneria wg jej poziomu (mast_low/mast_high minus below_beam), tu - pod dolnym mocowaniem
    bool   gantry { false };
    double mast_low { 0.0 };
    double mast_high { 0.0 };
    double below_beam { 0.15 };
    // otwory pod odciągi prętowe do ziemi w słupie (wpis "guy x y z", do 4; Jan 2026-12-01: 161x i 166x mają je w sobie, ucho odciągu
    // na sworzniu): punkty w układzie modelu słupa (zero w osi na wysokości główki szyny). Bez nich odciąg idzie na obejmie 1550
    std::vector<std::array<double, 3>> guys;
    // słup przesunięty w pionie względem główki szyny (wpis "pole_lift" podwieszenia / kotwienia): model i fundament o tyle wyżej;
    // top i mount_max kopii słupa dla wpisu są już o to przesunięte (lifted_pole)
    double lift { 0.0 };
    // głębokość słupa na wysokości Height nad główką szyny
    double depth( double Height ) const;
};

// kopia słupa podniesionego o Lift (ujemne - opuszczonego) względem główki szyny: wierzch, najwyższe i najniższe mocowanie idą z nim
cantilever_pole lifted_pole( cantilever_pole const &Pole, double Lift );

// mocowanie do słupa: przód z punktem zaczepu, opcjonalnie tył po drugiej stronie słupa, zawias albo pręt z uchem.
// układ jak w pozostałych częściach: zero na płaszczyźnie przylegania do słupa w połowie między śrubami, słup w +Y
struct cantilever_mount {
    std::string name;
    std::string back;                   // plik tyłu (płaskownik z nakrętkami), stawiany na tylnej ścianie słupa
    std::string hinge;                  // zawias obrotowy stawiany w punkcie axis (wspornik ukośnika)
    std::string rod;                    // pręt z uchem stawiany w punkcie eye (uchwyt odciągu)
    std::string twin;                   // połówka z nakrętkami mocowania dwustronnego (parasol); pusta = mocowanie bez regulacji, parasol z dwóch niezależnych
    // konsola wysięgników rozstawionych (4890, karty 0517/0518): dwa punkty mocowań w X (wzdłuż toru) i ich odsunięcie od
    // płaszczyzny słupa (Y, ujemne - w stronę toru); na konsoli mocowania -06 (4610-06, 4620-06, 4630-06)
    bool   console { false };
    std::array<double, 2> console_x { 0.0, 0.0 };
    double console_face { 0.0 };
    std::array<double, 2> point { 0.0, 0.0 };     // Y, Z punktu axis (gdy jest zawias) albo eye
    std::array<double, 2> hinge_eye { 0.0, 0.0 }; // Y, Z ucha zawiasu względem jego zera
    // punkt zaczepu izolatora względem zera mocowania
    double attach_y() const { return point[ 0 ] + hinge_eye[ 0 ]; }
    double attach_z() const { return point[ 1 ] + hinge_eye[ 1 ]; }
};

// wysięgnik przewodu uszyniającego (karta 0806, modele Jana 2026-11-08, od 2026-11-16 wysięgnik w jednym modelu z mocowaniem):
// mocowanie dobierane wg głębokości słupa na wysokości śrub (długość śrub), osobny wysięgnik (body, jeśli jest) w tym samym zerze
// i obrocie, tył na tylnej ścianie słupa (model ułożony tak, jak tam siedzi - bez obrotu). Układ jak w mocowaniach: zero na
// płaszczyźnie przylegania, słup w +Y, Z w górę. Wszystkie części na teksturze z "skin"
struct earthing_arm {
    std::string name;                   // nazwa wpisu (klucz "earthing_arm" słupa)
    std::string longer;                 // wpis wysięgnika dłuższego (6130 -> 6131), wybierany ustawieniem "long" uchwytu
    std::string body;                   // osobny model wysięgnika stawiany na mocowaniu; pusty - wysięgnik jest w modelu mocowania
    std::string back;                   // tył mocowania (płaskownik z nakrętkami)
    std::array<double, 3> wire { 0.0, 0.0, 0.0 }; // punkt liny względem zera mocowania
    double plate { 0.0 };               // połowa wysokości płyty mocowania (zero mocowania najwyżej tyle pod wierzchem słupa)
    double turn { 0.0 };                // obrót modelu wokół pionu, stopnie (odgromnik: gdy model ułożony inaczej niż mocowania); punkty obracane z nim
    double back_turn { 0.0 };           // obrót samego tyłu wokół pionu, stopnie (7310-00 na 1701: 180, użytkownik 2026-11-21)
    // odgromnik: kierunek wyjścia linki z przyłącza (punkt "wire_end" modelu, np. wire_2_end) - linka idzie najpierw prosto do niego
    double wire_end[ 3 ] { 0.0, 0.0, 0.0 };
    bool has_wire_end { false };
    // odgromnik: przyłącze do uszynienia (wire_1) i kierunek wyjścia linki (wire_1_end)
    std::array<double, 3> earth { 0.0, 0.0, 0.0 };
    std::array<double, 3> earth_end { 0.0, 0.0, 0.0 };
    bool has_earth { false };
    std::string skin;                   // nazwa pliku tekstury części wysięgnika (mapa -1): wstawiana w miejsce nazwy pliku tekstury
                                        // osprzętu, dopisek zużycia zostaje (siec_trakcyjna/siec_used -> siec_trakcyjna/uszynienia_used)
    std::string skin_default;           // tekstura wysięgnika przy teksturze osprzętu bez dopisku zużycia (sama "siec"), np. uszynienia_used
    std::vector<std::pair<std::string, double>> mounts; // mocowanie i największa głębokość słupa, na którą wystarcza śrub (rosnąco)
    // wysięgniki starej normy (ESN-2141, ESN-2510): wykonanie wg profilu ceownika słupa ("profile <mocowanie> <szerokość słupa>"),
    // bez regulacji; gdy są - zamiast "mount"
    std::vector<std::pair<std::string, double>> profiles;
    // mocowanie na słup o tej głębokości (Width - szerokość słupa wzdłuż toru, dla "profile"); puste - śruby za krótkie / brak profilu
    std::string mount_for( double const Depth, double const Width = 0.0 ) const {
        if( false == profiles.empty() ) {
            for( auto const &[ profileMount, profileWidth ] : profiles ) { if( std::abs( Width - profileWidth ) < 0.005 ) { return profileMount; } }
            return {};
        }
        for( auto const &[ mountName, mountDepth ] : mounts ) { if( Depth <= mountDepth + 1e-6 ) { return mountName; } }
        return {};
    }
};

// przewód uszyniający grupowego uszynienia (Jan 2026-11-09): wymiary i naciąg (zwis liczony z naciągu, parabola) oraz łańcuchy części
// końców sekcji: anchor - kotwienie z izolacją (13-0491), plain - bez izolacji (13-0492), split - punkt izolujący w przęśle (13-0493).
// Części biegną w -X modelu (jak w kotwieniach sieci): część i odległość od jej zera do następnej; "~" po nazwie - część odwrócona
struct earthing_link {
    std::string part;
    double length { 0.0 };
    bool reversed { false };
};
struct earthing_line {
    std::string name;
    // przewód wzmacniający (słowo "feeder", użytkownik 2026-11-16: "analogicznie do uszynienia"): sekcje jak w uszynieniu, ale na słupach
    // wysięgniki 49xx (arms - do wyboru, pierwszy domyślny) z uchwytem na izolatorze obrotowym 0301 w punkcie eye wysięgnika (insulator
    // - część i Z punktu "wire" względem jej zera; insulator_new - to samo na nowych izolatorach), domyślnie od toru, bez przyłączy 13-0885;
    // na zwisie bramki zawsze wysięgnik gantry_arm (4950)
    bool feeder { false };
    std::string description;            // opis w edytorze (np. "AFL 95 - przewód wzmacniający")
    std::vector<std::string> arms;
    std::string insulator;
    std::string insulator_new;
    double insulator_wire { 0.0 };
    double insulator_new_wire { 0.0 };
    double diameter { 0.0155 };         // m
    double mass { 0.494 };              // kg/m
    double tension { 200.0 };           // daN
    std::map<std::string, std::vector<earthing_link>, std::less<>> chains;
    // prowadzenie liny przez część (5180-07: punkty wire_1..3 modelu, od wejścia liny w zacisk do końca zawinięcia) - x y z w układzie modelu
    std::map<std::string, std::vector<std::array<double, 3>>, std::less<>> guides;
    // uchwyt na dźwigarze bramki (13-0807): część, zero na górze dźwigara = zero zwisu + top, punkt liny względem zera części
    std::string gantry_part;
    double gantry_top { 0.90 };
    std::array<double, 3> gantry_wire { 0.0, 0.0, 0.0 };
    // wysięgnik na dźwigarze bramki (6132, Jan 2026-11-16; "gantry_arm <model> drop <m> wire <x> <y> <z>"): zero modelu "drop" m pod
    // zerem uchwytu 6840 (górą dźwigara), ułożony jak 6840; punkt liny względem zera modelu. Położenie NA OKO - do poprawki
    std::string gantry_arm;
    double gantry_arm_drop { 0.0 };
    std::array<double, 3> gantry_arm_wire { 0.0, 0.0, 0.0 };
    // przyłącze 13-0885 (linka od liny do konstrukcji): średnica, zacisk na linie "along" od uchwytu w stronę przęsła, łuk "rise" nad
    // zaciskiem, końcówka na wierzchu słupa ("drop" pod liną - gdy słup nie ma podanego wierzchu)
    // zamocowanie przegubu 4430 kotwienia końca sekcji na słupie: uchwyty z urządzenia kotwienia stałego sieci (traction_tensioners.txt,
    // wpis "brackets" urządzenia o tej nazwie, wg typu słupu; użytkownik 2026-11-09: "te same co dla kotwienia stałego sieci")
    std::string brackets;
    // LPN (linia potrzeb nietrakcyjnych, użytkownik 2026-11-28): sekcje jak w uszynieniu, ale na każdym słupie model LPN (wpisy "lpn")
    // z kilkoma kablami; domyślny model przelotowy i odporowy (odporowy na końcach sekcji)
    bool lpn { false };
    std::string lpn_through;
    std::string lpn_strain;
    double jumper_diameter { 0.0 };
    double jumper_along { 0.15 };
    double jumper_rise { 0.25 };
    double jumper_drop { 0.8 };
    // strzałka zwisu przęsła o rozpiętości Span (m)
    double sag( double const Span ) const { return ( tension > 0.0 ? mass * 9.81 * Span * Span / ( 8.0 * tension * 10.0 ) : 0.0 ); }
    std::vector<earthing_link> const *chain( std::string const &Kind ) const {
        auto const found { chains.find( Kind ) };
        return ( found != chains.end() ? &found->second : nullptr );
    }
};

// model LPN (użytkownik 2026-11-28): zero na czubku słupa w jego osi, X wzdłuż kabli, Z w górę (jak kotwienia); punkty kabli Wire_N.
// Przelotowy: kabel N przechodzi przez punkt N. Odporowy (podwójne izolatory): kabel N z przęsła wstecz w punkcie N, z przęsła dalej
// w punkcie N + liczba kabli, między nimi mostek; na końcu sekcji kabel kończy się w punkcie N
struct lpn_model {
    std::string name;                   // nazwa wpisu = nazwa pliku modelu
    std::string model;                  // ścieżka modelu względem katalogu modeli symulatora (bez .t3d)
    bool strain { false };              // odporowy
    bool high { false };                // wysoki
    bool arrester { false };            // z odgromnikiem
    std::vector<std::array<double, 3>> wires;   // punkty kabli w układzie modelu, po kolei Wire_1, Wire_2, ...
    // poprzecznik wychylny (ramię "w" w nazwie, użytkownik 2026-11-29): na słupie pojedyncze mocowania CXXX w zerze modelu i w każdym
    // pivocie mount_N; prosty - jedno mocowanie z rozstawionymi uchwytami CXXX-59 w zerze, na bramce 4870-lpn
    bool swing { false };
    // krańcowy do przepięcia na klasyczną linię SN (kk w nazwie, użytkownik 2026-11-29): mocowanie i poprzecznik w jednym modelu
    // (zabudowa 18 cm, nadziewany także na szersze słupy), bez osobnych mocowań i regulacji, zero w osi słupa. Punkty 1..n po stronie
    // -X (wstecz po trasie), n+1..2n po stronie +X: na końcu sekcji kable LPN wchodzą od strony sekcji, druga strona czeka na SN
    bool terminal { false };
    // pivoty mount_1, mount_2, ... (wpis "mount <x> <y> <z> [axes <9 liczb>]"): położenie w układzie modelu i osie pivota (wierszami
    // jak w t3d: oś X, Y, Z pivota w układzie modelu). Oś X pivota = kierunek, w którym mocowanie idzie do słupa (obrót czytany tylko stąd)
    struct pivot {
        std::array<double, 3> position { 0.0, 0.0, 0.0 };
        std::array<double, 9> axes { 1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0 };
    };
    std::vector<pivot> mounts;
    std::size_t cables() const { return strain || terminal ? wires.size() / 2 : wires.size(); }
};

// mocowanie poprzecznika LPN (użytkownik 2026-11-29; wpis "lpn_mount <nazwa> model <ścieżka> width <m> [spread] endlpn_mount" albo
// "... gantry <x> <y> <z> endlpn_mount"): model zerem w zerze poprzecznika (albo w jego pivocie mount_N), w tym samym układzie.
// width - grubość słupa wzdłuż kabli, na którą pasuje (CXXX: XXX = wysokość ceownika 161x; tak samo betony, dwuteowniki i na razie
// strunobetony, gdzie wymiar się zgadza); spread - rozstawione uchwyty (CXXX-59, poprzeczniki proste), bez - pojedyncze (wychylne);
// gantry - na dźwigar bramki (4870-lpn, tylko proste), punkt "mount" modelu = miejsce na górze dźwigara, w osi
struct lpn_mount {
    std::string name;
    std::string model;                  // ścieżka modelu względem katalogu modeli symulatora (bez .t3d)
    double width { 0.0 };
    bool spread { false };
    bool gantry { false };
    std::array<double, 3> beam { 0.0, 0.0, 0.0 };
};

// odłącznik z modeli (użytkownik 2026-11-29, 7430 ze stykiem uszyniającym): podstawa, kołyska obracana wokół punktu "swing" podstawy
// i izolator napędowy na przegubie kołyski, pchany od dołu drążkiem po pionie (układ korbowo-wodzikowy). Wpis
// "disconnector_unit <nóż, np. 7430> base <model> swing <x y z> cradle <model> push <x y z> push_end <x y z> insulator <model>
// rod <x y z> enddisconnector_unit": push / push_end - przegub izolatora na kołysce (w układzie kołyski) w pozycji zamkniętej i przy
// pełnym obrocie (uszyniony); otwarty - w połowie kąta. rod - dół izolatora (zaczep drążka) względem jego zera (zero = przegub z kołyską).
// Układ podstawy: X wzdłuż noża (osi odłącznika), Z w górę, kołyska obraca się od +X ku +Z
struct disconnector_unit {
    std::string name;
    std::string base;
    std::string cradle;
    std::string insulator;
    std::array<double, 3> swing { 0.0, 0.0, 0.0 };
    std::array<double, 3> push { 0.0, 0.0, 0.0 };
    std::array<double, 3> push_end { 0.0, 0.0, 0.0 };
    std::array<double, 3> rod { 0.0, 0.0, 0.0 };
    // zaciski na podstawie (2026-11-29, "wire_in / wire_out / wire_ground"): linka "od" (zasilanie), "do" (strona kołyski, uszyniana),
    // zacisk uszyniający (przewód do uszynienia); bez nich - zaciski zaślepki
    bool wires { false };
    bool ground { false };     // zacisk uszyniający (wire_ground): tylko odłącznik ze stykiem uszyniającym (7430), 7420 go nie ma
    std::array<double, 3> wire_in { 0.0, 0.0, 0.0 };
    std::array<double, 3> wire_out { 0.0, 0.0, 0.0 };
    std::array<double, 3> wire_ground { 0.0, 0.0, 0.0 };
};

// jeden klocek sposobu składania: słowo kluczowe i jego argumenty, jak w pliku danych
struct cantilever_step {
    std::string op;
    std::vector<std::string> words;
    std::size_t end { 0 };              // "repeat": indeks kroku za pasującym "endrepeat"
};

// sposób składania wysięgnika: klocki w kolejności wykonywania
struct cantilever_assembly {
    std::string name;
    std::vector<cantilever_step> steps;
};

// katalog wysięgników wczytany z pliku danych
// słup bramki: model z zerem w osi słupa na wysokości główki szyny, Y modelu wzdłuż dźwigara, X wzdłuż toru
struct gantry_mast {
    std::string name;
    std::string model;
    double width { 0.0 };               // wzdłuż toru
    double length { 0.0 };              // wzdłuż dźwigara
    double height { 0.0 };
    double mount_low { 0.0 };           // prześwit (spód dźwigara nad główką szyny) w dolnym i górnym mocowaniu
    double mount_high { 0.0 };
    double offset { 0.0 };              // przesunięcie dźwigara wzdłuż toru względem osi słupa
    bool   through { false };           // przelotowy (dźwigary z obu stron); false = końcowy
    // wysięgnik wprost na słupie bramki: mocowania (karta 53-0501 wyk. 04 - słupy bramek o rozstawie 400x600) i odstęp
    // najwyższej osi śrub od spodu dźwigara; bez mocowań na słupie bramki nie da się postawić wysięgnika
    std::string strut;
    std::string stay;
    std::string steady;
    // konsole pod kilka wysięgników po jednej stronie (jak "console" / "steady_console" słupa): belka 4690-04 rozstawionych wysięgów
    // pomocniczych (karta 33-0519 wyk. 4 - słupy kratowe 600, czyli słupy bramek)
    std::string console;
    std::string steady_console;
    double below_beam { 0.15 };
    // "turn": obrót modelu słupa wokół pionu (stopnie) - półbramki z dźwigarem w modelu i słupy z mocowaniem dźwigara po -X (ESN-541)
    // półbramka (1901): słup z dźwigarem w jednym modelu ("semi <długość dźwigara od ściany słupa>", ściana = "offset" od osi); bramka typu T: dźwigary na dwie strony
    // ("sides 2"). Prześwit (mount) to wysokość konstrukcyjna Hk, na której wiszą zwisy rodziny "drop". Dźwigar w modelu wzdłuż +X
    // (jak dźwigary); "turn" obraca model wokół pionu, gdyby szedł inaczej. Dla półbramki katalog zakłada dźwigar o jej nazwie
    // (pojedynczy element bez modelu), więc w pliku sieci to zwykły wpis "gantry beam <nazwa> mast <nazwa> x y z tip x y z"
    double semi { 0.0 };
    // "semigantry": słup półbramki z osobnym dźwigarem (new 1901, 1905-1907): na stronie półbramek, a dźwigar to pojedynczy element
    // (1910 albo klasyczne 30xx) przy jego ścianie; na stronie bramek go nie ma
    bool semigantry { false };
    // "beams 1910,30" (użytkownik 2026-12-19): początki nazw pojedynczych elementów dźwigara, które pasują do tego słupa (ESN541 - tylko
    // ESN542, 190x - 1910 i 30xx); bez wpisu każdy pojedynczy element
    std::string beams;
    bool fits_beam( std::string_view Beam ) const;
    int    sides { 1 };
    double turn { 0.0 };
    std::string drop;
};
// dźwigar bramki: model z zerem w osi pierwszego słupa na spodzie dźwigara, X modelu wzdłuż dźwigara
struct gantry_beam {
    std::string name;
    std::string model;
    double span { 0.0 };                // rozstaw osi słupów; pojedynczy element: długość od ściany słupa
    std::string drop;                   // rodzina pasujących zwisów
    bool single { false };              // pojedynczy element na jednym słupie przelotowym (3017-3025, 1910): z jednej strony
                                        // mocowanie do słupa, z drugiej do konsoli
    bool semi { false };                // dźwigar półbramki: część modelu słupa (bez własnego modelu)
    // obrót modelu wokół pionu przez jego zero, stopnie (Jan 2026-12-01: dźwigary ESN-542 idą w modelu wzdłuż -X, "turn 180")
    double turn { 0.0 };
};

// rozstaw osi słupów bramki: między ścianami słupów o 0,20 m mniej niż numer dźwigara (E101: 9,9 m), do osi dochodzą offsety słupów
inline double gantry_spacing( gantry_beam const &Beam, gantry_mast const &First, gantry_mast const &Second ) {
    return Beam.span - 0.20 + First.offset + Second.offset;
}

class cantilever_catalog {
public:
    // rozbiera plik podany jako kolejne słowa (już bez komentarzy); błędy trafiają do Errors
    void parse( std::vector<std::string> const &Tokens, std::string const &Source, std::vector<std::string> &Errors );
    // wczytuje plik; zwraca false, gdy pliku nie da się otworzyć
    bool load( std::string const &Filename, std::vector<std::string> &Errors );
    cantilever_part const *part( std::string const &Name ) const;
    cantilever_registration const *registration( std::string const &Name ) const;
    cantilever_scheme const *scheme( int Card, int Execution ) const;
    cantilever_pole const *pole( std::string const &Name ) const;
    cantilever_mount const *mount( std::string const &Name ) const;
    catenary::earthing_arm const *earthing_arm( std::string const &Name ) const;
    // odgromnik (wpis "arrester" - te same pola co "earthing_arm": mocowanie wg głębokości słupa, tył, punkt linki "wire", płyta)
    catenary::earthing_arm const *arrester( std::string const &Name ) const;
    // przewód uszyniający: podany z nazwy albo pierwszy zdefiniowany (pusta nazwa); nullptr - żaden
    catenary::earthing_line const *earthing_line( std::string_view Name = {} ) const;
    std::vector<catenary::earthing_line> const &earthing_lines() const { return m_earthing_lines; }
    catenary::lpn_model const *lpn_model( std::string const &Name ) const;
    std::map<std::string, catenary::lpn_model, std::less<>> const &lpn_models() const { return m_lpn_models; }
    // mocowanie LPN na słup o grubości Width (wzdłuż kabli; ±5 mm) z rozstawionymi uchwytami (Spread) albo pojedyncze; nullptr - żadne
    catenary::lpn_mount const *lpn_mount_for( double Width, bool Spread ) const;
    // to samo, ale najbliższe grubości (mocowanie z boku słupa na jego głębokość, która się zbiega); nullptr - żadnego
    catenary::lpn_mount const *lpn_mount_nearest( double Width, bool Spread ) const;
    // mocowanie LPN na dźwigar bramki; nullptr - żadne
    catenary::lpn_mount const *lpn_gantry_mount() const;
    // odłącznik z modeli dla noża Name (np. "7430"); nullptr - zaślepka
    catenary::disconnector_unit const *disconnector_unit( std::string_view Name ) const;
    cantilever_assembly const *assembly( std::string const &Name ) const;
    // karta z tej samej dziesiątki co Card, której pasmo A obejmuje podaną odległość; nullptr gdy żadna
    cantilever_scheme const *scheme_for_reach( int Card, int Execution, double Reach ) const;
    gantry_mast const *mast( std::string const &Name ) const;
    // zwis rodziny Drop pasuje do dźwigara: "drop" dźwigara może podawać kilka rodzin po przecinku (półbramki 1901 i ESN-540 biorą
    // i 4840, i ESN-544 - Jan 2026-10-30)
    static bool drop_fits( gantry_beam const &Beam, std::string_view Drop );
    // dwie rodziny zwisów wymienne: ta sama albo obie pasują do któregoś dźwigara
    bool drops_interchangeable( std::string const &First, std::string const &Second ) const;
    gantry_beam const *beam( std::string const &Name ) const;
    std::map<std::string, gantry_mast, std::less<>> const &masts() const { return m_masts; }
    std::map<std::string, gantry_beam, std::less<>> const &beams() const { return m_beams; }
    // katalog modeli części względem katalogu modeli symulatora, z ukośnikiem na końcu (wpis "models" w pliku danych)
    std::string const &models() const { return m_models; }
    std::size_t part_count() const { return m_parts.size(); }
    std::size_t scheme_count() const { return m_schemes.size(); }
    std::size_t registration_count() const { return m_registrations.size(); }
    std::map<std::pair<int, int>, cantilever_scheme> const &schemes() const { return m_schemes; }
    std::map<std::string, cantilever_part, std::less<>> const &parts() const { return m_parts; }
    std::map<std::string, cantilever_pole, std::less<>> const &poles() const { return m_poles; }
    cantilever_rules rules;

private:
    std::string m_models { "siec_trakcyjna/components/" };
    std::map<std::string, cantilever_part, std::less<>> m_parts;
    std::map<std::string, cantilever_registration, std::less<>> m_registrations;
    std::map<std::pair<int, int>, cantilever_scheme> m_schemes;
    std::map<std::string, cantilever_pole, std::less<>> m_poles;
    std::map<std::string, cantilever_mount, std::less<>> m_mounts;
    std::map<std::string, catenary::earthing_arm, std::less<>> m_earthing_arms;
    std::map<std::string, catenary::earthing_arm, std::less<>> m_arresters;
    std::vector<catenary::earthing_line> m_earthing_lines;
    std::map<std::string, catenary::lpn_model, std::less<>> m_lpn_models;
    std::vector<catenary::lpn_mount> m_lpn_mounts;
    std::vector<catenary::disconnector_unit> m_disconnector_units;
    std::map<std::string, cantilever_assembly, std::less<>> m_assemblies;
    std::map<std::string, gantry_mast, std::less<>> m_masts;
    std::map<std::string, gantry_beam, std::less<>> m_beams;
};

// punkt w płaszczyźnie wysięgnika
struct cantilever_point { double y { 0.0 }; double z { 0.0 }; };

// dane jednego podwieszenia
struct cantilever_input {
    cantilever_point stay_mount;        // zaczep izolatora odciągu przy konstrukcji (po odjęciu mocowania i szekli)
    cantilever_point strut_mount;       // zaczep izolatora ukośnika
    cantilever_point steady_mount;      // zaczep izolatora wysięgu pomocniczego; tylko dla schematów z trzema zaczepami
    cantilever_point messenger;         // oś liny nośnej
    std::map<std::string, std::string, std::less<>> overrides; // podmiany części: rola -> część
    std::map<std::string, cantilever_point, std::less<>> points; // dodatkowe punkty wejściowe dla sposobu składania (nazwa -> punkt)
};

// nominalne dane podwieszenia: zaczepy na wysokościach ze schematu, w odległości Reach od osi przewodów,
// lina nośna nad przewodami na wysokości konstrukcyjnej schematu
cantilever_input cantilever_nominal_input( cantilever_scheme const &Scheme, double Reach );

// jedna część złożonego wysięgnika
struct cantilever_placement {
    std::string role;
    std::string part;
    std::string model;                  // ścieżka modelu względem katalogu modeli symulatora, gdy część leży poza katalogiem części (słup)
    std::array<double, 3> position { 0.0, 0.0, 0.0 };
    std::array<double, 9> rotation { 1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0 };  // wierszami, kolumny to osie części
    std::array<double, 3> scale { 1.0, 1.0, 1.0 };
};

struct cantilever_result {
    std::vector<cantilever_placement> parts;
    std::vector<std::string> warnings;  // czego nie dało się złożyć zgodnie z zasadami; części są mimo to ustawione
    double strut_angle { 0.0 };         // rad, nachylenie ukośnika do poziomu
    double strut_overhang { 0.0 };      // ile ukośnika wystaje za osią uchwytu głównego
    int    stay_hole { -1 };            // wybrany otwór końcówki odciągu, licząc od ucha
    double stay_gap { 0.0 };            // odstęp uchwytu odciągu od uchwytu głównego wzdłuż ukośnika
    double steady_overhang { 0.0 };     // ile wysięgu pomocniczego wystaje za osią obejmy linki
    double cord_length { 0.0 };         // długość linki między zaczepami
    std::map<std::string, double, std::less<>> values; // wartości nazwane przez klocki (np. "strut.overhang", "stay_clamp.hole")
    cantilever_placement const *find( std::string_view Role ) const;
};

// składa wysięgnik. zwraca false, gdy brakuje danych (części albo zestawu ramion) albo geometria jest niemożliwa;
// przyczyna trafia wtedy do Result.warnings
bool solve_cantilever( cantilever_catalog const &Catalog, cantilever_scheme const &Scheme, cantilever_input const &Input, cantilever_result &Result );

// wysięgnik na słupie. Układ jak w solve_cantilever (zero w osi przewodów jezdnych, Y poziomo w stronę słupa, Z w górę);
// oś słupa leży w Y = Distance, główka szyny na Z = RailHead (zwykle ujemnym), lina nośna w Messenger.
// Zaczepy izolatorów biorą się z mocowań słupa: wysokości ze schematu (zaczep odciągu idzie za liną nośną, gdy ta wisi
// wyżej niż w schemacie), odległość od osi z głębokości słupa na wysokości mocowania i z punktów mocowania. Oś śrub
// mocowania odciągu nie wychodzi ponad mount_max słupa. Do Result.parts trafia też słup, mocowania, tyły, zawias i pręt.
bool solve_cantilever_on_pole( cantilever_catalog const &Catalog, cantilever_scheme const &Scheme, cantilever_pole const &Pole,
    double Distance, double RailHead, cantilever_point const &Messenger, std::map<std::string, std::string, std::less<>> const &Overrides, cantilever_result &Result );

// parasol: drugi wysięgnik na tym samym słupie, po przeciwnej stronie. Wysokości mocowań (stay, strut, steady) liczone od główki
// szyny; mocowanie z listy Shared idzie na podaną wysokość jako połówka mocowania dwustronnego (bez tyłu; role z Nuts dostają
// połówkę z nakrętkami, czyli "twin" mocowania). Wysokości wyliczone przez solver trafiają do Result.values jako "mount.<rola>".
struct cantilever_umbrella {
    std::map<std::string, double, std::less<>> shared;   // rola mocowania -> wspólna wysokość osi śrub nad główką szyny
    std::set<std::string, std::less<>> nuts;             // role mocowań, które po tej stronie są połówką z nakrętkami
    bool pole { true };                     // czy stawiać słup (stawia go tylko jedna strona)
    // wysięgniki rozstawione: oba po tej samej stronie słupa, na konsolach (konsola słupa), mocowania -06 na wspólnych
    // wysokościach z shared; płaszczyzna wysięgnika przechodzi przez punkt mocowania na konsoli, oś słupa leży w X = ConsoleX
    bool spread { false };
    double console_x { 0.0 };
    bool console_parts { true };            // czy stawiać konsole (stawia je jedna strona)
    // obrót słupa razem z mocowaniami wokół jego osi względem płaszczyzny wysięgnika [stopnie, od X do Y]: zwis na dźwigarze bramki
    // skośnej do toru o więcej niż ok. 2° stoi równo z dźwigarem, a wysięgnik obraca się na zawiasach mocowań w swoją płaszczyznę
    double turn { 0.0 };
    // przechył słupa z mocowaniami w stronę toru [stopnie], obrót wokół osi wzdłuż toru przez podstawę słupa (główka szyny)
    double lean { 0.0 };
};
bool solve_cantilever_on_pole( cantilever_catalog const &Catalog, cantilever_scheme const &Scheme, cantilever_pole const &Pole,
    double Distance, double RailHead, cantilever_point const &Messenger, std::map<std::string, std::string, std::less<>> const &Overrides,
    cantilever_umbrella const &Umbrella, cantilever_result &Result );
// wspólne mocowania parasola z wysokości wyliczonych osobno dla obu stron (wartości "mount.<rola>" z wyników): pary mocowań
// z połówką z nakrętkami, których wysokości różnią się najwyżej o rules.umbrella_spread, idą na średnią wysokość. Ta sama rola
// po obu stronach (4640/4650/4660): nakrętki po stronie Second. Ukośnik jednej strony z odciągiem drugiej (4670, Jan
// 2026-10-17): śruby po stronie ukośnika (4610-NN), nakrętki po stronie odciągu (4650-NN). Pary brane od najmniejszej różnicy,
// każde mocowanie najwyżej raz. Średnia nie wychodzi ponad mount_max słupa (chyba że obie strony są wyżej - wtedy niższa).
// Wypełnia shared i nuts obu stron.
void umbrella_mounts( cantilever_catalog const &Catalog, cantilever_pole const &Pole, cantilever_result const &First, cantilever_result const &Second,
    cantilever_umbrella &FirstSide, cantilever_umbrella &SecondSide );

// wspólne wysokości mocowań wysięgników rozstawionych: każda rola obu wysięgników na jednej konsoli, na średniej wysokości
// (nie ponad mount_max słupa). Wypełnia shared obu stron
void spread_mounts( cantilever_pole const &Pole, cantilever_result const &First, cantilever_result const &Second,
    cantilever_umbrella &FirstSide, cantilever_umbrella &SecondSide );

// część ustawiona w układzie scenerii symulatora (X, Y w górę, Z), względem punktu osi przewodów jezdnych
struct cantilever_scene_part {
    std::array<double, 3> offset { 0.0, 0.0, 0.0 };   // przesunięcie od punktu osi przewodów jezdnych
    std::array<double, 3> angles { 0.0, 0.0, 0.0 };   // kąty jak w dopisku "angles" wpisu node model [stopnie]: obroty Y, potem X, potem Z
    std::array<double, 3> scale { 1.0, 1.0, 1.0 };    // skala jak w dopisku "scale" wpisu node model
};

// przelicza część z układu wysięgnika na układ scenerii. Heading to kierunek poziomy od osi przewodów do konstrukcji
// wsporczej, jako kąt wokół osi Y scenerii [rad]: atan2( x, z ) tego kierunku.
// uwzględnia zamianę osi, którą symulator robi przy wczytaniu modelu t3d (odwrócenie X, zamiana Y z Z)
cantilever_scene_part cantilever_to_scene( cantilever_placement const &Placement, double Heading );

} // namespace catenary
