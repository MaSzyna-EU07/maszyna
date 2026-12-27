/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// Sieć trakcyjna: szablony przęseł naprężenia (karty Katalogu ESN tom 1: 0060, 0062, 0068, 0078; Kolprojekt 2010: 0060-36/37),
// plik data/traction_overlaps.txt. Edytor stawia z nich całe przęsło naprężenia: słupy w odległościach z karty, na każdym role obu
// sieci (sieć A dochodzi do przęsła i kończy się kotwieniem, sieć B zaczyna się kotwieniem i idzie dalej).
// Kod niezależny od reszty symulatora (C++17, tylko biblioteka standardowa).
#pragma once
#include <array>
#include <optional>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace catenary {

// rola sieci na słupie przęsła naprężenia
enum class overlap_role { none, anchor, work, lift };

// jak jedna sieć wisi na słupie (końcówka wiersza "pole" za "A" albo "B"); bez wpisów - jak w całej karcie. Starsze exe końcówki nie czyta
struct overlap_net {
    std::string family;                 // rodzina wysięgnika z traction_catalog.txt (120x na słupach K); pusta - rurowe przechylne
    std::string family_inside;          // na słupie wewnątrz łuku; pusta - ta sama (0078: P2 105x na zewnątrz, 106x wewnątrz)
    std::optional<double> height;       // wysokość liny nad przewodem roboczym (hk); przewód poderwany jest bliżej niej o poderwanie
    std::optional<double> height_inside; // to samo na słupie wewnątrz łuku
    std::optional<double> stagger;      // odsuw od osi toru
    std::optional<bool> toward;         // do słupa (na łuku: na zewnątrz łuku) albo od słupa
    std::vector<std::pair<double, double>> curve; // promień łuku i odsuw z tablicy 0027, promienie rosnąco
    bool rope_anchor { false };         // lina nośna kończy się na tym słupie, przewody idą dalej do swojego kotwienia (0060-20, 0062-35)
    int network { -1 };                 // kod typu tej sieci, gdy karta łączy dwa typy (0068)
    // odsuw na łuku o promieniu Radius (0 - prosta): z najbliższego wiersza tablicy, bez niej stały; Default - odsuw karty
    double stagger_at( double Radius, double Default ) const;
};

struct overlap_pole {
    std::string name;                   // K1, P1, A0... (z karty)
    double distance { 0.0 };            // m, od poprzedniego słupa wzdłuż toru
    std::array<overlap_role, 2> net { overlap_role::none, overlap_role::none };  // sieć A, sieć B
    std::array<overlap_net, 2> hold;    // i jak tam wisi
    bool same { false };                // na tej samej konstrukcji co poprzedni (wysięgniki rozstawione na konsoli 4890)
};

struct overlap_card {
    std::string name;                   // numer karty, np. 33-0060-3
    std::string title;
    std::vector<int> networks;          // kody typów sieci (traction_code), dla których jest karta
    bool curve { false };               // na łuku (0078)
    double stagger { 0.20 };            // z: odsuw każdej sieci od osi toru na słupach krzyżowych
    double lift { 0.15 };               // poderwanie przewodu schodzącego do kotwienia
    double common { 0.0 };              // wspólna bieżnia c (opis)
    double height { 1.70 };             // hk sieci pracującej
    double anchor_rope { 6.70 };        // kotwienie liny i przewodów nad główką szyny
    double anchor_wire { 6.70 };
    std::vector<overlap_pole> poles;
    // pierwszy słup krzyżowy (tam klika użytkownik): któraś sieć na nim pracuje albo jest poderwana, a żadna się nie kotwi;
    // poles.size() gdy żadnego
    std::size_t first_crossing() const;
    // odległość wzdłuż toru od pierwszego słupa krzyżowego do słupa Index (ujemna przed nim)
    double offset( std::size_t Index ) const;
    // długość całego przęsła (od kotwowego do kotwowego)
    double length() const;
    bool fits( int Network ) const;
    // kod typu sieci Net, gdy karta łączy dwa typy (0068); -1 - obie jednakowe
    int network( std::size_t Net ) const;
    // ta sama karta od drugiej strony: słupy od końca, sieci zamienione miejscami
    overlap_card mirrored() const;
};

// czyta plik szablonów podany liniami (komentarze // zdejmuje sam). Błędne wpisy pomijane, opis trafia do Errors
void parse_overlaps( std::vector<std::string> const &Lines, std::string const &Source, std::vector<overlap_card> &Output, std::vector<std::string> &Errors );
// wczytuje plik; false, gdy nie da się go otworzyć
bool load_overlaps( std::string const &Filename, std::vector<overlap_card> &Output, std::vector<std::string> &Errors );

} // namespace catenary
