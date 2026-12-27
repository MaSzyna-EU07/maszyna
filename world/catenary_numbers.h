#pragma once

// tablica numerowa konstrukcji wsporczej (BN-69/9317-75, karta 23-0092; użytkownik 2026-12-17): żółte tło 120 x 200 mm, czarne
// cyfry pisma BN-67/9310-03, w górnym wierszu kilometr linii, w dolnym kolejny numer konstrukcji na nim. Malowana wprost na czole
// konstrukcji od toru: bryła tła i cyfr w płaszczyźnie podanej z zewnątrz

#include "world/catenary_network.h"
#include "world/catenary_suspension.h"

#include <vector>

namespace catenary {

inline constexpr double kNumberPlateWidth { 0.120 };
inline constexpr double kNumberPlateHeight { 0.200 };
inline constexpr double kNumberDigitHeight { 0.070 };   // najwyżej; wiersz, który się nie mieści, ma niższe (oba wiersze tak samo)
inline constexpr double kNumberDigitGap { 0.15 };       // odstęp cyfr w wysokości cyfry
inline constexpr double kNumberPlateMargin { 0.006 };   // od brzegów tablicy do cyfr, w bok
inline constexpr double kNumberDigitLift { 0.001 };     // cyfry przed tłem

// płaszczyzna tablicy: środek, w prawo i w górę patrząc na nią, i jej normalna (do patrzącego); wektory jednostkowe
struct number_plate_frame {
    vec3 center;
    vec3 right;
    vec3 up;
    vec3 normal;
};

// trójkąty tła (Plate) i cyfr (Digits) tablicy z numerem Number; nic, gdy numeru nie ma
void build_number_plate( pole_number const &Number, number_plate_frame const &Frame, std::vector<solid_vertex> &Plate, std::vector<solid_vertex> &Digits );

// wysokość cyfr tablicy z numerem Number: kNumberDigitHeight albo mniej, tak żeby dłuższy wiersz zmieścił się w szerokości tablicy
double number_digit_height( pole_number const &Number );

} // namespace catenary
